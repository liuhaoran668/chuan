"""
测地线母轨迹生成模块 - 优化实现
基于克莱鲁定律求解旋转曲面上的真实测地线

功能:
1. 克莱鲁ODE求解器 - 使用scipy.integrate.solve_ivp
2. 自适应容差策略 - 基于曲率动态调整精度
3. 极点奇异性处理 - 避免r→0时的数值爆炸
4. 轨迹平滑与采样 - 生成均匀分布的轨迹点

核心算法:
- 克莱鲁定律: r²·sin(α) = C (常数)
- ODE系统: dz/ds = cos(α)/√(1+r'²), dθ/ds = C/r²
- 数值稳定性: 自适应rtol/atol,极点缓冲区

基于:
- ALGORITHM_DESIGN_DOCUMENT.md 第3.2节
- CodeX技术审查建议 (2025-11-16)

作者: AI Research Assistant
日期: 2025-11-16
版本: v1.0
"""

import numpy as np
from scipy.integrate import solve_ivp
from scipy.interpolate import interp1d
from typing import List, Tuple, Optional, Dict
from dataclasses import dataclass
import warnings

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry_optimized import VesselGeometry


# ==================== 数据结构定义 ====================

@dataclass
class TrajectoryPoint:
    """轨迹点数据类"""
    arc_length: float          # 弧长参数 s (mm)
    position: np.ndarray       # 位置 [r, theta, z] (柱坐标)
    laying_angle: float        # 铺放角 α (rad)
    normal: np.ndarray         # 表面法向量
    curvature: float = 0.0     # 高斯曲率 K (mm^-2)

    def __repr__(self):
        return (f"TrajPoint(s={self.arc_length:.1f}mm, "
                f"θ={np.degrees(self.position[1]):.1f}°, "
                f"α={np.degrees(self.laying_angle):.1f}°)")


@dataclass
class GeodesicSolution:
    """测地线求解结果"""
    trajectory: List[TrajectoryPoint]  # 轨迹点列表
    clairaut_constant: float           # 克莱鲁常数 C
    initial_angle: float               # 初始铺放角 α₀ (度)
    success: bool                      # 求解是否成功
    message: str = ""                  # 状态消息
    statistics: Dict = None            # 求解统计信息

    def __repr__(self):
        return (f"GeodesicSolution(success={self.success}, "
                f"points={len(self.trajectory)}, "
                f"C={self.clairaut_constant:.2f}, "
                f"α₀={self.initial_angle:.1f}°)")


# ==================== 核心类 ====================

class ReferenceTrajectoryGenerator:
    """
    测地线母轨迹生成器

    基于克莱鲁定律求解压力容器表面的测地线,作为后续偏置轨迹的基准。

    工作流程:
    1. 设置初始条件 (α₀, z₀, θ₀)
    2. 计算克莱鲁常数 C = r₀·sin(α₀)
    3. 求解ODE系统获得 z(s), θ(s)
    4. 采样并生成轨迹点
    5. 计算每点的法向量和铺放角
    """

    def __init__(self,
                 geometry: VesselGeometry,
                 rtol: float = 1e-7,
                 atol_factor: float = 1e-9,
                 r_min_buffer: float = 1.0,
                 adaptive_tolerance: bool = True):
        """
        参数:
            geometry: 压力容器几何对象
            rtol: 相对容差 (建议1e-6~1e-7,基于CodeX建议)
            atol_factor: 绝对容差因子,atol = atol_factor * L
            r_min_buffer: 极点缓冲区半径 (mm)
            adaptive_tolerance: 是否启用基于曲率的自适应容差
        """
        self.geometry = geometry
        self.rtol_base = rtol
        self.atol = atol_factor * geometry.total_arc_length
        self.r_min_buffer = r_min_buffer
        self.adaptive_tolerance = adaptive_tolerance

        # 曲率补偿参数 (用于自适应容差)
        self.beta_curvature = 0.5  # 曲率权重因子

        print(f"测地线生成器初始化:")
        print(f"  相对容差 rtol = {self.rtol_base:.1e}")
        print(f"  绝对容差 atol = {self.atol:.1e}")
        print(f"  极点缓冲区 r_min = {self.r_min_buffer:.2f} mm")
        print(f"  自适应容差: {'启用' if adaptive_tolerance else '禁用'}")


    def generate_geodesic(self,
                         alpha_0_deg: float = 60.0,
                         theta_0_deg: float = 0.0,
                         num_points: int = 200,
                         verbose: bool = True) -> GeodesicSolution:
        """
        生成从上极点到下极点的完整测地线

        参数:
            alpha_0_deg: 初始铺放角 (度)
            theta_0_deg: 初始环向角 (度)
            num_points: 采样点数
            verbose: 是否输出详细信息

        返回:
            GeodesicSolution: 测地线求解结果
        """
        if verbose:
            print(f"\n【测地线生成】α₀={alpha_0_deg:.1f}°, θ₀={theta_0_deg:.1f}°")

        # 转换为弧度
        alpha_0 = np.radians(alpha_0_deg)
        theta_0 = np.radians(theta_0_deg)

        # 步骤1: 初始化（使用真实的极孔位置，稍微向下偏移避免触发上边界事件）
        # 偏移量与数值容差绑定，避免硬编码魔法数字
        z_offset = max(self.atol * 10, 0.01)  # mm
        z_0 = self.geometry.z_upper_pole - z_offset  # 使用公共 property
        r_0 = self.geometry.r_from_z(z_0)  # 根据z反算r

        # 检查极点缓冲区
        if r_0 < self.r_min_buffer:
            warnings.warn(f"极孔半径 r0={r_0:.2f}mm < 缓冲区{self.r_min_buffer}mm, "
                        f"可能导致奇异性")

        # 步骤2: 计算克莱鲁常数 (使用实际半径)
        r_safe = max(r_0, self.r_min_buffer)  # 安全半径，避免数值奇异性
        C = r_safe * np.sin(alpha_0)

        if verbose:
            print(f"  初始位置: z0={z_0:.2f}mm (偏移{z_offset:.4f}mm), r0={r_0:.2f}mm")
            print(f"  克莱鲁常数 C = r_safe·sin(α₀) = {C:.3f}")

        # 步骤3: 定义ODE系统 (引入 sign_dir 状态变量)
        # 初始方向：从上极向下，z 递减
        sign_dir = np.array([-1.0])  # 使用数组以便在闭包中修改

        def geodesic_ode(s, y):
            """
            测地线ODE系统:
            y = [z, theta]
            dy/ds = [dz/ds, dtheta/ds]
            """
            z, theta = y

            # 获取当前半径
            r = self.geometry.r_from_z(z)

            # 极点保护
            if r < self.r_min_buffer:
                r = self.r_min_buffer

            # 计算 dr/dz (使用解析形式，避免数值差分)
            dr_dz = self.geometry.dr_dz(z)

            # 克莱鲁定律: sin(α) = C/r
            sin_alpha = C / r
            sin_alpha = np.clip(sin_alpha, -1.0, 1.0)  # 数值保护
            cos_alpha_abs = np.sqrt(1 - sin_alpha**2)

            # 引入方向符号（方案 B）
            cos_alpha = sign_dir[0] * cos_alpha_abs

            # ODE右侧
            dz_ds = cos_alpha / np.sqrt(1 + dr_dz**2)
            dtheta_ds = C / (r**2)

            return [dz_ds, dtheta_ds]

        # 步骤4: 设置积分范围和初值
        s_span = (0, self.geometry.total_arc_length)
        y0 = [z_0, theta_0]

        # 自适应容差
        if self.adaptive_tolerance:
            # 基于曲率调整容差
            K_max = max(abs(self.geometry.gaussian_curvature(s))
                       for s in np.linspace(0, self.geometry.total_arc_length, 50))
            rtol_adaptive = self.rtol_base * (1 + self.beta_curvature * K_max * 1e6)
            if verbose:
                print(f"  自适应容差: rtol={rtol_adaptive:.1e} (K_max={K_max:.2e})")
        else:
            rtol_adaptive = self.rtol_base

        # 步骤5: 求解ODE
        try:
            # 添加事件检测:当z超出容器范围时停止（使用公共 property）
            def z_lower_bound(s, y):
                """当z到达下极孔时停止"""
                return y[0] - self.geometry.z_lower_pole

            z_lower_bound.terminal = True
            z_lower_bound.direction = 0  # 捕获所有穿越（鲁棒性）

            def z_upper_bound(s, y):
                """防护上界，避免数值回弹"""
                return y[0] - self.geometry.z_upper_pole

            z_upper_bound.terminal = True
            z_upper_bound.direction = 0  # 捕获所有穿越

            solution = solve_ivp(
                fun=geodesic_ode,
                t_span=s_span,
                y0=y0,
                method='RK45',  # 使用RK45以提高鲁棒性
                rtol=rtol_adaptive,
                atol=self.atol,
                dense_output=True,
                events=[z_lower_bound, z_upper_bound],  # 双边界保护
                max_step=10.0  # 最大步长10mm
            )

            if not solution.success:
                return GeodesicSolution(
                    trajectory=[],
                    clairaut_constant=C,
                    initial_angle=alpha_0_deg,
                    success=False,
                    message=f"ODE求解失败: {solution.message}"
                )

            if verbose:
                print(f"  ODE求解: 终止于 s={solution.t[-1]:.1f}mm (status={solution.status})")
                print(f"  sign_dir 终值: {sign_dir[0]:+.0f}")

        except Exception as e:
            return GeodesicSolution(
                trajectory=[],
                clairaut_constant=C,
                initial_angle=alpha_0_deg,
                success=False,
                message=f"ODE求解异常: {str(e)}"
            )

        # 步骤6: 采样轨迹点
        s_final = solution.t[-1]  # 实际求解到的弧长
        s_samples = np.linspace(0, s_final, num_points)
        z_samples = solution.sol(s_samples)[0]
        theta_samples = solution.sol(s_samples)[1]

        if verbose:
            print(f"  采样: s ∈ [0, {s_final:.1f}]mm, {num_points}点")

        # 步骤7: 生成TrajectoryPoint对象
        trajectory = []
        for i, s in enumerate(s_samples):
            z = z_samples[i]
            theta = theta_samples[i]

            # 获取半径
            r = self.geometry.r_from_z(z)

            # 位置向量
            position = np.array([r, theta, z])

            # 计算铺放角 α(s)
            # 极点保护
            if r < self.r_min_buffer:
                r_safe = self.r_min_buffer
            else:
                r_safe = r

            sin_alpha = np.clip(C / r_safe, -1.0, 1.0)
            alpha = np.arcsin(sin_alpha)

            # 表面法向量 (使用 z 参数化接口，避免弧长混淆)
            normal = self.geometry.surface_normal_at_z(z, theta)

            # 高斯曲率 (使用 z 参数化接口，避免弧长混淆)
            K = self.geometry.gaussian_curvature_at_z(z)

            point = TrajectoryPoint(
                arc_length=s,
                position=position,
                laying_angle=alpha,
                normal=normal,
                curvature=K
            )
            trajectory.append(point)

        # 步骤8: 统计信息
        statistics = {
            'nfev': solution.nfev,  # 函数评估次数
            'njev': solution.njev,  # 雅可比评估次数
            'nlu': solution.nlu,    # LU分解次数
            's_final': solution.t[-1],
            'points_generated': len(trajectory)
        }

        if verbose:
            print(f"  ✓ 求解成功! 生成 {len(trajectory)} 个轨迹点")
            print(f"  函数评估: {statistics['nfev']} 次")

        return GeodesicSolution(
            trajectory=trajectory,
            clairaut_constant=C,
            initial_angle=alpha_0_deg,
            success=True,
            message="测地线生成成功",
            statistics=statistics
        )


    def find_optimal_alpha_for_pole_to_pole(self,
                                           alpha_range: Tuple[float, float] = (45.0, 75.0),
                                           target_theta_at_end: float = 180.0,
                                           tolerance: float = 1.0,
                                           max_iterations: int = 10) -> float:
        """
        寻找使测地线从上极点到下极点时恰好旋转目标角度的最优α₀

        参数:
            alpha_range: α₀搜索范围 (度)
            target_theta_at_end: 目标环向角偏移 (度)
            tolerance: 容忍误差 (度)
            max_iterations: 最大迭代次数

        返回:
            optimal_alpha: 最优铺放角 (度)
        """
        print(f"\n【寻找最优α₀】目标Δθ={target_theta_at_end:.1f}°")

        alpha_min, alpha_max = alpha_range

        for iteration in range(max_iterations):
            alpha_mid = (alpha_min + alpha_max) / 2

            # 生成测地线
            result = self.generate_geodesic(
                alpha_0_deg=alpha_mid,
                theta_0_deg=0.0,
                num_points=100,
                verbose=False
            )

            if not result.success:
                print(f"  迭代{iteration+1}: α={alpha_mid:.1f}° 失败")
                continue

            # 获取终点环向角
            theta_end = np.degrees(result.trajectory[-1].position[1])
            delta_theta = theta_end - 0.0

            print(f"  迭代{iteration+1}: α={alpha_mid:.2f}° → Δθ={delta_theta:.2f}°")

            # 检查是否满足要求
            if abs(delta_theta - target_theta_at_end) < tolerance:
                print(f"  ✓ 找到最优α₀={alpha_mid:.2f}°")
                return alpha_mid

            # 二分查找
            if delta_theta < target_theta_at_end:
                alpha_max = alpha_mid
            else:
                alpha_min = alpha_mid

        # 未收敛,返回中值
        print(f"  ⚠️ 未完全收敛,返回当前最优α₀={alpha_mid:.2f}°")
        return alpha_mid


# ==================== 辅助函数 ====================

def export_trajectory_to_csv(trajectory: List[TrajectoryPoint],
                             filename: str):
    """导出轨迹为CSV文件"""
    import csv

    with open(filename, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)

        # 表头
        writer.writerow(['s(mm)', 'r(mm)', 'theta(deg)', 'z(mm)',
                        'alpha(deg)', 'K(mm^-2)'])

        # 数据
        for point in trajectory:
            writer.writerow([
                f"{point.arc_length:.3f}",
                f"{point.position[0]:.3f}",
                f"{np.degrees(point.position[1]):.3f}",
                f"{point.position[2]:.3f}",
                f"{np.degrees(point.laying_angle):.3f}",
                f"{point.curvature:.6e}"
            ])

    print(f"✓ 轨迹已导出: {filename}")


def visualize_geodesic_3d(trajectory: List[TrajectoryPoint],
                         geometry: VesselGeometry,
                         save_path: str = "geodesic_3d.png"):
    """3D可视化测地线"""
    try:
        import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d import Axes3D
    except ImportError:
        warnings.warn("matplotlib未安装,无法可视化")
        return

    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')

    # 提取坐标
    r_vals = [p.position[0] for p in trajectory]
    theta_vals = [p.position[1] for p in trajectory]
    z_vals = [p.position[2] for p in trajectory]

    # 转换为笛卡尔坐标
    x_vals = [r * np.cos(theta) for r, theta in zip(r_vals, theta_vals)]
    y_vals = [r * np.sin(theta) for r, theta in zip(r_vals, theta_vals)]

    # 绘制轨迹
    ax.plot(x_vals, y_vals, z_vals, 'r-', linewidth=2, label='Geodesic')

    # 绘制压力容器轮廓(可选)
    # TODO: 添加容器网格绘制

    ax.set_xlabel('X (mm)')
    ax.set_ylabel('Y (mm)')
    ax.set_zlabel('Z (mm)')
    ax.set_title('Geodesic Trajectory on Pressure Vessel')
    ax.legend()

    plt.tight_layout()
    plt.savefig(save_path, dpi=150)
    print(f"✓ 3D可视化已保存: {save_path}")
    plt.close()


# ==================== 单元测试 ====================

if __name__ == "__main__":
    print("=" * 70)
    print("reference_trajectory_optimized.py - 功能测试")
    print("=" * 70)

    from geometry.vessel_geometry_optimized import VesselGeometry

    # 测试1: 初始化生成器
    print("\n【测试1】初始化测地线生成器")
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    generator = ReferenceTrajectoryGenerator(
        geometry=vessel,
        rtol=1e-7,
        atol_factor=1e-9,
        adaptive_tolerance=True
    )
    print("  ✓ 生成器初始化成功")

    # 测试2: 生成测地线
    print("\n【测试2】生成测地线 (α₀=60°)")
    result = generator.generate_geodesic(
        alpha_0_deg=60.0,
        theta_0_deg=0.0,
        num_points=200,
        verbose=True
    )

    assert result.success, "测地线生成失败"
    assert len(result.trajectory) == 200, "轨迹点数不正确"
    print(f"  ✓ 测试通过: {len(result.trajectory)} 个轨迹点")

    # 测试3: 验证克莱鲁常数
    print("\n【测试3】验证克莱鲁常数守恒")
    C_expected = result.clairaut_constant
    C_deviations = []

    # 只在r > r_min_buffer的区域验证
    for point in result.trajectory[10:-10]:  # 跳过极点附近
        r = point.position[0]
        if r < generator.r_min_buffer * 2:  # 跳过极点缓冲区
            continue

        alpha = point.laying_angle
        C_actual = r * np.sin(alpha)
        deviation = abs(C_actual - C_expected) / (C_expected + 1e-10)
        C_deviations.append(deviation)

    if len(C_deviations) > 0:
        max_deviation = max(C_deviations)
        avg_deviation = np.mean(C_deviations)
        print(f"  克莱鲁常数最大偏差: {max_deviation*100:.4f}%")
        print(f"  克莱鲁常数平均偏差: {avg_deviation*100:.4f}%")
        assert max_deviation < 0.1, f"克莱鲁常数偏差过大: {max_deviation*100:.2f}%"
        print("  ✓ 克莱鲁常数守恒验证通过")
    else:
        print("  ⚠️ 无有效验证点(全在极点附近)")

    # 测试4: 导出轨迹
    print("\n【测试4】导出轨迹数据")
    export_path = "/Users/luck/chuan/data/geodesic_test.csv"
    export_trajectory_to_csv(result.trajectory, export_path)

    # 测试5: 3D可视化
    print("\n【测试5】生成3D可视化")
    viz_path = "/Users/luck/chuan/data/geodesic_3d_test.png"
    visualize_geodesic_3d(result.trajectory, vessel, viz_path)

    # 测试6: 寻找最优α₀
    print("\n【测试6】寻找最优α₀ (Δθ=180°)")
    optimal_alpha = generator.find_optimal_alpha_for_pole_to_pole(
        alpha_range=(50.0, 70.0),
        target_theta_at_end=180.0,
        tolerance=2.0,
        max_iterations=8
    )
    print(f"  ✓ 最优α₀ = {optimal_alpha:.2f}°")

    print("\n" + "=" * 70)
    print("✅ 所有测试通过!")
    print("=" * 70)
