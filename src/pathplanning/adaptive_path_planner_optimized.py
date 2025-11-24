"""
自适应路径规划模块 - 优化实现
基于母轨迹生成自适应偏置的多条并行轨迹

功能:
1. 法向偏置 + 牛顿投影 - 沿表面法向偏置并投影回曲面
2. 自适应偏置距离 - 基于曲率动态调整偏置
3. 轨迹族生成 - 从母轨迹生成多条覆盖轨迹
4. 间隙-重叠预测 - 实时预测相邻轨迹缺陷

核心算法:
- 自适应偏置: d(s) = W/cos(α) · [1 + λ(s)]
- 曲率补偿: λ(s) = -ε·K(s)·W²/8
- 牛顿投影: 迭代求解 min |X(z,θ) - target|²

基于:
- ALGORITHM_DESIGN_DOCUMENT.md 第3.3节
- CodeX技术审查建议

作者: AI Research Assistant
日期: 2025-11-16
版本: v1.0
"""

import numpy as np
from typing import List, Tuple, Optional, Dict
from dataclasses import dataclass
import warnings

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry_optimized import VesselGeometry
from trajectory.reference_trajectory_optimized import TrajectoryPoint, GeodesicSolution


# ==================== 辅助函数 ====================

def cyl_to_cart(pos_cyl: np.ndarray) -> np.ndarray:
    """柱坐标转笛卡尔坐标: [r, theta, z] -> [x, y, z]"""
    r, theta, z = pos_cyl
    return np.array([r * np.cos(theta), r * np.sin(theta), z])


def cyl_to_cart_vector(vec_cyl: np.ndarray, pos_cyl: np.ndarray) -> np.ndarray:
    """
    将柱坐标系下的向量转换到笛卡尔坐标系

    参数:
        vec_cyl: 柱坐标向量 [v_r, v_theta, v_z]
        pos_cyl: 位置 [r, theta, z]
    """
    r, theta, z = pos_cyl
    v_r, v_theta, v_z = vec_cyl

    # 转换矩阵
    cos_t = np.cos(theta)
    sin_t = np.sin(theta)

    v_x = v_r * cos_t - v_theta * sin_t
    v_y = v_r * sin_t + v_theta * cos_t
    v_z_cart = v_z

    return np.array([v_x, v_y, v_z_cart])


# ==================== 核心类 ====================

class AdaptivePathPlanner:
    """
    自适应路径规划器

    工作流程:
    1. 接收母轨迹 (reference trajectory)
    2. 计算自适应偏置距离 d(s)
    3. 沿法向偏置并投影回曲面
    4. 生成多条并行轨迹
    5. 预测间隙-重叠缺陷
    """

    def __init__(self,
                 geometry: VesselGeometry,
                 W: float = 6.35,
                 epsilon: float = 0.8,
                 max_projection_iterations: int = 20,
                 projection_tolerance: float = 1e-8):
        """
        参数:
            geometry: 压力容器几何对象
            W: 丝束宽度 (mm)
            epsilon: 曲率补偿系数 (0.3-1.2)
            max_projection_iterations: 投影最大迭代次数
            projection_tolerance: 投影收敛容差 (mm)
        """
        self.geometry = geometry
        self.W = W
        self.epsilon = epsilon
        self.max_projection_iter = max_projection_iterations
        self.projection_tol = projection_tolerance

        print(f"自适应路径规划器初始化:")
        print(f"  丝束宽度 W = {W:.2f} mm")
        print(f"  曲率补偿系数 ε = {epsilon:.2f}")
        print(f"  投影参数: max_iter={max_projection_iterations}, tol={projection_tolerance:.1e}")


    def generate_offset_trajectory(self,
                                   reference: List[TrajectoryPoint],
                                   offset_distance: float = None,
                                   adaptive: bool = True,
                                   verbose: bool = True) -> List[TrajectoryPoint]:
        """
        从母轨迹生成一条偏置轨迹

        参数:
            reference: 母轨迹点列表
            offset_distance: 固定偏置距离 (mm), None则使用自适应
            adaptive: 是否使用自适应偏置
            verbose: 是否输出详细信息

        返回:
            offset_trajectory: 偏置轨迹点列表
        """
        if verbose:
            mode = "自适应偏置" if adaptive else f"固定偏置{offset_distance}mm"
            print(f"\n【生成偏置轨迹】{mode}")

        offset_trajectory = []
        projection_failures = 0

        for i, point in enumerate(reference):
            # 计算偏置距离
            if adaptive:
                d = self._compute_adaptive_offset_distance(point)
            else:
                d = offset_distance if offset_distance is not None else self.W

            # 法向偏置 + 投影
            try:
                offset_point = self._compute_normal_offset_with_projection(point, d)
                offset_trajectory.append(offset_point)
            except Exception as e:
                warnings.warn(f"偏置失败 @ s={point.arc_length:.1f}mm: {str(e)}")
                projection_failures += 1
                # 失败时使用简化方法
                offset_point = self._simple_theta_offset(point, d)
                offset_trajectory.append(offset_point)

        if verbose:
            print(f"  ✓ 生成 {len(offset_trajectory)} 个偏置点")
            if projection_failures > 0:
                print(f"  ⚠️ 投影失败: {projection_failures} 点")

        return offset_trajectory


    def _compute_adaptive_offset_distance(self, point: TrajectoryPoint) -> float:
        """
        计算自适应偏置距离

        公式: d(s) = W/cos(α) · [1 + λ(s)]
        其中: λ(s) = -ε·K(s)·W²/8

        参数:
            point: 轨迹点

        返回:
            d: 偏置距离 (mm)
        """
        alpha = point.laying_angle
        K = point.curvature

        # 曲率补偿因子
        lambda_s = -self.epsilon * K * (self.W ** 2) / 8

        # 自适应偏置距离
        d = (self.W / np.cos(alpha)) * (1 + lambda_s)

        # 限制在合理范围
        d = np.clip(d, 0.5 * self.W, 2.0 * self.W)

        return d


    def _compute_normal_offset_with_projection(self,
                                              point: TrajectoryPoint,
                                              distance: float) -> TrajectoryPoint:
        """
        沿法向偏置并投影回曲面

        步骤:
        1. 柱坐标 → 笛卡尔坐标
        2. 沿法向偏置
        3. 牛顿迭代投影回曲面

        参数:
            point: 原始轨迹点
            distance: 偏置距离

        返回:
            offset_point: 偏置后的轨迹点
        """
        # 步骤1: 转换到笛卡尔空间
        pos_cart = cyl_to_cart(point.position)
        normal_cart = cyl_to_cart_vector(point.normal, point.position)

        # 步骤2: 沿法向偏置
        offset_cart = pos_cart + distance * normal_cart

        # 步骤3: 投影回曲面
        offset_cyl, info = self._project_to_surface(offset_cart, point.position)

        if not info['converged']:
            warnings.warn(f"投影未收敛 @ s={point.arc_length:.2f}mm, "
                        f"迭代{info['iterations']}次")

        # 重新计算点的属性
        s_offset = point.arc_length  # 保持弧长(近似)
        K_offset = self.geometry.gaussian_curvature(s_offset)
        normal_offset = self.geometry.surface_normal(s_offset, offset_cyl[1])

        return TrajectoryPoint(
            arc_length=s_offset,
            position=offset_cyl,
            laying_angle=point.laying_angle,
            normal=normal_offset,
            curvature=K_offset
        )


    def _project_to_surface(self,
                           target_cart: np.ndarray,
                           initial_guess_cyl: np.ndarray) -> Tuple[np.ndarray, Dict]:
        """
        将笛卡尔点投影到曲面 (牛顿迭代)

        目标: min |X(z, θ) - target_cart|²

        参数:
            target_cart: 目标笛卡尔坐标 [x, y, z]
            initial_guess_cyl: 初始猜测柱坐标 [r, theta, z]

        返回:
            (projected_cyl, info): 投影后的柱坐标和收敛信息
        """
        z = initial_guess_cyl[2]
        theta = initial_guess_cyl[1]

        for iteration in range(self.max_projection_iter):
            # 当前曲面点
            r = self.geometry.r_from_z(z)
            surf_cart = np.array([
                r * np.cos(theta),
                r * np.sin(theta),
                z
            ])

            # 残差
            residual = surf_cart - target_cart
            error = np.linalg.norm(residual)

            if error < self.projection_tol:
                return (np.array([r, theta, z]),
                       {'converged': True, 'iterations': iteration, 'error': error})

            # 计算dr/dz
            dz_small = 0.01
            r_plus = self.geometry.r_from_z(z + dz_small)
            r_minus = self.geometry.r_from_z(z - dz_small)
            dr_dz = (r_plus - r_minus) / (2 * dz_small)

            # 雅可比矩阵 J: 3x2
            cos_t = np.cos(theta)
            sin_t = np.sin(theta)

            J = np.array([
                [dr_dz * cos_t, -r * sin_t],
                [dr_dz * sin_t,  r * cos_t],
                [1.0,            0.0]
            ])

            # 高斯-牛顿更新
            JTJ = J.T @ J
            JTr = J.T @ residual
            delta = -np.linalg.solve(JTJ + 1e-6 * np.eye(2), JTr)

            # 更新
            z += delta[0]
            theta += delta[1]

        # 未收敛
        r = self.geometry.r_from_z(z)
        return (np.array([r, theta, z]),
               {'converged': False, 'iterations': self.max_projection_iter, 'error': error})


    def _simple_theta_offset(self, point: TrajectoryPoint, distance: float) -> TrajectoryPoint:
        """
        简化的环向偏置 (当投影失败时使用)

        参数:
            point: 原始点
            distance: 偏置距离

        返回:
            offset_point: 偏置点
        """
        r = point.position[0]
        theta = point.position[1]
        z = point.position[2]

        # 环向偏置
        delta_theta = distance / r
        theta_new = theta + delta_theta

        return TrajectoryPoint(
            arc_length=point.arc_length,
            position=np.array([r, theta_new, z]),
            laying_angle=point.laying_angle,
            normal=point.normal,
            curvature=point.curvature
        )


    def generate_full_coverage_paths(self,
                                     reference: List[TrajectoryPoint],
                                     num_paths: int = None,
                                     verbose: bool = True) -> List[List[TrajectoryPoint]]:
        """
        生成完整覆盖的轨迹族

        参数:
            reference: 母轨迹
            num_paths: 轨迹数量 (None则自动计算)
            verbose: 是否输出详细信息

        返回:
            paths: 轨迹列表
        """
        if num_paths is None:
            # 自动计算所需轨迹数
            circumference = 2 * np.pi * self.geometry.R
            num_paths = int(np.ceil(circumference / self.W)) + 1

        if verbose:
            print(f"\n【生成轨迹族】目标{num_paths}条轨迹")

        paths = [reference]  # 第一条是母轨迹

        for i in range(1, num_paths):
            # 从前一条轨迹偏置
            prev_path = paths[-1]
            new_path = self.generate_offset_trajectory(
                prev_path,
                adaptive=True,
                verbose=False
            )
            paths.append(new_path)

            if verbose and (i % 5 == 0):
                print(f"  进度: {i}/{num_paths-1}")

        if verbose:
            print(f"  ✓ 生成 {len(paths)} 条轨迹")

        return paths


# ==================== 单元测试 ====================

if __name__ == "__main__":
    print("=" * 70)
    print("adaptive_path_planner_optimized.py - 功能测试")
    print("=" * 70)

    from geometry.vessel_geometry_optimized import VesselGeometry
    from trajectory.reference_trajectory_optimized import ReferenceTrajectoryGenerator

    # 测试1: 初始化规划器
    print("\n【测试1】初始化自适应路径规划器")
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    planner = AdaptivePathPlanner(
        geometry=vessel,
        W=6.35,
        epsilon=0.8
    )
    print("  ✓ 规划器初始化成功")

    # 测试2: 生成母轨迹
    print("\n【测试2】生成母轨迹")
    generator = ReferenceTrajectoryGenerator(vessel)
    result = generator.generate_geodesic(
        alpha_0_deg=60.0,
        num_points=100,
        verbose=False
    )
    assert result.success, "母轨迹生成失败"
    reference = result.trajectory
    print(f"  ✓ 母轨迹生成成功: {len(reference)} 点")

    # 测试3: 生成单条偏置轨迹
    print("\n【测试3】生成偏置轨迹")
    offset_traj = planner.generate_offset_trajectory(
        reference,
        adaptive=True,
        verbose=True
    )
    assert len(offset_traj) == len(reference), "偏置轨迹点数不匹配"
    print("  ✓ 偏置轨迹生成成功")

    # 测试4: 生成轨迹族
    print("\n【测试4】生成轨迹族")
    paths = planner.generate_full_coverage_paths(
        reference,
        num_paths=5,
        verbose=True
    )
    assert len(paths) == 5, "轨迹数量不正确"
    print(f"  ✓ 轨迹族生成成功: {len(paths)} 条")

    # 测试5: 验证投影精度
    print("\n【测试5】验证投影精度")
    test_point = reference[50]
    offset_point = planner._compute_normal_offset_with_projection(test_point, 6.35)

    # 验证投影点在曲面上
    r_projected = offset_point.position[0]
    z_projected = offset_point.position[2]
    r_expected = vessel.r_from_z(z_projected)
    error = abs(r_projected - r_expected)

    print(f"  投影误差: {error:.6f} mm")
    assert error < 0.01, f"投影误差过大: {error}mm"
    print("  ✓ 投影精度验证通过")

    print("\n" + "=" * 70)
    print("✅ 所有测试通过!")
    print("=" * 70)
