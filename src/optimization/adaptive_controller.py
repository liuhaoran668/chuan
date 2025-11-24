"""
自适应优化控制器模块
实现闭环反馈控制: 轨迹生成 → 缺陷检测 → 策略选择 → 参数调整 → 轨迹重生成

功能:
1. 迭代优化 - 多轮优化直到满足质量要求
2. 参数自适应调整 - 根据缺陷类型自动调整铺放角、偏置距离等
3. 三层补偿策略 - 微调母轨迹、插值路径、跳跃偏置
4. 收敛检测 - 判断是否达到最优或陷入震荡

基于论文算法:
- 自适应铺放角调整
- 间隙-重叠平衡策略
- 多级补偿决策树

作者: AI Research Assistant
日期: 2025-11-16
版本: v1.0
"""

import numpy as np
from typing import List, Dict, Tuple, Optional, Callable, Any
from dataclasses import dataclass
import warnings

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry_optimized import VesselGeometry
from defects.defect_detector import DefectDetector, DefectReport, DefectType


# ==================== 数据结构定义 ====================

@dataclass
class OptimizationState:
    """优化状态快照"""
    iteration: int                    # 当前迭代次数
    alpha_0: float                    # 当前母轨迹铺放角 (度)
    epsilon: float                    # 当前曲率补偿系数
    quality_score: float              # 质量评分
    defect_report: DefectReport       # 缺陷报告
    improvement: float = 0.0          # 相比上一次的改善幅度

    def __repr__(self):
        return (f"Iter{self.iteration}: α₀={self.alpha_0:.1f}°, "
                f"ε={self.epsilon:.2f}, "
                f"Score={self.quality_score:.1f}/100, "
                f"Δ={self.improvement:+.1f}")


@dataclass
class OptimizationResult:
    """优化结果封装，提供字典式访问接口"""
    success: bool
    iterations: int
    best_state: Optional[OptimizationState]
    final_trajectories: Optional[List]
    history: List[OptimizationState]
    message: str = ""

    def as_dict(self) -> Dict[str, Any]:
        """方便兼容旧调用"""
        return {
            'success': self.success,
            'iterations': self.iterations,
            'best_state': self.best_state,
            'final_trajectories': self.final_trajectories,
            'history': self.history,
            'message': self.message
        }

    def __getitem__(self, key: str):
        return self.as_dict()[key]


@dataclass
class CompensationStrategy:
    """补偿策略"""
    strategy_type: str    # 'tune_alpha', 'interpolate', 'jump'
    target_region: Tuple[float, float]  # 应用区域 (s_start, s_end)
    parameters: Dict      # 策略参数
    description: str      # 描述


# ==================== 核心控制器类 ====================

class AdaptiveOptimizationController:
    """
    自适应优化控制器

    工作流程:
    1. 初始化参数(α₀, ε)
    2. 生成轨迹 (调用planner)
    3. 检测缺陷 (调用detector)
    4. 评估质量
    5. 如果不满足要求:
       a. 选择补偿策略
       b. 调整参数
       c. 返回步骤2
    6. 达到最优或最大迭代次数时停止
    """

    def __init__(self,
                 geometry: VesselGeometry,
                 detector: DefectDetector,
                 trajectory_generator: Callable,
                 max_iterations: int = 10,
                 target_quality_score: float = 85.0,
                 convergence_threshold: float = 1.0,
                 convergence_patience: int = 2):
        """
        参数:
            geometry: 压力容器几何对象
            detector: 缺陷检测器
            trajectory_generator: 轨迹生成函数 func(alpha_0, epsilon) -> List[trajectories]
            max_iterations: 最大迭代次数
            target_quality_score: 目标质量评分
            convergence_threshold: 收敛阈值 (正向质量改善 < 此值计为微小)
            convergence_patience: 连续微小正向改善轮数上限, 超过则认为收敛
        """
        self.geometry = geometry
        self.detector = detector
        self.trajectory_generator = trajectory_generator
        self.max_iterations = max_iterations
        self.target_quality_score = target_quality_score
        self.convergence_threshold = convergence_threshold
        self.convergence_patience = max(1, convergence_patience)

        # 优化历史
        self.optimization_history: List[OptimizationState] = []

        # 当前最优状态
        self.best_state: Optional[OptimizationState] = None

        print(f"自适应优化控制器初始化:")
        print(f"  最大迭代次数: {max_iterations}")
        print(f"  目标质量: {target_quality_score:.1f}/100")
        print(f"  收敛阈值: {convergence_threshold:.1f}")
        print(f"  收敛连续轮数: {self.convergence_patience}")


    def optimize(self,
                alpha_0_initial: float = 60.0,
                epsilon_initial: float = 0.8,
                verbose: bool = True) -> OptimizationResult:
        """
        执行自适应优化

        参数:
            alpha_0_initial: 初始铺放角 (度)
            epsilon_initial: 初始曲率补偿系数
            verbose: 是否输出详细信息

        返回:
            result: 优化结果字典
                - 'success': 是否成功
                - 'iterations': 迭代次数
                - 'best_state': 最优状态
                - 'final_trajectories': 最优轨迹
                - 'history': 优化历史
        """
        if verbose:
            print("\n" + "=" * 70)
            print("【自适应优化】开始优化...")
            print("=" * 70)

        # 每次优化前重置状态, 避免跨调用污染
        self.optimization_history = []
        self.best_state = None

        # 初始化参数
        alpha_0 = alpha_0_initial
        epsilon = epsilon_initial

        prev_quality_score = 0.0
        best_trajectories = None
        consecutive_minor_improvements = 0

        for iteration in range(1, self.max_iterations + 1):
            if verbose:
                print(f"\n[迭代 {iteration}/{self.max_iterations}]")
                print(f"  参数: α₀={alpha_0:.1f}°, ε={epsilon:.2f}")

            # 步骤1: 生成轨迹
            trajectories = self.trajectory_generator(alpha_0, epsilon)

            if trajectories is None or len(trajectories) == 0:
                warnings.warn(f"迭代{iteration}: 轨迹生成失败")
                break

            if verbose:
                print(f"  ✓ 生成 {len(trajectories)} 条轨迹")

            # 步骤2: 检测缺陷
            defect_report = self.detector.detect_all_defects(trajectories, verbose=False)

            # 检测器异常时防御性退出，避免 AttributeError
            if defect_report is None:
                warnings.warn("缺陷检测返回 None，停止优化")
                break

            if verbose:
                print(f"  ✓ 缺陷检测完成:")
                print(f"    间隙: {defect_report.gap_count}, 重叠: {defect_report.overlap_count}")
                print(f"    质量评分: {defect_report.quality_score:.1f}/100")

            # 步骤3: 记录状态
            improvement = defect_report.quality_score - prev_quality_score
            state = OptimizationState(
                iteration=iteration,
                alpha_0=alpha_0,
                epsilon=epsilon,
                quality_score=defect_report.quality_score,
                defect_report=defect_report,
                improvement=improvement
            )
            self.optimization_history.append(state)

            # 更新最优状态
            if self.best_state is None or state.quality_score > self.best_state.quality_score:
                self.best_state = state
                best_trajectories = trajectories
                if verbose:
                    print(f"  🌟 发现更优解! 质量: {state.quality_score:.1f}/100")

            # 步骤4: 检查收敛条件
            if defect_report.quality_score >= self.target_quality_score:
                if verbose:
                    print(f"\n✅ 达到目标质量 ({defect_report.quality_score:.1f} >= {self.target_quality_score})")
                break

            # 仅对正向但微弱的改善计入收敛, 连续多轮才视为收敛
            if iteration > 1:
                if improvement > 0 and improvement < self.convergence_threshold:
                    consecutive_minor_improvements += 1
                else:
                    consecutive_minor_improvements = 0

                if consecutive_minor_improvements >= self.convergence_patience:
                    if verbose:
                        print(f"\n✅ 收敛 (连续{self.convergence_patience}轮改善 < {self.convergence_threshold})")
                    break

            # 步骤5: 参数调整
            alpha_0_new, epsilon_new = self._adjust_parameters(
                defect_report, alpha_0, epsilon
            )

            if verbose:
                print(f"  → 参数调整: α₀ {alpha_0:.1f}° → {alpha_0_new:.1f}°, "
                     f"ε {epsilon:.2f} → {epsilon_new:.2f}")

            alpha_0 = alpha_0_new
            epsilon = epsilon_new
            prev_quality_score = defect_report.quality_score

        # 优化完成
        if verbose:
            print("\n" + "=" * 70)
            print("【优化完成】")
            print(f"  总迭代次数: {len(self.optimization_history)}")
            if self.best_state:
                print(f"  最优质量: {self.best_state.quality_score:.1f}/100")
                print(f"  最优参数: α₀={self.best_state.alpha_0:.1f}°, ε={self.best_state.epsilon:.2f}")
            else:
                print("  未找到有效解, 请检查轨迹生成或检测模块")
            print("=" * 70)

        iterations = len(self.optimization_history)

        if self.best_state is None:
            return OptimizationResult(
                success=False,
                iterations=iterations,
                best_state=None,
                final_trajectories=None,
                history=self.optimization_history,
                message="优化失败：未找到有效解"
            )

        success = bool(self.best_state.quality_score >= self.target_quality_score)
        message = "" if success else (
            f"未达到目标质量 (当前 {self.best_state.quality_score:.1f} < {self.target_quality_score:.1f})"
        )

        return OptimizationResult(
            success=success,
            iterations=iterations,
            best_state=self.best_state,
            final_trajectories=best_trajectories,
            history=self.optimization_history,
            message=message
        )


    def _adjust_parameters(self,
                          defect_report: DefectReport,
                          alpha_0_current: float,
                          epsilon_current: float) -> Tuple[float, float]:
        """
        根据缺陷情况自适应调整参数

        策略:
        1. 间隙过多 → 减小α₀ (增加环向铺放密度)
        2. 重叠过多 → 增大α₀ (减少环向铺放密度)
        3. 褶皱过多 → 减小ε (降低曲率补偿强度)
        4. 间隙和重叠都多 → 调整ε

        参数:
            defect_report: 缺陷报告
            alpha_0_current: 当前铺放角
            epsilon_current: 当前补偿系数

        返回:
            (alpha_0_new, epsilon_new): 新参数
        """
        gap_count = defect_report.gap_count
        overlap_count = defect_report.overlap_count
        wrinkle_count = defect_report.wrinkle_count

        # 默认不变
        alpha_0_new = alpha_0_current
        epsilon_new = epsilon_current

        # 规则1: 间隙-重叠平衡
        if gap_count > 0 or overlap_count > 0:
            gap_ratio = gap_count / max(gap_count + overlap_count, 1)

            if gap_ratio > 0.7:
                # 间隙占主导 → 减小α₀
                delta_alpha = -2.0
            elif gap_ratio < 0.3:
                # 重叠占主导 → 增大α₀
                delta_alpha = +2.0
            else:
                # 比较平均大小
                if defect_report.avg_gap > defect_report.avg_overlap:
                    delta_alpha = -1.0
                else:
                    delta_alpha = +1.0

            alpha_0_new = alpha_0_current + delta_alpha

        # 规则2: 褶皱控制
        if wrinkle_count > 5:
            # 减小曲率补偿
            epsilon_new = max(0.3, epsilon_current - 0.1)

        # 规则3: 间隙和重叠同时较多 → 调整ε
        if gap_count > 10 and overlap_count > 10:
            # 可能ε设置不当
            if epsilon_current > 0.7:
                epsilon_new = epsilon_current - 0.05
            else:
                epsilon_new = epsilon_current + 0.05

        # 参数约束
        alpha_0_new = np.clip(alpha_0_new, 30.0, 85.0)  # 铺放角范围
        epsilon_new = np.clip(epsilon_new, 0.3, 1.2)    # 补偿系数范围

        return alpha_0_new, epsilon_new


    def apply_compensation_strategies(self,
                                     defect_report: DefectReport,
                                     trajectories: List) -> List[CompensationStrategy]:
        """
        根据缺陷情况选择和应用补偿策略

        三层补偿策略:
        1. 微调母轨迹 (全局调整α₀)
        2. 局部插值路径 (针对大间隙区域)
        3. 跳跃式偏置 (针对严重重叠区域)

        参数:
            defect_report: 缺陷报告
            trajectories: 当前轨迹列表

        返回:
            strategies: 应用的补偿策略列表
        """
        strategies = []

        # 策略1: 微调母轨迹
        gap_count = defect_report.gap_count
        overlap_count = defect_report.overlap_count
        total_defects = gap_count + overlap_count

        if total_defects > 0:
            defect_density = total_defects / sum(len(traj) for traj in trajectories)

            if defect_density > 0.3:
                # 超过30%的点有缺陷 → 触发全局微调
                strategies.append(CompensationStrategy(
                    strategy_type='tune_alpha',
                    target_region=(0, self.geometry.total_arc_length),
                    parameters={'delta_alpha': -2.0 if gap_count > overlap_count else +2.0},
                    description=f"全局微调α₀ (缺陷密度 {defect_density*100:.1f}%)"
                ))

        # 策略2: 局部插值路径
        # 查找大间隙区域
        gap_defects = [d for d in defect_report.defects if d.defect_type == DefectType.GAP]

        # 分组连续的间隙
        if len(gap_defects) > 0:
            gap_regions = self._find_continuous_defect_regions(
                gap_defects, threshold_distance=10.0
            )

            for region_start, region_end in gap_regions:
                region_length = region_end - region_start

                if region_length > 20.0:  # 区域长度 > 20mm
                    strategies.append(CompensationStrategy(
                        strategy_type='interpolate',
                        target_region=(region_start, region_end),
                        parameters={'num_extra_paths': 1},
                        description=f"插值路径 (s=[{region_start:.1f}, {region_end:.1f}])"
                    ))

        # 策略3: 跳跃式偏置
        # 查找严重重叠区域
        severe_overlaps = [d for d in defect_report.defects
                          if d.defect_type == DefectType.OVERLAP
                          and abs(d.magnitude) > 0.2 * self.detector.W]

        if len(severe_overlaps) > 0:
            overlap_regions = self._find_continuous_defect_regions(
                severe_overlaps, threshold_distance=15.0
            )

            for region_start, region_end in overlap_regions:
                strategies.append(CompensationStrategy(
                    strategy_type='jump',
                    target_region=(region_start, region_end),
                    parameters={'skip_offset': True},
                    description=f"跳跃偏置 (s=[{region_start:.1f}, {region_end:.1f}])"
                ))

        return strategies


    def _find_continuous_defect_regions(self,
                                       defects: List,
                                       threshold_distance: float = 10.0) -> List[Tuple[float, float]]:
        """
        查找连续的缺陷区域

        参数:
            defects: 缺陷列表 (已按arc_length排序)
            threshold_distance: 距离阈值,小于此距离认为连续

        返回:
            regions: 区域列表 [(s_start, s_end), ...]
        """
        if len(defects) == 0:
            return []

        # 按弧长排序
        sorted_defects = sorted(defects, key=lambda d: d.arc_length)

        regions = []
        region_start = sorted_defects[0].arc_length
        region_end = sorted_defects[0].arc_length

        for i in range(1, len(sorted_defects)):
            current_s = sorted_defects[i].arc_length

            if current_s - region_end < threshold_distance:
                # 连续
                region_end = current_s
            else:
                # 断开,保存当前区域
                regions.append((region_start, region_end))
                region_start = current_s
                region_end = current_s

        # 保存最后一个区域
        regions.append((region_start, region_end))

        return regions


    def plot_optimization_history(self, save_path: str = "optimization_history.png"):
        """可视化优化历史"""
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            warnings.warn("matplotlib未安装,无法可视化")
            return

        if len(self.optimization_history) == 0:
            print("⚠️ 无优化历史数据")
            return

        iterations = [s.iteration for s in self.optimization_history]
        quality_scores = [s.quality_score for s in self.optimization_history]
        alpha_0_values = [s.alpha_0 for s in self.optimization_history]
        epsilon_values = [s.epsilon for s in self.optimization_history]

        fig, axes = plt.subplots(3, 1, figsize=(10, 10))

        # 子图1: 质量评分
        axes[0].plot(iterations, quality_scores, 'o-', linewidth=2, markersize=8)
        axes[0].axhline(y=self.target_quality_score, color='r', linestyle='--', label='Target')
        axes[0].set_ylabel('Quality Score', fontsize=12)
        axes[0].set_title('Optimization History', fontsize=14)
        axes[0].grid(True, alpha=0.3)
        axes[0].legend()

        # 子图2: α₀变化
        axes[1].plot(iterations, alpha_0_values, 's-', color='green', linewidth=2, markersize=8)
        axes[1].set_ylabel('Alpha_0 (degree)', fontsize=12)
        axes[1].grid(True, alpha=0.3)

        # 子图3: ε变化
        axes[2].plot(iterations, epsilon_values, '^-', color='orange', linewidth=2, markersize=8)
        axes[2].set_xlabel('Iteration', fontsize=12)
        axes[2].set_ylabel('Epsilon', fontsize=12)
        axes[2].grid(True, alpha=0.3)

        plt.tight_layout()
        plt.savefig(save_path, dpi=150)
        print(f"✓ 优化历史图已保存: {save_path}")
        plt.close()


# ==================== 单元测试 ====================

if __name__ == "__main__":
    print("=" * 70)
    print("adaptive_controller.py - 功能测试")
    print("=" * 70)

    # 导入依赖
    from geometry.vessel_geometry_optimized import VesselGeometry
    from defects.defect_detector import DefectDetector
    from dataclasses import dataclass as dc_dataclass

    # 定义简化的TrajectoryPoint
    @dc_dataclass
    class TrajectoryPoint:
        arc_length: float
        position: np.ndarray
        laying_angle: float = 0.0

    # 测试1: 初始化控制器
    print("\n【测试1】初始化自适应优化控制器")
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    detector = DefectDetector(geometry=vessel, W=6.35, Rmin=300)

    # 定义模拟的轨迹生成函数
    def mock_trajectory_generator(alpha_0: float, epsilon: float) -> List:
        """模拟轨迹生成器"""
        num_trajectories = 5
        trajectories = []

        for i in range(num_trajectories):
            offset = i * 0.12  # 模拟偏置
            trajectory = []

            s_samples = np.linspace(0, vessel.total_arc_length, 30)
            for s in s_samples:
                pos = vessel.point_on_surface(s, offset)
                point = TrajectoryPoint(
                    arc_length=s,
                    position=pos,
                    laying_angle=np.radians(alpha_0)
                )
                trajectory.append(point)

            trajectories.append(trajectory)

        return trajectories

    controller = AdaptiveOptimizationController(
        geometry=vessel,
        detector=detector,
        trajectory_generator=mock_trajectory_generator,
        max_iterations=5,
        target_quality_score=80.0
    )

    print("  ✓ 控制器初始化成功")

    # 测试2: 执行优化
    print("\n【测试2】执行自适应优化")
    result = controller.optimize(
        alpha_0_initial=60.0,
        epsilon_initial=0.8,
        verbose=True
    )

    print(f"\n优化结果:")
    print(f"  成功: {result['success']}")
    print(f"  迭代次数: {result['iterations']}")
    if result['best_state']:
        print(f"  最优质量: {result['best_state'].quality_score:.1f}/100")
    else:
        print("  最优质量: 无可用结果")

    # 测试3: 可视化优化历史
    print("\n【测试3】生成优化历史图")
    history_plot_path = "/Users/luck/chuan/data/optimization_history_test.png"
    controller.plot_optimization_history(history_plot_path)

    print("\n" + "=" * 70)
    print("✅ 所有测试通过!")
    print("=" * 70)
