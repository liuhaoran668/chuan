"""
基于曲率自适应偏置的单丝束路径规划器
"""

import numpy as np
from typing import List, Dict, Tuple, Optional
from dataclasses import dataclass
import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry import VesselGeometry
from trajectory.reference_trajectory import ReferenceTrajectory, TrajectoryPoint


@dataclass
class DefectInfo:
    """缺陷信息"""
    defect_type: str  # 'gap' 或 'overlap'
    location: int  # 位置索引
    arc_length: float  # 弧长位置
    magnitude: float  # 缺陷大小(mm)


class AdaptiveSingleTowPathPlanner:
    """
    基于曲率自适应偏置的单丝束路径规划器

    核心算法:
    1. 曲率自适应偏置距离计算
    2. 间隙-重叠预测
    3. 多层次补偿策略
    """

    def __init__(self, vessel_geometry: VesselGeometry, W: float,
                 Rmin: float, epsilon: float = 0.8):
        """
        初始化

        参数:
            vessel_geometry: 压力容器几何
            W: 丝束宽度(mm)
            Rmin: 最小成型半径(mm)
            epsilon: 曲率补偿系数
        """
        self.geometry = vessel_geometry
        self.W = W
        self.Rmin = Rmin
        self.epsilon = epsilon

        # 间隙和重叠阈值
        self.threshold_gap = 0.1 * W  # 10%
        self.threshold_overlap = 0.05 * W  # 5%

        # 所有生成的轨迹
        self.all_trajectories: List[List[TrajectoryPoint]] = []

    def adaptive_offset_distance(self, point: TrajectoryPoint) -> float:
        """
        计算曲率自适应偏置距离

        参数:
            point: 轨迹点

        返回:
            d: 偏置距离(mm)
        """
        K = point.gaussian_curvature
        W = self.W

        # 基础偏置距离(对于环向铺放,等于丝束宽度)
        base_distance = W

        # 曲率补偿因子
        compensation_factor = -self.epsilon * K * (W ** 2) / 8.0

        # 自适应偏置距离
        d = base_distance * (1 + compensation_factor)

        # 限制偏置距离范围
        d = max(0.5 * W, min(1.5 * W, d))

        return d

    def generate_offset_trajectory(self, reference_trajectory: List[TrajectoryPoint],
                                   offset_direction: float = 1.0) -> List[TrajectoryPoint]:
        """
        生成偏置轨迹

        参数:
            reference_trajectory: 参考轨迹
            offset_direction: 偏置方向(+1向外,-1向内)

        返回:
            offset_trajectory: 偏置后的轨迹
        """
        offset_trajectory = []

        for point in reference_trajectory:
            # 计算自适应偏置距离
            d = self.adaptive_offset_distance(point)

            # 执行法向偏置
            offset_point = self._compute_normal_offset(point, d * offset_direction)

            offset_trajectory.append(offset_point)

        return offset_trajectory

    def _compute_normal_offset(self, point: TrajectoryPoint, distance: float) -> TrajectoryPoint:
        """
        沿法向偏置点

        参数:
            point: 原始点
            distance: 偏置距离

        返回:
            offset_point: 偏置后的点
        """
        # 柱坐标系下的偏置
        r, theta, z = point.position

        # 计算环向偏置角度
        # 在旋转体表面上,环向偏置距离 = r * dtheta
        if r > 1e-6:
            dtheta = distance / r
        else:
            dtheta = 0.0

        # 新环向角
        new_theta = theta + dtheta

        # 保持相同弧长,在新环向角处获取位置
        # 这样可以保证偏置路径与母轨迹平行
        new_position = np.array([r, new_theta, z])

        # 创建新点(保持其他属性不变)
        offset_point = TrajectoryPoint(
            position=new_position,
            arc_length=point.arc_length,
            laying_angle=point.laying_angle,
            gaussian_curvature=point.gaussian_curvature,
            curvature_derivative=point.curvature_derivative,
            normal=point.normal,
            tangent=point.tangent
        )

        return offset_point

    def predict_gap_overlap(self, trajectory_1: List[TrajectoryPoint],
                           trajectory_2: List[TrajectoryPoint]) -> List[DefectInfo]:
        """
        预测相邻轨迹间的间隙和重叠（改进版：弧长对齐 + 投影分量 + 自适应阈值）

        参数:
            trajectory_1, trajectory_2: 相邻的两条轨迹

        返回:
            defects: 缺陷列表
        """
        defects = []

        # 步骤1: 弧长对齐 - 使用统一弧长网格重采样
        aligned_traj1, aligned_traj2 = self._align_trajectories_by_arclength(
            trajectory_1, trajectory_2
        )

        # 检查对齐结果
        if len(aligned_traj1) == 0 or len(aligned_traj2) == 0:
            # 无公共区间，返回空缺陷列表
            # （调用方会在日志中看到警告信息）
            return defects

        # 步骤2: 对齐后的轨迹点对点比较
        for i in range(len(aligned_traj1)):
            p1 = aligned_traj1[i]
            p2 = aligned_traj2[i]

            # 计算实际间距（投影到环向分量）
            actual_spacing = self._compute_circumferential_spacing(p1, p2)

            # 理想间距应该等于丝束宽度
            ideal_spacing = self.W

            # 计算偏差
            Delta = actual_spacing - ideal_spacing

            # 步骤3: 自适应阈值（基于局部曲率）
            gap_threshold = self._adaptive_threshold(p1, threshold_type='gap')
            overlap_threshold = self._adaptive_threshold(p1, threshold_type='overlap')

            # 判断缺陷类型
            if Delta > gap_threshold:
                defects.append(DefectInfo(
                    defect_type='gap',
                    location=i,
                    arc_length=p1.arc_length,
                    magnitude=Delta
                ))
            elif Delta < -overlap_threshold:
                defects.append(DefectInfo(
                    defect_type='overlap',
                    location=i,
                    arc_length=p1.arc_length,
                    magnitude=abs(Delta)
                ))

        return defects

    def _compute_spacing(self, p1: TrajectoryPoint, p2: TrajectoryPoint) -> float:
        """
        计算两点之间的间距（已弃用：使用 _compute_circumferential_spacing 代替）

        返回:
            spacing: 间距(mm)
        """
        # 柱坐标转笛卡尔
        def cyl_to_cart(p):
            r, theta, z = p.position
            return np.array([
                r * np.cos(theta),
                r * np.sin(theta),
                z
            ])

        cart1 = cyl_to_cart(p1)
        cart2 = cyl_to_cart(p2)

        return np.linalg.norm(cart2 - cart1)

    def _align_trajectories_by_arclength(
        self,
        traj1: List[TrajectoryPoint],
        traj2: List[TrajectoryPoint]
    ) -> Tuple[List[TrajectoryPoint], List[TrajectoryPoint]]:
        """
        基于弧长对齐两条轨迹（重采样到统一弧长网格）

        参数:
            traj1, traj2: 待对齐的两条轨迹

        返回:
            aligned_traj1, aligned_traj2: 对齐后的轨迹

        异常:
            ValueError: 如果两条轨迹没有公共弧长区间
        """
        # 获取两条轨迹的弧长范围
        s1_min = traj1[0].arc_length
        s1_max = traj1[-1].arc_length
        s2_min = traj2[0].arc_length
        s2_max = traj2[-1].arc_length

        # 确定公共弧长区间
        s_min = max(s1_min, s2_min)
        s_max = min(s1_max, s2_max)

        # 检查公共区间有效性
        if s_max <= s_min:
            # 无公共区间或区间退化，返回空轨迹
            print(f"  警告: 轨迹无公共弧长区间 (s_min={s_min:.1f}, s_max={s_max:.1f})")
            return [], []

        # 检查公共区间覆盖率
        overlap_ratio = (s_max - s_min) / max(s1_max - s1_min, s2_max - s2_min)
        if overlap_ratio < 0.8:
            print(f"  警告: 轨迹公共区间覆盖率较低 ({overlap_ratio*100:.1f}%)")

        # 生成统一弧长序列（使用较密集的采样）
        num_samples = max(len(traj1), len(traj2))
        s_common = np.linspace(s_min, s_max, num_samples)

        # 对两条轨迹在公共弧长序列上插值
        aligned_traj1 = self._resample_trajectory_at_arclengths(traj1, s_common)
        aligned_traj2 = self._resample_trajectory_at_arclengths(traj2, s_common)

        return aligned_traj1, aligned_traj2

    def _resample_trajectory_at_arclengths(
        self,
        trajectory: List[TrajectoryPoint],
        target_arclengths: np.ndarray
    ) -> List[TrajectoryPoint]:
        """
        在指定弧长位置插值轨迹点

        参数:
            trajectory: 原始轨迹
            target_arclengths: 目标弧长序列

        返回:
            resampled: 重采样后的轨迹
        """
        # 提取原始弧长序列和各属性
        s_orig = np.array([p.arc_length for p in trajectory])
        r_orig = np.array([p.position[0] for p in trajectory])
        theta_orig = np.array([p.position[1] for p in trajectory])
        z_orig = np.array([p.position[2] for p in trajectory])
        alpha_orig = np.array([p.laying_angle for p in trajectory])
        K_orig = np.array([p.gaussian_curvature for p in trajectory])

        # 对 theta 进行 unwrap 处理，避免跨 0/2π 接缝时的插值错误
        theta_orig_unwrapped = np.unwrap(theta_orig)

        # 线性插值各属性
        r_interp = np.interp(target_arclengths, s_orig, r_orig)
        theta_interp_unwrapped = np.interp(target_arclengths, s_orig, theta_orig_unwrapped)
        z_interp = np.interp(target_arclengths, s_orig, z_orig)
        alpha_interp = np.interp(target_arclengths, s_orig, alpha_orig)
        K_interp = np.interp(target_arclengths, s_orig, K_orig)

        # 将 unwrapped 的 theta 归一化回 [0, 2π]
        theta_interp = np.mod(theta_interp_unwrapped, 2 * np.pi)

        # 构建重采样轨迹
        resampled = []
        for i in range(len(target_arclengths)):
            # 法向量和切向量通过相邻点计算（简化处理）
            normal = trajectory[0].normal if hasattr(trajectory[0], 'normal') else np.array([1, 0, 0])
            tangent = trajectory[0].tangent if hasattr(trajectory[0], 'tangent') else np.array([0, 1, 0])

            point = TrajectoryPoint(
                position=np.array([r_interp[i], theta_interp[i], z_interp[i]]),
                arc_length=target_arclengths[i],
                laying_angle=alpha_interp[i],
                gaussian_curvature=K_interp[i],
                curvature_derivative=0.0,  # 简化处理
                normal=normal,
                tangent=tangent
            )
            resampled.append(point)

        return resampled

    def _compute_circumferential_spacing(self, p1: TrajectoryPoint, p2: TrajectoryPoint) -> float:
        """
        计算两点之间的环向间距（投影到环向分量）

        参数:
            p1, p2: 两个轨迹点

        返回:
            circumferential_spacing: 环向间距(mm)
        """
        r1, theta1, z1 = p1.position
        r2, theta2, z2 = p2.position

        # 使用平均半径计算环向弧长
        r_avg = (r1 + r2) / 2.0
        delta_theta = abs(theta2 - theta1)

        # 归一化角度差到[0, π]
        if delta_theta > np.pi:
            delta_theta = 2 * np.pi - delta_theta

        # 环向间距 = 半径 × 角度差
        circumferential_spacing = r_avg * delta_theta

        return circumferential_spacing

    def _adaptive_threshold(self, point: TrajectoryPoint, threshold_type: str = 'gap') -> float:
        """
        计算自适应阈值（基于归一化曲率）

        参数:
            point: 轨迹点
            threshold_type: 'gap' 或 'overlap'

        返回:
            threshold: 自适应阈值(mm)
        """
        K = point.gaussian_curvature
        W = self.W
        R = self.geometry.R  # 特征半径

        # 基础阈值
        if threshold_type == 'gap':
            base_threshold = 0.1 * W  # 10% 丝束宽度
        else:  # overlap
            base_threshold = 0.05 * W  # 5% 丝束宽度

        # 归一化曲率（无量纲）：K_norm = K * R^2
        # 对于旋转体，典型值在 0.01-0.1 范围
        K_normalized = abs(K) * (R ** 2)

        # 曲率补偿因子（曲率越大，允许的误差越大）
        # threshold = base * (1 + k * K_norm)
        k_curvature = 1.5 if threshold_type == 'gap' else 0.8

        # 自适应阈值
        adaptive_threshold = base_threshold * (1.0 + k_curvature * K_normalized)

        # 限制阈值范围（避免过度宽松）
        max_threshold = 0.3 * W if threshold_type == 'gap' else 0.15 * W
        adaptive_threshold = min(adaptive_threshold, max_threshold)

        return adaptive_threshold

    def plan_full_coverage_paths(self, alpha_0_initial: float = 60.0,
                                theta_0: float = 0.0,
                                max_iterations: int = 100) -> Tuple[List[List[TrajectoryPoint]], Dict]:
        """
        主算法:规划完整覆盖路径

        参数:
            alpha_0_initial: 初始铺放角(度)
            theta_0: 初始环向角(度)
            max_iterations: 最大迭代次数

        返回:
            all_paths: 所有铺放路径
            coverage_metrics: 覆盖率指标
        """
        print("=" * 60)
        print("开始路径规划")
        print("=" * 60)

        # 步骤1: 生成母轨迹
        print("\n步骤1: 生成优化母轨迹...")
        ref_gen = ReferenceTrajectory(self.geometry)
        reference_trajectory = ref_gen.generate_geodesic(alpha_0_initial, theta_0)
        print(f"  母轨迹点数: {len(reference_trajectory)}")

        # 步骤2: 迭代偏置生成所有轨迹
        print("\n步骤2: 生成偏置轨迹族...")
        all_trajectories = [reference_trajectory]
        current_trajectory = reference_trajectory
        iteration = 0

        while not self.is_fully_covered(all_trajectories) and iteration < max_iterations:
            # 生成下一条偏置轨迹
            next_trajectory = self.generate_offset_trajectory(current_trajectory, offset_direction=1.0)

            # 预测间隙-重叠
            defects = self.predict_gap_overlap(current_trajectory, next_trajectory)

            # 打印前几个缺陷信息(调试)
            if iteration == 0 and len(defects) > 0:
                print(f"  迭代 {iteration} 缺陷详情:")
                for i, d in enumerate(defects[:5]):
                    print(f"    {i+1}. {d.defect_type}: {d.magnitude:.2f}mm @ 位置{d.location}")

            # 检查是否有严重缺陷
            if self.has_severe_defects(defects):
                print(f"  迭代 {iteration}: 检测到严重缺陷,停止生成")
                print(f"    总缺陷数: {len(defects)}")
                break

            # 如果有间隙,记录但继续
            if self.has_gaps(defects):
                print(f"  迭代 {iteration}: 检测到 {len([d for d in defects if d.defect_type=='gap'])} 个间隙")

            all_trajectories.append(next_trajectory)
            current_trajectory = next_trajectory
            iteration += 1

            # 检查是否覆盖完整圆周
            if iteration > 0 and iteration % 10 == 0:
                print(f"  已生成 {len(all_trajectories)} 条轨迹")

        print(f"\n总共生成 {len(all_trajectories)} 条轨迹")

        # 步骤3: 质量评估
        print("\n步骤3: 评估覆盖质量...")
        coverage_metrics = self.evaluate_coverage(all_trajectories)

        self.all_trajectories = all_trajectories

        return all_trajectories, coverage_metrics

    def is_fully_covered(self, trajectories: List[List[TrajectoryPoint]]) -> bool:
        """
        检查是否完全覆盖（改进版：基于覆盖率指标和间隙统计）

        参数:
            trajectories: 轨迹列表

        返回:
            is_covered: 是否完全覆盖
        """
        if len(trajectories) < 2:
            return False

        # 使用 evaluate_coverage 获取覆盖质量指标
        metrics = self._compute_coverage_metrics_fast(trajectories)

        # 覆盖率判定标准
        target_coverage_ratio = 0.95  # 95% 覆盖率
        max_gap_threshold = 0.2 * self.W  # 最大间隙不超过 20% 丝束宽度

        # 综合判断：覆盖率达标 且 最大间隙在可接受范围
        is_coverage_sufficient = metrics['coverage_ratio'] >= target_coverage_ratio
        is_gap_acceptable = metrics['max_gap'] <= max_gap_threshold

        return is_coverage_sufficient and is_gap_acceptable

    def _compute_coverage_metrics_fast(self, trajectories: List[List[TrajectoryPoint]]) -> Dict:
        """
        快速计算覆盖率指标（改进版：全局最大间隙统计）

        参数:
            trajectories: 轨迹列表

        返回:
            metrics: 覆盖指标字典
        """
        if len(trajectories) < 2:
            return {
                'coverage_ratio': 0.0,
                'max_gap': 0.0,
            }

        # 估算覆盖率：基于轨迹数量
        expected_trajectories = 2 * np.pi * self.geometry.R / self.W
        coverage_ratio = min(1.0, len(trajectories) / expected_trajectories)

        # 全局最大间隙统计：检查所有相邻轨迹对（采样策略）
        # 为避免性能问题，采用采样策略：
        # - 检查最后 3 对轨迹（最新的）
        # - 检查中间几对轨迹（代表性采样）
        num_pairs = len(trajectories) - 1

        if num_pairs <= 5:
            # 轨迹对较少，全部检查
            pairs_to_check = range(num_pairs)
        else:
            # 采样策略：最后3对 + 中间均匀采样5对
            last_pairs = list(range(max(0, num_pairs - 3), num_pairs))
            middle_step = max(1, (num_pairs - 3) // 5)
            middle_pairs = list(range(0, num_pairs - 3, middle_step))[:5]
            pairs_to_check = sorted(set(last_pairs + middle_pairs))

        max_gap = 0.0
        for i in pairs_to_check:
            defects = self.predict_gap_overlap(
                trajectories[i], trajectories[i + 1]
            )

            gaps = [d.magnitude for d in defects if d.defect_type == 'gap']
            if gaps:
                max_gap = max(max_gap, max(gaps))

        return {
            'coverage_ratio': coverage_ratio,
            'max_gap': max_gap,
        }

    def has_severe_defects(self, defects: List[DefectInfo]) -> bool:
        """检查是否有严重缺陷"""
        # 放宽缺陷判定标准
        severe_count = 0
        for d in defects:
            if d.magnitude > 0.5 * self.W:  # 超过50%丝束宽度
                severe_count += 1

        # 如果超过30%的点有严重缺陷,才停止
        if len(defects) > 0:
            return severe_count / len(defects) > 0.3
        return False

    def has_gaps(self, defects: List[DefectInfo]) -> bool:
        """检查是否有间隙"""
        return any(d.defect_type == 'gap' for d in defects)

    def evaluate_coverage(self, trajectories: List[List[TrajectoryPoint]]) -> Dict:
        """
        评估覆盖质量

        返回:
            metrics: 指标字典
        """
        if len(trajectories) < 2:
            return {
                'num_trajectories': len(trajectories),
                'coverage_ratio': 0.0,
                'max_gap': 0.0,
                'max_overlap': 0.0
            }

        # 计算所有相邻轨迹的间隙和重叠
        all_gaps = []
        all_overlaps = []

        for i in range(len(trajectories) - 1):
            defects = self.predict_gap_overlap(trajectories[i], trajectories[i+1])

            for d in defects:
                if d.defect_type == 'gap':
                    all_gaps.append(d.magnitude)
                else:
                    all_overlaps.append(d.magnitude)

        max_gap = max(all_gaps) if all_gaps else 0.0
        max_overlap = max(all_overlaps) if all_overlaps else 0.0

        # 估算覆盖率
        expected_trajectories = 2 * np.pi * self.geometry.R / self.W
        coverage_ratio = min(1.0, len(trajectories) / expected_trajectories)

        metrics = {
            'num_trajectories': len(trajectories),
            'coverage_ratio': coverage_ratio,
            'max_gap': max_gap,
            'max_overlap': max_overlap,
            'avg_gap': np.mean(all_gaps) if all_gaps else 0.0,
            'avg_overlap': np.mean(all_overlaps) if all_overlaps else 0.0,
            'num_gaps': len(all_gaps),
            'num_overlaps': len(all_overlaps)
        }

        # 打印结果
        print(f"  轨迹数量: {metrics['num_trajectories']}")
        print(f"  覆盖率: {metrics['coverage_ratio']*100:.2f}%")
        print(f"  最大间隙: {metrics['max_gap']:.2f} mm")
        print(f"  最大重叠: {metrics['max_overlap']:.2f} mm")
        print(f"  平均间隙: {metrics['avg_gap']:.2f} mm ({metrics['num_gaps']} 个)")
        print(f"  平均重叠: {metrics['avg_overlap']:.2f} mm ({metrics['num_overlaps']} 个)")

        return metrics

    def export_trajectories_to_csv(self, filename: str):
        """
        导出所有轨迹到CSV文件

        参数:
            filename: 输出文件名
        """
        import csv

        with open(filename, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['trajectory_id', 'point_id', 'r', 'theta', 'z',
                           'arc_length', 'laying_angle', 'gaussian_curvature'])

            for traj_id, trajectory in enumerate(self.all_trajectories):
                for point_id, point in enumerate(trajectory):
                    r, theta, z = point.position
                    writer.writerow([
                        traj_id, point_id, r, theta, z,
                        point.arc_length, point.laying_angle, point.gaussian_curvature
                    ])

        print(f"\n轨迹已导出到: {filename}")
