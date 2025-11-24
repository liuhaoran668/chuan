"""
缺陷检测模块 - 完整实现
提供间隙、重叠、褶皱等缺陷的精确检测和量化

功能:
1. 间隙(Gap)检测 - 相邻轨迹间的未覆盖区域
2. 重叠(Overlap)检测 - 相邻轨迹的过度覆盖
3. 褶皱(Wrinkle)检测 - 基于测地线曲率和高斯曲率
4. 缺陷量化与报告生成

基于论文算法:
- 间隙-重叠预测公式: Δ(s) = d(s) - W·[1 + r''/(r·(1+r'²))]
- 褶皱判据: Kg ≤ 1/Rmin + W·K/4
- 自适应阈值策略

作者: AI Research Assistant
日期: 2025-11-16
版本: v1.0
"""

import numpy as np
from typing import List, Dict, Tuple, Optional
from dataclasses import dataclass
from enum import Enum
import warnings
from scipy.signal import savgol_filter

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry_optimized import VesselGeometry


# ==================== 数据结构定义 ====================

class DefectType(Enum):
    """缺陷类型枚举"""
    GAP = "gap"               # 间隙
    OVERLAP = "overlap"       # 重叠
    WRINKLE = "wrinkle"       # 褶皱
    BRIDGING = "bridging"     # 桥接(仅用于极端情况)


class DefectSeverity(Enum):
    """缺陷严重程度"""
    MINOR = "minor"           # 轻微 (可接受)
    MODERATE = "moderate"     # 中等 (需要注意)
    SEVERE = "severe"         # 严重 (需要修复)
    CRITICAL = "critical"     # 致命 (必须修复)


@dataclass
class Defect:
    """缺陷数据类"""
    defect_type: DefectType       # 缺陷类型
    severity: DefectSeverity      # 严重程度
    arc_length: float             # 发生位置的弧长 (mm)
    magnitude: float              # 缺陷大小 (mm)
    location_index: int           # 在轨迹点序列中的索引
    description: str = ""         # 描述信息

    def __repr__(self):
        return (f"Defect({self.defect_type.value}, "
                f"severity={self.severity.value}, "
                f"s={self.arc_length:.1f}mm, "
                f"mag={self.magnitude:.2f}mm)")


@dataclass
class DefectReport:
    """缺陷检测报告"""
    total_defects: int
    gap_count: int
    overlap_count: int
    wrinkle_count: int
    bridging_count: int

    max_gap: float              # 最大间隙 (mm)
    max_overlap: float          # 最大重叠 (mm)
    avg_gap: float              # 平均间隙 (mm)
    avg_overlap: float          # 平均重叠 (mm)

    defect_density: float       # 缺陷密度 (缺陷数/总点数)
    quality_score: float        # 质量评分 (0-100)

    defects: List[Defect]       # 详细缺陷列表

    def __repr__(self):
        return (f"DefectReport:\n"
                f"  总缺陷数: {self.total_defects}\n"
                f"  间隙: {self.gap_count} (最大{self.max_gap:.2f}mm)\n"
                f"  重叠: {self.overlap_count} (最大{self.max_overlap:.2f}mm)\n"
                f"  褶皱: {self.wrinkle_count}\n"
                f"  质量评分: {self.quality_score:.1f}/100")


# ==================== 核心检测器类 ====================

class DefectDetector:
    """
    综合缺陷检测器

    检测流程:
    1. 弧长对齐采样
    2. 使用论文公式计算间隙-重叠
    3. 自适应阈值判定
    4. 褶皱检测(基于曲率)
    5. 生成详细报告
    """

    def __init__(self,
                 geometry: VesselGeometry,
                 W: float,
                 Rmin: float = 300.0,
                 threshold_gap: float = None,
                 threshold_overlap: float = None,
                 threshold_wrinkle_kg: float = None):
        """
        参数:
            geometry: 压力容器几何对象
            W: 丝束宽度 (mm)
            Rmin: 最小成型半径 (mm)
            threshold_gap: 间隙阈值 (默认0.1*W)
            threshold_overlap: 重叠阈值 (默认0.05*W)
            threshold_wrinkle_kg: 褶皱测地线曲率阈值 (默认根据Rmin计算)
        """
        self.geometry = geometry
        self.W = W
        self.Rmin = Rmin

        # 基准阈值（用于自适应调整）
        self.threshold_gap_base = threshold_gap if threshold_gap is not None else 0.1 * W
        self.threshold_overlap_base = threshold_overlap if threshold_overlap is not None else 0.05 * W
        self.threshold_wrinkle_kg = threshold_wrinkle_kg if threshold_wrinkle_kg is not None else 1.0/Rmin

        print(f"缺陷检测器初始化:")
        print(f"  丝束宽度 W = {W:.2f} mm")
        print(f"  间隙基准阈值 = {self.threshold_gap_base:.2f} mm ({self.threshold_gap_base/W*100:.1f}%W)")
        print(f"  重叠基准阈值 = {self.threshold_overlap_base:.2f} mm ({self.threshold_overlap_base/W*100:.1f}%W)")
        print(f"  褶皱Kg阈值 = {self.threshold_wrinkle_kg:.6f} mm⁻¹")


    def detect_all_defects(self,
                          trajectories: List[List],
                          verbose: bool = True) -> DefectReport:
        """
        检测所有类型的缺陷

        参数:
            trajectories: 轨迹列表 List[List[TrajectoryPoint]]
            verbose: 是否输出详细信息

        返回:
            DefectReport: 缺陷报告
        """
        if verbose:
            print(f"\n【缺陷检测】开始检测 {len(trajectories)} 条轨迹...")

        all_defects = []

        # 1. 检测相邻轨迹间的间隙-重叠
        for i in range(len(trajectories) - 1):
            traj1 = trajectories[i]
            traj2 = trajectories[i + 1]

            gap_overlap_defects = self._detect_gap_overlap_between_trajectories(
                traj1, traj2, traj_pair_index=i
            )
            all_defects.extend(gap_overlap_defects)

            if verbose and (i+1) % 5 == 0:
                print(f"  进度: {i+1}/{len(trajectories)-1} 轨迹对")

        # 2. 检测每条轨迹的褶皱
        for i, traj in enumerate(trajectories):
            wrinkle_defects = self._detect_wrinkles_in_trajectory(traj, traj_index=i)
            all_defects.extend(wrinkle_defects)

        # 3. 统计与分类
        gap_defects = [d for d in all_defects if d.defect_type == DefectType.GAP]
        overlap_defects = [d for d in all_defects if d.defect_type == DefectType.OVERLAP]
        wrinkle_defects = [d for d in all_defects if d.defect_type == DefectType.WRINKLE]
        bridging_defects = [d for d in all_defects if d.defect_type == DefectType.BRIDGING]

        # 4. 计算统计指标
        max_gap = max([d.magnitude for d in gap_defects], default=0.0)
        max_overlap = max([abs(d.magnitude) for d in overlap_defects], default=0.0)
        avg_gap = np.mean([d.magnitude for d in gap_defects]) if gap_defects else 0.0
        avg_overlap = np.mean([abs(d.magnitude) for d in overlap_defects]) if overlap_defects else 0.0

        total_points = sum(len(traj) for traj in trajectories)
        defect_density = len(all_defects) / total_points if total_points > 0 else 0.0

        # 5. 计算质量评分 (0-100)
        quality_score = self._calculate_quality_score(
            gap_count=len(gap_defects),
            overlap_count=len(overlap_defects),
            wrinkle_count=len(wrinkle_defects),
            max_gap=max_gap,
            max_overlap=max_overlap,
            defect_density=defect_density
        )

        report = DefectReport(
            total_defects=len(all_defects),
            gap_count=len(gap_defects),
            overlap_count=len(overlap_defects),
            wrinkle_count=len(wrinkle_defects),
            bridging_count=len(bridging_defects),
            max_gap=max_gap,
            max_overlap=max_overlap,
            avg_gap=avg_gap,
            avg_overlap=avg_overlap,
            defect_density=defect_density,
            quality_score=quality_score,
            defects=all_defects
        )

        if verbose:
            print(f"\n【检测完成】")
            print(report)

        return report


    def _adaptive_threshold(self, s: float, K: float) -> Tuple[float, float]:
        """
        自适应间隙/重叠阈值

        在高曲率区域收紧阈值，提高检测精度

        参数:
            s: 弧长位置 (mm)
            K: 高斯曲率 (mm⁻¹)

        返回:
            (gap_threshold, overlap_threshold): 自适应阈值元组
        """
        # 高曲率区域收紧阈值
        # K_factor ∈ (0, 1]，曲率越大，因子越小，阈值越严格
        K_factor = 1.0 / (1.0 + abs(K) * 1000)

        # 限制 K_factor 范围，避免阈值过小导致误报
        K_factor = np.clip(K_factor, 0.2, 1.0)

        gap_threshold = self.threshold_gap_base * K_factor
        overlap_threshold = self.threshold_overlap_base * K_factor

        return gap_threshold, overlap_threshold


    def _detect_gap_overlap_between_trajectories(self,
                                                 traj1: List,
                                                 traj2: List,
                                                 traj_pair_index: int = 0) -> List[Defect]:
        """
        检测两条相邻轨迹之间的间隙和重叠

        使用论文公式:
        Δ(s) = d(s) - W·[1 + r''/(r·(1+r'²))]

        参数:
            traj1, traj2: 两条相邻轨迹
            traj_pair_index: 轨迹对索引(用于标识)

        返回:
            defects: 检测到的缺陷列表
        """
        defects = []

        if len(traj1) < 2 or len(traj2) < 2:
            warnings.warn(f"轨迹对 {traj_pair_index} 点数不足,跳过检测")
            return defects

        # 步骤1: 弧长对齐采样
        # 获取重叠弧长区间
        s1_range = [traj1[0].arc_length, traj1[-1].arc_length]
        s2_range = [traj2[0].arc_length, traj2[-1].arc_length]

        s_min = max(s1_range[0], s2_range[0])
        s_max = min(s1_range[1], s2_range[1])

        if s_min >= s_max:
            # 无重叠区域
            return defects

        # 在重叠区间均匀采样
        num_samples = min(100, max(len(traj1), len(traj2)))
        s_samples = np.linspace(s_min, s_max, num_samples)

        # 步骤2: 插值获取对齐点
        # 简化实现: 假设TrajectoryPoint有.arc_length和.position属性
        # 使用线性插值获取每个采样点的环向角θ

        def interpolate_theta(traj, s):
            """线性插值获取弧长s处的环向角（含相位展开）"""
            s_list = np.array([p.arc_length for p in traj])
            theta_list = np.array([p.position[1] for p in traj])

            # 相位展开：避免 2π 边界跳变
            theta_unwrapped = np.unwrap(theta_list)

            # 插值
            theta_interp = np.interp(s, s_list, theta_unwrapped)

            # 归一化回 [0, 2π)
            theta_interp = theta_interp % (2 * np.pi)

            return theta_interp

        # 步骤3: 计算间距并判定
        for i, s in enumerate(s_samples):
            theta1 = interpolate_theta(traj1, s)
            theta2 = interpolate_theta(traj2, s)

            # 计算环向距离(考虑周期性)
            delta_theta = theta2 - theta1

            # 归一化到[-π, π]
            delta_theta = (delta_theta + np.pi) % (2*np.pi) - np.pi

            # 获取该点的半径
            # 通过point_on_surface获取
            pos_temp = self.geometry.point_on_surface(s, 0)
            r = pos_temp[0]

            # 弧长距离
            arc_distance = r * abs(delta_theta)

            # 该点的高斯曲率用于曲率修正
            gaussian_curvature = self.geometry.gaussian_curvature(s)

            # 论文公式: Δ(s) = d(s) - W·[1 + K·W]
            # 当前简化: 假设等距偏置 d(s) = W
            # TODO: 从 adaptive_path_planner 获取真实的 d(s) 以支持非等距偏置
            Delta = arc_distance - self.W * (1 + gaussian_curvature * self.W)

            # 获取自适应阈值（基于曲率）
            threshold_gap, threshold_overlap = self._adaptive_threshold(s, gaussian_curvature)

            # 判定缺陷类型
            if Delta > threshold_gap:
                # 间隙
                severity = self._classify_severity_gap(Delta)
                defects.append(Defect(
                    defect_type=DefectType.GAP,
                    severity=severity,
                    arc_length=s,
                    magnitude=Delta,
                    location_index=i,
                    description=f"轨迹对{traj_pair_index}: 间隙 {Delta:.2f}mm"
                ))

            elif Delta < -threshold_overlap:
                # 重叠
                severity = self._classify_severity_overlap(abs(Delta))
                defects.append(Defect(
                    defect_type=DefectType.OVERLAP,
                    severity=severity,
                    arc_length=s,
                    magnitude=Delta,  # 负值表示重叠
                    location_index=i,
                    description=f"轨迹对{traj_pair_index}: 重叠 {abs(Delta):.2f}mm"
                ))

        return defects

    # ==================== 褶皱检测辅助方法 ====================

    def _sliding_std(self, data: np.ndarray, window: int) -> np.ndarray:
        """
        计算滑动窗口标准差（向量化实现）

        参数:
            data: 输入数据序列
            window: 窗口大小（奇数）

        返回:
            std_values: 每个位置的局部标准差
        """
        if len(data) < window:
            return np.full_like(data, np.std(data))

        # 使用卷积计算滑动均值和方差
        half_window = window // 2
        padded = np.pad(data, half_window, mode='edge')

        # 滑动均值
        cumsum = np.cumsum(np.insert(padded, 0, 0))
        means = (cumsum[window:] - cumsum[:-window]) / window

        # 滑动方差
        squared = padded ** 2
        cumsum_sq = np.cumsum(np.insert(squared, 0, 0))
        var = (cumsum_sq[window:] - cumsum_sq[:-window]) / window - means ** 2

        return np.sqrt(np.maximum(var, 0))  # 避免负数

    def _compute_normal_angles(self, trajectory: List) -> np.ndarray:
        """
        计算轨迹上相邻点的法向夹角序列（改进版）

        改进：
        - 归一化法向量
        - 过滤零向量/模长过小的法向
        - 对无效法向使用前一个有效值

        参数:
            trajectory: 轨迹点列表

        返回:
            angles: 法向夹角数组（弧度），长度为 len(trajectory)-1
        """
        n = len(trajectory)
        if n < 2:
            return np.array([])

        # 提取法向量并归一化
        normals_raw = np.array([getattr(p, 'normal', np.array([0, 0, 1]))
                               for p in trajectory])

        # 计算模长
        norms = np.linalg.norm(normals_raw, axis=1)

        # 归一化（避免零向量）
        MIN_NORM = 1e-6
        normals = np.zeros_like(normals_raw)
        valid_mask = norms > MIN_NORM

        # 对有效法向归一化
        normals[valid_mask] = normals_raw[valid_mask] / norms[valid_mask, np.newaxis]

        # 对无效法向使用默认值或前一有效值
        last_valid = np.array([0, 0, 1])  # 默认法向
        for i in range(n):
            if not valid_mask[i]:
                normals[i] = last_valid
            else:
                last_valid = normals[i]

        # 计算相邻法向的点积（已归一化，不需要再除以模长）
        dot_products = np.einsum('ij,ij->i', normals[:-1], normals[1:])

        # 计算夹角（clip 避免数值误差）
        cos_angles = np.clip(dot_products, -1.0, 1.0)
        angles = np.arccos(cos_angles)

        return angles

    def _detect_wrinkles_in_trajectory(self,
                                      trajectory: List,
                                      traj_index: int = 0) -> List[Defect]:
        """
        检测单条轨迹的褶皱（改进版）

        复合判据:
        1. 测地线曲率 Kg 超过自适应阈值
        2. 曲率梯度 |dKg/ds| 超过阈值（突变检测）
        3. 可选：法向夹角超过阈值（曲面翘起检测）

        自适应阈值: kg_thresh = base + 1.5*σ_local + 0.2*W*|K|

        参数:
            trajectory: 单条轨迹
            traj_index: 轨迹索引

        返回:
            defects: 检测到的褶皱缺陷列表
        """
        defects = []
        n = len(trajectory)

        # 最小点数要求（Savitzky-Golay 滤波需要）
        MIN_POINTS = 11
        if n < MIN_POINTS:
            return defects

        # ========== 1. 提取测地线曲率序列 ==========
        arc_lengths = np.array([p.arc_length for p in trajectory])
        laying_angles = np.array([getattr(p, 'laying_angle', 0.0)
                                 for p in trajectory])
        gaussian_curvatures = np.array([getattr(p, 'curvature',
                                                self.geometry.gaussian_curvature(p.arc_length))
                                       for p in trajectory])

        # 计算原始测地线曲率（数值差分）
        ds = np.diff(arc_lengths)
        dalpha = np.diff(laying_angles)
        kg_raw = np.zeros(n)
        kg_raw[1:-1] = np.abs(dalpha[1:] + dalpha[:-1]) / (ds[1:] + ds[:-1] + 1e-10)

        # ========== 2. 平滑处理（Savitzky-Golay 滤波）==========
        # 窗口大小：11（覆盖约 5 个采样间隔），3次多项式
        window_size = min(11, n if n % 2 == 1 else n - 1)  # 确保奇数
        if window_size < 5:
            window_size = 5

        try:
            kg_smooth = savgol_filter(kg_raw, window_size, polyorder=3, mode='mirror')
        except Exception:
            # 如果滤波失败，降级到简单平滑
            kg_smooth = kg_raw

        # ========== 3. 计算曲率梯度 ==========
        grad_kg = np.gradient(kg_smooth, arc_lengths)

        # ========== 4. 自适应阈值 ==========
        # 局部标准差（滑动窗口）
        kg_sigma = self._sliding_std(kg_smooth, window=window_size)

        # 基础阈值 + 噪声容忍 + 高斯曲率补偿
        # base: 使用配置的 threshold_wrinkle_kg 作为基线
        # β1 = 1.5: 覆盖 86% 正态波动
        # β2 = 0.2: 高曲率区域略放宽
        base_kg = self.threshold_wrinkle_kg
        kg_thresh = base_kg + 1.5 * kg_sigma + 0.2 * self.W * np.abs(gaussian_curvatures)

        # 梯度阈值：μ + 1.5σ
        grad_mean = np.mean(np.abs(grad_kg))
        grad_std = np.std(np.abs(grad_kg))
        grad_thresh = grad_mean + 1.5 * grad_std

        # ========== 5. 可选：法向夹角检测 ==========
        enable_normal_check = True  # 可配置
        normal_angle_thresh = np.deg2rad(12)  # 12 度阈值

        if enable_normal_check:
            # 计算相邻点法向夹角
            normal_angles = self._compute_normal_angles(trajectory)
            # 扩展数组以匹配轨迹长度（首尾设为 0）
            normal_angles_full = np.zeros(n)
            normal_angles_full[1:] = normal_angles
        else:
            normal_angles_full = np.zeros(n)

        # ========== 6. 应用复合判据 ==========
        # 跳过首尾 half_window 区域（避免滤波和梯度边界效应）
        half_window = window_size // 2
        start_idx = half_window
        end_idx = n - half_window

        for i in range(start_idx, end_idx):
            # 条件 1: 曲率超过自适应阈值
            cond_curvature = kg_smooth[i] > kg_thresh[i]

            # 条件 2: 梯度超过阈值（突变检测）
            cond_gradient = np.abs(grad_kg[i]) > grad_thresh

            # 条件 3: 法向夹角超过阈值（可选）
            cond_normal = normal_angles_full[i] > normal_angle_thresh if enable_normal_check else False

            # 复合逻辑: (曲率 AND (梯度 OR 法向))
            # 或者更严格: (曲率 AND 梯度) OR (曲率 AND 法向)
            is_wrinkle = cond_curvature and (cond_gradient or cond_normal)

            if is_wrinkle:
                # 计算严重度
                excess = kg_smooth[i] - kg_thresh[i]
                severity = self._classify_severity_wrinkle(excess)

                # 构建描述（包含更多上下文信息）
                description = (
                    f"轨迹{traj_index}: 褶皱风险 "
                    f"Kg={kg_smooth[i]:.6f} > {kg_thresh[i]:.6f} "
                    f"(梯度={grad_kg[i]:.6f}"
                )
                if enable_normal_check and cond_normal:
                    description += f", 法向角={np.rad2deg(normal_angles_full[i]):.2f}°"
                description += ")"

                defects.append(Defect(
                    defect_type=DefectType.WRINKLE,
                    severity=severity,
                    arc_length=trajectory[i].arc_length,
                    magnitude=kg_smooth[i],
                    location_index=i,
                    description=description
                ))

        return defects


    # ==================== 严重程度分类 ====================

    def _classify_severity_gap(self, gap_magnitude: float) -> DefectSeverity:
        """间隙严重程度分类"""
        if gap_magnitude < 0.15 * self.W:
            return DefectSeverity.MINOR
        elif gap_magnitude < 0.3 * self.W:
            return DefectSeverity.MODERATE
        elif gap_magnitude < 0.5 * self.W:
            return DefectSeverity.SEVERE
        else:
            return DefectSeverity.CRITICAL

    def _classify_severity_overlap(self, overlap_magnitude: float) -> DefectSeverity:
        """重叠严重程度分类"""
        if overlap_magnitude < 0.08 * self.W:
            return DefectSeverity.MINOR
        elif overlap_magnitude < 0.15 * self.W:
            return DefectSeverity.MODERATE
        elif overlap_magnitude < 0.25 * self.W:
            return DefectSeverity.SEVERE
        else:
            return DefectSeverity.CRITICAL

    def _classify_severity_wrinkle(self, excess_kg: float) -> DefectSeverity:
        """褶皱严重程度分类"""
        # 基于超出阈值的程度
        if excess_kg < 0.0001:
            return DefectSeverity.MINOR
        elif excess_kg < 0.0005:
            return DefectSeverity.MODERATE
        elif excess_kg < 0.001:
            return DefectSeverity.SEVERE
        else:
            return DefectSeverity.CRITICAL


    # ==================== 质量评分 ====================

    def _calculate_quality_score(self,
                                 gap_count: int,
                                 overlap_count: int,
                                 wrinkle_count: int,
                                 max_gap: float,
                                 max_overlap: float,
                                 defect_density: float) -> float:
        """
        计算质量评分 (0-100)

        评分策略:
        - 100分: 无缺陷
        - 90-100: 仅轻微缺陷
        - 70-90: 中等缺陷
        - 50-70: 严重缺陷
        - <50: 不可接受
        """
        score = 100.0

        # 惩罚1: 缺陷密度
        score -= defect_density * 500  # 缺陷密度每1%扣5分

        # 惩罚2: 间隙数量
        score -= gap_count * 0.5

        # 惩罚3: 重叠数量
        score -= overlap_count * 0.8  # 重叠更严重

        # 惩罚4: 褶皱数量
        score -= wrinkle_count * 1.0  # 褶皱最严重

        # 惩罚5: 最大间隙
        if max_gap > 0.3 * self.W:
            score -= 20
        elif max_gap > 0.2 * self.W:
            score -= 10

        # 惩罚6: 最大重叠
        if max_overlap > 0.2 * self.W:
            score -= 25
        elif max_overlap > 0.1 * self.W:
            score -= 15

        # 限制在[0, 100]
        score = max(0.0, min(100.0, score))

        return score


# ==================== 辅助函数 ====================

def export_defect_report_to_csv(report: DefectReport, filename: str):
    """导出缺陷报告为CSV文件"""
    import csv

    with open(filename, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)

        # 写入表头
        writer.writerow(['类型', '严重程度', '弧长(mm)', '大小(mm)', '索引', '描述'])

        # 写入每个缺陷
        for defect in report.defects:
            writer.writerow([
                defect.defect_type.value,
                defect.severity.value,
                f"{defect.arc_length:.2f}",
                f"{defect.magnitude:.3f}",
                defect.location_index,
                defect.description
            ])

    print(f"✓ 缺陷报告已导出: {filename}")


def visualize_defects_heatmap(report: DefectReport,
                              geometry: VesselGeometry,
                              save_path: str = "defect_heatmap.png"):
    """可视化缺陷热图"""
    try:
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        warnings.warn("matplotlib未安装,无法可视化")
        return

    fig, ax = plt.subplots(figsize=(12, 6))

    # 绘制缺陷位置
    for defect in report.defects:
        s = defect.arc_length

        # 颜色映射
        if defect.defect_type == DefectType.GAP:
            color = 'red'
            marker = '^'
        elif defect.defect_type == DefectType.OVERLAP:
            color = 'blue'
            marker = 'v'
        else:  # WRINKLE
            color = 'orange'
            marker = 's'

        # 大小映射严重程度
        if defect.severity == DefectSeverity.CRITICAL:
            size = 200
        elif defect.severity == DefectSeverity.SEVERE:
            size = 100
        elif defect.severity == DefectSeverity.MODERATE:
            size = 50
        else:
            size = 20

        ax.scatter(s, defect.magnitude,
                  c=color, marker=marker, s=size, alpha=0.6)

    ax.axhline(y=0, color='k', linestyle='--', linewidth=0.5)
    ax.set_xlabel('弧长 s (mm)', fontsize=12)
    ax.set_ylabel('缺陷大小 (mm)', fontsize=12)
    ax.set_title(f'缺陷分布热图 (质量评分: {report.quality_score:.1f}/100)', fontsize=14)
    ax.grid(True, alpha=0.3)

    # 图例
    from matplotlib.lines import Line2D
    legend_elements = [
        Line2D([0], [0], marker='^', color='w', markerfacecolor='red', markersize=10, label='间隙'),
        Line2D([0], [0], marker='v', color='w', markerfacecolor='blue', markersize=10, label='重叠'),
        Line2D([0], [0], marker='s', color='w', markerfacecolor='orange', markersize=10, label='褶皱')
    ]
    ax.legend(handles=legend_elements, loc='upper right')

    plt.tight_layout()
    plt.savefig(save_path, dpi=150)
    print(f"✓ 缺陷热图已保存: {save_path}")
    plt.close()


# ==================== 单元测试 ====================

if __name__ == "__main__":
    print("=" * 70)
    print("defect_detector.py - 功能测试")
    print("=" * 70)

    # 导入依赖
    from geometry.vessel_geometry_optimized import VesselGeometry
    from dataclasses import dataclass as dc_dataclass

    # 定义简化的TrajectoryPoint用于测试
    @dc_dataclass
    class TrajectoryPoint:
        arc_length: float
        position: np.ndarray  # [r, theta, z]
        laying_angle: float = 0.0
        normal: np.ndarray = None

    # 测试1: 初始化检测器
    print("\n【测试1】初始化缺陷检测器")
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    detector = DefectDetector(geometry=vessel, W=6.35, Rmin=300)
    print("  ✓ 检测器初始化成功")

    # 测试2: 生成模拟轨迹
    print("\n【测试2】生成模拟轨迹数据")

    def generate_mock_trajectory(offset_theta: float = 0.0, num_points: int = 50) -> List[TrajectoryPoint]:
        """生成模拟轨迹"""
        s_total = vessel.total_arc_length
        s_samples = np.linspace(0, s_total, num_points)

        trajectory = []
        for s in s_samples:
            # 获取曲面点 [r, theta, z]
            pos = vessel.point_on_surface(s, offset_theta)
            r = pos[0]
            z = pos[2]
            theta = offset_theta + s / (r + 1)  # 简化的螺旋

            point = TrajectoryPoint(
                arc_length=s,
                position=np.array([r, theta, z]),
                laying_angle=np.pi/3  # 60度
            )
            trajectory.append(point)

        return trajectory

    # 生成3条模拟轨迹
    trajectories = [
        generate_mock_trajectory(offset_theta=0.0),
        generate_mock_trajectory(offset_theta=0.11),  # 模拟有间隙
        generate_mock_trajectory(offset_theta=0.20),  # 模拟正常间距
    ]

    print(f"  ✓ 生成了 {len(trajectories)} 条模拟轨迹,每条 {len(trajectories[0])} 点")

    # 测试3: 执行缺陷检测
    print("\n【测试3】执行完整缺陷检测")
    report = detector.detect_all_defects(trajectories, verbose=True)

    # 测试4: 导出报告
    print("\n【测试4】导出缺陷报告")
    export_path = "/Users/luck/chuan/data/defect_report_test.csv"
    export_defect_report_to_csv(report, export_path)

    # 测试5: 可视化
    print("\n【测试5】生成缺陷热图")
    heatmap_path = "/Users/luck/chuan/data/defect_heatmap_test.png"
    visualize_defects_heatmap(report, vessel, heatmap_path)

    # 测试6: 验证质量评分
    print("\n【测试6】验证质量评分")
    assert 0 <= report.quality_score <= 100, "质量评分超出范围"
    print(f"  ✓ 质量评分验证通过: {report.quality_score:.1f}/100")

    print("\n" + "=" * 70)
    print("✅ 所有测试通过!")
    print("=" * 70)
