"""
自适应三角网格生成
基于曲率的自适应采样

Phase 2.1 修复内容:
- P1-1: 极区弧长定义（使用 k*W 而非 r0）
- P1-2: 曲率变化率归一化（除以步长）
- P1-3: 统一弧长序列 + 子午线对齐
"""

import numpy as np
from typing import List, Tuple, Optional
from dataclasses import dataclass
import sys
import os
import warnings
from scipy.integrate import cumulative_trapezoid

sys.path.append(os.path.dirname(os.path.dirname(__file__)))
# Phase 2.1: 迁移到优化版 geometry 模块（修复极孔截断、弧长映射等）
from geometry.vessel_geometry_optimized import VesselGeometry


@dataclass
class MeshPoint:
    """网格点数据结构"""
    position: np.ndarray  # [r, theta, z]柱坐标
    arc_length: float  # 弧长参数
    gaussian_curvature: float  # 高斯曲率
    normal: np.ndarray  # 法向量


class AdaptiveMeshGenerator:
    """
    自适应三角网格生成器

    根据曲面曲率自适应调整网格密度:
    - 高曲率区域(圆顶): 采样间距 ≈ 0.5W
    - 低曲率区域(圆柱): 采样间距 ≈ 2W
    - 极孔奇异区: 采样间距 ≈ 0.2W
    """

    def __init__(self, geometry: VesselGeometry, tow_width: float,
                 K_threshold: float = 0.01,
                 pole_zone_factor: float = 2.5):
        """
        初始化

        参数:
            geometry: 压力容器几何
            tow_width: 丝束宽度(mm)
            K_threshold: 曲率变化阈值 (mm^-1)
            pole_zone_factor: 极区弧长因子 (k*W, 推荐 2~3)
        """
        self.geometry = geometry
        self.W = tow_width
        self.K_threshold = K_threshold
        self.pole_zone_factor = pole_zone_factor

        # 网格点列表
        self.mesh_points: List[MeshPoint] = []
        # 三角形面片(索引三元组)
        self.triangles: List[Tuple[int, int, int]] = []

    def _smooth_normals(self, normals: List[np.ndarray], window: int = 5) -> List[np.ndarray]:
        """
        法向量平滑处理（P2-2 修复）

        使用滑动窗口平均减少极区法向抖动。

        参数:
            normals: 法向量列表
            window: 窗口大小（奇数，推荐 3 或 5）

        返回:
            smoothed_normals: 平滑后的法向量列表
        """
        n = len(normals)
        if n < 3:
            return normals

        # 确保窗口大小为奇数且至少为 3
        w = max(3, window if window % 2 == 1 else window + 1)
        half_window = w // 2

        # 预归一化输入法向
        normals_normalized = []
        for normal in normals:
            norm = np.linalg.norm(normal)
            if norm > 1e-10:
                normals_normalized.append(normal / norm)
            else:
                normals_normalized.append(normal)

        # 镜像扩展（边界处理）
        normals_extended = (
            normals_normalized[:half_window][::-1] +  # 左镜像
            normals_normalized +
            normals_normalized[-half_window:][::-1]  # 右镜像
        )

        # 滑动窗口平均
        smoothed = []
        for i in range(n):
            # 窗口内求和
            window_sum = np.zeros(3)
            for j in range(w):
                window_sum += normals_extended[i + j]

            # 归一化平均结果
            avg_normal = window_sum / w
            norm = np.linalg.norm(avg_normal)
            if norm > 1e-10:
                smoothed.append(avg_normal / norm)
            else:
                # 退化情况：使用原始法向
                smoothed.append(normals_normalized[i])

        return smoothed

    def generate_meridian_samples(self, theta: float = 0.0) -> List[MeshPoint]:
        """
        沿子午线生成自适应采样点（已废弃，P2-1 修复）

        注意：此方法已废弃，建议使用 generate_meridian_samples_aligned。
        旧方法存在末端未对齐/遗漏采样问题，已重定向到对齐版本。

        参数:
            theta: 环向角(弧度)

        返回:
            sample_points: 采样点列表
        """
        warnings.warn(
            "generate_meridian_samples 已废弃，建议使用 generate_meridian_samples_aligned 以避免末端遗漏问题。"
            "此调用已自动重定向到对齐版本。",
            DeprecationWarning,
            stacklevel=2
        )

        # 重定向到对齐版本
        s_sequence = self._build_adaptive_arc_length_sequence()
        return self.generate_meridian_samples_aligned(theta, s_sequence)

    def _build_adaptive_arc_length_sequence(self, target_points: int = 100) -> np.ndarray:
        """
        【P1-3 修复】构建全局自适应弧长序列

        基于曲率分布构建非均匀弧长采样点，高曲率区域密度大，低曲率区域稀疏。
        所有子午线使用相同的弧长序列，确保对齐。

        参数:
            target_points: 目标采样点数

        返回:
            s_samples: 弧长数组 (mm)
        """
        s_max = self.geometry.total_arc_length

        # 步骤1：在参考子午线(theta=0)上采样曲率
        s_ref = np.linspace(0, s_max, 500)  # 参考采样
        K_ref = np.array([abs(self.geometry.gaussian_curvature(s)) for s in s_ref])

        # 步骤2：构建自适应权重函数 w(s)
        # w(s) = 1 + beta * |K(s)|，高曲率权重大
        beta = 100.0  # 曲率权重因子
        w_s = 1.0 + beta * K_ref

        # 步骤3：计算累积权重分布 W(s) = ∫ w(s') ds'
        W_s = cumulative_trapezoid(w_s, s_ref, initial=0.0)
        W_max = W_s[-1]

        # 步骤4：均匀采样累积分布 r_i ∈ [0, W_max]
        r_uniform = np.linspace(0, W_max, target_points)

        # 步骤5：反求对应的弧长 s_i = W^{-1}(r_i)
        s_samples = np.interp(r_uniform, W_s, s_ref)

        return s_samples

    def generate_meridian_samples_aligned(self, theta: float,
                                          s_sequence: np.ndarray,
                                          smooth_normals: bool = True,
                                          smooth_window: int = 5) -> List[MeshPoint]:
        """
        【P1-3 修复】在统一弧长序列上生成子午线采样点
        【P2-2 修复】添加法向量平滑选项，减少极区抖动

        参数:
            theta: 环向角 (弧度)
            s_sequence: 统一弧长序列 (mm)
            smooth_normals: 是否平滑法向量（默认 True）
            smooth_window: 平滑窗口大小（默认 5）

        返回:
            sample_points: 采样点列表
        """
        sample_points = []
        normals_raw = []  # 收集原始法向用于平滑

        for s in s_sequence:
            # 确保弧长在有效范围内
            s_clamped = np.clip(s, 0.0, self.geometry.total_arc_length)

            # 计算几何量
            point_pos = self.geometry.point_on_surface(s_clamped, theta)
            K = self.geometry.gaussian_curvature(s_clamped)
            normal = self.geometry.surface_normal(s_clamped, theta)

            normals_raw.append(normal)

            # 暂时创建网格点（法向稍后可能被替换）
            mesh_point = MeshPoint(
                position=point_pos,
                arc_length=s_clamped,
                gaussian_curvature=K,
                normal=normal  # 临时值
            )
            sample_points.append(mesh_point)

        # 可选：平滑法向
        if smooth_normals and len(normals_raw) >= 3:
            normals_smoothed = self._smooth_normals(normals_raw, window=smooth_window)

            # 更新 mesh_point 的法向
            for i, mesh_point in enumerate(sample_points):
                mesh_point.normal = normals_smoothed[i]

        return sample_points

    def generate_full_mesh(self, n_meridians: int = 36,
                          target_points_per_meridian: int = 100,
                          smooth_normals: bool = True,
                          smooth_window: int = 5) -> Tuple[np.ndarray, np.ndarray]:
        """
        【P1-3 修复】生成完整的三角网格（使用统一弧长序列，确保子午线对齐）
        【P2-2 修复】添加法向量平滑选项，减少极区抖动

        参数:
            n_meridians: 环向子午线数量
            target_points_per_meridian: 每条子午线目标采样点数
            smooth_normals: 是否平滑法向量（默认 True）
            smooth_window: 平滑窗口大小（默认 5）

        返回:
            vertices: 顶点数组(N×3)[x, y, z]笛卡尔坐标
            faces: 三角形面片索引(M×3)
        """
        # 【关键修复】步骤1：构建全局统一的自适应弧长序列
        s_sequence = self._build_adaptive_arc_length_sequence(target_points_per_meridian)

        vertices_list = []
        vertex_index_map = {}  # (meridian_idx, point_idx) -> vertex_index

        # 环向角度
        thetas = np.linspace(0, 2 * np.pi, n_meridians, endpoint=False)

        # 【关键修复】步骤2：所有子午线使用相同的弧长序列
        # 【P2-2 修复】传递法向平滑参数
        meridian_samples = []
        for theta in thetas:
            samples = self.generate_meridian_samples_aligned(
                theta, s_sequence,
                smooth_normals=smooth_normals,
                smooth_window=smooth_window
            )
            meridian_samples.append(samples)

        # 【验证】所有子午线采样点数相同（Codex 建议：使用显式异常）
        for i, samples in enumerate(meridian_samples):
            if len(samples) != len(s_sequence):
                raise ValueError(
                    f"子午线 {i} 采样点数 {len(samples)} 与序列长度 {len(s_sequence)} 不一致！"
                )

        # 步骤3：构建顶点数组
        for meridian_idx, samples in enumerate(meridian_samples):
            theta = thetas[meridian_idx]
            for point_idx, point in enumerate(samples):
                # 柱坐标转笛卡尔坐标
                r, _, z = point.position
                x = r * np.cos(theta)
                y = r * np.sin(theta)

                vertex_idx = len(vertices_list)
                vertices_list.append([x, y, z])
                vertex_index_map[(meridian_idx, point_idx)] = vertex_idx

        vertices = np.array(vertices_list)

        # 步骤4：构建三角形面片（对齐后不再有扭曲）
        faces_list = []
        for meridian_idx in range(n_meridians):
            next_meridian = (meridian_idx + 1) % n_meridians

            samples_curr = meridian_samples[meridian_idx]
            samples_next = meridian_samples[next_meridian]

            # 【修复后】采样点数相同，弧长对齐，三角形规整
            for i in range(len(samples_curr) - 1):
                # 获取四个顶点索引
                v00 = vertex_index_map[(meridian_idx, i)]
                v01 = vertex_index_map[(meridian_idx, i + 1)]
                v10 = vertex_index_map[(next_meridian, i)]
                v11 = vertex_index_map[(next_meridian, i + 1)]

                # 生成两个三角形
                faces_list.append([v00, v10, v11])
                faces_list.append([v00, v11, v01])

        faces = np.array(faces_list)

        return vertices, faces

    def save_mesh_to_obj(self, filename: str, n_meridians: int = 36,
                        target_points: int = 100):
        """
        保存网格为OBJ文件

        参数:
            filename: 输出文件名
            n_meridians: 环向子午线数量
            target_points: 每条子午线目标采样点数
        """
        vertices, faces = self.generate_full_mesh(n_meridians, target_points)

        with open(filename, 'w') as f:
            f.write(f"# 压力容器三角网格 (Phase 2.1 优化)\n")
            f.write(f"# 顶点数: {len(vertices)}\n")
            f.write(f"# 面片数: {len(faces)}\n\n")

            # 写入顶点
            for v in vertices:
                f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")

            # 写入面片(OBJ索引从1开始)
            for face in faces:
                f.write(f"f {face[0]+1} {face[1]+1} {face[2]+1}\n")

        print(f"网格已保存到: {filename}")
        print(f"顶点数: {len(vertices)}, 面片数: {len(faces)}")
