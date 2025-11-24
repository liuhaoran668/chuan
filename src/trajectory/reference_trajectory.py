"""
母轨迹生成
包括测地线轨迹和优化轨迹
"""

import numpy as np
from typing import List, Optional
from dataclasses import dataclass
from scipy.integrate import odeint
from scipy.interpolate import splprep, splev
import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry import VesselGeometry


@dataclass
class TrajectoryPoint:
    """轨迹点数据结构"""
    position: np.ndarray  # [r, theta, z]柱坐标
    arc_length: float  # 弧长参数
    laying_angle: float  # 铺放角(弧度)
    gaussian_curvature: float  # 高斯曲率
    curvature_derivative: float  # 曲率导数
    normal: np.ndarray  # 法向量
    tangent: np.ndarray  # 切向量


class ReferenceTrajectory:
    """
    母轨迹生成器

    生成从上极孔到下极孔的测地线轨迹
    """

    def __init__(self, geometry: VesselGeometry):
        """
        初始化

        参数:
            geometry: 压力容器几何
        """
        self.geometry = geometry
        self.points: List[TrajectoryPoint] = []

    def generate_geodesic(self, alpha_0: float, theta_0: float = 0.0,
                          num_points: int = 200) -> List[TrajectoryPoint]:
        """
        生成测地线轨迹

        参数:
            alpha_0: 初始铺放角(度)
            theta_0: 初始环向角(度)
            num_points: 轨迹点数量

        返回:
            trajectory: 轨迹点列表
        """
        # 转换为弧度
        alpha_0_rad = np.deg2rad(alpha_0)
        theta_0_rad = np.deg2rad(theta_0)

        # 沿弧长生成采样点
        s_values = np.linspace(0, self.geometry.total_arc_length, num_points)

        trajectory_points = []
        prev_K = 0.0

        for i, s in enumerate(s_values):
            # 计算位置
            # 对于简化实现,沿子午线生成轨迹,铺放角保持恒定
            # 更复杂的测地线需要求解微分方程

            # 计算环向角变化(基于铺放角)
            # 简化模型: dtheta/ds = sin(alpha) / r
            if i > 0:
                pos_prev = self.geometry.point_on_surface(s_values[i-1], theta_0_rad)
                r_prev = pos_prev[0]
                if r_prev > 1e-6:
                    dtheta = np.sin(alpha_0_rad) / r_prev * (s - s_values[i-1])
                    theta_0_rad += dtheta

            # 当前点位置
            position = self.geometry.point_on_surface(s, theta_0_rad)

            # 计算曲率
            K = self.geometry.gaussian_curvature(s)
            dK_ds = (K - prev_K) / (s - s_values[i-1]) if i > 0 else 0.0
            prev_K = K

            # 计算法向量
            normal = self.geometry.surface_normal(s, theta_0_rad)

            # 计算切向量(数值方法)
            if i < num_points - 1:
                ds = 0.001
                pos_next = self.geometry.point_on_surface(s + ds, theta_0_rad)
                tangent = (pos_next - position) / ds
                tangent_norm = np.linalg.norm(tangent)
                if tangent_norm > 1e-10:
                    tangent = tangent / tangent_norm
                else:
                    tangent = np.array([0, 0, 1])
            else:
                tangent = trajectory_points[-1].tangent if trajectory_points else np.array([0, 0, 1])

            # 创建轨迹点
            point = TrajectoryPoint(
                position=position,
                arc_length=s,
                laying_angle=alpha_0_rad,
                gaussian_curvature=K,
                curvature_derivative=dK_ds,
                normal=normal,
                tangent=tangent
            )

            trajectory_points.append(point)

        self.points = trajectory_points
        return trajectory_points

    def smooth_trajectory(self, s: int = 3, k: int = 3) -> List[TrajectoryPoint]:
        """
        使用B样条平滑轨迹

        参数:
            s: 平滑因子
            k: 样条阶数

        返回:
            smoothed_trajectory: 平滑后的轨迹
        """
        if len(self.points) < k + 1:
            return self.points

        # 提取位置数据
        positions = np.array([p.position for p in self.points])

        # B样条拟合
        try:
            tck, u = splprep([positions[:, 0], positions[:, 1], positions[:, 2]],
                            s=s, k=k)

            # 重新采样
            u_new = np.linspace(0, 1, len(self.points))
            smoothed_pos = splev(u_new, tck)

            # 创建新的轨迹点
            smoothed_trajectory = []
            for i in range(len(u_new)):
                original_point = self.points[i]

                new_position = np.array([smoothed_pos[0][i],
                                        smoothed_pos[1][i],
                                        smoothed_pos[2][i]])

                # 计算切向量
                if i < len(u_new) - 1:
                    tangent = np.array([smoothed_pos[0][i+1] - smoothed_pos[0][i],
                                       smoothed_pos[1][i+1] - smoothed_pos[1][i],
                                       smoothed_pos[2][i+1] - smoothed_pos[2][i]])
                    tangent_norm = np.linalg.norm(tangent)
                    if tangent_norm > 1e-10:
                        tangent = tangent / tangent_norm
                    else:
                        tangent = original_point.tangent
                else:
                    tangent = smoothed_trajectory[-1].tangent

                point = TrajectoryPoint(
                    position=new_position,
                    arc_length=original_point.arc_length,
                    laying_angle=original_point.laying_angle,
                    gaussian_curvature=original_point.gaussian_curvature,
                    curvature_derivative=original_point.curvature_derivative,
                    normal=original_point.normal,
                    tangent=tangent
                )

                smoothed_trajectory.append(point)

            return smoothed_trajectory

        except Exception as e:
            print(f"平滑失败: {e}")
            return self.points

    def to_array(self) -> np.ndarray:
        """
        将轨迹转换为numpy数组

        返回:
            array: (N, 3)数组,包含[r, theta, z]
        """
        return np.array([p.position for p in self.points])
