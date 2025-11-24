"""
压力容器几何模型
包含椭球形封头和圆柱段的组合几何体
"""

import numpy as np
from typing import Tuple, Optional
from dataclasses import dataclass


@dataclass
class VesselGeometry:
    """
    压力容器几何参数定义

    参数:
        R: 椭球长半轴(赤道半径, mm)
        b: 椭球短半轴(极向半径, mm)
        r0: 极孔半径(mm)
        L: 圆柱段长度(mm)
    """
    R: float  # 椭球长半轴
    b: float  # 椭球短半轴
    r0: float  # 极孔半径
    L: float  # 圆柱段长度

    def __post_init__(self):
        """初始化后验证参数"""
        if self.R <= 0 or self.b <= 0:
            raise ValueError("椭球半轴必须为正数")
        if self.r0 <= 0 or self.r0 >= min(self.R, self.b):
            raise ValueError(f"极孔半径必须在(0, {min(self.R, self.b)})范围内")
        if self.L < 0:
            raise ValueError("圆柱段长度不能为负")

    @property
    def total_arc_length(self) -> float:
        """计算从上极孔到下极孔的总弧长(近似)"""
        # 椭球弧长(使用Ramanujan近似公式)
        a, b = self.R, self.b
        h = ((a - b) ** 2) / ((a + b) ** 2)
        ellipsoid_perimeter = np.pi * (a + b) * (1 + 3 * h / (10 + np.sqrt(4 - 3 * h)))
        # 半个椭球弧长
        half_ellipsoid = ellipsoid_perimeter / 2
        # 总弧长 = 上封头 + 筒体 + 下封头
        return half_ellipsoid + self.L + half_ellipsoid

    def point_on_surface(self, s: float, theta: float = 0.0) -> np.ndarray:
        """
        根据弧长参数s和环向角theta计算曲面上的点坐标

        参数:
            s: 弧长参数(从上极孔开始)
            theta: 环向角(弧度)

        返回:
            point: [r, theta, z]柱坐标
        """
        # 计算各段的弧长范围
        upper_dome_length = self._ellipsoid_half_arc_length()
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start:
            # 上封头区域(椭球)
            return self._point_on_ellipsoid(s, theta, upper=True)
        elif s < cylinder_end:
            # 筒体区域
            z = s - upper_dome_length - self.L / 2
            return np.array([self.R, theta, z])
        else:
            # 下封头区域(椭球)
            s_local = s - cylinder_end
            return self._point_on_ellipsoid(s_local, theta, upper=False)

    def _ellipsoid_half_arc_length(self) -> float:
        """计算半个椭球的弧长"""
        a, b = self.R, self.b
        h = ((a - b) ** 2) / ((a + b) ** 2)
        perimeter = np.pi * (a + b) * (1 + 3 * h / (10 + np.sqrt(4 - 3 * h)))
        return perimeter / 2

    def _point_on_ellipsoid(self, s: float, theta: float, upper: bool = True) -> np.ndarray:
        """
        计算椭球上的点

        参数:
            s: 沿椭球的弧长
            theta: 环向角
            upper: True为上封头,False为下封头

        返回:
            point: [r, theta, z]
        """
        # 将弧长转换为参数角phi
        # 使用简化的线性近似(更精确的方法需要数值积分)
        half_arc = self._ellipsoid_half_arc_length()
        phi = (s / half_arc) * (np.pi / 2)

        # 椭球参数方程
        r = self.R * np.cos(phi)
        z_local = self.b * np.sin(phi)

        # 调整z坐标
        if upper:
            z = self.L / 2 + z_local
        else:
            z = -self.L / 2 - z_local

        return np.array([r, theta, z])

    def gaussian_curvature(self, s: float) -> float:
        """
        计算给定弧长位置的高斯曲率

        参数:
            s: 弧长参数

        返回:
            K: 高斯曲率
        """
        upper_dome_length = self._ellipsoid_half_arc_length()
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start or s > cylinder_end:
            # 椭球区域
            # 将弧长转换为phi角
            if s < cylinder_start:
                s_local = s
            else:
                s_local = s - cylinder_end

            half_arc = self._ellipsoid_half_arc_length()
            phi = (s_local / half_arc) * (np.pi / 2)

            # 椭球的高斯曲率 K = 1/(R1*R2)
            # 对于旋转椭球: K = b/(R^2 * (R^2*sin^2(phi) + b^2*cos^2(phi))^(3/2))
            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)
            denominator = (self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2) ** 1.5

            if abs(denominator) < 1e-10:
                return 0.0

            K = self.b / (self.R**2 * denominator)
            return K
        else:
            # 圆柱区域,高斯曲率为0
            return 0.0

    def principal_curvatures(self, s: float) -> Tuple[float, float]:
        """
        计算主曲率

        返回:
            (kappa1, kappa2): 两个主曲率
        """
        upper_dome_length = self._ellipsoid_half_arc_length()
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start or s > cylinder_end:
            # 椭球区域
            if s < cylinder_start:
                s_local = s
            else:
                s_local = s - cylinder_end

            half_arc = self._ellipsoid_half_arc_length()
            phi = (s_local / half_arc) * (np.pi / 2)

            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)

            # 子午线曲率
            kappa1 = self.R * self.b / ((self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2) ** 1.5)

            # 环向曲率
            r = self.R * cos_phi
            if abs(r) < 1e-10:
                kappa2 = 0.0
            else:
                kappa2 = 1.0 / r

            return kappa1, kappa2
        else:
            # 圆柱区域
            return 0.0, 1.0 / self.R

    def surface_normal(self, s: float, theta: float = 0.0) -> np.ndarray:
        """
        计算曲面法向量

        返回:
            normal: 单位法向量[nr, ntheta, nz]
        """
        # 数值计算切向量
        ds = 0.001
        p1 = self.point_on_surface(s, theta)
        p2 = self.point_on_surface(s + ds, theta)

        # 转换为笛卡尔坐标
        def cyl_to_cart(p):
            return np.array([
                p[0] * np.cos(p[1]),
                p[0] * np.sin(p[1]),
                p[2]
            ])

        cart1 = cyl_to_cart(p1)
        cart2 = cyl_to_cart(p2)

        # 子午线切向量
        t_s = (cart2 - cart1) / ds

        # 环向切向量
        t_theta = np.array([
            -p1[0] * np.sin(theta),
            p1[0] * np.cos(theta),
            0
        ])

        # 法向量 = t_s × t_theta
        normal_cart = np.cross(t_s, t_theta)
        norm = np.linalg.norm(normal_cart)

        if norm < 1e-10:
            return np.array([1, 0, 0])

        normal_cart = normal_cart / norm

        # 转换回柱坐标
        r, theta_val, z = p1
        normal_cyl = np.array([
            normal_cart[0] * np.cos(theta) + normal_cart[1] * np.sin(theta),
            -normal_cart[0] * np.sin(theta) + normal_cart[1] * np.cos(theta),
            normal_cart[2]
        ])

        return normal_cyl
