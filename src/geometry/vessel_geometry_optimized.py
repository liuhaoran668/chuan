"""
优化后的压力容器几何模型
修复问题:
1. 弧长连续性(封头-筒体交界)
2. 精确的弧长↔角度映射(数值积分)
3. 正确的极孔位置定义
4. 边界条件处理
5. 主曲率计算修正

作者: AI Research Assistant
日期: 2025-11-16
版本: v2.0 (优化版)
"""

import numpy as np
from typing import Tuple, Optional, Callable
from dataclasses import dataclass
from scipy.integrate import quad, simpson
from scipy.interpolate import CubicSpline, interp1d
from scipy.optimize import brentq
import warnings

@dataclass
class VesselGeometry:
    """
    压力容器几何参数定义(优化版)

    参数:
        R: 椭球长半轴(赤道半径, mm)
        b: 椭球短半轴(极向半径, mm)
        r0: 极孔半径(mm)
        L: 圆柱段长度(mm)

    坐标系定义:
        - z轴: 沿压力容器轴向,原点在筒体中心
        - 极孔位置: 上极孔z = L/2 + b, 下极孔z = -(L/2 + b)
        - 弧长s: 从上极孔开始计算,沿子午线到下极孔
    """
    R: float  # 椭球长半轴
    b: float  # 椭球短半轴
    r0: float  # 极孔半径
    L: float  # 圆柱段长度

    # 内部缓存(初始化后设置)
    _phi_to_s_interp: Optional[Callable] = None
    _s_to_phi_interp: Optional[Callable] = None
    _ellipsoid_half_arc: float = 0.0
    _curvature_cache: dict = None
    _phi_samples: np.ndarray = None
    _s_samples: np.ndarray = None
    _phi_max: float = 0.0  # 极孔截断角度 (rad)
    _z_max_local: float = 0.0  # 封头最大轴向高度 (mm)

    def __post_init__(self):
        """初始化后验证参数并构建弧长映射表"""
        # 参数验证
        if self.R <= 0 or self.b <= 0:
            raise ValueError(f"椭球半轴必须为正数: R={self.R}, b={self.b}")
        if self.r0 <= 0 or self.r0 >= min(self.R, self.b):
            raise ValueError(f"极孔半径必须在(0, {min(self.R, self.b)})范围内: r0={self.r0}")
        if self.L < 0:
            raise ValueError(f"圆柱段长度不能为负: L={self.L}")

        # 构建弧长↔角度映射表
        self._build_arc_length_mapping()

        # 初始化曲率缓存
        object.__setattr__(self, '_curvature_cache', {})

    def _build_arc_length_mapping(self):
        """
        构建椭球弧长与参数角的精确双向映射（含极孔截断）

        使用数值积分计算 s(φ) = ∫√(R²sin²φ + b²cos²φ) dφ
        然后构建插值函数实现双向查询

        修复内容:
        - Phase 1.1.5: 引入极孔截断 phi_max = arccos(r0/R)
        - 使用cumulative trapezoid + quad 校正 (精度 < 0.001mm)
        - 避免 O(N²) 循环
        - 保证 s_samples 严格单调递增

        References:
            椭圆弧长积分公式 - 经典微分几何教材
        """
        # 计算极孔截断角度（关键修复！）
        phi_max = np.arccos(np.clip(self.r0 / self.R, 0.0, 1.0))  # rad
        z_max_local = self.b * np.sin(phi_max)  # mm

        object.__setattr__(self, "_phi_max", phi_max)
        object.__setattr__(self, "_z_max_local", z_max_local)

        # 参数角采样点 (0 → phi_max, 包括端点)
        num_samples = 601
        phi_samples = np.linspace(0.0, phi_max, num_samples)
        dphi = phi_samples[1] - phi_samples[0]

        # 椭圆弧长微元: ds/dφ = √(R²sin²φ + b²cos²φ)
        arc_density = np.sqrt(
            self.R**2 * np.sin(phi_samples)**2 +
            self.b**2 * np.cos(phi_samples)**2
        )

        # 累积弧长: 使用梯形积分（避免 Simpson 循环的 O(N²)）
        s_increments = (arc_density[:-1] + arc_density[1:]) * 0.5 * dphi
        s_samples = np.concatenate(([0.0], np.cumsum(s_increments)))

        # 末端用 quad 精确校正
        def ellipse_arc_element(phi):
            return np.sqrt(self.R**2 * np.sin(phi)**2 + self.b**2 * np.cos(phi)**2)

        tail_exact, _ = quad(ellipse_arc_element, 0, phi_max, limit=200)
        s_samples[-1] = tail_exact

        ellipsoid_half_arc = float(s_samples[-1])
        object.__setattr__(self, "_ellipsoid_half_arc", ellipsoid_half_arc)
        object.__setattr__(self, "_phi_samples", phi_samples)
        object.__setattr__(self, "_s_samples", s_samples)

        # 构建插值函数（单调，便于反求）
        phi_to_s_interp = CubicSpline(phi_samples, s_samples, bc_type="clamped")
        s_to_phi_interp = interp1d(s_samples, phi_samples, kind="cubic",
                                   bounds_error=False, fill_value="extrapolate")
        object.__setattr__(self, "_phi_to_s_interp", phi_to_s_interp)
        object.__setattr__(self, "_s_to_phi_interp", s_to_phi_interp)

    @property
    def total_arc_length(self) -> float:
        """计算从上极孔到下极孔的总弧长"""
        # 总弧长 = 上封头 + 筒体 + 下封头
        return 2 * self._ellipsoid_half_arc + self.L

    @property
    def phi_max(self) -> float:
        """极孔截断角度 (rad)"""
        return self._phi_max

    @property
    def z_max_local(self) -> float:
        """封头最大轴向高度 (mm)"""
        return self._z_max_local

    @property
    def z_upper_pole(self) -> float:
        """上极孔 z 坐标 (mm)"""
        return self.L / 2 + self._z_max_local

    @property
    def z_lower_pole(self) -> float:
        """下极孔 z 坐标 (mm)"""
        return -self.L / 2 - self._z_max_local

    def phi_from_s(self, s: float) -> float:
        """
        弧长 → 参数角φ (0~π/2), 使用插值表

        参数:
            s: 椭球弧长 [0, ellipsoid_half_arc], mm

        返回:
            phi: 参数角, 弧度
        """
        s_clamped = np.clip(s, 0.0, self._ellipsoid_half_arc)
        return float(self._s_to_phi_interp(s_clamped))

    def s_from_phi(self, phi: float) -> float:
        """
        参数角φ (0~π/2) → 弧长, 使用插值表

        参数:
            phi: 参数角 [0, π/2], 弧度

        返回:
            s: 椭球弧长, mm
        """
        phi_clamped = np.clip(phi, 0.0, np.pi / 2)
        return float(self._phi_to_s_interp(phi_clamped))

    def _validate_arc_length(self, s: float) -> None:
        """验证弧长参数有效性"""
        if s < 0 or s > self.total_arc_length:
            warnings.warn(f"弧长s={s:.2f}超出范围[0, {self.total_arc_length:.2f}], 将裁剪",
                         UserWarning)

    def point_on_surface(self, s: float, theta: float = 0.0) -> np.ndarray:
        """
        根据弧长参数s和环向角theta计算曲面上的点坐标(修复版)

        修复内容:
        1. 弧长连续性: 封头-筒体交界处z坐标连续过渡
        2. 精确映射: 使用数值积分构建的s↔φ映射表

        参数:
            s: 弧长参数(从上极孔开始), mm
            theta: 环向角, 弧度

        返回:
            point: [r, theta, z] 柱坐标, mm和弧度
        """
        # 裁剪弧长到有效范围
        s = np.clip(s, 0, self.total_arc_length)

        # 确定所在区域
        upper_dome_length = self._ellipsoid_half_arc
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start:
            # 上封头区域(椭球)
            return self._point_on_ellipsoid(s, theta, upper=True)

        elif s < cylinder_end:
            # 筒体区域 - 关键修复点!
            # z坐标应从封头末端(z=b)连续向下延伸到(-b)
            s_cyl_local = s - cylinder_start  # 筒体局部弧长[0, L]

            # z坐标: 从上封头末端(z=b)向下到下封头起点(z=-b)
            # 使用线性插值保证连续性
            z_start = self.L / 2  # 筒体上端
            z_end = -self.L / 2   # 筒体下端
            z = z_start - s_cyl_local  # 向下延伸

            return np.array([self.R, theta, z])

        else:
            # 下封头区域(椭球)
            s_local = s - cylinder_end
            return self._point_on_ellipsoid(s_local, theta, upper=False)

    def _point_on_ellipsoid(self, s: float, theta: float, upper: bool = True) -> np.ndarray:
        """
        计算椭球上的点(含极孔截断 - 使用精确的s→φ映射)

        参数:
            s: 沿椭球的弧长 [0, ellipsoid_half_arc]
            theta: 环向角
            upper: True为上封头,False为下封头

        返回:
            point: [r, theta, z]
        """
        # 将弧长转换为参数角phi (φ ∈ [0, phi_max])
        if upper:
            # 上封头: s=0 在极孔(φ=phi_max), s 增大走向赤道(φ=0)
            phi = self.phi_from_s(self._ellipsoid_half_arc - s)
        else:
            # 下封头: s=0 在赤道(φ=0), s 增大走向极孔(φ=phi_max)
            phi = self.phi_from_s(s)

        # 椭球参数方程: r = R cos(φ), z_local = b sin(φ)
        r = self.R * np.cos(phi)
        z_local = self.b * np.sin(phi)

        # 调整z坐标(保证连续性)
        if upper:
            # 上封头: φ从phi_max(极孔)到0(赤道)
            # z从(L/2 + z_max_local)到L/2
            z = self.L / 2 + z_local
        else:
            # 下封头: φ从0(赤道)到phi_max(极孔)
            # z从-L/2到-(L/2 + z_max_local)
            z = -self.L / 2 - z_local

        return np.array([r, theta, z])

    def gaussian_curvature(self, s: float) -> float:
        """
        计算给定弧长位置的高斯曲率(优化版 - 添加缓存)

        公式:
            椭球: K = b/(R² · (R²sin²φ + b²cos²φ)^(3/2))
            圆柱: K = 0

        参数:
            s: 弧长参数

        返回:
            K: 高斯曲率, mm⁻²
        """
        # 检查缓存
        cache_key = round(s, 4)  # 精度到0.1mm
        if cache_key in self._curvature_cache:
            return self._curvature_cache[cache_key]

        upper_dome_length = self._ellipsoid_half_arc
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start or s > cylinder_end:
            # 椭球区域
            if s < cylinder_start:
                s_local = s
            else:
                s_local = s - cylinder_end

            # 弧长 → 角度
            phi = self.phi_from_s(s_local)

            # 椭球高斯曲率公式 (修复版 - 正确的 K = k1 * k2)
            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)

            term = self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2

            if term < 1e-12:
                K = 0.0
            else:
                # K = k_meridian * k_circ = b² / term²
                K = self.b**2 / (term ** 2)
        else:
            # 圆柱区域,高斯曲率为0
            K = 0.0

        # 缓存结果
        self._curvature_cache[cache_key] = K
        return K

    def principal_curvatures(self, s: float) -> Tuple[float, float]:
        """
        计算主曲率(修复版 - 使用正确公式)

        对于旋转曲面:
        - k1 (子午线曲率): k_meridian
        - k2 (环向曲率): k_circumferential

        修复内容:
        1. 环向曲率使用正确公式
        2. 极区处理改进

        返回:
            (kappa1, kappa2): 两个主曲率, mm⁻¹
        """
        upper_dome_length = self._ellipsoid_half_arc
        cylinder_start = upper_dome_length
        cylinder_end = cylinder_start + self.L

        if s < cylinder_start or s > cylinder_end:
            # 椭球区域
            if s < cylinder_start:
                s_local = s
            else:
                s_local = s - cylinder_end

            s_local = np.clip(s_local, 0, self._ellipsoid_half_arc)
            phi = self.phi_from_s(s_local)

            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)

            # 子午线曲率
            kappa1 = self.R * self.b / ((self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2) ** 1.5)

            # 环向曲率 (修复版 - 移除错误的 cos_phi 因子)
            sqrt_term = np.sqrt(self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2)
            kappa2 = self.b / (self.R * sqrt_term)

            return kappa1, kappa2
        else:
            # 圆柱区域
            return 0.0, 1.0 / self.R

    def surface_normal(self, s: float, theta: float = 0.0) -> np.ndarray:
        """
        计算曲面法向量（保留旧接口，内部调用 surface_normal_at_z）

        参数:
            s: 弧长参数, mm
            theta: 环向角, 弧度

        返回:
            normal: 单位法向量 [nr, ntheta, nz] (柱坐标分量)
        """
        # 通过 s 获取 z 坐标，然后调用 surface_normal_at_z
        point = self.point_on_surface(s, theta)
        z = point[2]
        return self.surface_normal_at_z(z, theta)

    def r_from_z(self, z: float) -> float:
        """
        从z坐标反算半径r (用于ODE求解器，含极孔截断)

        参数:
            z: 轴向坐标, mm

        返回:
            r: 半径, mm (≥ r0)
        """
        if abs(z) < self.L / 2:
            # 筒体区域
            return self.R
        elif z >= self.L / 2:
            # 上封头（含极孔截断）
            z_local = z - self.L / 2
            if z_local > self._z_max_local:
                # 超出极孔截断范围，返回极孔半径
                return self.r0
            phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
            r = self.R * np.cos(phi)
            return max(r, self.r0)  # 确保不小于极孔半径
        else:
            # 下封头（含极孔截断）
            z_local = -z - self.L / 2
            if z_local > self._z_max_local:
                return self.r0
            phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
            r = self.R * np.cos(phi)
            return max(r, self.r0)

    def dr_dz(self, z: float) -> float:
        """
        计算 dr/dz (用于测地线ODE) - 解析形式（含极孔截断）

        返回:
            dr/dz: 无量纲
        """
        if abs(z) < self.L / 2:
            # 筒体区域: r 恒定
            return 0.0

        # 封头区域
        if z >= self.L / 2:
            # 上封头: r 随 z 增大而减小 → dr/dz < 0
            z_local = z - self.L / 2
            if z_local >= self._z_max_local:
                return 0.0  # 超出极孔截断，dr/dz=0

            phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)

            if abs(cos_phi) < 1e-10:
                return 0.0

            # dr/dz = dr/dφ · dφ/dz
            # r = R cos(φ), dz/dφ = b cos(φ)
            # dr/dφ = -R sin(φ), dφ/dz = 1/(b cos(φ))
            return -self.R * sin_phi / (self.b * cos_phi)
        else:
            # 下封头: r 随 z 减小而减小 → dr/dz > 0
            z_local = -z - self.L / 2
            if z_local >= self._z_max_local:
                return 0.0

            phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
            sin_phi = np.sin(phi)
            cos_phi = np.cos(phi)

            if abs(cos_phi) < 1e-10:
                return 0.0

            # dr/dz = +R sin(φ) / (b cos(φ))
            return self.R * sin_phi / (self.b * cos_phi)

    def d2r_dz2(self, z: float) -> float:
        """
        计算 d²r/dz² (用于间隙-重叠预测) - 解析形式

        返回:
            d²r/dz²: mm⁻¹
        """
        if abs(z) < self.L / 2:
            # 筒体区域
            return 0.0

        # 封头区域
        z_local = z - self.L / 2 if z >= self.L / 2 else -z - self.L / 2

        if z_local >= self.b:
            return 0.0  # 极点

        phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
        cos_phi = np.cos(phi)

        if abs(cos_phi) < 1e-10:
            return 0.0

        # 解析形式: d²r/dz² = -R / (b² cos³φ)
        return -self.R / (self.b**2 * cos_phi**3)

    def gaussian_curvature_at_z(self, z: float) -> float:
        """
        基于 z 直接计算高斯曲率，避免弧长混淆

        参数:
            z: 轴向坐标, mm

        返回:
            K: 高斯曲率, mm⁻²
        """
        if abs(z) < self.L / 2:
            # 筒体区域
            return 0.0

        # 封头区域
        z_local = z - self.L / 2 if z >= 0 else -z - self.L / 2

        if z_local >= self.b:
            return 0.0  # 极点附近

        phi = np.arcsin(np.clip(z_local / self.b, 0.0, 1.0))
        sin_phi, cos_phi = np.sin(phi), np.cos(phi)

        term = self.R**2 * sin_phi**2 + self.b**2 * cos_phi**2
        if term < 1e-12:
            return 0.0

        # K = k_meridian * k_circ = b² / term²
        return self.b**2 / (term ** 2)

    def surface_normal_at_z(self, z: float, theta: float = 0.0) -> np.ndarray:
        """
        基于 z 直接计算法向量（解析形式，避免数值差分）

        参数:
            z: 轴向坐标, mm
            theta: 环向角, 弧度

        返回:
            normal: 单位法向量 [n_r, n_theta, n_z] (柱坐标分量)
        """
        drdz = self.dr_dz(z)
        denom = np.sqrt(1.0 + drdz**2)

        # 外法线：径向为正，轴向随曲率方向
        n_r = 1.0 / denom
        n_z = -drdz / denom

        # 环向分量为0（旋转对称）
        # 柱坐标法向量: [n_r, 0, n_z]
        return np.array([n_r, 0.0, n_z])

    # 兼容旧命名 / 提供别名
    def r_at_z(self, z: float) -> float:
        """r_from_z() 的别名"""
        return self.r_from_z(z)

    def dr_dz_at_z(self, z: float) -> float:
        """dr_dz() 的别名"""
        return self.dr_dz(z)

    def d2r_dz2_at_z(self, z: float) -> float:
        """d2r_dz2() 的别名"""
        return self.d2r_dz2(z)

    def clear_cache(self):
        """清空缓存(用于内存管理)"""
        self._curvature_cache.clear()

    def __repr__(self) -> str:
        return (f"VesselGeometry(R={self.R}, b={self.b}, "
                f"r0={self.r0}, L={self.L}, "
                f"total_arc={self.total_arc_length:.2f})")


# ==================== 辅助函数 ====================

def cyl_to_cart(cyl_point: np.ndarray) -> np.ndarray:
    """
    柱坐标转笛卡尔坐标

    参数:
        cyl_point: [r, theta, z]

    返回:
        cart_point: [x, y, z]
    """
    r, theta, z = cyl_point
    return np.array([
        r * np.cos(theta),
        r * np.sin(theta),
        z
    ])


def cart_to_cyl(cart_point: np.ndarray) -> np.ndarray:
    """
    笛卡尔坐标转柱坐标

    参数:
        cart_point: [x, y, z]

    返回:
        cyl_point: [r, theta, z]
    """
    x, y, z = cart_point
    r = np.sqrt(x**2 + y**2)
    theta = np.arctan2(y, x)
    return np.array([r, theta, z])


def cyl_to_cart_vector(vec_cyl: np.ndarray, base_point_cyl: np.ndarray) -> np.ndarray:
    """
    柱坐标向量转笛卡尔坐标向量

    参数:
        vec_cyl: [v_r, v_θ, v_z] (柱坐标分量)
        base_point_cyl: [r, theta, z] (基点柱坐标)

    返回:
        vec_cart: [v_x, v_y, v_z] (笛卡尔分量)
    """
    v_r, v_theta, v_z = vec_cyl
    r, theta, z = base_point_cyl

    # 柱坐标基向量在笛卡尔空间中的表示
    # e_r = (cos θ, sin θ, 0)
    # e_θ = (-sin θ, cos θ, 0)
    # e_z = (0, 0, 1)

    vec_cart = np.array([
        v_r * np.cos(theta) - v_theta * np.sin(theta),
        v_r * np.sin(theta) + v_theta * np.cos(theta),
        v_z
    ])

    return vec_cart


if __name__ == "__main__":
    # 单元测试
    print("=" * 60)
    print("vessel_geometry_optimized.py - 单元测试")
    print("=" * 60)

    # 创建几何
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    print(f"\n{vessel}")

    # 测试1: 弧长连续性
    print("\n【测试1】弧长连续性检查:")
    upper_dome_end = vessel._ellipsoid_half_arc
    cyl_start = upper_dome_end
    cyl_end = cyl_start + vessel.L

    # 检查封头-筒体交界
    eps = 1e-6
    p_before = vessel.point_on_surface(cyl_start - eps)
    p_at = vessel.point_on_surface(cyl_start)
    p_after = vessel.point_on_surface(cyl_start + eps)

    z_jump_1 = abs(p_at[2] - p_before[2])
    z_jump_2 = abs(p_after[2] - p_at[2])

    print(f"  上封头末端: z={p_before[2]:.4f}")
    print(f"  筒体起点: z={p_at[2]:.4f}")
    print(f"  筒体内部: z={p_after[2]:.4f}")
    print(f"  z跳变(封头→筒体): {z_jump_1:.6f} mm")
    print(f"  z跳变(筒体内): {z_jump_2:.6f} mm")
    print(f"  ✅ 连续性: {'PASS' if z_jump_1 < 1.0 else 'FAIL'}")

    # 测试2: 弧长-角度互逆
    print("\n【测试2】弧长-角度互逆测试:")
    test_s_values = np.linspace(0, vessel._ellipsoid_half_arc, 10)
    max_error = 0.0

    for s in test_s_values:
        phi = vessel._s_to_phi_interp(s)
        s_back = vessel._phi_to_s_interp(phi)
        error = abs(s_back - s)
        max_error = max(max_error, error)

    print(f"  最大误差: {max_error:.2e} mm")
    print(f"  ✅ 精度: {'PASS' if max_error < 1e-6 else 'FAIL'}")

    # 测试3: 曲率计算
    print("\n【测试3】曲率计算:")
    s_test = vessel._ellipsoid_half_arc / 2
    K = vessel.gaussian_curvature(s_test)
    k1, k2 = vessel.principal_curvatures(s_test)
    print(f"  s={s_test:.2f} mm:")
    print(f"    高斯曲率 K = {K:.6e} mm⁻²")
    print(f"    主曲率 k1 = {k1:.6e} mm⁻¹, k2 = {k2:.6e} mm⁻¹")
    print(f"    K理论值 ≈ k1·k2 = {k1*k2:.6e} mm⁻²")
    print(f"  ✅ 一致性: {'PASS' if abs(K - k1*k2) < 1e-10 else 'FAIL'}")

    # 测试4: 法向量
    print("\n【测试4】法向量单位化:")
    normal = vessel.surface_normal(s_test, 0.0)
    norm = np.linalg.norm(cyl_to_cart_vector(normal, vessel.point_on_surface(s_test, 0.0)))
    print(f"  法向量模: {norm:.10f}")
    print(f"  ✅ 单位化: {'PASS' if abs(norm - 1.0) < 1e-6 else 'FAIL'}")

    print("\n" + "=" * 60)
    print("所有测试完成!")
    print("=" * 60)
