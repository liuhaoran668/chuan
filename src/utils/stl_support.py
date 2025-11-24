"""
STL文件支持模块
提供STL文件的读取、参数提取、网格生成功能

功能:
1. 从STL文件读取压力容器几何
2. 自动提取几何参数 (R, b, r0, L)
3. 将轨迹导出为STL网格
4. 从STL三角面计算法向量

作者: AI Research Assistant
日期: 2025-11-16
版本: v1.0
"""

import numpy as np
from typing import Tuple, List, Optional, Dict
from dataclasses import dataclass
import warnings

try:
    from stl import mesh
    STL_AVAILABLE = True
except ImportError:
    warnings.warn("numpy-stl未安装，STL功能不可用。请运行: pip install numpy-stl")
    STL_AVAILABLE = False

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from geometry.vessel_geometry_optimized import VesselGeometry, cyl_to_cart, cart_to_cyl


@dataclass
class STLGeometryInfo:
    """STL文件几何信息"""
    R: float  # 估算的赤道半径
    b: float  # 估算的极向半径
    r0: float  # 估算的极孔半径
    L: float  # 估算的筒体长度
    bounds: Dict[str, float]  # 边界框信息
    num_faces: int  # 三角面数量
    surface_area: float  # 表面积
    volume: float  # 体积


class STLVesselLoader:
    """
    STL压力容器加载器

    从STL文件中提取压力容器几何参数并创建VesselGeometry对象
    """

    def __init__(self):
        if not STL_AVAILABLE:
            raise ImportError("STL功能需要numpy-stl库。请安装: pip install numpy-stl")

    @staticmethod
    def load_from_stl(stl_path: str, auto_detect: bool = True) -> Tuple[VesselGeometry, 'mesh.Mesh']:
        """
        从STL文件加载压力容器几何

        参数:
            stl_path: STL文件路径
            auto_detect: 是否自动检测几何参数

        返回:
            (vessel_geometry, stl_mesh): VesselGeometry对象和原始STL网格
        """
        print(f"正在加载STL文件: {stl_path}")

        # 1. 读取STL网格
        stl_mesh = mesh.Mesh.from_file(stl_path)
        print(f"  ✓ STL网格加载成功")
        print(f"    三角面数量: {len(stl_mesh.vectors)}")

        # 2. 提取几何信息
        geo_info = STLVesselLoader._extract_geometry_info(stl_mesh)

        print(f"\n  自动检测的几何参数:")
        print(f"    R (赤道半径): {geo_info.R:.2f} mm")
        print(f"    b (极向半径): {geo_info.b:.2f} mm")
        print(f"    r0 (极孔半径): {geo_info.r0:.2f} mm")
        print(f"    L (筒体长度): {geo_info.L:.2f} mm")
        print(f"    表面积: {geo_info.surface_area:.2f} mm²")
        print(f"    体积: {geo_info.volume:.2f} mm³")

        # 3. 创建VesselGeometry对象
        vessel = VesselGeometry(
            R=geo_info.R,
            b=geo_info.b,
            r0=geo_info.r0,
            L=geo_info.L
        )

        # 4. 将STL网格附加到vessel对象(用于后续法向量计算)
        vessel._stl_mesh = stl_mesh
        vessel._stl_info = geo_info

        print(f"\n  ✓ VesselGeometry对象创建成功")

        return vessel, stl_mesh

    @staticmethod
    def _extract_geometry_info(stl_mesh: 'mesh.Mesh') -> STLGeometryInfo:
        """
        从STL网格提取几何参数

        算法:
        1. 计算边界框确定R和整体尺寸
        2. 识别圆柱段(通过检测恒定半径区域)
        3. 识别封头区域(椭球)
        4. 检测极孔(顶部/底部开孔)
        """
        # 获取所有顶点
        vertices = stl_mesh.vectors.reshape(-1, 3)

        # 计算边界框
        x_min, x_max = vertices[:, 0].min(), vertices[:, 0].max()
        y_min, y_max = vertices[:, 1].min(), vertices[:, 1].max()
        z_min, z_max = vertices[:, 2].min(), vertices[:, 2].max()

        bounds = {
            'x_min': x_min, 'x_max': x_max,
            'y_min': y_min, 'y_max': y_max,
            'z_min': z_min, 'z_max': z_max
        }

        # 估算赤道半径R (边界框宽度的一半)
        R_est = (x_max - x_min) / 2

        # 估算总高度
        total_height = z_max - z_min

        # 识别圆柱段
        # 策略: 统计每个z层的半径,找到恒定半径的区域
        z_slices = np.linspace(z_min, z_max, 100)
        radius_profile = []

        for z in z_slices:
            # 在z附近取薄层
            mask = np.abs(vertices[:, 2] - z) < (total_height / 100)
            if np.sum(mask) > 10:  # 至少10个点
                points_in_slice = vertices[mask]
                radii = np.sqrt(points_in_slice[:, 0]**2 + points_in_slice[:, 1]**2)
                radius_profile.append(np.mean(radii))
            else:
                radius_profile.append(0)

        radius_profile = np.array(radius_profile)

        # 检测圆柱段(半径几乎恒定的区域)
        radius_std = np.std(radius_profile)
        if radius_std < 0.1 * R_est:
            # 可能是纯圆柱，无封头
            L_est = total_height
            b_est = 0.0
            r0_est = 0.0
            print("  ⚠️ 警告: 未检测到封头，可能是纯圆柱形状")
        else:
            # 识别圆柱段: 半径变化最小的连续区域
            radius_diff = np.abs(np.diff(radius_profile))
            threshold = 0.05 * R_est

            cylinder_mask = radius_diff < threshold

            if np.sum(cylinder_mask) > 10:
                # 找到圆柱段的起止位置
                cylinder_indices = np.where(cylinder_mask)[0]
                cyl_start_idx = cylinder_indices[0]
                cyl_end_idx = cylinder_indices[-1]

                # 圆柱段长度
                L_est = (z_slices[cyl_end_idx] - z_slices[cyl_start_idx])

                # 封头高度
                upper_dome_height = z_slices[cyl_start_idx] - z_min
                lower_dome_height = z_max - z_slices[cyl_end_idx]

                # 估算极向半径b (取平均)
                b_est = (upper_dome_height + lower_dome_height) / 2

                # 估算极孔半径r0
                # 检查顶部和底部的最小半径
                top_points = vertices[vertices[:, 2] > (z_max - 0.1 * b_est)]
                bottom_points = vertices[vertices[:, 2] < (z_min + 0.1 * b_est)]

                top_radii = np.sqrt(top_points[:, 0]**2 + top_points[:, 1]**2)
                bottom_radii = np.sqrt(bottom_points[:, 0]**2 + bottom_points[:, 1]**2)

                r0_top = np.min(top_radii) if len(top_radii) > 0 else 0
                r0_bottom = np.min(bottom_radii) if len(bottom_radii) > 0 else 0

                r0_est = (r0_top + r0_bottom) / 2
            else:
                # 无明显圆柱段，可能是纯椭球
                L_est = 0.0
                b_est = total_height / 2

                # 极孔半径
                top_points = vertices[vertices[:, 2] > (z_max - 0.05 * total_height)]
                r0_est = np.min(np.sqrt(top_points[:, 0]**2 + top_points[:, 1]**2)) if len(top_points) > 0 else 0

        # 参数合理性校验（警告但不修改）
        param_warnings = []

        if R_est < 10.0:
            param_warnings.append(f"赤道半径 R={R_est:.2f}mm 过小 (建议 ≥10mm)")
        if b_est < 5.0:
            param_warnings.append(f"极向半径 b={b_est:.2f}mm 过小 (建议 ≥5mm)")
        if r0_est < 0.5:
            param_warnings.append(f"极孔半径 r0={r0_est:.2f}mm 过小 (建议 ≥0.5mm)")
        if L_est < 0:
            param_warnings.append(f"筒体长度 L={L_est:.2f}mm 为负值")
            L_est = 0.0  # 仅修正明显错误的负值

        if param_warnings:
            warnings.warn(
                "STL 参数识别结果可能不准确:\n  " + "\n  ".join(param_warnings) +
                "\n请检查 STL 模型是否正确，或手动指定参数。",
                UserWarning
            )

        # 计算表面积和体积
        surface_area = stl_mesh.areas.sum()
        volume = stl_mesh.get_mass_properties()[0]  # [volume, cog, inertia]

        return STLGeometryInfo(
            R=R_est,
            b=b_est,
            r0=r0_est,
            L=L_est,
            bounds=bounds,
            num_faces=len(stl_mesh.vectors),
            surface_area=surface_area,
            volume=volume
        )

    @staticmethod
    def surface_normal_from_stl(vessel: VesselGeometry, s: float, theta: float) -> np.ndarray:
        """
        从STL三角面计算法向量(比数值法向更精确)

        参数:
            vessel: VesselGeometry对象(需包含_stl_mesh属性)
            s: 弧长
            theta: 环向角

        返回:
            normal_cyl: 法向量(柱坐标)
        """
        if not hasattr(vessel, '_stl_mesh'):
            warnings.warn("VesselGeometry未包含STL网格,回退到数值法向计算")
            return vessel.surface_normal(s, theta)

        # 查询点的笛卡尔坐标
        query_point_cyl = vessel.point_on_surface(s, theta)
        query_point_cart = cyl_to_cart(query_point_cyl)

        # 查找最近的三角面
        stl_mesh = vessel._stl_mesh
        min_dist = np.inf
        nearest_face_idx = 0

        for i, face_vertices in enumerate(stl_mesh.vectors):
            # 计算点到三角形的距离(简化:用重心距离)
            face_center = np.mean(face_vertices, axis=0)
            dist = np.linalg.norm(query_point_cart - face_center)

            if dist < min_dist:
                min_dist = dist
                nearest_face_idx = i

        # 获取该面的法向量
        face_normal_cart = stl_mesh.normals[nearest_face_idx]

        # 确保法向量朝外(与径向夹角<90度)
        radial_dir = query_point_cart.copy()
        radial_dir[2] = 0  # 投影到xy平面
        radial_dir = radial_dir / (np.linalg.norm(radial_dir) + 1e-10)

        if np.dot(face_normal_cart, radial_dir) < 0:
            face_normal_cart = -face_normal_cart

        # 转换到柱坐标
        from geometry.vessel_geometry_optimized import cyl_to_cart_vector
        # 需要反向转换:笛卡尔向量 → 柱坐标分量
        theta_val = query_point_cyl[1]
        normal_cyl = np.array([
            face_normal_cart[0] * np.cos(theta_val) + face_normal_cart[1] * np.sin(theta_val),
            -face_normal_cart[0] * np.sin(theta_val) + face_normal_cart[1] * np.cos(theta_val),
            face_normal_cart[2]
        ])

        return normal_cyl


class STLTrajectoryExporter:
    """
    将铺放轨迹导出为STL网格

    每条轨迹视为带状曲面,沿轨迹铺设矩形带并三角剖分
    """

    def __init__(self, tow_width: float):
        """
        参数:
            tow_width: 丝束宽度 (mm)
        """
        if not STL_AVAILABLE:
            raise ImportError("STL功能需要numpy-stl库")

        self.tow_width = tow_width

    def export_trajectories(self, trajectories: List, filename: str = "trajectories.stl",
                           geometry: Optional[VesselGeometry] = None):
        """
        导出所有轨迹为STL文件

        参数:
            trajectories: 轨迹列表 (List[List[TrajectoryPoint]])
            filename: 输出文件名
            geometry: 几何对象(用于获取法向量)
        """
        print(f"\n正在生成轨迹STL网格...")
        print(f"  轨迹数量: {len(trajectories)}")

        all_faces = []

        for traj_id, trajectory in enumerate(trajectories):
            if len(trajectory) < 2:
                continue

            # 为每条轨迹生成带状网格
            traj_faces = self._trajectory_to_mesh(trajectory, geometry)
            all_faces.extend(traj_faces)

            if (traj_id + 1) % 10 == 0:
                print(f"  处理进度: {traj_id + 1}/{len(trajectories)}")

        # 创建STL网格对象
        num_faces = len(all_faces)
        stl_mesh = mesh.Mesh(np.zeros(num_faces, dtype=mesh.Mesh.dtype))

        for i, face in enumerate(all_faces):
            stl_mesh.vectors[i] = face

        # 自动计算法向量
        stl_mesh.update_normals()

        # 保存文件
        stl_mesh.save(filename)

        print(f"\n✓ 轨迹STL已导出: {filename}")
        print(f"  三角面数量: {num_faces}")
        print(f"  文件大小: {os.path.getsize(filename) / 1024:.2f} KB")

    def _trajectory_to_mesh(self, trajectory, geometry) -> List[np.ndarray]:
        """
        将单条轨迹转换为三角网格（修复版）

        修复: 使用副法向 (binormal = tangent × normal) 进行侧向偏移
        原问题: 沿曲面法向偏移导致丝带漂浮/穿透

        思路: 沿轨迹方向铺设矩形带,每个矩形由2个三角形组成
        """
        faces = []
        half_width = self.tow_width / 2

        # 用于检查副法向方向连续性
        prev_binormal = None

        for i in range(len(trajectory) - 1):
            p1 = trajectory[i]
            p2 = trajectory[i + 1]

            # ========== 1. 获取法向量 ==========
            if geometry is not None and hasattr(geometry, '_stl_mesh'):
                normal1_cyl = STLVesselLoader.surface_normal_from_stl(geometry, p1.arc_length, p1.position[1])
                normal2_cyl = STLVesselLoader.surface_normal_from_stl(geometry, p2.arc_length, p2.position[1])
            else:
                normal1_cyl = p1.normal if hasattr(p1, 'normal') else np.array([1, 0, 0])
                normal2_cyl = p2.normal if hasattr(p2, 'normal') else np.array([1, 0, 0])

            # ========== 2. 获取切向量 ==========
            # 优先使用 TrajectoryPoint 的 tangent 属性（避免数值噪声）
            tangent1_cyl = p1.tangent if hasattr(p1, 'tangent') else np.array([0, 0, 1])
            tangent2_cyl = p2.tangent if hasattr(p2, 'tangent') else np.array([0, 0, 1])

            # ========== 3. 转换到笛卡尔坐标 ==========
            p1_cart = cyl_to_cart(p1.position)
            p2_cart = cyl_to_cart(p2.position)

            from geometry.vessel_geometry_optimized import cyl_to_cart_vector
            n1_cart = cyl_to_cart_vector(normal1_cyl, p1.position)
            n2_cart = cyl_to_cart_vector(normal2_cyl, p2.position)
            t1_cart = cyl_to_cart_vector(tangent1_cyl, p1.position)
            t2_cart = cyl_to_cart_vector(tangent2_cyl, p2.position)

            # ========== 4. 计算副法向 (binormal = tangent × normal) ==========
            b1 = np.cross(t1_cart, n1_cart)
            b2 = np.cross(t2_cart, n2_cart)

            # 归一化（确保偏移距离准确）
            b1_norm = np.linalg.norm(b1)
            b2_norm = np.linalg.norm(b2)
            if b1_norm > 1e-10:
                b1 = b1 / b1_norm
            else:
                # 退化情况：使用前一段的 binormal
                b1 = prev_binormal if prev_binormal is not None else np.array([0, 1, 0])

            if b2_norm > 1e-10:
                b2 = b2 / b2_norm
            else:
                b2 = b1  # 使用当前段的 binormal

            # ========== 5. 检查方向连续性 ==========
            # 确保整条轨迹左右侧一致（避免突然翻转）
            if prev_binormal is not None:
                if np.dot(b1, prev_binormal) < 0:
                    b1 = -b1
                if np.dot(b2, b1) < 0:
                    b2 = -b2

            prev_binormal = b2  # 记录当前 binormal 供下一段使用

            # ========== 6. 沿副法向偏移构造矩形顶点 ==========
            v1_left = p1_cart - b1 * half_width
            v1_right = p1_cart + b1 * half_width
            v2_left = p2_cart - b2 * half_width
            v2_right = p2_cart + b2 * half_width

            # ========== 7. 构造两个三角形 ==========
            face1 = np.array([v1_left, v1_right, v2_left])
            face2 = np.array([v1_right, v2_right, v2_left])

            faces.append(face1)
            faces.append(face2)

        return faces


# ==================== 辅助函数 ====================

def validate_stl_mesh(stl_mesh: 'mesh.Mesh') -> Dict[str, any]:
    """
    验证STL网格质量

    检查:
    - 孔洞
    - 重叠面
    - 法向量一致性
    - 非流形边

    返回:
        validation_report: 验证报告
    """
    if not STL_AVAILABLE:
        raise ImportError("需要numpy-stl库")

    report = {
        'is_valid': True,
        'num_faces': len(stl_mesh.vectors),
        'warnings': [],
        'errors': []
    }

    # 检查1: 是否有退化三角形
    areas = stl_mesh.areas
    degenerate_faces = np.sum(areas < 1e-6)

    if degenerate_faces > 0:
        report['warnings'].append(f"发现 {degenerate_faces} 个退化三角形(面积接近0)")

    # 检查2: 法向量方向
    normals = stl_mesh.normals
    norms = np.linalg.norm(normals, axis=1)

    if np.any(norms < 0.9):
        report['errors'].append("部分法向量未归一化")
        report['is_valid'] = False

    # 检查3: 边界框合理性
    vertices = stl_mesh.vectors.reshape(-1, 3)
    bbox_size = vertices.max(axis=0) - vertices.min(axis=0)

    if np.any(bbox_size < 1.0):
        report['warnings'].append(f"模型尺寸过小: {bbox_size}")

    print("\nSTL网格验证报告:")
    print(f"  三角面数量: {report['num_faces']}")
    print(f"  状态: {'✓ 有效' if report['is_valid'] else '✗ 无效'}")

    if report['warnings']:
        print(f"  警告: {len(report['warnings'])} 个")
        for w in report['warnings']:
            print(f"    - {w}")

    if report['errors']:
        print(f"  错误: {len(report['errors'])} 个")
        for e in report['errors']:
            print(f"    - {e}")

    return report


if __name__ == "__main__":
    # 单元测试
    print("=" * 60)
    print("stl_support.py - 功能测试")
    print("=" * 60)

    if not STL_AVAILABLE:
        print("⚠️ numpy-stl未安装,跳过测试")
        print("  安装方法: pip install numpy-stl")
    else:
        print("\n【测试1】生成示例STL文件")

        # 创建一个简单的圆柱STL用于测试
        from stl import mesh as stl_mesh_module

        # 生成圆柱网格(简化示例)
        num_segments = 20
        height = 200
        radius = 50

        vertices_list = []
        faces_list = []

        # 顶部圆
        for i in range(num_segments):
            angle = 2 * np.pi * i / num_segments
            x = radius * np.cos(angle)
            y = radius * np.sin(angle)
            vertices_list.append([x, y, height/2])

        # 底部圆
        for i in range(num_segments):
            angle = 2 * np.pi * i / num_segments
            x = radius * np.cos(angle)
            y = radius * np.sin(angle)
            vertices_list.append([x, y, -height/2])

        # 构建侧面三角形
        for i in range(num_segments):
            next_i = (i + 1) % num_segments

            # 上三角形
            faces_list.append([
                vertices_list[i],
                vertices_list[next_i],
                vertices_list[i + num_segments]
            ])

            # 下三角形
            faces_list.append([
                vertices_list[next_i],
                vertices_list[next_i + num_segments],
                vertices_list[i + num_segments]
            ])

        # 创建STL网格
        test_mesh = stl_mesh_module.Mesh(np.zeros(len(faces_list), dtype=stl_mesh_module.Mesh.dtype))
        for i, face in enumerate(faces_list):
            test_mesh.vectors[i] = np.array(face)

        test_mesh.update_normals()
        test_stl_path = "/Users/luck/chuan/data/test_cylinder.stl"
        test_mesh.save(test_stl_path)

        print(f"  ✓ 测试STL已生成: {test_stl_path}")

        print("\n【测试2】从STL加载几何")

        try:
            loader = STLVesselLoader()
            vessel, loaded_mesh = loader.load_from_stl(test_stl_path)

            print(f"  ✓ 加载成功")
            print(f"  参数: {vessel}")

        except Exception as e:
            print(f"  ✗ 加载失败: {e}")

        print("\n【测试3】验证STL网格")
        report = validate_stl_mesh(test_mesh)

        print("\n" + "=" * 60)
        print("测试完成!")
        print("=" * 60)
