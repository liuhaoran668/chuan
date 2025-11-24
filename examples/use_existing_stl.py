"""
AFP压力容器满铺路径规划 - 使用现有STL文件

本示例演示如何使用已有的压力容器STL文件进行路径规划
"""

import numpy as np
import sys
import os
import trimesh

# 添加src路径
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from geometry import VesselGeometry
from trajectory import ReferenceTrajectory
from pathplanning import AdaptiveSingleTowPathPlanner


def analyze_stl_geometry(stl_file):
    """
    分析STL文件，提取容器几何参数

    参数:
        stl_file: STL文件路径

    返回:
        geometry_params: 几何参数字典
    """
    print(f"\n正在加载STL文件: {stl_file}")

    # 使用trimesh加载STL
    mesh = trimesh.load_mesh(stl_file)

    print(f"  顶点数: {len(mesh.vertices)}")
    print(f"  三角面片数: {len(mesh.faces)}")

    # 分析几何边界
    bounds = mesh.bounds
    min_point = bounds[0]
    max_point = bounds[1]

    print(f"\n几何边界分析:")
    print(f"  X范围: [{min_point[0]:.2f}, {max_point[0]:.2f}] mm")
    print(f"  Y范围: [{min_point[1]:.2f}, {max_point[1]:.2f}] mm")
    print(f"  Z范围: [{min_point[2]:.2f}, {max_point[2]:.2f}] mm")

    # 估算容器参数
    # 假设容器是竖直放置的（Z轴方向）
    total_height = max_point[2] - min_point[2]
    max_radius = max(max_point[0] - min_point[0], max_point[1] - min_point[1]) / 2.0

    print(f"\n估算参数:")
    print(f"  总高度: {total_height:.2f} mm")
    print(f"  最大半径: {max_radius:.2f} mm")

    # 返回参数（用户可以手动调整）
    geometry_params = {
        'R': max_radius * 0.95,      # 椭球长半轴（稍小于最大半径）
        'b': max_radius * 0.9,       # 椭球短半轴
        'r0': max_radius * 0.2,      # 极孔半径（估算）
        'L': total_height * 0.5,     # 筒体长度（估算）
        'mesh': mesh
    }

    return geometry_params


def main():
    print("=" * 80)
    print("AFP压力容器满铺路径规划系统")
    print("基于现有STL文件的路径规划")
    print("=" * 80)

    # ========== 步骤1: 加载并分析STL文件 ==========
    stl_file = 'ylrq.stl'

    if not os.path.exists(stl_file):
        print(f"\n错误: 找不到文件 {stl_file}")
        print("请确保 ylrq.stl 文件在当前目录下")
        return

    geometry_params = analyze_stl_geometry(stl_file)

    # ========== 步骤2: 用户确认/调整参数 ==========
    print("\n" + "=" * 80)
    print("根据STL文件分析，建议使用以下参数:")
    print("=" * 80)
    print(f"  椭球长半轴 R: {geometry_params['R']:.2f} mm")
    print(f"  椭球短半轴 b: {geometry_params['b']:.2f} mm")
    print(f"  极孔半径 r0: {geometry_params['r0']:.2f} mm")
    print(f"  筒体长度 L: {geometry_params['L']:.2f} mm")

    print("\n提示: 如果参数不准确，请在代码中手动修改")
    input("\n按 Enter 继续，或 Ctrl+C 退出修改参数...")

    # ========== 步骤3: 创建几何模型 ==========
    print("\n步骤3: 创建压力容器几何模型")
    print("-" * 80)

    vessel_geometry = VesselGeometry(
        R=geometry_params['R'],
        b=geometry_params['b'],
        r0=geometry_params['r0'],
        L=geometry_params['L']
    )

    print(f"  椭球长半轴 R: {vessel_geometry.R:.2f} mm")
    print(f"  椭球短半轴 b: {vessel_geometry.b:.2f} mm")
    print(f"  极孔半径 r0: {vessel_geometry.r0:.2f} mm")
    print(f"  筒体长度 L: {vessel_geometry.L:.2f} mm")
    print(f"  总弧长: {vessel_geometry.total_arc_length:.2f} mm")

    # ========== 步骤4: 生成母轨迹 ==========
    print("\n步骤4: 生成母轨迹(测地线)")
    print("-" * 80)

    alpha_0 = 60.0  # 初始铺放角(度)
    theta_0 = 0.0   # 初始环向角(度)

    print(f"  初始铺放角: {alpha_0}°")
    print(f"  初始环向角: {theta_0}°")

    ref_generator = ReferenceTrajectory(vessel_geometry)
    reference_trajectory = ref_generator.generate_geodesic(
        alpha_0=alpha_0,
        theta_0=theta_0,
        num_points=200
    )

    print(f"  母轨迹点数: {len(reference_trajectory)}")

    # ========== 步骤5: 执行曲率自适应偏置路径规划 ==========
    print("\n步骤5: 执行曲率自适应偏置路径规划")
    print("-" * 80)

    tow_width = 6.35  # 丝束宽度(mm)，可以根据实际调整

    print(f"  丝束宽度: {tow_width} mm")

    planner = AdaptiveSingleTowPathPlanner(
        vessel_geometry=vessel_geometry,
        W=tow_width,
        Rmin=300.0,  # 最小成型半径(mm)
        epsilon=0.8  # 曲率补偿系数
    )

    # 规划路径
    all_paths, metrics = planner.plan_full_coverage_paths(
        alpha_0_initial=alpha_0,
        theta_0=theta_0,
        max_iterations=100
    )

    # ========== 步骤6: 导出结果 ==========
    print("\n步骤6: 导出结果")
    print("-" * 80)

    # 创建输出目录
    output_dir = 'data'
    os.makedirs(output_dir, exist_ok=True)

    # 导出轨迹到CSV
    csv_file = os.path.join(output_dir, 'trajectories_from_stl.csv')
    planner.export_trajectories_to_csv(csv_file)

    # 保存原始STL文件的副本
    original_stl_copy = os.path.join(output_dir, 'original_vessel.stl')
    import shutil
    shutil.copy(stl_file, original_stl_copy)
    print(f"  原始STL副本: {original_stl_copy}")

    # ========== 完成 ==========
    print("\n" + "=" * 80)
    print("路径规划完成!")
    print("=" * 80)
    print(f"\n结果摘要:")
    print(f"  轨迹数量: {metrics['num_trajectories']}")
    print(f"  覆盖率: {metrics['coverage_ratio']*100:.2f}%")
    print(f"  最大间隙: {metrics['max_gap']:.2f} mm ({metrics['max_gap']/tow_width*100:.1f}% 丝束宽度)")
    print(f"  最大重叠: {metrics['max_overlap']:.2f} mm ({metrics['max_overlap']/tow_width*100:.1f}% 丝束宽度)")
    print(f"\n输出文件:")
    print(f"  原始STL: {original_stl_copy}")
    print(f"  轨迹CSV: {csv_file}")

    # ========== 参数调整建议 ==========
    if metrics['coverage_ratio'] < 0.5:
        print(f"\n⚠️ 注意: 覆盖率较低 ({metrics['coverage_ratio']*100:.1f}%)")
        print("建议调整参数:")
        print("  1. 放宽缺陷检测阈值（修改 planner.threshold_gap 和 threshold_overlap）")
        print("  2. 调整初始铺放角（尝试 45°, 50°, 55°, 60°, 70°）")
        print("  3. 检查几何参数是否与实际STL匹配")

    print("\n" + "=" * 80)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n用户中断程序")
    except Exception as e:
        print(f"\n错误: {e}")
        import traceback
        traceback.print_exc()
