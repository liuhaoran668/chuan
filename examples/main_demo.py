"""
AFP压力容器满铺路径规划 - 完整示例

本示例演示:
1. 创建压力容器几何模型
2. 生成三角网格
3. 生成母轨迹
4. 执行曲率自适应偏置
5. 可视化结果
"""

import numpy as np
import sys
import os

# 添加src路径
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from geometry import VesselGeometry
from meshing import AdaptiveMeshGenerator
from trajectory import ReferenceTrajectory
from pathplanning import AdaptiveSingleTowPathPlanner
from visualization import Visualizer


def main():
    print("=" * 80)
    print("AFP压力容器满铺路径规划系统")
    print("基于曲率自适应偏置的单丝束铺放算法")
    print("=" * 80)

    # ========== 步骤1: 定义压力容器几何 ==========
    print("\n步骤1: 定义压力容器几何参数")
    print("-" * 80)

    vessel_geometry = VesselGeometry(
        R=53.0,      # 椭球长半轴(赤道半径, mm)
        b=50.0,      # 椭球短半轴(极向半径, mm)
        r0=10.0,     # 极孔半径(mm)
        L=200.0      # 筒体长度(mm)
    )

    print(f"  椭球长半轴 R: {vessel_geometry.R} mm")
    print(f"  椭球短半轴 b: {vessel_geometry.b} mm")
    print(f"  极孔半径 r0: {vessel_geometry.r0} mm")
    print(f"  筒体长度 L: {vessel_geometry.L} mm")
    print(f"  总弧长: {vessel_geometry.total_arc_length:.2f} mm")

    # ========== 步骤2: 生成三角网格 ==========
    print("\n步骤2: 生成自适应三角网格")
    print("-" * 80)

    tow_width = 6.35  # 丝束宽度(mm)

    mesh_generator = AdaptiveMeshGenerator(
        geometry=vessel_geometry,
        tow_width=tow_width,
        K_threshold=0.01
    )

    # 生成网格
    print("  正在生成网格...")
    vertices, faces = mesh_generator.generate_full_mesh(n_meridians=36)
    print(f"  顶点数: {len(vertices)}")
    print(f"  三角形数: {len(faces)}")

    # 保存网格
    output_dir = os.path.join(os.path.dirname(__file__), '..', 'data')
    os.makedirs(output_dir, exist_ok=True)

    mesh_file = os.path.join(output_dir, 'vessel_mesh.obj')
    mesh_generator.save_mesh_to_obj(mesh_file, n_meridians=36)

    # ========== 步骤3: 生成母轨迹 ==========
    print("\n步骤3: 生成母轨迹(测地线)")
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

    # ========== 步骤4: 执行曲率自适应偏置路径规划 ==========
    print("\n步骤4: 执行曲率自适应偏置路径规划")
    print("-" * 80)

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

    # ========== 步骤5: 导出结果 ==========
    print("\n步骤5: 导出结果")
    print("-" * 80)

    # 导出轨迹到CSV
    csv_file = os.path.join(output_dir, 'trajectories.csv')
    planner.export_trajectories_to_csv(csv_file)

    # ========== 步骤6: 可视化 ==========
    print("\n步骤6: 可视化结果")
    print("-" * 80)

    # 可视化网格
    print("  正在生成网格可视化...")
    # Visualizer.plot_mesh_3d(
    #     vertices, faces,
    #     title="压力容器三角网格",
    #     save_path=os.path.join(output_dir, 'mesh_3d.png')
    # )

    # 可视化母轨迹
    print("  正在生成母轨迹可视化...")
    # Visualizer.plot_single_trajectory_2d(
    #     reference_trajectory,
    #     title="母轨迹分析",
    #     save_path=os.path.join(output_dir, 'reference_trajectory.png')
    # )

    # 可视化所有轨迹
    print("  正在生成所有轨迹可视化...")
    # Visualizer.plot_trajectories_3d(
    #     all_paths,
    #     title="AFP铺放轨迹族",
    #     save_path=os.path.join(output_dir, 'all_trajectories_3d.png')
    # )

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
    print(f"  网格文件: {mesh_file}")
    print(f"  轨迹CSV: {csv_file}")
    print("\n" + "=" * 80)


if __name__ == "__main__":
    main()
