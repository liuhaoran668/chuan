"""
彩色轨迹可视化示例
展示新增的多色轨迹和褶皱高亮功能
"""

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))

from src.geometry.vessel_geometry import VesselGeometry
from src.trajectory.reference_trajectory import ReferenceTrajectory
from src.pathplanning.adaptive_path_planner import AdaptiveSingleTowPathPlanner
from src.visualization.visualizer import Visualizer
import numpy as np


def demo_colored_trajectories():
    """演示多色轨迹显示"""
    print("=== 演示1: 多色轨迹显示 ===\n")

    # 1. 创建几何体
    print("创建压力容器几何体...")
    vessel = VesselGeometry(R=183.8, b=160.0, r0=10.0, L=250.0)

    # 2. 生成参考轨迹
    print("生成参考轨迹...")
    ref_traj = ReferenceTrajectory(vessel)
    reference_trajectory = ref_traj.generate(
        alpha_0_deg=60.0,
        theta_0_deg=0.0,
        num_points=200
    )

    # 3. 规划多条轨迹（降低覆盖要求以快速生成示例）
    print("规划多条铺放轨迹...")
    planner = AdaptiveSingleTowPathPlanner(
        vessel=vessel,
        W=12.7,
        Rmin=500.0
    )

    # 放宽阈值以快速生成多条轨迹
    planner.threshold_gap = 0.3 * 12.7
    planner.threshold_overlap = 0.2 * 12.7

    trajectories = planner.plan_full_coverage_paths(
        reference_trajectory=reference_trajectory,
        max_iterations=10,  # 限制轨迹数量用于演示
        target_coverage_ratio=0.6  # 降低覆盖率要求
    )

    print(f"生成了 {len(trajectories)} 条轨迹\n")

    # 4. 使用新的彩色可视化功能
    print("使用多色显示轨迹...")
    Visualizer.plot_trajectories_colored(
        trajectories=trajectories,
        cmap='tab20',
        legend=True,
        title=f"AFP铺放轨迹 - 彩色显示 ({len(trajectories)}条)",
        save_path='data/colored_trajectories.png'
    )


def demo_wrinkle_highlighting():
    """演示褶皱区域高亮"""
    print("\n=== 演示2: 褶皱区域高亮 ===\n")

    # 1. 创建几何体
    vessel = VesselGeometry(R=183.8, b=160.0, r0=10.0, L=250.0)

    # 2. 生成参考轨迹
    ref_traj = ReferenceTrajectory(vessel)
    reference_trajectory = ref_traj.generate(
        alpha_0_deg=60.0,
        theta_0_deg=0.0,
        num_points=200
    )

    # 3. 规划多条轨迹
    planner = AdaptiveSingleTowPathPlanner(vessel=vessel, W=12.7, Rmin=500.0)
    planner.threshold_gap = 0.3 * 12.7
    planner.threshold_overlap = 0.2 * 12.7

    trajectories = planner.plan_full_coverage_paths(
        reference_trajectory=reference_trajectory,
        max_iterations=8,
        target_coverage_ratio=0.5
    )

    print(f"生成了 {len(trajectories)} 条轨迹")

    # 4. 模拟褶皱数据（实际应用中从缺陷检测器获取）
    wrinkles = []
    if len(trajectories) > 0:
        # 在第一条轨迹的中间区域模拟褶皱
        traj_0_len = len(trajectories[0])
        wrinkles.append({
            'traj_id': 0,
            'start_idx': traj_0_len // 3,
            'end_idx': traj_0_len // 2
        })

    if len(trajectories) > 2:
        # 在第三条轨迹模拟褶皱
        traj_2_len = len(trajectories[2])
        wrinkles.append({
            'traj_id': 2,
            'start_idx': traj_2_len // 2,
            'end_idx': 2 * traj_2_len // 3
        })

    print(f"模拟了 {len(wrinkles)} 个褶皱区域\n")

    # 5. 使用褶皱高亮功能
    print("显示带褶皱高亮的轨迹...")
    Visualizer.plot_trajectories_colored(
        trajectories=trajectories,
        cmap='tab20',
        legend=True,
        title=f"AFP铺放轨迹 - 褶皱高亮 ({len(wrinkles)}个褶皱)",
        save_path='data/trajectories_with_wrinkles.png',
        wrinkles=wrinkles
    )


def demo_csv_visualization():
    """演示从CSV文件读取并可视化"""
    print("\n=== 演示3: CSV文件可视化 ===\n")

    csv_file = 'data/trajectories.csv'

    # 检查文件是否存在
    if not os.path.exists(csv_file):
        print(f"警告：找不到文件 {csv_file}")
        print("请先运行 examples/main_demo.py 生成轨迹数据")
        return

    # 模拟褶皱数据
    wrinkles = [
        {'traj_id': 0, 'start_idx': 20, 'end_idx': 40},
        {'traj_id': 1, 'start_idx': 30, 'end_idx': 50}
    ]

    print(f"从CSV文件读取轨迹: {csv_file}")
    Visualizer.plot_from_csv(
        csv_path=csv_file,
        cmap='tab20',
        legend=True,
        title="AFP铺放轨迹 - 从CSV加载",
        save_path='data/trajectories_from_csv.png',
        wrinkles=wrinkles
    )


def demo_custom_colormap():
    """演示自定义颜色映射"""
    print("\n=== 演示4: 自定义颜色映射 ===\n")

    # 创建几何体和轨迹
    vessel = VesselGeometry(R=183.8, b=160.0, r0=10.0, L=250.0)
    ref_traj = ReferenceTrajectory(vessel)
    reference_trajectory = ref_traj.generate(alpha_0_deg=60.0, num_points=200)

    planner = AdaptiveSingleTowPathPlanner(vessel=vessel, W=12.7, Rmin=500.0)
    planner.threshold_gap = 0.3 * 12.7
    planner.threshold_overlap = 0.2 * 12.7

    trajectories = planner.plan_full_coverage_paths(
        reference_trajectory=reference_trajectory,
        max_iterations=6,
        target_coverage_ratio=0.5
    )

    print(f"生成了 {len(trajectories)} 条轨迹\n")

    # 测试不同的colormap
    colormaps = ['tab20', 'Set3', 'viridis', 'rainbow']

    for cmap_name in colormaps:
        print(f"使用 {cmap_name} 颜色映射...")
        Visualizer.plot_trajectories_colored(
            trajectories=trajectories,
            cmap=cmap_name,
            legend=True,
            title=f"AFP铺放轨迹 - {cmap_name}",
            save_path=f'data/trajectories_{cmap_name}.png'
        )


if __name__ == '__main__':
    print("AFP彩色轨迹可视化演示\n")
    print("=" * 60)

    # 创建输出目录
    os.makedirs('data', exist_ok=True)

    # 运行演示
    try:
        demo_colored_trajectories()
        demo_wrinkle_highlighting()
        demo_csv_visualization()
        # demo_custom_colormap()  # 可选：测试不同颜色映射

        print("\n" + "=" * 60)
        print("所有演示完成！")
        print("生成的图像保存在 data/ 目录下")

    except KeyboardInterrupt:
        print("\n\n用户中断演示")
    except Exception as e:
        print(f"\n错误：{e}")
        import traceback
        traceback.print_exc()
