"""
快速测试彩色可视化功能
用于快速验证新功能是否正常工作
"""

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))

from src.geometry.vessel_geometry import VesselGeometry
from src.trajectory.reference_trajectory import ReferenceTrajectory
from src.pathplanning.adaptive_path_planner import AdaptiveSingleTowPathPlanner
from src.visualization.visualizer import Visualizer


def quick_test():
    """快速测试新功能"""
    print("快速测试彩色轨迹可视化功能\n")

    # 1. 创建小型测试数据
    print("创建测试数据...")
    vessel = VesselGeometry(R=100.0, b=90.0, r0=10.0, L=100.0)

    ref_traj = ReferenceTrajectory(vessel)
    reference_trajectory = ref_traj.generate(alpha_0_deg=60.0, num_points=100)

    planner = AdaptiveSingleTowPathPlanner(vessel=vessel, W=12.7, Rmin=300.0)
    planner.threshold_gap = 0.5 * 12.7
    planner.threshold_overlap = 0.3 * 12.7

    trajectories = planner.plan_full_coverage_paths(
        reference_trajectory=reference_trajectory,
        max_iterations=5,
        target_coverage_ratio=0.3
    )

    print(f"✓ 生成了 {len(trajectories)} 条轨迹")

    # 2. 测试多色显示
    print("\n测试1: 多色轨迹显示...")
    try:
        Visualizer.plot_trajectories_colored(
            trajectories=trajectories,
            cmap='tab20',
            legend=True,
            title="快速测试 - 多色轨迹"
        )
        print("✓ 多色显示测试通过")
    except Exception as e:
        print(f"✗ 多色显示测试失败: {e}")
        return False

    # 3. 测试褶皱高亮
    print("\n测试2: 褶皱高亮...")
    if len(trajectories) > 0:
        wrinkles = [{
            'traj_id': 0,
            'start_idx': 10,
            'end_idx': 30
        }]

        try:
            Visualizer.plot_trajectories_colored(
                trajectories=trajectories,
                wrinkles=wrinkles,
                title="快速测试 - 褶皱高亮"
            )
            print("✓ 褶皱高亮测试通过")
        except Exception as e:
            print(f"✗ 褶皱高亮测试失败: {e}")
            return False

    print("\n" + "=" * 40)
    print("所有测试通过！ ✓")
    return True


if __name__ == '__main__':
    try:
        success = quick_test()
        sys.exit(0 if success else 1)
    except KeyboardInterrupt:
        print("\n\n测试被中断")
        sys.exit(1)
    except Exception as e:
        print(f"\n错误: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
