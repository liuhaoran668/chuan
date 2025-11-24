"""
可视化 ylrq.stl 生成的轨迹数据
从 data/trajectories_ylrq_forced.csv 读取并显示
"""

import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))

from src.visualization.visualizer import Visualizer


def main():
    """主函数：可视化ylrq轨迹数据"""

    csv_file = 'data/trajectories_ylrq_forced.csv'

    print("=" * 60)
    print("YLRQ 压力容器轨迹可视化")
    print("=" * 60)

    # 检查文件
    if not os.path.exists(csv_file):
        print(f"错误：找不到文件 {csv_file}")
        return

    # 获取文件大小
    file_size = os.path.getsize(csv_file) / 1024 / 1024  # MB
    print(f"\n文件: {csv_file}")
    print(f"大小: {file_size:.2f} MB")

    # 统计轨迹数量
    with open(csv_file, 'r') as f:
        lines = f.readlines()
        last_line = lines[-1]
        traj_count = int(last_line.split(',')[0]) + 1
        total_points = len(lines) - 1  # 减去表头

    print(f"轨迹数量: {traj_count} 条")
    print(f"数据点总数: {total_points} 个")
    print(f"平均每条轨迹: {total_points // traj_count} 个点")

    print("\n正在读取并渲染轨迹（可能需要几秒钟）...")
    print("使用彩色显示，每条轨迹颜色不同\n")

    # 使用新的彩色可视化功能
    try:
        Visualizer.plot_from_csv(
            csv_path=csv_file,
            cmap='tab20',              # 20种分类颜色（会循环使用）
            legend=True,               # 显示图例（会自动简化）
            title=f"YLRQ 压力容器铺放轨迹 ({traj_count}条)",
            save_path='data/ylrq_colored_visualization.png'
        )

        print("\n" + "=" * 60)
        print("可视化完成！")
        print("图像已保存到: data/ylrq_colored_visualization.png")
        print("=" * 60)

    except Exception as e:
        print(f"\n错误：可视化失败 - {e}")
        import traceback
        traceback.print_exc()


def visualize_with_sample_wrinkles():
    """演示带褶皱高亮的可视化"""

    csv_file = 'data/trajectories_ylrq_forced.csv'

    print("\n" + "=" * 60)
    print("演示：带褶皱高亮的可视化")
    print("=" * 60)

    # 模拟褶皱数据（仅作演示）
    # 实际应用中应该从缺陷检测器获取真实数据
    wrinkles = [
        {'traj_id': 5, 'start_idx': 20, 'end_idx': 40},
        {'traj_id': 15, 'start_idx': 30, 'end_idx': 50},
        {'traj_id': 25, 'start_idx': 10, 'end_idx': 30},
    ]

    print(f"\n模拟了 {len(wrinkles)} 个褶皱区域（演示用途）")
    print("正在渲染...\n")

    try:
        Visualizer.plot_from_csv(
            csv_path=csv_file,
            cmap='tab20',
            legend=True,
            title=f"YLRQ 轨迹 - 褶皱高亮演示",
            save_path='data/ylrq_with_wrinkles_demo.png',
            wrinkles=wrinkles
        )

        print("\n带褶皱高亮的图像已保存到:")
        print("data/ylrq_with_wrinkles_demo.png")

    except Exception as e:
        print(f"错误：{e}")


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description='可视化YLRQ轨迹数据')
    parser.add_argument('--with-wrinkles', action='store_true',
                        help='演示褶皱高亮功能（使用模拟数据）')

    args = parser.parse_args()

    try:
        # 主可视化
        main()

        # 可选：演示褶皱高亮
        if args.with_wrinkles:
            visualize_with_sample_wrinkles()

    except KeyboardInterrupt:
        print("\n\n用户中断")
    except Exception as e:
        print(f"\n错误：{e}")
        import traceback
        traceback.print_exc()
