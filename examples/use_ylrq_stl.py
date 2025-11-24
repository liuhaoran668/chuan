"""
AFP压力容器满铺路径规划 - 使用现有STL文件（改进版）

本示例演示如何使用已有的压力容器STL文件进行路径规划
包含放宽的缺陷检测阈值，适合实际工程应用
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

    # 估算容器参数（根据实际容器调整）
    # Y方向是最长的，可能是容器的轴向
    total_length_y = max_point[1] - min_point[1]
    max_radius_xz = max(max_point[0] - min_point[0], max_point[2] - min_point[2]) / 2.0

    print(f"\n估算参数:")
    print(f"  Y方向长度: {total_length_y:.2f} mm")
    print(f"  XZ平面半径: {max_radius_xz:.2f} mm")

    # 返回参数（根据你的容器实际情况调整）
    # 看起来你的容器是沿Y轴放置的
    geometry_params = {
        'R': max_radius_xz * 0.95,      # 椭球长半轴
        'b': max_radius_xz * 0.9,       # 椭球短半轴
        'r0': 10.0,                      # 极孔半径（需要你确认）
        'L': total_length_y * 0.4,      # 筒体长度（需要你确认）
        'mesh': mesh
    }

    return geometry_params


def main():
    print("=" * 80)
    print("AFP压力容器满铺路径规划系统")
    print("基于现有STL文件的路径规划（改进版）")
    print("=" * 80)

    # ========== 步骤1: 加载并分析STL文件 ==========
    stl_file = 'ylrq.stl'

    if not os.path.exists(stl_file):
        print(f"\n错误: 找不到文件 {stl_file}")
        print("请确保 ylrq.stl 文件在当前目录下")
        return

    geometry_params = analyze_stl_geometry(stl_file)

    # ========== 步骤2: 手动设置参数（根据你的容器调整） ==========
    print("\n" + "=" * 80)
    print("请根据你的实际容器调整以下参数")
    print("=" * 80)

    # ⭐ 这里需要你根据实际容器修改参数
    # 从STL分析来看，你的容器：
    # - X范围: [-183.79, 183.79] mm -> 直径约 367.6 mm，半径约 183.8 mm
    # - Y范围: [-285.49, 285.49] mm -> 长度约 571 mm
    # - Z范围: [-183.80, 183.80] mm -> 直径约 367.6 mm，半径约 183.8 mm
    # 所以看起来是一个沿Y轴放置的圆柱+椭球封头组合体

    R = 183.8       # 椭球长半轴（赤道半径, mm）
    b = 170.0       # 椭球短半轴（极向半径, mm）
    r0 = 15.0       # 极孔半径（mm）- 请根据实际调整
    L = 200.0       # 筒体长度（mm）- 请根据实际调整

    print(f"  椭球长半轴 R: {R:.2f} mm")
    print(f"  椭球短半轴 b: {b:.2f} mm")
    print(f"  极孔半径 r0: {r0:.2f} mm")
    print(f"  筒体长度 L: {L:.2f} mm")

    print("\n提示: 如果参数不准确，请修改上面的代码")
    input("\n按 Enter 继续，或 Ctrl+C 退出修改参数...")

    # ========== 步骤3: 创建几何模型 ==========
    print("\n步骤3: 创建压力容器几何模型")
    print("-" * 80)

    vessel_geometry = VesselGeometry(R=R, b=b, r0=r0, L=L)

    print(f"  椭球长半轴 R: {vessel_geometry.R:.2f} mm")
    print(f"  椭球短半轴 b: {vessel_geometry.b:.2f} mm")
    print(f"  极孔半径 r0: {vessel_geometry.r0:.2f} mm")
    print(f"  筒体长度 L: {vessel_geometry.L:.2f} mm")
    print(f"  总弧长: {vessel_geometry.total_arc_length:.2f} mm")

    # ========== 步骤4: 配置铺放参数 ==========
    print("\n步骤4: 配置铺放参数")
    print("-" * 80)

    tow_width = 6.35      # 丝束宽度(mm)
    alpha_0 = 55.0        # 初始铺放角(度) - 尝试不同角度
    theta_0 = 0.0         # 初始环向角(度)
    epsilon = 0.6         # 曲率补偿系数（较小值更保守）

    print(f"  丝束宽度: {tow_width} mm")
    print(f"  初始铺放角: {alpha_0}°")
    print(f"  曲率补偿系数: {epsilon}")

    # ========== 步骤5: 生成母轨迹 ==========
    print("\n步骤5: 生成母轨迹(测地线)")
    print("-" * 80)

    ref_generator = ReferenceTrajectory(vessel_geometry)
    reference_trajectory = ref_generator.generate_geodesic(
        alpha_0=alpha_0,
        theta_0=theta_0,
        num_points=300  # 增加采样点以提高精度
    )

    print(f"  母轨迹点数: {len(reference_trajectory)}")

    # ========== 步骤6: 执行曲率自适应偏置路径规划 ==========
    print("\n步骤6: 执行曲率自适应偏置路径规划")
    print("-" * 80)

    planner = AdaptiveSingleTowPathPlanner(
        vessel_geometry=vessel_geometry,
        W=tow_width,
        Rmin=500.0,      # 最小成型半径(mm)
        epsilon=epsilon
    )

    # ⭐ 关键：放宽缺陷检测阈值
    print("  放宽缺陷检测阈值...")
    planner.threshold_gap = 0.3 * tow_width       # 30% 丝束宽度（原来是10%）
    planner.threshold_overlap = 0.2 * tow_width   # 20% 丝束宽度（原来是5%）

    print(f"  间隙阈值: {planner.threshold_gap:.2f} mm ({planner.threshold_gap/tow_width*100:.0f}% 丝束宽度)")
    print(f"  重叠阈值: {planner.threshold_overlap:.2f} mm ({planner.threshold_overlap/tow_width*100:.0f}% 丝束宽度)")

    # 规划路径
    all_paths, metrics = planner.plan_full_coverage_paths(
        alpha_0_initial=alpha_0,
        theta_0=theta_0,
        max_iterations=200  # 增加最大迭代次数
    )

    # ========== 步骤7: 导出结果 ==========
    print("\n步骤7: 导出结果")
    print("-" * 80)

    # 创建输出目录
    output_dir = 'data'
    os.makedirs(output_dir, exist_ok=True)

    # 导出轨迹到CSV
    csv_file = os.path.join(output_dir, 'trajectories_ylrq.csv')
    planner.export_trajectories_to_csv(csv_file)

    # 保存原始STL文件的副本
    original_stl_copy = os.path.join(output_dir, 'ylrq_copy.stl')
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
    print(f"  平均间隙: {metrics['avg_gap']:.2f} mm")
    print(f"  平均重叠: {metrics['avg_overlap']:.2f} mm")
    print(f"  间隙数量: {metrics['num_gaps']}")
    print(f"  重叠数量: {metrics['num_overlaps']}")

    print(f"\n输出文件:")
    print(f"  原始STL: {original_stl_copy}")
    print(f"  轨迹CSV: {csv_file}")

    # ========== 参数调整建议 ==========
    if metrics['coverage_ratio'] < 0.8:
        print(f"\n⚠️ 注意: 覆盖率 {metrics['coverage_ratio']*100:.1f}% 低于 80%")
        print("建议:")
        print("  1. 调整初始铺放角（当前: {:.0f}°，尝试: 45°-70°）".format(alpha_0))
        print("  2. 检查几何参数是否与实际STL匹配")
        print("  3. 进一步放宽阈值（当前间隙阈值: {:.0f}%）".format(planner.threshold_gap/tow_width*100))

    if metrics['coverage_ratio'] >= 0.9:
        print(f"\n✅ 覆盖率良好: {metrics['coverage_ratio']*100:.1f}%")

    print("\n" + "=" * 80)
    print("你可以使用以下代码读取轨迹数据:")
    print("```python")
    print("import pandas as pd")
    print(f"df = pd.read_csv('{csv_file}')")
    print("print(df.head())")
    print("```")
    print("=" * 80)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n用户中断程序")
    except Exception as e:
        print(f"\n错误: {e}")
        import traceback
        traceback.print_exc()
