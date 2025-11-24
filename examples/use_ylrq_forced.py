"""
AFP压力容器满铺路径规划 - 使用ylrq.stl（强制生成版）

强制生成轨迹，忽略严重缺陷检测，适合初步探索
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


def main():
    print("=" * 80)
    print("AFP压力容器满铺路径规划系统")
    print("基于ylrq.stl的强制生成版")
    print("=" * 80)

    # ========== 步骤1: 加载STL ==========
    stl_file = 'ylrq.stl'
    if not os.path.exists(stl_file):
        print(f"\n错误: 找不到文件 {stl_file}")
        return

    print(f"\n正在加载STL文件: {stl_file}")
    mesh = trimesh.load_mesh(stl_file)
    print(f"  顶点数: {len(mesh.vertices)}")
    print(f"  三角面片数: {len(mesh.faces)}")

    bounds = mesh.bounds
    print(f"\n几何边界:")
    print(f"  X: [{bounds[0][0]:.2f}, {bounds[1][0]:.2f}] mm (范围: {bounds[1][0]-bounds[0][0]:.2f} mm)")
    print(f"  Y: [{bounds[0][1]:.2f}, {bounds[1][1]:.2f}] mm (范围: {bounds[1][1]-bounds[0][1]:.2f} mm)")
    print(f"  Z: [{bounds[0][2]:.2f}, {bounds[1][2]:.2f}] mm (范围: {bounds[1][2]-bounds[0][2]:.2f} mm)")

    # ========== 步骤2: 设置几何参数 ==========
    # 根据STL分析：
    # X/Z方向半径约 183.8 mm
    # Y方向长度约 571 mm
    # 看起来是沿Y轴的旋转体

    print("\n" + "=" * 80)
    print("几何参数设置（根据STL分析）")
    print("=" * 80)

    # 手动设置参数 - 你可以根据实际情况调整
    R = 183.8       # 椭球长半轴
    b = 160.0       # 椭球短半轴（稍小）
    r0 = 10.0       # 极孔半径
    L = 250.0       # 筒体长度

    print(f"  R (长半轴): {R:.2f} mm")
    print(f"  b (短半轴): {b:.2f} mm")
    print(f"  r0 (极孔半径): {r0:.2f} mm")
    print(f"  L (筒体长度): {L:.2f} mm")

    vessel_geometry = VesselGeometry(R=R, b=b, r0=r0, L=L)
    print(f"\n  总弧长: {vessel_geometry.total_arc_length:.2f} mm")

    # ========== 步骤3: 铺放参数 ==========
    print("\n" + "=" * 80)
    print("铺放参数设置")
    print("=" * 80)

    tow_width = 12.7      # 丝束宽度 (mm) - 1/2英寸
    alpha_0 = 50.0        # 初始铺放角 (度)
    theta_0 = 0.0         # 初始环向角 (度)
    epsilon = 0.5         # 曲率补偿系数

    print(f"  丝束宽度: {tow_width} mm")
    print(f"  初始铺放角: {alpha_0}°")
    print(f"  曲率补偿系数: {epsilon}")

    # ========== 步骤4: 生成母轨迹 ==========
    print("\n" + "=" * 80)
    print("步骤4: 生成母轨迹")
    print("=" * 80)

    ref_generator = ReferenceTrajectory(vessel_geometry)
    reference_trajectory = ref_generator.generate_geodesic(
        alpha_0=alpha_0,
        theta_0=theta_0,
        num_points=150
    )
    print(f"  母轨迹点数: {len(reference_trajectory)}")

    # ========== 步骤5: 路径规划（放宽所有限制） ==========
    print("\n" + "=" * 80)
    print("步骤5: 路径规划（宽松模式）")
    print("=" * 80)

    planner = AdaptiveSingleTowPathPlanner(
        vessel_geometry=vessel_geometry,
        W=tow_width,
        Rmin=600.0,
        epsilon=epsilon
    )

    # 放宽阈值
    planner.threshold_gap = 0.5 * tow_width       # 50%
    planner.threshold_overlap = 0.5 * tow_width   # 50%

    print(f"  间隙阈值: {planner.threshold_gap:.2f} mm (50% 丝束宽度)")
    print(f"  重叠阈值: {planner.threshold_overlap:.2f} mm (50% 丝束宽度)")

    # ⭐ 关键：修改严重缺陷判定（monkey patch）
    # 让程序即使检测到缺陷也继续生成轨迹
    original_has_severe_defects = planner.has_severe_defects

    def relaxed_has_severe_defects(defects):
        """放宽严重缺陷判定"""
        if len(defects) == 0:
            return False

        # 计算严重缺陷数量（超过80%丝束宽度才算严重）
        severe_count = 0
        for d in defects:
            if d.magnitude > 0.8 * planner.W:
                severe_count += 1

        # 超过50%的点有严重缺陷才停止
        return severe_count / len(defects) > 0.5

    planner.has_severe_defects = relaxed_has_severe_defects
    print("  已放宽严重缺陷判定标准")

    # 规划路径
    print("\n开始规划路径...")
    all_paths, metrics = planner.plan_full_coverage_paths(
        alpha_0_initial=alpha_0,
        theta_0=theta_0,
        max_iterations=300
    )

    # ========== 步骤6: 导出结果 ==========
    print("\n" + "=" * 80)
    print("步骤6: 导出结果")
    print("=" * 80)

    output_dir = 'data'
    os.makedirs(output_dir, exist_ok=True)

    csv_file = os.path.join(output_dir, 'trajectories_ylrq_forced.csv')
    planner.export_trajectories_to_csv(csv_file)

    # ========== 结果摘要 ==========
    print("\n" + "=" * 80)
    print("结果摘要")
    print("=" * 80)
    print(f"  轨迹数量: {metrics['num_trajectories']}")
    print(f"  覆盖率: {metrics['coverage_ratio']*100:.2f}%")
    print(f"  最大间隙: {metrics['max_gap']:.2f} mm ({metrics['max_gap']/tow_width*100:.1f}% 丝束宽度)")
    print(f"  最大重叠: {metrics['max_overlap']:.2f} mm ({metrics['max_overlap']/tow_width*100:.1f}% 丝束宽度)")

    if 'avg_gap' in metrics:
        print(f"  平均间隙: {metrics['avg_gap']:.2f} mm")
        print(f"  平均重叠: {metrics['avg_overlap']:.2f} mm")

    print(f"\n输出文件:")
    print(f"  轨迹CSV: {csv_file}")

    # ========== 建议 ==========
    if metrics['num_trajectories'] < 5:
        print("\n⚠️ 轨迹数量较少，可能原因:")
        print("  1. 几何参数与实际STL不匹配")
        print("  2. 初始铺放角不合适")
        print("  3. 丝束宽度选择不当")
        print("\n建议调整:")
        print(f"  - 当前 alpha_0={alpha_0}°，尝试 45°-70°")
        print(f"  - 当前 tow_width={tow_width}mm，尝试 6.35mm 或 25.4mm")
        print(f"  - 当前 R={R}mm，b={b}mm，根据实际容器调整")

    # ========== 可视化提示 ==========
    print("\n" + "=" * 80)
    print("下一步操作")
    print("=" * 80)
    print("1. 查看轨迹数据:")
    print("   import pandas as pd")
    print(f"   df = pd.read_csv('{csv_file}')")
    print("   print(df.head())")
    print("\n2. 在3D软件中查看STL:")
    print(f"   打开 {stl_file} 查看原始容器形状")
    print("\n3. 调整参数重新运行:")
    print("   修改本文件中的 R, b, r0, L, tow_width, alpha_0 等参数")
    print("=" * 80)


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"\n错误: {e}")
        import traceback
        traceback.print_exc()
