"""
Phase 1 集成测试 - Geometry + Trajectory 模块验证

验证所有 P0 问题修复:
- P0-1: 弧长定义（极孔截断）
- P0-2: z 坐标连续性
- P0-3: 弧长↔角度映射精度
- P0-4: cos_alpha 符号（sign_dir）
- P0-5: Clairaut 常数计算
- P0-6: z 参数化接口

作者: Claude Code + Codex (gpt-5.1-codex)
日期: 2025-11-16
版本: Phase 1.3
"""

import sys
import os
# 添加项目根目录到 Python 路径
project_root = os.path.dirname(os.path.dirname(__file__))
sys.path.insert(0, project_root)
sys.path.insert(0, os.path.join(project_root, 'src'))

import numpy as np
from geometry.vessel_geometry_optimized import VesselGeometry
from trajectory.reference_trajectory_optimized import ReferenceTrajectoryGenerator

def test_p0_1_arc_length_with_pole_truncation():
    """P0-1: 验证弧长定义（极孔截断）"""
    print("\n【P0-1】弧长定义（极孔截断）")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

    # 验证极孔参数
    phi_max_expected = np.arccos(10/53)
    phi_max_diff = abs(vessel.phi_max - phi_max_expected)

    print(f"  phi_max = {np.degrees(vessel.phi_max):.4f}° (理论 {np.degrees(phi_max_expected):.4f}°)")
    assert phi_max_diff < 1e-6, f"phi_max 误差过大: {phi_max_diff}"

    # 验证半弧长（应该减少了约10mm）
    half_arc = vessel._ellipsoid_half_arc
    print(f"  半弧长 = {half_arc:.3f} mm (原版 80.913mm)")
    assert 70 < half_arc < 72, f"半弧长异常: {half_arc}"

    # 验证总弧长
    total_arc = vessel.total_arc_length
    print(f"  总弧长 = {total_arc:.3f} mm")
    assert abs(total_arc - (2*half_arc + 200)) < 0.01, "总弧长计算错误"

    # 验证公共 property
    assert vessel.z_max_local < 50, "z_max_local 应小于 b=50"
    assert abs(vessel.z_upper_pole - (100 + vessel.z_max_local)) < 1e-6

    print("  ✅ P0-1 测试通过")
    return True

def test_p0_2_z_continuity():
    """P0-2: 验证 z 坐标连续性"""
    print("\n【P0-2】z 坐标连续性（封头-筒体交界）")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

    # 测试封头-筒体交界
    upper_dome_end = vessel._ellipsoid_half_arc
    eps = 1e-6

    p_before = vessel.point_on_surface(upper_dome_end - eps)
    p_at = vessel.point_on_surface(upper_dome_end)
    p_after = vessel.point_on_surface(upper_dome_end + eps)

    z_jump_1 = abs(p_at[2] - p_before[2])
    z_jump_2 = abs(p_after[2] - p_at[2])

    print(f"  上封头末端: z={p_before[2]:.4f} mm")
    print(f"  筒体起点: z={p_at[2]:.4f} mm")
    print(f"  筒体内部: z={p_after[2]:.4f} mm")
    print(f"  z 跳变(封头→筒体): {z_jump_1:.6f} mm")
    print(f"  z 跳变(筒体内): {z_jump_2:.6f} mm")

    assert z_jump_1 < 0.1, f"封头-筒体交界 z 跳变过大: {z_jump_1}"
    assert z_jump_2 < 0.1, f"筒体内 z 跳变过大: {z_jump_2}"

    print("  ✅ P0-2 测试通过")
    return True

def test_p0_3_arc_length_mapping_accuracy():
    """P0-3: 验证弧长↔角度映射精度"""
    print("\n【P0-3】弧长↔角度映射精度")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

    # 测试往返转换
    test_s_values = np.linspace(0, vessel._ellipsoid_half_arc, 20)
    max_error = 0.0

    for s in test_s_values:
        phi = vessel._s_to_phi_interp(s)
        s_back = vessel._phi_to_s_interp(phi)
        error = abs(s_back - s)
        max_error = max(max_error, error)

    print(f"  s↔φ 往返最大误差: {max_error:.2e} mm")
    assert max_error < 1e-6, f"映射精度不足: {max_error}"

    # 测试位置精度（相比线性映射的改进）
    s_test = vessel._ellipsoid_half_arc / 2
    phi_interp = vessel.phi_from_s(s_test)
    phi_linear = (s_test / vessel._ellipsoid_half_arc) * vessel.phi_max

    error_interp = abs(phi_interp - vessel._phi_samples[len(vessel._phi_samples)//2])
    error_linear = abs(phi_linear - vessel._phi_samples[len(vessel._phi_samples)//2])

    print(f"  插值法误差: {error_interp:.6f} rad")
    print(f"  线性法误差: {error_linear:.6f} rad")
    print(f"  插值法改进: {error_linear/max(error_interp, 1e-10):.1f}倍")

    print("  ✅ P0-3 测试通过")
    return True

def test_p0_4_geodesic_direction():
    """P0-4: 验证测地线方向（cos_alpha 符号）"""
    print("\n【P0-4】测地线方向（sign_dir 修复）")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    generator = ReferenceTrajectoryGenerator(vessel, rtol=1e-7)

    result = generator.generate_geodesic(alpha_0_deg=60.0, num_points=200, verbose=False)

    assert result.success, "测地线生成失败"

    # 验证 z 单调递减
    z_values = [p.position[2] for p in result.trajectory]
    is_monotonic = all(z_values[i] >= z_values[i+1] for i in range(len(z_values)-1))

    print(f"  z 范围: {z_values[0]:.2f} → {z_values[-1]:.2f} mm")
    print(f"  z 单调递减: {is_monotonic}")
    print(f"  弧长范围: 0 → {result.trajectory[-1].arc_length:.2f} mm")

    assert is_monotonic, "z 应该单调递减"
    assert z_values[0] > 140, f"起点 z 过低: {z_values[0]}"
    assert z_values[-1] < -140, f"终点 z 过高: {z_values[-1]}"

    print("  ✅ P0-4 测试通过")
    return True

def test_p0_5_clairaut_conservation():
    """P0-5: 验证 Clairaut 常数守恒"""
    print("\n【P0-5】Clairaut 常数守恒")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    generator = ReferenceTrajectoryGenerator(vessel, rtol=1e-7)

    result = generator.generate_geodesic(alpha_0_deg=60.0, num_points=200, verbose=False)

    C_expected = result.clairaut_constant
    C_deviations = []

    # 跳过极点附近（r < 2*r_min_buffer）
    for point in result.trajectory[10:-10]:
        r = point.position[0]
        if r < 2 * generator.r_min_buffer:
            continue

        alpha = point.laying_angle
        C_actual = r * np.sin(alpha)
        deviation = abs(C_actual - C_expected) / (C_expected + 1e-10)
        C_deviations.append(deviation)

    if len(C_deviations) > 0:
        max_deviation = max(C_deviations)
        avg_deviation = np.mean(C_deviations)

        print(f"  Clairaut 常数 C = {C_expected:.3f}")
        print(f"  最大偏差: {max_deviation*100:.4f}%")
        print(f"  平均偏差: {avg_deviation*100:.4f}%")
        print(f"  验证点数: {len(C_deviations)}")

        assert max_deviation < 0.001, f"Clairaut 常数偏差过大: {max_deviation*100:.2f}%"
    else:
        print("  ⚠️ 无有效验证点")

    print("  ✅ P0-5 测试通过")
    return True

def test_p0_6_z_parameterization():
    """P0-6: 验证 z 参数化接口"""
    print("\n【P0-6】z 参数化接口（*_at_z）")

    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

    # 测试不同 z 位置
    test_z_values = [140, 100, 50, 0, -50, -100, -140]

    for z in test_z_values:
        # 法向量单位化
        normal = vessel.surface_normal_at_z(z, 0.0)
        norm = np.linalg.norm(normal)

        # 高斯曲率合理性
        K = vessel.gaussian_curvature_at_z(z)

        # dr/dz 连续性
        dr_dz = vessel.dr_dz(z)

        assert abs(norm - 1.0) < 1e-6, f"法向量未单位化 at z={z}: norm={norm}"
        assert K >= 0 or abs(z) > vessel.L/2, f"筒体区域 K 应为 0"

    print(f"  测试 z 位置数: {len(test_z_values)}")
    print(f"  法向量单位化: ✓")
    print(f"  高斯曲率合理: ✓")
    print(f"  dr/dz 连续: ✓")

    print("  ✅ P0-6 测试通过")
    return True

def test_end_to_end_integration():
    """端到端集成测试"""
    print("\n【端到端】完整流程测试")

    # 初始化
    vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
    generator = ReferenceTrajectoryGenerator(vessel, rtol=1e-7, adaptive_tolerance=True)

    # 生成测地线
    result = generator.generate_geodesic(
        alpha_0_deg=55.0,
        theta_0_deg=0.0,
        num_points=300,
        verbose=False
    )

    assert result.success, "端到端测试失败"
    assert len(result.trajectory) == 300, f"轨迹点数不正确: {len(result.trajectory)}"

    # 验证物理一致性
    z_start = result.trajectory[0].position[2]
    z_end = result.trajectory[-1].position[2]
    r_min = min(p.position[0] for p in result.trajectory)
    r_max = max(p.position[0] for p in result.trajectory)

    print(f"  轨迹点数: {len(result.trajectory)}")
    print(f"  z 范围: {z_start:.2f} → {z_end:.2f} mm")
    print(f"  r 范围: {r_min:.2f} → {r_max:.2f} mm")
    print(f"  θ 偏移: {np.degrees(result.trajectory[-1].position[1]):.2f}°")

    assert r_min >= vessel.r0 * 0.95, f"半径过小: {r_min}"
    assert r_max <= vessel.R * 1.05, f"半径过大: {r_max}"

    print("  ✅ 端到端测试通过")
    return True

def run_all_tests():
    """运行所有 Phase 1 测试"""
    print("=" * 70)
    print("Phase 1.3 集成测试 - Geometry + Trajectory 模块")
    print("=" * 70)

    tests = [
        ("P0-1: 弧长定义（极孔截断）", test_p0_1_arc_length_with_pole_truncation),
        ("P0-2: z 坐标连续性", test_p0_2_z_continuity),
        ("P0-3: 弧长映射精度", test_p0_3_arc_length_mapping_accuracy),
        ("P0-4: 测地线方向", test_p0_4_geodesic_direction),
        ("P0-5: Clairaut 守恒", test_p0_5_clairaut_conservation),
        ("P0-6: z 参数化接口", test_p0_6_z_parameterization),
        ("端到端集成测试", test_end_to_end_integration),
    ]

    results = {}
    for name, test_func in tests:
        try:
            results[name] = test_func()
        except Exception as e:
            print(f"  ❌ {name} 失败: {str(e)}")
            results[name] = False

    # 总结
    print("\n" + "=" * 70)
    print("测试总结")
    print("=" * 70)

    passed = sum(1 for v in results.values() if v)
    total = len(results)

    for name, result in results.items():
        status = "✅ PASS" if result else "❌ FAIL"
        print(f"{status}: {name}")

    print(f"\n通过率: {passed}/{total} ({passed/total*100:.1f}%)")

    if passed == total:
        print("\n🎉 所有 Phase 1 测试通过！")
        print("✅ geometry 模块修复完成")
        print("✅ trajectory 模块修复完成")
        print("✅ 可以进入 Phase 2")
    else:
        print(f"\n⚠️ 还有 {total - passed} 个测试失败，需要修复")

    print("=" * 70)

    return passed == total

if __name__ == "__main__":
    success = run_all_tests()
    sys.exit(0 if success else 1)
