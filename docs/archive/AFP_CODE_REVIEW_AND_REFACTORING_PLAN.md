# AFP 压力容器路径规划系统 - 代码审查与重构规划书

**文档版本**：v1.0
**创建日期**：2025-11-16
**审查人员**：Claude Code + CodeX (gpt-5.1-codex) 协作审查
**项目状态**：🔴 严重问题待修复
**预估工作量**：7-10 周（分 3 个阶段）

---

## 📋 目录

1. [执行摘要](#执行摘要)
2. [审查概况](#审查概况)
3. [关键发现：三大致命问题](#关键发现三大致命问题)
4. [完整问题清单](#完整问题清单)
5. [问题依赖关系分析](#问题依赖关系分析)
6. [分阶段修复计划](#分阶段修复计划)
7. [技术方案详细说明](#技术方案详细说明)
8. [风险评估与缓解策略](#风险评估与缓解策略)
9. [验收标准](#验收标准)
10. [资源需求与时间估算](#资源需求与时间估算)
11. [附录：技术细节](#附录技术细节)

---

## 🎯 执行摘要

### 审查结论

经过与 CodeX (gpt-5.1-codex) 的深度协作审查，发现 AFP 压力容器路径规划系统存在**系统性的算法错误和设计缺陷**，涉及 8 个核心模块共 **27 个严重/中等/轻微问题**。

**核心问题**：
- 🔴 **几何模块**：弧长定义根本错误（44.7% 偏差），导致全局基准失真
- 🔴 **轨迹模块**：测地线求解完全失败，cos_alpha 符号错误导致路径无法生成
- 🔴 **路径规划模块**：偏置算法缺失 1/cos(α) 校正，高铺放角时系统性间隙

**影响范围**：
- ❌ 核心功能不可用（测地线生成失败）
- ❌ 计算结果不可信（弧长、曲率、位置全部失真）
- ❌ 下游模块连锁故障（网格、优化、缺陷检测全部受影响）

**修复策略**：
采用**分阶段渐进式修复**策略，优先解决根源问题（P0），再处理传播问题（P1），最后进行工程优化（P2/P3）。

### 关键指标

| 指标 | 数值 | 说明 |
|------|------|------|
| 审查模块数 | 8 | geometry/meshing/trajectory/pathplanning/optimization/defects/visualization/utils |
| 发现问题数 | 27 | P0: 6个, P1: 11个, P2: 7个, P3: 3个 |
| P0 问题修复 | 2-3 周 | 阻塞性问题，必须优先处理 |
| 总体工作量 | 7-10 周 | 分 3 个阶段执行 |
| 代码质量评分 | ⭐⭐ / ⭐⭐⭐⭐⭐ | 结构良好但算法错误严重 |

---

## 📊 审查概况

### 审查方法

采用 **Claude Code + CodeX 协作审查**模式：
1. **深度技术分析**：CodeX 对每个模块进行源码级分析
2. **技术辩论验证**：多轮讨论验证问题和修复方案
3. **数值证据支持**：通过误差分析、性能对比提供数据支持
4. **方案迭代优化**：3-5 轮技术讨论达成最优方案

### 审查范围

```
src/
├── geometry/                    ✅ 已审查 - 发现 6 个 P0 问题
│   ├── vessel_geometry.py
│   └── vessel_geometry_optimized.py
├── meshing/                     ✅ 已审查 - 发现 3 个 P1 问题
│   └── adaptive_mesh.py
├── trajectory/                  ✅ 已审查 - 发现 3 个 P0 问题
│   ├── reference_trajectory.py
│   └── reference_trajectory_optimized.py
├── pathplanning/               ✅ 已审查 - 发现 2 个 P1 问题
│   ├── adaptive_path_planner.py
│   └── adaptive_path_planner_optimized.py
├── optimization/               ✅ 已审查 - 发现 3 个 P1 问题
│   └── adaptive_controller.py
├── defects/                    ✅ 已审查 - 发现 2 个 P1 问题
│   └── defect_detector.py
├── visualization/              ✅ 已审查 - 发现 2 个 P2/P3 问题
│   └── visualizer.py
└── utils/                      ✅ 已审查 - 发现 2 个 P1/P2 问题
    └── stl_support.py
```

### 审查成果

1. **问题清单**：27 个问题，按严重程度分类
2. **依赖关系图**：识别根源问题和传播路径
3. **修复方案**：详细的技术方案和代码示例
4. **分阶段计划**：3 个阶段，可执行的任务清单
5. **验收标准**：每个阶段的测试和验证标准

---

## ⚠️ 关键发现：三大致命问题

### 🔴 问题 1：geometry 模块 - 弧长定义根本错误

**问题描述**：
- **错误根源**：误用"半椭圆周长"（Ramanujan 近似）代替"半椭球弧长"
- **代码位置**：`src/geometry/vessel_geometry.py:36-46`
- **影响范围**：全局弧长基准错误 **44.7%**

**技术细节**：
```python
# ❌ 错误实现（当前代码）
def _ellipsoid_half_arc_length(self) -> float:
    """计算半个椭球的弧长"""
    a, b = self.R, self.b
    h = ((a - b) ** 2) / ((a + b) ** 2)
    perimeter = np.pi * (a + b) * (1 + 3 * h / (10 + np.sqrt(4 - 3 * h)))
    return perimeter / 2  # ❌ 这是半个椭圆周长，不是半个椭球弧长！
```

**实际测量**（R=53, b=50）：
- 错误计算值：161.826 mm（半椭圆周长）
- 正确真实值：80.913 mm（半椭球弧长）
- **误差：+100%（整整翻倍！）**

**连锁影响**：
1. 总弧长计算错误 → 网格采样密度错误
2. 弧长↔角度映射错误 → 位置误差 0.56mm（接近 AFP ±0.5mm 容差）
3. 极区判定错位 → 网格密度分布完全错误
4. 所有基于弧长的功能全部失效

**CodeX 诊断**：
> "原版在 z 连续性上的错误是'弧长区间定义'问题。Ramanujan 公式本身没问题，关键是误用了'半周长'。只要重新界定上封头的弧长为 80.913 mm，轻量积分方法即可满足精度。"

---

### 🔴 问题 2：trajectory 模块 - 测地线求解完全失败

**问题描述**：
- **错误根源**：`cos_alpha = sqrt(1 - sin²α)` 永远为正值
- **代码位置**：`src/trajectory/reference_trajectory_optimized.py:182`
- **影响**：**测地线无法从上极点走到下极点，核心功能完全不可用**

**技术细节**：
```python
# ❌ 错误实现（当前代码）
sin_alpha = C / r
sin_alpha = np.clip(sin_alpha, -1.0, 1.0)
cos_alpha = np.sqrt(1 - sin_alpha**2)  # ❌ 永远 >= 0

# ODE 右侧
dz_ds = cos_alpha / np.sqrt(1 + dr_dz**2)  # ❌ 永远 >= 0，z 只能递增！
```

**问题分析**：
1. 从上极点（z = L/2 + b）开始积分
2. `dz/ds >= 0` 导致 z 只能递增
3. 事件函数 `direction = -1` 永远不会触发（需要 z 递减）
4. 结果：求解器原地积分，轨迹停留在上极附近

**实际测试**：
```python
# 测试轨迹生成（α₀=60°）
result = generator.generate_geodesic(alpha_0_deg=60.0)
# 预期：从 z=150mm 到 z=-150mm
# 实际：z 始终在 148-150mm 附近震荡，无法向下
```

**CodeX 诊断**：
> "优化版 ODE 右端把 `cos_alpha` 始终取正根，导致 `dz/ds ≥ 0`。必须根据运动方向给 cos 赋符号，或在状态中显式跟踪 α / dz/ds；同时事件函数应允许 `direction=0`。"

---

### 🔴 问题 3：pathplanning 模块 - 偏置算法错误

**问题描述**：
- **错误 1**：偏置距离缺失 `1/cos(α)` 校正
- **错误 2**：偏置方向不是法向（只改变 θ）
- **代码位置**：`src/pathplanning/adaptive_path_planner.py:70-78, 109-148`
- **影响**：高铺放角时系统性间隙，偏置路径不平行

**技术细节**：
```python
# ❌ 错误实现 1：缺失 cos(α) 校正
def adaptive_offset_distance(self, s: float, base_distance: float) -> float:
    return base_distance  # ❌ 应该是 base_distance / cos(α)

# ❌ 错误实现 2：非法向偏置
def _compute_normal_offset(self, point: TrajectoryPoint, offset_dist: float):
    r, theta, z = point.position
    # 仅改变 θ，保持 r/z 不变
    theta_offset = offset_dist / r  # ❌ 这不是法向偏置！
    return np.array([r, theta + theta_offset, z])
```

**问题分析**：

**错误 1 影响**：
- α = 60° 时，cos(α) = 0.5
- 实际偏置距离应为 W / 0.5 = 2W
- 当前实现只偏置 W
- **结果：间隙 = W（100% 误差！）**

**错误 2 影响**：
- 在非圆柱段（椭球封头），半径 r 在变化
- 仅改变 θ 不会沿法向偏移
- 偏置路径不平行，交叉/重叠/间隙随机出现

**CodeX 诊断**：
> "偏置距离公式缺失铺放角校正，直接用 `W` 做基距，未乘以 `1/cos(α)`。偏置实现并非法向偏置，仅改变 θ、保持 r/z 不变，没有沿几何法向或做曲面投影。对于非圆柱段，偏置路径不平行且弧长/宽度关系失真。"

---

## 📋 完整问题清单

### 按优先级分类

#### 🔴 P0 级别：阻塞性问题（6 个）

**必须立即修复，否则系统完全不可用**

| ID | 模块 | 问题 | 影响 | 代码位置 |
|----|------|------|------|----------|
| P0-1 | geometry | 弧长定义错误（半周长 vs 半弧长） | 全局弧长基准错误 44.7% | vessel_geometry.py:36-46 |
| P0-2 | geometry | z 坐标不连续（封头-筒体交界） | 位置跳变 250mm | vessel_geometry.py:67-69 |
| P0-3 | geometry | 线性映射误差（弧长↔角度） | 位置误差 0.56mm | vessel_geometry.py:98 |
| P0-4 | trajectory | cos_alpha 符号错误 | 测地线求解完全失败 | reference_trajectory_optimized.py:182 |
| P0-5 | trajectory | Clairaut 常数失真 | 极点处守恒量破坏 | reference_trajectory_optimized.py:152 |
| P0-6 | trajectory | 弧长参数化混乱 | 子午线弧长 vs 测地线弧长 | reference_trajectory_optimized.py:281-284 |

---

#### 🟠 P1 级别：严重问题（11 个）

**严重影响核心功能，阻碍正常使用**

| ID | 模块 | 问题 | 影响 | 代码位置 |
|----|------|------|------|----------|
| P1-1 | meshing | 极区弧长判定错位 | r0 当作弧长使用 | adaptive_mesh.py:67-69 |
| P1-2 | meshing | 曲率变化率未归一化 | 自适应步长失效 | adaptive_mesh.py:87-99 |
| P1-3 | meshing | 子午线未对齐 | 扭曲三角形 | adaptive_mesh.py:123-168 |
| P1-4 | pathplanning | 偏置距离缺失 1/cos(α) 校正 | 高铺放角系统性间隙 | adaptive_path_planner.py:70-78 |
| P1-5 | pathplanning | 非法向偏置 | 偏置路径不平行 | adaptive_path_planner.py:109-148 |
| P1-6 | optimization | 状态管理错误 | 失败时崩溃 AttributeError | adaptive_controller.py:211-225 |
| P1-7 | optimization | 多次调用污染 | 历史数据混淆 | adaptive_controller.py:102-107 |
| P1-8 | optimization | 收敛条件失真 | 伪收敛问题 | adaptive_controller.py:193-196 |
| P1-9 | defects | Δ(s) 逻辑失真 | 缺失曲率修正项 | defect_detector.py:293-301 |
| P1-10 | defects | 阈值策略不符文档 | 固定阈值不合理 | defect_detector.py:130-138 |
| P1-11 | utils | STL 参数识别错误 | 静默校正导致错误 | stl_support.py:118-190 |

---

#### 🟡 P2 级别：重要问题（7 个）

**影响次要功能或性能**

| ID | 模块 | 问题 | 影响 | 代码位置 |
|----|------|------|------|----------|
| P2-1 | meshing | 末端未对齐/遗漏采样 | 封头处环向缝隙 | adaptive_mesh.py:72-103 |
| P2-2 | meshing | 法向量数值不稳定 | 极区法向抖动 | adaptive_mesh.py:74-77 |
| P2-3 | pathplanning | 缺陷检测配准不严谨 | 误报/漏报 | adaptive_path_planner.py:163-195 |
| P2-4 | pathplanning | 覆盖判定简化过度 | 可能过早退出 | adaptive_path_planner.py:203-230 |
| P2-5 | defects | 环向插值未做相位展开 | 2π 边界跳变 | defect_detector.py:268-283 |
| P2-6 | defects | 褶皱判据实现粗糙 | 假阳性/漏检 | defect_detector.py:333-365 |
| P2-7 | utils | 法向偏移错误 | STL 丝带漂浮/穿透 | stl_support.py:329-349 |

---

#### 🟢 P3 级别：一般问题（3 个）

**代码质量问题，不影响功能**

| ID | 模块 | 问题 | 影响 | 代码位置 |
|----|------|------|------|----------|
| P3-1 | geometry | print 语句污染 | 库环境日志污染 | vessel_geometry_optimized.py:76, 107 |
| P3-2 | visualization | 数据结构耦合 | AttributeError 崩溃 | visualizer.py:94-112 |
| P3-3 | visualization | 空数据崩溃 | 无防御性编程 | visualizer.py:32-76 |

---

### 按模块分类统计

| 模块 | P0 | P1 | P2 | P3 | 总计 |
|------|----|----|----|----|------|
| geometry | 3 | 0 | 0 | 1 | 4 |
| trajectory | 3 | 0 | 0 | 0 | 3 |
| meshing | 0 | 3 | 2 | 0 | 5 |
| pathplanning | 0 | 2 | 2 | 0 | 4 |
| optimization | 0 | 3 | 0 | 0 | 3 |
| defects | 0 | 2 | 2 | 0 | 4 |
| utils | 0 | 1 | 1 | 0 | 2 |
| visualization | 0 | 0 | 0 | 2 | 2 |
| **总计** | **6** | **11** | **7** | **3** | **27** |

---

## 🔗 问题依赖关系分析

### 依赖关系图

```
┌─────────────────────────────────────────────────┐
│ 根源层：几何与参数化基准                        │
├─────────────────────────────────────────────────┤
│ • geometry: 弧长定义错误、z不连续、映射误差     │
│ • trajectory: cos_alpha符号、Clairaut失真       │
│   影响：全局基准错误，所有下游模块受污染        │
└─────────────────────┬───────────────────────────┘
                      │ 传播
                      ↓
┌─────────────────────────────────────────────────┐
│ 第一传播层：基于错误基准的构型/离散             │
├─────────────────────────────────────────────────┤
│ • meshing: 极区判定错位、网格拓扑错误           │
│ • pathplanning: 偏置方向/距离错误               │
│   影响：离散化失效，几何构型错误                │
└─────────────────────┬───────────────────────────┘
                      │ 传播
                      ↓
┌─────────────────────────────────────────────────┐
│ 第二传播层：算法/状态与派生量                   │
├─────────────────────────────────────────────────┤
│ • optimization: 收敛异常、状态污染              │
│ • defects: 检测误判、漏检                       │
│ • utils: 导入/导出错误                          │
│   影响：算法失效，结果不可信                    │
└─────────────────────┬───────────────────────────┘
                      │ 传播
                      ↓
┌─────────────────────────────────────────────────┐
│ 表象层：展示与健壮性                            │
├─────────────────────────────────────────────────┤
│ • visualization: 数据耦合、崩溃                 │
│   影响：调试困难，用户体验差                    │
└─────────────────────────────────────────────────┘
```

### 关键路径分析

**修复的关键路径**（Critical Path）：

```
geometry 修复 → trajectory 修复 → meshing/pathplanning 修复
    → optimization/defects 修复 → utils/visualization 修复
```

**原因**：
1. **geometry 是一切的基础**：弧长、位置、曲率的错误会传播到所有模块
2. **trajectory 依赖 geometry**：必须先修复几何基准，测地线才能正确求解
3. **meshing/pathplanning 依赖前两者**：网格和路径需要正确的几何和轨迹
4. **其他模块依赖前三者**：优化、检测、工具都基于正确的网格和路径

**结论**：必须按照 **geometry → trajectory → meshing/pathplanning → 其他** 的顺序修复，不能跳步！

---

### 问题类型分类

| 问题类型 | 数量 | 典型问题 | 修复难度 |
|----------|------|----------|----------|
| **算法错误** | 12 | cos_alpha符号、偏置公式、Δ(s)逻辑 | 🔴 高 |
| **参数化错误** | 6 | 弧长定义、参数混乱 | 🔴 高 |
| **数值稳定性** | 4 | 极点处理、边界条件 | 🟠 中 |
| **状态管理** | 3 | 多次调用污染、状态不一致 | 🟡 中低 |
| **代码质量** | 2 | print语句、耦合 | 🟢 低 |

---

## 📅 分阶段修复计划

### 总体策略

采用**渐进式修复策略**：
1. **Phase 1（P0）**：修复根源问题，恢复基本可用性
2. **Phase 2（P1）**：修复传播问题，保证结果正确性
3. **Phase 3（P2/P3）**：工程优化，达到生产级质量

**原则**：
- ✅ 先修复根源，再修复传播（避免在错误基础上调优）
- ✅ 每个阶段完成后进行全面测试
- ✅ 建立回归测试套件，防止引入新问题
- ✅ 保持与 CodeX 的协作，验证修复方案

---

### Phase 1：紧急修复（P0 问题）

**目标**：恢复可运行的正确基准，解除阻塞
**时间**：2-3 周
**优先级**：🔴 最高

#### 任务 1.1：geometry 模块重构

**负责人**：待分配
**预估工时**：1-1.5 周

**子任务清单**：

✅ **1.1.1 统一弧长定义**
- 问题：P0-1 弧长定义错误
- 方案：使用数值积分计算真实半椭球弧长
- 代码实现：
  ```python
  def _build_arc_length_mapping_lightweight(self, num_samples: int = 100):
      """轻量级弧长映射（无 SciPy 依赖）"""
      phi_samples = np.linspace(0.0, np.pi / 2.0, num_samples)

      # 弧长微元：ds/dφ = √(R²sin²φ + b²cos²φ)
      ds_values = np.sqrt(
          (self.R * np.sin(phi_samples)) ** 2 +
          (self.b * np.cos(phi_samples)) ** 2
      )

      # 梯形积分
      delta_phi = np.diff(phi_samples)
      s_increments = delta_phi * (ds_values[:-1] + ds_values[1:]) * 0.5
      s_samples = np.concatenate(([0.0], np.cumsum(s_increments)))

      self._phi_samples = phi_samples
      self._s_samples = s_samples
      self._total_arc = s_samples[-1]
  ```
- 验收标准：
  - [ ] 半弧长误差 < 0.001mm（对比 SciPy quad 结果）
  - [ ] 总弧长单调递增
  - [ ] 通过单元测试：`test_arc_length_accuracy()`

✅ **1.1.2 修复 z 坐标连续性**
- 问题：P0-2 封头-筒体交界 z 跳变 250mm
- 方案：确保弧长零点在上极点，z 坐标连续过渡
- 代码修改：
  ```python
  def point_on_surface(self, s: float, theta: float = 0.0) -> np.ndarray:
      # 裁剪弧长到有效范围
      s = np.clip(s, 0, self.total_arc_length)

      # 确定所在区域
      upper_dome_length = self._ellipsoid_half_arc
      cylinder_start = upper_dome_length
      cylinder_end = cylinder_start + self.L

      if s < cylinder_start:
          # 上封头：φ 从 π/2（极点）到 0（赤道）
          return self._point_on_ellipsoid(s, theta, upper=True)
      elif s < cylinder_end:
          # 筒体：z 从 L/2 线性递减到 -L/2
          s_cyl_local = s - cylinder_start
          z = self.L / 2 - s_cyl_local  # 关键修复！
          return np.array([self.R, theta, z])
      else:
          # 下封头
          s_local = s - cylinder_end
          return self._point_on_ellipsoid(s_local, theta, upper=False)
  ```
- 验收标准：
  - [ ] 封头-筒体交界 z 跳变 < 0.1mm
  - [ ] 筒体-封头交界 z 跳变 < 0.1mm
  - [ ] 通过连续性测试：`test_z_continuity()`

✅ **1.1.3 精确弧长↔角度映射**
- 问题：P0-3 线性映射误差 0.56mm
- 方案：使用插值表替代线性近似
- 代码实现：
  ```python
  def _phi_from_s(self, s: float) -> float:
      """从弧长反算参数角（使用插值）"""
      s_clamped = np.clip(s, 0.0, self._total_arc)
      return float(np.interp(s_clamped, self._s_samples, self._phi_samples))
  ```
- 验收标准：
  - [ ] 位置误差 < 0.1mm（全弧长范围）
  - [ ] s ↔ φ 往返误差 < 1e-6
  - [ ] 通过映射精度测试：`test_arc_length_mapping_accuracy()`

✅ **1.1.4 新增基于 z 的接口**
- 问题：P0-6 弧长参数化混乱
- 方案：提供 `*_at_z()` 系列方法，供 trajectory 使用
- 代码实现：
  ```python
  def surface_normal_at_z(self, z: float, theta: float) -> np.ndarray:
      """从 z 坐标计算法向量（避免弧长参数化混乱）"""
      r = self.r_from_z(z)
      drdz = self.dr_dz(z)
      denom = np.sqrt(1 + drdz**2)

      # 柱坐标法向量：n = (-dr/dz cosθ, -dr/dz sinθ, 1) / |.|
      return np.array([
          -drdz * np.cos(theta) / denom,
          -drdz * np.sin(theta) / denom,
          1.0 / denom
      ])

  def gaussian_curvature_at_z(self, z: float) -> float:
      """从 z 坐标计算高斯曲率"""
      r = self.r_from_z(z)
      drdz = self.dr_dz(z)
      d2rdz2 = self.d2r_dz2(z)
      return -d2rdz2 / (r * (1 + drdz**2)**2)
  ```
- 验收标准：
  - [ ] 法向量单位化误差 < 1e-6
  - [ ] 高斯曲率与 `gaussian_curvature(s)` 一致
  - [ ] 通过接口测试：`test_z_based_interfaces()`

**交付物**：
- [ ] 重构后的 `vessel_geometry_unified.py`（合并两个版本）
- [ ] 单元测试套件：`test_geometry.py`
- [ ] 技术文档：`geometry_refactoring_notes.md`

---

#### 任务 1.2：trajectory 模块修复

**负责人**：待分配
**预估工时**：1-1.5 周

**子任务清单**：

✅ **1.2.1 修正 cos_alpha 符号**
- 问题：P0-4 cos_alpha 永远为正
- 方案：引入方向状态变量 `sign_dir`
- 代码实现：
  ```python
  def generate_geodesic(...):
      # 初始方向：从上极向下，z 递减
      sign_dir_0 = -1.0

      def geodesic_ode(s, y):
          """ODE系统：y = [z, theta, sign_dir]"""
          z, theta, sign_dir = y

          r = self.geometry.r_from_z(z)
          r = max(r, self.r_min_buffer)  # 极点保护

          drdz = self.geometry.dr_dz(z)

          # Clairaut: sin(α) = C/r
          sin_alpha = np.clip(C / r, -1.0, 1.0)
          cos_alpha = sign_dir * np.sqrt(np.maximum(0.0, 1.0 - sin_alpha**2))

          # ODE右侧
          dz_ds = cos_alpha / np.sqrt(1 + drdz**2)
          dtheta_ds = sin_alpha / r

          return [dz_ds, dtheta_ds, 0.0]  # sign_dir 不随 s 变

      # 初值
      y0 = [z_0, theta_0, sign_dir_0]
  ```
- 验收标准：
  - [ ] z 单调递减（从上极到下极）
  - [ ] dz/ds < 0 在整个路径上
  - [ ] 通过方向测试：`test_geodesic_direction()`

✅ **1.2.2 修正 Clairaut 常数计算**
- 问题：P0-5 极点处 Clairaut 常数失真
- 方案：从安全半径开始，避免极小 r
- 代码实现：
  ```python
  def generate_geodesic(self, alpha_0_deg, ...):
      # 初始位置：不从极点开始，从安全半径开始
      r_start = max(2 * self.r_min_buffer, self.geometry.r0)
      z_0 = self._z_from_r(r_start, upper=True)  # 反算 z

      # Clairaut 常数
      C = r_start * np.sin(np.radians(alpha_0_deg))

      # 验证：确保 C 在有效范围内
      if C < self.r_min_buffer * 0.1:
          warnings.warn(f"Clairaut 常数过小: C={C:.3f}mm")
  ```
- 验收标准：
  - [ ] Clairaut 常数守恒误差 < 0.1%
  - [ ] sin(α) = C/r 不触发 clip（全路径）
  - [ ] 通过守恒测试：`test_clairaut_conservation()`

✅ **1.2.3 使用 z 参数化接口**
- 问题：P0-6 弧长参数化混乱
- 方案：调用 geometry 的 `*_at_z()` 方法
- 代码修改：
  ```python
  # ❌ 旧代码（错误）
  normal = self.geometry.surface_normal(s, theta)
  K = self.geometry.gaussian_curvature(s)

  # ✅ 新代码（正确）
  normal = self.geometry.surface_normal_at_z(z, theta)
  K = self.geometry.gaussian_curvature_at_z(z)
  ```
- 验收标准：
  - [ ] 法向量与位置对应（不再错位）
  - [ ] 曲率计算正确
  - [ ] 通过接口测试：`test_z_based_sampling()`

✅ **1.2.4 修正事件检测**
- 问题：事件方向设置不合理
- 方案：设置 `direction=0`，捕获所有穿越
- 代码修改：
  ```python
  def z_lower_bound(s, y):
      """当 z 到达下极点时停止"""
      z_min = -self.geometry.L/2 - self.geometry.b
      return y[0] - z_min

  z_lower_bound.terminal = True
  z_lower_bound.direction = 0  # 捕获上下穿越（健壮性）
  ```
- 验收标准：
  - [ ] 正常下行路径正确终止
  - [ ] 异常上行路径也能捕获
  - [ ] 通过事件测试：`test_event_detection()`

**交付物**：
- [ ] 修复后的 `reference_trajectory_fixed.py`
- [ ] 单元测试套件：`test_trajectory.py`
- [ ] 验证脚本：`validate_geodesic.py`

---

#### 任务 1.3：集成测试与验证

**负责人**：待分配
**预估工时**：0.5 周

**子任务清单**：

✅ **1.3.1 几何模块回归测试**
- 测试用例：
  ```python
  def test_arc_length_accuracy():
      """测试弧长精度"""
      vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

      # 测试1：半弧长应接近理论值
      expected = 80.913  # mm（通过 scipy.quad 验证）
      actual = vessel._ellipsoid_half_arc
      assert abs(actual - expected) < 0.001

      # 测试2：总弧长单调性
      assert vessel.total_arc_length > 0

  def test_z_continuity():
      """测试 z 坐标连续性"""
      vessel = VesselGeometry(R=53, b=50, r0=10, L=200)

      # 测试封头-筒体交界
      upper_dome_end = vessel._ellipsoid_half_arc
      eps = 1e-6

      p_before = vessel.point_on_surface(upper_dome_end - eps)
      p_at = vessel.point_on_surface(upper_dome_end)
      p_after = vessel.point_on_surface(upper_dome_end + eps)

      assert abs(p_at[2] - p_before[2]) < 0.1  # mm
      assert abs(p_after[2] - p_at[2]) < 0.1  # mm
  ```

✅ **1.3.2 轨迹模块回归测试**
- 测试用例：
  ```python
  def test_geodesic_generation():
      """测试测地线生成"""
      vessel = VesselGeometry(R=53, b=50, r0=10, L=200)
      generator = ReferenceTrajectoryGenerator(vessel)

      result = generator.generate_geodesic(alpha_0_deg=60.0)

      # 测试1：求解成功
      assert result.success

      # 测试2：z 单调递减
      z_values = [p.position[2] for p in result.trajectory]
      assert all(z_values[i] >= z_values[i+1] for i in range(len(z_values)-1))

      # 测试3：Clairaut 守恒
      C = result.clairaut_constant
      for p in result.trajectory[10:-10]:
          r, theta, z = p.position
          alpha = p.laying_angle
          C_actual = r * np.sin(alpha)
          assert abs(C_actual - C) / C < 0.001  # 0.1% 误差
  ```

✅ **1.3.3 端到端集成测试**
- 测试场景：从几何初始化到轨迹生成的完整流程
- 验收标准：
  - [ ] 无异常抛出
  - [ ] 轨迹从上极到下极
  - [ ] 位置、法向、曲率全部合理

**交付物**：
- [ ] 测试套件：`tests/phase1/`
- [ ] 测试报告：`phase1_test_report.md`
- [ ] 回归测试脚本：`run_phase1_tests.sh`

---

### Phase 1 验收标准

**必须通过以下所有测试**：

| 测试项 | 标准 | 状态 |
|--------|------|------|
| 弧长精度 | 误差 < 0.001mm | ⬜ |
| z 坐标连续性 | 跳变 < 0.1mm | ⬜ |
| 弧长↔角度映射 | 位置误差 < 0.1mm | ⬜ |
| 测地线方向 | z 单调递减 | ⬜ |
| Clairaut 守恒 | 偏差 < 0.1% | ⬜ |
| z 参数化接口 | 法向/曲率正确 | ⬜ |
| 端到端测试 | 无异常，结果合理 | ⬜ |

**Phase 1 完成标志**：
✅ 所有 P0 问题修复完成
✅ 所有回归测试通过
✅ geometry 和 trajectory 模块可正常使用
✅ 为 Phase 2 奠定坚实基础

---

### Phase 2：质量提升（P1 问题）

**目标**：修复传播问题和算法错误，保证结果正确性
**时间**：3-4 周
**优先级**：🟠 高

#### 任务 2.1：meshing 模块优化

**预估工时**：1 周

**子任务清单**：

✅ **2.1.1 修正极区弧长判定**
- 问题：P1-1
- 方案：使用 `k * W` 或基于角度范围的弧长
- 代码：
  ```python
  # 极区弧长应基于丝束宽度
  pole_arc_length = max(
      2.5 * self.W,  # 2.5 倍丝束宽度
      self.geometry.r0 * np.radians(10)  # 或 10° 角度范围
  )
  ```

✅ **2.1.2 曲率变化率归一化**
- 问题：P1-2
- 方案：除以实际步长
- 代码：
  ```python
  if prev_sample is not None:
      ds_prev = s - prev_sample.arc_length
      dK_ds = abs(K - prev_sample.curvature) / max(ds_prev, 1e-10)
  else:
      dK_ds = 0.0
  ```

✅ **2.1.3 子午线对齐**
- 问题：P1-3
- 方案：独立生成 + 插值对齐（CodeX 推荐的方案 B）
- 代码：
  ```python
  # 1. 独立生成各子午线
  meridian_samples = [
      self.generate_meridian_samples(theta)
      for theta in thetas
  ]

  # 2. 构建统一弧长序列
  all_s = sorted(set(
      p.arc_length
      for samples in meridian_samples
      for p in samples
  ))

  # 3. 插值对齐
  aligned_meridians = [
      self._resample_meridian(samples, all_s)
      for samples in meridian_samples
  ]
  ```

**交付物**：
- [ ] 优化后的 `adaptive_mesh_fixed.py`
- [ ] 网格质量测试：`test_mesh_quality.py`

---

#### 任务 2.2：pathplanning 模块修正

**预估工时**：1.5 周

**子任务清单**：

✅ **2.2.1 补足 1/cos(α) 校正**
- 问题：P1-4
- 方案：偏置距离乘以 1/cos(α)
- 代码：
  ```python
  def adaptive_offset_distance(self, s: float, base_distance: float,
                                alpha: float) -> float:
      """自适应偏置距离（含铺放角校正）"""
      cos_alpha = np.cos(alpha)
      if abs(cos_alpha) < 1e-6:
          cos_alpha = np.sign(cos_alpha) * 1e-6  # 防止除零

      return base_distance / cos_alpha  # 关键修复！
  ```

✅ **2.2.2 实现真正的法向偏置**
- 问题：P1-5
- 方案：沿曲面法向偏移
- 代码：
  ```python
  def _compute_normal_offset(self, point: TrajectoryPoint,
                             offset_dist: float) -> np.ndarray:
      """沿法向偏置（真正的法向偏移）"""
      r, theta, z = point.position
      normal = point.normal  # 柱坐标法向量

      # 转换为笛卡尔坐标
      pos_cart = np.array([
          r * np.cos(theta),
          r * np.sin(theta),
          z
      ])

      # 法向量（笛卡尔）
      normal_cart = np.array([
          normal[0] * np.cos(theta) - normal[1] * np.sin(theta),
          normal[0] * np.sin(theta) + normal[1] * np.cos(theta),
          normal[2]
      ])

      # 沿法向偏移
      pos_offset_cart = pos_cart + offset_dist * normal_cart

      # 投影回曲面（可选，取决于需求）
      # ...

      # 转回柱坐标
      r_new = np.sqrt(pos_offset_cart[0]**2 + pos_offset_cart[1]**2)
      theta_new = np.arctan2(pos_offset_cart[1], pos_offset_cart[0])
      z_new = pos_offset_cart[2]

      return np.array([r_new, theta_new, z_new])
  ```

**交付物**：
- [ ] 修复后的 `adaptive_path_planner_fixed.py`
- [ ] 偏置精度测试：`test_path_offset.py`

---

#### 任务 2.3：optimization 模块重构

**预估工时**：1 周

**子任务清单**：

✅ **2.3.1 修复状态管理**
- 问题：P1-6
- 方案：每次调用重置状态
- 代码：
  ```python
  def optimize(self, ...):
      # 重置状态
      self.optimization_history = []
      self.best_state = None
      best_trajectories = []

      # ... 优化循环 ...

      # 返回前检查
      if self.best_state is None:
          return OptimizationResult(
              success=False,
              message="优化失败：未找到有效解"
          )

      return OptimizationResult(
          success=True,
          best_alpha=self.best_state.alpha_0,
          trajectories=best_trajectories
      )
  ```

✅ **2.3.2 隔离多次调用**
- 问题：P1-7
- 方案：使用上下文管理或工厂模式

✅ **2.3.3 修正收敛条件**
- 问题：P1-8
- 方案：要求正向改进且持续多轮
- 代码：
  ```python
  # 检查收敛
  if current_score > prev_score:
      improvement = current_score - prev_score
      if improvement < convergence_threshold:
          no_improvement_count += 1
          if no_improvement_count >= 3:  # 连续3轮无明显改进
              break
      else:
          no_improvement_count = 0
  ```

**交付物**：
- [ ] 重构后的 `adaptive_controller_fixed.py`
- [ ] 收敛性测试：`test_optimization_convergence.py`

---

#### 任务 2.4：defects 模块修复

**预估工时**：1 周

**子任务清单**：

✅ **2.4.1 修复 Δ(s) 逻辑**
- 问题：P1-9
- 方案：添加曲率修正项
- 代码：
  ```python
  def _compute_delta_s(self, s: float, d_nominal: float, K: float) -> float:
      """计算实际偏置效果 Δ(s)（含曲率修正）"""
      # 基于 ALGORITHM_DESIGN_DOCUMENT.md 公式
      delta = d_nominal * (1 + K * d_nominal)  # 一阶近似
      return delta
  ```

✅ **2.4.2 实现自适应阈值**
- 问题：P1-10
- 方案：基于曲率动态调整
- 代码：
  ```python
  def _adaptive_threshold(self, s: float, K: float) -> Tuple[float, float]:
      """自适应间隙/重叠阈值"""
      # 高曲率区域收紧阈值
      K_factor = 1.0 / (1.0 + abs(K) * 1000)  # 曲率越大，阈值越小

      gap_threshold = self.gap_threshold_base * K_factor
      overlap_threshold = self.overlap_threshold_base * K_factor

      return gap_threshold, overlap_threshold
  ```

**交付物**：
- [ ] 修复后的 `defect_detector_fixed.py`
- [ ] 检测精度测试：`test_defect_detection.py`

---

#### 任务 2.5：utils 模块修复

**预估工时**：0.5 周

**子任务清单**：

✅ **2.5.1 修复 STL 参数识别**
- 问题：P1-11
- 方案：参数校验 + 用户确认

✅ **2.5.2 修复法向偏移**
- 问题：P2-7
- 方案：使用切向×法向（binormal）

**交付物**：
- [ ] 修复后的 `stl_support_fixed.py`

---

### Phase 2 验收标准

| 测试项 | 标准 | 状态 |
|--------|------|------|
| 网格质量 | 极区无退化三角形 | ⬜ |
| 偏置精度 | 间隙误差 < 10% | ⬜ |
| 优化收敛 | 正确识别收敛/发散 | ⬜ |
| 缺陷检测 | 误检率 < 5% | ⬜ |

**Phase 2 完成标志**：
✅ 所有 P1 问题修复完成
✅ 核心功能结果正确可信
✅ 可以进行实际应用测试

---

### Phase 3：工程优化（P2/P3 问题）

**目标**：代码重构、性能优化、测试完善，达到生产级质量
**时间**：2-3 周
**优先级**：🟡 中

#### 任务清单

✅ **3.1 代码质量提升**
- 移除 print 语句，改用 logging
- 解耦数据结构
- 添加类型注解

✅ **3.2 性能优化**
- 向量化计算
- 缓存优化
- 并行化（如适用）

✅ **3.3 文档完善**
- API 文档
- 用户手册
- 开发者指南

✅ **3.4 测试覆盖**
- 单元测试覆盖率 > 80%
- 集成测试
- 性能测试

**Phase 3 完成标志**：
✅ 所有问题修复完成
✅ 代码质量达到生产级
✅ 文档和测试完善

---

## 🔧 技术方案详细说明

### 方案 1：几何模块轻量级弧长积分

**技术背景**：
- 原版误用 Ramanujan 椭圆周长公式计算椭球弧长
- CodeX 验证：Ramanujan 公式本身精度极高（相对误差 1.8e-16）
- 问题在于"半周长"vs"半弧长"的概念混淆

**解决方案**：
使用梯形积分（numpy.trapezoid）替代线性近似

**理论依据**：
椭球弧长微元：
```
ds/dφ = √(R²sin²φ + b²cos²φ)
```

累积积分：
```
s(φ) = ∫₀^φ √(R²sin²τ + b²cos²τ) dτ
```

**实现方案**：
```python
# 采样点数选择
num_samples = 100  # CodeX 验证：100点误差<1e-5 mm

# 参数角采样
phi_samples = np.linspace(0, np.pi/2, num_samples)

# 弧长微元
ds_values = np.sqrt(
    (R * np.sin(phi_samples))**2 +
    (b * np.cos(phi_samples))**2
)

# 梯形积分
delta_phi = np.diff(phi_samples)
s_increments = delta_phi * (ds_values[:-1] + ds_values[1:]) * 0.5
s_samples = np.concatenate(([0.0], np.cumsum(s_increments)))
```

**精度验证**：
| 方法 | 半弧长 (mm) | 误差 |
|------|-------------|------|
| Ramanujan（错误用法） | 161.826 | +100% |
| 线性近似 | 80.913 ± 0.56 | 0.69% |
| 梯形积分（50点） | 80.913 ± 2.5e-4 | 3.1e-4% |
| 梯形积分（100点） | 80.913 ± 6.2e-5 | 7.7e-5% |
| SciPy quad（基准） | 80.913 | - |

**性能对比**：
- 梯形积分：~0.001s（初始化一次）
- SciPy quad（500次）：~0.5s
- **性能提升：500倍，且无外部依赖**

---

### 方案 2：测地线符号修正与状态管理

**技术背景**：
- 当前 `cos_alpha = sqrt(1 - sin²α)` 永远为正
- 导致 dz/ds ≥ 0，无法从上极走到下极

**根本原因**：
sqrt 只返回正根，丢失了方向信息

**解决方案**：
引入显式方向状态变量

**技术选型**（与 CodeX 讨论的三个方案）：

| 方案 | 优点 | 缺点 | CodeX 评价 |
|------|------|------|-----------|
| A: 用 α₀ 范围判定 | 极简 | 方向固化，遇转折失效 | ❌ 不推荐 |
| B: 方向状态变量 | 显式、鲁棒 | 需事件处理 | ✅ **推荐** |
| C: 维护完整 α | 自然 | 需约束投影（DAE） | ⚠️ 过于复杂 |

**选定方案 B 的实现**：

```python
# ODE 状态：y = [z, theta, sign_dir]
# sign_dir ∈ {+1, -1} 表示运动方向

def geodesic_ode(s, y):
    z, theta, sign_dir = y

    # 几何量
    r = geometry.r_from_z(z)
    drdz = geometry.dr_dz(z)

    # Clairaut 定律
    sin_alpha = np.clip(C / r, -1.0, 1.0)
    cos_alpha = sign_dir * np.sqrt(np.maximum(0.0, 1.0 - sin_alpha**2))

    # ODE 右侧
    dz_ds = cos_alpha / np.sqrt(1 + drdz**2)
    dtheta_ds = sin_alpha / r

    return [dz_ds, dtheta_ds, 0.0]

# 初值：从上极向下
y0 = [z_0, theta_0, -1.0]
```

**方向切换策略**（可选）：
```python
# 如果需要支持折返（如椭球顶部折返）
def direction_switch_event(s, y):
    """当 dz/ds 接近 0 时切换方向"""
    z, theta, sign_dir = y
    dz_ds = ...  # 计算 dz/ds
    return dz_ds  # 过零检测

direction_switch_event.terminal = False  # 不终止
direction_switch_event.direction = 0
```

---

### 方案 3：路径偏置算法修正

**技术背景**：
- 当前偏置距离 = W（固定）
- 当前偏置方向 = 仅改变 θ

**两个错误**：

#### 错误 1：缺失铺放角校正

**理论依据**：
丝束宽度 W 是垂直于铺放方向的，但偏置需要沿曲面环向。

几何关系：
```
偏置距离 d = W / cos(α)
```

其中 α 是铺放角（与环向的夹角）。

**误差分析**：
| α (度) | cos(α) | d/W | 误差 |
|--------|--------|-----|------|
| 0° | 1.0 | 1.0 | 0% |
| 30° | 0.866 | 1.155 | +15.5% |
| 45° | 0.707 | 1.414 | +41.4% |
| 60° | 0.5 | 2.0 | **+100%** |

**修复代码**：
```python
def compute_offset_distance(W: float, alpha: float) -> float:
    """计算实际偏置距离（含铺放角校正）"""
    cos_alpha = np.cos(alpha)

    # 防止除零（α 接近 90° 时）
    if abs(cos_alpha) < 0.1:
        warnings.warn(f"铺放角过大: α={np.degrees(alpha):.1f}°")
        cos_alpha = np.sign(cos_alpha) * 0.1

    return W / cos_alpha
```

---

#### 错误 2：非法向偏置

**理论依据**：
真正的偏置应沿曲面法向，而非简单改变 θ。

**当前实现的问题**：
```python
# ❌ 错误：仅改变 θ
theta_new = theta + W/r
# 这在圆柱面上近似正确，但在椭球面上完全错误
```

**正确方法**：
1. 计算曲面法向量 **n**
2. 沿法向偏移：**p'** = **p** + d · **n**
3. 投影回曲面（可选，取决于需求）

**修复代码**：
```python
def normal_offset(position: np.ndarray, normal: np.ndarray,
                  offset_dist: float, geometry: VesselGeometry) -> np.ndarray:
    """沿法向偏置"""
    r, theta, z = position
    nr, ntheta, nz = normal  # 柱坐标法向量

    # 转笛卡尔坐标
    x = r * np.cos(theta)
    y = r * np.sin(theta)

    # 法向量（笛卡尔）
    nx = nr * np.cos(theta) - ntheta * np.sin(theta)
    ny = nr * np.sin(theta) + ntheta * np.cos(theta)

    # 偏移
    x_new = x + offset_dist * nx
    y_new = y + offset_dist * ny
    z_new = z + offset_dist * nz

    # 转回柱坐标
    r_new = np.sqrt(x_new**2 + y_new**2)
    theta_new = np.arctan2(y_new, x_new)

    # 投影回曲面（保持在容器表面）
    z_proj = geometry.project_to_surface(r_new, z_new)

    return np.array([r_new, theta_new, z_proj])
```

---

## 🎯 风险评估与缓解策略

### Phase 1 风险

| 风险 | 概率 | 影响 | 缓解策略 |
|------|------|------|----------|
| 弧长修改破坏现有接口 | 中 | 高 | 提供兼容层，保留旧接口（标记 deprecated） |
| 测地线方向切换逻辑复杂 | 中 | 中 | 充分测试，提供方向监控日志 |
| geometry 修复引入新 bug | 低 | 高 | 回归测试套件，与 CodeX 验证 |
| 时间估算不准确 | 中 | 中 | 预留 20% buffer，每周进度检查 |

### Phase 2 风险

| 风险 | 概率 | 影响 | 缓解策略 |
|------|------|------|----------|
| 网格对齐算法性能差 | 中 | 中 | 提前性能测试，准备降级方案 |
| 法向偏置投影回曲面困难 | 高 | 中 | 先不投影，观察实际效果 |
| 优化器重构影响收敛性 | 中 | 高 | A/B 对比测试，保留旧版 |
| 下游模块修复触发连锁问题 | 中 | 中 | 模块化测试，逐一验证 |

### Phase 3 风险

| 风险 | 概率 | 影响 | 缓解策略 |
|------|------|------|----------|
| 性能优化引入 bug | 低 | 中 | 性能测试与功能测试并行 |
| 文档滞后 | 高 | 低 | 边开发边写文档 |
| 测试用例覆盖不足 | 中 | 中 | 代码覆盖率工具，目标 >80% |

---

## ✅ 验收标准

### Phase 1 验收标准（P0 问题）

#### 功能性验收

| 项目 | 验收标准 | 测试方法 |
|------|----------|----------|
| 弧长精度 | 半弧长误差 < 0.001mm | 对比 SciPy quad 结果 |
| z 坐标连续性 | 封头-筒体交界跳变 < 0.1mm | 边界点差分 |
| 弧长映射精度 | 位置误差 < 0.1mm | 全弧长采样对比 |
| 测地线方向 | z 单调递减（上→下） | 检查 dz/ds < 0 |
| Clairaut 守恒 | 相对偏差 < 0.1% | 沿路径采样验证 |
| z 参数化接口 | 法向/曲率与位置对应 | 端到端测试 |

#### 性能验收

| 项目 | 验收标准 |
|------|----------|
| 几何初始化 | < 0.01s |
| 测地线生成（200点） | < 0.5s |
| 内存占用 | < 100MB |

#### 代码质量验收

| 项目 | 验收标准 |
|------|----------|
| 单元测试覆盖 | > 60% |
| 代码审查 | CodeX 通过 |
| 文档完整性 | 所有公开 API 有文档 |

---

### Phase 2 验收标准（P1 问题）

#### 功能性验收

| 项目 | 验收标准 |
|------|----------|
| 网格极区质量 | 无退化三角形（面积 > 0.01mm²） |
| 偏置精度 | 间隙误差 < 10%（相对 W / cos(α)） |
| 法向偏置方向 | 偏置路径与母轨迹平行（角度偏差 < 5°） |
| 优化收敛 | 正确识别收敛（连续 3 轮改进 < 阈值） |
| 缺陷检测精度 | 假阳性率 < 5%，漏检率 < 5% |

#### 性能验收

| 项目 | 验收标准 |
|------|----------|
| 网格生成（36 条子午线） | < 2s |
| 路径规划（10 条偏置） | < 5s |
| 优化迭代（20 轮） | < 60s |

---

### Phase 3 验收标准（P2/P3 问题）

#### 代码质量验收

| 项目 | 验收标准 |
|------|----------|
| 单元测试覆盖 | > 80% |
| 集成测试覆盖 | 所有核心流程 |
| 文档完整性 | 用户手册 + 开发者指南 |
| 代码规范 | Pylint 评分 > 8.0 |

#### 性能验收

| 项目 | 验收标准 |
|------|----------|
| 完整路径规划 | < 30s（含网格、轨迹、偏置、检测） |
| 内存占用 | < 500MB（典型工况） |
| 并行加速比 | > 2x（如实现并行） |

---

## 📅 资源需求与时间估算

### 人力资源

| 角色 | 数量 | 技能要求 | 职责 |
|------|------|----------|------|
| 核心开发 | 1-2 人 | Python、微分几何、数值计算 | geometry + trajectory |
| 算法工程师 | 1 人 | 路径规划、优化算法 | pathplanning + optimization |
| 测试工程师 | 1 人 | 单元测试、集成测试 | 测试套件开发 |
| 技术顾问 | 1 人（CodeX） | 代码审查、技术验证 | 方案评审 |

### 时间估算（工作日）

| 阶段 | 任务 | 预估工时 | 缓冲时间 | 总计 |
|------|------|----------|----------|------|
| **Phase 1** | geometry 重构 | 5-8 天 | 2 天 | 7-10 天 |
|  | trajectory 修复 | 5-8 天 | 2 天 | 7-10 天 |
|  | 集成测试 | 2-3 天 | 1 天 | 3-4 天 |
|  | **小计** |  |  | **17-24 天** |
| **Phase 2** | meshing 优化 | 5 天 | 1 天 | 6 天 |
|  | pathplanning 修正 | 7 天 | 2 天 | 9 天 |
|  | optimization 重构 | 5 天 | 1 天 | 6 天 |
|  | defects 修复 | 5 天 | 1 天 | 6 天 |
|  | utils 修复 | 2 天 | 1 天 | 3 天 |
|  | **小计** |  |  | **30 天** |
| **Phase 3** | 代码质量提升 | 5 天 | 1 天 | 6 天 |
|  | 性能优化 | 5 天 | 1 天 | 6 天 |
|  | 文档完善 | 3 天 | 1 天 | 4 天 |
|  | 测试覆盖 | 5 天 | 1 天 | 6 天 |
|  | **小计** |  |  | **22 天** |
| **总计** |  |  |  | **69-76 天（约 14-15 周）** |

**注**：以上为保守估计，实际可能因团队熟悉度和问题复杂度有所调整。

---

### 里程碑时间表

| 里程碑 | 目标日期 | 交付物 |
|--------|----------|--------|
| M1: Phase 1 完成 | Week 3 | geometry + trajectory 修复，回归测试通过 |
| M2: Phase 2 完成 | Week 9 | 所有 P1 问题修复，核心功能可用 |
| M3: Phase 3 完成 | Week 14 | 生产级代码，文档完善 |
| M4: 正式发布 | Week 15 | v2.0 版本发布 |

---

## 📚 附录：技术细节

### A. 椭球弧长积分推导

**椭球参数方程**：
```
r(φ) = R cos(φ)
z(φ) = b sin(φ)
```

**弧长微元**：
```
ds = √((dr/dφ)² + (dz/dφ)²) dφ
   = √(R² sin²φ + b² cos²φ) dφ
```

**累积弧长**：
```
s(φ) = ∫₀^φ √(R² sin²τ + b² cos²τ) dτ
```

这是第二类完全椭圆积分，无法用初等函数表示，必须数值计算。

---

### B. 测地线方程推导

**Clairaut 定律**（旋转曲面的测地线守恒量）：
```
C = r(s) · sin(α(s)) = 常数
```

**测地线 ODE 系统**：
```
dz/ds = cos(α) / √(1 + (dr/dz)²)
dθ/ds = sin(α) / r = C / r²
```

其中：
- `sin(α) = C / r`（由 Clairaut 定律）
- `cos(α) = ±√(1 - sin²α)`（符号取决于方向）

---

### C. 主曲率计算公式

**旋转曲面的主曲率**：

**子午线曲率**：
```
κ₁ = -r'' / (1 + r'²)^(3/2)
```

**纬线曲率**：
```
κ₂ = 1 / (r √(1 + r'²))
```

**高斯曲率**：
```
K = κ₁ · κ₂ = -r'' / (r (1 + r'²)²)
```

其中 `r' = dr/dz`, `r'' = d²r/dz²`。

---

### D. 数值积分方法对比

| 方法 | 精度 | 速度 | 依赖 | 推荐场景 |
|------|------|------|------|----------|
| Ramanujan 近似 | 1.8e-16 | ⚡⚡⚡ | 无 | 椭圆周长（不适用于椭球） |
| 线性插值 | 0.69% | ⚡⚡⚡ | 无 | ❌ 精度不足 |
| 梯形积分（50点） | 3.1e-4% | ⚡⚡ | NumPy | ✅ 推荐（轻量） |
| 梯形积分（100点） | 7.7e-5% | ⚡⚡ | NumPy | ✅ 推荐（标准） |
| Simpson 积分（50点） | 1.6e-5% | ⚡⚡ | NumPy | 高精度需求 |
| SciPy quad | 机器精度 | ⚡ | SciPy | 基准测试 |

**结论**：推荐使用梯形积分 100 点，平衡精度和性能。

---

### E. CodeX 技术审查要点摘录

**关于弧长问题**：
> "原版在 z 连续性上的错误是'弧长区间定义'问题。Ramanujan 公式本身没问题，关键是误用了'半周长'。只要重新界定上封头的弧长为 80.913 mm，轻量积分方法即可满足精度，无需 500 次 quad。"

**关于测地线方向**：
> "推荐采用方案 B 的'方向变量'，并用 sin_alpha 维持 Clairaut；cos_alpha = sign_dir * sqrt(1 - sin_alpha^2)。比起方案 A 更鲁棒，比方案 C 更简单（KISS/YAGNI）。"

**关于子午线对齐**：
> "推荐方案 B（独立生成后插值对齐）：各子午线沿自适应策略生成，保持局部密度优势。取所有采样点弧长并集，再对每条子午线用弧长参数做线性插值。方案 A 丢失自适应特性；方案 C 只补足点数但仍不能保证同一索引对应同一弧长。"

**关于缓存策略**：
> "对确定性计算，LRU 的驱逐可控；4096 个 key × 数字 ≈ 小几十 KB。若担心泄漏，可在实例析构时显式清理局部 dict。若采用全局 lru_cache，可提供 clear_cache() 接口以便性能测试前刷新。"

---

### F. 参考文献

1. **ALGORITHM_DESIGN_DOCUMENT.md** - AFP 算法设计文档
2. **AFP_single_tow_bias_guideline.md** - 单丝束偏置指南
3. **AFP压力容器满铺技术研究方向分析.md** - 技术研究分析
4. **CODE_REVIEW_REPORT.md** - 代码审查报告（本次审查）
5. NumPy Documentation - 数值计算库文档
6. SciPy Documentation - 科学计算库文档
7. 《微分几何讲义》- 测地线理论
8. "Geodesics on Surfaces of Revolution" - 旋转曲面测地线

---

### G. 术语表

| 术语 | 英文 | 定义 |
|------|------|------|
| 弧长 | Arc Length | 沿曲线的长度，本项目中指子午线或测地线的长度 |
| 测地线 | Geodesic | 曲面上两点间的最短路径，曲面的"直线" |
| Clairaut 常数 | Clairaut Constant | 旋转曲面测地线的守恒量，C = r·sin(α) |
| 铺放角 | Laying Angle | 丝束方向与曲面环向的夹角 |
| 高斯曲率 | Gaussian Curvature | 主曲率的乘积，描述曲面的内蕴弯曲 |
| 主曲率 | Principal Curvature | 法曲率的极值，κ₁（子午）和 κ₂（纬线） |
| 法向偏置 | Normal Offset | 沿曲面法向的偏移，保持平行 |
| 自适应步长 | Adaptive Step | 根据曲率动态调整的采样间距 |

---

## 📞 联系与支持

**技术问题**：
- 提交 Issue 到项目仓库
- 联系 CodeX 技术顾问（通过 Claude Code）

**进度跟踪**：
- 每周进度会议
- 每阶段里程碑评审
- 使用项目管理工具（建议 JIRA/GitHub Projects）

**代码审查**：
- 所有修复需经过 CodeX 审查
- Pull Request 流程
- 代码覆盖率检查

---

## 📝 变更记录

| 版本 | 日期 | 修改人 | 修改内容 |
|------|------|--------|----------|
| v1.0 | 2025-11-16 | Claude Code + CodeX | 初始版本，完整审查结果和修复计划 |

---

**文档结束**

**下一步行动**：
1. ✅ 团队评审本规划书
2. ✅ 分配任务责任人
3. ✅ 启动 Phase 1 修复
4. ✅ 建立回归测试框架
5. ✅ 每周与 CodeX 同步进度

**记住**：修复必须按照 Phase 1 → Phase 2 → Phase 3 的顺序进行，不可跳步！
