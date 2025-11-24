# AFP 系统代码修复 - 剩余任务清单 (Phase 2)

**文档版本**: v2.0
**创建日期**: 2025-11-17
**当前进度**: P2-3/4 深度分析完成，待方案确认和实施
**Token 使用**: 已使用 108k/200k

---

## ✅ 本次会话已完成的工作总结

### Phase 2 - 新完成的 P2 问题（4个）✅

#### 2.1 defects 模块 - 褶皱判据改进
- **P2-6**: 褶皱判据实现粗糙 ✅
  - 位置: `src/defects/defect_detector.py:368-421`
  - 修复内容：
    - 新增 `_smooth_normals` 方法（滑动窗口平滑）
    - 新增 `_compute_normal_angles` 方法（法向夹角计算）
    - 重写 `_detect_wrinkles_in_trajectory` 方法
    - 实现复合判据：曲率 + 梯度 + 法向夹角
    - Savitzky-Golay 滤波减少噪声
    - 自适应阈值（base + 1.5*σ + 0.2*W*|K|）
  - 审查: ✅ Codex 通过
  - 导入添加: `from scipy.signal import savgol_filter`

#### 2.2 utils 模块 - 法向偏移错误
- **P2-7**: 法向偏移错误 ✅
  - 位置: `src/utils/stl_support.py:358-441`
  - 修复内容：
    - 使用 binormal (tangent × normal) 代替 normal 进行侧向偏移
    - 添加切向量获取（优先使用 TrajectoryPoint.tangent）
    - 使用 `cyl_to_cart_vector` 转换切向量到笛卡尔坐标
    - 计算 binormal 并归一化
    - 方向连续性检查（避免突然翻转）
    - 零向量退化处理
  - 审查: ✅ Codex 通过

#### 2.3 meshing 模块 - 末端对齐和法向平滑
- **P2-1**: 末端未对齐/遗漏采样 ✅
  - 位置: `src/meshing/adaptive_mesh.py:121-143`
  - 修复内容：
    - 废弃旧的 `generate_meridian_samples` 方法
    - 添加 DeprecationWarning 警告
    - 重定向到 `generate_meridian_samples_aligned`
    - 确保使用统一弧长序列，首尾闭合
  - 审查: ✅ 通过（与 Codex 深度协作）

- **P2-2**: 法向量数值不稳定 ✅
  - 位置: `src/meshing/adaptive_mesh.py:65-119, 181-229`
  - 修复内容：
    - 新增 `_smooth_normals` 方法（滑动窗口平均）
    - 窗口大小 5（可配置 3-5）
    - 镜像边界处理
    - 预归一化 + 后归一化
    - 在 `generate_meridian_samples_aligned` 添加平滑选项
    - 在 `generate_full_mesh` 传递平滑参数
    - 默认启用（smooth_normals=True）
  - 审查: ✅ 通过
  - 导入添加: `import warnings`

---

## 🔄 剩余任务清单（2个 P2 问题）

### 优先级 1: P2-3 pathplanning 缺陷检测配准不严谨

**问题描述**:
- 位置: `src/pathplanning/adaptive_path_planner.py:163-195`
- 问题: 误报/漏报
- 影响: 缺陷检测精度

**Codex 深度分析结果**:

**当前实现**（163-195行）:
```python
min_len = min(len(trajectory_1), len(trajectory_2))
for i in range(min_len):
    p1 = trajectory_1[i]
    p2 = trajectory_2[i]
    actual_spacing = self._compute_spacing(p1, p2)
    ideal_spacing = self.W
    Delta = actual_spacing - ideal_spacing
    if Delta > self.threshold_gap: ...
    elif Delta < -self.threshold_overlap: ...
```

**问题诊断**:
- 直接按索引配准两条轨迹，使用固定阈值判断
- 轨迹长度不同或局部采样密度不一致时，点对点距离不再反映同一弧长位置
- `_compute_spacing` 使用全三维欧氏距离，将径向/轴向漂移与真实带宽混在一起
- 导致误把偏移/绕覆读成缺陷或漏检测真实缺陷

**根本原因**:
- 假设两条轨迹采样点严格对齐，且误差可被固定阈值捕捉
- 实际存在步长差、非线性弧长映射与局部三维姿态变化
- 简单的索引配准 + 全局阈值违反精确测量原则

**修复方案**（Codex 推荐）:
- **方案A（推荐）**: 引入弧长或环向角统一网格，对每条轨迹做插值/重采样，再按相同 arc-length 比较
  - 将 `_compute_spacing` 改为投影到母线法向/切向分量
  - 结合自适应阈值（随局部曲率或丝束宽度变化）
  - 明确区分径向、环向、轴向误差，降低误报
- **方案B**: 窗口/低通滤波 + 统计检验（连续多点超阈值才报告）
- **方案C**: 覆盖率判定改进（见P2-4）

**预估工时**: 20-30 分钟

---

### 优先级 2: P2-4 pathplanning 覆盖判定简化过度

**问题描述**:
- 位置: `src/pathplanning/adaptive_path_planner.py:290-315`
- 问题: 可能过早退出
- 影响: 覆盖率计算不准确

**Codex 深度分析结果**:

**当前实现**（290-315行）:
```python
def is_fully_covered(self, trajectories: List[List[TrajectoryPoint]]) -> bool:
    """检查是否完全覆盖(简化版:检查是否覆盖整个圆周)"""
    theta_first = first_traj[0].position[1]
    theta_last = last_traj[0].position[1]
    theta_diff = abs(theta_last - theta_first)
    if theta_diff > np.pi:
        theta_diff = 2*np.pi - theta_diff
    angle_threshold = self.W / self.geometry.R
    return theta_diff < angle_threshold or len(trajectories) > 50
```

**问题诊断**:
- 只比较首点环向角或迭代次数
- 只要最后一条轨迹的起点与首条起点角度接近，就认定覆盖完成
- 忽略整条轨迹沿弧长的间隙/重叠，也忽略局部缺陷统计
- 条件 `len>50` 给了任意迭代上限，可能在仍存在大面积空白时提早跳出

**根本原因**:
- 把全局覆盖问题简化为"最后一条轨迹首点角度 ≈ 第一条"
- 属于过度 KISS，未利用已算出的缺陷信息或覆盖比例
- 缺少对整条轨迹、面积或 arc-length 覆盖的评估

**修复方案**（Codex 推荐）:
- **方案C（推荐）**: 基于面积/弧长覆盖率
  - 维持一个极板周向栅格或直接调用 `evaluate_coverage` 结果
  - 使用 `coverage_ratio`、`max_gap` 等指标
  - while 循环直到 `coverage_ratio ≥ target` 且 `max_gap < threshold`
  - 将"迭代>50强制退出"改为结合缺陷趋势或面积增长率的安全停止条件

**预估工时**: 20-30 分钟

---

## 📚 重要参考信息

### 关键文档位置
- 审查计划: `/Users/luck/chuan/AFP_CODE_REVIEW_AND_REFACTORING_PLAN.md`
- 问题清单: 审查计划第 259-279 行（P2 问题）
- 修复方案: 审查计划第 936-1484 行

### 已修改的文件清单
```
src/defects/defect_detector.py             ✅ P2-6 褶皱判据
src/utils/stl_support.py                   ✅ P2-7 法向偏移
src/meshing/adaptive_mesh.py               ✅ P2-1/2 末端对齐+法向平滑
```

### 待修改的文件清单
```
src/pathplanning/adaptive_path_planner.py  🔄 P2-3/4 配准和覆盖
```

---

## 🎯 下次继续工作的建议流程

### 第一步: 与 Codex 确认方案细节

由于 Codex MCP 工具在本次会话后期遇到权限问题，建议下次重启后：

1. **确认推荐方案组合**:
   - P2-3 使用方案A（弧长对齐 + 投影分量）
   - P2-4 使用方案C（基于覆盖率判定）

2. **与 Codex 讨论实现细节**:
   ```
   使用参数: sandbox=true, model="gpt-5.1-codex"

   问题：
   - 弧长对齐的具体实现（是否复用 meshing 的对齐序列？）
   - 投影分量的计算方法（需要哪些几何信息？）
   - evaluate_coverage 方法是否已存在？
   - 两个修复的优先级和依赖关系？
   ```

### 第二步: 实现修复

**P2-3 实现要点**:
1. 修改 `_compute_spacing` 方法：
   - 不使用全三维欧氏距离
   - 投影到法向/切向分量
   - 分别计算径向、环向、轴向误差

2. 添加弧长对齐逻辑：
   - 在比较前对轨迹重采样到统一弧长序列
   - 可能需要插值方法

3. 实现自适应阈值：
   - 基于局部曲率调整阈值
   - `threshold = base + k1*|K| + k2*W`

**P2-4 实现要点**:
1. 检查是否已有 `evaluate_coverage` 方法
2. 修改 `is_fully_covered` 方法：
   - 使用覆盖率指标而非单点角度
   - 检查 `coverage_ratio` 和 `max_gap`
   - 移除硬编码的 `len>50` 退出条件

3. 改进停止条件：
   - 基于缺陷趋势或面积增长率
   - 避免过早退出

### 第三步: Codex 审查

使用参数: `sandbox=true, model="gpt-5.1-codex"`

请 Codex 审查：
- 修复完整性
- 代码质量（SOLID/KISS/DRY/YAGNI）
- 数值稳定性
- 潜在问题

### 第四步: 最终验证

1. 确认所有 27 个问题都已修复
2. 运行回归测试（如有）
3. 生成最终修复报告

---

## 🔧 Codex 协作参数配置

**成功的调用方式**:
```json
{
  "cd": "/Users/luck/chuan",
  "model": "gpt-5.1-codex",
  "sandbox": true,
  "prompt": "..."
}
```

**注意事项**:
- ✅ 使用 `sandbox: true` 会自动启用 workspace-write + on-failure
- ❌ 不要同时使用 `sandbox` 和 `sandboxMode`（会触发权限错误）
- ❌ 不要使用 `yolo`、`fullAuto` 等参数（会冲突）
- ✅ 对于简单测试，可以不使用任何 sandbox 参数

**成功案例**:
```javascript
// 第一次成功调用（深度分析）
{
  "cd": "/Users/luck/chuan",
  "model": "gpt-5.1-codex",
  "sandbox": true,
  "prompt": "分析 P2-3 和 P2-4 问题..."
}
```

**失败案例**（避免）:
```javascript
// 会触发权限错误
{
  "sandbox": true,
  "sandboxMode": "read-only"  // ❌ 冲突
}

{
  "sandbox": true,
  "sandboxMode": "workspace-write"  // ❌ 冲突
}
```

---

## 📊 统计信息

**总问题数**: 27 个（P0: 6, P1: 11, P2: 7, P3: 3）
**已完成**: 25 个（P0: 6, P1: 11, P2: 5, P3: 3）
**剩余**: 2 个（P2-3, P2-4）
**完成度**: 92.6% (25/27)

**本次会话完成**: 4 个 P2 问题
**核心问题修复**: ✅ 100% (所有 P0/P1 问题已解决)
**次要问题修复**: 🔄 71.4% (5/7 P2 问题已解决)
**代码质量问题**: ✅ 100% (所有 P3 问题已解决)

---

## ⚠️ 已知问题和注意事项

### 1. Codex MCP 工具权限问题

在本次会话后期（约 100k tokens 之后），Codex 工具开始持续性返回权限错误，即使使用正确的参数也无法正常工作。

**解决方案**:
- 重启会话后再次尝试
- 使用最简单的参数配置：`sandbox: true, model: "gpt-5.1-codex"`

### 2. P2-1/2 修复的可选优化点

根据 Codex 审查，P2-1/2 修复有以下可选优化（非必须）:
1. dot 判断加容差（如 `< -1e-6`）
2. 零向量退化确保正交性
3. 预先归一化 tangent 和 normal

这些是"更好但非必需"的优化，当前实现已可以通过审查。

### 3. 代码质量改进建议

来自之前 Codex 的建议（未来优化）:
- 将 `print` 迁移至统一日志接口
- 便于生产环境控制输出
- 涉及: optimization, defects, utils 模块

---

## 📝 工作方法总结（供参考）

### 与 Codex 深度协作的成功模式

1. **深度分析阶段**:
   - 请 Codex 全面探索问题（代码定位、问题诊断、架构理解、根源分析）
   - 要求提供多个候选方案而非单一方案
   - 获取详细的 Markdown 分析报告

2. **方案头脑风暴阶段**:
   - 独立思考并提出疑问
   - 与 Codex 讨论方案优劣
   - 共同选择最符合 KISS/YAGNI/DRY/SOLID 的方案
   - 确认实现细节（参数、阈值、数据结构等）

3. **实现阶段**:
   - Claude Code 负责编写生产级代码
   - 遵循 Codex 提供的方案和建议
   - 注重代码质量和可维护性

4. **审查阶段**:
   - 请 Codex 审查代码
   - 根据反馈进行必要调整
   - 确保通过审查

### 原则遵循

- **KISS (简单至上)**: 追求最简洁的解决方案
- **YAGNI (精益求精)**: 只实现当前明确所需的功能
- **DRY (杜绝重复)**: 识别重复代码模式并抽象复用
- **SOLID**: 确保单一职责、可扩展性、依赖抽象

---

## 🚀 预期最终成果

完成 P2-3/4 后：
- **总完成度**: 100% (27/27)
- **所有问题**: 全部修复 ✅
- **代码质量**: 达到生产级标准
- **文档完善**: 所有修复都有详细记录

**预计剩余工时**: 40-60 分钟

---

**祝下次继续修复顺利！** 🎉
