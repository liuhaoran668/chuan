# 彩色轨迹可视化功能使用说明

## 功能概述

新增功能为AFP项目添加了增强的可视化能力：
1. **多色轨迹显示** - 不同轨迹以不同颜色区分
2. **褶皱区域高亮** - 红色加粗显示褶皱缺陷区域
3. **CSV直读可视化** - 直接从CSV文件加载并显示轨迹

---

## 快速开始

### 1. 多色轨迹显示

```python
from src.visualization.visualizer import Visualizer

# 假设已有轨迹数据
Visualizer.plot_trajectories_colored(
    trajectories=trajectories,       # 轨迹列表
    cmap='tab20',                    # 颜色映射（可选）
    legend=True,                     # 显示图例
    title="AFP铺放轨迹 - 彩色显示",
    save_path='output.png'           # 保存路径（可选）
)
```

### 2. 褶皱区域高亮

```python
# 定义褶皱数据
wrinkles = [
    {'traj_id': 0, 'start_idx': 10, 'end_idx': 30},
    {'traj_id': 2, 'start_idx': 20, 'end_idx': 40}
]

# 在多色轨迹上叠加褶皱高亮
Visualizer.plot_trajectories_colored(
    trajectories=trajectories,
    wrinkles=wrinkles,               # 褶皱数据
    title="轨迹与褶皱高亮"
)
```

### 3. 从CSV文件可视化

```python
# 直接读取CSV文件并可视化
Visualizer.plot_from_csv(
    csv_path='data/trajectories.csv',
    cmap='tab20',
    legend=True,
    title="从CSV加载的轨迹"
)
```

---

## 参数说明

### `plot_trajectories_colored()`

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `trajectories` | List[List[TrajectoryPoint]] | 必需 | 轨迹数据列表 |
| `cmap` | str | 'tab20' | 颜色映射名称 |
| `legend` | bool | True | 是否显示图例 |
| `title` | str | "AFP铺放轨迹（彩色）" | 图标题 |
| `save_path` | Optional[str] | None | 图像保存路径 |
| `ax` | Optional[Axes3D] | None | 外部3D坐标轴 |
| `wrinkles` | Optional[List] | None | 褶皱数据 |

### 褶皱数据格式

褶皱数据支持字典或对象，需包含以下字段：

```python
{
    'traj_id': int,        # 轨迹索引（必需）
    'start_idx': int,      # 起始点索引（必需）
    'end_idx': int         # 结束点索引（可选，默认start_idx+1）
}
```

**别名支持**：
- `traj_id` / `trajectory_id`
- `start_idx` / `start` / `location`
- `end_idx` / `end`

---

## 可用颜色映射

推荐的颜色映射：

| Colormap | 类型 | 适用场景 |
|----------|------|----------|
| `tab20` | 分类 | 中等数量轨迹（≤20条）- **推荐** |
| `Set3` | 分类 | 少量轨迹（≤12条） |
| `viridis` | 连续 | 大量轨迹（>20条） |
| `rainbow` | 连续 | 强调顺序变化 |

---

## 示例代码

### 完整示例

```python
import sys
sys.path.append('.')

from src.geometry.vessel_geometry import VesselGeometry
from src.trajectory.reference_trajectory import ReferenceTrajectory
from src.pathplanning.adaptive_path_planner import AdaptiveSingleTowPathPlanner
from src.visualization.visualizer import Visualizer

# 1. 创建几何体
vessel = VesselGeometry(R=183.8, b=160.0, r0=10.0, L=250.0)

# 2. 生成参考轨迹
ref_traj = ReferenceTrajectory(vessel)
reference_trajectory = ref_traj.generate(alpha_0_deg=60.0, num_points=200)

# 3. 规划多条轨迹
planner = AdaptiveSingleTowPathPlanner(vessel=vessel, W=12.7, Rmin=500.0)
trajectories = planner.plan_full_coverage_paths(
    reference_trajectory=reference_trajectory,
    max_iterations=10
)

# 4. 可视化
Visualizer.plot_trajectories_colored(
    trajectories=trajectories,
    cmap='tab20',
    legend=True,
    title=f"AFP铺放轨迹 ({len(trajectories)}条)",
    save_path='data/colored_output.png'
)
```

### 使用现有示例脚本

```bash
# 快速测试
python examples/quick_test_colored.py

# 完整演示（包含CSV读取、褶皱高亮等）
python examples/visualize_colored_demo.py
```

---

## 高级用法

### 在外部图形上叠加

```python
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

# 创建外部图形
fig = plt.figure(figsize=(15, 10))
ax = fig.add_subplot(111, projection='3d')

# 绘制轨迹到外部ax
Visualizer.plot_trajectories_colored(
    trajectories=trajectories,
    ax=ax,              # 传入外部ax
    legend=True
)

# 进一步定制
ax.set_title("自定义标题", fontsize=16)
plt.show()
```

### 单独高亮褶皱

```python
# 先绘制轨迹
ax = Visualizer.plot_trajectories_colored(
    trajectories=trajectories,
    legend=True
)

# 后续单独高亮褶皱
Visualizer.highlight_wrinkles(
    ax=ax,
    trajectories=trajectories,
    wrinkles=wrinkles,
    color='#ff0000',    # 自定义颜色
    linewidth=4.0       # 自定义线宽
)

plt.show()
```

---

## 性能说明

- **缓存机制**：颜色映射自动缓存，重复调用时无需重新生成
- **大数据量**：已测试100条轨迹×500点场景，性能良好
- **图例优化**：轨迹数量>10时，自动显示前5条+后5条

---

## 故障排除

### 问题1：图例显示不全

**原因**：轨迹数量过多（>10条）时自动简化图例

**解决**：正常行为，或设置 `legend=False` 关闭图例

### 问题2：褶皱未显示

**检查**：
1. 确认 `wrinkles` 参数格式正确
2. 确认 `traj_id` 和索引范围有效
3. 确认轨迹数据非空

### 问题3：TypeError: wrinkles需要为list或tuple类型

**原因**：传入了错误类型的 `wrinkles` 参数

**解决**：确保 `wrinkles` 为列表或元组，如 `wrinkles=[...]`

---

## 更新日志

**v1.0 (2025-01-17)**
- ✅ 新增多色轨迹显示功能
- ✅ 新增褶皱区域高亮功能
- ✅ 新增CSV直读可视化功能
- ✅ 添加颜色映射缓存优化
- ✅ 完善防御性编程和错误处理

---

## 技术细节

### 设计原则

实现遵循以下软件工程原则：

- **SOLID** - 单一职责、开闭原则
- **KISS** - 保持简单
- **DRY** - 避免代码重复
- **YAGNI** - 仅实现必要功能

### 代码位置

- 主代码：`src/visualization/visualizer.py`
- 示例脚本：`examples/visualize_colored_demo.py`
- 快速测试：`examples/quick_test_colored.py`

---

## 反馈与支持

如遇到问题或有改进建议，请联系项目维护者。
