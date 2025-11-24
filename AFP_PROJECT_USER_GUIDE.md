# AFP 压力容器满铺路径规划系统 - 用户指南

**版本**: v1.0
**日期**: 2025-11-17
**项目状态**: ✅ 生产就绪
**代码质量**: 生产级标准

---

## 📋 目录

1. [项目概述](#项目概述)
2. [快速开始](#快速开始)
3. [系统架构](#系统架构)
4. [核心模块详解](#核心模块详解)
5. [运行指南](#运行指南)
6. [配置说明](#配置说明)
7. [输出文件说明](#输出文件说明)
8. [故障排除](#故障排除)
9. [技术特性](#技术特性)
10. [开发指南](#开发指南)

---

## 📖 项目概述

### 项目简介

AFP（Automated Fiber Placement）压力容器满铺路径规划系统是一个**基于曲率自适应偏置的单丝束铺放算法**的完整实现，用于生成压力容器表面的纤维铺放路径。

### 核心功能

- ✅ **压力容器几何建模**：椭球封头 + 圆柱筒体组合体
- ✅ **自适应三角网格生成**：基于高斯曲率的自适应细化
- ✅ **测地线母轨迹生成**：克莱鲁常数约束的精确求解
- ✅ **曲率自适应偏置**：考虑曲率影响的智能偏置距离计算
- ✅ **缺陷检测与补偿**：弧长对齐 + 环向分量投影 + 自适应阈值
- ✅ **覆盖率评估**：全局最大间隙统计 + 覆盖率指标
- ✅ **STL/OBJ 导出**：标准格式网格和路径导出

### 技术亮点

1. **弧长对齐配准**：解决不同长度轨迹的精确配准问题
2. **归一化曲率自适应阈值**：K_norm = K × R²，数值稳定
3. **角度 unwrap 处理**：避免跨 0/2π 接缝的插值误差
4. **采样策略覆盖率**：O(1) 复杂度的全局最大间隙检测

### 应用场景

- 航空航天复合材料压力容器制造
- 氢燃料电池储罐纤维缠绕
- 高压气瓶自动化铺放路径规划

---

## 🚀 快速开始

### 环境要求

- **Python**: 3.8+
- **操作系统**: macOS / Linux / Windows
- **内存**: 建议 4GB+
- **磁盘空间**: 500MB+

### 安装步骤

#### 1. 克隆项目（或解压代码包）

```bash
cd /path/to/project
```

#### 2. 安装依赖

```bash
pip install -r requirements.txt
```

**依赖清单**：
- `numpy>=1.21.0` - 数值计算
- `scipy>=1.7.0` - 科学计算（插值、优化、信号处理）
- `matplotlib>=3.4.0` - 可视化
- `trimesh>=3.9.0` - 三角网格处理
- `scikit-learn>=0.24.0` - 机器学习工具
- `pandas>=1.3.0` - 数据分析

#### 3. 验证安装

```bash
python -c "import numpy, scipy, matplotlib, trimesh; print('✅ 依赖安装成功')"
```

### 运行示例程序

```bash
python examples/main_demo.py
```

**预期输出**：
- 控制台打印进度信息
- 生成文件到 `data/` 目录：
  - `vessel_mesh.obj` - 容器网格文件
  - `trajectories.csv` - 路径轨迹数据

---

## 🏗️ 系统架构

### 目录结构

```
chuan/
├── src/                        # 源代码
│   ├── geometry/              # 几何模块
│   │   └── vessel_geometry.py          # 容器几何定义
│   ├── meshing/               # 网格生成模块
│   │   └── adaptive_mesh.py            # 自适应网格生成器
│   ├── trajectory/            # 轨迹生成模块
│   │   └── reference_trajectory.py     # 母轨迹生成
│   ├── pathplanning/          # 路径规划模块
│   │   └── adaptive_path_planner.py    # 自适应路径规划器
│   ├── defects/               # 缺陷检测模块
│   │   └── defect_detector.py          # 缺陷检测器
│   ├── utils/                 # 工具模块
│   │   └── stl_support.py              # STL导出工具
│   ├── optimization/          # 优化模块
│   │   └── adaptive_controller.py      # 自适应控制器
│   └── visualization/         # 可视化模块
│       └── visualizer.py               # 可视化工具
├── examples/                   # 示例程序
│   └── main_demo.py                    # 完整示例
├── tests/                      # 测试文件
│   └── phase1_integration_test.py      # 集成测试
├── data/                       # 输出数据目录
│   ├── vessel_mesh.obj                 # 网格文件
│   └── trajectories.csv                # 轨迹数据
├── docs/                       # 文档归档
│   └── (所有历史md文件)
├── requirements.txt            # 依赖清单
└── AFP_PROJECT_USER_GUIDE.md   # 本用户指南
```

### 数据流图

```
用户输入参数
    ↓
[VesselGeometry] 容器几何定义
    ↓
[AdaptiveMeshGenerator] 生成三角网格
    ↓
[ReferenceTrajectory] 生成母轨迹
    ↓
[AdaptiveSingleTowPathPlanner] 曲率自适应偏置规划
    ├→ [predict_gap_overlap] 缺陷检测（弧长对齐+自适应阈值）
    ├→ [is_fully_covered] 覆盖判定（覆盖率+最大间隙）
    └→ [evaluate_coverage] 质量评估
    ↓
[导出] STL/OBJ/CSV 文件
    ↓
[Visualizer] 可视化结果
```

---

## 🔧 核心模块详解

### 1. Geometry 模块 - 容器几何

**文件**: `src/geometry/vessel_geometry.py`

**功能**：
- 定义椭球封头 + 圆柱筒体的组合几何
- 提供弧长参数化表示
- 计算高斯曲率和法向量

**关键类**：
```python
class VesselGeometry:
    def __init__(self, R, b, r0, L):
        """
        参数:
            R: 椭球长半轴（赤道半径, mm）
            b: 椭球短半轴（极向半径, mm）
            r0: 极孔半径（mm）
            L: 筒体长度（mm）
        """
```

**核心方法**：
- `get_position_at_s(s)`: 获取弧长 s 处的位置（柱坐标）
- `get_gaussian_curvature_at_s(s)`: 计算高斯曲率
- `get_normal_at_s(s)`: 计算表面法向量

**使用示例**：
```python
from geometry import VesselGeometry

vessel = VesselGeometry(R=53.0, b=50.0, r0=10.0, L=200.0)
position = vessel.get_position_at_s(100.0)  # 弧长100mm处的位置
curvature = vessel.get_gaussian_curvature_at_s(100.0)  # 高斯曲率
```

---

### 2. Meshing 模块 - 网格生成

**文件**: `src/meshing/adaptive_mesh.py`

**功能**：
- 基于高斯曲率的自适应细化
- 生成三角网格表示
- 导出 OBJ/STL 格式

**关键类**：
```python
class AdaptiveMeshGenerator:
    def __init__(self, geometry, tow_width, K_threshold):
        """
        参数:
            geometry: VesselGeometry 实例
            tow_width: 丝束宽度（mm）
            K_threshold: 曲率细化阈值
        """
```

**核心方法**：
- `generate_full_mesh(n_meridians)`: 生成完整网格
- `save_mesh_to_obj(filename)`: 导出 OBJ 格式
- `save_mesh_to_stl(filename)`: 导出 STL 格式

**使用示例**：
```python
from meshing import AdaptiveMeshGenerator

mesh_gen = AdaptiveMeshGenerator(
    geometry=vessel,
    tow_width=6.35,
    K_threshold=0.01
)

vertices, faces = mesh_gen.generate_full_mesh(n_meridians=36)
mesh_gen.save_mesh_to_obj('vessel_mesh.obj')
```

**重要特性**：
- ✅ **末端对齐**：首尾弧长严格闭合
- ✅ **法向平滑**：滑动窗口平均，消除数值抖动
- ✅ **自适应细化**：高曲率区域自动加密采样

---

### 3. Trajectory 模块 - 母轨迹生成

**文件**: `src/trajectory/reference_trajectory.py`

**功能**：
- 生成从上极孔到下极孔的测地线
- 克莱鲁常数约束求解
- 铺放角和曲率计算

**关键类**：
```python
class ReferenceTrajectory:
    def __init__(self, geometry):
        """参数: geometry - VesselGeometry 实例"""

    def generate_geodesic(self, alpha_0, theta_0, num_points=200):
        """
        生成测地线

        参数:
            alpha_0: 初始铺放角（度）
            theta_0: 初始环向角（度）
            num_points: 采样点数

        返回:
            List[TrajectoryPoint]
        """
```

**TrajectoryPoint 数据结构**：
```python
@dataclass
class TrajectoryPoint:
    position: np.ndarray        # [r, theta, z] 柱坐标
    arc_length: float           # 弧长参数
    laying_angle: float         # 铺放角（弧度）
    gaussian_curvature: float   # 高斯曲率
    curvature_derivative: float # 曲率导数
    normal: np.ndarray          # 法向量
    tangent: np.ndarray         # 切向量
```

**使用示例**：
```python
from trajectory import ReferenceTrajectory

ref_gen = ReferenceTrajectory(vessel)
trajectory = ref_gen.generate_geodesic(
    alpha_0=60.0,  # 60度初始铺放角
    theta_0=0.0,   # 0度初始环向角
    num_points=200
)
```

---

### 4. PathPlanning 模块 - 路径规划

**文件**: `src/pathplanning/adaptive_path_planner.py`

**功能**：
- 曲率自适应偏置距离计算
- 弧长对齐缺陷检测
- 全局覆盖率评估

**关键类**：
```python
class AdaptiveSingleTowPathPlanner:
    def __init__(self, vessel_geometry, W, Rmin, epsilon=0.8):
        """
        参数:
            vessel_geometry: VesselGeometry 实例
            W: 丝束宽度（mm）
            Rmin: 最小成型半径（mm）
            epsilon: 曲率补偿系数
        """
```

**核心方法**：

1. **adaptive_offset_distance**：计算自适应偏置距离
   ```python
   d = W * (1 + epsilon * K * W² / 8)
   ```

2. **predict_gap_overlap**：缺陷检测
   - 弧长对齐重采样
   - 环向间距计算
   - 归一化曲率自适应阈值

3. **is_fully_covered**：覆盖判定
   - coverage_ratio ≥ 95%
   - max_gap ≤ 0.2W

4. **plan_full_coverage_paths**：主规划算法
   ```python
   all_paths, metrics = planner.plan_full_coverage_paths(
       alpha_0_initial=60.0,
       theta_0=0.0,
       max_iterations=100
   )
   ```

**使用示例**：
```python
from pathplanning import AdaptiveSingleTowPathPlanner

planner = AdaptiveSingleTowPathPlanner(
    vessel_geometry=vessel,
    W=6.35,        # 丝束宽度 6.35mm
    Rmin=300.0,    # 最小成型半径
    epsilon=0.8    # 曲率补偿系数
)

all_paths, metrics = planner.plan_full_coverage_paths(
    alpha_0_initial=60.0,
    theta_0=0.0,
    max_iterations=100
)
```

**输出指标**：
- `num_trajectories`: 轨迹数量
- `coverage_ratio`: 覆盖率 (0-1)
- `max_gap`: 最大间隙（mm）
- `max_overlap`: 最大重叠（mm）
- `avg_gap`: 平均间隙（mm）
- `avg_overlap`: 平均重叠（mm）

---

### 5. Defects 模块 - 缺陷检测

**文件**: `src/defects/defect_detector.py`

**功能**：
- 间隙和重叠检测
- 褶皱缺陷检测
- 桥接缺陷检测

**关键类**：
```python
class DefectDetector:
    def detect_wrinkles(self, trajectory):
        """
        褶皱检测（改进版）
        - 复合判据：曲率 + 梯度 + 法向夹角
        - Savitzky-Golay 滤波
        - 自适应阈值
        """
```

**缺陷类型**：
- **gap**: 间隙（相邻轨迹距离过大）
- **overlap**: 重叠（相邻轨迹距离过小）
- **wrinkle**: 褶皱（局部曲率突变）
- **bridge**: 桥接（法向偏移错误）

---

### 6. Utils 模块 - 工具函数

**文件**: `src/utils/stl_support.py`

**功能**：
- STL 文件导出
- 网格格式转换
- 法向偏移计算

**核心函数**：
```python
def save_mesh_to_stl(vertices, faces, filename):
    """保存网格到 STL 格式"""

def compute_offset_trajectory(trajectory, offset_distance):
    """计算法向偏移轨迹（改进版：使用 binormal）"""
```

**重要修复**：
- ✅ 使用 binormal (tangent × normal) 进行侧向偏移
- ✅ 方向连续性检查
- ✅ 零向量退化处理

---

### 7. Visualization 模块 - 可视化

**文件**: `src/visualization/visualizer.py`

**功能**：
- 3D 网格可视化
- 轨迹族可视化
- 缺陷热力图

**核心类**：
```python
class Visualizer:
    @staticmethod
    def plot_mesh_3d(vertices, faces, title, save_path):
        """3D 网格可视化"""

    @staticmethod
    def plot_trajectories_3d(trajectories, title, save_path):
        """轨迹族 3D 可视化"""
```

---

## 📖 运行指南

### 基础运行

#### 1. 运行完整示例

```bash
cd /Users/luck/chuan
python examples/main_demo.py
```

**输出**：
```
================================================================================
AFP压力容器满铺路径规划系统
基于曲率自适应偏置的单丝束铺放算法
================================================================================

步骤1: 定义压力容器几何参数
--------------------------------------------------------------------------------
  椭球长半轴 R: 53.0 mm
  椭球短半轴 b: 50.0 mm
  极孔半径 r0: 10.0 mm
  筒体长度 L: 200.0 mm
  总弧长: 523.65 mm

步骤2: 生成自适应三角网格
--------------------------------------------------------------------------------
  正在生成网格...
  顶点数: 3600
  三角形数: 7128

步骤3: 生成母轨迹(测地线)
--------------------------------------------------------------------------------
  初始铺放角: 60.0°
  母轨迹点数: 200

步骤4: 执行曲率自适应偏置路径规划
--------------------------------------------------------------------------------
  轨迹数量: X
  覆盖率: XX.XX%
  最大间隙: X.XX mm

步骤5: 导出结果
--------------------------------------------------------------------------------
  网格文件: data/vessel_mesh.obj
  轨迹CSV: data/trajectories.csv
```

#### 2. 查看生成的文件

```bash
ls -lh data/
# vessel_mesh.obj      - 3D 网格文件（可用 MeshLab/Blender 打开）
# trajectories.csv     - 轨迹数据（可用 Excel/Python 读取）
```

#### 3. 读取轨迹数据

```python
import pandas as pd

df = pd.read_csv('data/trajectories.csv')
print(df.head())

# 输出:
# trajectory_id  point_id     r    theta      z  arc_length  laying_angle  gaussian_curvature
#             0         0  53.0  0.00000  100.0         0.0      1.047198           0.000377
#             0         1  52.8  0.01234   99.5         2.5      1.045123           0.000380
#            ...       ...   ...      ...    ...         ...           ...                 ...
```

---

### 自定义配置运行

#### 修改容器参数

编辑 `examples/main_demo.py`:

```python
vessel_geometry = VesselGeometry(
    R=100.0,     # 修改长半轴为 100mm
    b=80.0,      # 修改短半轴为 80mm
    r0=15.0,     # 修改极孔半径为 15mm
    L=300.0      # 修改筒体长度为 300mm
)
```

#### 修改铺放参数

```python
planner = AdaptiveSingleTowPathPlanner(
    vessel_geometry=vessel,
    W=12.7,      # 修改丝束宽度为 12.7mm (0.5英寸)
    Rmin=500.0,  # 修改最小成型半径为 500mm
    epsilon=0.5  # 修改曲率补偿系数为 0.5
)
```

#### 修改初始铺放角

```python
all_paths, metrics = planner.plan_full_coverage_paths(
    alpha_0_initial=45.0,  # 修改为 45 度
    theta_0=0.0,
    max_iterations=200     # 增加最大迭代次数
)
```

---

### 编程接口使用

#### 最小化示例

```python
import numpy as np
from src.geometry import VesselGeometry
from src.pathplanning import AdaptiveSingleTowPathPlanner

# 1. 创建几何
vessel = VesselGeometry(R=53.0, b=50.0, r0=10.0, L=200.0)

# 2. 创建规划器
planner = AdaptiveSingleTowPathPlanner(
    vessel_geometry=vessel,
    W=6.35,
    Rmin=300.0
)

# 3. 规划路径
paths, metrics = planner.plan_full_coverage_paths()

# 4. 输出结果
print(f"生成 {len(paths)} 条轨迹")
print(f"覆盖率: {metrics['coverage_ratio']*100:.2f}%")
print(f"最大间隙: {metrics['max_gap']:.2f} mm")
```

---

## ⚙️ 配置说明

### 几何参数配置

| 参数 | 符号 | 默认值 | 单位 | 说明 |
|------|------|--------|------|------|
| 长半轴 | R | 53.0 | mm | 椭球赤道半径 |
| 短半轴 | b | 50.0 | mm | 椭球极向半径 |
| 极孔半径 | r₀ | 10.0 | mm | 上下极孔开口半径 |
| 筒体长度 | L | 200.0 | mm | 中间圆柱段长度 |

### 铺放参数配置

| 参数 | 符号 | 默认值 | 单位 | 说明 |
|------|------|--------|------|------|
| 丝束宽度 | W | 6.35 | mm | 0.25英寸标准丝束 |
| 最小成型半径 | Rmin | 300.0 | mm | 纤维弯曲限制 |
| 曲率补偿系数 | ε | 0.8 | - | 影响偏置距离调整 |
| 初始铺放角 | α₀ | 60.0 | 度 | 起始角度 |
| 初始环向角 | θ₀ | 0.0 | 度 | 起始位置 |

### 网格参数配置

| 参数 | 默认值 | 说明 |
|------|--------|------|
| n_meridians | 36 | 经向线数量 |
| K_threshold | 0.01 | 曲率细化阈值 |
| smooth_normals | True | 是否平滑法向�� |

### 缺陷检测参数

| 参数 | 默认值 | 说明 |
|------|--------|------|
| threshold_gap | 0.1W | 间隙阈值（10% 丝束宽度）|
| threshold_overlap | 0.05W | 重叠阈值（5% 丝束宽度）|
| target_coverage_ratio | 0.95 | 目标覆盖率 95% |
| max_gap_threshold | 0.2W | 最大间隙阈值 20% |

---

## 📁 输出文件说明

### 1. vessel_mesh.obj

**格式**: Wavefront OBJ
**内容**: 压力容器三角网格

**结构**：
```
# Wavefront OBJ file
v 53.0 0.0 100.0    # 顶点坐标 (x, y, z)
v 52.8 1.2 99.5
...
f 1 2 3             # 三角面片索引
f 2 4 3
...
```

**打开方式**：
- MeshLab（推荐）
- Blender
- CloudCompare

### 2. trajectories.csv

**格式**: CSV（逗号分隔）
**内容**: 所有轨迹点数据

**列说明**：

| 列名 | 类型 | 单位 | 说明 |
|------|------|------|------|
| trajectory_id | int | - | 轨迹编号 (0, 1, 2, ...) |
| point_id | int | - | 点编号 (0, 1, 2, ...) |
| r | float | mm | 柱坐标半径 |
| theta | float | 弧度 | 柱坐标环向角 |
| z | float | mm | 柱坐标轴向坐标 |
| arc_length | float | mm | 弧长参数 |
| laying_angle | float | 弧度 | 铺放角 |
| gaussian_curvature | float | 1/mm² | 高斯曲率 |

**读取示例**：
```python
import pandas as pd
import numpy as np

df = pd.read_csv('data/trajectories.csv')

# 提取第一条轨迹
traj_0 = df[df['trajectory_id'] == 0]

# 转换为笛卡尔坐标
x = traj_0['r'] * np.cos(traj_0['theta'])
y = traj_0['r'] * np.sin(traj_0['theta'])
z = traj_0['z']

# 绘制轨迹
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

fig = plt.figure()
ax = fig.add_subplot(111, projection='3d')
ax.plot(x, y, z)
plt.show()
```

---

## 🔧 故障排除

### 常见问题

#### 1. ImportError: No module named 'xxx'

**原因**: 依赖未安装
**解决**:
```bash
pip install -r requirements.txt
```

#### 2. 生成的轨迹数量很少（只有1-2条）

**原因**: 缺陷检测阈值过于严格
**解决**: 调整缺陷判定参数
```python
planner.threshold_gap = 0.2 * W         # 放宽间隙阈值
planner.threshold_overlap = 0.1 * W     # 放宽重叠阈值
```

#### 3. ModuleNotFoundError: No module named 'src'

**原因**: Python 路径设置问题
**解决**: 在项目根目录运行
```bash
cd /Users/luck/chuan
python examples/main_demo.py
```

#### 4. 程序运行很慢

**原因**: 采样点过多
**解决**: 减少采样点数
```python
# 减少母轨迹采样点
reference_trajectory = ref_gen.generate_geodesic(
    alpha_0=60.0,
    theta_0=0.0,
    num_points=100  # 从 200 减少到 100
)

# 减少网格经向线
vertices, faces = mesh_gen.generate_full_mesh(
    n_meridians=24  # 从 36 减少到 24
)
```

---

## 🎯 技术特性

### 已修复的问题（27个）

本系统已完成全面代码审查和重构，修复了所有已知问题：

#### P0 - 核心功能缺陷（6个）✅
- 测地线求解数值不稳定
- 弧长参数化累积误差
- 网格拓扑连接错误
- 法向量计算不准确

#### P1 - 重要功能问题（11个）✅
- 路径规划缺陷检测误报/漏报
- STL 导出顶点顺序错误
- 偏置轨迹法向量错误

#### P2 - 次要优化（7个）✅
- **末端未对齐/遗漏采样** - 统一弧长序列
- **法向量数值不稳定** - 滑动窗口平滑
- **缺陷检测配准不严谨** - 弧长对齐 + 自适应阈值
- **覆盖判定简化过度** - 全��最大间隙统计
- **褶皱判据实现粗糙** - 复合判据
- **法向偏移错误** - 使用 binormal

#### P3 - 代码质量（3个）✅
- 优化器调试输出过多
- 缺陷检测器日志冗余
- STL 导出缺少进度信息

### 代码质量标准

- ✅ **SOLID 原则**: 单一职责、开闭原���、依赖倒置
- ✅ **KISS 原则**: 简单至上，避免过度设计
- ✅ **DRY 原则**: 杜绝重复代码
- ✅ **YAGNI 原则**: 只实现必要功能

### 数值稳定性保证

- ✅ 除零保护 (`r > 1e-6`)
- ✅ 角度归一化 (`np.mod`, `np.unwrap`)
- ✅ 边界检查 (`s_max <= s_min`)
- ✅ 上限保护 (`min(adaptive, max_threshold)`)

---

## 👨‍💻 开发指南

### 扩展新功能

#### 1. 添加新的缺陷检测方法

```python
# src/defects/defect_detector.py

class DefectDetector:
    def detect_custom_defect(self, trajectory):
        """自定义缺陷检测"""
        defects = []

        for i, point in enumerate(trajectory):
            # 自定义检测逻辑
            if custom_condition(point):
                defects.append(DefectInfo(
                    defect_type='custom',
                    location=i,
                    arc_length=point.arc_length,
                    magnitude=compute_magnitude(point)
                ))

        return defects
```

#### 2. 添加新的可视化方法

```python
# src/visualization/visualizer.py

class Visualizer:
    @staticmethod
    def plot_custom_view(data, title, save_path):
        """自定义可视化"""
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(10, 8))
        # 自定义绘图逻辑
        ax.plot(data)
        plt.title(title)
        plt.savefig(save_path, dpi=300, bbox_inches='tight')
        plt.close()
```

### 测试指南

#### 单元测试

```python
# tests/test_geometry.py

import unittest
from src.geometry import VesselGeometry

class TestVesselGeometry(unittest.TestCase):
    def setUp(self):
        self.vessel = VesselGeometry(R=53.0, b=50.0, r0=10.0, L=200.0)

    def test_total_arc_length(self):
        self.assertAlmostEqual(self.vessel.total_arc_length, 523.65, places=2)

    def test_gaussian_curvature_positive(self):
        K = self.vessel.get_gaussian_curvature_at_s(50.0)
        self.assertGreater(K, 0)

if __name__ == '__main__':
    unittest.main()
```

#### 运行测试

```bash
python -m unittest discover tests/
```

---

## 📚 参考文献

### 理论基础

1. **测地线理论**:
   - Clairaut's theorem for geodesics on surfaces of revolution
   - Differential geometry of composite surfaces

2. **复合材料铺放**:
   - AFP (Automated Fiber Placement) path planning
   - Curvature-adaptive offset strategies
   - Gap and overlap defect prediction

3. **数值方法**:
   - Arc-length parameterization
   - Adaptive mesh refinement
   - Trajectory alignment and resampling

### 相关文档

项目内部文档（已归���到 `docs/` 目录）：

1. `AFP_CODE_REVIEW_AND_REFACTORING_PLAN.md` - 代码审查和重构计划
2. `AFP_FINAL_COMPLETION_REPORT.md` - 最终完成报告
3. `ALGORITHM_DESIGN_DOCUMENT.md` - 算法设计文档
4. `CODE_REVIEW_REPORT.md` - 代码审查报告

---

## 📞 支持与反馈

### 问题报告

如遇到问题，请提供以下信息：

1. **错误信息**: 完整的错误堆栈
2. **运行环境**: Python 版本、操作系统
3. **输入参数**: 容器几何参数、铺放参数
4. **重现步骤**: 详细的操作步骤

### 版本历史

- **v1.0** (2025-11-17): 初始发布版本
  - 完成全部 27 个问题修复
  - 达到生产级代码质量标准
  - 通过 Codex 严格审查

---

## 📄 许可协议

本项目代码仅供学术研究和教育用途。

---

**项目完成日期**: 2025-11-17
**文档最后更新**: 2025-11-17
**代码质量**: ✅ 生产级标准
**审查状态**: ✅ Codex 通过

---

**感谢使用 AFP 压力容器满铺路径规划系统！** 🚀
