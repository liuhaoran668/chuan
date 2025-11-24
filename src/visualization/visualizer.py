"""
3D可视化工具
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.lines import Line2D
from typing import List, Optional, Dict, Tuple, Union, Any
import csv
import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(__file__)))
from trajectory.reference_trajectory import TrajectoryPoint


class Visualizer:
    """
    路径和网格可视化工具
    """

    # 颜色映射缓存（类变量）
    _color_cache: Dict[str, List[Tuple[float, float, float, float]]] = {}

    @staticmethod
    def plot_trajectories_3d(trajectories: List[List[TrajectoryPoint]],
                            title: str = "AFP铺放轨迹",
                            save_path: Optional[str] = None):
        """
        3D可视化所有轨迹

        参数:
            trajectories: 轨迹列表
            title: 图标题
            save_path: 保存路径(可选)
        """
        fig = plt.figure(figsize=(12, 10))
        ax = fig.add_subplot(111, projection='3d')

        # 防御性检查：空数据
        if not trajectories or len(trajectories) == 0:
            ax.text(0.5, 0.5, 0.5, '无轨迹数据', ha='center', va='center',
                   transform=ax.transAxes, fontsize=14)
            ax.set_title(title + " (无数据)", fontsize=14)
            if save_path:
                plt.savefig(save_path, dpi=300, bbox_inches='tight')
            plt.show()
            return

        # 颜色映射
        cmap = plt.cm.get_cmap('viridis', max(1, len(trajectories)))

        # 追踪是否绘制了任何曲线
        plotted_any = False

        for idx, trajectory in enumerate(trajectories):
            # 防御性检查：跳过空轨迹
            if not trajectory or len(trajectory) == 0:
                continue

            # 提取坐标
            points = np.array([Visualizer._cyl_to_cart(p.position) for p in trajectory])

            if len(points) > 0:
                ax.plot(points[:, 0], points[:, 1], points[:, 2],
                       color=cmap(idx), linewidth=1.5, alpha=0.7,
                       label=f'轨迹 {idx}' if idx % 10 == 0 else '')
                plotted_any = True

        # 如果没有绘制任何曲线，显示提示
        if not plotted_any:
            ax.text(0.5, 0.5, 0.5, '无有效轨迹数据', ha='center', va='center',
                   transform=ax.transAxes, fontsize=14)
            ax.set_title(title + " (无有效数据)", fontsize=14)

        ax.set_xlabel('X (mm)')
        ax.set_ylabel('Y (mm)')
        ax.set_zlabel('Z (mm)')
        if plotted_any:
            ax.set_title(title, fontsize=14, fontproperties='SimHei')
        else:
            ax.set_title(title + " (无有效数据)", fontsize=14, fontproperties='SimHei')

        # 设置相等的比例
        max_range = np.array([
            ax.get_xlim3d()[1] - ax.get_xlim3d()[0],
            ax.get_ylim3d()[1] - ax.get_ylim3d()[0],
            ax.get_zlim3d()[1] - ax.get_zlim3d()[0]
        ]).max() / 2.0

        mid_x = (ax.get_xlim3d()[0] + ax.get_xlim3d()[1]) * 0.5
        mid_y = (ax.get_ylim3d()[0] + ax.get_ylim3d()[1]) * 0.5
        mid_z = (ax.get_zlim3d()[0] + ax.get_zlim3d()[1]) * 0.5

        ax.set_xlim3d([mid_x - max_range, mid_x + max_range])
        ax.set_ylim3d([mid_y - max_range, mid_y + max_range])
        ax.set_zlim3d([mid_z - max_range, mid_z + max_range])

        # 添加图例(仅显示部分)
        if len(trajectories) <= 10:
            ax.legend()

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"图像已保存到: {save_path}")

        plt.show()

    @staticmethod
    def plot_single_trajectory_2d(trajectory: List[TrajectoryPoint],
                                  title: str = "母轨迹展开图",
                                  save_path: Optional[str] = None):
        """
        2D展开图显示单条轨迹

        参数:
            trajectory: 单条轨迹
            title: 图标题
            save_path: 保存路径
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))

        # 防御性检查：空轨迹
        if not trajectory or len(trajectory) == 0:
            fig.text(0.5, 0.5, '无轨迹数据', ha='center', va='center', fontsize=14)
            plt.suptitle(title + " (无数据)", fontsize=14)
            if save_path:
                plt.savefig(save_path, dpi=300, bbox_inches='tight')
            plt.show()
            return

        # 提取数据（防御性访问属性）
        arc_lengths = [p.arc_length for p in trajectory]
        radii = [p.position[0] for p in trajectory]
        z_coords = [p.position[2] for p in trajectory]

        # 高斯曲率：使用 getattr 避免 AttributeError
        curvatures = [getattr(p, 'gaussian_curvature', 0.0) for p in trajectory]

        # 子图1: r-z 曲线
        ax1.plot(z_coords, radii, 'b-', linewidth=2)
        ax1.set_xlabel('Z (mm)', fontsize=12)
        ax1.set_ylabel('R (mm)', fontsize=12)
        ax1.set_title('轨迹形状 (子午面)', fontsize=12, fontproperties='SimHei')
        ax1.grid(True, alpha=0.3)

        # 子图2: 高斯曲率沿弧长分布
        ax2.plot(arc_lengths, curvatures, 'r-', linewidth=2)
        ax2.set_xlabel('弧长 (mm)', fontsize=12)
        ax2.set_ylabel('高斯曲率 (1/mm²)', fontsize=12)
        ax2.set_title('高斯曲率分布', fontsize=12, fontproperties='SimHei')
        ax2.grid(True, alpha=0.3)
        ax2.axhline(y=0, color='k', linestyle='--', alpha=0.5)

        plt.suptitle(title, fontsize=14, fontproperties='SimHei')
        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"图像已保存到: {save_path}")

        plt.show()

    @staticmethod
    def plot_mesh_3d(vertices: np.ndarray, faces: np.ndarray,
                    title: str = "压力容器网格",
                    save_path: Optional[str] = None):
        """
        3D可视化三角网格

        参数:
            vertices: 顶点数组(N×3)
            faces: 面片索引(M×3)
            title: 图标题
            save_path: 保存路径
        """
        fig = plt.figure(figsize=(12, 10))
        ax = fig.add_subplot(111, projection='3d')

        # 绘制三角网格
        ax.plot_trisurf(vertices[:, 0], vertices[:, 1], vertices[:, 2],
                       triangles=faces, cmap='viridis', alpha=0.6,
                       edgecolor='none')

        ax.set_xlabel('X (mm)')
        ax.set_ylabel('Y (mm)')
        ax.set_zlabel('Z (mm)')
        ax.set_title(title, fontsize=14, fontproperties='SimHei')

        # 设置相等比例
        max_range = np.array([
            vertices[:, 0].max() - vertices[:, 0].min(),
            vertices[:, 1].max() - vertices[:, 1].min(),
            vertices[:, 2].max() - vertices[:, 2].min()
        ]).max() / 2.0

        mid_x = (vertices[:, 0].max() + vertices[:, 0].min()) * 0.5
        mid_y = (vertices[:, 1].max() + vertices[:, 1].min()) * 0.5
        mid_z = (vertices[:, 2].max() + vertices[:, 2].min()) * 0.5

        ax.set_xlim3d([mid_x - max_range, mid_x + max_range])
        ax.set_ylim3d([mid_y - max_range, mid_y + max_range])
        ax.set_zlim3d([mid_z - max_range, mid_z + max_range])

        plt.tight_layout()

        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"图像已保存到: {save_path}")

        plt.show()

    @staticmethod
    def _cyl_to_cart(cyl_pos: np.ndarray) -> np.ndarray:
        """柱坐标转笛卡尔坐标"""
        r, theta, z = cyl_pos
        return np.array([
            r * np.cos(theta),
            r * np.sin(theta),
            z
        ])

    @staticmethod
    def _get_color_map(n_colors: int, cmap_name: str = 'tab20') -> List[Tuple[float, float, float, float]]:
        """
        获取颜色映射（带缓存）

        参数:
            n_colors: 需要的颜色数量
            cmap_name: colormap名称

        返回:
            颜色列表(RGBA元组)
        """
        cache_key = f"{cmap_name}_{n_colors}"

        # 检查缓存
        if cache_key in Visualizer._color_cache:
            return Visualizer._color_cache[cache_key]

        # 生成颜色映射
        if n_colors <= 0:
            return []

        cmap = plt.cm.get_cmap(cmap_name)

        # 对于tab20等分类colormap，如果超过范围则循环使用
        if 'tab' in cmap_name.lower() or 'set' in cmap_name.lower():
            # 分类colormap通常有固定数量的颜色
            max_colors = cmap.N if hasattr(cmap, 'N') else 20
            colors = [cmap(i % max_colors) for i in range(n_colors)]
        else:
            # 连续colormap按比例映射
            colors = [cmap(i / max(1, n_colors - 1)) for i in range(n_colors)]

        # 缓存结果
        Visualizer._color_cache[cache_key] = colors

        return colors

    @staticmethod
    def plot_trajectories_colored(
        trajectories: List[List[TrajectoryPoint]],
        cmap: str = 'tab20',
        legend: bool = True,
        title: str = "AFP铺放轨迹（彩色）",
        save_path: Optional[str] = None,
        ax = None,
        wrinkles: Optional[Union[List[Any], List[Dict[str, Any]]]] = None
    ):
        """
        3D可视化所有轨迹（多色显示）

        参数:
            trajectories: 轨迹列表
            cmap: colormap名称（默认'tab20'用于分类色）
            legend: 是否显示图例
            title: 图标题
            save_path: 保存路径(可选)
            ax: 外部传入的3D坐标轴(可选)
            wrinkles: 褶皱缺陷数据(可选)，支持DefectInfo对象或字典列表
        """
        # 创建图形或使用外部传入的ax
        if ax is None:
            fig = plt.figure(figsize=(12, 10))
            ax = fig.add_subplot(111, projection='3d')
            own_figure = True
        else:
            own_figure = False
            fig = ax.figure

        # 防御性检查：空数据
        if not trajectories or len(trajectories) == 0:
            ax.text(0.5, 0.5, 0.5, '无轨迹数据', ha='center', va='center',
                   transform=ax.transAxes, fontsize=14)
            ax.set_title(title + " (无数据)", fontsize=14)
            if save_path and own_figure:
                plt.savefig(save_path, dpi=300, bbox_inches='tight')
            if own_figure:
                plt.show()
            return ax

        # 获取颜色映射
        n_trajectories = len(trajectories)
        colors = Visualizer._get_color_map(n_trajectories, cmap)

        # 追踪是否绘制了任何曲线
        plotted_any = False

        # 绘制所有轨迹
        for idx, trajectory in enumerate(trajectories):
            # 防御性检查：跳过空轨迹
            if not trajectory or len(trajectory) == 0:
                continue

            # 提取坐标
            points = np.array([Visualizer._cyl_to_cart(p.position) for p in trajectory])

            if len(points) > 0:
                color = colors[idx] if idx < len(colors) else colors[idx % len(colors)]
                ax.plot(points[:, 0], points[:, 1], points[:, 2],
                       color=color, linewidth=1.5, alpha=0.8,
                       label=f'轨迹 {idx}')
                plotted_any = True

        # 如果提供了褶皱数据，高亮显示
        if wrinkles:
            if not isinstance(wrinkles, (list, tuple)):
                raise TypeError("wrinkles参数需要为list或tuple类型")
            if plotted_any:
                Visualizer._draw_wrinkles(ax, trajectories, wrinkles)

        # 如果没有绘制任何曲线，显示提示
        if not plotted_any:
            ax.text(0.5, 0.5, 0.5, '无有效轨迹数据', ha='center', va='center',
                   transform=ax.transAxes, fontsize=14)
            ax.set_title(title + " (无有效数据)", fontsize=14)
        else:
            ax.set_xlabel('X (mm)')
            ax.set_ylabel('Y (mm)')
            ax.set_zlabel('Z (mm)')
            ax.set_title(title, fontsize=14, fontproperties='SimHei')

            # 设置相等的比例
            try:
                max_range = np.array([
                    ax.get_xlim3d()[1] - ax.get_xlim3d()[0],
                    ax.get_ylim3d()[1] - ax.get_ylim3d()[0],
                    ax.get_zlim3d()[1] - ax.get_zlim3d()[0]
                ]).max() / 2.0

                mid_x = (ax.get_xlim3d()[0] + ax.get_xlim3d()[1]) * 0.5
                mid_y = (ax.get_ylim3d()[0] + ax.get_ylim3d()[1]) * 0.5
                mid_z = (ax.get_zlim3d()[0] + ax.get_zlim3d()[1]) * 0.5

                ax.set_xlim3d([mid_x - max_range, mid_x + max_range])
                ax.set_ylim3d([mid_y - max_range, mid_y + max_range])
                ax.set_zlim3d([mid_z - max_range, mid_z + max_range])
            except Exception:
                # 如果设置比例失败，静默忽略
                pass

            # 添加图例
            if legend:
                # 如果轨迹太多，只显示部分图例
                if n_trajectories <= 10:
                    ax.legend(fontsize=8, loc='upper right')
                else:
                    # 仅显示前5个和后5个
                    handles, labels = ax.get_legend_handles_labels()
                    if len(handles) > 10:
                        # 创建省略号占位符
                        ellipsis_handle = Line2D([], [], color='none', label='...')
                        selected_handles = handles[:5] + [ellipsis_handle] + handles[-5:]
                        selected_labels = labels[:5] + ['...'] + labels[-5:]
                        ax.legend(selected_handles, selected_labels, fontsize=8, loc='upper right')

        if own_figure:
            plt.tight_layout()

        if save_path and own_figure:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"图像已保存到: {save_path}")

        if own_figure:
            plt.show()

        return ax

    @staticmethod
    def _draw_wrinkles(
        ax,
        trajectories: List[List[TrajectoryPoint]],
        wrinkles: Union[List[Any], List[Dict[str, Any]]],
        color: str = '#e74c3c',
        linewidth: float = 3.0,
        alpha: float = 0.9
    ):
        """
        在3D图上高亮显示褶皱区域（内部方法）

        参数:
            ax: 3D坐标轴
            trajectories: 轨迹列表
            wrinkles: 褶皱数据列表
            color: 高亮颜色
            linewidth: 线宽
            alpha: 透明度
        """
        label_added = False

        for wrinkle in wrinkles:
            # 支持字典或对象（鸭子类型）
            if isinstance(wrinkle, dict):
                traj_id = wrinkle.get('traj_id', wrinkle.get('trajectory_id', -1))
                start_idx = wrinkle.get('start_idx', wrinkle.get('start', wrinkle.get('location', 0)))
                end_idx = wrinkle.get('end_idx', wrinkle.get('end', start_idx + 1))
            else:
                # 尝试作为对象访问属性
                traj_id = getattr(wrinkle, 'traj_id', getattr(wrinkle, 'trajectory_id', -1))
                start_idx = getattr(wrinkle, 'start_idx', getattr(wrinkle, 'start', getattr(wrinkle, 'location', 0)))
                end_idx = getattr(wrinkle, 'end_idx', getattr(wrinkle, 'end', start_idx + 1))

            # 防御性检查：轨迹ID有效性
            if traj_id < 0 or traj_id >= len(trajectories):
                continue

            trajectory = trajectories[traj_id]

            # 防御性检查：索引有效性
            if not trajectory or len(trajectory) == 0:
                continue

            start_idx = max(0, min(start_idx, len(trajectory) - 1))
            end_idx = max(start_idx, min(end_idx, len(trajectory)))

            # 提取褶皱区段
            wrinkle_segment = trajectory[start_idx:end_idx]

            if len(wrinkle_segment) > 0:
                # 转换为笛卡尔坐标
                points = np.array([Visualizer._cyl_to_cart(p.position) for p in wrinkle_segment])

                # 加粗绘制褶皱区段（仅第一个褶皱添加图例标签）
                label = '褶皱区域' if not label_added else ''
                ax.plot(points[:, 0], points[:, 1], points[:, 2],
                       color=color, linewidth=linewidth, alpha=alpha,
                       label=label)
                label_added = label_added or bool(label)

    @staticmethod
    def highlight_wrinkles(
        ax,
        trajectories: List[List[TrajectoryPoint]],
        wrinkles: Union[List[Any], List[Dict[str, Any]]],
        color: str = '#e74c3c',
        linewidth: float = 3.0,
        alpha: float = 0.9
    ):
        """
        在现有3D图上高亮显示褶皱区域（公共接口）

        参数:
            ax: 3D坐标轴
            trajectories: 轨迹列表
            wrinkles: 褶皱数据列表，每个元素需包含:
                     - traj_id/trajectory_id: 轨迹索引
                     - start_idx/start/location: 起始点索引
                     - end_idx/end: 结束点索引（可选，默认start+1）
            color: 高亮颜色（默认红色）
            linewidth: 线宽
            alpha: 透明度

        示例:
            wrinkles = [
                {'traj_id': 0, 'start_idx': 10, 'end_idx': 20},
                {'traj_id': 1, 'start_idx': 5, 'end_idx': 15}
            ]
        """
        Visualizer._draw_wrinkles(ax, trajectories, wrinkles, color, linewidth, alpha)

    @staticmethod
    def plot_from_csv(
        csv_path: str,
        cmap: str = 'tab20',
        legend: bool = True,
        title: str = "AFP铺放轨迹（从CSV）",
        save_path: Optional[str] = None,
        wrinkles: Optional[Union[List[Any], List[Dict[str, Any]]]] = None
    ):
        """
        从CSV文件读取并可视化轨迹

        参数:
            csv_path: CSV文件路径
            cmap: colormap名称
            legend: 是否显示图例
            title: 图标题
            save_path: 保存路径(可选)
            wrinkles: 褶皱数据(可选)

        CSV格式要求:
            列: trajectory_id, point_id, r, theta, z, arc_length, laying_angle, gaussian_curvature
        """
        # 读取CSV文件
        trajectories_dict = {}

        try:
            with open(csv_path, 'r', encoding='utf-8') as f:
                reader = csv.DictReader(f)

                for row in reader:
                    try:
                        traj_id = int(row['trajectory_id'])
                        point = Visualizer._from_csv_row(row)

                        if traj_id not in trajectories_dict:
                            trajectories_dict[traj_id] = []

                        trajectories_dict[traj_id].append(point)

                    except (KeyError, ValueError) as e:
                        # 跳过格式错误的行
                        continue

        except FileNotFoundError:
            print(f"错误：找不到文件 {csv_path}")
            return None
        except Exception as e:
            print(f"错误：读取CSV文件失败 - {e}")
            return None

        # 转换为列表格式
        if not trajectories_dict:
            print("警告：CSV文件中没有有效的轨迹数据")
            return None

        trajectories = [trajectories_dict[i] for i in sorted(trajectories_dict.keys())]

        # 调用彩色绘制方法
        return Visualizer.plot_trajectories_colored(
            trajectories=trajectories,
            cmap=cmap,
            legend=legend,
            title=title,
            save_path=save_path,
            wrinkles=wrinkles
        )

    @staticmethod
    def _from_csv_row(row: Dict[str, str]) -> TrajectoryPoint:
        """
        从CSV行数据构造TrajectoryPoint

        参数:
            row: CSV行字典

        返回:
            TrajectoryPoint对象
        """
        # 提取位置信息
        r = float(row.get('r', 0.0))
        theta = float(row.get('theta', 0.0))
        z = float(row.get('z', 0.0))
        position = np.array([r, theta, z])

        # 提取其他属性
        arc_length = float(row.get('arc_length', 0.0))
        laying_angle = float(row.get('laying_angle', 0.0))
        gaussian_curvature = float(row.get('gaussian_curvature', 0.0))

        # 可选属性（可能不存在）
        curvature_derivative = float(row.get('curvature_derivative', 0.0))

        # 法向量和切向量（如果CSV中没有，使用零向量）
        normal = np.zeros(3)
        tangent = np.zeros(3)

        return TrajectoryPoint(
            position=position,
            arc_length=arc_length,
            laying_angle=laying_angle,
            gaussian_curvature=gaussian_curvature,
            curvature_derivative=curvature_derivative,
            normal=normal,
            tangent=tangent
        )
