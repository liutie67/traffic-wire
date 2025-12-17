from ezdxf.math import Vec2
from typing import List, Dict

from core.data_structure import EntityNode, ConnectionPath


# ==========================================
# 3. 路由引擎模块 (Router) - 核心算法
# ==========================================

class RouteEngine:
    """
    负责计算连线路径、处理交叉回避逻辑。
    """

    def __init__(self, jump_radius: float = 15.0):
        """
        Parameters
        ----------
        jump_radius : float
            交叉时半圆弧的半径。
        """
        self.jump_radius = jump_radius
        self.paths: List[ConnectionPath] = []

    def connect_nearest(self, sources: List[EntityNode], targets: List[EntityNode],
                        color: int, label: str):
        """
        将每个源节点连接到最近的目标节点（曼哈顿距离）。

        Parameters
        ----------
        sources : List[EntityNode]
            需要连线的源对象列表。
        targets : List[EntityNode]
            目标对象列表（如主机、中心设备）。
        color : int
            线条颜色 (ACI)。
        label : str
            线条类型标注。
        """
        if not targets:
            print("Warning: No targets provided for connection.")
            return

        for src in sources:
            # 1. 寻找最近目标 (使用曼哈顿距离)
            nearest_target = min(targets, key=lambda t:
            abs(t.center.x - src.center.x) + abs(t.center.y - src.center.y)
                                 )

            # 2. 生成曼哈顿路径点 (简单的 L 型走线)
            # 策略：先水平走，再垂直走；或者先垂直再水平。
            # 为了减少重叠，可以根据坐标相对位置简单的随机化或固定策略。
            # 这里采用：源 -> X对齐 -> 目标

            # 为了避免线直接穿过对象的中心，我们应该从对象的边缘出发
            # (这里为了简化代码，暂时从中心出发，实际项目需计算边缘锚点)
            p1 = src.center
            p2 = nearest_target.center

            # 生成拐点 (Corner)
            corner = Vec2(p2.x, p1.y)  # 先横着走，再竖着走

            points = [p1, corner, p2]

            path = ConnectionPath(
                start_node=src,
                end_node=nearest_target,
                points=points,
                color=color,
                line_type_name=label
            )
            self.paths.append(path)

    def _detect_intersections(self) -> Dict[int, List[float]]:
        """
        检测所有竖线段与横线段的交叉点。
        策略：在这个简易版本中，假设【竖线】负责跳跃（画圆弧）。

        Returns
        -------
        Dict[int, List[float]]
            Key: 路径的索引 (path_index)
            Value: 该路径上竖线段需要跳跃的 Y 坐标列表
        """
        # 简化模型：
        # path.points 通常是 [p1, corner, p2] (即两段线) 或者直接直线
        # 我们遍历所有路径，把它们拆解为 H-Segment (横) 和 V-Segment (竖)

        h_segments = []  # (y, x_min, x_max, path_idx)
        v_segments = []  # (x, y_min, y_max, path_idx)

        for i, path in enumerate(self.paths):
            pts = path.points
            for j in range(len(pts) - 1):
                start, end = pts[j], pts[j + 1]
                if abs(start.y - end.y) < 1e-4:  # Horizontal
                    h_segments.append((
                        start.y,
                        min(start.x, end.x),
                        max(start.x, end.x),
                        i
                    ))
                elif abs(start.x - end.x) < 1e-4:  # Vertical
                    v_segments.append((
                        start.x,
                        min(start.y, end.y),
                        max(start.y, end.y),
                        i
                    ))

        # 碰撞检测
        # jumps[path_index] = [y_coord1, y_coord2, ...]
        jumps = {}

        for v_x, v_min, v_max, v_idx in v_segments:
            for h_y, h_min, h_max, h_idx in h_segments:
                # 如果是同一条路径的相邻段，忽略（拐角处不算交叉）
                if v_idx == h_idx:
                    continue

                # 判断是否交叉
                # 竖线 X 在横线 X 范围内，且横线 Y 在竖线 Y 范围内
                if (h_min < v_x < h_max) and (v_min < h_y < v_max):
                    if v_idx not in jumps:
                        jumps[v_idx] = []
                    jumps[v_idx].append(h_y)

        # 对每个竖线的跳跃点按 Y 排序，防止乱序画线
        for idx in jumps:
            jumps[idx].sort()

        return jumps
