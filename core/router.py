import math
from collections import defaultdict

from ezdxf.enums import TextEntityAlignment
from ezdxf.math import Vec2
from typing import List, Dict

from core.data_structure import EntityNode, ConnectionPath


# --- 数据结构辅助 ---
class Direction:
    TOP = 'top'
    BOTTOM = 'bottom'
    LEFT = 'left'
    RIGHT = 'right'

class ConnectionRequest:
    """暂时存储连线请求的数据结构"""
    def __init__(self, source: 'EntityNode', target: 'EntityNode', color: int, label: str):
        self.source = source
        self.target = target
        self.color = color
        self.label = label
        # 预计算方向
        self.direction = self._calculate_direction()

    def _calculate_direction(self) -> str:
        """判断源节点在目标节点的哪个方位，即要连接在target的哪个方向"""
        dx = self.source.center.x - self.target.center.x
        dy = self.source.center.y - self.target.center.y
        # 简单的四象限判断：如果不重叠，看哪个轴距离更远
        if self.source.center.y - self.source.height/2 < self.target.center.y < self.source.center.y + self.source.height/2:
            return Direction.RIGHT if dx > 0 else Direction.LEFT
        else:
            return Direction.TOP if dy > 0 else Direction.BOTTOM





# ==========================================
# 3. 路由引擎模块 (Router) - 核心算法
# ==========================================

class RouteEngine:
    """
    负责计算连线路径、处理交叉回避逻辑。
    """
    def __init__(self, msp, jump_radius=2.5):
        """
        Parameters
        ----------
        jump_radius : float
            交叉时半圆弧的半径。
        """
        self.msp = msp
        self.jump_radius = jump_radius
        self.paths = []  # 存储最终计算好可以直接画的路径对象
        self._intersections = {}  # 缓存交点信息
        self.groups = defaultdict(lambda: defaultdict(list))
        self.y_nocross = 10385
        self.cell_size = 0.5

    def add_routing_task(self, sources: List['EntityNode'], targets: List['EntityNode'], color: int, label: str):
        """
        [主入口] 执行批量连线任务：包含 分组 -> 排序 -> 分配 -> 路径生成
        """
        if not targets:
            return

        for src in sources:
            # 定义距离计算函数（曼哈顿距离），避免重复写 lambda
            def get_manhattan_dist(t):
                return abs(t.center.x - src.center.x) + abs(t.center.y - src.center.y)

            # --- 核心修改开始 ---

            # 1. 筛选出“同侧”的目标 (不跨越 y_nocross)
            # 逻辑：(src.y - line) * (target.y - line) >= 0 意味着两者都在线上方或都在线下方
            valid_targets = [
                t for t in targets
                if ((src.center.y - self.y_nocross) * (t.center.y - self.y_nocross) >= 0) or (t.type == '车通')
            ]

            # 2. 决定在哪个池子里找最近
            if valid_targets:
                # 优先方案：如果有同侧目标，就在同侧目标里找最近的
                # 即使这个目标比对面的目标远，也会被选中（符合你的要求）
                search_pool = valid_targets
            else:
                # 兜底方案：如果没有同侧目标（全都跨线了），为了保证连通性，
                # 只能在所有目标里找最近的（或者你可以选择 continue 跳过不连）
                search_pool = targets
                # print(f"Warning: Source {src.label} has to cross the line.")

            # 3. 执行查找
            nearest_target = min(search_pool, key=get_manhattan_dist)

            # --- 核心修改结束 ---

            # 1.2 创建请求对象
            request = ConnectionRequest(src, nearest_target, color, label)

            # 1.3 放入对应分组
            self.groups[nearest_target.handle][request.direction].append(request)

    def execute_routing(self, router_type='grid'):
        # --- 步骤 2 & 3: 排序与分配端口，并生成路径 ---
        if router_type == 'world':
            self._generate_distributed_paths(self.groups)
        elif router_type == 'grid':
            grid_router = GridRouter(cell_size=self.cell_size)
            for target_handle, dir_map in self.groups.items():
                for direction, requests in dir_map.items():
                    for request in requests:
                        x, y = request.source.center
                        width = request.source.width# + 2*self.cell_size
                        height = request.source.height# + 2*self.cell_size
                        grid_router.mark_obstacle(x - width/2, y - height/2, x + width/2 , y + height/2)

            for target_handle, dir_map in self.groups.items():
                for direction, requests in dir_map.items():
                    if not requests: continue
                    target_node = requests[0].target
                    # --- 核心修改：调用新的分治排序逻辑 ---
                    # 这将直接原地修改 requests 的顺序
                    self._sort_group_requests(requests, target_node, direction)
                    print(f"{len(requests)} path to find...")
                    for request in requests:
                        points = grid_router.find_path(request.source.center, request.target.center)
                        self.paths.append(
                            type(
                                'PathStruct',
                                (object,), {
                                    'points': points,
                                    'color': request.color,
                                    'line_type_name': request.label
                                }
                            )
                        )


    def _generate_distributed_paths(self, groups):
        """
        处理分组数据，计算均匀分布的端口，生成最终路径
        """
        for target_handle, dir_map in groups.items():
            # 这里我们需要获取 target 实体本身的宽高等信息
            # 假设我们可以通过 request.target 获取到（因为同一个组 target 相同）

            for direction, requests in dir_map.items():
                if not requests: continue

                target_node = requests[0].target

                # --- 核心修改：调用新的分治排序逻辑 ---
                # 这将直接原地修改 requests 的顺序
                self._sort_group_requests(requests, target_node, direction)

                # --- 分配 (Distribution) ---
                # 计算目标边上的等分点
                count = len(requests)
                port_points = self._calculate_port_points(target_node, direction, count)

                # --- 生成路径 (Path Generation) ---
                for req, end_point in zip(requests, port_points):
                    # 构建 L 型路径： 源中心 -> 拐点 -> 目标边缘分配点

                    p1 = req.source.center
                    p2 = end_point  # 这是计算出来的位于目标边缘的点

                    # 计算拐点
                    # 逻辑：保持 L 型，拐点通常由 源的坐标 和 目标的进线轴 决定
                    if direction in [Direction.TOP, Direction.BOTTOM]:
                        # 侧面进线：先横走到目标X附近，再竖走到目标Y
                        # 这里的 p2.x 是目标边缘，p2.y 是分配的高度
                        corner = Vec2(p2.x, p1.y)
                    else:
                        # 上下进线：先竖走到目标Y附近，再横走到目标X
                        corner = Vec2(p1.x, p2.y)

                    # 路径点序列
                    points = [p1, corner, p2]

                    # 保存路径
                    self.paths.append(
                        type(
                            'PathStruct',
                            (object,), {
                                'points': points,
                                'color': req.color,
                                'line_type_name': req.label
                            }
                        )
                    )

    def _calculate_port_points(self, node: 'EntityNode', direction: str, count: int) -> List[Vec2]:
        """
        算法核心：计算节点边缘上的 N 个均匀分布点
        """
        cx, cy = node.center.x, node.center.y
        w, h = node.width, node.height
        points = []

        # 计算步长：总长 / (数量 + 1)
        # 这样 1 个点就在 1/2 处，2 个点在 1/3 和 2/3 处
        if direction == Direction.LEFT:
            x_fixed = cx - w / 2  # 左边缘 X
            step = h / (count + 1)
            start_y = cy - h / 2
            for i in range(count):
                points.append(Vec2(x_fixed, start_y + step * (i + 1)))

        elif direction == Direction.RIGHT:
            x_fixed = cx + w / 2  # 右边缘 X
            step = h / (count + 1)
            start_y = cy - h / 2
            for i in range(count):
                points.append(Vec2(x_fixed, start_y + step * (i + 1)))

        elif direction == Direction.TOP:
            y_fixed = cy + h / 2  # 上边缘 Y
            step = w / (count + 1)
            start_x = cx - w / 2
            for i in range(count):
                points.append(Vec2(start_x + step * (i + 1), y_fixed))

        elif direction == Direction.BOTTOM:
            y_fixed = cy - h / 2  # 下边缘 Y
            step = w / (count + 1)
            start_x = cx - w / 2
            for i in range(count):
                points.append(Vec2(start_x + step * (i + 1), y_fixed))

        return points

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

    def _sort_group_requests(self, requests: List[ConnectionRequest], target_node: 'EntityNode', direction: str):
        """
        [高精度排序] 象限分治排序策略：
        为了消除交叉，根据源节点相对于目标节点的具体象限位置，
        以及源节点到目标节点的'垂直距离'进行精细排序。

        策略逻辑 (以 Top/Bottom 进线为例):
        1. 以 Target 为中心，将源分为 'Left' 和 'Right' 两组。
        2. Left 组 (Target 左侧): 距离 Target Y 越近(Close)，排在越前面(Index 小)。
        3. Right 组 (Target 右侧): 距离 Target Y 越近(Close)，排在越后面(Index 大)。
        4. 最终合并：[Left_Sorted] + [Right_Sorted]
        """

        tx, ty = target_node.center.x, target_node.center.y

        # ==========================================================
        # 场景 A: 左右进线 (连接到 Target 的 Left 或 Right 边缘)
        # ==========================================================
        if direction in [Direction.LEFT, Direction.RIGHT]:
            # 1. 拆分：以 Target 的 Y 轴为界，分为 "上方组" 和 "下方组"
            # group_low_y: 源在 Target 下方 (y < ty)
            # group_high_y: 源在 Target 上方 (y >= ty)
            group_low_y = [r for r in requests if r.source.center.y < ty]
            group_high_y = [r for r in requests if r.source.center.y >= ty]

            # 2. 排序逻辑：
            # 目标是让线序呈 "U" 型或 "n" 型分布，避免交叉。

            # --- 下方组 (Low Y) ---
            # 逻辑：Y 越接近 Target (越大)，排在越前面 (对应端口的下方边缘)
            # 即：按 Y 从大到小排 (Close -> Far)
            group_low_y.sort(key=lambda r: r.source.center.y, reverse=True)

            # --- 上方组 (High Y) ---
            # 逻辑：Y 越接近 Target (越小)，排在越后面 (对应端口的上方边缘)
            # 即：按 Y 从大到小排 (Close -> Far) -> 实际上这里为了衔接，
            # 我们希望顺序是：[下方最接近] -> [下方远] ... [上方远] -> [上方最接近] ?
            # 按照你的描述："右侧组内(即这里的高值组)...接近的排后面"
            # 所以：按 Y 从小到大排 (Close -> Far)
            # 这样 list 的尾部就是 Y 最小 (最接近 Target) 的元素
            group_high_y.sort(key=lambda r: r.source.center.y, reverse=False)  # 小 -> 大

            # *修正逻辑确认*：
            # 假设端口从下到上排列 (y小 -> y大)：
            # 列表头 -> 端口下部； 列表尾 -> 端口上部。
            # group_low_y (Reverse=True): [Y=40, Y=20]。Y=40(近)排前 -> 占下端口。OK。
            # group_high_y (Reverse=False): [Y=60, Y=80]。Y=80(远)排前，Y=60(近)排后 -> 占上端口。OK。

            # 3. 合并
            requests[:] = group_low_y + group_high_y


        # ==========================================================
        # 场景 B: 上下进线 (连接到 Target 的 Top 或 Bottom 边缘)
        # ==========================================================
        else:
            # 1. 拆分：以 Target 的 X 轴为界，分为 "左侧组" 和 "右侧组"
            # group_left_x: 源在 Target 左侧 (x < tx)
            # group_right_x: 源在 Target 右侧 (x >= tx)
            group_left_x = [r for r in requests if r.source.center.x < tx]
            group_right_x = [r for r in requests if r.source.center.x >= tx]

            # 2. 排序逻辑：
            # 端口通常是从左到右排列 (x小 -> x大)

            # --- 左侧组 (Left X) ---
            # 你的要求：在左侧组内，接近 Target 的 (Close) 排前面。
            # 这里 "接近" 指的是 Y 轴距离吗？还是 X 轴？
            # 通常解决交叉看的是 "非进线轴" 的坐标。
            # 既然是上下进线，我们看 X 轴的分布是自然的，但你说要判断 center.y (垂直距离)。
            # 假设你的逻辑是：
            # 左侧组：Y 距离越小 (越近)，排越前。

            # Key: 距离 Target Y 的绝对距离
            group_left_x.sort(
                key=lambda r: abs(r.source.center.y - ty),
                reverse=False  # 距离小的(近)排前面
            )

            # --- 右侧组 (Right X) ---
            # 你的要求：在右侧组内，接近 Target 的 (Close) 排后面。
            # Key: 距离 Target Y 的绝对距离
            group_right_x.sort(
                key=lambda r: abs(r.source.center.y - ty),
                reverse=True  # 距离大的(远)排前面 -> 距离小的(近)排后面
            )

            # 3. 合并
            requests[:] = group_left_x + group_right_x

    def draw_all(self):
        """
        执行绘制操作：画线、画跳线弧、画标注。
        (基本保留了你原来的逻辑，针对数据结构做了微调)
        """
        # 1. 获取所有需要跳跃的信息
        jumps_map = self._detect_intersections()

        for i, path in enumerate(self.paths):
            points = path.points

            # --- 优化：如果线段太短(重叠)，清理点 ---
            # 有时候 p1 和 corner 重合(直线)，需要去重
            clean_points = [points[0]]
            for p in points[1:]:
                if p.distance(clean_points[-1]) > 1e-4:
                    clean_points.append(p)
            points = clean_points
            if len(points) < 2: continue

            # 构建 LWPOLYLINE 的顶点数据
            poly_points = []

            for j in range(len(points) - 1):
                start = points[j]
                end = points[j + 1]

                # 检查这一段是否是竖线
                is_vertical = abs(start.x - end.x) < 1e-4

                # 获取该段线上的跳跃点
                # 注意：这里假设 jumps_map 返回 {path_index: [y1, y2...]}
                # 实际上你需要更精细的 map，比如 {(path_index, segment_index): [y_coords]}
                # 为了保持你原有逻辑，这里简化处理
                all_path_jumps = jumps_map.get(i, [])

                path_jumps = []
                if is_vertical and all_path_jumps:
                    y_min, y_max = min(start.y, end.y), max(start.y, end.y)
                    path_jumps = [jy for jy in all_path_jumps if y_min < jy < y_max]

                # --- 绘制逻辑 (保留你的跳线算法) ---
                if is_vertical and path_jumps:
                    # 确保跳跃点顺序与画线方向一致
                    path_jumps.sort(reverse=(start.y > end.y))

                    r = self.jump_radius
                    current_start = start.y

                    # 添加该段的起点
                    if j == 0:  # 只有整条线的第一个点才需要显式添加，中间点在上一段结束时已处理
                        poly_points.append((start.x, start.y, 0, 0, 0))
                    elif poly_points:
                        # 如果不是第一段，确保前一段的终点就是这一段的起点，无需重复添加
                        # 但如果上一段有 bulge，可能需要注意衔接
                        pass

                    # 处理中间的跳跃
                    # 注意：poly_points 是连续的，只需 append 后续点
                    # 你的原逻辑略微有些重复 append 起点，这里优化一下流式添加

                    # 临时修正：为了完全兼容你的原逻辑结构，这里重写内部循环
                    # 你的原逻辑在每一段都重新 append 起点，这会导致多义线顶点重叠
                    # 建议：LWPolyline 只要按顺序给点即可

                    last_y = start.y

                    for jy in path_jumps:
                        if start.y > end.y:  # 向下画
                            before = jy + r
                            after = jy - r
                            bulge = 1.0
                        else:  # 向上画
                            before = jy - r
                            after = jy + r
                            bulge = -1.0

                        # 直线走到起跳点
                        poly_points.append((start.x, before, 0, 0, bulge))
                        # 弧线跳到落地后 (bulge作用在上一行加入的点和这一行加入的点之间)
                        poly_points.append((start.x, after, 0, 0, 0))

                    # 最后走到终点
                    poly_points.append((end.x, end.y, 0, 0, 0))

                else:
                    # 普通线段 (横线 或 无跳跃竖线)
                    if j == 0:
                        poly_points.append((start.x, start.y, 0, 0, 0))
                    poly_points.append((end.x, end.y, 0, 0, 0))

            # 绘制多段线实体
            self.msp.add_lwpolyline(
                poly_points,
                dxfattribs={'color': path.color}
            )

            # --- 2. 添加文字标注 (保持不变) ---
            # --- 修改后：调用单独的标注函数 ---
            self._add_annotation(path, points)

    def _add_annotation(self, path, points: List[Vec2]):
        """
        绘制引线标注 (斜线切断样式)：
        1. 短斜线 (Tick): 穿过连线中点，形成切痕。
        2. 引出线 (Leader): 从中点引出到右上方。
        3. 托盘线 (Shelf): 水平托住文字。
        """
        if not points or len(points) < 2:
            return

        # 1. 计算文字内容
        total_len = sum(points[k].distance(points[k + 1]) for k in range(len(points) - 1))
        text_content = f"{path.line_type_name}: {total_len:.0f}mm"

        # 2. 确定锚点 (P_anchor): 连线第一段的中点
        p_anchor = points[0].lerp(points[1], 0.5)

        # 3. 定义几何参数 (单位: mm)
        tick_size = 0.75  # 短斜线的一半长度 (总长约 3mm)
        leader_len = 3  # 引出线长度
        text_height = 2.0
        # 估算横线长度 (文字宽 + 少量余量)
        text_width_approx = len(text_content) * text_height * 0.8
        shelf_len = text_width_approx + 2

        # 4. 计算关键坐标点

        # A. 短斜线 (Tick): 从左上到右下，穿过锚点
        # 修改：将 Y 方向改为负，向量指向右下 (1.5, -1.5)
        tick_vec = Vec2(tick_size, -tick_size)
        # 起点 = 锚点 - 向量 = 锚点 - (正, 负) = 锚点 + (负, 正) -> 左上
        p_tick_start = p_anchor - tick_vec
        # 终点 = 锚点 + 向量 = 锚点 + (正, 负) -> 右下
        p_tick_end = p_anchor + tick_vec

        # B. 引出线 (Leader): 从锚点直接引出到右上方
        # 向量 (6, 6)
        leader_vec = Vec2(leader_len, leader_len)
        p_elbow = p_anchor + leader_vec  # 拐点

        # C. 托盘线 (Shelf): 水平向右
        p_shelf_end = p_elbow + Vec2(shelf_len, 0)

        # 5. 绘制图形

        # 第一步：画短斜线 (Tick) -> 也就是你说的“构成一个叉”的那一笔
        self.msp.add_lwpolyline(
            [p_tick_start, p_tick_end],
            dxfattribs={'color': path.color}
        )

        # 第二步：画引出线和托盘线 (连在一起) -> 从中心引出
        self.msp.add_lwpolyline(
            [p_anchor, p_elbow, p_shelf_end],
            dxfattribs={'color': path.color}
        )

        # 6. 绘制文字
        # 文字放在托盘线上方
        text_pos = p_elbow + Vec2(0, 0.5)  # 稍微向上偏移 0.5mm

        self.msp.add_text(
            text_content,
            dxfattribs={
                'height': text_height,
                'color': path.color,
                'style': 'DimStyle',
                'width': 0.75
            }
        ).set_placement(
            text_pos,
            align=TextEntityAlignment.BOTTOM_LEFT  # 左下角对齐拐点
        )


import heapq

class GridRouter:
    def __init__(self, cell_size=2.5):
        self.cell_size = cell_size
        self.grid = {}  # 记录已占用的格子: (x, y) -> cost
        self.paths = []
        self.path_num = 0

    def world_to_grid(self, x, y):
        return int(round(x / self.cell_size)), int(round(y / self.cell_size))

    def grid_to_world(self, gx, gy):
        return Vec2(gx * self.cell_size, gy * self.cell_size)

    def mark_obstacle(self, min_x, min_y, max_x, max_y):
        """将设备标记为不可通行"""
        g_min_x, g_min_y = self.world_to_grid(min_x, min_y)
        g_max_x, g_max_y = self.world_to_grid(max_x, max_y)
        for x in range(g_min_x, g_max_x + 1):
            for y in range(g_min_y, g_max_y + 1):
                self.grid[(x, y)] = float('100')  # 无穷大代价

    def find_path(self, start_pos, end_pos):
        self.path_num += 1
        print(f"{self.path_num:3d} - Finding path for : ({start_pos.x:.6f},{start_pos.y:.6f}) to ({end_pos.x:.0f},{end_pos.y:.0f})")
        start_node = self.world_to_grid(start_pos.x, start_pos.y)
        end_node = self.world_to_grid(end_pos.x, end_pos.y)

        # 优先队列: (总估价, 当前代价, 当前节点, 路径列表, 上一步方向)
        queue = [(0, 0, start_node, [start_node], None)]
        visited = {}  # 记录到达该点的最小代价

        while queue:
            est_total, current_cost, current, path, last_dir = heapq.heappop(queue)

            if current == end_node:
                # 找到路径，标记占用并返回
                self._mark_path_occupied(path)
                return [self.grid_to_world(n[0], n[1]) for n in path]

            if current in visited and visited[current] <= current_cost:
                continue
            visited[current] = current_cost

            # 探索 4 个方向
            directions = [(0, 1), (0, -1), (1, 0), (-1, 0)]
            finding_steps = 0
            for dx, dy in directions:
                finding_steps += 1
                if finding_steps % 10000 == 0:
                    print("\t Calculating times: {}".format(finding_steps))
                neighbor = (current[0] + dx, current[1] + dy)

                # 基础移动代价
                move_cost = 1

                # 1. 障碍物检查
                grid_cost = self.grid.get(neighbor, 0)
                if grid_cost == float('inf'): continue  # 撞墙了

                # 2. 交叉/重叠代价 (如果该格子已有线，代价极高)
                move_cost += grid_cost

                # 3. 转弯惩罚 (关键！让线变直)
                current_dir = (dx, dy)
                if last_dir is not None and current_dir != last_dir:
                    move_cost += 20  # 拐弯代价

                new_cost = current_cost + move_cost

                # 4. 启发式函数 (曼哈顿距离)
                weight = 5
                heuristic = (abs(end_node[0] - neighbor[0]) + abs(end_node[1] - neighbor[1])) * weight

                heapq.heappush(queue, (new_cost + heuristic, new_cost, neighbor, path + [neighbor], current_dir))

        return None  # 没找到路径

    # 2. 优化后的主函数
    def _mark_path_occupied(self, path, r=0):
        """
        将路径及其周围半径 r 内的点标记为高代价。
        优化版：使用预计算的 Brush，消除循环内的 sqrt 计算。
        """
        base_cost = 50

        # 获取预计算好的代价模板 (dx, dy) -> cost
        brush = self._get_brush(r, base_cost)

        # 1. 记录当前路径对周围产生的【最大】代价
        # 使用 dict.get 略微比 if-else 慢，但在大量数据下，逻辑简单的 if 更快
        current_path_influence = {}

        for cx, cy in path:
            # 直接遍历模板，不需要再算范围和距离
            for (dx, dy), cost in brush.items():
                neighbor = (cx + dx, cy + dy)

                # 核心逻辑：只保留该路径对该点产生的最大影响
                # (防止路径上相邻点对同一点重复叠加)
                if neighbor in current_path_influence:
                    if cost > current_path_influence[neighbor]:
                        current_path_influence[neighbor] = cost
                else:
                    current_path_influence[neighbor] = cost

        # 2. 将计算好的当前路径“力场”应用到全局网格中
        for p, cost in current_path_influence.items():
            if p in self.grid:
                self.grid[p] += cost  # 叠加代价
            else:
                self.grid[p] = cost  # 新增代价

    # 1. 新增一个辅助函数，用于生成或获取缓存的“代价笔刷”
    def _get_brush(self, r, base_cost):
        """
        预计算并缓存：一个点对周围产生的代价偏移量。
        返回格式: { (dx, dy): cost, ... }
        """
        # 如果没有初始化过缓存字典，先初始化
        if not hasattr(self, '_brush_cache'):
            self._brush_cache = {}

        # 如果缓存里已经有这个半径和代价的组合，直接返回（避免重复计算）
        cache_key = (r, base_cost)
        if cache_key in self._brush_cache:
            return self._brush_cache[cache_key]

        # --- 开始计算笔刷 ---
        brush = {}
        for x in range(-r, r + 1):
            for y in range(-r, r + 1):
                # 计算欧几里得距离
                dist = math.sqrt(x ** 2 + y ** 2)

                if dist <= r:
                    # 线性衰减公式
                    decay_factor = 1.0 - (dist / (r + 1))
                    cost = int(base_cost * decay_factor)

                    if cost > 0:
                        brush[(x, y)] = cost

        # 存入缓存
        self._brush_cache[cache_key] = brush
        return brush