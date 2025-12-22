from collections import defaultdict

from ezdxf.enums import TextEntityAlignment
from ezdxf.math import Vec2
from typing import List, Dict, Tuple

from core.data_structure import EntityNode, ConnectionPath

def segments_intersect(p1: Vec2, p2: Vec2, p3: Vec2, p4: Vec2) -> bool:
    """
    判断线段 p1-p2 和 p3-p4 是否相交 (排除端点重合的情况)
    使用向量叉积法 (Cross Product)
    """
    def ccw(A, B, C):
        # 判定三点方向: (C.y-A.y) * (B.x-A.x) > (B.y-A.y) * (C.x-A.x)
        return (C.y - A.y) * (B.x - A.x) > (B.y - A.y) * (C.x - A.x)

    # 如果两条线段在矩形区域都不重叠，直接排除 (快速过滤)
    if max(p1.x, p2.x) < min(p3.x, p4.x) or \
       min(p1.x, p2.x) > max(p3.x, p4.x) or \
       max(p1.y, p2.y) < min(p3.y, p4.y) or \
       min(p1.y, p2.y) > max(p3.y, p4.y):
        return False

    # 核心判断
    return ccw(p1, p3, p4) != ccw(p2, p3, p4) and ccw(p1, p2, p3) != ccw(p1, p2, p4)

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
            if self.target.type == '车通':
                if abs(dx) < abs(dy):
                    return Direction.TOP if dy > 0 else Direction.BOTTOM
                else:
                    return Direction.LEFT if dx < 0 else Direction.RIGHT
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
        self.const_width = 0.15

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
                if ((src.center.y - self.y_nocross) * (t.center.y - self.y_nocross) >= 0) or (t.type == '车通') or (t.label == '交换机')  # not elegant condition.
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

    def execute_routing(self):
        # --- 步骤 2 & 3: 排序与分配端口，并生成路径 ---
        self._generate_distributed_paths(self.groups)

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
                    self.paths.append(type('PathStruct', (object,), {
                        'points': points,
                        'color': req.color,
                        'line_type_name': req.label,
                        'source': req.source,
                    }))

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

        # return jumps
        return {}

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

            # 定义一个计算曼哈顿距离的辅助 lambda
            # r.target 通常是这组请求共同的目标
            dist_key = lambda r: abs(r.source.center.x - r.target.center.x) + \
                                 abs(r.source.center.y - r.target.center.y)

            # --- 下方组 (Low Y) ---
            # 逻辑：距离 Target 越近 (Distance 越小)，排在越前面
            # 排序：按距离从小到大 (Ascending: Small -> Large)
            # 效果：最靠近目标的源，连到端口序列的最开始（通常是靠近底部边缘的位置）
            group_low_y.sort(key=dist_key, reverse=False)

            # --- 上方组 (High Y) ---
            # 逻辑：距离 Target 越近 (Distance 越小)，排在越后面
            # 排序：按距离从大到小 (Descending: Large -> Small)
            # 效果：距离远的排前面，距离近的(最小的)排在 List 的末尾
            # 这样衔接时：[下方近...下方远] + [上方远...上方近]
            # 形成了 "中间疏、两头密" 或者 "两头包抄中间" 的结构
            group_high_y.sort(key=dist_key, reverse=True)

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
                dxfattribs={'color': path.color, 'const_width': self.const_width},
            )

            # --- 2. 添加文字标注 (保持不变) ---
            # --- 修改后：调用单独的标注函数 ---
            self._add_annotation(path, points, path_index=i)

    def _add_annotation_legacy(self, path, points: List[Vec2]):
        """
        绘制引线标注 (斜线切断样式) - 智能方向版：
        根据连线走向自动判断引线是向左还是向右引出，避免遮挡。
        """
        if not points or len(points) < 2:
            return

        # --- 新增逻辑：判断连线整体走向 ---
        # 如果终点在起点的右侧 (x变大)，说明是往右走，引线改为向左引出 (-1)
        # 如果终点在起点的左侧 (x变小)，说明是往左走，引线保持向右引出 (1)
        is_flowing_right = points[-1].x > points[0].x
        dir_sign = -1 if is_flowing_right else 1

        # 1. 计算文字内容
        total_len = sum(points[k].distance(points[k + 1]) for k in range(len(points) - 1))
        text_content = f"{path.line_type_name}  {total_len+30:.1f}米"

        # 2. 确定锚点 (P_anchor): 比较前两段，选较长一段的中点
        # 先默认取第一段中点
        p_anchor = points[0].lerp(points[1], 0.5)

        # 如果存在第二段 (即至少有3个点)，比较长度
        if len(points) > 2:
            len_1 = points[0].distance(points[1])
            len_2 = points[1].distance(points[2])

            # 如果第二段比第一段长，改用第二段中点
            if len_2 > len_1:
                p_anchor = points[1].lerp(points[2], 0.5)

        # 3. 定义几何参数 (单位: mm)
        tick_size = 0.75
        leader_len = 3
        text_height = 2.0
        text_width_approx = len(text_content) * text_height * 0.8
        shelf_len = text_width_approx * 0.7

        # 4. 计算关键坐标点

        # A. 短斜线 (Tick): 保持不变 (左上到右下)
        tick_vec = Vec2(tick_size*dir_sign, -tick_size)
        p_tick_start = p_anchor - tick_vec
        p_tick_end = p_anchor + tick_vec

        # B. 引出线 (Leader): 根据 dir_sign 翻转 X 轴方向
        # 原来是 (3, 3)，现在可能是 (-3, 3)
        leader_vec = Vec2(leader_len * dir_sign, leader_len)
        p_elbow = p_anchor + leader_vec  # 拐点

        # C. 托盘线 (Shelf): 根据 dir_sign 翻转延伸方向
        # 原来是向右延伸，现在可能向左延伸
        p_shelf_end = p_elbow + Vec2(shelf_len * dir_sign, 0)

        # 5. 绘制图形

        # 第一步：画短斜线
        self.msp.add_lwpolyline(
            [p_tick_start, p_tick_end],
            dxfattribs={'color': path.color, 'const_width': self.const_width},
        )

        # 第二步：画引出线和托盘线
        self.msp.add_lwpolyline(
            [p_anchor, p_elbow, p_shelf_end],
            dxfattribs={'color': path.color, 'const_width': self.const_width},
        )

        # 6. 绘制文字 (关键修改：对齐方式)
        text_pos = p_elbow + Vec2(0, 0.5)  # 稍微向上偏移

        # 如果引线向右 (dir=1)，文字起点在拐点，设为左对齐 (BOTTOM_LEFT)
        # 如果引线向左 (dir=-1)，文字终点在拐点，设为右对齐 (BOTTOM_RIGHT)
        align_mode = TextEntityAlignment.BOTTOM_RIGHT if is_flowing_right else TextEntityAlignment.BOTTOM_LEFT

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
            align=align_mode
        )

    def _add_annotation(self, path, points: List[Vec2], path_index: int = -1):
        """
        绘制引线标注 (全向智能避让版)：
        1. 遍历每一段连线的中点作为潜在锚点。
        2. 在每个锚点处，尝试 4 种引出方向 (右上, 左上, 右下, 左下)。
        3. 文字始终保持水平并在托盘线上方。
        4. 碰撞检测通过后立即停止尝试。
        5. 兜底策略：如果全部碰撞，强制使用第一段的默认方向。
        """
        if not points or len(points) < 2:
            return

        # --- 0. 预计算通用参数 ---

        # 判断连线整体走向 (用于设置尝试的优先级)
        # 如果整体向右流 (is_flowing_right)，我们优先尝试向左引出 (-1)
        is_flowing_right = points[-1].x > points[0].x
        preferred_x_sign = -1 if is_flowing_right else 1

        # 定义4个尝试方向 [(x_sign, y_sign), ...]
        # 优先级排序：先尝试 preferred_x 方向 (上下都试)，再尝试反方向
        # 这样能保证视觉上最"顺手"的方向最先被选中
        directions_to_try = [
            (preferred_x_sign, 1),  # 首选X方向，向上
            (preferred_x_sign, -1),  # 首选X方向，向下
            (-preferred_x_sign, 1),  # 反X方向，向上
            (-preferred_x_sign, -1)  # 反X方向，向下
        ]

        # 计算文字内容
        total_len = sum(points[k].distance(points[k + 1]) for k in range(len(points) - 1)) + 30
        if path.source.label == '交换机':
            total_len = 5
        text_content = f"{path.line_type_name}  {total_len:.1f}米"

        # 定义几何尺寸 (单位: mm)
        tick_size = 0.75
        leader_len = 3
        text_height = 2.0
        text_width_approx = len(text_content) * text_height * 0.8
        shelf_len = text_width_approx * 0.7

        # --- 1. 定义几何生成函数 ---
        def generate_geometry(anchor_pos: Vec2, dir_x: int, dir_y: int):
            """
            根据锚点和XY方向生成几何体
            dir_x: 1 (右) or -1 (左)
            dir_y: 1 (上) or -1 (下)
            """

            # A. 短斜线 (Tick)
            # 始终保持相对垂直的切断感，根据 dir_x 翻转
            tick_vec = Vec2(tick_size * dir_x, -tick_size * dir_y)
            p_t_start = anchor_pos - tick_vec
            p_t_end = anchor_pos + tick_vec

            # B. 引出线 (Leader)
            # 根据 dir_x 和 dir_y 双向翻转
            leader_vec = Vec2(leader_len * dir_x, leader_len * dir_y)
            p_elb = anchor_pos + leader_vec

            # C. 托盘线 (Shelf)
            # 始终水平，方向跟随 dir_x
            p_s_end = p_elb + Vec2(shelf_len * dir_x, 0)

            # D. 生成碰撞检测包围盒
            # 标注本身的线段
            anno_segments = [
                (p_t_start, p_t_end),
                (anchor_pos, p_elb),
                (p_elb, p_s_end)
            ]

            # 文字包围盒
            # 规则：文字始终在托盘线上方 (y + t_h)
            t_h = 3.5
            # 矩形: p_elb -> p_s_end -> p_top_right -> p_top_left
            p_top_left = p_elb + Vec2(0, t_h)
            p_top_right = p_s_end + Vec2(0, t_h)

            # 注意：如果 shelf 向左画，p_s_end x坐标比 p_elb 小，但作为包围盒点集没问题
            text_box = [p_elb, p_s_end, p_top_right, p_top_left]

            return {
                'p_tick_start': p_t_start, 'p_tick_end': p_t_end,
                'p_anchor': anchor_pos,
                'p_elbow': p_elb, 'p_shelf_end': p_s_end,
                'dir_x': dir_x,  # 记录最终采用的X方向用于文字对齐
                'segments': anno_segments,
                'text_box': text_box
            }

        # --- 2. 双重循环寻找最佳位置 ---

        best_geometry = None
        found_valid = False

        # 外层循环：遍历连线的每一段 (寻找锚点)
        for i in range(len(points) - 1):
            if found_valid: break

            # --- [新增] 长度过滤逻辑 ---
            # 计算当前段长度
            seg_len = points[i].distance(points[i + 1])

            # 获取源设备的尺寸 (需要确保 path 对象里绑定了 source)
            # 如果 path 没有 source 属性，为了防止报错，默认不跳过
            if hasattr(path, 'source') and path.source:
                src_w = path.source.width
                src_h = path.source.height

                # 条件：小于任意一个 (Width 或 Height) 都直接跳过
                if seg_len < src_w or seg_len < src_h:
                    # print(f"Segment {i} too short ({seg_len:.1f}), skipping.")
                    continue
            # ---------------------------

            current_anchor = points[i].lerp(points[i + 1], 0.5)

            # 内层循环：遍历 4 个方向
            for dx, dy in directions_to_try:
                candidate = generate_geometry(current_anchor, dx, dy)

                # 碰撞检测
                if not self._is_annotation_colliding(candidate['segments'], candidate['text_box'], path_index):
                    best_geometry = candidate
                    found_valid = True
                    # print(f"Path {path_index}: Annotation placed at segment {i}, dir({dx},{dy})")
                    break

                    # --- 3. 兜底策略 ---
        # 如果遍历了所有线段的所有方向都碰撞，强制使用 第一段 + 首选方向
        if best_geometry is None:
            # print(f"Path {path_index}: Force placing at segment 0 (All collided)")
            first_anchor = points[0].lerp(points[1], 0.5)
            best_geometry = generate_geometry(first_anchor, directions_to_try[0][0], directions_to_try[0][1])

        # --- 4. 绘制图形 ---

        p_tick_start = best_geometry['p_tick_start']
        p_tick_end = best_geometry['p_tick_end']
        p_anchor = best_geometry['p_anchor']
        p_elbow = best_geometry['p_elbow']
        p_shelf_end = best_geometry['p_shelf_end']
        final_dir_x = best_geometry['dir_x']

        # 画短斜线
        self.msp.add_lwpolyline(
            [p_tick_start, p_tick_end],
            dxfattribs={'color': path.color, 'const_width': self.const_width},
        )

        # 画引出线和托盘线
        self.msp.add_lwpolyline(
            [p_anchor, p_elbow, p_shelf_end],
            dxfattribs={'color': path.color, 'const_width': self.const_width},
        )

        # 画文字
        # 位置：始终位于拐点上方一点
        text_pos = p_elbow + Vec2(0, 0.5)

        # 对齐：如果引线向右(dir_x=1)，文字左对齐；向左(dir_x=-1)，文字右对齐
        align_mode = TextEntityAlignment.BOTTOM_LEFT if final_dir_x == 1 else TextEntityAlignment.BOTTOM_RIGHT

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
            align=align_mode
        )

    def _is_annotation_colliding(self, anno_segments: List[Tuple[Vec2, Vec2]],
                                 text_box: List[Vec2],
                                 current_path_index: int) -> bool:
        """
        检测标注几何体是否与现有的其他路径冲突

        Parameters:
        - anno_segments: 标注本身的线段列表 [(start, end), ...]
        - text_box: 文字包围盒的4个角点 [bl, br, tr, tl]
        - current_path_index: 当前正在标注的路径索引 (用于排除自身)
        """

        # 将文字包围盒转换为4条线段
        text_segments = []
        for i in range(len(text_box)):
            text_segments.append((text_box[i], text_box[(i + 1) % 4]))

        all_check_segments = anno_segments + text_segments

        # 遍历所有已存在的路径
        for idx, path_obj in enumerate(self.paths):
            # 1. 排除自己 (因为 Tick 必然会穿过自己，不能算碰撞)
            if idx == current_path_index:
                continue

            # 2. 遍历该路径的所有线段
            # 优化：实际项目中应先判断 Path 的 BoundingBox 是否与标注重叠，这里简化直接暴力查
            path_points = path_obj.points
            for i in range(len(path_points) - 1):
                p_start = path_points[i]
                p_end = path_points[i + 1]

                # 3. 检查是否与标注的任意部分相交
                for seg_start, seg_end in all_check_segments:
                    if segments_intersect(seg_start, seg_end, p_start, p_end):
                        # 发现碰撞！
                        # print(f"Collision detected between Annotation and Path #{idx}")
                        return True

        return False
