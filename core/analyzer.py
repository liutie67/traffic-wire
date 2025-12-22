import ezdxf
from ezdxf import bbox
from ezdxf.math import Vec2, is_point_in_polygon_2d
from typing import List
import math
import numpy as np

from core.data_structure import EntityNode


def is_point_in_polygon_2d_mydef(point, polygon):
    """
    判断点是否在多边形内（射线法）。
    :param point: 待判断的点，格式 (x, y) 或 Vec2
    :param polygon: 多边形顶点列表，格式 [(x1,y1), (x2,y2), ...]
    :return: True (在内部), False (在外部)
    """
    # 确保输入转为浮点数，兼容 Vec2 对象或元组
    x, y = point[0], point[1]

    inside = False
    n = len(polygon)
    j = n - 1

    for i in range(n):
        xi, yi = polygon[i][0], polygon[i][1]
        xj, yj = polygon[j][0], polygon[j][1]

        # 核心逻辑：从点向右发射一条射线，计算与多边形边的交点数量
        # 1. (yi > y) != (yj > y): 边的两个端点一个在射线上面，一个在下面（保证穿过）
        # 2. x < ... : 交点的 x 坐标必须在点的右侧
        if ((yi > y) != (yj > y)) and \
                (x < (xj - xi) * (y - yi) / (yj - yi + 1e-9) + xi):  # 1e-9 防止除以零
            inside = not inside

        j = i

    return inside

# ==========================================
# 2. 分析器模块 (Analyzer)
# ==========================================
class DXFAnalyzer:
    """
    负责读取 DXF 文件并提取特定对象的信息。
    """

    def __init__(self, doc: ezdxf.document.Drawing):
        """
        初始化分析器。

        Parameters
        ----------
        doc : ezdxf.document.Drawing
            已加载的 DXF 文档对象。
        """
        self.doc = doc
        self.msp = doc.modelspace()
        wallExtractor = TunnelWallExtractor(self.doc, layer_name='隧道')
        walls = wallExtractor.extract_inner_walls()
        self.y_middle_bottom = walls[0]
        self.y_middle_top = walls[1]
        # print(self.y_middle_top, self.y_middle_bottom)

    def find_blocks_by_name(self, name: str, type='undef') -> List[EntityNode]:
        """
        查找所有指定名称的块参照，并转换为 EntityNode。

        Parameters
        ----------
        name : str
            目标块的名称。

        Returns
        -------
        List[EntityNode]
            找到的节点列表。
            :param type:
        """
        nodes = []
        # 使用 query 快速查找
        block_refs = self.msp.query(f'INSERT[name=="{name}"]')

        for insert in block_refs:
            # 计算边界以获取中心点
            bound = bbox.extents([insert])
            if not bound.has_data:
                continue

            min_p, max_p = bound.extmin, bound.extmax
            center = Vec2((min_p.x + max_p.x) / 2, (min_p.y + max_p.y) / 2)
            w = max_p.x - min_p.x
            h = max_p.y - min_p.y

            if self.y_middle_bottom < center.y < self.y_middle_top:
                type = 'inner'
            else:
                type = 'undef'
            nodes.append(EntityNode(
                handle=insert.dxf.handle,
                center=center,
                width=w,
                height=h,
                entity_type='BLOCK',
                label=name,
                type=type,
            ))
        return nodes

    def find_boxed_texts(self, text_content: str, type='undef') -> List[EntityNode]:
        """
        查找内容匹配且被闭合多段线框住的文字。

        Parameters
        ----------
        text_content : str
            要搜索的文字内容（支持部分匹配）。

        Returns
        -------
        List[EntityNode]
            找到的节点列表（坐标为外框的中心）。
            :param type:
        """
        nodes = []

        # 1. 获取所有闭合多段线作为候选框
        polylines = [p for p in self.msp.query('LWPOLYLINE') if p.is_closed]
        poly_data = []
        for p in polylines:
            # 提取顶点用于几何计算
            pts = [Vec2(v[0], v[1]) for v in p.get_points()]
            poly_data.append({'entity': p, 'points': pts})

        # 2. 获取所有候选文字
        texts = self.msp.query('TEXT')
        target_texts = [t for t in texts if text_content in t.dxf.text]

        # 3. 几何匹配: 最小面积匹配法
        for text in target_texts:
            # 获取文字的插入点坐标（Insertion Point），并转换为二维向量 Vec2
            # text.dxf.insert.x 和 .y 是文字在 CAD 中的定位点
            t_pos = Vec2(text.dxf.insert.x, text.dxf.insert.y)

            # 1. 创建一个候选列表，用来存所有“包住了文字”的框
            candidates = []

            for box in poly_data:
                if is_point_in_polygon_2d_mydef(t_pos, box['points']):
                    # 算出这个框的面积（或者简单的 宽x高）
                    # 这里简单用包围盒算面积，精确多边形面积也可以
                    p_xs = [p[0] for p in box['points']]
                    p_ys = [p[1] for p in box['points']]
                    width = max(p_xs) - min(p_xs)
                    height = max(p_ys) - min(p_ys)
                    area = width * height

                    # 将匹配到的框放入候选名单
                    candidates.append({
                        'box_data': box,
                        'area': area,
                        'width': width,
                        'height': height,
                        'center': Vec2((min(p_xs) + max(p_xs)) / 2, (min(p_ys) + max(p_ys)) / 2)
                    })

            # 2. 如果找到了候选框（可能是一个，也可能是多个）
            if candidates:
                # 核心逻辑：按面积从小到大排序，取第一个（最小的）
                # 这样 A3 图框（面积巨大）就会被排在最后
                best_match = min(candidates, key=lambda x: x['area'])

                # 提取最佳匹配的数据
                p_entity = best_match['box_data']['entity']

                # 可选：这里可以加一个“保险丝”
                # 如果最小的框依然巨大（比如面积超过 100000），说明这个文字可能只是漂浮在图纸上，没有被任何小框包围
                # if best_match['area'] > 500000:  # 根据实际图纸单位调整
                #     continue

                if self.y_middle_bottom < best_match['center'].y < self.y_middle_top:
                    type = 'inner'
                else:
                    type = 'undef'
                nodes.append(EntityNode(
                    handle=p_entity.dxf.handle,
                    center=best_match['center'],
                    width=best_match['width'],
                    height=best_match['height'],
                    entity_type='BOXED_TEXT',
                    label=text.dxf.text,
                    type=type,
                ))
        return nodes  # 返回所有匹配成功的节点列表

    def delete_layer_by_name(self, layer_name: str) -> int:
        """
        删除指定名称的图层以及该图层上的所有实体。

        注意：此操作仅删除模型空间(ModelSpace)中该图层的实体。
        如果该图层存在，还会尝试从图层表中移除图层定义。

        Parameters
        ----------
        layer_name : str
            要删除的图层名称。

        Returns
        -------
        int
            被删除的实体数量。
        """
        # 1. 查找模型空间中所有属于该图层的实体
        # ezdxf 的 query 语法：*[layer=="name"] 匹配任意类型实体
        entities = self.msp.query(f'*[layer=="{layer_name}"]')
        count = len(entities)

        # 2. 从模型空间删除实体
        for entity in entities:
            # delete_entity 从布局中移除实体并销毁它
            self.msp.delete_entity(entity)

        # 3. 删除图层定义（如果存在）
        # 只有删除了实体后，删除图层定义才是安全的，否则会产生引用无效图层的实体
        if layer_name in self.doc.layers:
            try:
                self.doc.layers.remove(layer_name)
            except Exception as e:
                print(f"Warning: Failed to remove layer definition '{layer_name}': {e}")

        return count

    def delete_block_refs_by_name(self, block_name: str) -> int:
        """
        删除模型空间中所有指定名称的块参照（Insert）。
        注意：这只删除“引用”（图纸上看到的实例），不删除块定义本身。

        Parameters
        ----------
        block_name : str
            目标块的名称。

        Returns
        -------
        int
            被删除的块参照数量。
        """
        # 1. 查找所有该名称的 INSERT 实体
        block_refs = self.msp.query(f'INSERT[name=="{block_name}"]')
        count = len(block_refs)

        # 2. 逐个删除
        for insert in block_refs:
            self.msp.delete_entity(insert)

        return count


class TunnelWallExtractor:
    def __init__(self, ezdxf_doc, layer_name="隧道"):
        self.doc = ezdxf_doc
        self.msp = self.doc.modelspace()
        self.layer_name = layer_name

    def _is_horizontal(self, start, end, angle_tolerance_deg=20):
        """判断线段是否大致水平"""
        dx = end.x - start.x
        dy = end.y - start.y
        if abs(dx) < 1e-3: return False  # 垂直线
        angle = math.degrees(math.atan(abs(dy / dx)))
        return angle < angle_tolerance_deg

    def _get_segments(self):
        """提取所有合格的线段数据"""
        lines = []
        # 查询图层内的所有直线和多段线
        entities = self.msp.query(f'*[layer=="{self.layer_name}"]')

        for e in entities:
            # 1. 处理 LINE
            if e.dxftype() == 'LINE':
                s, e_pt = e.dxf.start, e.dxf.end
                if self._is_horizontal(s, e_pt):
                    lines.append({'y': (s.y + e_pt.y) / 2, 'len': s.distance(e_pt)})

            # 2. 处理 LWPOLYLINE (炸开成线段)
            elif e.dxftype() == 'LWPOLYLINE':
                points = e.get_points(format='xy')
                for i in range(len(points) - 1):
                    p1 = ezdxf.math.Vec2(points[i])
                    p2 = ezdxf.math.Vec2(points[i + 1])
                    # 忽略凸度(圆弧)，近似为直线处理，或者只取长直线段
                    dist = p1.distance(p2)
                    # 过滤掉极短的线段（可能是倒角或噪声）
                    if dist > 0.5 and self._is_horizontal(p1, p2):
                        lines.append({'y': (p1.y + p2.y) / 2, 'len': dist})
        return lines

    def extract_inner_walls(self, bin_size=1.0):
        """
        提取内侧墙壁 Y 坐标
        :param bin_size: 统计桶的大小（单位：图纸单位），建议设为墙体厚度的一半
        """
        segments = self._get_segments()
        if not segments:
            print("未找到有效线段")
            return None

        # --- 核心算法：加权直方图统计 ---
        # 我们不只统计数量，而是统计"线段总长度"，这样更稳健
        # 停车带虽然也是线，但总长度远小于主隧道壁

        y_values = [s['y'] for s in segments]
        weights = [s['len'] for s in segments]

        # 1. 创建直方图
        min_y, max_y = min(y_values), max(y_values)
        # 生成区间
        bins = np.arange(min_y, max_y + bin_size, bin_size)
        hist, bin_edges = np.histogram(y_values, bins=bins, weights=weights)

        # 2. 找出明显的峰值 (假设有4个主墙面)
        # 简单的阈值过滤，或者取 Top 4
        # 这里我们使用一个简单的峰值合并逻辑

        peaks = []
        # 设定一个阈值，比如最大峰值的 20%
        threshold = np.max(hist) * 0.2

        for i in range(len(hist)):
            if hist[i] > threshold:
                center_y = (bin_edges[i] + bin_edges[i + 1]) / 2
                peaks.append({'y': center_y, 'weight': hist[i]})

        # 3. 合并相邻的峰值 (解决一条粗线跨两个bin的问题)
        merged_peaks = []
        sorted_peaks = sorted(peaks, key=lambda x: x['y'])

        if not sorted_peaks:
            return None

        current_group = [sorted_peaks[0]]

        # 聚类距离：如果两个峰值相距很近（例如小于 2.0），认为是同一面墙
        cluster_tol = 2.0

        for i in range(1, len(sorted_peaks)):
            if sorted_peaks[i]['y'] - current_group[-1]['y'] < cluster_tol:
                current_group.append(sorted_peaks[i])
            else:
                # 结算上一组，取加权平均 Y
                total_w = sum(p['weight'] for p in current_group)
                avg_y = sum(p['y'] * p['weight'] for p in current_group) / total_w
                merged_peaks.append(avg_y)
                current_group = [sorted_peaks[i]]

        # 结算最后一组
        total_w = sum(p['weight'] for p in current_group)
        avg_y = sum(p['y'] * p['weight'] for p in current_group) / total_w
        merged_peaks.append(avg_y)

        print(f"检测到的主要 Y 轴线层级: {merged_peaks}")

        # 4. 语义选择：取中间两个
        if len(merged_peaks) >= 4:
            # 排序
            merged_peaks.sort()
            # 假设结构是 [左外, 左内, 右内, 右外]
            # 取中间两个
            inner_walls = [merged_peaks[1], merged_peaks[2]]
            return inner_walls
        elif len(merged_peaks) == 2:
            # 可能只画了两个单线洞，或者只识别出了内侧
            return merged_peaks
        else:
            print("警告：未能清晰识别出 4 条主线，请检查 bin_size 或图纸清理情况")
            return merged_peaks


