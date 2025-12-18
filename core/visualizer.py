import ezdxf

from core.router import RouteEngine

# ==========================================
# 4. 绘图器模块 (Visualizer)
# ==========================================

class DXFVisualizer:
    """
    负责将规划好的路径绘制到 DXF 模型空间中。
    """

    def __init__(self, doc: ezdxf.document.Drawing, router: RouteEngine):
        """
        Parameters
        ----------
        doc : ezdxf.document.Drawing
            DXF 文档对象。
        router : RouteEngine
            包含路径数据的路由引擎。
        """
        self.doc = doc
        self.msp = doc.modelspace()
        self.router = router

        # 确保标注字体样式存在
        if 'DimStyle' not in doc.styles:
            # doc.styles.new('DimStyle', dxfattribs={'font': '仿宋_GB2312.ttf'})
            doc.styles.new('DimStyle', dxfattribs={
                # 'font': '宋体.ttf',
                'font': '仿宋_GB2312.ttf',
                'width': 0.7
            })

    def draw_all(self):
        """
        执行绘制操作：画线、画跳线弧、画标注。
        """
        # 1. 获取所有需要跳跃的信息
        jumps_map = self.router._detect_intersections()

        for i, path in enumerate(self.router.paths):
            points = path.points

            # 构建 LWPOLYLINE 的顶点数据
            # 格式: (x, y, start_width, end_width, bulge)
            # bulge != 0 表示下一段是弧线
            poly_points = []

            for j in range(len(points) - 1):
                start = points[j]
                end = points[j + 1]

                # 检查这一段是否是竖线，且是否有跳跃
                is_vertical = abs(start.x - end.x) < 1e-4
                path_jumps = jumps_map.get(i, []) if is_vertical else []

                # 过滤出位于当前线段范围内的跳跃点
                if is_vertical and path_jumps:
                    y_min, y_max = min(start.y, end.y), max(start.y, end.y)
                    valid_jumps = [jy for jy in path_jumps if y_min < jy < y_max]

                    # 如果有跳跃点，我们需要打断直线
                    if valid_jumps:
                        # 确保跳跃点顺序与画线方向一致
                        if start.y > end.y:
                            valid_jumps.sort(reverse=True)
                        else:
                            valid_jumps.sort()

                        current_y = start.y
                        r = self.router.jump_radius

                        # 起点
                        poly_points.append((start.x, start.y, 0, 0, 0))

                        for jy in valid_jumps:
                            # 走到跳跃点前沿
                            # 注意方向：如果是向下画(start.y > end.y)，前沿是 jy + r
                            if start.y > end.y:
                                before_jump = jy + r
                                after_jump = jy - r
                                bulge = 1.0  # 凸起方向需根据实际调整，这里设1为半圆
                            else:
                                before_jump = jy - r
                                after_jump = jy + r
                                bulge = -1.0

                                # 添加直线段到起跳点
                            poly_points.append((start.x, before_jump, 0, 0, bulge))
                            # 添加落地后的点 (上一行设置了bulge，所以这两点间会画弧)
                            poly_points.append((start.x, after_jump, 0, 0, 0))

                        # 添加终点
                        poly_points.append((end.x, end.y, 0, 0, 0))

                    else:
                        # 是竖线但没相交，直接画
                        if j == 0: poly_points.append((start.x, start.y, 0, 0, 0))
                        poly_points.append((end.x, end.y, 0, 0, 0))
                else:
                    # 横线或无跳跃竖线
                    if j == 0: poly_points.append((start.x, start.y, 0, 0, 0))
                    poly_points.append((end.x, end.y, 0, 0, 0))

            # 绘制多段线
            self.msp.add_lwpolyline(
                poly_points,
                dxfattribs={'color': path.color}
            )

            # 2. 添加文字标注 (类型 + 长度)
            # 计算总长度
            total_len = 0
            for k in range(len(points) - 1):
                total_len += points[k].distance(points[k + 1])

            mid_idx = len(points) // 2
            mid_point = points[mid_idx]  # 简单取中间拐点附近标注
            if len(points) >= 2:
                mid_point = points[0].lerp(points[1], 0.5)  # 取第一段中间

            label_text = f"{path.line_type_name}: {total_len:.0f}mm"
            self.msp.add_text(
                label_text,
                dxfattribs={
                    'height': 2,
                    'color': path.color,
                    'style': 'DimStyle',
                    'width': 0.75
                }
            ).set_placement((mid_point.x + 10, mid_point.y + 10))