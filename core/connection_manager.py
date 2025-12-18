import os
import ezdxf
from ezdxf.math import Vec2

from core.analyzer import DXFAnalyzer
from core.router import RouteEngine
from core.visualizer import DXFVisualizer
from core.data_structure import EntityNode


# ==========================================
# 5. 主控制器 (ConnectionManager)
# ==========================================

class ConnectionManager:
    """
    项目入口类，协调分析、路由和绘制。
    """

    def __init__(self, dxf_path: str):
        if not os.path.exists(dxf_path):
            raise FileNotFoundError(f"File {dxf_path} not found.")

        self.doc = ezdxf.readfile(dxf_path)
        self.analyzer = DXFAnalyzer(self.doc)
        self.router = RouteEngine(jump_radius=30.0)  # 设置跳线弧半径
        self.visualizer = DXFVisualizer(self.doc, self.router)

    def run(self, output_path: str):
        """
        运行主流程
        """
        print("1. 正在分析图纸对象...")

        # === 用户自定义配置区域 (The "Slowly Perfect" part) ===
        # 在这里修改你需要查找的源对象和目标对象

        # 示例 A: 找到所有 PLC
        plcs = self.analyzer.find_boxed_texts("PLC")
        lcs = self.analyzer.find_blocks_by_name("区域控制器")
        plc = plcs + lcs

        # 连接规则 1: 把所有 车道指示器 连到 PLC，用 红色(1) 线
        self.router.connect_nearest(
            sources=self.analyzer.find_blocks_by_name("车道指示器（右洞）"),
            targets=plc,
            color=1,  # Red
            label="PLC2车道指示器"
        )

        self.router.connect_nearest(
            sources=self.analyzer.find_boxed_texts("LD"),
            targets=plc,
            color=2,  # Red
            label="PLC2亮度检测器"
        )

        self.router.connect_nearest(
            sources=self.analyzer.find_blocks_by_name("风机控制器"),
            targets=plc,
            color=3,  # Red
            label="PLC2风机"
        )

        print("3. 正在绘制连线和处理交叉...")
        self.visualizer.draw_all()

        print(f"4. 保存文件至: {output_path}")
        self.doc.saveas(output_path)
        print("完成！")
