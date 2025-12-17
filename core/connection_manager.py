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

        # 示例 A: 找到所有 "LED显示屏" 的带框文字
        plcs = self.analyzer.find_boxed_texts("PLC")

        # 示例 B: 找到所有 "Camera" 块 (假设你有这个块)
        cdzses = self.analyzer.find_blocks_by_name("车道指示器（右洞）")

        # 示例 C: 找到目标主机 (假设是名为 "MainBox" 的块)
        fs = self.analyzer.find_blocks_by_name("风机控制器")


        # 连接规则 1: 把所有 LED屏 连到 主机，用 红色(1) 线
        print(f"2. 正在规划路径: {len(cdzses)} 个屏幕 -> 主机")
        self.router.connect_nearest(
            sources=cdzses,
            targets=plcs,
            color=1,  # Red
            label="plc2车道指示器"
        )

        # 连接规则 2: (可扩展)
        # self.router.connect_nearest(sources=cameras, targets=targets, color=3, label="Network")
        # print(f"2. 正在规划路径: {len(fs)} 个屏幕 -> 主机")
        # self.router.connect_nearest(
        #     sources=fs,
        #     targets=plcs,
        #     color=3,  # Red
        #     label="plc2风机"
        # )

        print("3. 正在绘制连线和处理交叉...")
        self.visualizer.draw_all()

        print(f"4. 保存文件至: {output_path}")
        self.doc.saveas(output_path)
        print("完成！")
