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

    def __init__(self, dxf_path: str,
                 source_texts: list,
                 source_blocks: list,
                 target_texts: list,
                 target_blocks: list,
                 blocks_to_delete: list=[],
                 layers_to_delete: list=[],
                 wire_types: dict={},):
        if not os.path.exists(dxf_path):
            raise FileNotFoundError(f"File {dxf_path} not found.")

        self.doc = ezdxf.readfile(dxf_path)
        self.analyzer = DXFAnalyzer(self.doc)
        self.router = RouteEngine(self.doc.modelspace(), jump_radius=1.5)  # 设置跳线弧半径
        self.visualizer = DXFVisualizer(self.doc, self.router)

        self.source_texts = source_texts
        self.source_blocks = source_blocks
        self.target_texts = target_texts
        self.target_blocks = target_blocks
        self.blocks_to_delete = blocks_to_delete
        self.layers_to_delete = layers_to_delete
        self.wire_types = wire_types

    def run(self, output_path: str):
        for block in self.blocks_to_delete:
            self.analyzer.delete_block_refs_by_name(block)

        for layer in self.layers_to_delete:
            self.analyzer.delete_layer_by_name(layer)

        """
        运行主流程
        """
        print("1. 正在分析图纸对象...")

        # === 用户自定义配置区域 (The "Slowly Perfect" part) ===
        # 在这里修改你需要查找的源对象和目标对象

        # 示例 A: 找到所有 PLC
        plc_blocks = []
        plc_texts = []
        for target_text in self.target_texts:
            p_t = self.analyzer.find_boxed_texts(target_text)
            plc_texts.extend(p_t)
        for target_block in self.target_blocks:
            p_b = self.analyzer.find_blocks_by_name(target_block, type='车通')
            plc_blocks.extend(p_b)
        plc = plc_blocks + plc_texts

        color_num = 1
        for source_block in self.source_blocks:
            self.router.add_routing_task(
                sources=self.analyzer.find_blocks_by_name(source_block),
                targets=plc,
                color=color_num,  # Red
                label=self.wire_types[source_block] if source_block in self.wire_types.keys() else source_block
            )
            color_num += 1

        for source_text in self.source_texts:
            self.router.add_routing_task(
                sources=self.analyzer.find_boxed_texts(source_text),
                targets=plc,
                color=color_num,  # Red
                label=self.wire_types[source_text] if source_text in self.wire_types.keys() else source_text
            )
            color_num += 1

        print("2. 正在绘制连线和处理交叉...")
        self.router.execute_routing()
        self.router.draw_all()

        print(f"3. 保存文件至: {output_path}")
        self.doc.saveas(output_path)
        print("完成！")
