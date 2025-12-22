import os
from pathlib import Path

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
                 wire_types: dict={},
                 source_texts2: list=[],
                 source_blocks2: list=[],
                 target_texts2: list=[],
                 target_blocks2: list=[],
                 wire_types2: dict={},
                 ):
        if not os.path.exists(dxf_path):
            raise FileNotFoundError(f"File {dxf_path} not found.")

        self.doc = ezdxf.readfile(dxf_path)
        self.analyzer = DXFAnalyzer(self.doc)
        y_nocross = (self.analyzer.y_middle_top + self.analyzer.y_middle_bottom)/2
        self.router = RouteEngine(self.doc.modelspace(), y_nocross=y_nocross, jump_radius=1.5)  # 设置跳线弧半径
        self.visualizer = DXFVisualizer(self.doc, self.router)

        self.source_texts = source_texts
        self.source_blocks = source_blocks
        self.target_texts = target_texts
        self.target_blocks = target_blocks
        self.wire_types = wire_types

        self.blocks_to_delete = blocks_to_delete
        self.layers_to_delete = layers_to_delete

        self.source_texts2 = source_texts2
        self.source_blocks2 = source_blocks2
        self.target_texts2 = target_texts2
        self.target_blocks2 = target_blocks2
        self.wire_types2 = wire_types2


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

        # 找到所有 targets1
        plc_blocks = []
        plc_texts = []
        for target_text in self.target_texts:
            p_t = self.analyzer.find_boxed_texts(target_text)
            plc_texts.extend(p_t)
        for target_block in self.target_blocks:
            p_b = self.analyzer.find_blocks_by_name(target_block)
            plc_blocks.extend(p_b)
        plc = plc_blocks + plc_texts

        # 找到所有 targets2
        targets2 = []
        for target_text2 in self.target_texts2:
            target_t = self.analyzer.find_boxed_texts(target_text2)
            targets2.extend(target_t)
        for target_block2 in self.target_blocks2:
            target_b = self.analyzer.find_blocks_by_name(target_block2)
            targets2.extend(target_b)

        # 连接 sources1 到 targets 1
        for source_block in self.source_blocks:
            source_block_name = source_block
            source_block_color = self.wire_types[source_block_name][1] if self.wire_types[source_block_name][1] else 8
            self.router.add_routing_task(
                sources=self.analyzer.find_blocks_by_name(source_block_name),
                targets=plc,
                color=source_block_color,  # Red
                label=self.wire_types[source_block_name][0] if source_block_name in self.wire_types.keys() else source_block_name
            )
        for source_text in self.source_texts:
            source_text_name = source_text
            source_text_color = self.wire_types[source_text_name][1] if self.wire_types[source_text_name][1] else 8
            self.router.add_routing_task(
                sources=self.analyzer.find_boxed_texts(source_text_name),
                targets=plc,
                color=source_text_color,  # Red
                label=self.wire_types[source_text_name][0] if source_text_name in self.wire_types.keys() else source_text_name
            )

        # 连接 sources2 到 targets 2
        for source_block2 in self.source_blocks2:
            source_block2_name = source_block2
            source_block2_color = self.wire_types2[source_block2_name][1] if self.wire_types2[source_block2_name][1] else 8
            self.router.add_routing_task(
                sources=self.analyzer.find_blocks_by_name(source_block2_name),
                targets=targets2,
                color=source_block2_color,  # Red
                label=self.wire_types2[
                    source_block2_name][0] if source_block2_name in self.wire_types2.keys() else source_block2_name
            )
        for source_text2 in self.source_texts2:
            source_text2_name = source_text2
            source_text2_color = self.wire_types2[source_text2_name][1] if self.wire_types2[source_text2_name][1] else 8
            self.router.add_routing_task(
                sources=self.analyzer.find_boxed_texts(source_text2_name),
                targets=targets2,
                color=source_text2_color,  # Red
                label=self.wire_types2[
                    source_text2_name][0] if source_text2_name in self.wire_types2.keys() else source_text2_name
            )

        print("2. 正在绘制连线和处理交叉...")
        self.router.execute_routing()
        self.router.draw_all()

        print(f"3. 保存文件至: {output_path}")
        path = Path(output_path)
        path = path.parent
        path.mkdir(parents=True, exist_ok=True)
        self.doc.saveas(output_path)
        print("完成！")
