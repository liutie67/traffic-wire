from dataclasses import dataclass
from ezdxf.math import Vec2
from typing import List


# ==========================================
# 1. 数据结构定义 (Data Structures)
# ==========================================
@dataclass
class EntityNode:
    """
    表示图纸中的一个逻辑节点（无论是块还是带框文字）。
    用于统一不同类型的对象接口。
    """
    handle: str
    center: Vec2
    width: float
    height: float
    entity_type: str  # 'BLOCK' or 'BOXED_TEXT'
    label: str
    type: str = '' # '车通' or 其他 ''

@dataclass
class ConnectionPath:
    """
    表示一条规划好的连线路径。
    """
    start_node: EntityNode
    end_node: EntityNode
    points: List[Vec2]  # 路径的关键拐点
    color: int  # ACI 颜色索引
    line_type_name: str  # 标注的线类型名称