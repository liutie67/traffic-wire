import os
import ezdxf

from core.connection_manager import ConnectionManager

# ==========================================
# 6. 执行脚本
# ==========================================

if __name__ == "__main__":
    # 使用之前生成的 DXF 作为输入
    input_file = "dxf-original/大兴隧道出图.dxf"
    output_file = "dxf-drew/大兴隧道出图-test1.dxf"

    # 如果文件不存在，创建一个简单的测试文件
    if not os.path.exists(input_file):
        print("未找到输入文件，正在生成测试文件...")
        doc = ezdxf.new()
        msp = doc.modelspace()
        # 画个框当文字框
        msp.add_lwpolyline([(1000, 1000), (2000, 1000), (2000, 2000), (1000, 2000)], close=True)
        msp.add_text("LED显示屏").set_placement((1500, 1500))
        # 再画一个
        msp.add_lwpolyline([(-1000, 1000), (0, 1000), (0, 2000), (-1000, 2000)], close=True)
        msp.add_text("LED显示屏").set_placement((-500, 1500))
        doc.saveas(input_file)

    try:
        manager = ConnectionManager(input_file)
        manager.run(output_file)
    except Exception as e:
        print(f"运行出错: {e}")
        import traceback

        traceback.print_exc()