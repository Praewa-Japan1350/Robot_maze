# -*- coding: utf-8 -*-
"""
สคริปต์ทดสอบ grid_mapper กับข้อมูลจริงจากหุ่นยนต์
"""
import sys
sys.path.insert(0, "Robomaster_Maze_Project")

from grid_mapper import GridMapper

# ใช้ข้อมูลจริงที่หุ่นยนต์วิ่งจริง
mapper = GridMapper(cell_size=0.30)
mapper.generate_map_from_log(
    "Robomaster_Maze_Project/maze_log_data.json",
    save_path="test_real_data_map.png"
)
print("เสร็จแล้ว! ดูภาพที่ test_real_data_map.png")
