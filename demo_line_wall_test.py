# -*- coding: utf-8 -*-
"""
สคริปต์ทดสอบสร้างภาพตัวอย่าง Line-Wall Grid Map ตามดีไซน์ที่ผู้ใช้ขอ
"""
import sys
import os
sys.path.append(os.path.join(os.path.dirname(__file__), "Robomaster_Maze_Project"))

from maze_logger import MazeLogger
from grid_mapper import GridMapper

def run_test():
    # 1. สร้าง MazeLogger และบันทึกสเตปจำลอง
    logger = MazeLogger(target_x=1.65, target_y=1.05)

    # จำลองการเดินของหุ่นยนต์ผ่านเขาวงกต 5x5 (พิกัดกึ่งกลางช่อง 0.15, 0.45, 0.75, 1.05, 1.35, 1.65)
    simulated_steps = [
        # (x, y, yaw, front_tof, sharp_left, sharp_right)
        # 1. อยู่ที่ช่อง (0,0) หัน East (Yaw=0) -> ซ้าย/ขวามีกำแพง
        (0.15, 0.15, 0, 255.0, 10.0, 10.0),    
        
        # 2. เดินไปช่อง (0,1) หัน East (Yaw=0) -> ซ้าย/ขวามีกำแพง
        (0.45, 0.15, 0, 255.0, 10.0, 10.0),    
        
        # 3. เดินไปช่อง (0,2) หัน East (Yaw=0) -> หน้ามีกำแพง, ซ้ายทางแยกเปิด, ขวามีกำแพง
        (0.75, 0.15, 0, 15.0, 255.0, 10.0),    

        # 4. หันหัวไปทาง North (Yaw=90) ที่ช่อง (0,2) เพื่อเตรียมเดินขึ้น -> หน้าโล่ง, ซ้ายโล่ง (ทางเก่า), ขวามีกำแพง
        (0.75, 0.15, 90, 255.0, 255.0, 10.0),   

        # 5. เดินขึ้นไปช่อง (1,2) หัน North (Yaw=90) -> ซ้าย/ขวามีกำแพง
        (0.75, 0.45, 90, 255.0, 10.0, 10.0),   
        
        # 6. เดินขึ้นไปช่อง (2,2) หัน North (Yaw=90) -> หน้ามีกำแพง, ซ้ายมีกำแพง, ขวาทางแยกเปิด
        (0.75, 0.75, 90, 15.0, 10.0, 255.0),   

        # 7. หันหัวไปทาง East (Yaw=0) ที่ช่อง (2,2) เพื่อเตรียมเดินขวา -> หน้าโล่ง, ซ้ายมีกำแพง, ขวาโล่ง (ทางเก่า)
        (0.75, 0.75, 0, 255.0, 10.0, 255.0),

        # 8. เดินไปช่อง (2,3) หัน East (Yaw=0) -> ซ้าย/ขวามีกำแพง
        (1.05, 0.75, 0, 255.0, 10.0, 10.0),   
        
        # 9. เดินไปช่อง (2,4) หัน East (Yaw=0) -> ถึงเป้าหมาย/มีกำแพงอยู่ข้างหน้า
        (1.35, 0.75, 0, 12.0, 10.0, 10.0),     
    ]

    for x, y, yaw, front, left, right in simulated_steps:
        logger.log_step(x, y, yaw, front, left, right)

    # บันทึกลงไฟล์ JSON
    json_path = "demo_maze_log_data.json"
    logger.save_to_json(json_path)

    # 2. ให้ GridMapper อ่านจากไฟล์ JSON แล้วสร้างแผนที่ Line Wall Map
    mapper = GridMapper(cell_size=0.30, map_bounds=(-0.3, 2.4, -0.3, 2.4))
    img_path = "demo_line_wall_map.png"
    mapper.generate_map_from_log(json_path, save_path=img_path)

if __name__ == '__main__':
    run_test()
