# -*- coding: utf-8 -*-
"""
============================================================================
ไฟล์: maze_logger.py
คำอธิบาย: คลาส MazeLogger สำหรับบันทึกข้อมูล Telemetry และการตรวจจับเซนเซอร์
           ลงไฟล์ JSON (ดึงข้อมูลบันทึกเก็บไว้ก่อน แล้วส่งให้ grid_mapper ประมวลผล)
ภาษาคอมเม้นต์: ภาษาไทย
============================================================================
"""

import json
import os
import time

class MazeLogger:
    """
    คลาสสำหรับบันทึกและจัดการข้อมูลการเดินทางในเขาวงกต
    """
    def __init__(self, target_x: float = 1.5, target_y: float = 2.0):
        self.target_x = float(target_x)
        self.target_y = float(target_y)
        self.logs = []
        self.start_time = time.time()

    def log_step(self, x: float, y: float, yaw: float, front_tof: float, sharp_left: float, sharp_right: float):
        """
        บันทึกข้อมูล 1 สเตปการเดินทาง
        :param x: พิกัด X ปัจจุบัน (เมตร)
        :param y: พิกัด Y ปัจจุบัน (เมตร)
        :param yaw: ทิศทางหุ่นยนต์ (องศา)
        :param front_tof: ระยะ ToF ด้านหน้า (cm)
        :param sharp_left: ระยะ Sharp IR ด้านซ้าย (cm)
        :param sharp_right: ระยะ Sharp IR ด้านขวา (cm)
        """
        step_data = {
            "timestamp": round(time.time() - self.start_time, 3),
            "x": round(float(x), 3),
            "y": round(float(y), 3),
            "yaw": round(float(yaw), 1),
            "front_tof": round(float(front_tof), 1),
            "sharp_left": round(float(sharp_left), 1),
            "sharp_right": round(float(sharp_right), 1)
        }
        self.logs.append(step_data)

    def save_to_json(self, filepath: str = "maze_log_data.json"):
        """
        บันทึกข้อมูลทั้งหมดลงไฟล์ JSON
        """
        output_data = {
            "metadata": {
                "target_x": self.target_x,
                "target_y": self.target_y,
                "total_steps": len(self.logs),
                "created_at": time.strftime("%Y-%m-%d %H:%M:%S")
            },
            "trajectory": self.logs
        }
        try:
            with open(filepath, "w", encoding="utf-8") as f:
                json.dump(output_data, f, indent=2, ensure_ascii=False)
            print(f"[MazeLogger] บันทึกข้อมูลการเดินทางเรียบร้อยแล้วที่: '{filepath}' (รวม {len(self.logs)} สเตป)")
        except Exception as e:
            print(f"[MazeLogger Error] ไม่สามารถบันทึกไฟล์ JSON ได้: {e}")

    @staticmethod
    def load_from_json(filepath: str = "maze_log_data.json") -> dict:
        """
        อ่านข้อมูลการเดินทางจากไฟล์ JSON
        """
        if not os.path.exists(filepath):
            print(f"[MazeLogger Error] ไม่พบไฟล์ข้อมูล: '{filepath}'")
            return None
        try:
            with open(filepath, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data
        except Exception as e:
            print(f"[MazeLogger Error] ไม่สามารถอ่านไฟล์ JSON ได้: {e}")
            return None
