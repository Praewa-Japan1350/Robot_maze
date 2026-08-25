# -*- coding: utf-8 -*-
"""
============================================================================
ไฟล์: grid_mapper.py
คำอธิบาย: คลาส GridMapper สำหรับอ่านข้อมูลจากไฟล์ JSON (สร้างโดย MazeLogger)
           และวาดภาพแผนที่เขาวงกตฉบับสวยงาม:
           - ⬜ ช่องตารางสีขาว (Free / Visited Path): ช่องที่หุ่นยนต์เคยเดินผ่าน
           - 🌫️ ช่องตารางสีเทา (Unknown Area): ช่องที่ยังไม่ได้สำรวจ
           - ➖ เส้นกำแพงสีดำหนา (Line-based Walls): วาดเส้นกำแพงบนขอบช่องตาราง
           - 🔵 เส้นลากสีฟ้า (Robot Trajectory): เส้นการเคลื่อนที่จริงผ่ากลางช่อง
           - 🟢 จุดสีเขียว (Start Point): จุดเริ่มต้น (0,0)
           - ⭐ ดาวสีแดง (Target Point): พิกัดเป้าหมาย
           - 🟣 จุดสีชมพู (Actual Stop): จุดที่หุ่นยนต์หยุดจริง
ภาษาคอมเม้นต์: ภาษาไทย
============================================================================
"""

import math
import numpy as np
import matplotlib.pyplot as plt
from maze_logger import MazeLogger

class GridMapper:
    """
    คลาสแปลงข้อมูล JSON Telemetry เป็นภาพแผนที่ Grid Map แบบเส้นกำแพง (Line Wall Grid)
    """
    def __init__(self, cell_size: float = 0.30, map_bounds: tuple = (-0.6, 2.7, -0.6, 2.7)):
        """
        :param cell_size: ขนาดเซลล์ตาราง (เมตร) เช่น 0.30 m = 30 cm
        :param map_bounds: ขอบเขตพื้นที่ (min_x, max_x, min_y, max_y)
        """
        self.cell_size = cell_size
        self.min_x, self.max_x, self.min_y, self.max_y = map_bounds

        self.cols = int(round((self.max_x - self.min_x) / self.cell_size))
        self.rows = int(round((self.max_y - self.min_y) / self.cell_size))

    def pos_to_grid(self, x: float, y: float) -> tuple:
        """ แปลงพิกัดทางกายภาพ (x, y) เป็นดัชนีตาราง (row, col) """
        col = int(math.floor((x - self.min_x) / self.cell_size))
        row = int(math.floor((y - self.min_y) / self.cell_size))
        col = max(0, min(self.cols - 1, col))
        row = max(0, min(self.rows - 1, row))
        return row, col

    def grid_to_center_pos(self, row: int, col: int) -> tuple:
        """ คืนค่าพิกัดจุดกึ่งกลางของเซลล์ (row, col) """
        cx = self.min_x + (col + 0.5) * self.cell_size
        cy = self.min_y + (row + 0.5) * self.cell_size
        return cx, cy

    def generate_map_from_log(self, json_filepath: str = "maze_log_data.json", save_path: str = "maze_grid_map.png", wall_threshold_cm: float = 25.0):
        """
        อ่านข้อมูลจากไฟล์ JSON และวาดภาพ Line-Wall Partial Grid Map
        """
        data = MazeLogger.load_from_json(json_filepath)
        if not data or "trajectory" not in data:
            print("[GridMapper Error] ข้อมูลไฟล์ JSON ไม่ถูกต้อง!")
            return False

        meta = data.get("metadata", {})
        target_x = meta.get("target_x", 1.5)
        target_y = meta.get("target_y", 2.0)
        trajectory = data["trajectory"]

        if not trajectory:
            print("[GridMapper Error] ไม่มีข้อมูล Trajectory ในไฟล์!")
            return False

        # ชุดข้อมูลเก็บสถานะเซลล์และเส้นกำแพง
        visited_cells = set()
        horizontal_walls = set()  # เก็บเซตของ (row, col) ที่มีเส้นกำแพงแนวนอนล่างของเซลล์
        vertical_walls = set()    # เก็บเซตของ (row, col) ที่มีเส้นกำแพงแนวตั้งซ้ายของเซลล์

        path_center_coords = []

        for step in trajectory:
            x, y = step["x"], step["y"]
            yaw = (step["yaw"] % 360 + 360) % 360  # ปรับให้อยู่ช่วง 0-359 องศา
            front_tof = step["front_tof"]
            sharp_left = step["sharp_left"]
            sharp_right = step["sharp_right"]

            r, c = self.pos_to_grid(x, y)
            visited_cells.add((r, c))

            # เก็บคู่พิกัดกึ่งกลางเซลล์สำหรับวาดเส้นทางสีฟ้า
            cx, cy = self.grid_to_center_pos(r, c)
            if not path_center_coords or path_center_coords[-1] != (cx, cy):
                path_center_coords.append((cx, cy))

            # คำนวณทิศทางหลัก (Cardinal Direction: North, East, South, West)
            # 0 deg = East (+X), 90 deg = North (+Y), 180 deg = West (-X), 270 deg = South (-Y)
            if 315 <= yaw or yaw < 45:
                cardinal = "EAST"
            elif 45 <= yaw < 135:
                cardinal = "NORTH"
            elif 135 <= yaw < 225:
                cardinal = "WEST"
            else:
                cardinal = "SOUTH"

            # ตรวจสอบกำแพง 3 ด้าน (หน้า, ซ้าย, ขวา)
            def add_wall(direction):
                if direction == "NORTH":
                    horizontal_walls.add((r + 1, c)) # กำแพงแนวนอนบนของเซลล์ (r,c)
                elif direction == "SOUTH":
                    horizontal_walls.add((r, c))     # กำแพงแนวนอนล่างของเซลล์ (r,c)
                elif direction == "EAST":
                    vertical_walls.add((r, c + 1))   # กำแพงแนวตั้งขวาของเซลล์ (r,c)
                elif direction == "WEST":
                    vertical_walls.add((r, c))       # กำแพงแนวตั้งซ้ายของเซลล์ (r,c)

            # แปลงทิศทางสัมพัทธ์ (Front, Left, Right) เป็นทิศทางเข็มทิศ
            dir_map = {
                "EAST":  {"front": "EAST",  "left": "NORTH", "right": "SOUTH"},
                "NORTH": {"front": "NORTH", "left": "WEST",  "right": "EAST"},
                "WEST":  {"front": "WEST",  "left": "SOUTH", "right": "NORTH"},
                "SOUTH": {"front": "SOUTH", "left": "EAST",  "right": "WEST"},
            }

            cur_dirs = dir_map[cardinal]

            if front_tof <= wall_threshold_cm:
                add_wall(cur_dirs["front"])
            if sharp_left <= wall_threshold_cm:
                add_wall(cur_dirs["left"])
            if sharp_right <= wall_threshold_cm:
                add_wall(cur_dirs["right"])

        # --- เริ่มต้นการวาดภาพด้วย Matplotlib ---
        fig, ax = plt.subplots(figsize=(8, 8))

        # 1. วาดสีพื้นหลังเซลล์ตาราง (⬜ สีขาว = Visited, 🌫️ สีเทาอ่อน = Unknown)
        for r in range(self.rows):
            for c in range(self.cols):
                cell_x = self.min_x + c * self.cell_size
                cell_y = self.min_y + r * self.cell_size

                if (r, c) in visited_cells:
                    face_color = '#ffffff' # สีขาว (Free / Visited Path)
                else:
                    face_color = '#e0e0e0' # สีเทาอ่อน (Unknown Area)

                rect = plt.Rectangle((cell_x, cell_y), self.cell_size, self.cell_size,
                                     facecolor=face_color, edgecolor='#cccccc', linewidth=0.5)
                ax.add_patch(rect)

        # 2. วาดเส้นกำแพงสีดำหนา (➖ Line-based Walls)
        for (r, c) in horizontal_walls:
            if 0 <= r <= self.rows and 0 <= c < self.cols:
                wx1 = self.min_x + c * self.cell_size
                wx2 = self.min_x + (c + 1) * self.cell_size
                wy = self.min_y + r * self.cell_size
                ax.plot([wx1, wx2], [wy, wy], color='black', linewidth=3.5, solid_capstyle='round', zorder=6)

        for (r, c) in vertical_walls:
            if 0 <= r < self.rows and 0 <= c <= self.cols:
                wx = self.min_x + c * self.cell_size
                wy1 = self.min_y + r * self.cell_size
                wy2 = self.min_y + (r + 1) * self.cell_size
                ax.plot([wx, wx], [wy1, wy2], color='black', linewidth=3.5, solid_capstyle='round', zorder=6)

        # 3. วาดเส้นทางเคลื่อนที่ของหุ่นยนต์ (🔵 เส้นลากสีฟ้า ผ่ากลางช่องสีขาว)
        if path_center_coords:
            px = [p[0] for p in path_center_coords]
            py = [p[1] for p in path_center_coords]
            ax.plot(px, py, color='#1e88e5', linewidth=2.5, linestyle='-', label='Robot Trajectory', zorder=7)

        # 4. วาดจุดสัญลักษณ์ต่างๆ
        start_x, start_y = trajectory[0]["x"], trajectory[0]["y"]
        stop_x, stop_y = trajectory[-1]["x"], trajectory[-1]["y"]

        # 🟢 จุดสีเขียว (Start Point)
        ax.plot(start_x, start_y, 'go', markersize=12, label='Start Point (0,0)', zorder=8)

        # ⭐ ดาวสีแดง (Target Point)
        ax.plot(target_x, target_y, 'r*', markersize=16, label=f'Target ({target_x:.2f}, {target_y:.2f})', zorder=8)

        # 🟣 จุดสีชมพู (Actual Stop)
        ax.plot(stop_x, stop_y, 'mo', markersize=9, label=f'Actual Stop ({stop_x:.2f}, {stop_y:.2f})', zorder=8)

        # ตกแต่งกราฟ
        ax.set_xlim(self.min_x, self.max_x)
        ax.set_ylim(self.min_y, self.max_y)
        ax.set_xticks(np.arange(self.min_x, self.max_x + 0.01, self.cell_size))
        ax.set_yticks(np.arange(self.min_y, self.max_y + 0.01, self.cell_size))
        ax.grid(True, color='#bbbbbb', linestyle=':', linewidth=0.8)

        ax.set_title("RoboMaster EP - Line Wall Grid Map", fontsize=14, fontweight='bold')
        ax.set_xlabel("Position X (meters)", fontsize=12)
        ax.set_ylabel("Position Y (meters)", fontsize=12)
        ax.legend(loc='upper right', framealpha=0.9)
        ax.set_aspect('equal')

        try:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"[GridMapper] สร้างแผนที่ Line-Wall Grid Map สำเร็จที่: '{save_path}'")
            return True
        except Exception as e:
            print(f"[GridMapper Error] ไม่สามารถบันทึกภาพได้: {e}")
            return False
        finally:
            plt.close()
