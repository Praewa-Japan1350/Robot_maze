# -*- coding: utf-8 -*-
"""
============================================================================
ไฟล์: grid_mapper.py
คำอธิบาย: คลาส GridMapper สำหรับสร้างและบันทึก Line-based Wall Partial Grid Map
           - กำแพงถูกวาดเป็น "เส้นสีดำหนา" บนขอบตาราง (Grid Edges) เหมือนแผนที่เขาวงกตฉาก
           - แสดงผลตาราง:
               ⬜ สีขาว   : ช่องทางเดินที่หุ่นยนต์เคยเดิน/สแกนผ่าน (Free / Visited Path)
               🌫️ สีเทา   : พื้นที่เขาวงกตส่วนอื่นที่ยังสแกนไม่ถึง (Unknown Area)
           - แสดงผลจุดมาร์กและเส้นทาง:
               🔵 เส้นสีฟ้า : เส้นทางการเคลื่อนที่จริง (Robot Trajectory)
               🟢 จุดสีเขียว : จุดเริ่มต้น Start (0,0)
               ⭐ ดาวสีแดง : จุดเป้าหมาย Target
               🟣 จุดสีชมพู : จุดหยุดจริง Actual Stop
ภาษาคอมเม้นต์: ภาษาไทย
============================================================================
"""

import numpy as np
import matplotlib.pyplot as plt
import math

class GridMapper:
    """
    คลาสสำหรับประมวลผลตาราง Partial Grid Map แบบเส้นกำแพงขอบตาราง (Line-based Wall Grid Map)
    """
    def __init__(self, cell_size: float = 0.30, map_bounds: tuple = (-0.6, 2.7, -0.6, 2.7)):
        """
        :param cell_size: ขนาดของแต่ละเซลล์ตาราง (เมตร) เช่น 0.30 m
        :param map_bounds: ขอบเขตพื้นที่ (min_x, max_x, min_y, max_y)
        """
        self.cell_size = cell_size
        self.min_x, self.max_x, self.min_y, self.max_y = map_bounds

        # คำนวณจำนวนแถวและหลักของเมทริกซ์
        self.cols = int(round((self.max_x - self.min_x) / self.cell_size))
        self.rows = int(round((self.max_y - self.min_y) / self.cell_size))

        # เมทริกซ์เก็บสถานะเซลล์: -1 = UNKNOWN (เทา), 0 = VISITED/FREE (ขาว)
        self.grid_status = np.full((self.rows, self.cols), -1, dtype=int)

        # เซตสำหรับเก็บบรรทัดเส้นกำแพง (Wall Edges) ไม่ให้ซ้ำกัน
        # เก็บในรูปแบบสเกลพิกัดขอบ: ((x1, y1), (x2, y2))
        self.wall_edges = set()

        # บันทึกพิกัด Trajectory เส้นทางเคลื่อนที่จริง
        self.path_history = []

    def pos_to_grid(self, x: float, y: float) -> tuple:
        """ แปลงพิกัดทางกายภาพ (x, y) เป็นดัชนีตาราง (row, col) """
        col = int(math.floor((x - self.min_x) / self.cell_size))
        row = int(math.floor((y - self.min_y) / self.cell_size))

        col = max(0, min(self.cols - 1, col))
        row = max(0, min(self.rows - 1, row))
        return row, col

    def _get_cell_corners(self, row: int, col: int) -> dict:
        """ หาพิกัดมุมทั้ง 4 ของเซลล์ (row, col) """
        x_left = self.min_x + col * self.cell_size
        x_right = x_left + self.cell_size
        y_bottom = self.min_y + row * self.cell_size
        y_top = y_bottom + self.cell_size

        return {
            'N': ((x_left, y_top), (x_right, y_top)),          # ขอบทิศเหนือ (Top)
            'S': ((x_left, y_bottom), (x_right, y_bottom)),    # ขอบทิศใต้ (Bottom)
            'E': ((x_right, y_bottom), (x_right, y_top)),       # ขอบทิศตะวันออก (Right)
            'W': ((x_left, y_bottom), (x_left, y_top))         # ขอบทิศตะวันตก (Left)
        }

    def update(self, curr_x: float, curr_y: float, yaw_deg: float, front_tof: float, sharp_left: float, sharp_right: float, wall_threshold_cm: float = 25.0):
        """
        อัปเดตสถานะของ Grid Cell และวาดขอบเส้นกำแพงตามพิกัด ทิศทาง และเซนเซอร์
        """
        self.path_history.append((curr_x, curr_y))

        # 1. มาร์กเซลล์ปัจจุบันเป็น VISITED (0)
        r_curr, c_curr = self.pos_to_grid(curr_x, curr_y)
        self.grid_status[r_curr, c_curr] = 0

        corners = self._get_cell_corners(r_curr, c_curr)

        # กำหนดทิศทางสัมพัทธ์ตาม Yaw (0=East, 90=North, 180=West, 270=South)
        norm_yaw = int(round(yaw_deg)) % 360

        if norm_yaw == 0:        # หันไปทางขวา (+X / East)
            dir_f, dir_l, dir_r = 'E', 'N', 'S'
        elif norm_yaw == 90:     # หันขึ้นบน (+Y / North)
            dir_f, dir_l, dir_r = 'N', 'W', 'E'
        elif norm_yaw == 180:    # หันไปทางซ้าย (-X / West)
            dir_f, dir_l, dir_r = 'W', 'S', 'N'
        else:                    # หันลงข้างล่าง (-Y / South)
            dir_f, dir_l, dir_r = 'S', 'E', 'W'

        # 2. ตรวจสอบและบันทึกเส้นกำแพงด้านหน้า
        if front_tof <= wall_threshold_cm:
            self.wall_edges.add(corners[dir_f])

        # 3. ตรวจสอบและบันทึกเส้นกำแพงด้านซ้าย
        if sharp_left <= wall_threshold_cm:
            self.wall_edges.add(corners[dir_l])

        # 4. ตรวจสอบและบันทึกเส้นกำแพงด้านขวา
        if sharp_right <= wall_threshold_cm:
            self.wall_edges.add(corners[dir_r])

    def save_grid_map(self, target_x: float, target_y: float, save_path: str = "maze_partial_grid_map.png"):
        """
        วาดและบันทึกภาพ Partial Grid Map 2D แบบเส้นขอบกำแพง (Line-based Wall)
        """
        if not self.path_history:
            print("[GridMapper Warning] ไม่มีข้อมูลสำหรับวาด Grid Map!")
            return

        fig, ax = plt.subplots(figsize=(8, 8))

        # 1. วาดพื้นหลังตาราง: สีขาว (FREE/VISITED = 0) และ สีเทาอ่อน (UNKNOWN = -1)
        for r in range(self.rows):
            for c in range(self.cols):
                x_left = self.min_x + c * self.cell_size
                y_bottom = self.min_y + r * self.cell_size
                status = self.grid_status[r, c]
                color = '#ffffff' if status == 0 else '#e0e0e0' # ขาว=เคยสแกน, เทา=ยังไม่สแกน

                rect = plt.Rectangle((x_left, y_bottom), self.cell_size, self.cell_size,
                                     facecolor=color, edgecolor='#cccccc', linestyle='--', linewidth=0.5)
                ax.add_patch(rect)

        # 2. วาดเส้นขอบกำแพงสีดำหนา (Thick Black Wall Lines)
        for edge in self.wall_edges:
            (x1, y1), (x2, y2) = edge
            ax.plot([x1, x2], [y1, y2], color='#111111', linewidth=4.0, solid_capstyle='round', zorder=4)

        # 3. วาดเส้นทางการเคลื่อนที่จริง (Robot Trajectory - สีฟ้า)
        path_x = [p[0] for p in self.path_history]
        path_y = [p[1] for p in self.path_history]
        ax.plot(path_x, path_y, color='#0091ea', linewidth=3.0, linestyle='-', label='Robot Trajectory', zorder=5)

        # 4. จุดเริ่มต้น Start (0,0) - วงกลมสีเขียว
        ax.plot(path_x[0], path_y[0], 'go', markersize=12, label='Start (0,0)', zorder=6)

        # 5. จุดเป้าหมาย Target - ดาวสีแดง
        ax.plot(target_x, target_y, 'r*', markersize=16, label=f'Target ({target_x:.2f}, {target_y:.2f})', zorder=6)

        # 6. จุดหยุดจริง Actual Stop - วงกลมสีชมพู
        ax.plot(path_x[-1], path_y[-1], 'mo', markersize=9, label=f'Actual Stop ({path_x[-1]:.2f}, {path_y[-1]:.2f})', zorder=6)

        # การตกแต่งภาพ
        ax.set_title("RoboMaster EP - Line Wall Grid Map", fontsize=14, fontweight='bold')
        ax.set_xlabel("Position X (meters)", fontsize=12)
        ax.set_ylabel("Position Y (meters)", fontsize=12)
        ax.set_xlim(self.min_x, self.max_x)
        ax.set_ylim(self.min_y, self.max_y)
        ax.legend(loc='upper right', framealpha=0.95)
        ax.set_aspect('equal')

        try:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"[GridMapper] บันทึกภาพ Line-based Partial Grid Map สำเร็จเรียบร้อยที่ไฟล์: '{save_path}'")
        except Exception as e:
            print(f"[GridMapper Error] เกิดข้อผิดพลาดในการบันทึก Grid Map: {e}")
        finally:
            plt.close()
