# -*- coding: utf-8 -*-
"""
============================================================================
ไฟล์: grid_mapper.py
คำอธิบาย: คลาส GridMapper สำหรับอ่านข้อมูลจากไฟล์ JSON (สร้างโดย MazeLogger)
           และวาดภาพแผนที่เขาวงกตฉบับ Line-Wall Grid Map:
           - ⬜ ช่องตารางสีขาว (Visited Path): ช่องที่หุ่นยนต์เคยเดินผ่าน
           - 🌫️ ช่องตารางสีเทา (Unknown Area): ช่องที่ยังไม่ได้สำรวจ
           - ➖ เส้นกำแพงสีดำหนา (Perimeter Walls): ขอบนอกสุดของพื้นที่สำรวจ
           - 🔵 เส้นลากสีฟ้า (Robot Trajectory): เส้นการเคลื่อนที่ผ่ากลางช่อง
           - 🟢 จุดสีเขียว (Start Point): จุดเริ่มต้น
           - 🔴 จุดสีแดง (Stop Point): จุดที่หุ่นยนต์หยุดจริง

แนวคิดหลัก:
  กำแพง = ขอบของเซลล์ที่ visited ซึ่งอยู่ติดกับเซลล์ที่ไม่ได้ visited
  (หรือขอบแผนที่) นี่คือวิธีที่ปลอดภัยที่สุดเพราะรับประกัน 100% ว่า
  เส้นกำแพงจะไม่ทับเส้นทางของหุ่นยนต์
ภาษาคอมเม้นต์: ภาษาไทย
============================================================================
"""

import math
import numpy as np
import matplotlib.pyplot as plt
from maze_logger import MazeLogger


class GridMapper:
    """
    คลาสแปลงข้อมูล JSON Telemetry เป็นภาพ Line-Wall Partial Grid Map
    """

    def __init__(self, cell_size: float = 0.30, map_bounds: tuple = None):
        """
        :param cell_size:   ขนาดเซลล์ตาราง (เมตร) เช่น 0.30 m = 30 cm
        :param map_bounds:  ขอบเขตพื้นที่ (min_x, max_x, min_y, max_y) หรือ None = คำนวณอัตโนมัติ
        """
        self.cell_size = cell_size
        self.map_bounds = map_bounds

    # ------------------------------------------------------------------
    # Helper: แปลงพิกัดกายภาพ <-> ดัชนีตาราง
    # ------------------------------------------------------------------

    def pos_to_grid(self, x: float, y: float) -> tuple:
        """แปลงพิกัด (x, y) เมตร เป็นดัชนี (row, col) ของตาราง"""
        col = int(math.floor((x - self.min_x) / self.cell_size))
        row = int(math.floor((y - self.min_y) / self.cell_size))
        col = max(0, min(self.cols - 1, col))
        row = max(0, min(self.rows - 1, row))
        return row, col

    def grid_to_center_pos(self, row: int, col: int) -> tuple:
        """คืนพิกัดกึ่งกลางของเซลล์ (row, col) ในหน่วยเมตร"""
        cx = self.min_x + (col + 0.5) * self.cell_size
        cy = self.min_y + (row + 0.5) * self.cell_size
        return cx, cy

    # ------------------------------------------------------------------
    # ฟังก์ชันหลัก: สร้างแผนที่จากไฟล์ JSON
    # ------------------------------------------------------------------

    def generate_map_from_log(
        self,
        json_filepath: str = "maze_log_data.json",
        save_path: str = "maze_grid_map.png",
        wall_threshold_cm: float = 25.0
    ):
        """
        อ่านข้อมูล Telemetry จากไฟล์ JSON แล้ววาด Line-Wall Partial Grid Map
        """
        # ---------- โหลดข้อมูล ----------
        data = MazeLogger.load_from_json(json_filepath)
        if not data or "trajectory" not in data:
            print("[GridMapper Error] ข้อมูลไฟล์ JSON ไม่ถูกต้อง!")
            return False

        trajectory = data["trajectory"]
        if not trajectory:
            print("[GridMapper Error] ไม่มีข้อมูล Trajectory ในไฟล์!")
            return False

        # ---------- คำนวณขอบเขตแผนที่ ----------
        all_x = [s["x"] for s in trajectory]
        all_y = [s["y"] for s in trajectory]

        if self.map_bounds:
            self.min_x, self.max_x, self.min_y, self.max_y = self.map_bounds
        else:
            self.min_x = math.floor(min(all_x) / self.cell_size) * self.cell_size - self.cell_size
            self.max_x = math.ceil(max(all_x) / self.cell_size) * self.cell_size + self.cell_size
            self.min_y = math.floor(min(all_y) / self.cell_size) * self.cell_size - self.cell_size
            self.max_y = math.ceil(max(all_y) / self.cell_size) * self.cell_size + self.cell_size

        self.cols = int(round((self.max_x - self.min_x) / self.cell_size))
        self.rows = int(round((self.max_y - self.min_y) / self.cell_size))

        # ---------- หาเซลล์ที่เดินผ่าน ----------
        visited_cells = set()
        cell_sequence = []

        for step in trajectory:
            r, c = self.pos_to_grid(step["x"], step["y"])
            visited_cells.add((r, c))
            if not cell_sequence or cell_sequence[-1] != (r, c):
                cell_sequence.append((r, c))

        # เพิ่มเซลล์ที่ถูกข้ามเฉียง (interpolation แบบแกนเดียว: row ก่อน แล้ว col)
        full_sequence = [cell_sequence[0]]
        for i in range(1, len(cell_sequence)):
            r1, c1 = full_sequence[-1]
            r2, c2 = cell_sequence[i]

            # เดิน row ก่อน (แนวตั้ง)
            cr = r1
            while cr != r2:
                cr += (1 if r2 > cr else -1)
                visited_cells.add((cr, c1))
                if (cr, c1) != full_sequence[-1]:
                    full_sequence.append((cr, c1))

            # แล้วเดิน col (แนวนอน)
            cc = c1
            while cc != c2:
                cc += (1 if c2 > cc else -1)
                visited_cells.add((r2, cc))
                if (r2, cc) != full_sequence[-1]:
                    full_sequence.append((r2, cc))

        cell_sequence = full_sequence

        # ---------- วาดกำแพง: ขอบของ visited ที่ติดกับ non-visited ----------
        # เก็บเป็น set ของ segment ที่ต้องวาด
        # horizontal segment: ('h', row_boundary, col) = เส้นแนวนอนที่ y = min_y + row_boundary * cell_size
        # vertical segment:   ('v', row, col_boundary) = เส้นแนวตั้งที่ x = min_x + col_boundary * cell_size
        wall_segments = set()

        for (r, c) in visited_cells:
            # ขอบบน (NORTH): ถ้าเซลล์ด้านบนไม่ได้ visited
            if (r + 1, c) not in visited_cells:
                wall_segments.add(('h', r + 1, c))
            # ขอบล่าง (SOUTH): ถ้าเซลล์ด้านล่างไม่ได้ visited
            if (r - 1, c) not in visited_cells:
                wall_segments.add(('h', r, c))
            # ขอบขวา (EAST): ถ้าเซลล์ด้านขวาไม่ได้ visited
            if (r, c + 1) not in visited_cells:
                wall_segments.add(('v', r, c + 1))
            # ขอบซ้าย (WEST): ถ้าเซลล์ด้านซ้ายไม่ได้ visited
            if (r, c - 1) not in visited_cells:
                wall_segments.add(('v', r, c))

        # ---------- วาดภาพ ----------
        fig, ax = plt.subplots(figsize=(8, 8))

        # 1. วาดสีพื้นเซลล์ (⬜ ขาวทั้งหมด, เส้นกริดบางๆ แบ่งช่อง)
        for r in range(self.rows):
            for c in range(self.cols):
                cell_x = self.min_x + c * self.cell_size
                cell_y = self.min_y + r * self.cell_size
                color = '#ffffff'
                rect = plt.Rectangle(
                    (cell_x, cell_y), self.cell_size, self.cell_size,
                    facecolor=color, edgecolor='#cccccc', linewidth=0.5
                )
                ax.add_patch(rect)

        # 2. วาดเส้นกำแพงสีดำหนา (➖ Perimeter Walls)
        for seg in wall_segments:
            kind, a, b = seg

            if kind == 'h':
                rb, c_idx = a, b
                if 0 <= rb <= self.rows and 0 <= c_idx < self.cols:
                    wx1 = self.min_x + c_idx * self.cell_size
                    wx2 = self.min_x + (c_idx + 1) * self.cell_size
                    wy = self.min_y + rb * self.cell_size
                    ax.plot([wx1, wx2], [wy, wy],
                            color='black', linewidth=3.5,
                            solid_capstyle='butt', zorder=6)
            else:  # 'v'
                r_idx, cb = a, b
                if 0 <= r_idx < self.rows and 0 <= cb <= self.cols:
                    wx = self.min_x + cb * self.cell_size
                    wy1 = self.min_y + r_idx * self.cell_size
                    wy2 = self.min_y + (r_idx + 1) * self.cell_size
                    ax.plot([wx, wx], [wy1, wy2],
                            color='black', linewidth=3.5,
                            solid_capstyle='butt', zorder=6)

        # 3. วาดเส้นทางเคลื่อนที่ตรงผ่ากลางเซลล์ (🔵 Robot Trajectory)
        if cell_sequence:
            path_xy = [self.grid_to_center_pos(r, c) for (r, c) in cell_sequence]
            px = [p[0] for p in path_xy]
            py = [p[1] for p in path_xy]
            ax.plot(px, py,
                    color='#1e88e5', linewidth=2.0, linestyle='-',
                    label='Robot Trajectory', zorder=7)

        # 4. วาดจุดเริ่มต้น (🟢 Start) และจุดจบ (🔴 Stop) — ใช้พิกัดจริง snap กลางเซลล์
        if cell_sequence:
            s_cx, s_cy = self.grid_to_center_pos(*cell_sequence[0])
            e_cx, e_cy = self.grid_to_center_pos(*cell_sequence[-1])

            ax.plot(s_cx, s_cy, 'o',
                    color='#43a047', markersize=13,
                    markeredgecolor='white', markeredgewidth=1.5,
                    label='Start Point', zorder=9)

            ax.plot(e_cx, e_cy, 'o',
                    color='#e53935', markersize=13,
                    markeredgecolor='white', markeredgewidth=1.5,
                    label='Stop Point', zorder=9)

        # ---------- ตกแต่งกราฟ ----------
        ax.set_xlim(self.min_x, self.max_x)
        ax.set_ylim(self.min_y, self.max_y)
        ax.set_xticks(np.arange(self.min_x, self.max_x + 0.001, self.cell_size))
        ax.set_yticks(np.arange(self.min_y, self.max_y + 0.001, self.cell_size))
        ax.grid(True, color='#bbbbbb', linestyle=':', linewidth=0.8, zorder=0)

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
