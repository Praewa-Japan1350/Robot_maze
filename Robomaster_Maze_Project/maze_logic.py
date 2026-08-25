# -*- coding: utf-8 -*-
"""
============================================================================
ไฟล์: maze_logic.py
คำอธิบาย: คลาส MazeSolver สำหรับประมวลผลอัลกอริทึมแก้ปัญหากลางเขาวงกต
           - อัลกอริทึม Wall Follower (กฎมือขวา Right-Hand Rule)
           - เงื่อนไขสำคัญ: การสไลด์/เลี้ยวเข้าทางแยกจะทำงานเมื่อ IR ด้านหลังส่งค่า 0
             (พ้นมุมกำแพงแล้วเท่านั้น) เพื่อป้องกันไม่ให้ส่วนท้ายหุ่นยนต์เกี่ยว/ชนกำแพง
           - ตรวจสอบการถึงจุดเป้าหมาย: ระยะ Euclidean (x,y) < 10 cm และ ToF หน้า < 15 cm
ภาษาคอมเม้นต์: ภาษาไทย
============================================================================
"""

import math
import time

class MazeSolver:
    """
    คลาสสำหรับตัดสินใจและควบคุมสเตตแมชชีนในการเดินเขาวงกต
    """
    # นิยามสถานะการทำงาน
    STATE_IDLE = "IDLE"
    STATE_NAVIGATING = "NAVIGATING"
    STATE_TARGET_REACHED = "TARGET_REACHED"

    def __init__(self, target_x: float, target_y: float):
        """
        :param target_x: พิกัดเป้าหมายแกน X (เมตร)
        :param target_y: พิกัดเป้าหมายแกน Y (เมตร)
        """
        self.target_x = float(target_x)
        self.target_y = float(target_y)
        self.state = self.STATE_IDLE

        # เกณฑ์ระยะทางสำหรับเซนเซอร์
        self.WALL_THRESHOLD_CM = 25.0  # ระยะทางที่ถือว่ามีช่องทางเปิดข้างๆ (> 25 cm ถือเป็นทางเปิดจริง)
        self.FRONT_LIMIT_CM = 20.0     # ระยะเบรกกำแพงด้านหน้า (cm) (เพิ่มระยะเบรกให้ไกลขึ้น)
        self.MOVE_SPEED = 0.20         # ความเร็วเดินหน้า (ลดลงเพื่อไม่ให้ชนก่อนเซนเซอร์อ่านทัน)

        # ระบบจดจำประวัติเส้นทางที่เคยเดินผ่านแล้ว (Visited Grid Cells Memory)
        self.visited_cells = set()
        self.CELL_SIZE = 0.60  # ขนาดช่องกริดเขาวงกต (60 cm)

    def is_target_reached(self, current_x: float, current_y: float, front_tof: float) -> bool:
        """
        ตรวจสอบว่าหุ่นยนต์ถึงเป้าหมายแล้วหรือยัง
        เงื่อนไข:
        1. ระยะทาง Euclidean ทางพิกัด Odometry จาก (current_x, current_y) ถึง (target_x, target_y) น้อยกว่า 10 cm (0.10 m)
        2. เซนเซอร์ ToF ด้านหน้าระยะน้อยกว่า 15 cm (ชน/จ่อเป้าหมาย)
        """
        dx = current_x - self.target_x
        dy = current_y - self.target_y
        euclidean_dist_m = math.sqrt(dx * dx + dy * dy)
        euclidean_dist_cm = euclidean_dist_m * 100.0

        # แสดง Log ข้อมูลการเข้าใกล้เป้าหมาย
        if euclidean_dist_cm < 30.0:
            print(f"[MazeSolver] เข้าใกล้เป้าหมาย: ระยะ Odometry = {euclidean_dist_cm:.1f} cm, ToF หน้า = {front_tof:.1f} cm")

        if euclidean_dist_cm < 10.0 and front_tof < self.FRONT_LIMIT_CM:
            return True
        return False

    def calculate_projected_goal_distance(self, curr_x: float, curr_y: float, target_yaw_deg: float, step_dist: float = 0.60) -> float:
        """
        คำนวณระยะห่าง Euclidean ไปยังเป้าหมาย (target_x, target_y) 
        หากหุ่นยนต์เคลื่อนที่ไปข้างหน้าตามทิศทาง target_yaw_deg เป็นระยะ step_dist (เมตร)
        """
        rad = math.radians(target_yaw_deg)
        # RoboMaster Odometry: 0 deg = +X, 90 deg = +Y, 180/-180 deg = -X, -90/270 deg = -Y
        next_x = curr_x + step_dist * math.cos(rad)
        next_y = curr_y + step_dist * math.sin(rad)
        
        dx = next_x - self.target_x
        dy = next_y - self.target_y
        return math.sqrt(dx * dx + dy * dy)

    def update(self, sensors, robot_controller) -> str:
        """
        อัปเดตสเตตการตัดสินใจเดินเขาวงกตตามกฎมือขวา (Right-Hand Rule)
        และปรับใช้ Goal-Oriented Decision เมื่อทางข้างหน้าตันและมีทางแยกซ้าย-ขวา
        :param sensors: วัตถุ SensorHub
        :param robot_controller: วัตถุ RobotController
        :return: สเตตปัจจุบัน ("NAVIGATING" หรือ "TARGET_REACHED")
        """
        # อ่านค่าเซนเซอร์ล่าสุดผ่าน SensorHub
        sensors.update_sensors()

        front_tof = sensors.get_front_tof()
        sharp_left = sensors.get_sharp_left()
        sharp_right = sensors.get_sharp_right()
        rear_ir_l = sensors.get_rear_ir_left()
        rear_ir_r = sensors.get_rear_ir_right()

        # [Debug] พิมพ์ค่าเซนเซอร์ทุกตัวออกมาดูแบบ Real-time
        print(f"[Sensors Debug] หน้า(ToF)={front_tof:.1f}cm | ขวา(Sharp)={sharp_right:.1f}cm | ซ้าย(Sharp)={sharp_left:.1f}cm | ท้ายขวา(IR)={rear_ir_r} | ท้ายซ้าย(IR)={rear_ir_l}")

        # อ่านพิกัดปัจจุบันจาก Odometry และบันทึกพิกัดช่องกริดในประวัติการเดินทาง
        curr_x, curr_y = robot_controller.get_current_position()
        curr_yaw = robot_controller.get_current_yaw()
        curr_cell = (round(curr_x / self.CELL_SIZE), round(curr_y / self.CELL_SIZE))
        self.visited_cells.add(curr_cell)

        # 1. ตรวจสอบเงื่อนไขการถึงจุดเป้าหมาย
        if self.is_target_reached(curr_x, curr_y, front_tof):
            print("[MazeSolver] *** ภารกิจสำเร็จ: ถึงจุดหมายเรียบร้อยแล้ว! ***")
            self.state = self.STATE_TARGET_REACHED
            robot_controller.stop()
            return self.state

        self.state = self.STATE_NAVIGATING

        # --------------------------------------------------------------------
        # ตรรกะตัดสินใจเดินเขาวงกต (Goal-Oriented & Right-Hand Rule)
        # --------------------------------------------------------------------
        front_blocked = (front_tof <= self.FRONT_LIMIT_CM)
        right_open = (sharp_right > self.WALL_THRESHOLD_CM)
        left_open = (sharp_left > self.WALL_THRESHOLD_CM)

        # คำนวณระยะไปยัง Goal ตามระบบพิกัด ซ้าย (-) และ ขวา (+)
        dist_left = self.calculate_projected_goal_distance(curr_x, curr_y, curr_yaw - 90.0)
        dist_right = self.calculate_projected_goal_distance(curr_x, curr_y, curr_yaw + 90.0)

        # กรณีที่ 1: ทางข้างหน้าตัน! (front_tof <= FRONT_LIMIT_CM)
        if front_blocked:
            robot_controller.stop()

            # 1.1 ถ้าซ้ายและขวาโล่งทั้งคู่ -> คำนึงถึง Goal เป็นหลัก เลือกทิศทางที่ใกล้เป้าหมายที่สุด
            if right_open and left_open:
                print(f"[MazeSolver] ทางหน้าตัน แต่ซ้ายและขวาเปิดโล่งทั้งคู่ -> ตัดสินใจตาม Goal (ระยะไป Goal: ซ้าย={dist_left:.2f}m, ขวา={dist_right:.2f}m)")
                if dist_left < dist_right:
                    print(f" -> เลือกเลี้ยวซ้าย (เข้าใกล้เป้าหมายมากกว่า)")
                    robot_controller._chassis.move(x=0.15, y=0, z=0, xy_speed=0.2).wait_for_completed()
                    robot_controller.turn_left_90()
                    robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                else:
                    print(f" -> เลือกเลี้ยวขวา (เข้าใกล้เป้าหมายมากกว่า/เท่ากันตามกฎมือขวา)")
                    robot_controller._chassis.move(x=0.15, y=0, z=0, xy_speed=0.2).wait_for_completed()
                    robot_controller.turn_right_90()
                    robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()

            # 1.2 ถ้าทางขวาเปิดทางเดียว -> เลี้ยวขวา
            elif right_open and not left_open:
                print(f"[MazeSolver] ทางหน้าตัน ขวาเปิด ซ้ายปิด -> เลี้ยวขวา 90 องศา")
                robot_controller._chassis.move(x=0.15, y=0, z=0, xy_speed=0.2).wait_for_completed()
                robot_controller.turn_right_90()
                robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()

            # 1.3 ถ้าทางซ้ายเปิดทางเดียว -> เลี้ยวซ้าย
            elif left_open and not right_open:
                print(f"[MazeSolver] ทางหน้าตัน ซ้ายเปิด ขวาปิด -> เลี้ยวซ้าย 90 องศา")
                robot_controller._chassis.move(x=0.15, y=0, z=0, xy_speed=0.2).wait_for_completed()
                robot_controller.turn_left_90()
                robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()

            # 1.4 ถ้าเซนเซอร์ข้างยังตรวจไม่พบทางเปิด (เช่น ชนตันทางแคบ/Dead End) -> หมุนตัวมองเช็คทิศทางที่มุ่งสู่ Goal ก่อน
            else:
                print(f"[MazeSolver] ทางหน้าตัน (ToF={front_tof:.1f}cm) -> หมุนเช็คทิศทางที่ใกล้ Goal ก่อน (ซ้าย={dist_left:.2f}m, ขวา={dist_right:.2f}m)")
                if dist_left < dist_right:
                    # เช็คซ้ายก่อน
                    print(f" -> หมุนเช็คทางซ้ายก่อน...")
                    robot_controller.turn_left_90()
                    time.sleep(0.3)
                    sensors.update_sensors()
                    left_path_tof = sensors.get_front_tof()
                    if left_path_tof > self.FRONT_LIMIT_CM:
                        print(f" -> ทางซ้ายเปิดว่าง! (ToF={left_path_tof:.1f}cm) เดินตรงเข้าทางซ้าย")
                        robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                    else:
                        print(f" -> ทางซ้ายตัน (ToF={left_path_tof:.1f}cm)! หมุนกลับไปเช็คทางขวา...")
                        robot_controller.turn_180()
                        time.sleep(0.3)
                        sensors.update_sensors()
                        right_path_tof = sensors.get_front_tof()
                        if right_path_tof > self.FRONT_LIMIT_CM:
                            print(f" -> ทางขวาเปิดว่าง! (ToF={right_path_tof:.1f}cm) เดินตรงเข้าทางขวา")
                            robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                        else:
                            print(f" -> ตันทุกด้าน! หมุนซ้าย 90 องศาเพื่อกลับทางเดิม")
                            robot_controller.turn_left_90()
                else:
                    # เช็คขวาก่อน
                    print(f" -> หมุนเช็คทางขวาก่อน...")
                    robot_controller.turn_right_90()
                    time.sleep(0.3)
                    sensors.update_sensors()
                    right_path_tof = sensors.get_front_tof()
                    if right_path_tof > self.FRONT_LIMIT_CM:
                        print(f" -> ทางขวาเปิดว่าง! (ToF={right_path_tof:.1f}cm) เดินตรงเข้าทางขวา")
                        robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                    else:
                        print(f" -> ทางขวาตัน (ToF={right_path_tof:.1f}cm)! หมุนกลับไปเช็คทางซ้าย...")
                        robot_controller.turn_180()
                        time.sleep(0.3)
                        sensors.update_sensors()
                        left_path_tof = sensors.get_front_tof()
                        if left_path_tof > self.FRONT_LIMIT_CM:
                            print(f" -> ทางซ้ายเปิดว่าง! (ToF={left_path_tof:.1f}cm) เดินตรงเข้าทางซ้าย")
                            robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                        else:
                            print(f" -> ตันทุกด้าน! หมุนขวา 90 องศาเพื่อกลับทางเดิม")
                            robot_controller.turn_right_90()

        # กรณีที่ 2: ทางข้างหน้ายังว่าง (front_tof > FRONT_LIMIT_CM)
        else:
            # 2.1 ถ้าพบทางแยกขวาเปิด และส่วนท้ายพ้นมุมกำแพงแล้ว (rear_ir_r == 0) -> เลี้ยวขวาตามกฎมือขวา
            if right_open:
                if rear_ir_r == 0:
                    print(f"[MazeSolver] พบทางแยกขวาเปิด (Sharp={sharp_right:.1f}cm) และท้ายพ้นมุมแล้ว -> เลี้ยวขวา 90 องศา")
                    robot_controller.stop()
                    robot_controller._chassis.move(x=0.15, y=0, z=0, xy_speed=0.2).wait_for_completed()
                    robot_controller.turn_right_90()
                    robot_controller._chassis.move(x=0.20, y=0, z=0, xy_speed=0.2).wait_for_completed()
                else:
                    # ท้ายยังไม่พ้นมุม -> เดินหน้าประคองต่อ
                    robot_controller.move_forward_with_pid(self.MOVE_SPEED, sharp_left, sharp_right)
            # 2.2 ทางขวามีกำแพงปกติ และข้างหน้าว่าง -> เดินตรงไปข้างหน้าโดยใช้ PID ประคองกึ่งกลาง
            else:
                robot_controller.move_forward_with_pid(self.MOVE_SPEED, sharp_left, sharp_right)

        return self.STATE_NAVIGATING
