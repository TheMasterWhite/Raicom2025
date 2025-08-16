import os
import time
import sys
import cv2
import ast
import pyrealsense2 as rs
import serial
import json
import signal
import threading
import numpy as np
from threading import Thread
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.go2.video.video_client import VideoClient
from src import *
from src.line_patrol.aruco_detector import detect_aruco
from src.line_patrol import image_process
from src.line_patrol.calculate_velocity import get_volocity
from src.utils import movement_control
from src.avoidance import process_sensor
from src.pick.aruco_arm_controller import ArucoArmController


class MainExecutor:
    # 当前任务状态，停止STOP、巡线LineFollow、避障Avoidance、第一次放置Place1、第二次放置Place2、夹取Pick、上台阶UpStairs、测试Test
    STATUS = "LineFollow"
    AVOIDANCE_FLAG = False  # 标记是否已完成避障，如果找不到线却完成未避障就进入避障状态
    PICK_FLAG = False  # 标记是否已完成第一次放置夹取动作，如果第二次检测到Aruco码就掉头继续巡线
    UPSTAIRS_FLAG = False  # 标记是否已完成上下楼梯任务，防止在任务过程中就进入终点避障状态
    CAMERA_HIGH_POS = False  # 标记第一段循迹是否已提高相机，如果提高了相机还没有检测到线就进入避障
    LINE_CORRECT_TIME = [-0.2, -0.2, -0.2, 0.6, 0.2, 0.2, 0.2, -0.6]  # 当检测不到线时向左或向右旋转一个角度
    NAVIGATION_PHASE = 1  # 避障阶段
    # 配置串口参数
    SERIAL_PORT = serial.Serial(
        port = PORT_PATH,
        baudrate = 115200,
        bytesize = serial.EIGHTBITS,
        parity = serial.PARITY_NONE,
        stopbits = serial.STOPBITS_ONE,
        timeout = 0.1
    )


    # 初始化
    def __init__(self):
        # 检查命令行参数
        if len(sys.argv) > 1:
            global NETWORK_INTERFACE
            NETWORK_INTERFACE = sys.argv[1]
        print(f"使用网络接口: {NETWORK_INTERFACE}")
        # 初始化DDS通信
        ChannelFactoryInitialize(0, NETWORK_INTERFACE)
        # 初始化SportClient
        self.sport_client = SportClient()
        self.sport_client.SetTimeout(10.0)
        self.sport_client.Init()
        # 初始化MotionSwitcher
        self.motion_switcher = MotionSwitcherClient()
        self.motion_switcher.Init()
        # 初始化机械臂控制器
        self.aruco_arm_controller = ArucoArmController()
        # 初始化RealSense相机
        self.rs_pipeline = image_process.initialize_camera()
        if self.rs_pipeline is None:
            raise Exception("无法初始化RealSense相机，程序退出")
        if DISPLAY_WINDOW:
            cv2.namedWindow("Camera", cv2.WINDOW_NORMAL)


    # 巡线任务主流程
    def line_follow(self):
        try:
            # 超过n次未检测到线就进入避障状态
            switch_count = AVOIDANCE_SWITCH_COUNT
            correct_time = 0  # 修正次数
            while True:
                time.sleep(0.5)  # 控制循环频率
                # PID控制器变量
                prev_error = 0
                # 从RealSense相机获取图像
                frame = image_process.get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测ArUco标记
                is_found, marker_id, marker_pos = detect_aruco(frame)
                if is_found:
                    print(f"检测到ArUco标记 {marker_id}，位置: {marker_pos}，停止运动...")
                    self.sport_client.StopMove()
                    if marker_id == 0:
                        # 第一次检测到零号Aruco码
                        if self.PICK_FLAG is False:
                            print("PICKFLAG is False")
                            movement_control.move(0.5, 0, 0, self.sport_client, 0.3)
                            self.STATUS = "Place1"
                            return
                        # 第二次检测到零号Aruco码，向右转180度继续巡线
                        else:
                            # 转180度
                            print("PICKFLAG is True")
                            movement_control.turn_round_right(self.sport_client)
                    if marker_id == 1:
                        self.STATUS = "Place2"
                        return
                    if marker_id == 2:
                        self.STATUS = "UpStairs"
                        return

                # 检测是否已经到楼梯前面
                color_region = image_process.detect_color_region(frame)
                if color_region == "BLACK":
                    self.STATUS = "UpStairs"
                    return
                # 在终点前面
                elif color_region == "BLUE":
                    # 只有检测到过了楼梯识别到蓝色才进入终点避障
                    if self.UPSTAIRS_FLAG is True:
                        print("检测到终点")
                        movement_control.move(0, 0.5, 0, self.sport_client, 2)
                        movement_control.move(0.5, 0, 0, self.sport_client, 1.8)
                        movement_control.move(0, -0.5, 0, self.sport_client, 2.5)
                        self.STATUS = "STOP"
                        return

                # 检测线并计算转向
                centers, line_center_x, yaw_output = image_process.compute_center(frame, YAW_RANGE)
                processed_frame = image_process.draw_line(frame, centers, line_center_x)
                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Camera", processed_frame)
                    if cv2.waitKey(1) == ord('q'):  # 等待 1ms，并检测是否按下 'q' 键退出
                        break

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(frame,
                                                                                   line_center_x,
                                                                                   prev_error)
                    # 控制运动
                    movement_control.move(XSpeed = forward_speed,
                                          YSpeed = lateral_speed,
                                          YawSpeed = pid_output,
                                          Client = self.sport_client)
                    print(f"控制: 前进={forward_speed:.3f}, 横向={lateral_speed:.3f}, 偏航={pid_output:.3f}")

                    # 保存当前误差用于下一次迭代
                    prev_error = error

                else:
                    # 如果未检测到线
                    print("未检测到线")
                    if self.AVOIDANCE_FLAG is False:
                        if self.CAMERA_HIGH_POS is False:
                            # self.aruco_arm_controller.line_follow_hight()
                            self.CAMERA_HIGH_POS = True
                            continue
                        else:
                            self.STATUS = "Avoidance"
                            return
                    else:
                        # 方向修正完毕之后还没找到线就退出
                        if correct_time >= len(self.LINE_CORRECT_TIME):
                            print("巡线方向修正-后退")
                            movement_control.move(-0.5, 0, 0, self.sport_client, 1)
                            return
                        # 向左和向右修正方向
                        else:
                            print("巡线方向修正-偏转")
                            movement_control.turn(self.sport_client, self.LINE_CORRECT_TIME[correct_time])
                            correct_time += 1

        except Exception as e:
            print(f"[line_follow]程序异常退出: {e}")
            raise e


    # 内圈避障任务主流程
    def avoidance_inside(self):
        try:
            print("正在执行避障任务")
            # self.aruco_arm_controller.fold()
            # 巡线结束后前往避障初始位置， client为持续时间
            self.sport_client.Move(0.59, 0.18, 0.1)
            time.sleep(3)
            self.sport_client.StopMove()
            print("已到达初始位置")
            self.motion_switcher.SelectMode("normal")
            # 获取各方向的距离
            sensor_data = process_sensor.collect_sensor_data(self.SERIAL_PORT)
            front_distance = sensor_data['C']  # 正前方
            left_front_distance = sensor_data['B']  # 左侧偏前方
            right_front_distance = sensor_data['E']  # 右侧前方
            back_distance = sensor_data['D']  # 右前方
            left_back_distance = sensor_data['A']  # 左侧偏后方
            right_back_distance = sensor_data['F']  # 右侧后方

            # 打印传感器数据和当前阶段
            print(f"\n当前导航阶段: {self.NAVIGATION_PHASE}")
            print(f"正前方(C): {front_distance}mm")
            print(f"左前方(B): {left_front_distance}mm")
            print(f"右前方(E): {right_front_distance}mm")
            print(f"右前方（D): {back_distance}mm")
            print(f"左后方(A): {left_back_distance}mm")
            print(f"右后方(F): {right_back_distance}mm")

            # 第一阶段：调整位置，使A和B传感器差值小于阈值
            while self.NAVIGATION_PHASE == 1:
                a = process_sensor.collect_sensor_data(self.SERIAL_PORT)
                left_back_distance = a["A"]
                left_front_distance = a["B"]
                # 计算A和B传感器的差值
                a_b_diff = left_back_distance - left_front_distance
                print(f"A和B传感器差值: {a_b_diff}mm")

                # 根据差值决定转向，但不前进
                if abs(a_b_diff) > PHASE1_ALIGNMENT_THRESHOLD:  # 差值大于阈值
                    # A > B，左后方距离大于左前方距离
                    if a_b_diff > 0:
                        print("左后方距离大于左前方距离，小幅度右转")
                        self.sport_client.Move(0, 0, -0.2)
                        time.sleep(0.3)
                        self.sport_client.StopMove()
                    # A < B，左后方距离小于左前方距离
                    else:
                        print("左后方距离小于左前方距离，小幅度左转")
                        self.sport_client.Move(0, 0, 0.2)
                        time.sleep(0.3)
                        self.sport_client.StopMove()
                else:
                    # 差值小于阈值，位置已调整好
                    print("位置已调整，检查与左侧墙壁的距离")

                    # 计算左侧传感器的平均距离
                    left_avg_distance = (left_back_distance + left_front_distance) / 2
                    print(f"左侧平均距离: {left_avg_distance}mm")

                    # 根据左侧距离决定左右平移
                    if left_avg_distance > LEFT_WALL_MAX_DISTANCE:
                        print(f"左侧距离 {left_avg_distance}mm 大于阈值 {LEFT_WALL_MAX_DISTANCE}mm，向左平移")
                        self.sport_client.Move(0, 0.05, 0)
                        time.sleep(0.3)
                        self.sport_client.StopMove()
                    elif left_avg_distance < LEFT_WALL_MIN_DISTANCE:
                        print(f"左侧距离 {left_avg_distance}mm 小于阈值 {LEFT_WALL_MIN_DISTANCE}mm，向右平移")
                        self.sport_client.Move(0, -0.05, 0)
                        time.sleep(0.3)
                        self.sport_client.StopMove()
                    else:
                        self.NAVIGATION_PHASE = 2
                        print("位置合适，进入第二阶段")
                        break
                        # 左侧距离适中，开始进入下一阶段

            while (self.NAVIGATION_PHASE == 2) and (front_distance > PHASE2_DISTANCE_THRESHOLD):
                a = process_sensor.collect_sensor_data(self.SERIAL_PORT)
                front_distance = a['C']
                print("正在直行")
                movement_control.move(0.1, 0, 0, self.sport_client, 0.3)

            self.NAVIGATION_PHASE = 3
            print("执行第三阶段")
            for i in range(3):
                movement_control.move(0, 0, 1.1, self.sport_client, 0.2)
                movement_control.move(0.2, 0, 0, self.sport_client, 0.3)

            for i in range(3):
                movement_control.move(0, 0, 1, self.sport_client, 0.2)
                movement_control.move(0.1, 0, 0, self.sport_client, 0.3)

            for i in range(3):
                movement_control.move(0.3, 0, 0, self.sport_client, 0.3)

            for i in range(3):
                movement_control.move(0.4, 0, 0.3, self.sport_client, 0.3)

            for i in range(3):
                movement_control.move(-0.1, -0.4, 0, self.sport_client, 0.3)

            self.AVOIDANCE_FLAG = True
            self.STATUS = "LineFollow"
            # self.aruco_arm_controller.line_follow()
            time.sleep(3)
            self.motion_switcher.SelectMode("ai")
        except Exception as e:
            print(f"[avoidance]程序异常退出: {e}")
            raise e


    # 外圈避障任务主流程
    def avoidance_outside(self):

        # 巡线结束后前往避障初始位置
        self.sport_client.Move(0, -0.4, 0)
        time.sleep(2)
        self.sport_client.Move(1.2, 0, 0)
        time.sleep(2)
        self.sport_client.StopMove()
        print("已到达避障初始位置，将开始分阶段导航")

        # 获取各方向的距离
        sensor_data = process_sensor.collect_sensor_data(self.SERIAL_PORT)
        front_distance = sensor_data['C']  # 正前方
        left_front_distance = sensor_data['B']  # 左侧偏前方
        right_front_distance = sensor_data['E']  # 右侧前方
        back_distance = sensor_data['D']  # 右前方
        left_back_distance = sensor_data['A']  # 左侧偏后方
        right_back_distance = sensor_data['F']  # 右侧后方

        # 打印传感器数据和当前阶段
        print(f"\n当前导航阶段: {self.NAVIGATION_PHASE}")
        print(f"正前方(C): {front_distance}mm")
        print(f"左前方(B): {left_front_distance}mm")
        print(f"右前方(E): {right_front_distance}mm")
        print(f"右前方（D): {back_distance}mm")
        print(f"左后方(A): {left_back_distance}mm")
        print(f"右后方(F): {right_back_distance}mm")
        print("分阶段导航程序启动中...")

        # 切换为踏步状态
        self.motion_switcher.SelectMode("ai")
        self.sport_client.ContinuousGait(True)

        # 第一阶段：调整位置并直行
        while self.NAVIGATION_PHASE == 1:
            # 采集传感器数据
            a = process_sensor.collect_sensor_data(self.SERIAL_PORT)
            front_distance = a['C']
            right_back_distance = a["F"]
            right_front_distance = a["E"]

            # 打印传感器数据
            print(f"\n当前导航阶段: {self.NAVIGATION_PHASE}")
            print(f"正前方(C): {front_distance}mm")
            print(f"右前方(E): {right_front_distance}mm")
            print(f"右后方(F): {right_back_distance}mm")

            # 检查是否到达第二阶段距离阈值
            if front_distance <= PHASE2_DISTANCE_THRESHOLD:
                print(f"前方距离{front_distance}mm小于阈值{PHASE2_DISTANCE_THRESHOLD}mm，进入转弯阶段")
                self.NAVIGATION_PHASE = 3
                self.sport_client.StopMove()
                break

            # 计算E和F传感器的差值
            e_f_diff = right_back_distance - right_front_distance
            print(f"E和F传感器差值: {e_f_diff}mm")

            # 计算右侧平均距离
            right_avg_distance = (right_back_distance + right_front_distance) / 2
            print(f"右侧平均距离: {right_avg_distance}mm")

            # 方向调整逻辑
            if abs(e_f_diff) > PHASE1_ALIGNMENT_THRESHOLD:
                if e_f_diff > 0:  # F > E，需要左转
                    print("右后方距离大于右前方距离，小幅度左转")
                    self.sport_client.Move(0.15, 0, 0.1)  # 向前移动的同时左转
                else:  # F < E，需要右转
                    print("右后方距离小于右前方距离，小幅度右转")
                    self.sport_client.Move(0.15, 0, -0.1)  # 向前移动的同时右转
            else:
                # 横向位置调整逻辑
                if right_avg_distance > RIGHT_WALL_MAX_DISTANCE1:
                    print(f"右侧距离 {right_avg_distance}mm 大于阈值 {RIGHT_WALL_MAX_DISTANCE1}mm，向右平移")
                    self.sport_client.Move(0.15, -0.05, 0)  # 向前移动的同时向右平移
                elif right_avg_distance < RIGHT_WALL_MIN_DISTANCE1:
                    print(f"右侧距离 {right_avg_distance}mm 小于阈值 {RIGHT_WALL_MIN_DISTANCE1}mm，向左平移")
                    self.sport_client.Move(0.15, 0.05, 0)  # 向前移动的同时向左平移
                else:
                    print("位置合适，直行前进")
                    self.sport_client.Move(0.15, 0, 0)  # 直行前进

            # 短暂执行后停止，等待下一次调整
            time.sleep(0.3)
            self.sport_client.StopMove()
            time.sleep(0.1)  # 短暂停顿，准备下一次数据采集

        # 第三阶段：转弯
        if self.NAVIGATION_PHASE == 3:
            print("执行第三阶段转弯")
            for i in range(3):
                self.sport_client.Move(0, 0, 1.1)
                time.sleep(0.2)
                self.sport_client.StopMove()

                self.sport_client.Move(0.2, 0, 0.2)
                time.sleep(0.3)
                self.sport_client.StopMove()

            for i in range(4):
                self.sport_client.Move(0, 0, 1)
                time.sleep(0.2)
                self.sport_client.StopMove()

                self.sport_client.Move(0.1, 0, 0)
                time.sleep(0.3)
                self.sport_client.StopMove()

            self.NAVIGATION_PHASE = 4

        # 第四阶段：调整位置
        while self.NAVIGATION_PHASE == 4:
            print("第四阶段：调整位置")
            a = process_sensor.collect_sensor_data(self.SERIAL_PORT)
            right_back_distance = a["F"]
            right_front_distance = a["E"]

            # 计算E和F传感器的差值
            e_f_diff = right_back_distance - right_front_distance
            print(f"E和F传感器差值: {e_f_diff}mm")

            # 计算右侧平均距离
            right_avg_distance = (right_back_distance + right_front_distance) / 2
            print(f"右侧平均距离: {right_avg_distance}mm")

            if abs(e_f_diff) > PHASE1_ALIGNMENT_THRESHOLD:
                if e_f_diff > 0:
                    print("右后方距离大于右前方距离，小幅度左转")
                    self.sport_client.Move(0, 0, 0.2)
                    time.sleep(0.3)
                    self.sport_client.StopMove()
                else:
                    print("右后方距离小于右前方距离，小幅度右转")
                    self.sport_client.Move(0, 0, -0.2)
                    time.sleep(0.3)
                    self.sport_client.StopMove()
            else:
                # 横向位置调整
                if right_avg_distance > RIGHT_WALL_MAX_DISTANCE2:
                    print(f"右侧距离 {right_avg_distance}mm 大于阈值 {RIGHT_WALL_MAX_DISTANCE2}mm，向右平移")
                    self.sport_client.Move(0, -0.05, 0)
                    time.sleep(0.3)
                    self.sport_client.StopMove()
                elif right_avg_distance < RIGHT_WALL_MIN_DISTANCE2:
                    print(f"右侧距离 {right_avg_distance}mm 小于阈值 {RIGHT_WALL_MIN_DISTANCE2}mm，向左平移")
                    self.sport_client.Move(0, 0.05, 0)
                    time.sleep(0.3)
                    self.sport_client.StopMove()
                else:
                    self.NAVIGATION_PHASE = 5
                    print("位置合适，进入第五阶段")

        # 第五阶段：直行
        while self.NAVIGATION_PHASE == 5:
            print("第五阶段：直行")
            for i in range(4):
                self.sport_client.Move(0.6, 0, -0.05)
                time.sleep(0.5)
                self.sport_client.StopMove()
            self.NAVIGATION_PHASE = 6

        # 第六阶段：最终调整
        while self.NAVIGATION_PHASE == 6:
            print("执行第六阶段")
            for i in range(3):
                self.sport_client.Move(0, 0.35, 0)
                time.sleep(0.3)
                self.sport_client.StopMove()
            break


    # 第一次放置任务主流程
    def place1(self):
        try:
            print("正在执行第一次放置任务")
            movement_control.move(0.5, 0, 0, self.sport_client, 0.5)
            forward_time = 8.5  # 前进时间，时间颗粒度为0.5s
            # 前进巡线阶段
            while True:
                if forward_time <= 0:
                    break
                forward_time -= 0.5
                time.sleep(0.5)  # 控制循环频率
                prev_error = 0
                # 从RealSense相机获取图像
                frame = image_process.get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测线并计算转向
                centers, line_center_x, yaw_output = image_process.compute_center(frame, YAW_RANGE)
                processed_frame = image_process.draw_line(frame, centers, line_center_x)
                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Camera", processed_frame)
                    cv2.waitKey(1)

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(frame,
                                                                                   line_center_x,
                                                                                   prev_error)
                    # 控制运动
                    movement_control.move(XSpeed = forward_speed,
                                          YSpeed = lateral_speed,
                                          YawSpeed = pid_output,
                                          Client = self.sport_client)
                    print(f"控制: 前进={forward_speed:.3f}, 横向={lateral_speed:.3f}, 偏航={pid_output:.3f}")

                    # 保存当前误差用于下一次迭代
                    prev_error = error

                else:  # 如果未检测到线
                    print("未检测到线")

            movement_control.move(0, 0.2, 0, self.sport_client, 1)
            # 执行放置动作
            time.sleep(5)
            self.aruco_arm_controller.place()
            self.aruco_arm_controller.fold()


        except Exception as e:
            print(f"[place1]程序异常退出: {e}")
            raise e

        finally:
            self.STATUS = "Pick"
            self.PICK_FLAG = True


    # 第二次放置任务主流程
    def place2(self):
        try:
            print("正在执行第二次放置任务")
            self.STATUS = "LineFollow"
            return

            forward_time = 8.5  # 前进时间，时间颗粒度为0.5s
            # 前进巡线阶段
            while True:
                if forward_time <= 0:
                    break
                forward_time -= 0.5
                time.sleep(0.5)  # 控制循环频率
                prev_error = 0
                # 从RealSense相机获取图像
                frame = image_process.get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测线并计算转向
                centers, line_center_x, yaw_output = image_process.compute_center(frame, YAW_RANGE)
                processed_frame = image_process.draw_line(frame, centers, line_center_x)
                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Camera", processed_frame)
                    cv2.waitKey(1)

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(frame,
                                                                                   line_center_x,
                                                                                   prev_error)
                    # 控制运动
                    movement_control.move(XSpeed = forward_speed,
                                          YSpeed = lateral_speed,
                                          YawSpeed = pid_output,
                                          Client = self.sport_client)
                    print(f"控制: 前进={forward_speed:.3f}, 横向={lateral_speed:.3f}, 偏航={pid_output:.3f}")

                    # 保存当前误差用于下一次迭代
                    prev_error = error

                else:  # 如果未检测到线
                    print("未检测到线")

            # 执行放置动作
            time.sleep(3)

        except Exception as e:
            print(f"[place2]程序异常退出: {e}")
            raise e


    # 夹取任务主流程
    def pick(self):
        try:
            print("正在执行夹取任务")
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[pick]程序异常退出: {e}")
            raise e


    # 上台阶任务主流程
    def up_stairs(self):
        try:
            print("正在执行上台阶任务")
            xVol = 0.5
            movement_control.move(xVol, 0, 0, Client = self.sport_client, Second = 3.6)
            movement_control.turn_left(self.sport_client)
            movement_control.move(xVol, 0, 0, Client = self.sport_client, Second = 2)
            movement_control.move(0, 0, 1, Client = self.sport_client, Second = 1.5)
            self.UPSTAIRS_FLAG = True
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[up_stairs]程序异常退出: {e}")
            raise e


    # 停止状态
    def stop(self):
        while True:
            time.sleep(0.05)
            frame = image_process.get_frame_from_camera(self.rs_pipeline)
            if DISPLAY_WINDOW and frame is not None:
                cv2.imshow("Camera", frame)
                cv2.waitKey(1)


    # 测试程序状态
    def test(self):
        print("test")
        self.aruco_arm_controller.run(self.rs_pipeline)
        # while True:
        #     time.sleep(0.05)
        #     frame = image_process.get_frame_from_camera(self.rs_pipeline)
        #     # 显示处理后的图像
        #     # if DISPLAY_WINDOW and frame is not None:
        #     #     cv2.imshow("Camera", frame)
        #     #     cv2.waitKey(1)
        #
        #     color = image_process.detect_color_region(frame)
        #     if color != "NONE":
        #         print(color)
        #
        #     # 获取图像尺寸
        #     image_bgr = frame
        #     height, width = image_bgr.shape[:2]
        #     # 计算每个框的坐标
        #     box_size = 20
        #     half_width = width // 2
        #
        #     centers = [
        #         (width // 4, height // 2),  # 左侧
        #         (width // 2, height // 2),  # 中间
        #         (3 * width // 4, height // 2),  # 右侧
        #     ]
        #     image_with_rect = image_bgr.copy()
        #     for cx, cy in centers:
        #         x1 = max(0, cx - box_size // 2)
        #         y1 = max(0, cy - box_size // 2)
        #         x2 = min(width, cx + box_size // 2)
        #         y2 = min(height, cy + box_size // 2)
        #         cv2.rectangle(image_with_rect, (x1, y1), (x2, y2), color = (0, 255, 0), thickness = 1)
        #     # 显示带框的图像
        #     cv2.imshow('Camera', image_with_rect)
        #     cv2.waitKey(1)


    # 运行主程序
    def run(self):
        wait_time = 1  # 启动程序之后等待时间
        print(f"多模态巡检主程序已启动，等待{wait_time}秒后启动")
        time.sleep(wait_time)
        try:
            self.motion_switcher.SelectMode("ai")
            time.sleep(1)
            if self.STATUS != "Test":
                movement_control.move(0, 0.5, 0, self.sport_client, 1.5)
                movement_control.move(0.5, 0, 0, self.sport_client, 1.8)
                movement_control.move(0, -0.5, 0, self.sport_client, 2)
                # print("jump")
                # self.sport_client.FrontJump()
            while True:
                # 0.5秒检测一次任务状态
                time.sleep(0.5)
                if self.STATUS == "STOP":
                    print("停止状态")
                    self.sport_client.StopMove()
                    self.stop()
                elif self.STATUS == "LineFollow":
                    print("执行巡线任务")
                    self.line_follow()
                elif self.STATUS == "Avoidance":
                    print("执行避障任务")
                    self.avoidance_outside()
                elif self.STATUS == "Place1":
                    print("执行第一次放置物资任务")
                    self.place1()
                elif self.STATUS == "Place2":
                    print("执行第二次放置物资任务")
                    self.place2()
                elif self.STATUS == "Pick":
                    print("执行夹取物资任务")
                    self.pick()
                elif self.STATUS == "UpStairs":
                    print("执行上台阶任务")
                    self.up_stairs()
                elif self.STATUS == "Test":
                    self.test()
                else:
                    print(f"当前任务状态: {self.STATUS}")

        except Exception as e:
            print(str(e))

        finally:
            # 停止机器人
            self.sport_client.StopMove()
            # 停止RealSense相机流
            if self.rs_pipeline:
                self.rs_pipeline.stop()
                print("已停止RealSense相机")
            # 关闭图像窗口
            if DISPLAY_WINDOW:
                cv2.destroyAllWindows()
            self.motion_switcher.SelectMode("ai")


if __name__ == "__main__":
    MainExecutor().run()
