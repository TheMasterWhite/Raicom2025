import os
import time
import sys
import cv2
import ast
import numpy as np
from threading import Thread
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.go2.video.video_client import VideoClient
from src.line_patrol.aruco_detector import detect_aruco
from src.line_patrol.image_process import compute_center, initialize_camera, get_frame_from_camera, draw_line
from src.line_patrol.calculate_volocity import get_volocity
from src.utils import movement_control
from dotenv import load_dotenv

# 加载配置文件变量
load_dotenv(".env")
NETWORK_INTERFACE = str(os.environ.get("NETWORK_INTERFACE"))
YAW_RANGE = ast.literal_eval(os.environ.get("YAW_RANGE"))
ARUCO_STOP_TIME = int(os.environ.get("ARUCO_STOP_TIME"))
DISPLAY_WINDOW = bool(os.environ.get("DISPLAY_WINDOW"))


# 用于在独立线程中实时显示视频流
class CameraDisplayer(Thread):

    def __init__(self):
        super().__init__()
        self.running = True


    def run(self):
        while self.running:
            frame = get_frame_from_camera(self.rs_pipeline)

            if frame is not None:
                cv2.imshow("实时画面", frame)
                cv2.waitKey(1)
                time.sleep(0.05)


    def stop(self):
        self.running = False


class MainExecutor:
    # 当前任务状态，停止STOP、巡线LineFollow、避障Avoidance、第一次放置Place1、第二次放置Place2、夹取Pick、上台阶UpStairs
    STATUS = "LineFollow"
    FLAG = False  # 标记是否已完成避障，如果完成未避障找不到线就进入避障状态
    CUR_FRAME = None  # 保存当前帧画面


    # 初始化
    def __init__(self):
        # 检查命令行参数
        if len(sys.argv) > 1:
            global NETWORK_INTERFACE
            NETWORK_INTERFACE = sys.argv[1]
        print(f"使用网络接口: {NETWORK_INTERFACE}")

        # 初始化RealSense相机
        self.rs_pipeline = initialize_camera()
        if self.rs_pipeline is None:
            raise Exception("无法初始化RealSense相机，程序退出")

        # 初始化DDS通信
        ChannelFactoryInitialize(0, NETWORK_INTERFACE)

        # 初始化SportClient
        self.sport_client = SportClient()
        self.sport_client.SetTimeout(10.0)
        self.sport_client.Init()

        if DISPLAY_WINDOW:
            cv2.namedWindow("Camera", cv2.WINDOW_NORMAL)

        # 启动视频显示线程
        self.display_thread = CameraDisplayer(self)
        self.display_thread.start()


    def display_frame(self):
        frame = get_frame_from_camera(self.rs_pipeline)
        if frame is None:
            print("图像采集错误，跳过...")
            return
        cv2.imshow("Camera", frame)
        cv2.waitKey(1)


    # 巡线任务主流程
    def line_follow(self):
        try:
            # 超过n次未检测到线就进入避障状态
            switch_count = int(os.environ.get("AVOIDANCE_SWITCH_COUNT"))
            while True:
                time.sleep(0.5)  # 控制循环频率
                # PID控制器变量
                prev_error = 0
                # 从RealSense相机获取图像
                self.CUR_FRAME = get_frame_from_camera(self.rs_pipeline)
                if self.CUR_FRAME is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测ArUco标记
                is_found, marker_id, marker_pos = detect_aruco(self.CUR_FRAME)
                if is_found:
                    print(f"检测到ArUco标记 {marker_id}，位置: {marker_pos}，停止运动...")
                    self.sport_client.StopMove()
                    if marker_id == 0:
                        self.STATUS = "Place1"
                        return
                    if marker_id == 1:
                        self.STATUS = "Place2"
                        return
                    if marker_id == 2:
                        self.STATUS = "UpStairs"
                        return

                # 检测线并计算转向
                centers, line_center_x, yaw_output = compute_center(self.CUR_FRAME, YAW_RANGE)
                processed_frame = draw_line(self.CUR_FRAME, centers, line_center_x)
                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Camera", processed_frame)
                    cv2.waitKey(1)

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(self.CUR_FRAME,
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
                    switch_count -= 1
                    if switch_count <= 0:
                        if self.FLAG is False:
                            self.STATUS = "Avoidance"
                            return
                        else:
                            self.STATUS = "STOP"
                            return

        except Exception as e:
            print(f"[line_follow]程序异常退出: {e}")
            raise e


    # 避障任务主流程
    def avoidance(self):
        try:
            flag = False  # 用于控制是否需要退出避障任务
            while True:
                if flag == False:
                    break
            print("正在执行避障任务")
            # 向右平移
            vx = 0
            vy = -0.4
            vyaw = 0
            movement_control.move(vx, vy, vyaw, self.sport_client, 1)
            # 向前进入弯道
            vx = 0.5
            vy = 0
            vyaw = 0
            movement_control.move(vx, vy, vyaw, self.sport_client, 3.8)
            # 第一次左转
            vx = 0
            vy = 0
            vyaw = 1
            movement_control.move(vx, vy, vyaw, self.sport_client, 1)
            # 直行
            vx = 0.3
            vy = 0
            vyaw = 0
            movement_control.move(vx, vy, vyaw, self.sport_client, 0.5)
            # 第二次左转
            vx = 0
            vy = 0
            vyaw = 1
            movement_control.move(vx, vy, vyaw, self.sport_client, 1)
            # 直行
            vx = 0.5
            vy = 0
            vyaw = 0
            movement_control.move(vx, vy, vyaw, self.sport_client, 2)
            # 向左平移，对齐黑线
            vx = 0
            vy = 0.3
            vyaw = 0
            movement_control.move(vx, vy, vyaw, self.sport_client, 0.5)
            self.FLAG = True
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[avoidance]程序异常退出: {e}")
            raise e


    # 第一次放置任务主流程
    def place1(self):
        try:
            print("正在执行第一次放置任务")
            self.sport_client.Stretch()
            time.sleep(3)
            forward_time = 10  # 前进时间，时间颗粒度为0.5s
            # 前进巡线阶段
            while True:
                if forward_time <= 0:
                    break
                forward_time -= 0.5
                time.sleep(0.5)  # 控制循环频率
                prev_error = 0
                # 从RealSense相机获取图像
                frame = get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测线并计算转向
                processed_frame, line_center_x, yaw_output = compute_center(frame, YAW_RANGE)

                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Go2 Line Following", processed_frame)

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(processed_frame,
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

            # 放置阶段执行动作
            self.sport_client.Stretch()
            time.sleep(3)
            self.STATUS = "Pick"


        except Exception as e:
            print(f"[place1]程序异常退出: {e}")
            raise e


    # 第二次放置任务主流程
    def place2(self):
        try:
            print("正在执行第二次放置任务")
            forward_time = 10  # 前进时间，时间颗粒度为0.5s
            # 前进巡线阶段
            while True:
                if forward_time <= 0:
                    break
                forward_time -= 0.5
                time.sleep(0.5)  # 控制循环频率
                prev_error = 0
                # 从RealSense相机获取图像
                frame = get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测线并计算转向
                processed_frame, line_center_x, yaw_output = compute_center(frame, YAW_RANGE)

                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Go2 Line Following", processed_frame)

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    forward_speed, lateral_speed, pid_output, error = get_volocity(processed_frame,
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

            # 放置阶段执行动作
            self.sport_client.Stretch()
            time.sleep(3)
            self.STATUS = "LineFollow"

        except Exception as e:
            print(f"[place2]程序异常退出: {e}")
            raise e


    # 夹取任务主流程
    def pick(self):
        try:
            print("正在执行夹取任务")
            # 右转
            vyaw = -1
            movement_control.move(0, 0, vyaw, self.sport_client, 1)
            # 直行
            vx = 0.8
            movement_control.move(vx, 0, 0, self.sport_client, 2)
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[pick]程序异常退出: {e}")
            raise e


    # 上台阶任务主流程
    def up_stairs(self):
        try:
            print("正在执行上台阶任务")
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[up_stairs]程序异常退出: {e}")
            raise e


    # 运行主程序
    def run(self):
        wait_time = 1  # 启动程序之后等待时间
        print(f"多模态巡检主程序已启动，等待{wait_time}秒后启动")
        time.sleep(wait_time)
        try:
            # 向前跳
            # self.sport_client.FrontJump()
            while True:
                # 0.5秒检测一次任务状态
                time.sleep(0.5)
                if self.STATUS == "STOP":
                    print("停止状态")
                    self.sport_client.StopMove()
                elif self.STATUS == "LineFollow":
                    print("执行巡线任务")
                    self.line_follow()
                elif self.STATUS == "Avoidance":
                    print("执行避障任务")
                    self.avoidance()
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


if __name__ == "__main__":
    MainExecutor().run()
