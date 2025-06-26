import os
import time
import sys
import cv2
import ast
import numpy as np
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.go2.video.video_client import VideoClient
from src.line_patrol.aruco_detector import detect_aruco_and_check_block
from src.line_patrol.image_process import compute_line_steering, initialize_camera, get_frame_from_camera
from dotenv import load_dotenv

# 加载配置文件变量
load_dotenv(".env")
NETWORK_INTERFACE = str(os.environ.get("NETWORK_INTERFACE"))
FORWARD_SPEED = float(os.environ.get("FORWARD_SPEED"))
SLOW_SPEED = float(os.environ.get("SLOW_SPEED"))
YAW_RANGE = ast.literal_eval(os.environ.get("YAW_RANGE"))
KP = float(os.environ.get("KP"))
KD = float(os.environ.get("KD"))
KI = float(os.environ.get("KI"))
LATERAL_K = float(os.environ.get("LATERAL_K"))
ARUCO_STOP_TIME = int(os.environ.get("ARUCO_STOP_TIME"))
DISPLAY_WINDOW = bool(os.environ.get("DISPLAY_WINDOW"))


class MainExecutor:
    STATUS = "LineFollow"  # 当前任务状态，还有巡线LineFollow、避障Avoidance、放置Place、夹取Pick、上台阶UpStairs


    # 初始化
    def __init__(self):
        # 检查命令行参数
        if len(sys.argv) > 1:
            global NETWORK_INTERFACE
            NETWORK_INTERFACE = sys.argv[1]
        print(f"使用网络接口: {NETWORK_INTERFACE}")

        # 初始化RealSense相机
        self.rs_pipeline = initialize_camera()
        print(self.rs_pipeline)
        if self.rs_pipeline is None:
            raise Exception("无法初始化RealSense相机，程序退出")

        # 初始化DDS通信
        ChannelFactoryInitialize(0, NETWORK_INTERFACE)

        # 初始化SportClient
        self.sport_client = SportClient()
        self.sport_client.SetTimeout(10.0)
        self.sport_client.Init()

        if DISPLAY_WINDOW:
            cv2.namedWindow("Go2 Line Following", cv2.WINDOW_NORMAL)


    # 巡线任务主流程
    def line_follow(self):
        try:
            while True:
                time.sleep(0.5)  # 控制循环频率
                # PID控制器变量
                prev_error = 0
                integral = 0
                # 从RealSense相机获取图像
                frame = get_frame_from_camera(self.rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue

                # 检测ArUco标记
                aruco_found, marker_id, marker_pos = detect_aruco_and_check_block(frame)
                if aruco_found:
                    print(f"检测到ArUco标记 {marker_id}，位置: {marker_pos}，停止运动...")
                    self.sport_client.StopMove()
                    # 在此处执行任务（例如拾取、放下等）
                    time.sleep(ARUCO_STOP_TIME)
                    continue  # 可选择在任务后继续巡线

                # 检测线并计算转向
                processed_frame, line_center_x, yaw_output = compute_line_steering(frame, YAW_RANGE)

                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Go2 Line Following", processed_frame)
                    key = cv2.waitKey(1) & 0xFF
                    if key == 27 or key == ord('q'):  # ESC或q键退出
                        break

                # 根据线位置计算控制输出
                if line_center_x != -1:  # 如果检测到线
                    # 计算偏差
                    center_x = frame.shape[1] / 2
                    error = line_center_x - center_x

                    # PID控制
                    proportional = KP * error
                    integral += KI * error
                    derivative = KD * (error - prev_error)

                    # 限制积分项，防止积分饱和
                    integral = max(-0.5, min(integral, 0.5))

                    # 计算PID输出
                    pid_output = -(proportional + integral + derivative)  # 负号使机器人转向线

                    # 限制输出范围
                    pid_output = max(-0.5, min(pid_output, 0.5))

                    # 根据偏差调整前进速度
                    forward_speed = FORWARD_SPEED
                    if abs(error) > frame.shape[1] / 6:
                        forward_speed = SLOW_SPEED

                    # 计算横向补偿
                    lateral_move = LATERAL_K * error

                    # 使用高层Move接口控制机器人运动
                    self.sport_client.Move(forward_speed, lateral_move, pid_output)
                    print(f"控制: 前进={forward_speed:.3f}, 横向={lateral_move:.3f}, 偏航={pid_output:.3f}")

                    # 保存当前误差用于下一次迭代
                    prev_error = error
                else:
                    # 未检测到线，停止运动
                    print("未检测到线，停止运动")
                    self.sport_client.StopMove()

        except Exception as e:
            print(f"[line_follow]程序异常退出: {e}")
            raise e


    # 避障任务主流程
    def avoidance(self):
        pass


    # 放置任务主流程
    def place(self):
        pass


    # 夹取任务主流程
    def pick(self):
        pass


    # 上台阶任务主流程
    def up_stairs(self):
        pass


    # 运行主程序
    def run(self):
        wait_time = 1  # 启动程序之后等待时间
        print(f"多模态巡检主程序已启动，等待{wait_time}秒后启动")
        time.sleep(wait_time)
        try:
            while True:
                # 0.5秒检测一次任务状态
                time.sleep(0.5)
                if self.STATUS == "STOP":
                    self.sport_client.StopMove()
                elif self.STATUS == "LineFollow":
                    print("执行巡线任务")
                    self.line_follow()
                elif self.STATUS == "Avoidance":
                    print("执行避障任务")
                elif self.STATUS == "Place":
                    print("执行放置物资任务")
                elif self.STATUS == "Pick":
                    print("执行夹取物资任务")
                elif self.STATUS == "UpStairs":
                    print("执行上台阶任务")
                else:
                    print(f"当前任务状态: {self.STATUS}")
                    time.sleep(1)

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
