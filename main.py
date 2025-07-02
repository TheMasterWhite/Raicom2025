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
from src.line_patrol import image_process
from src.line_patrol.calculate_volocity import get_volocity
from src.utils import movement_control
from dotenv import load_dotenv

# 加载配置文件变量
load_dotenv(".env")
NETWORK_INTERFACE = str(os.environ.get("NETWORK_INTERFACE"))
YAW_RANGE = ast.literal_eval(os.environ.get("YAW_RANGE"))
ARUCO_STOP_TIME = int(os.environ.get("ARUCO_STOP_TIME"))
DISPLAY_WINDOW = bool(os.environ.get("DISPLAY_WINDOW"))


class MainExecutor:
    # 当前任务状态，停止STOP、巡线LineFollow、避障Avoidance、第一次放置Place1、第二次放置Place2、夹取Pick、上台阶UpStairs、测试Test
    STATUS = "LineFollow"
    AVOIDANCE_FLAG = True  # 标记是否已完成避障，如果找不到线却完成未避障就进入避障状态
    PICK_FLAG = False  # 标记是否已完成第一次放置夹取动作，如果第二次检测到Aruco码就掉头继续巡线
    LINE_CORRECT_TIME = [-0.2, -0.2, -0.2, 0.6, 0.2, 0.2, 0.2]  # 当检测不到线时向左或向右旋转一个角度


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
            switch_count = int(os.environ.get("AVOIDANCE_SWITCH_COUNT"))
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
                    print("检测到终点")
                    movement_control.move(0, 0.5, 0, self.sport_client, 2)
                    movement_control.move(0.5, 0, 0, self.sport_client, 2)
                    movement_control.move(0, -0.5, 0, self.sport_client, 2)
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
                        self.STATUS = "Avoidance"
                        return
                    else:
                        # 向左和向右修正方向
                        if correct_time >= len(self.LINE_CORRECT_TIME):
                            self.STATUS = "STOP"
                            return
                        # 方向修正完毕之后还没找到线就退出
                        else:
                            movement_control.turn(self.sport_client, self.LINE_CORRECT_TIME[correct_time])
                            correct_time += 1

        except Exception as e:
            print(f"[line_follow]程序异常退出: {e}")
            raise e


    # 避障任务主流程
    def avoidance(self):
        try:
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
            movement_control.move(vx, vy, vyaw, self.sport_client, 3.2)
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
            self.AVOIDANCE_FLAG = True
            self.STATUS = "LineFollow"
        except Exception as e:
            print(f"[avoidance]程序异常退出: {e}")
            raise e


    # 第一次放置任务主流程
    def place1(self):
        try:
            print("正在执行第一次放置任务")
            self.sport_client.Stretch()
            time.sleep(1)
            forward_time = 10  # 前进时间，时间颗粒度为0.5s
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
            self.sport_client.Stretch()
            time.sleep(1)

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
            forward_time = 10  # 前进时间，时间颗粒度为0.5s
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
                processed_frame, line_center_x, yaw_output = image_process.compute_center(frame, YAW_RANGE)

                # 显示处理后的图像
                if DISPLAY_WINDOW and processed_frame is not None:
                    cv2.imshow("Camera", processed_frame)
                    cv2.waitKey(1)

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
            time.sleep(2)
            self.STATUS = "LineFollow"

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
            movement_control.move(xVol, 0, 0, Client = self.sport_client, Second = 2)
            movement_control.turn_left(self.sport_client)
            movement_control.move(xVol, 0, 0, Client = self.sport_client, Second = 2)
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
        while True:
            time.sleep(0.05)
            frame = image_process.get_frame_from_camera(self.rs_pipeline)
            # 显示处理后的图像
            # if DISPLAY_WINDOW and frame is not None:
            #     cv2.imshow("Camera", frame)
            #     cv2.waitKey(1)

            color = image_process.detect_color_region(frame)
            if color != "NONE":
                print(color)

            # 获取图像尺寸
            image_bgr = frame
            height, width = image_bgr.shape[:2]
            # 计算图像中心点
            center_x, center_y = width // 2, height // 2
            # 定义5x5像素的小框的左上角和右下角坐标
            top_left = (center_x - 2, center_y - 2)
            bottom_right = (center_x + 3, center_y + 3)  # OpenCV切片是左闭右开 [start:end)
            # 在原图上绘制矩形框
            image_with_rect = image_bgr.copy()
            cv2.rectangle(image_with_rect, top_left, bottom_right, color = (0, 255, 0), thickness = 1)
            # 转换为HSV颜色空间
            hsv_image = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
            # 提取框内的区域
            roi_hsv = hsv_image[top_left[1]:bottom_right[1], top_left[0]:bottom_right[0]]

            # 计算平均HSV值
            avg_hsv = np.mean(roi_hsv, axis = (0, 1)).astype(int)
            hue, saturation, value = avg_hsv

            # 显示带框的图像
            cv2.imshow('Camera', image_with_rect)
            print(f"框内区域的平均HSV值: Hue={hue}, Saturation={saturation}, Value={value}")
            cv2.waitKey(1)


    # 运行主程序
    def run(self):
        wait_time = 1  # 启动程序之后等待时间
        print(f"多模态巡检主程序已启动，等待{wait_time}秒后启动")
        time.sleep(wait_time)
        try:
            # 向前跳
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


if __name__ == "__main__":
    MainExecutor().run()
