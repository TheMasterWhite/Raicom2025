import cv2
import numpy as np
import pyrealsense2 as rs
import time
import serial
import threading
import json
import sys
import signal

# 用户可配置参数
SERIAL_PORT = "/dev/ttyUSB0"  # 串口，根据实际情况修改
BAUDRATE = 115200  # 波特率
ARUCO_ID = 3  # ArUco标记ID
ARUCO_SIZE = 0.025  # ArUco标记尺寸(米)
POSITION_OFFSET = [70, 50, 120]  # 位置偏置 [X, Y, Z](毫米)
ARM_SPEED = 0.25  # 机械臂移动速度

# ------------------ 新增默认姿态参数 ------------------
# 这些参数会随同位置指令一起发送到机械臂，以设置末端执行器姿态
ARM_T = 1.57  # 俯仰角（弧度）
ARM_R = 0.0  # 滚转角（弧度）
ARM_G = 1.08  # 夹爪开合（自定义单位或弧度）
# ------------------------------------------------------

# 坐标转换系数 - 调整这些值可以修正坐标转换误差
X_SCALE = 1.0  # X轴缩放系数
Y_SCALE = 1.0  # Y轴缩放系数
Z_SCALE = 1.0  # Z轴缩放系数

# 调试模式 - 设置为True可以显示更多调试信息
DEBUG_MODE = True


class ArucoArmController:
    def __init__(self):
        # 线程退出标志
        self.running = True

        # 初始化用户配置参数
        self.target_id = ARUCO_ID
        self.aruco_size = ARUCO_SIZE
        self.position_offset = POSITION_OFFSET.copy()

        # 初始化ArUco检测器
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)
        print("初始化ArUco检测器")
        print(f"目标ArUco ID: {self.target_id}, 尺寸: {self.aruco_size}m")
        print(f"位置偏置: X={self.position_offset[0]}mm, Y={self.position_offset[1]}mm, Z={self.position_offset[2]}mm")
        print(f"坐标转换系数: X={X_SCALE}, Y={Y_SCALE}, Z={Z_SCALE}")

        # 相机内参矩阵
        self.camera_matrix = None
        self.dist_coeffs = None

        # 创建对齐对象
        self.align = rs.align(rs.stream.color)

        try:
            # 初始化串口通信 (简化逻辑)
            self.ser = serial.Serial(SERIAL_PORT, baudrate = BAUDRATE, dsrdtr = None)
            self.ser.setRTS(False)
            self.ser.setDTR(False)
            print(f"串口已连接: {SERIAL_PORT}, 波特率: {BAUDRATE}")

            # 启动串口接收线程
            self.serial_thread = threading.Thread(target = self.read_serial)
            self.serial_thread.daemon = True
            self.serial_thread.start()

            # -------------- 发送机械臂初始姿态指令 --------------
            init_pose_cmd = {
                "T": 102,
                "base": -1.51,
                "shoulder": -1.6,
                "elbow": 2.96,
                "wrist": 0,
                "roll": 0,
                "hand": 3.14,
                "spd": 1000,
                "acc": 10,
            }
            self.send_command(init_pose_cmd)
            # ---------------------------------------------------
        except Exception as e:
            print(f"串口初始化失败: {e}")
            print(f"请检查串口 {SERIAL_PORT} 是否可用")
            self.running = False
            return

        # 使用预设的机械臂当前位置（无需发送 105 指令）
        self.arm_position = {
            "x": 150.9632555,
            "y": -0.46315092,
            "z": 49.43023268
        }
        if DEBUG_MODE:
            print(
                f"使用预设机械臂初始位置: "
                f"X={self.arm_position['x']:.1f}, "
                f"Y={self.arm_position['y']:.1f}, "
                f"Z={self.arm_position['z']:.1f}"
            )


    def get_camera_intrinsics(self):
        """获取相机内参"""
        # 获取彩色相机内参
        color_stream = self.profile.get_stream(rs.stream.color)
        intrinsics = color_stream.as_video_stream_profile().get_intrinsics()

        # 转换为OpenCV格式的相机矩阵
        self.camera_matrix = np.array([
            [intrinsics.fx, 0, intrinsics.ppx],
            [0, intrinsics.fy, intrinsics.ppy],
            [0, 0, 1]
        ])

        # 畸变系数 (假设无畸变，因为RealSense已经校正)
        self.dist_coeffs = np.zeros((5, 1))

        print("相机内参矩阵:")
        print(self.camera_matrix)


    def read_serial(self):
        """读取串口数据的线程函数"""
        while self.running:
            try:
                if not self.ser.is_open:
                    time.sleep(0.1)
                    continue

                data = self.ser.readline().decode('utf-8').strip()
                if data:
                    if DEBUG_MODE:
                        print(f"收到: {data}")
                    # 解析机械臂位置反馈
                    if data.startswith('{"T":1051'):
                        try:
                            feedback = json.loads(data)
                            self.arm_position = {
                                "x": feedback.get("x", 0),
                                "y": feedback.get("y", 0),
                                "z": feedback.get("z", 0)
                            }
                            if DEBUG_MODE:
                                print(
                                    f"当前机械臂位置: X={self.arm_position['x']:.1f}, Y={self.arm_position['y']:.1f}, Z={self.arm_position['z']:.1f}")
                        except json.JSONDecodeError:
                            print("解析JSON反馈数据失败")
            except Exception as e:
                if self.running:  # 只在程序正常运行时打印错误
                    print(f"串口读取错误: {e}")
                time.sleep(0.1)


    def send_command(self, command):
        """发送命令到机械臂"""
        try:
            if not self.ser.is_open:
                print("串口未打开，无法发送命令")
                return

            if isinstance(command, dict):
                command = json.dumps(command)
            self.ser.write(command.encode() + b'\n')
            if DEBUG_MODE:
                print(f"发送: {command}")
        except Exception as e:
            print(f"发送命令错误: {e}")


    def get_arm_position(self):
        """获取机械臂当前位置"""
        self.send_command({"T": 105})
        time.sleep(0.5)  # 等待反馈


    def move_arm_to_position(self, x, y, z, t = ARM_T, r = ARM_R, g = ARM_G, speed = None):
        """移动机械臂到指定位置，同时设置姿态参数 t、r、g"""
        if speed is None:
            speed = ARM_SPEED

        command = {
            "T": 104,
            "x": x,
            "y": y,
            "z": z,
            "t": t,
            "r": r,
            "g": g,
            "spd": speed
        }
        self.send_command(command)
        print(
            f"移动机械臂到: X={x:.1f}, Y={y:.1f}, Z={z:.1f}, "
            f"t={t:.2f}, r={r:.2f}, g={g:.2f}"
        )


    def detect_aruco_marker(self, color_image):
        """检测ArUco码"""
        # 转换为灰度图
        gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)

        # 检测ArUco码
        corners, ids, rejected = self.detector.detectMarkers(gray)

        # 如果检测到ArUco码
        if ids is not None and len(ids) > 0:
            # 绘制检测到的ArUco码
            cv2.aruco.drawDetectedMarkers(color_image, corners, ids)

            # 检查是否检测到目标ID
            target_index = np.where(ids == self.target_id)[0]
            if len(target_index) > 0:
                # 获取目标ArUco码的角点
                target_corners = corners[target_index[0]][0]

                # 计算ArUco码中心点
                center_x = np.mean(target_corners[:, 0])
                center_y = np.mean(target_corners[:, 1])

                # 标记ArUco码中心
                cv2.circle(color_image, (int(center_x), int(center_y)), 5, (0, 255, 0), -1)

                # 估计姿态
                objPoints = np.array([[-0.04, -0.04, 0], [0.04, -0.04, 0], [0.04, 0.04, 0], [-0.04, 0.04, 0]])
                objPoints = objPoints * (self.aruco_size / 0.08)  # 根据实际标记尺寸调整

                # 使用solvePnP获取姿态
                success, rvec, tvec = cv2.solvePnP(
                    objPoints, target_corners, self.camera_matrix, self.dist_coeffs)

                if success:
                    # 绘制坐标轴
                    cv2.drawFrameAxes(color_image, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.03)
                    return True, (center_x, center_y), tvec

        return False, None, None


    def get_3d_position(self, depth_frame, pixel_x, pixel_y):
        """获取像素点对应的3D位置"""
        # 获取深度值 (米)
        depth = depth_frame.get_distance(int(pixel_x), int(pixel_y))

        # 使用深度相机内参将像素坐标转换为3D点
        depth_intrinsics = self.profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
        depth_point = rs.rs2_deproject_pixel_to_point(depth_intrinsics, [pixel_x, pixel_y], depth)

        # 如果深度值不可靠（太小或为0），使用周围区域的平均深度
        if depth < 0.1:
            window_size = 5
            depths = []
            for i in range(-window_size, window_size + 1):
                for j in range(-window_size, window_size + 1):
                    px = int(pixel_x) + i
                    py = int(pixel_y) + j
                    if 0 <= px < depth_frame.get_width() and 0 <= py < depth_frame.get_height():
                        d = depth_frame.get_distance(px, py)
                        if d > 0.1:  # 只考虑有效的深度值
                            depths.append(d)

            if depths:
                depth = np.mean(depths)
                depth_point = rs.rs2_deproject_pixel_to_point(depth_intrinsics, [pixel_x, pixel_y], depth)
                if DEBUG_MODE:
                    print(f"使用平均深度: {depth:.3f}m")

        return depth_point


    def camera_to_arm_coordinates(self, camera_coords):
        """
        将相机坐标系转换为机械臂坐标系

        坐标系映射关系:
        - 相机X轴正方向  -> 机械臂Y轴正方向
        - 相机Y轴正方向  -> 机械臂X轴负方向
        - 相机Z轴正方向  -> 机械臂Z轴负方向

        camera_coords: [camera_x, camera_y, camera_z] 单位:米
        返回: [arm_x, arm_y, arm_z] 单位:毫米
        """
        # 根据新的坐标系映射关系
        # 相机X轴正方向  -> 机械臂Y轴正方向
        # 相机Y轴正方向  -> 机械臂X轴负方向
        # 相机Z轴正方向  -> 机械臂Z轴负方向

        camera_x, camera_y, camera_z = camera_coords  # 单位: 米

        # 相机Y 取反后即为机械臂 X
        arm_x_mm = -camera_y * 1000 * X_SCALE

        # 相机X 直接映射到机械臂 Y
        arm_y_mm = -camera_x * 1000 * Y_SCALE

        # 相机Z 取反后即为机械臂 Z
        arm_z_mm = -camera_z * 1000 * Z_SCALE

        return arm_x_mm, arm_y_mm, arm_z_mm


    def calculate_target_position(self, camera_coords):
        """
        计算机械臂目标位置
        流程：
        1. 获取机械臂当前的坐标 self.arm_position["x"], ["y"], ["z"]
        2. 检测aruco在相机坐标系下的坐标 camera_coords
        3. 坐标转换：
           - 相机X轴正方向 → 机械臂Y轴正方向
           - 相机Y轴正方向 → 机械臂Z轴负方向
           - 相机Z轴正方向 → 机械臂X轴正方向
        4. 目标坐标 = 当前机械臂坐标 + 转换后坐标 + 偏置
        """
        current_x = self.arm_position["x"]
        current_y = self.arm_position["y"]
        current_z = self.arm_position["z"]

        # 坐标转换
        delta_x, delta_y, delta_z = self.camera_to_arm_coordinates(camera_coords)

        # 目标坐标 = 当前机械臂坐标 + 转换后坐标 + 偏置
        target_x = current_x + delta_x + self.position_offset[0]
        target_y = current_y + delta_y + self.position_offset[1]
        target_z = current_z + delta_z + self.position_offset[2]

        return target_x, target_y, target_z


    def cleanup(self):
        self.running = False
        # 给线程一些时间退出
        time.sleep(0.5)

        if hasattr(self, 'ser') and self.ser.is_open:
            # 在关闭串口前发送复位指令, 使机械臂回到安全状态
            self.send_command({"T": 100})
            # 等待指令发送完成
            time.sleep(0.1)
            self.ser.close()

        cv2.destroyAllWindows()


    def fold(self):
        command = {
            "T": 102,
            "base": -1.51,
            "shoulder": -1.6,
            "elbow": 2.96,
            "wrist": 0,
            "roll": 0,
            "hand": 3.14,
            "spd": 1000,
            "acc": 10,
        }
        self.send_command(command)
        print("机械臂收起")
        time.sleep(3)


    def line_follow(self):
        command = {
            "T": 102,
            "base": -1.53,
            "shoulder": 1.0,
            "elbow": 1.24,
            "wrist": 0.76,
            "roll": 0,
            "hand": 3.0,
            "spd": 1000,
            "acc": 10
        }
        self.send_command(command)
        print("机械臂展开")
        time.sleep(3)


    def line_follow_hight(self):
        command = {
            "T": 102,
            "base": -1.47,
            "shoulder": 1.4,
            "elbow": 0.15,
            "wrist": 1.57,
            "roll": 0,
            "hand": 3.14,
            "spd": 1000,
            "acc": 10
        }
        self.send_command(command)
        print("机械臂提高")
        time.sleep(3)


    def place(self):
        command = {"T": 102, "base": 0.12, "shoulder": 0.56, "elbow": 1.0, "wrist": 1.20, "roll": 0.1, "hand": 3.14,
                   "spd": 1000, "acc": 10}
        self.send_command(command)
        time.sleep(5)
        command = {"T": 106, "cmd": 1.08, "spd": 1000, "acc": 10}
        self.send_command(command)
        print("放置物资")
        time.sleep(3)


    def pick_main(self, pipe_line):
        if not self.running:
            print("初始化失败，无法运行")
            return

        detection_start = None  # 第一次检测到目标的时间
        moved = False  # 是否已完成抓取动作

        try:
            while self.running:
                # 等待一组帧 (彩色 + 深度)
                try:
                    frames = pipe_line.wait_for_frames(timeout_ms = 1000)
                except Exception as e:
                    print(f"获取相机帧失败: {e}")
                    continue

                aligned_frames = self.align.process(frames)
                depth_frame = aligned_frames.get_depth_frame()
                color_frame = aligned_frames.get_color_frame()
                if not depth_frame or not color_frame:
                    continue

                depth_image = np.asanyarray(depth_frame.get_data())
                color_image = np.asanyarray(color_frame.get_data())

                detected, center, tvec = self.detect_aruco_marker(color_image)
                if detected and center is not None and not moved:
                    pos_3d = (
                        np.squeeze(tvec) if tvec is not None else self.get_3d_position(depth_frame, *center)
                    )
                    target_x, target_y, target_z = self.calculate_target_position(pos_3d)

                    # 调试信息
                    if DEBUG_MODE:
                        print("\n===== 坐标信息 =====")
                        print(
                            f"当前机械臂坐标: X={self.arm_position['x']:.1f}, Y={self.arm_position['y']:.1f}, Z={self.arm_position['z']:.1f}"
                        )
                        print(
                            f"ArUco相机坐标(米): X={pos_3d[0]:.3f}, Y={pos_3d[1]:.3f}, Z={pos_3d[2]:.3f}"
                        )
                        print(f"目标机械臂坐标: X={target_x:.1f}, Y={target_y:.1f}, Z={target_z:.1f}")
                        print("=====================")

                    # 记录第一次检测时间，3 秒后执行抓取
                    if detection_start is None:
                        detection_start = time.time()
                    elif time.time() - detection_start >= 3:
                        # 移动到目标
                        self.move_arm_to_position(target_x, target_y, target_z)
                        time.sleep(3)  # 等待机械臂到位

                        # 夹爪夹紧
                        self.send_command({"T": 106, "cmd": 3.14, "spd": 0, "acc": 10})
                        print("已发送夹取指令")
                        time.sleep(3)  # 夹取完成等待 3 秒

                        # 复位并退出
                        self.send_command({"T": 100})
                        print("已发送复位指令，程序结束")
                        moved = True
                        break
                else:
                    # 如果当前帧未检测到目标，重置计时器
                    detection_start = None

                # 显示彩色与深度图（可选）
                depth_vis = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth_image, alpha = 0.03), cv2.COLORMAP_JET
                )
                cv2.imshow("Color", color_image)
                cv2.imshow("Depth", depth_vis)
                cv2.waitKey(1)  # 仅用于刷新窗口，无键盘控制逻辑
        finally:
            self.cleanup()
