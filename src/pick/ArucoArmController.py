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

        # 初始化RealSense相机
        self.pipeline = rs.pipeline()
        self.config = rs.config()

        # 配置深度和彩色流
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

        try:
            # 启动相机
            self.profile = self.pipeline.start(self.config)

            # 获取相机内参
            self.get_camera_intrinsics()

            # 创建对齐对象
            self.align = rs.align(rs.stream.color)

            # 等待相机稳定
            time.sleep(1)
        except Exception as e:
            print(f"相机初始化失败: {e}")
            self.running = False
            return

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
                "base": -1.53,
                "shoulder": 1.0,
                "elbow": 1.24,
                "wrist": 0.76,
                "roll": 0,
                "hand": 3.0,
                "spd": 0, "acc": 10
            }
            self.send_command(init_pose_cmd)
            # ---------------------------------------------------
        except Exception as e:
            print(f"串口初始化失败: {e}")
            print(f"请检查串口 {SERIAL_PORT} 是否可用")
            self.running = False
            self.pipeline.stop()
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

        if hasattr(self, 'pipeline'):
            self.pipeline.stop()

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
            "spd": 0,
            "acc": 10,
        }
        self.send_command(command)
        print("机械臂收起")


    def line_follow(self):
        command = {
            "T": 102,
            "base": -1.53,
            "shoulder": 1.0,
            "elbow": 1.24,
            "wrist": 0.76,
            "roll": 0,
            "hand": 3.0,
            "spd": 0, "acc": 10
        }
        self.send_command(command)
        print("机械臂展开")


    def pick(self):
        """主循环"""
        global X_SCALE, Y_SCALE, Z_SCALE
        if not self.running:
            print("初始化失败，无法运行")
            return

        try:
            move_to_target = False

            while self.running:
                # 如果当前位置还未获取到真实反馈，等待
                if self.arm_position["x"] == 0 and self.arm_position["y"] == 0 and self.arm_position["z"] == 0:
                    if DEBUG_MODE:
                        print("等待机械臂反馈真实位置...")
                    time.sleep(0.1)
                    continue

                # 等待一组帧 (深度和彩色)
                try:
                    frames = self.pipeline.wait_for_frames(timeout_ms = 1000)
                except Exception as e:
                    print(f"获取相机帧失败: {e}")
                    continue

                # 对齐深度帧到彩色帧
                aligned_frames = self.align.process(frames)
                depth_frame = aligned_frames.get_depth_frame()
                color_frame = aligned_frames.get_color_frame()

                if not depth_frame or not color_frame:
                    continue

                # 转换为numpy数组
                depth_image = np.asanyarray(depth_frame.get_data())
                color_image = np.asanyarray(color_frame.get_data())

                # 检测ArUco码
                detected, center, tvec = self.detect_aruco_marker(color_image)

                if detected and center is not None:
                    # 优先使用 solvePnP 的 tvec（单位米，直接为相机坐标系下的 ArUco 中心）
                    if tvec is not None:
                        position_3d = np.squeeze(tvec)  # 转成一维数组 [x, y, z]
                    else:
                        # 若 tvec 获取失败，再回退到深度图方法
                        position_3d = self.get_3d_position(depth_frame, center[0], center[1])

                    # 计算目标位置
                    target_x, target_y, target_z = self.calculate_target_position(position_3d)

                    # 打印当前机械臂坐标、ArUco在深度相机下的坐标、目标机械臂坐标
                    print("\n===== 坐标信息 =====")
                    print(
                        f"当前机械臂坐标: X={self.arm_position['x']:.1f}, Y={self.arm_position['y']:.1f}, Z={self.arm_position['z']:.1f}")
                    print(
                        f"ArUco在相机坐标系下的坐标(米): X={position_3d[0]:.3f}, Y={position_3d[1]:.3f}, Z={position_3d[2]:.3f}")
                    # 按新的映射关系打印坐标增量
                    delta_x_mm = -position_3d[1] * 1000 * X_SCALE
                    delta_y_mm = position_3d[0] * 1000 * Y_SCALE
                    delta_z_mm = -position_3d[2] * 1000 * Z_SCALE

                    print(f"转换后的坐标增量(毫米): X={delta_x_mm:.1f}, Y={delta_y_mm:.1f}, Z={delta_z_mm:.1f}")
                    print(f"目标机械臂坐标: X={target_x:.1f}, Y={target_y:.1f}, Z={target_z:.1f}")
                    print("=====================")

                    # 显示信息到图像上
                    camera_info = f"相机: X={position_3d[0]:.3f}m, Y={position_3d[1]:.3f}m, Z={position_3d[2]:.3f}m"
                    current_info = f"当前: X={self.arm_position['x']:.1f}, Y={self.arm_position['y']:.1f}, Z={self.arm_position['z']:.1f}"
                    target_info = f"目标: X={target_x:.1f}, Y={target_y:.1f}, Z={target_z:.1f}"

                    cv2.putText(color_image, camera_info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    cv2.putText(color_image, current_info, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    cv2.putText(color_image, target_info, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                    # 如果按下'm'键，移动机械臂到目标位置
                    if move_to_target:
                        self.move_arm_to_position(target_x, target_y, target_z)

                        # ---------------- 发送夹爪夹紧指令 ----------------
                        # 当机械臂移动到目标位置后, 额外发送 T=106 指令以夹紧夹爪
                        # cmd 数值 3.14 为夹紧动作, spd 与 acc 设为 0 表示使用默认速度/加速度
                        self.send_command({
                            "T": 106,
                            "cmd": 3.14,
                            "spd": 0,
                            "acc": 100
                        })
                        # --------------------------------------------------

                        move_to_target = False
                        time.sleep(1)  # 等待移动完成
                else:
                    cv2.putText(color_image, f"未检测到ArUco ID {self.target_id}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                                0.6, (0, 0, 255), 2)

                # 创建深度可视化图像
                depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha = 0.03), cv2.COLORMAP_JET)

                # 显示图像
                cv2.imshow("Color", color_image)
                cv2.imshow("Depth", depth_colormap)

                # 键盘控制
                key = cv2.waitKey(1)
                if key == 27:  # ESC
                    break
                elif key == ord('m'):  # 按'm'移动到目标位置
                    move_to_target = True
                elif key == ord('p'):  # 按'p'获取当前机械臂位置
                    self.get_arm_position()
                elif key == ord('o'):  # 按'o'设置偏置
                    try:
                        x_offset = float(input("输入X轴偏置(mm): "))
                        y_offset = float(input("输入Y轴偏置(mm): "))
                        z_offset = float(input("输入Z轴偏置(mm): "))
                        self.position_offset = [x_offset, y_offset, z_offset]
                        print(f"位置偏置已设置为: X={x_offset}mm, Y={y_offset}mm, Z={z_offset}mm")
                    except ValueError:
                        print("输入无效，请输入数字")
                elif key == ord('s'):  # 按's'调整缩放系数
                    try:
                        X_SCALE = float(input(f"输入X轴缩放系数(当前{X_SCALE}): ") or X_SCALE)
                        Y_SCALE = float(input(f"输入Y轴缩放系数(当前{Y_SCALE}): ") or Y_SCALE)
                        Z_SCALE = float(input(f"输入Z轴缩放系数(当前{Z_SCALE}): ") or Z_SCALE)
                        print(f"缩放系数已设置为: X={X_SCALE}, Y={Y_SCALE}, Z={Z_SCALE}")
                    except ValueError:
                        print("输入无效，请输入数字")

        finally:
            self.cleanup()


def signal_handler(sig, frame):
    global controller
    if controller:
        controller.cleanup()
    sys.exit(0)


# 全局控制器实例，用于信号处理
controller = None


def main():
    # 注册信号处理器
    signal.signal(signal.SIGINT, signal_handler)

    # 创建并运行控制器
    global controller
    controller = ArucoArmController()
    controller.run()


if __name__ == "__main__":
    main()
