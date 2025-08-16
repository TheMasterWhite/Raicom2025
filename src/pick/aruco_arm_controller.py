import cv2
import numpy as np
import pyrealsense2 as rs
import time
import serial
import threading
import json
import sys
import signal
from src import *

DEBUG = True  # 调试输出开关


class ArucoArmController:
    def __init__(self, CameraPipeline, CameraProfile):
        # 状态变量
        self.running, self.target_id, self.position_offset = True, ARUCO_ID, POSITION_OFFSET[:]
        self.preset_z = PRESET_Z

        # 初始化 RealSense 相机
        self.pipeline = CameraPipeline
        self.config = rs.config()
        try:
            self.profile = CameraProfile
            self.get_camera_intrinsics()
            self.align = rs.align(rs.stream.color)
        except Exception as e:
            print(f"相机初始化失败: {e}")
            self.running = False
            return

        # 初始化串口（机械臂通信）
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUDRATE)
            threading.Thread(target = self.read_serial, daemon = True).start()
            # 复位机械臂到初始姿态
            self.send_command(
                {"T": 102, "base": 0, "shoulder": -0.86, "elbow": 2.54, "wrist": 0.58, "roll": 0, "hand": 1.08,
                 "spd": 0, "acc": 10})
        except Exception as e:
            print(f"串口初始化失败: {e}")
            self.running = False
            self.pipeline.stop()
            return

        # 机械臂当前坐标（初始化为默认值）
        self.arm_position = {"x": 107.74, "y": -0.49, "z": 35.34}

        # 初始化 ArUco 检测器
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),
            cv2.aruco.DetectorParameters()
        )


    def get_camera_intrinsics(self):
        """获取相机内参矩阵"""
        i = self.profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.camera_matrix = np.array([[i.fx, 0, i.ppx], [0, i.fy, i.ppy], [0, 0, 1]])
        self.dist_coeffs = np.zeros((5, 1))
        # if DEBUG: print("相机内参:\n", self.camera_matrix)


    def read_serial(self):
        """读取机械臂串口反馈，更新机械臂位置"""
        while self.running:
            try:
                data = self.ser.readline().decode().strip()
                if data.startswith('{"T":1051'):
                    fb = json.loads(data)
                    self.arm_position = {k: fb.get(k, 0) for k in ("x", "y", "z")}
            except:
                time.sleep(0.1)


    def send_command(self, cmd):
        """发送命令到机械臂"""
        if self.ser.is_open:
            self.ser.write((json.dumps(cmd) if isinstance(cmd, dict) else cmd).encode() + b'\n')


    def detect_aruco(self, img):
        """检测 ArUco 并计算位姿"""
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is not None and self.target_id in ids:
            idx = np.where(ids == self.target_id)[0][0]
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            center = np.mean(corners[idx][0], axis = 0)
            obj = np.array([[-.04, -.04, 0], [.04, -.04, 0], [.04, .04, 0], [-.04, .04, 0]]) * (ARUCO_SIZE / 0.08)
            ok, rvec, tvec = cv2.solvePnP(obj, corners[idx][0], self.camera_matrix, self.dist_coeffs)
            if ok:
                cv2.drawFrameAxes(img, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.03)
                return True, center, np.squeeze(tvec)
        return False, None, None


    def camera_to_arm(self, cam):
        """相机坐标系 → 机械臂坐标系"""
        ax = cam[2] * 1000 * X_SCALE
        ay = -cam[0] * 1000 * Y_SCALE
        if DEBUG: print(f"相机→机械臂: {cam} → {(ax, ay, 0)}")
        return ax, ay, 0


    def calc_target(self, cam_coords, preset_z = None):
        """计算机械臂目标位置"""
        dx, dy, _ = self.camera_to_arm(cam_coords)
        tx = self.arm_position["x"] + dx + self.position_offset[0]
        ty = self.arm_position["y"] + dy + self.position_offset[1]
        tz = self.preset_z
        if DEBUG: print(f"目标坐标: {(tx, ty, tz)}")
        return tx, ty, tz


    def move_arm(self, x, y, z, t = ARM_T, r = ARM_R, g = ARM_G):
        """发送移动指令"""
        self.send_command({"T": 104, "x": x, "y": y, "z": z, "t": t, "r": r, "g": g, "spd": ARM_SPEED})


    def cleanup(self):
        """释放资源"""
        self.running = False
        time.sleep(0.2)
        if hasattr(self, 'ser') and self.ser.is_open:
            self.send_command({"T": 101, "joint": 4, "rad": -0.5, "spd": 0, "acc": 10})
            time.sleep(1)
            self.send_command(
                {"T": 102, "base": 0, "shoulder": -0.93, "elbow": 2.11, "wrist": 0.6, "roll": 0, "hand": 3.14,
                 "spd": 1000, "acc": 10})
            self.ser.close()
        if hasattr(self, 'pipeline'):
            self.pipeline.stop()
        cv2.destroyAllWindows()


    def pick(self):
        """主循环：检测 ArUco → 计算坐标 → 控制机械臂"""
        if not self.running: return

        # 连续检测计数器
        DETECT_FRAMES = 30  # 累计检测帧数阈值
        MISS_FRAMES_MAX = 10  # 连续丢帧最大容忍数
        detect_count = 0
        miss_count = 0
        done = False

        while self.running:
            frames = self.pipeline.wait_for_frames()
            aligned = self.align.process(frames)
            depth_frame, color_frame = aligned.get_depth_frame(), aligned.get_color_frame()
            if not depth_frame or not color_frame: continue

            color_img = np.asanyarray(color_frame.get_data())
            detected, center, tvec = self.detect_aruco(color_img)

            if detected and not done:
                detect_count += 1
                miss_count = 0
            else:
                miss_count += 1
                if miss_count > MISS_FRAMES_MAX:
                    detect_count = 0

            # 当累计检测帧数达到阈值执行夹取
            if detect_count >= DETECT_FRAMES and not done:
                pos3d = tvec if tvec is not None else rs.rs2_deproject_pixel_to_point(
                    self.profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics(),
                    center, depth_frame.get_distance(int(center[0]), int(center[1]))
                )
                tx, ty, tz = self.calc_target(pos3d)

                # 执行抓取动作
                self.send_command(
                    {"T": 102, "base": 0, "shoulder": -0.93, "elbow": 2.11, "wrist": 0.6, "roll": 0, "hand": 1.08,
                     "spd": 1000, "acc": 10})
                time.sleep(3)
                self.move_arm(tx, ty, tz)
                time.sleep(3)
                self.send_command({"T": 106, "cmd": 3.14, "spd": 0, "acc": 100})
                done = True

            cv2.imshow("Aruco", color_img)
            if cv2.waitKey(1) & 0xFF == 27: break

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
    controller.pick()


if __name__ == "__main__":
    main()
