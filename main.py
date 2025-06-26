import time
import sys
import cv2
import numpy as np
import pyrealsense2 as rs
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.go2.video.video_client import VideoClient
from line_follower import compute_line_steering
from aruco_detector import detect_aruco_and_check_block
from utils import image_data_to_cv2

# --- 配置参数 ---
NETWORK_INTERFACE = "eth0"  # 根据实际接口名称配置
FORWARD_SPEED = 0.30  # 前进速度 (m/s)
SLOW_SPEED = 0.15    # 转弯时的降低速度 (m/s)
YAW_RANGE = [-8, 8]  # 转弯范围 (度)
KP = 0.005           # 比例控制系数
KD = 0.001           # 微分控制系数
KI = 0.0001          # 积分控制系数
LATERAL_K = 0.001    # 横向移动系数
ARUCO_STOP_TIME = 3  # ArUco标记处停留时间 (秒)
DISPLAY_WINDOW = True  # 是否显示图像窗口

# --- RealSense相机参数 ---
RS_WIDTH = 640       # 相机宽度
RS_HEIGHT = 480      # 相机高度
RS_FPS = 30          # 相机帧率

def initialize_realsense():
    """初始化RealSense D435i相机"""
    print("正在初始化RealSense D435i相机...")
    
    # 创建RealSense管道
    pipeline = rs.pipeline()
    config = rs.config()
    
    # 启用彩色流
    config.enable_stream(rs.stream.color, RS_WIDTH, RS_HEIGHT, rs.format.bgr8, RS_FPS)
    
    # 尝试启动相机
    try:
        pipeline.start(config)
        print("RealSense相机初始化成功")
        return pipeline
    except Exception as e:
        print(f"RealSense相机初始化失败: {e}")
        return None

def get_frame_from_realsense(pipeline):
    """从RealSense相机获取一帧图像"""
    try:
        # 等待一帧数据
        frames = pipeline.wait_for_frames()
        
        # 获取彩色图像
        color_frame = frames.get_color_frame()
        if not color_frame:
            return None
            
        # 将图像转换为numpy数组
        color_image = np.asanyarray(color_frame.get_data())
        return color_image
        
    except Exception as e:
        print(f"获取RealSense图像失败: {e}")
        return None

def main():
    print("启动Go2巡线程序...")
    
    # 检查命令行参数
    global NETWORK_INTERFACE
    if len(sys.argv) > 1:
        NETWORK_INTERFACE = sys.argv[1]
    print(f"使用网络接口: {NETWORK_INTERFACE}")
    
    # 初始化RealSense相机
    rs_pipeline = initialize_realsense()
    if rs_pipeline is None:
        print("无法初始化RealSense相机，程序退出")
        return
    
    try:
        # 初始化DDS通信
        ChannelFactoryInitialize(0, NETWORK_INTERFACE)
        
        # 初始化SportClient
        sport_client = SportClient()
        sport_client.SetTimeout(10.0)
        sport_client.Init()
        
        if DISPLAY_WINDOW:
            cv2.namedWindow("Go2 Line Following", cv2.WINDOW_NORMAL)
        
        # PID控制器变量
        prev_error = 0
        integral = 0
        
        print("开始巡线...")
        try:
            while True:
                # 从RealSense相机获取图像
                frame = get_frame_from_realsense(rs_pipeline)
                if frame is None:
                    print("图像采集错误，跳过...")
                    time.sleep(0.1)
                    continue
                
                # 检测ArUco标记
                aruco_found, marker_id, marker_pos = detect_aruco_and_check_block(frame)
                if aruco_found:
                    print(f"检测到ArUco标记 {marker_id}，位置: {marker_pos}，停止运动...")
                    sport_client.StopMove()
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
                    sport_client.Move(forward_speed, lateral_move, pid_output)
                    print(f"控制: 前进={forward_speed:.3f}, 横向={lateral_move:.3f}, 偏航={pid_output:.3f}")
                    
                    # 保存当前误差用于下一次迭代
                    prev_error = error
                else:
                    # 未检测到线，停止运动
                    print("未检测到线，停止运动")
                    sport_client.StopMove()
                    time.sleep(0.1)
                
                time.sleep(0.5)  # 控制循环频率
                
        except KeyboardInterrupt:
            print("程序被用户中断")
            
        finally:
            # 停止机器人
            sport_client.StopMove()
            
            # 停止RealSense相机流
            if rs_pipeline:
                rs_pipeline.stop()
                print("已停止RealSense相机")
            
            # 关闭图像窗口
            if DISPLAY_WINDOW:
                cv2.destroyAllWindows()
    
    except Exception as e:
        print(f"程序错误: {e}")
        # 清理资源
        if 'sport_client' in locals():
            try:
                sport_client.StopMove()
            except:
                pass
        if 'rs_pipeline' in locals() and rs_pipeline:
            try:
                rs_pipeline.stop()
            except:
                pass

if __name__ == "__main__":
    main() 