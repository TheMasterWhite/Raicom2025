# --- 配置参数 ---
NETWORK_INTERFACE = "eth0"  # 根据实际接口名称配置
FORWARD_SPEED = 0.30  # 前进速度 (m/s)
SLOW_SPEED = 0.15  # 转弯时的降低速度 (m/s)
YAW_RANGE = [-8, 8]  # 转弯范围 (度)
KP = 0.005  # 比例控制系数
KD = 0.001  # 微分控制系数
KI = 0.0001  # 积分控制系数
LATERAL_K = 0.001  # 横向移动系数
ARUCO_STOP_TIME = 3  # ArUco标记处停留时间 (秒)
DISPLAY_WINDOW = True  # 是否显示图像窗口

# --- RealSense相机参数 ---
RS_WIDTH = 640  # 相机宽度
RS_HEIGHT = 480  # 相机高度
RS_FPS = 30  # 相机帧率
