import yaml
import os

with open(os.path.join(os.path.dirname(os.path.dirname(__file__)), "config.yaml"), "r", encoding = "utf-8") as f:
    config = yaml.safe_load(f)

# 加载配置文件变量
# =================== 基础配置参数 ===================
NETWORK_INTERFACE = str(config["NETWORK_INTERFACE"])  # 网络串口
SERIAL_PORT = str(config["SERIAL_PORT"])  # 摄像头串口
PORT_PATH = str(config["PORT_PATH"])  # 传感器串口
FORWARD_SPEED = float(config["FORWARD_SPEED"])  # 巡线最大前进速度 (m/s)
SLOW_SPEED = float(config["SLOW_SPEED"])  # 巡线时转弯时的降低速度 (m/s)
YAW_RANGE = config["YAW_RANGE"]  # 巡线时允许的转弯范围 (度)
KP = float(config["KP"])  # 比例控制系数
KD = float(config["KD"])  # 微分控制系数
KI = float(config["KI"])  # 积分控制系数
LATERAL_K = float(config["LATERAL_K"])  # 横向移动系数
ARUCO_STOP_TIME = int(config["ARUCO_STOP_TIME"])  # ArUco标记处停留时间 (秒)
DISPLAY_WINDOW = bool(config["DISPLAY_WINDOW"])  # 是否显示图像窗口
AVOIDANCE_SWITCH_COUNT = int(config["AVOIDANCE_SWITCH_COUNT"])  # 当n次未检测到线时，切换避障模式
BLACK_THRESHOLD = int(config["BLACK_THRESHOLD"])  # 检测楼梯的颜色阈值
# =================== RealSense 相机参数 ===================
RS_WIDTH = int(config["RS_WIDTH"])  # 相机宽度
RS_HEIGHT = int(config["RS_HEIGHT"])  # 相机高度
RS_FPS = int(config["RS_FPS"])  # 相机帧率
# =================== 避障传感器参数 ===================
PHASE1_ALIGNMENT_THRESHOLD = int(config["PHASE1_ALIGNMENT_THRESHOLD"])  # 第一阶段E和F传感器差值阈值
PHASE2_DISTANCE_THRESHOLD = int(config["PHASE2_DISTANCE_THRESHOLD"])  # 第二阶段C传感器距离阈值
MIN_SAFE_DISTANCE = int(config["MIN_SAFE_DISTANCE"])  # 所有传感器的最小安全距离
RIGHT_WALL_MAX_DISTANCE1 = int(config["RIGHT_WALL_MAX_DISTANCE1"])  # 右侧墙壁一阶段最大距离阈值
RIGHT_WALL_MIN_DISTANCE1 = int(config["RIGHT_WALL_MIN_DISTANCE1"])  # 右侧墙壁一阶段最小距离阈值
RIGHT_WALL_MAX_DISTANCE2 = int(config["RIGHT_WALL_MAX_DISTANCE2"])  # 右侧墙壁二阶段最大距离阈值
RIGHT_WALL_MIN_DISTANCE2 = int(config["RIGHT_WALL_MIN_DISTANCE2"])  # 右侧墙壁二阶段最小距离阈值
SAMPLE_COUNT = int(config["SAMPLE_COUNT"])  # 每次采集的样本数
MAX_DEVIATION = float(config["MAX_DEVIATION"])  # 最大偏差比例，超过此偏差的数据将被视为异常值
BUFFER_SIZE = int(config["BUFFER_SIZE"])  # 传感器缓冲区大小
# =================== ArUco 参数 ===================
BAUDRATE = int(config["BAUDRATE"])  # 波特率
ARUCO_ID = int(config["ARUCO_ID"])  # ArUco标记ID
ARUCO_SIZE = float(config["ARUCO_SIZE"])  # ArUco标记尺寸(米)
POSITION_OFFSET = config["POSITION_OFFSET"]  # 位置偏置 [X, Y, Z](毫米)
# =================== 机械臂参数 ===================
ARM_T = float(config["ARM_T"])  # 俯仰角
ARM_R = float(config["ARM_R"])  # 滚转角
ARM_G = float(config["ARM_G"])  # 夹爪开合
PRESET_Z = int(config["PRESET_Z"])  # 预设Z高度
ARM_SPEED = float(config["ARM_SPEED"])  # 机械臂移动速度
# =================== 坐标转换系数 ===================
X_SCALE = float(config["X_SCALE"])  # X轴缩放系数
Y_SCALE = float(config["Y_SCALE"])  # Y轴缩放系数
Z_SCALE = float(config["Z_SCALE"])  # Z轴缩放系数
