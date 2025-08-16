import yaml
import os

with open(os.path.join(os.path.dirname(os.path.dirname(__file__)), "config.yaml"), "r", encoding = "utf-8") as f:
    config = yaml.safe_load(f)

# 加载配置文件变量
# =================== 基础配置参数 ===================
NETWORK_INTERFACE = str(config["NETWORK_INTERFACE"])
SERIAL_PORT = str(config["SERIAL_PORT"])
PORT_PATH = str(config["PORT_PATH"])
FORWARD_SPEED = float(config["FORWARD_SPEED"])
SLOW_SPEED = float(config["SLOW_SPEED"])
YAW_RANGE = config["YAW_RANGE"]  # list 已原生支持
KP = float(config["KP"])
KD = float(config["KD"])
KI = float(config["KI"])
LATERAL_K = float(config["LATERAL_K"])
ARUCO_STOP_TIME = int(config["ARUCO_STOP_TIME"])
DISPLAY_WINDOW = bool(config["DISPLAY_WINDOW"])
AVOIDANCE_SWITCH_COUNT = int(config["AVOIDANCE_SWITCH_COUNT"])
BLACK_THRESHOLD = int(config["BLACK_THRESHOLD"])

# =================== RealSense 相机参数 ===================
RS_WIDTH = int(config["RS_WIDTH"])
RS_HEIGHT = int(config["RS_HEIGHT"])
RS_FPS = int(config["RS_FPS"])

# =================== 避障传感器参数 ===================
PHASE1_ALIGNMENT_THRESHOLD = int(config["PHASE1_ALIGNMENT_THRESHOLD"])
PHASE2_DISTANCE_THRESHOLD = int(config["PHASE2_DISTANCE_THRESHOLD"])
MIN_SAFE_DISTANCE = int(config["MIN_SAFE_DISTANCE"])
RIGHT_WALL_MAX_DISTANCE1 = int(config["RIGHT_WALL_MAX_DISTANCE1"])
RIGHT_WALL_MIN_DISTANCE1 = int(config["RIGHT_WALL_MIN_DISTANCE1"])
RIGHT_WALL_MAX_DISTANCE2 = int(config["RIGHT_WALL_MAX_DISTANCE2"])
RIGHT_WALL_MIN_DISTANCE2 = int(config["RIGHT_WALL_MIN_DISTANCE2"])
SAMPLE_COUNT = int(config["SAMPLE_COUNT"])
MAX_DEVIATION = float(config["MAX_DEVIATION"])
BUFFER_SIZE = int(config["BUFFER_SIZE"])

# =================== ArUco 参数 ===================
BAUDRATE = int(config["BAUDRATE"])
ARUCO_ID = int(config["ARUCO_ID"])
ARUCO_SIZE = float(config["ARUCO_SIZE"])
POSITION_OFFSET = config["POSITION_OFFSET"]  # list, e.g., [70, 30, 120]
ARM_SPEED = float(config["ARM_SPEED"])

# =================== 机械臂参数 ===================
ARM_T = float(config["ARM_T"])  # 俯仰角
ARM_R = float(config["ARM_R"])  # 滚转角
ARM_G = float(config["ARM_G"])  # 夹爪开合

# =================== 坐标转换系数 ===================
X_SCALE = float(config["X_SCALE"])
Y_SCALE = float(config["Y_SCALE"])
Z_SCALE = float(config["Z_SCALE"])
