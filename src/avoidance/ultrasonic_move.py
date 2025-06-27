import serial
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.sport.sport_client import SportClient

network_interface = "eth0"  #网络接口名称
def hex_to_decimal(hex_string):
    decimal_value = 0
    hex_string = hex_string.upper()  # 转换为大写以简化处理
    for i, char in enumerate(reversed(hex_string)):
        if char.isdigit():
            decimal_value += int(char) * (16 ** i)
        else:
            decimal_value += (ord(char) - ord('A') + 10) * (16 ** i)
    return decimal_value

# 配置串口参数
serial_port = serial.Serial(
    port="/dev/ttyACM0",  # 串口设备文件
    baudrate=115200,   # 波特率
    bytesize=serial.EIGHTBITS,  # 数据位
    parity=serial.PARITY_NONE,  # 校验位
    stopbits=serial.STOPBITS_ONE  # 停止位
)

# 机器人运动控制类
# 前后、左右、俯仰
class SportModeTest:
    def __init__(self) -> None:
        # Time count
        self.t = 0  # 用于计时的变量，初始化为0
        self.dt = 0.01  # 时间步长，用于控制移动的精度

        # Initial position and yaw
        self.px0 = 0  # 初始位置的x坐标
        self.py0 = 0  # 初始位置的y坐标
        self.yaw0 = 0  # 初始朝向（偏航角）

        # 初始化客户端
        self.client = SportClient()  # 创建SportClient实例
        self.client.SetTimeout(10.0)  # 设置客户端超时时间为10秒
        self.client.Init()  # 初始化客户端

    def GetInitState(self, robot_state: SportModeState_):
        # 获取机器人的初始状态
        self.px0 = robot_state.position[0]  # 从传入的机器人状态中获取x坐标
        self.py0 = robot_state.position[1]  # 从传入的机器人状态中获取y坐标
        self.yaw0 = robot_state.imu_state.rpy[2]  # 从传入的机器人状态中获取偏航角

    def Forward(self):
        # 控制机器人向前移动
        elapsed_time = 1  # 移动持续时间为1秒
        for i in range(int(elapsed_time / self.dt)):
            self.client.Move(0.1, 0, 0)  # 向前移动，速度为0.1m/s，无侧移和偏航
            time.sleep(self.dt)  # 等待时间步长
        self.client.StopMove()  # 停止移动

    def Backward(self):
        # 控制机器人向后移动
        elapsed_time = 1  # 移动持续时间为1秒
        for i in range(int(elapsed_time / self.dt)):
            self.client.Move(-0.1, 0, 0)  # 向后移动，速度为-0.1m/s，无侧移和偏航
            time.sleep(self.dt)  # 等待时间步长
        self.client.StopMove()  # 停止移动

    def Left(self):
        # 控制机器人向左移动
        elapsed_time = 1  # 移动持续时间为1秒
        for i in range(int(elapsed_time / self.dt)):
            self.client.Move(0, 0.1, 0)  # 向左移动，速度为0.1m/s，无前进和偏航
            time.sleep(self.dt)  # 等待时间步长
        self.client.StopMove()  # 停止移动

    def Right(self):
        # 控制机器人向右移动
        elapsed_time = 1  # 移动持续时间为1秒
        for i in range(int(elapsed_time / self.dt)):
            self.client.Move(0, -0.1, 0)  # 向右移动，速度为-0.1m/s，无前进和偏航
            time.sleep(self.dt)  # 等待时间步长
        self.client.StopMove()  # 停止移动

ChannelFactoryInitialize(0,network_interface)
robot = SportModeTest()
# 等待串口初始化
time.sleep(1)

try:
    while True:
        if serial_port.inWaiting() > 0:
            data = serial_port.read(serial_port.inWaiting())  # 读取所有可用数据
            hex_data = data.hex()  # 将字节数据转换为16进制字符串
            decimal_data = hex_to_decimal(hex_data)
            print(f"Received hex data: {hex_data}, Converted to decimal: {decimal_data}")
            #进行避障控制
            if(decimal_data>100):
                robot.Left()
            else:
                robot.Right()

except KeyboardInterrupt:
    print("Exiting Program")
finally:
    serial_port.close() #关闭串口

