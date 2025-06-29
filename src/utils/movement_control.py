from unitree_sdk2py.go2.sport.sport_client import SportClient
import time


# 移动控制接口，x、y方向线速度、航向角速度、控制客户端与运动时间
def move(XSpeed: float, YSpeed: float, YawSpeed: float, Client: SportClient, Second = -1):
    # 未设置时间
    if Second == -1:
        Client.Move(XSpeed, YSpeed, YawSpeed)
    else:
        # 时间为整数
        if Second >= 1:
            for i in range(int(Second)):
                Client.Move(XSpeed, YSpeed, YawSpeed)
                time.sleep(1)
            if Second % 1 != 0:
                move_time = Second % 1
                Client.Move(XSpeed, YSpeed, YawSpeed)
                time.sleep(move_time)
        # 时间为小于1的浮点数
        else:
            Client.Move(XSpeed, YSpeed, YawSpeed)
            time.sleep(Second)
        Client.StopMove()


# 旋转180度
def turn_round(Client: SportClient):
    for i in range(4):
        Client.Move(0, 0, 1)
        time.sleep(1)


# 左转90度
def turn_left(Client: SportClient):
    for i in range(2):
        Client.Move(0, 0, 1)
        time.sleep(1)


# 右转90度
def turn_right(Client: SportClient):
    for i in range(2):
        Client.Move(0, 0, -1)
        time.sleep(1)
