from unitree_sdk2py.go2.sport.sport_client import SportClient
import time
from src import *


# 移动控制接口，x、y方向线速度、航向角速度、控制客户端与运动时间
def move(XSpeed: float, YSpeed: float, YawSpeed: float, Client: SportClient, Second = -1):
    # 未设置时间
    if Second == -1:
        Client.Move(XSpeed, YSpeed, YawSpeed)
    else:
        # 时间大于1秒
        if Second >= 1:
            for i in range(int(Second)):
                Client.Move(XSpeed, YSpeed, YawSpeed)
                time.sleep(1)
            # 移动小数时间
            if Second % 1 != 0:
                move_time = Second % 1
                Client.Move(XSpeed, YSpeed, YawSpeed)
                time.sleep(move_time)
        # 时间为小于1的浮点数
        else:
            Client.Move(XSpeed, YSpeed, YawSpeed)
            time.sleep(Second)
        Client.StopMove()


# 控制旋转，时间为正数时顺时针旋转，为负数时逆时针旋转
def turn(Client: SportClient, Second = 0):
    # 判断旋转方向
    if Second < 0:
        yaw_speed = 1
        Second = abs(Second)
    else:
        yaw_speed = -1

    # 未设置时间
    if Second == 0:
        return
    else:
        # 时间为整数
        if Second >= 1:
            for i in range(int(Second)):
                Client.Move(0, 0, yaw_speed)
                time.sleep(1)
            if Second % 1 != 0:
                move_time = Second % 1
                Client.Move(0, 0, yaw_speed)
                time.sleep(move_time)
        # 时间为小于1的浮点数
        else:
            Client.Move(0, 0, yaw_speed)
            time.sleep(Second)
        Client.StopMove()


# 向左旋转180度
def turn_around_left(Client: SportClient):
    for i in range(4):
        Client.Move(0, 0, 1)
        time.sleep(1)


# 向右旋转180度
def turn_around_right(Client: SportClient):
    for i in range(3):
        Client.Move(0, 0, -1)
        time.sleep(1)
    Client.Move(0, 0, -1)
    time.sleep(0.3)
    Client.StopMove()


# 左转90度
def turn_left(Client: SportClient):
    for i in range(2):
        Client.Move(0, 0, 1)
        time.sleep(1)


# 右转90度
def turn_right(Client: SportClient):
    Client.Move(0, 0, -0.75)
    time.sleep(1)
    Client.Move(0, 0, -0.75)
    time.sleep(0.3)
    Client.StopMove()


# 向左转45度
def rotate_45_left(Client: SportClient):
    for i in range(1):
        Client.Move(0, 0, 1)
        time.sleep(1)


# 向右转45度
def rotate_45_right(Client: SportClient):
    for i in range(1):
        Client.Move(0, 0, -1)
        time.sleep(1)
