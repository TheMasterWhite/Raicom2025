import os
import ast

KP = float(os.environ.get("KP"))
KD = float(os.environ.get("KD"))
KI = float(os.environ.get("KI"))
FORWARD_SPEED = float(os.environ.get("FORWARD_SPEED"))
SLOW_SPEED = float(os.environ.get("SLOW_SPEED"))
YAW_RANGE = ast.literal_eval(os.environ.get("YAW_RANGE"))
LATERAL_K = float(os.environ.get("LATERAL_K"))


# 传入视频帧、中心X坐标和前一次偏差，返回前进速度、横向速度和角速度输出
def get_volocity(Frame, CenterX, PrevError):
    # 计算偏差
    center_x = Frame.shape[1] / 2
    error = CenterX - center_x

    # PID控制
    proportional = KP * error
    integral = KI * error
    derivative = KD * (error - PrevError)
    # 限制积分项，防止积分饱和
    integral = max(-0.5, min(integral, 0.5))
    # 计算PID输出
    pid_output = -(proportional + integral + derivative)  # 负号使机器人转向线
    # 限制输出范围
    # pid_output = max(-0.5, min(pid_output, 0.5))
    pid_output = max(-1, min(pid_output, 1))
    # 根据偏差调整前进速度
    forward_speed = FORWARD_SPEED
    if abs(error) > Frame.shape[1] / 6:
        forward_speed = SLOW_SPEED
    # 计算横向补偿
    lateral_speed = LATERAL_K * error
    return forward_speed, lateral_speed, pid_output, error
