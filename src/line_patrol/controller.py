import time
from src.line_patrol.image_process import compute_line_steering


class LineController:
    def __init__(self, kp = 0.005, kd = 0.001, ki = 0.0001, lateral_k = 0.001):
        self.KP = kp
        self.KD = kd
        self.KI = ki
        self.LATERAL_K = lateral_k

        self.prev_error = 0
        self.integral = 0
        self.last_time = time.time()


    def update(self, frame, forward_speed = 0.30, slow_speed = 0.15, yaw_range = [-8, 8]):
        """
        根据当前帧更新巡线控制信号
        返回: 是否成功检测到线、前进速度、横向移动量、偏航输出
        """
        # 获取当前时间
        current_time = time.time()
        delta_time = current_time - self.last_time
        if delta_time <= 0:
            return False, forward_speed, 0.0, 0.0

        # 检测线并计算偏航输出
        processed_frame, line_center_x, yaw_output = compute_line_steering(frame, yaw_range)

        if line_center_x != -1:  # 如果检测到线
            center_x = frame.shape[1] / 2
            error = line_center_x - center_x

            # PID 控制
            proportional = self.KP * error
            self.integral += self.KI * error * delta_time
            derivative = self.KD * (error - self.prev_error) / delta_time

            # 限制积分项，防止积分饱和
            self.integral = max(-0.5, min(self.integral, 0.5))

            pid_output = -(proportional + self.integral + derivative)
            pid_output = max(-0.5, min(pid_output, 0.5))

            # 根据偏差调整前进速度
            adjusted_forward_speed = forward_speed
            if abs(error) > frame.shape[1] / 6:
                adjusted_forward_speed = slow_speed

            # 计算横向补偿
            lateral_move = self.LATERAL_K * error

            # 更新变量
            self.prev_error = error
            self.last_time = current_time

            return True, adjusted_forward_speed, lateral_move, pid_output
        else:
            # 未检测到线，停止运动
            self.prev_error = 0
            self.integral = 0
            return False, forward_speed, 0.0, 0.0
