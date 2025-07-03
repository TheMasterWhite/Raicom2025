import serial
import time
import re
import numpy as np
import os

#
# 为L形窄拐角的传感器安全距离配置（单位：毫米）
SAFE_DISTANCE = {
    'A': 100,  # 左侧偏后传感器安全距离
    'B': 100,  # 左侧偏前传感器安全距离
    'C': 220,  # 正前方传感器安全距离
    'D': 200,  # 右前方传感器安全距离
    'E': 150,  # 右侧偏前传感器安全距离
    'F': 150  # 右侧偏后传感器安全距离
}

# 传感器数据处理相关参数
SAMPLE_COUNT = int(os.environ.get("SAMPLE_COUNT"))
MAX_DEVIATION = float(os.environ.get("SAMPLE_COUNT"))
BUFFER_SIZE = int(os.environ.get("BUFFER_SIZE"))
# 传感器数据缓存，用于存储历史数据
SENSOR_DATA_BUFFER = {
    'A': [],  # 左侧偏后
    'B': [],  # 左侧偏前
    'C': [],  # 正前方
    'D': [],  # 右前方
    'E': [],  # 右侧偏前
    'F': []  # 右侧偏后
}


# 解析超声波传感器数据，采集多次并去除异常值
def collect_sensor_data(serial_port):
    samples = []

    # 采集多个样本
    for _ in range(SAMPLE_COUNT):
        if serial_port.in_waiting > 0:
            data = serial_port.read(serial_port.in_waiting)
            try:
                decoded = data.decode(errors = 'ignore').strip()
                # 解析单次数据
                sample = parse_single_sample(decoded)
                if sample:  # 如果解析成功
                    samples.append(sample)
            except Exception as e:
                print(f"数据解析错误: {e}")
        time.sleep(0.05)  # 短暂等待，确保有新数据

    # 如果没有采集到有效样本，返回默认值
    if not samples:
        return {
            'A': 9999,  # 正后方
            'B': 9999,  # 左侧偏后方
            'C': 9999,  # 正前方
            'D': 9999,  # 左侧前方
            'E': 9999,  # 右侧前方
            'F': 9999  # 右侧后方
        }

    # 处理采集到的样本
    result = {}
    for sensor in ['A', 'B', 'C', 'D', 'E', 'F']:
        # 提取该传感器的所有样本值
        sensor_samples = [sample.get(sensor, 9999) for sample in samples]

        # 过滤掉明显异常值
        if len(sensor_samples) > 2:  # 至少需要3个样本才能过滤
            # 计算平均值
            mean_value = sum(sensor_samples) / len(sensor_samples)

            # 过滤掉偏差过大的值
            filtered_samples = [s for s in sensor_samples
                                if abs(s - mean_value) / mean_value <= MAX_DEVIATION or mean_value == 0]

            # 如果过滤后还有样本，重新计算平均值
            if filtered_samples:
                final_value = sum(filtered_samples) / len(filtered_samples)
            else:
                final_value = mean_value
        else:
            # 样本太少，直接取平均值
            final_value = sum(sensor_samples) / len(sensor_samples)

        # 更新传感器数据缓存
        SENSOR_DATA_BUFFER[sensor].append(int(final_value))
        if len(SENSOR_DATA_BUFFER[sensor]) > BUFFER_SIZE:
            SENSOR_DATA_BUFFER[sensor].pop(0)

        # 使用缓存中的数据计算平滑后的值
        if SENSOR_DATA_BUFFER[sensor]:
            result[sensor] = int(sum(SENSOR_DATA_BUFFER[sensor]) / len(SENSOR_DATA_BUFFER[sensor]))
        else:
            result[sensor] = int(final_value)

    return result


# 解析单次传感器数据样本
def parse_single_sample(decoded_data):
    # 初始化传感器数据字典
    sensor_data = {
        'A': 9999,  # 正后方
        'B': 9999,  # 左侧偏后方
        'C': 9999,  # 正前方
        'D': 9999,  # 左侧前方
        'E': 9999,  # 右侧前方
        'F': 9999  # 右侧后方
    }

    # 使用正则表达式提取传感器数据
    # 格式如: "A:1450 B:4965 C:5200 D:3250 E:2100 F:3800"
    pattern = r'([A-F]):(\d+)'
    matches = re.findall(pattern, decoded_data)

    if not matches:
        return None  # 没有找到有效数据

    for match in matches:
        sensor_name, value = match
        if sensor_name in sensor_data:
            try:
                sensor_data[sensor_name] = int(value)
            except ValueError:
                pass

    return sensor_data


# 检查所有传感器是否都大于最小安全距离
def all_sensors_safe(sensor_data):
    for sensor, value in sensor_data.items():
        if value < MIN_SAFE_DISTANCE:
            return False
    return True
