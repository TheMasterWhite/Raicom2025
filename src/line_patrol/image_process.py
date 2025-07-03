import cv2
import numpy as np
import math
import pyrealsense2 as rs
import os

# 定义颜色阈值
color_thresholds = {
    'black': {
        'min': [0, 0, 100],
        'max': [80, 255, 200]
    }
}

# 定义ROI区域和权重
roi = [  # [ROI, weight]
    (290, 320, 0, 640, 0.1),
    (330, 360, 0, 640, 0.3),
    (370, 400, 0, 640, 0.6)
]

roi_h1 = roi[0][0]
roi_h2 = roi[1][0] - roi[0][0]
roi_h3 = roi[2][0] - roi[1][0]

roi_h_list = [roi_h1, roi_h2, roi_h3]

size = (640, 480)
RS_WIDTH = int(os.environ.get("RS_WIDTH"))
RS_HEIGHT = int(os.environ.get("RS_HEIGHT"))
RS_FPS = int(os.environ.get("RS_FPS"))
BLACK_THRESHOLD = int(os.environ.get("BLACK_THRESHOLD"))


# 线性映射函数
def val_map(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


# 找出面积最大的轮廓
def getAreaMaxContour(contours):
    contour_area_temp = 0
    contour_area_max = 0
    area_max_contour = None

    for c in contours:  # 历遍所有轮廓
        contour_area_temp = math.fabs(cv2.contourArea(c))  # 计算轮廓面积
        if contour_area_temp > contour_area_max:
            contour_area_max = contour_area_temp
            if contour_area_temp > 50:  # 只有在面积大于50时，最大面积的轮廓才是有效的，以过滤干扰
                area_max_contour = c

    return area_max_contour, contour_area_max  # 返回最大的轮廓


# 在帧上绘制中心点
def draw_line(Frame, Centers, CenterX):
    drawed_frame = Frame.copy()
    img_h, _ = Frame.shape[:2]

    for center_x, center_y in Centers:
        cv2.circle(drawed_frame, (int(center_x), int(center_y)), 5, (0, 0, 255), -1)

    if CenterX != -1:
        cv2.circle(drawed_frame, (CenterX, int(img_h / 2)), 10, (0, 255, 255), -1)

    return drawed_frame


def detect_line(frame):
    """
    使用改进的巡线算法检测黑线，返回线的中心位置
    如果没有检测到线，则返回-1
    """
    img_h, img_w = frame.shape[:2]
    center_ = []
    centroid_x_sum = 0
    weight_sum = 0
    line_center_x = -1

    # 调整图像大小
    frame_resize = cv2.resize(frame, size, interpolation = cv2.INTER_NEAREST)
    frame_gb = cv2.GaussianBlur(frame_resize, (3, 3), 3)

    n = 0
    for r in roi:
        roi_h = roi_h_list[n]
        n += 1
        blobs = frame_gb[r[0]:r[1], r[2]:r[3]]
        frame_lab = cv2.cvtColor(blobs, cv2.COLOR_BGR2LAB)

        # 使用颜色阈值提取黑色区域
        min_val = tuple(color_thresholds['black']['min'])
        max_val = tuple(color_thresholds['black']['max'])
        frame_mask = cv2.inRange(frame_lab, min_val, max_val)
        eroded = cv2.erode(frame_mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

        # 忽略两侧区域
        dilated[:, 0:160] = 0
        dilated[:, 480:640] = 0

        # 查找轮廓
        cnts = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
        cnt_large, area = getAreaMaxContour(cnts)

        if cnt_large is not None:
            rect = cv2.minAreaRect(cnt_large)
            box = np.int0(cv2.boxPoints(rect))

            # 调整坐标到原始尺寸
            for i in range(4):
                box[i, 1] = box[i, 1] + (n - 1) * roi_h + roi[0][0]
                box[i, 1] = int(val_map(box[i, 1], 0, size[1], 0, img_h))
            for i in range(4):
                box[i, 0] = int(val_map(box[i, 0], 0, size[0], 0, img_w))

            pt1_x, pt1_y = box[0, 0], box[0, 1]
            pt3_x, pt3_y = box[2, 0], box[2, 1]
            center_x, center_y = (pt1_x + pt3_x) / 2, (pt1_y + pt3_y) / 2
            center_.append([center_x, center_y])

            centroid_x_sum += center_x * r[4]
            weight_sum += r[4]

    if weight_sum != 0:
        line_center_x = int(centroid_x_sum / weight_sum)

    return center_, line_center_x


def compute_center(frame, yaw_range = [-8, 8]):
    try:
        """
            检测黑线并计算转向偏移量
            返回：线中心位置、偏航输出值（角度）
        """
        img_h, img_w = frame.shape[:2]
        center_x = img_w / 2  # 图像中心

        # 检测黑线
        centers, line_center_x = detect_line(frame)

        # 计算偏航输出
        if line_center_x == -1:  # 如果没有检测到线
            yaw_output = 0
        elif abs(line_center_x - center_x) < 10:  # 如果线在中心附近，不需要转向
            yaw_output = 0
        elif abs(line_center_x - center_x) < img_w / 6:  # 根据偏离程度计算转向角度
            yaw_output = math.copysign(1, line_center_x - center_x) + val_map(line_center_x - center_x, -img_w / 6,
                                                                              img_w / 6, yaw_range[0] + 1,
                                                                              yaw_range[1] - 1)
        else:  # 如果线偏离较大，使用最大转向角度
            yaw_output = math.copysign(yaw_range[1], line_center_x - center_x)

        return centers, line_center_x, yaw_output
    except Exception as e:
        print(f"[compute_center]计算偏航输出失败: {e}")
        raise e


def initialize_camera():
    try:
        """初始化RealSense D435i相机"""
        print("正在初始化RealSense D435i相机...")

        # 创建RealSense管道
        pipeline = rs.pipeline()
        config = rs.config()

        # 启用彩色流
        config.enable_stream(rs.stream.color, RS_WIDTH, RS_HEIGHT, rs.format.bgr8, RS_FPS)

        # 尝试启动相机
        pipeline.start(config)
        print("RealSense相机初始化成功")
        return pipeline
    except Exception as e:
        print(f"[initialize_camera]RealSense相机初始化失败: {e}")
        raise e


def get_frame_from_camera(pipeline):
    try:
        """从RealSense相机获取一帧图像"""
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
        print(f"[get_frame_from_camera]获取RealSense图像失败: {e}")
        raise e


# 检查是否在楼梯前面
def check_stair(Image):
    if len(Image.shape) == 3 and Image.shape[2] == 3:
        gray = np.dot(Image[..., :3], [0.299, 0.587, 0.114])
    else:
        raise ValueError("不支持的图片格式，需要3通道RGB图像.")

    # 获取图像高度，取上半部分
    height, width = gray.shape
    upper_half = gray[:height // 2, :]

    # 统计黑色像素数量（小于等于阈值）
    total_pixels = upper_half.size
    black_pixels = np.sum(upper_half <= BLACK_THRESHOLD)

    # 计算比例
    black_ratio = black_pixels / total_pixels

    if black_ratio > 0.8:
        return True
    else:
        return False


# 辅助函数，用于检查特定框内是否包含蓝色
def check_blue(Image, XStart, XEnd, YStart, YEnd):
    # print(XStart, XEnd, YStart, YEnd)
    lower_blue = np.array([90, 70, 100])
    upper_blue = np.array([120, 150, 150])
    roi_hsv = Image[YStart:YEnd, XStart:XEnd]
    if roi_hsv == []:
        print("NULL HSV!!!")
    avg_hsv = np.mean(roi_hsv, axis = (0, 1)).astype(int)
    # print(avg_hsv)
    return (lower_blue <= avg_hsv).all() and (avg_hsv <= upper_blue).all()


# 检测图像中是否有大面积蓝色或黑色区域
def detect_color_region(Image):
    # 转换为HSV颜色空间
    hsv = cv2.cvtColor(Image, cv2.COLOR_BGR2HSV)

    # 计算每个框的坐标
    box_size = 20
    height, width = Image.shape[:2]
    half_width = width // 2

    centers = [
        (width // 4, height // 2),  # 左侧
        (width // 2, height // 2),  # 中间
        (3 * width // 4, height // 2),  # 右侧
    ]

    # 检查左中右三个框
    i = 1
    for (cx, cy) in centers:
        x1 = cx - box_size // 2
        y1 = cy - box_size // 2
        x2 = cx + box_size // 2 + 1  # OpenCV切片左闭右开
        y2 = cy + box_size // 2 + 1
        # print("坐标：", end = "")
        # print(x1, x2, y1, y2, end = "  ")
        # print(f"ID{i}:   ", end = "")
        i += 1
        if check_blue(hsv, x1, x2, y1, y2):
            return "BLUE"

    # 定义黑色范围
    black_threshold = 0.6
    lower_black = np.array([0, 0, 0])
    upper_black = np.array([180, 255, 80])
    black_mask = cv2.inRange(hsv, lower_black, upper_black)
    black_ratio = np.sum(black_mask > 0) / black_mask.size

    # 如果黑色比例超过阈值，返回BLACK
    if black_ratio > black_threshold:
        return "BLACK"

    return "NONE"
