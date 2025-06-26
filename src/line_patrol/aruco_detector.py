import cv2
import numpy as np

def detect_aruco_and_check_block(frame):
    """
    Detect ArUco markers in the frame and check if any are near a black block.
    Returns (found, marker_id, marker_position) or (False, None, None).
    """
    try:
        # 使用兼容不同OpenCV版本的方式创建ArUco检测器
        try:
            # OpenCV 4.7.0+或更新版本
            aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            detector_params = cv2.aruco.DetectorParameters()
            detector = cv2.aruco.ArucoDetector(aruco_dict, detector_params)
            
            # 检测标记
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, rejected = detector.detectMarkers(gray)
        except AttributeError:
            # 旧版OpenCV (4.6.0或更早)
            try:
                aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
                aruco_params = cv2.aruco.DetectorParameters_create()
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=aruco_params)
            except AttributeError:
                # 非常旧的OpenCV版本或特殊构建版本
                print("当前的OpenCV版本不支持ArUco检测")
                return False, None, None

        # 如果没有检测到标记
        if ids is None or len(ids) == 0:
            return False, None, None
            
        # 处理每个检测到的标记
        for i, marker_id in enumerate(ids.flatten()):
            # 获取标记中心
            c = corners[i][0]
            marker_center = np.mean(c, axis=0)
            
            # 检查附近是否有黑色方块（简单逻辑：检查标记周围的黑色像素）
            x, y = int(marker_center[0]), int(marker_center[1])
            h, w = frame.shape[:2]
            
            # 确保ROI在图像范围内
            y_min = max(0, y-30)
            y_max = min(h, y+30)
            x_min = max(0, x-30)
            x_max = min(w, x+30)
            
            # 如果ROI为空，跳过
            if y_min >= y_max or x_min >= x_max:
                continue
                
            # 转换为灰度，如果尚未转换
            if len(frame.shape) == 3:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            else:
                gray = frame
                
            block_roi = gray[y_min:y_max, x_min:x_max]
            
            # 对黑色进行阈值处理
            _, block_bin = cv2.threshold(block_roi, 60, 255, cv2.THRESH_BINARY_INV)
            black_ratio = np.sum(block_bin == 255) / block_bin.size
            
            if black_ratio > 0.3:  # 根据需要调整阈值
                return True, marker_id, (x, y)
                
        return False, None, None
        
    except Exception as e:
        print(f"[detect_aruco_and_check_block]ArUco检测错误: {e}")
        raise e