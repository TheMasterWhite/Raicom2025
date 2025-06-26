import numpy as np
import cv2

def image_data_to_cv2(image_data):
    """
    Convert raw image data (e.g., JPEG bytes) to an OpenCV BGR image.
    """
    try:
        # 检查是否已经是OpenCV图像格式
        if isinstance(image_data, np.ndarray):
            if len(image_data.shape) == 3 and image_data.shape[2] == 3:
                return image_data
        
        # 确保image_data是字节类型
        if not isinstance(image_data, bytes) and not isinstance(image_data, bytearray):
            # 如果是列表，可能是原始字节的列表，尝试转换
            if isinstance(image_data, list):
                try:
                    image_data = bytes(image_data)
                except Exception as e:
                    print(f"无法将列表转换为字节: {e}")
                    return None
            else:
                print(f"不支持的数据类型: {type(image_data)}")
                return None
                
        # 解码图像数据
        img_array = np.frombuffer(image_data, dtype=np.uint8)
        frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
        return frame
    except Exception as e:
        print(f"图像处理错误: {e}")
        return None

# Add more utility functions as needed 