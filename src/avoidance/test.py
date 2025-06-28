import serial
import time

# 配置串口参数
serial_port = serial.Serial(
    port="/dev/ttyACM0",  # 根据实际情况修改
    baudrate=115200,
    bytesize=serial.EIGHTBITS,
    parity=serial.PARITY_NONE,
    stopbits=serial.STOPBITS_ONE,
    timeout=0.1
)

print("串口测试程序已启动，按Ctrl+C退出。")

try:
    while True:
        if serial_port.inWaiting() > 0:
            data = serial_port.read(serial_port.inWaiting())
            print("原始字节数据:", data)
            try:
                decoded = data.decode(errors='ignore').strip()
                print("解码为字符串:", decoded)
            except Exception as e:
                print("解码出错:", e)
        time.sleep(0.1)
except KeyboardInterrupt:
    print("程序退出")
finally:
    serial_port.close() 