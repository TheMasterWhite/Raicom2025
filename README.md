# Raicom2025项目说明文档

## 📁 项目目录结构

```
Raicom2025/
├── src/                          # 源代码主目录
│   ├── avoidance/                # 避障任务模块
│   │   └── process_sensor.py     # 超声波传感器数据处理
│   ├── line_patrol/              # 巡线任务模块
│   │   ├── aruco_detector.py     # ArUco 标记检测
│   │   ├── calculate_velocity.py # 巡线方向与速度计算
│   │   └── image_process.py      # 图像处理
│   ├── pick/                     # 夹取任务模块
│   │   └── aruco_arm_controller.py # 机械臂控制
│   └── utils/                    # 通用工具模块
│       ├── movement_control.py   # 运动控制接口
│       └── tools.py              # 通用工具
│
├── main.py                       # 主程序入口
├── config.yaml                   # 全局配置文件（参数集中管理）
├── docs/                         # 项目文档目录
└── README.md                     # 本项目说明文档
```

## ⚠️ 注意事项

1. 当直接执行主程序显示权限不足，sudo执行显示找不到某个软件包时，这是由于sudo使用root用户环境变量执行程序，程序依赖只安装在unitree用户环境变量中导致的，解决方法：在sudo指令前加上-E参数，即python3
   -E main.py