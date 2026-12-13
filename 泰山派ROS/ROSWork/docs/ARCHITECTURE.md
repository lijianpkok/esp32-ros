# 代码结构与接口

```text
ROSWork/
├── ros_ws/src/                  上位机：一个 Noetic catkin 工作空间
│   ├── chassis_driver/          底盘TCP、编码器里程计、雷达桥、IMU
│   ├── chassis_bringup/         整车启动、连接配置、小车标定、可选EKF
│   ├── robot_description/       实车URDF、网格模型、固定TF
│   ├── robot_navigation/        建图、定位、规划、目标监督、安全门、地图
│   ├── ldlidar/                 含现行修复的雷达驱动
│   └── base_local_planner/      含现行空速度区间修复的导航依赖
├── firmware/                    下位机：独立ESP-IDF工程
│   ├── main/                    app_main启动顺序
│   ├── boards/                  板卡GPIO、总线、AP与端口
│   └── components/
│       ├── board/               平台接口和编译开关
│       ├── motor/               编码器ISR、输出初始化和监视
│       ├── control/             双轮闭环PI与低速跟踪
│       ├── transport/           Wi-Fi AP与TCP
│       ├── protocol/            命令/IMU协议
│       ├── sensors/             雷达UART与BMI270任务
│       ├── bmi270_vendor/       Bosch库与原许可
│       └── diagnostics/         诊断计算
├── tools/                       build、calibration、diagnostics、flash说明
├── tests/                       ROS与固件离线回归
├── docker/                      环境声明
├── dependencies/                固定依赖说明
├── docs/                        硬件标定、源码来源、验证记录
└── outputs/verification/        本次构建与测试产物（不纳入源码清单）
```

上位机控制链：RViz目标 → supervisor目标/路径检查 → move_base原始速度 `/navigation/raw_cmd_vel` → 安全门 → `/cmd_vel` → chassis_driver → TCP8086 → 下位机双轮控制。

反馈链：编码器 → TCP8086 → `/odom` 与 `odom→base_footprint`；LD14P → TCP8082 → PTY → ldlidar → `/scan`；BMI270 → TCP8084 → `/imu/imu_raw`（默认导航不启动）。

URDF 统一负责固定 TF；gmapping 或 AMCL 负责 `map→odom`。开启可选 EKF 后，驱动改发 `/wheel/odom` 且停发 odom TF，由 EKF 唯一发布 `/odom` 与 odom TF。

原 Stage 文件名对应：

| 当前实车源 | 整理后位置 |
|---|---|
| stage5m_drive_ros.py | chassis_driver/drive_node.py |
| diff_drive_kinematics.py | chassis_driver/kinematics.py |
| firmware_odometry.py | chassis_driver/device_clock.py |
| check-stage5l-ros.py中的NetworkPty | chassis_driver/lidar_bridge.py |
| bmi270_tcp_ros.py | chassis_driver/imu_node.py |
| stage7_navigation_safety.py | robot_navigation/safety.py |
| check-stage7-real-navigation.py目标/路径与解锁流程 | robot_navigation/supervisor.py、goal_validation.py |
| 集成main.c + closed-loop-overlay | firmware/main与components |

表中 Python 模块位于各功能包 `src/<包名>/` 下；完整哈希及提取说明见 migration。旧协议里的 STAGE 字符串保留，用于识别现有板上固件。

移植新底盘主要替换：上位机 robot YAML、URDF安装关系、导航足迹与限速；下位机 board_config 和对应硬件初始化。改变GPIO、传感器型号或控制参数后应重新验证。保持话题、坐标系和协议时，导航层可继续复用。
