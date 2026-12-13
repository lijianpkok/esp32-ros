# 泰山派 ROS 源码

该目录包含 ROS Noetic catkin 工作空间和 ESP32 底盘组件源码。主要文件职责、话题接口、构建与启动方法见同级 `代码结构.md`。

从 `ROSWork` 执行 `bash tools/build/build_ros.sh` 构建。运行 ROS 前检查 `ros_ws/src/chassis_bringup/config/connection.yaml` 中的 ESP32 IP，并确保底盘 TCP8086、雷达 TCP8082 和 IMU TCP8084 端口与设备可达。

ROS 导航、安全、地图管理配置在 `ros_ws/src/robot_navigation`。全新部署应先验证底盘零输出、`/odom`、`/scan`、AMCL 位姿和安全状态，再进行实车运动测试。
