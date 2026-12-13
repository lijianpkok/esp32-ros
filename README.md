# ESP32-S3 ROS 双轮机器人源码与复现指南

本仓库保存一套由 Windows Qt 上位机、泰山派 ROS Noetic 和 ESP32-S3 下位机组成的差速双轮机器人代码。仓库兼容目录保留原有 ESP-IDF 5.1.4 / v11-speed20 工程与冻结部署材料；新增三层目录包含 Qt 上位机、泰山派 ROS 工作空间和 ESP-IDF 6.1.1 小智集成固件。两套下位机工程版本不同，构建和烧录时必须按目标选择。

## 目录导航

### 三层整理目录

- [`上位机/`](上位机/)：Windows Qt 上位机源码。工程入口为 [`RosCarApp/RosCarApp.pro`](上位机/RosCarApp/RosCarApp.pro)，分层说明见 [`上位机/代码结构.md`](上位机/代码结构.md)。
- [`泰山派ROS/`](泰山派ROS/)：ROS Noetic 工作空间、驱动、导航、安全、地图管理和 ESP32 ROS 底盘集成组件。说明见 [`泰山派ROS/代码结构.md`](泰山派ROS/代码结构.md)。
- [`ESP32下位机/`](ESP32下位机/)：当前小智集成版 ESP-IDF 工程。入口为 [`xiaozhi-esp32/CMakeLists.txt`](ESP32下位机/xiaozhi-esp32/CMakeLists.txt)，说明见 [`ESP32下位机/代码结构.md`](ESP32下位机/代码结构.md)。

### 原仓库兼容目录

- [`apps/RosCarApp`](apps/RosCarApp/)：仓库原有 Qt 上位机版本。
- [`ros_ws/src`](ros_ws/src/)：仓库原有 ROS Noetic 工程。
- [`firmware`](firmware/)：仓库原有 ESP-IDF 5.1.4 / v11-speed20 独立底盘固件。
- [`docs`](docs/)：冻结版本、部署和烧录教程。可从[部署教程](docs/部署教程.md)和[烧录教程](docs/烧录教程.md)开始。

## 三层系统关系

```text
语音：用户 → ESP32 小智/MCP → HTTPS 8080 → RosCarApp → ROS 控制/导航
摇杆：RosCarApp → rosbridge WebSocket 9090 → /teleop/cmd_vel
导航：RosCarApp → navigation_supervisor → move_base
      → /navigation/raw_cmd_vel → navigation_safety → /cmd_vel
      → chassis_driver → TCP 8086 → ESP32 双轮闭环
反馈：编码器 → TCP 8086 → /odom → AMCL → /amcl_pose → 上位机车标
      雷达 → TCP 8082 → /scan → AMCL、move_base 和安全门
      IMU → TCP 8084 → ROS IMU 话题（融合由启动配置决定）
```

ROS 安全节点是底盘速度的唯一出口。上位机和小智不直接控制电机 GPIO。导航目标经过目标/路径检查与安全状态检查后才允许运动。

## 工程版本选择

| 部分 | 目录 | 工具链 | 说明 |
|---|---|---|---|
| 上位机 | `上位机/RosCarApp` | Qt 5.15.x、Qt WebSockets、匹配的 MinGW | 当前三层整理的上位机源码 |
| ROS | `泰山派ROS/ROSWork/ros_ws` | Ubuntu 20.04、ROS Noetic、catkin | 当前三层整理的泰山派 ROS 工程 |
| 小智集成下位机 | `ESP32下位机/xiaozhi-esp32` | ESP-IDF 6.1.1、ESP32-S3 | 小智音频/MCP 与 ROS 底盘集成 |
| 历史独立底盘固件 | `firmware` | ESP-IDF 5.1.4 | 原仓库 v11-speed20 工程 |

ESP32 小智集成工程通过 CMake 引用 `泰山派ROS/ROSWork/firmware_integration/ros_chassis`。相对路径已按仓库布局配置。不要把根目录的 `firmware/` 与 `ESP32下位机/xiaozhi-esp32/` 当作相同版本。

## 构建与复现

### ESP32 小智集成固件

1. 准备 ESP-IDF 6.1.1、ESP32-S3 工具链和工程 Python 环境。
2. 在 `ESP32下位机/xiaozhi-esp32` 目录，按板型 README 使用 `scripts/build.py` 选择 `roswork/ros-car-v1`、变体 `ros-car-v1-integrated`、中文语言和所需唤醒词配置。
3. 运行 `scripts/create_ros_car_pairing.py`，在源码目录之外的安全位置为目标设备生成 TLS 身份和配对文件。将该目录传给 CMake 变量 `ROS_CAR_PAIRING_DIR`，随后执行 `idf.py build`。
4. 首次构建按 `dependencies.lock` 获取锁定版本的 ESP-IDF 组件，需要可用的依赖下载源。
5. 烧录前核对芯片型号、MAC、Flash/PSRAM、分区表和目标板型。构建后执行 `idf.py -p <串口> flash`，再以 `idf.py -p <串口> monitor` 验证启动。
6. 上位机导入同一次身份生成的 `.xiaozhi-pair` 文件。该配对文件绑定生成它的 Windows 用户。

首次从不同固件或分区布局迁移时，先备份 Flash 并阅读板型 `README.md`，不要盲目只写应用分区。

### 泰山派 ROS

在 Ubuntu 20.04 / ROS Noetic 环境中：

```bash
source /opt/ros/noetic/setup.bash
cd 泰山派ROS/ROSWork
bash tools/build/build_ros.sh
source ros_ws/devel/setup.bash
```

启动前核对 `ros_ws/src/chassis_bringup/config/connection.yaml` 中 ESP32 地址及 TCP 8086、8082、8084 端口。上位机适配常驻入口为：

```bash
roslaunch robot_navigation app_base.launch
```

同一时刻只能有一个 ROS 底盘客户端连接 TCP 8086。实车操作前确认 `/odom`、`/scan`、AMCL `/amcl_pose`、导航 supervisor 状态和安全状态正常。

### Windows Qt 上位机

在 `上位机/RosCarApp` 用 Qt Creator 打开 `RosCarApp.pro`，选择 Qt 5.15.x、Qt WebSockets 和对应 MinGW Kit。命令行可运行 `qmake RosCarApp.pro` 和 `mingw32-make`。发布运行目录需要匹配 Qt DLL 和 `platforms/qwindows.dll`。

上位机 ROS 地址连接泰山派 rosbridge（通常 9090）。小智面板配置 ESP32 地址并导入配对文件，HTTPS 端口为 8080。

## 地图、定位和语音点位

- 地图需要由目标场地现场建图或提供与场地匹配的地图 YAML/PGM。
- “厨房、客厅、卧室”是上位机保存的地图点位名称，映射到本机配置中的点位坐标，不代表系统自动识别房间语义。
- 加载地图后，用“设置初始位姿”在车身实际位置标定位置和朝向。AMCL 应收到 `/initialpose` 并发布 `/amcl_pose`，上位机才能显示地图车标。
- 导航需显式使能，并等待 supervisor 验证目标和全局路径。`/odom` 单独存在不代表 AMCL 定位或导航可用。

## 安全、凭据与第三方代码

- 不要提交 Wi-Fi 密码、TLS 私钥、设备配对文件、个人令牌、Flash 备份、串口日志或 `.env` 文件。仓库 `.gitignore` 已排除常见本地凭据和编译产物。
- `sdkconfig`、Wi-Fi 运行配置和设备身份需按本地硬件配置准备；ESP32 通过配网接入局域网，泰山派和 ESP32 必须能互通。
- 本仓库的 ROS 地图及模型用于特定硬件/场地，部署到其他场地前需核实并重新建图/标定。
- 小智和 ROS 第三方依赖保留其原许可证及版权声明。再分发前检查子工程 `LICENSE` 和 `docs/migration/` 源码来源记录。

## 验证状态

源码目录和入口已整理并上传。构建命令按对应工具链列出，但本 README 所述全新克隆流程没有在干净的新机器完整复现；烧录与实车运动验收应按各层说明单独执行。
