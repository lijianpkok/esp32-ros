# ESP32-S3 ROS 双轮机器人

本仓库保存一套由 Windows Qt 上位机、泰山派 ROS Noetic 和 ESP32-S3 下位机组成的差速双轮机器人代码。代码按三层职责整理在新增目录中，同时保留仓库已有的历史工程目录，便于兼容原部署教程和旧版固件。

## 目录导航

### 按三层职责整理的源码

- [`上位机/`](上位机/)：Windows Qt 上位机源码和中文说明。入口为 [`RosCarApp/RosCarApp.pro`](上位机/RosCarApp/RosCarApp.pro)，分层说明见 [`上位机/代码结构.md`](上位机/代码结构.md)。
- [`泰山派ROS/`](泰山派ROS/)：ROS Noetic 工作空间、底盘驱动、导航/安全/地图管理、部署构建脚本，以及供当前小智固件引用的 `ros_chassis` 组件。详细说明见 [`泰山派ROS/代码结构.md`](泰山派ROS/代码结构.md)。
- [`ESP32下位机/`](ESP32下位机/)：当前小智集成版 ESP-IDF 工程和板级源码。工程入口为 [`xiaozhi-esp32/CMakeLists.txt`](ESP32下位机/xiaozhi-esp32/CMakeLists.txt)，详细说明见 [`ESP32下位机/代码结构.md`](ESP32下位机/代码结构.md)。

### 原仓库兼容目录

根目录原有的 `apps/`、`ros_ws/`、`firmware/`、`docs/`、`tools/` 和 `tests/` 保持原样。它们对应原有的 ESP-IDF 5.1.4 / v11-speed20 ROSWork 工程与冻结部署材料。`ESP32下位机/` 是另一份 ESP-IDF 6.1.1 的小智集成固件工程。两者目标、源码版本和构建配置不同，使用前应按对应目录说明选择。

## 三层系统关系

```text
语音链路
用户语音 → ESP32 小智/MCP → 配对 HTTPS 8080 → RosCarApp → ROS 控制/导航

人工遥控链路
RosCarApp 摇杆 → rosbridge WebSocket 9090 → /teleop/cmd_vel

导航链路
RosCarApp 目标 → /move_base/goal → navigation_supervisor → move_base
             → /navigation/raw_cmd_vel → navigation_safety → /cmd_vel
             → chassis_driver → ESP32 TCP 8086 → 左右轮闭环

反馈链路
ESP32 编码器 → TCP 8086 → /odom、odom TF → AMCL → /amcl_pose → 上位机地图车标
ESP32 雷达 → TCP 8082 → ldlidar → /scan → AMCL、move_base、安全门
ESP32 IMU → TCP 8084 → ROS IMU 话题（是否进入融合由启动配置决定）
```

**ROS 安全节点是底盘速度的唯一出口。** 上位机不直接操作电机 GPIO。导航目标在监督器和安全节点检查通过后才会驱动车轮。语音动作也通过上位机接入 ROS 控制路径。

## 版本和工程选择

| 部分 | 整理目录 | 主要工具链 | 说明 |
|---|---|---|---|
| 上位机 | `上位机/RosCarApp` | Qt 5.15.x、Qt WebSockets、匹配的 MinGW | 窗口、地图、点位、摇杆、ROS 与小智面板 |
| 泰山派 ROS | `泰山派ROS/ROSWork/ros_ws` | Ubuntu 20.04、ROS Noetic、catkin | ROS 驱动、建图、定位、导航、监督和安全 |
| 当前小智下位机 | `ESP32下位机/xiaozhi-esp32` | ESP-IDF 6.1.1、ESP32-S3 | 小智音频/MCP、板型和集成 ROS 底盘组件 |
| 旧独立底盘固件 | `firmware` | ESP-IDF 5.1.4 | 原仓库 v11-speed20 工程，不是小智集成版 |

重新构建或烧录时，**不要将 `firmware/` 与 `ESP32下位机/xiaozhi-esp32/` 混为同一版本**。小智集成工程通过 CMake 引用 `泰山派ROS/ROSWork/firmware_integration/ros_chassis`，本仓库相对路径已按该目录结构配置。

## 构建步骤

### 1. ESP32 小智集成固件

1. 准备 ESP-IDF 6.1.1、ESP32-S3 工具链和工程所需 Python 环境。
2. 在 [`ESP32下位机/xiaozhi-esp32`](ESP32下位机/xiaozhi-esp32) 中使用 `scripts/build.py` 选择 `roswork/ros-car-v1` 板型和 `ros-car-v1-integrated` 变体。语言、唤醒词选项及分区要求见板型 README。
3. 用 `scripts/create_ros_car_pairing.py` 在安全目录为设备生成 TLS 身份和配对文件。给 CMake 传入本地 `ROS_CAR_PAIRING_DIR` 后运行 `idf.py build`。
4. 构建成功后先核对芯片为 ESP32-S3、目标 Flash/PSRAM 与分区表匹配，再通过 `idf.py -p <串口> flash` 烧录，使用 `idf.py -p <串口> monitor` 检查启动。
5. 上位机导入同一次身份生成的 `.xiaozhi-pair` 文件。配对文件绑定生成它的 Windows 用户。

首次构建按 `dependencies.lock` 安装锁定版本的 ESP-IDF 组件，需要可用的组件下载源。此目录没有提交 `managed_components/`、`build/` 和固件镜像。

### 2. 泰山派 ROS

在 Ubuntu 20.04 / ROS Noetic 环境中：

```bash
source /opt/ros/noetic/setup.bash
cd 泰山派ROS/ROSWork
bash tools/build/build_ros.sh
source ros_ws/devel/setup.bash
```

启动前核对 `ros_ws/src/chassis_bringup/config/connection.yaml` 中 ESP32 地址，以及 TCP8086、8082、8084 端口。上位机适配版常驻入口为：

```bash
roslaunch robot_navigation app_base.launch
```

请保证同一时间只有一个 ROS 底盘客户端连接 TCP8086。定位/导航应确认 `/odom`、`/scan`、AMCL `/amcl_pose`、`/navigation/goal_state` 和安全状态正常后再使用。

### 3. Windows Qt 上位机

在 `上位机/RosCarApp` 使用 Qt Creator 打开 `RosCarApp.pro`，选择 Qt 5.15.x + Qt WebSockets + 对应 MinGW Kit 后构建。命令行可在该目录运行 `qmake RosCarApp.pro` 和 `mingw32-make`。部署运行需要匹配的 Qt DLL 和 `platforms/qwindows.dll`。

上位机的 ROS IP/端口连接泰山派 rosbridge（通常 9090）。小智面板配置的是 ESP32 IP 并导入配对文件，ESP32 HTTPS 服务端口为 8080。

## 地图、房间点位和定位

- 地图文件由现场建图或用户提供，地图 YAML/PGM 必须对应当前场地。
- 上位机房间点位“厨房、客厅、卧室”是保存在本机设置中的地图坐标，并非 ROS 自动识别房间。
- 加载地图后，通过“设置初始位姿”在地图上标注车身真实位置和朝向。AMCL 收到初始估计并发布 `/amcl_pose` 后，上位机才可绘制定位车标。
- 导航前还需使能导航并等待 supervisor 的目标/路径检查通过。仅有 `/odom` 并不代表地图定位和导航已经就绪。

## 安全与复现边界

- `sdkconfig` 固定了构建选项，Wi-Fi 运行配置需在设备配网或本机环境中另行准备。
- 不要将 TLS 私钥、设备配对文件、Wi-Fi 密码、个人令牌、Flash 备份、串口日志、`.env` 文件或访问凭据提交到仓库。
- 固件更新前核对芯片 MAC、分区表、活动 OTA 槽位，保留回退镜像。首次分区布局迁移遵循板型 README，不要只凭应用烧录命令判断兼容。
- 首次实车测试应先验证 ROS 节点、雷达、里程计、定位和安全门状态；发生定位丢失或 `emergency-stop` 时，不应继续下发导航目标。
- 本仓库包含机器人模型和场地地图示例。地图和模型仅用于相应场地/硬件配置，跨场地部署需重新核对。

## 许可证与第三方源码

小智工程及第三方 ROS 导航依赖各自保留原许可证和版权声明。使用或再分发前请阅读各子工程 `LICENSE`、第三方目录许可证以及原仓库 `docs/migration/` 中的源码来源说明。
