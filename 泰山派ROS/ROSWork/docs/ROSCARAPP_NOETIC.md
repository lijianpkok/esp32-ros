# RosCarApp：Noetic 与现有 ESP32 底盘适配

本次按用户提供方案实现，上位机维护源码在 `apps/RosCarApp`；原 `TspRosCar-master` 项目保留作来源参考。ROS 使用 Noetic，Qt 使用 **5.15 + WebSockets**。未修改或重新烧录 ESP32 固件。

地图目录采用已确认的 `/userdata/ROSWork/maps`，摇杆堵转故障在连续松杆1秒后自动清除；导航堵转故障不自动清除。摇杆前进/倒车/转向上限分别为 **0.05m/s、0.015m/s、0.25rad/s**。

## 实现与接口

```text
RosCarApp -- /teleop/cmd_vel --> navigation_safety -- /cmd_vel --> esp32_drive
move_base -- /navigation/raw_cmd_vel ---^

app_base.launch：bringup(manual_only=false) + safety + rosbridge:9090 + manager_node
manager_node：mapping_core(gmapping) 与 nav_core(map_server/amcl/move_base/supervisor) 互斥
```

- 旧 `navigation.launch`、`mapping.launch`、`localization.launch` 文件保持原样。它们与 `app_base.launch` 只能选一套运行，8086只允许一个底盘客户端。
- 摇杆非零且新鲜时，导航执行中先输出0和 `teleop-override`；supervisor撤销当前目标并解除导航执行态后，才进入 `teleop-clear`。导航enable保持，松杆后可点新目标；空闲10Hz零消息不打断导航。取消请求会保持至supervisor确认，避免刚推即松恢复旧目标。
- 摇杆超时阈值为0.3秒，safety每50ms检查一次；在正常调度下于超时后的下一次检查输出0。ROS/网络/底盘线程延迟另计，不承诺含系统阻塞时的严格300ms物理停车。导航心跳与路径检查保留；摇杆仍受雷达时效、障碍和故障保护。
- 摇杆输入与导航输入使用相同障碍检查，摇杆状态为 `teleop-front-obstacle`、`teleop-rear-obstacle`、`teleop-rotation-obstacle`；原导航状态字符串不变。雷达安装朝向沿用现有代码。
- wheel-stall检测仍要求两个轮子目标绝对值都至少160计数/秒；小幅摇杆和小角速度不覆盖。摇杆故障仅在连续不活跃1秒后清除，过程中再推动会重新计时；导航故障来源独立。
- 只允许safety发布 `/cmd_vel`。上位机只发布 `/teleop/cmd_vel`；测试也不应直接发布 `/cmd_vel`。

2026-11-27实机8步静态方向核查发现原安全扇区和laser TF多加了180度；电脑已准备成对修复，板端尚待部署。后续请按[雷达方向修复1](LIDAR_DIRECTION_FIX1.md)先修复/验证。本文历史适配包仍含旧角度，重新安装后不能忘记追加此修复；旧地图保留但不直接用于新TF导航。

后续进度以根目录《ROS泰山派部署.md》为准：方向修复已经板端部署并完成固定前障T4；新图/静止定位也已检查。轮距又按用户实测103mm准备修正，见[轮距修正与地面验收](WHEEL_TRACK_103.md)。当前原始odom默认123mm保留作未传参兼容值，实际launch配置改103mm；部署并重启后才能生效。用户明确不做本次可选EKF/AMCL噪声改进，不据历史说明启用。
- `drive_node`把合法且 `valid=1`、未饱和的BATTERY帧换算为伏，以最多1Hz发布 `/base_ctrl_node/battery`（Float32、latch）。坏JSON只记录节流日志，不断开控制连接；当前ADC仍全饱和，界面显示 `-- V` 属正常。latch是最后一次有效值，不是实时有效性证明。
- 原6个manager_msgs服务定义逐字节保留；`ListMaps.map_names`仍为逗号分隔字符串。

| 服务 | 参数 | 功能 |
|---|---|---|
| `/manager/list_maps` | 空 | 仅列目录第一层合法名称且yaml/pgm配对的普通文件 |
| `/manager/load_map` | map_name | 停旧core并启动nav_core，导航初始未使能 |
| `/manager/save_map` | map_name | map_saver保存，10秒超时，拒绝覆盖已有文件 |
| `/manager/delete_map` | map_name | 拒绝删除当前加载地图，拒绝非法名/符号链接文件 |
| `/manager/start_mapping` | 空 | 停旧core并启动mapping_core |
| `/manager/stop_mapping` | 空 | 停建图；不会用此请求关闭活动导航 |
| `/navigation/enable` | data(bool) | 允许/禁止新的导航目标；加载地图后再使能 |

地图名称限制为ASCII `^[A-Za-z0-9_-]{1,64}$`。启动与保存采用execvp独立argv，不拼接shell命令；含空格的配置目录不会变成shell参数或命令。

模式切换先通过 `/navigation/mode_switching` 暂停safety并撤销旧输入，再向独立roslaunch进程组发送SIGINT。等待20秒后才对该组SIGKILL兜底；同时检查ROS master上gmapping/amcl/map_server/move_base/supervisor的残留注册。ROS各节点可能独立setsid，因此进程组退出本身不代表所有子节点都已退出；清理失败保持 `mode-switching`，拒绝启动另一core。服务“启动成功”只确认执行roslaunch成功，不等于地图/AMCL已就绪，仍须检查节点与话题。

上位机已移除无用TF订阅，地图订阅设置 `throttle_rate=2000`、`queue_length=1`；app专用gmapping地图更新2秒，地图边界/分辨率及旧建图默认0.2秒保持。未部署摄像头控制，按钮禁用；雷达在安全通路中常驻，按钮显示“雷达常驻”。地图保存/模式操作按服务响应显示结果，不提前宣称保存成功。

## 源码同步与离线编译

电脑产物位于 `E:\Work\ROS\outputs\roscarapp-noetic-20261126`，包含泰山派源码覆盖包和独立Qt源码zip。覆盖包不包含固件、编译目录、连接配置或已有用户地图，不修改电脑原项目参考目录。

在Windows PowerShell复制：

```powershell
scp E:\Work\ROS\outputs\roscarapp-noetic-20261126\roscarapp-adapter-20261126.tar.gz E:\Work\ROS\outputs\roscarapp-noetic-20261126\roscarapp-adapter-20261126.tar.gz.sha256 robot@192.168.225.146:./
```

在泰山派以robot运行，先退出现有ROS底盘/导航/诊断程序；以下步骤不启动硬件节点：

```bash
cd ~
sha256sum -c roscarapp-adapter-20261126.tar.gz.sha256
tar -xzf roscarapp-adapter-20261126.tar.gz
python3 roscarapp-adapter-20261126/apply_roscarapp_update.py
sudo apt install ros-noetic-rosbridge-server
bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh
```

安装脚本先校验payload，检查旧硬件/导航节点是否退出，再备份所有覆盖文件到 `/userdata/ROSWork/outputs/backups/roscarapp-*`；manifest列明替换与新建文件。没有旧地图时复制已验收示例yaml/pgm到maps，已有同名文件保留，检查目录由robot可写。原始地图在不同场地不能直接当作新场地可导航地图。

2026-11-26验证补丁：当前已分发的tar.gz（SHA-256以17989cb3开头）中电池坏帧单测没有替换rospy.logwarn_throttle，真实Noetic离线环境会因未初始化ROS时间报错。维护源码已修复；若使用这份归档，需再从电脑发布目录`test-time-fix`同步test_app_battery.py及.sha256，在板端校验、备份并覆盖`tests/ros/test_app_battery.py`后重跑验证。此补丁只改测试，原归档不覆盖重打包，不影响运行代码或固件。

离线验证依次执行catkin_make（2并发）、真实ROS消息环境单元测试、三个新launch的 `--dump-params` 和地图名C++测试。成功标志 `PASS_ROSCARAPP_NOETIC_BUILD_AND_OFFLINE_CHECKS`，输出路径保存在验证末尾。它不启动roscore、车辆节点或发送运动命令。

恢复时先停止所有ROS进程，再按备份manifest把replaced文件复制回原位、逐项审查created文件并移走，重新catkin_make。不要删除maps里的后续实测地图。

## Qt上位机

使用Qt Creator打开 `apps/RosCarApp/RosCarApp.pro`（或独立源码zip中的同名文件），选择Qt **5.15.x** Kit并安装WebSockets模块，qmake后构建。不要打开原项目的 `.pro.user`；新副本没有个人Kit配置。工程拒绝Qt6。

默认连接泰山派 `192.168.225.146:9090`，不是ESP32地址；手机热点DHCP变动后更新界面IP。界面速度上限与safety一致，后端限幅仍为最终约束。摇杆在连接/重连时默认禁用；禁用摇杆立即发0，关闭连接或程序失联后依赖超时保护。

2026-11-26进度：用户已回传泰山派38项真实ROS单测及最终`PASS_ROSCARAPP_NOETIC_BUILD_AND_OFFLINE_CHECKS`，Evidence为`/userdata/ROSWork/outputs/verification/roscarapp-tspi-20261126-145051`，确认板端离线编译/启动参数检查通过，未启动硬件。

电脑Qt5.15.2（qtbase/qttools/qtwebsockets/qttranslations）及匹配MinGW8.1已安装到`E:\APPData\Qt`。Qt Creator IDE未安装，使用命令行构建即可；已有IDE也可手动配置此Kit。

```powershell
. 'E:\APPData\Qt\Activate-Qt-5.15.2.ps1'
& 'E:\Work\ROS\ROS\ROSWork\tools\build\build_roscarapp.ps1'
```

已编译的程序位于`E:\Work\ROS\outputs\roscarapp-noetic-20261126\windows-qt515\release\RosCarApp.exe`，同目录包含运行DLL和插件，必须整目录保留。另提供`RosCarApp-Noetic-Windows-Qt515.zip`便携包与`RosCarApp-Noetic-Qt5-source-build1.zip`更新源码包（补充mapwidget的cmath头文件）；原始源码zip和泰山派归档保留，后者仍需前述单测试补丁。

编译初次遇到cc1plus缺libwinpthread弹窗：文件实际存在，受限沙箱预处理失败，而普通系统环境相同预处理成功；后续在普通系统环境完成构建，无需复制DLL到系统目录。Qt5.15.2部署工具将该Kit的插件识别为debug而拒绝打包，构建脚本改从同一Kit显式收集所需DLL与平台/图片插件，并核验全部PE导入都由发布目录或Windows系统满足。

只使用系统PATH对发布exe做offscreen及隐藏Windows原生窗口启动检查，平台插件成功加载、Windows窗口WM_CLOSE正常退出（code0），进程无网络连接；不代表现场ROS连接/T1～T8已通过。构建与验证证据在`codex_work/qt515-setup`。

## 常驻层与现场验证

当前已完成电脑Qt构建与无网络启动检查、泰山派离线编译与38项真实ROS单测，尚未运行以下硬件步骤。此前电机诊断的主机处理停顿/0.3秒漏检仍是独立待办，本次适配不将它标为已修复。运动验证需先完成相应修复/回归并确认当次现场条件。

现场首次以终端启动，先保持车轮固定离地、可物理断电、没有其他8086客户端：

```bash
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
roslaunch robot_navigation app_base.launch host:=192.168.225.140
```

| 项目 | 现场检查 | 成功依据 |
|---|---|---|
| T1 | 连接上位机，未启用摇杆/导航 | safety为emergency-stop，轮目标0，`rostopic info /cmd_vel`只有navigation_safety发布 |
| T2 | 启用摇杆轻推后松开 | teleop-clear，轮目标先非零再0，夹具稳定 |
| T2b/c | 使用安全夹具模拟单轮阻转，不用手抓旋转轮；随后松杆1秒再试 | 可靠轮速条件下约1.2秒wheel-stall，松杆后清除；低于160计数/秒不覆盖 |
| T3 | 推杆时退出上位机 | 测量最后命令至目标0的实际耗时，阈值0.3秒且有50ms检查周期；不能仅凭界面退出判通过 |
| T4 | 用遮挡物在前方约20cm处遮挡后前推 | teleop-front-obstacle，轮目标0 |
| T5 | 前述与底盘保护通过后，落地新建/遥控建图/保存/结束 | maps出现对应yaml/pgm，保存服务success |
| T6 | 加载本场地图，车回到建图起点且朝向一致，再使能导航/下目标 | supervisor验证目标/全局路径后才允许运动 |
| T7 | 导航中推动摇杆 | 先teleop-override且目标0，旧导航取消，随后人工接管；enable保留 |
| T8 | 每次模式切换后rosnode list | 只有当前core，没有另一模式残留节点或双map→odom |

加载导航地图后，点击上位机地图下方的「设置初始位姿」。在小车所在位置按下左键，沿车头方向拖出箭头后松开，Qt 会向 `/initialpose` 发布初始位姿并通过 `/amcl_pose` 更新车标。建图时没有 `/amcl_pose`，界面暂不显示实时位姿。

开机常驻的unit已准备在 `tools/deploy/roscarapp-base.service`；完成上述验证后，才在板端安装启用，以下命令本轮未执行：

```bash
mkdir -p /userdata/ROSWork/outputs/ros/app-logs
sudo install -m 644 /userdata/ROSWork/tools/deploy/roscarapp-base.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable roscarapp-base.service
# 先退出终端app_base，再启动服务，避免重复底盘连接
sudo systemctl start roscarapp-base.service
```

## 核对来源

地图节流参数按[rosbridge ROS1协议](https://github.com/RobotWebTools/rosbridge_suite/blob/ros1/ROSBRIDGE_PROTOCOL.md)实现。进程退出边界按[Noetic roslaunch源码](https://github.com/ros/ros_comm/blob/noetic-devel/tools/roslaunch/src/roslaunch/nodeprocess.py)核对：节点可独立setsid，故另做残留节点检查，不能仅凭roslaunch进程退出宣称清理完成。
