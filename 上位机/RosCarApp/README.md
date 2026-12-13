# RosCarApp for ROSWork / Noetic

维护副本来自 `ROS/TspRosCar-master/TspRosCar-master/2.Firmware/RosCarApp`，原项目保留。
Qt 5.15.2 + WebSockets + MinGW8.1已安装在E:/APPData/Qt，已生成64位exe并通过独立运行库与隐藏窗口启动检查，未连接机器人。
可用tools/build/build_roscarapp.ps1重新构建；Qt Creator IDE未安装，现有命令行环境可正常编译。

- 默认泰山派192.168.225.146:9090，可在界面修改。
- 摇杆只发/teleop/cmd_vel，后端safety为唯一/cmd_vel发布者。
- 地图服务使用原manager_msgs协议，导航使能/navigation/enable。
- 地图订阅2秒节流、长度1，移除TF订阅；无有效电压显示-- V。
- 加载地图后，点击地图下方的「设置初始位姿」，从车身所在位置沿车头方向拖动。松开后发布 `/initialpose`，定位车标随 `/amcl_pose` 更新。
- 雷达常驻。建图模式尚无实时位姿显示。
- 地图下方的小智面板使用车载 ESP32 的 IPv4 地址（当前默认 `192.168.102.140`）。正式配对固件使用 HTTPS `8080`。首次点击「导入配对文件」，选择为当前 Windows 账户和这辆小车生成的 `.xiaozhi-pair` 文件。上位机会保存 Windows DPAPI 保护后的配对数据。
- 小智待机后可点击「开始对话」。看到「正在收听」后对着车载麦克风说话，回复由车载扬声器播报。面板逐句显示「我」的语音识别结果和「小智」的播报文字，文字保留在运行内存中。

完整部署和验证见ROSWork/docs/ROSCARAPP_NOETIC.md。
