# RosCarApp for ROSWork / Noetic

维护副本来自 `ROS/TspRosCar-master/TspRosCar-master/2.Firmware/RosCarApp`，原项目保留。
Qt 5.15.2 + WebSockets + MinGW8.1已安装在E:/APPData/Qt，已生成64位exe并通过独立运行库与隐藏窗口启动检查，未连接机器人。
可用tools/build/build_roscarapp.ps1重新构建；Qt Creator IDE未安装，现有命令行环境可正常编译。

- 默认泰山派192.168.225.146:9090，可在界面修改。
- 摇杆只发/teleop/cmd_vel，后端safety为唯一/cmd_vel发布者。
- 地图服务使用原manager_msgs协议，导航使能/navigation/enable。
- 地图订阅2秒节流、长度1，移除TF订阅；无有效电压显示-- V。
- 加载地图后，点击地图下方的「设置初始位姿」，从车身所在位置沿车头方向拖动。松开后发布 `/initialpose`，定位车标随 `/amcl_pose` 更新。
- 雷达常驻。建图模式尚无实时位姿显示，摄像头控制尚未部署。

编译、连接和操作步骤见[部署教程](../../docs/部署教程.md)。
