# 雷达方向修复1（2026-11-27）

实机8步静态采集run.20261127T125306349408Z确认发布的LaserScan：0度为车头、+90度左、180度后、-90度右。前方40/20/15cm纸板对应raw0约37.3/19.9/15.2cm，后/左/右20cm对应raw180/+90/-90约20.6/20.45/17.9cm。用户未输入精确实测距离，因此这些位置均按约放置处理，不算量距标定。

旧safety角度加pi与旧laser_joint的yaw3.1416均与这次发布扫描坐标不符。修复同时去掉safety的+pi、将laser_joint yaw设0；XYZ、扫描顺序、laser_scan_dir、固件、停车距离与限速不变。只改safety而保留TF半圈旋转会让导航地图仍错误。

数据全程静止：1462轮反馈目标/PWM全0、位置[0,0]不变，847扫描，8阶段完整。全量统计和原始SHA在E:/Work/ROS/codex_work/lidar-direction-20261127/review.json。原始bag、session、部署源码不改。

电脑45项消息替身回归及5项采集计算测试通过。实际SafetyGate.limited离线回放本次原scan：前20cm26/26、前15cm37/37阻断，前40cm36/36放行，其他5阶段不误判前障。真实板端编译/TF重启与修复后T4阻断仍待执行。**不需要重做8步方向采集。**

在Windows PowerShell传包：

```powershell
scp E:\Work\ROS\outputs\roscarapp-noetic-20261126\lidar-direction-fix1\lidar-direction-fix1-20261127.tar.gz E:\Work\ROS\outputs\roscarapp-noetic-20261126\lidar-direction-fix1\lidar-direction-fix1-20261127.tar.gz.sha256 robot@192.168.225.146:./
```

保持摇杆禁用，原app_base终端Ctrl+C退出后，在robot终端执行：

```bash
cd ~
sha256sum -c lidar-direction-fix1-20261127.tar.gz.sha256 &&
tar -xzf lidar-direction-fix1-20261127.tar.gz &&
python3 lidar-direction-fix1-20261127/apply_lidar_direction_fix.py &&
bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh
```

安装脚本校验包内每个文件、核对旧内容（允许纯换行差异），拒绝未知源码/活动底盘或导航节点，先备份到outputs/backups/lidar-direction-fix1-*再覆盖。更改仅两个运行文件、相关测试与静态采集工具；不改地图、标定配置、固件或上位机。遇到未知文件先回传报错，不强制覆盖。

板端离线验证通过后，重新启动app_base（只有一套）：

```bash
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
roslaunch robot_navigation app_base.launch host:=192.168.225.140
```

另一个终端只查TF：

```bash
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
timeout 3s rosrun tf tf_echo base_footprint laser_link
```

预期RPY yaw约0，平移仍[-0.00644,0.002216,0.128664]m。保持摇杆禁用，先回传离线PASS和TF，再安排一次架空T4近障短测；未确认前不运动。

TF变化会改变scan在地图中的方向。旧地图文件全部保留，不再直接加载为合格导航地图；修复验证通过后应新建当前场地地图，不覆盖旧图。旧参考工程/历史bag与其TF属于旧条件，不修改来追认通过。

回退：停止app_base，按安装脚本打印的备份路径恢复两个运行文件**一起恢复**，再catkin_make并重启。不能只回退安全角度或只回退TF；回退后原方向问题同样恢复，不能开展导航。
