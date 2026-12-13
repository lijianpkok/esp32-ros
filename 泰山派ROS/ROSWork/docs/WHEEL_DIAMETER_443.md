# 44.3mm滚动轮径候选与激光参照（2026-11-28）

用户更正：此前尺子实际长60cm，三轮输入1.00m有误。独立读取原straight.bag，在每次起止锁定前2秒按前后±4°先逐帧取中位数、再取帧间中位数，前方位移为0.60475/0.59800/0.60925m；前两轮后方0.61100/0.59250m相符，第三轮后方不一致不可用。第2轮跑偏不纳入直线候选汇总。独立复算和原文件SHA位于工作区codex_work/straight-distance-20261127/laser-reference-review.json。

原1m参照无效，撤销“大幅直行尺度冲突”和由此引出的“强制CPR复核”待办。0.60m作为用户回顾更正单独记录，非重新精密量出的实际停止位置。原bag/session.json保留1.00原始录入，measurement-correction.json记录更正及来源；先前审核归档before-ruler-correction。

按用户要求仅把my_car_v1.yaml的wheel_diameter从0.043改0.0443m，轮距0.103m、CPR1476/1473、前进+/+保留。44.3mm是滚动尺度候选，不是已完成地面验收；同一轮胎/载荷的受压滚动直径也不等于尺量外径45mm。本次不同时改CPR，也不将单轮左负号强行归因为已证实的视角错误。不启用EKF/IMU、不改AMCL odom_alpha。

## 安装与静止核对

电脑PowerShell传输：

```powershell
$fix = 'E:\Work\ROS\outputs\roscarapp-noetic-20261126\wheel-diameter-443'
scp "$fix\wheel-diameter-443-20261128.tar.gz" "$fix\wheel-diameter-443-20261128.tar.gz.sha256" robot@192.168.225.146:./
```

保持摇杆禁用、导航未使能、车辆已停，在原launch终端Ctrl+C停app_base和地图/导航节点，等待退出。泰山派终端：

```bash
cd ~
sha256sum -c wheel-diameter-443-20261128.tar.gz.sha256 &&
tar -xzf wheel-diameter-443-20261128.tar.gz &&
python3 wheel-diameter-443-20261128/apply_wheel_diameter_443.py &&
bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh &&
python3 -B -m unittest discover -s /userdata/ROSWork/tests -p test_straight_distance_capture.py
```

安装器检查已知旧SHA、包内SHA、目标路径和ROS节点，拒绝覆盖未知修改；先备份到outputs/backups/wheel-diameter-443-*再安装，打印具体备份目录。不会启动节点或发电机命令。没有安装此补丁前，不运行旧轮距补丁反向覆盖。恢复时先停ROS，按备份manifest.json恢复replaced文件、移除created列出的新文件，再重启检查参数。

配置启动时读取，需重启唯一app_base：

```bash
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
roslaunch robot_navigation app_base.launch host:=192.168.225.140
```

另开终端加载相同环境，核对：

```bash
rosparam get /esp32_drive/wheel_diameter
rosparam get /esp32_drive/wheel_track
rosparam get /esp32_drive/right_counts_per_revolution
rosparam get /esp32_drive/left_counts_per_revolution
timeout 5s rostopic echo -n 3 /chassis/wheel_telemetry
timeout 5s rostopic echo -n 3 /navigation/safety_state
```

预期0.0443/0.103/1476/1473，反馈目标PWM0、位置稳定、状态急停。此步骤不代表地面尺度或导航通过。

## 后续实车验证顺序（未执行）

1. 先做1轮约0.5m直行：空旷地面、车头正对1.5～2m外平墙，后方留固定反射面，人/尺子勿挡激光。用同一车身点的实际起止刻度差量距，各拍一张照片；不能直接填尺长或计划距离。场地/单电池USB断开/唯一app_base/可随时停车断电条件落实后，再运行下列被动工具。地面标定需正常接地；架空不能测实际行驶距离。

   ```bash
   python3 /userdata/ROSWork/tools/calibration/straight_distance_capture.py --runs 1 --target-distance 0.5
   ```

2. 工具每端等待约2秒位置稳定、目标PWM0、急停；前后±4°各方向至少6帧、跨度至少1.4秒、最后帧不旧于0.5秒、间隔不超过0.5秒、距离极差不超过0.05m。任一方向不可用标明缺失；两个可用方向矛盾超过0.05m则不取均值。输出laser_front_delta/laser_rear_delta为“终点距离减起点距离”，前进时通常前负后正。laser_forward_m为可用且相互一致的正向位移。要求fix1下laser_link前向为0°；这不是自动识别墙面或二维扫描匹配。
3. 任一可用方向与尺量相差>0.05m，或与编码器相对偏差>10%，标记measurement_inconsistent，不参与轮径汇总；缺激光/跑偏/转角过大也排除。2%是后续验收门槛，10%只是工具粗差筛查门槛。工具始终不自动改参、不自动验收，也不行驶/停车；录制结束不限制电机运行时间。需要3轮时显式用--runs 3。
4. 下载新session和bag审核：尺量与激光一致，编码器分别对两者偏差均<2%才通过这轮直行检查。之后独立地面逆/顺时针各3整圈，按新轮距=0.103×|累计odom角|/实际累计角计算，比较两方向，平均偏差>2%才评估轮距调整，不能只用最后归一化yaw或同时消掉正反角。
5. 最后新的room loop回地面标记，原始轮式闭合<0.10m、朝向差<5°。先通过这些检查，再评估导航开放，旧录包拟合不替代新参数验证。诊断脚本计时漏检、ADC饱和待办独立保留。
