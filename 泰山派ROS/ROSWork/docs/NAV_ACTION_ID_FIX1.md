# T6动作ID关联修复1（2026-11-28）

## 已确认的问题与证据边界

本次65.370秒navigation.bag有两条App原目标、两条validated_goal、20条全局路径、188条非零raw_cmd_vel；supervisor却一直停在validating:global-plan，未出现armed，安全层全程急停，1309条cmd_vel、1052条发送轮目标及620条轮反馈输出全零，位置[5380,5367]恒定。

本机旧supervisor的action_callback要求收到动作目标的goal_id.stamp不早于本次提交，随后用goal_id.id作为active_id。Noetic move_base的goalCB把简单PoseStamped封装成MoveBaseActionGoal时未填goal_id，发布的是空ID/零stamp；actionlib在StatusTracker内部另生成ID，原动作目标话题不会因此补写。旧回调因此无法建立active_id，即使规划器已生成路径，也不放行。这一协议问题已用冻结旧源码和官方空ID消息形态离线复现；本轮原bag未录/move_base/goal，不能声称直接在本bag观察到空ID字段。

官方来源：

- [Noetic move_base goalCB](https://github.com/ros-planning/navigation/blob/noetic-devel/move_base/src/move_base.cpp)
- [Noetic actionlib StatusTracker](https://github.com/ros/actionlib/blob/noetic-devel/actionlib/include/actionlib/server/status_tracker_imp.h)

## 修复范围

supervisor直接向标准/move_base/goal提交带UUID和当前时间戳的MoveBaseActionGoal，目标ID在整个提交、关联、取消、结果路径上一致。action_callback只接受本次明确ID、正确时间/坐标系与目标坐标；路径时间/终点/坐标系/costmap安全检查保留，未使能、未连接、过期/旧目标均不放行。

/navigation/validated_goal保留为PoseStamped审核话题，move_base不再通过简单目标适配器消费它，避免同一目标被重复提交。navigation_planners.launch同步把简单目标输入重映射到未使用的/navigation/unused_simple_goal；这是必须与supervisor成对安装的接线变更。App仍发布/move_base_simple/goal到supervisor；导航输出仍经raw_cmd_vel→safety→cmd_vel。

修复未改机器人几何、连接IP、地图、ESP32固件、DWA参数或安全门槛，不启用EKF/IMU、不改AMCL噪声。测试来源检查允许calibration.json写入“部分地面检查通过、完整验证待完成”的状态，避免仅因记录文字更新误报；不改变地面验收结果。

## 安装与验证

保持车辆已停、摇杆禁用、导航已禁用。先在原app_base终端Ctrl+C，等待manager及其导航核心全部退出；安装器发现控制/地图/导航节点仍运行会拒绝。无需再发目标或转轮。

电脑PowerShell：

```powershell
$fix = 'E:\Work\ROS\outputs\roscarapp-noetic-20261126\nav-action-id-fix1'
scp "$fix\nav-action-id-fix1-20261128.tar.gz" "$fix\nav-action-id-fix1-20261128.tar.gz.sha256" robot@192.168.208.146:./
```

泰山派：

```bash
cd ~
sha256sum -c nav-action-id-fix1-20261128.tar.gz.sha256 &&
tar -xzf nav-action-id-fix1-20261128.tar.gz &&
python3 nav-action-id-fix1-20261128/apply_nav_action_id_fix1.py &&
bash /userdata/ROSWork/tools/deploy/verify_roscarapp_on_tspi.sh
```

安装器先核对限定文件集合、payload SHA、已知旧SHA或纯换行差异、目标路径及ROS停机状态，备份到outputs/backups/nav-action-id-fix1-*后复制并验新SHA。未知改动拒绝覆盖；重复安装一致文件跳过。不会启动ROS节点或发送目标。

本机56项消息替身逻辑测试通过，包含旧空ID不放行、明确ID提交→关联→安全路径放行→匹配结果停车、同坐标旧ID/旧结果隔离、不安全路径拒绝、无action server连接保持急停、单目标不重复提交，以及audit话题不会再注入第二动作的launch接线检查。不是板端ROS/actionlib集成验证；板端verify预期56项及最终PASS_ROSCARAPP_NOETIC_BUILD_AND_OFFLINE_CHECKS。

离线通过后只恢复原T6：启动唯一app_base(host192.168.208.140)、原起点/朝向加载room_loop_20261127_1、保持导航未使能，确认节点/goal_state/零输出；不重做T1～T5、不立即T7。下一次实际运动前继续按当次现场条件执行。

复验录包须额外包含/move_base/goal、/move_base/cancel、/navigation/emergency_stop、/rosout_agg和/move_base/global_costmap/costmap_updates，补齐本轮缺少的关联/日志/增量栅格证据。预期动作目标ID为navigation-supervisor-*，有效路径后goal_state转armed:following-validated-path；若路径不安全仍应拒绝，不能把所有不动都当本修复失败。

原两次实际点选坐标约[-0.008,-0.364]与[0.005,-0.495]，位于当时车身右侧附近，非原计划前方点。本缺陷与该差异无关；修复后的首次目标应重新核对现场位置与地图尺度，只选一个有余量的空闲点，不能默认旧点选自动重试。

回退：先停止app_base及nav core，按安装备份manifest恢复replaced文件并移除created文档，再重启。supervisor与launch必须成对恢复，旧版本会恢复已知空ID关联缺陷。保持旧失败bag及分析，不追认T6/T7通过。
