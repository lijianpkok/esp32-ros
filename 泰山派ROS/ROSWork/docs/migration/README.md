# 迁移说明

## 来源

上位机驱动采用 `tools/ros/stage5m_drive_ros.py`，不是课程串口驱动；安全门采用 `stage7_navigation_safety.py`。
导航配置采用维护后的第15章包，并按 `prepare-stage7.py` 和 `stage7-assets/real_navigation_low_speed.launch` 实际覆盖顺序保留参数。
雷达采用当前实车 TCP/PTY 实现和经 prepare-stage5 修复的 ldlidar；导航含当前 base_local_planner 空区间补丁。
下位机由现行集成入口和 closed-loop overlay 的源码快照整理，最新控制候选为 v10。保留 wire 协议、控制增益、任务周期、PWM、安全阈值和启动顺序。

`source-map.json` 记录导入来源和原始哈希；`inventory.json` 记录整理后文件哈希；`dependency-evidence` 记录上游/工作副本差异。

## 结构变化

1. 将 Stage 命名话题迁移到 `/chassis/*`、`/navigation/*`，`/cmd_vel`、`/odom`、`/scan` 保持标准接口。
2. 底盘驱动封装成 Python 包，标定值允许通过 YAML 配置，默认值保持实车标定。
3. 将实车检查脚本中的目标/全局路径检查与心跳、取消、解锁流程提取到 supervisor。启动和重启均锁定；需明确调用 `/navigation/enable` 才处理新目标。
4. supervisor 保留15秒规划等待、0.20米终点关联和未知/致命路径格检查，没有新增目标距离/朝向限制。按 action ID 区分旧任务结果。
5. URDF 统一发布固定 TF，替代 Stage localization 的重复静态发布；雷达组合位姿仍为相同安装关系。
6. 固件按现有函数边界拆分板卡、编码器、Wi-Fi、TCP、雷达、IMU。闭环控制状态机和算法保留在 control 中，避免在这次迁移同时改写控制律。
7. 现行协议中的 STAGE 前缀为兼容既有板上固件而保留，不代表依赖旧目录。

## 验证边界

新的 supervisor 封装和新的固件编译单元需要实车复验。离线回归和构建通过不能代替当前负载、传感器、地面导航验收。
IMU/EKF 是可选路径，当前默认仍为纯轮里程计；可选路径的 launch/构建检查不表示实板融合精度已验收。

## 维护

后续运行与测试均维护 ROSWork 中的源码；旧工程作为历史基线保留。不要把旧 Stage 测试通过自动等同为整理后版本已完成实车验收。
初次导入脚本归档于 `import-scripts/*.py.txt`，仅供审计，不作为日常工具执行；构建不依赖旧目录。
源文件中的原有许可声明保留；自研包 license 的 TODO 需要项目所有者决定，迁移未替原作者重新授权。

连接配置通过 bringup 传给底盘、雷达和 IMU，host 参数可覆盖 YAML；默认纯轮里程计。实测地图按历史导航记录中的 PGM 哈希精确复制，必须显式选用，没有自动地图选择。

固件控制文件仅将端口与电机引脚的字面常量改为 board_config 引用，保留原值；增益、限幅和控制计算未改变。固件组件显式声明 sensors→protocol/transport、control→motor/transport 的链接依赖。

source-map 中 `.migration/reference_ws` 表示当时 prepare-stage5/7 生成的临时输入，导入后已清理；生成器和上游差异见 dependency-evidence。整理后的完整目录由 inventory 记录。

初次导入时已重新复制更新后的 real_robot/dwa_local_planner_params.yaml，并保留两次来源哈希；但当时 navigation_planners.launch 仍把 acc_lim_theta 覆盖为0.8，旧参数检查也断言0.8。该历史验证不能作为 run.ECy8TTce 参数已完整迁入的依据。

2026-11-24 补齐迁移：navigation_planners.launch 与 YAML 统一为 acc_lim_theta=2.0、twirling_scale=1.0，与原 Stage 入口及成功实车 run.ECy8TTce 一致。参数检查同步核验速度、加速度、到点容差、位置锁存及两张代价地图的0.15m膨胀半径；其余运行参数保持不变。验证结果见 VALIDATION.md 最新记录。

本次仅迁移 ROS 上位机参数，通信修复沿用现有实现。板上已验收固件按历史记录为 v9-comm1；firmware/ 仍是 v10 候选，部署上位机无需编译或烧录该固件。更换为 v10 后须独立实车验收，不能沿用 run.ECy8TTce 的成功结论。
