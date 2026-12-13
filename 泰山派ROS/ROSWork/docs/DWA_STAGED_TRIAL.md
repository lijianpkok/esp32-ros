# DWA 分组优化：先临时试参，再决定持久化

后续用户已要求调整速度上限，新电脑默认导航上限为.20m/s和1rad/s，摇杆上限.20/.05/1.0、默认.10/.05/.50；导航禁倒车和A+B其余值保留，详见SPEED20.md。本文A/B旧低速试验参数与包保留为历史，不能在新速度源码上按旧脚本前提直接续测；新版本车上部署/烧录仍需单独验证。

日期：2026-11-30。适用 Noetic、地图1111、v11-linkfix1。既有T1～T8结果保留，本轮只比较导航顿挫。

当前工具版本：**readback-fix2**。保留recorder-ready-fix1的原生record、begin_write通知及.active包头/进程检查；进一步修正动态配置读回：update_configuration的服务返回值保存为dynamic-update-response.json，随后新建独立客户端等待初始parameter_updates并验证，不使用原客户端旧缓存。Noetic的get_configuration在缓存已存在时不会等待更新，而update_configuration返回的服务配置不会直接写入该缓存。

当前板端经独立只读客户端确认A已生效（min_vel_x=0.0，其余6项仍原值），但尚未完成A导航录制；本轮应用--resume-applied接着录制，不再请求改参。该选项严格要求当前完整参数匹配该阶段的最终值，否则退出。session分别保存改参意图/尝试/确认；stage_parameters_confirmed表示阶段当前参数已确认，续录时可为true而runtime_parameter_update_attempted仍为false。启动即打印Evidence，旧包与失败数据保留，不覆盖ROS工程。

## 当前交付范围

用户已明确更正为“B组整体顿挫比A组好”。A/B均有单目标成功和末输出归零的完整bag；B轮目标变号与低速区占比下降。因此本地启动用的 `navigation_planners.launch` 和 `dwa_local_planner_params.yaml` **已同步A+B，并包含D清理**：min_vel_x=0、min_vel_theta=.13、acc_lim_x=.20、acc_lim_theta=1.5、vth_samples=20。C的两个阈值仍为.05；不回退B、不叠加C。

板端当前运行时A+B已生效，板端源码持久化尚待部署包安装和重启后读参确认。安装包位于 `E:\Work\ROS\outputs\dwa-ab-defaults-20261130`，安装器只覆盖两个配置及对应的两个launch检查脚本，先检查已知旧SHA和ROS已停止，再备份。部署说明见包内README.md；当前不把电脑改文件当板端安装成功。

原候选与差异仍保留在 `E:\Work\ROS\outputs\dwa-staged-trial-20261130\candidates`。本轮前后的原始证据和用户更正历史见 `codex_work/dwa-A-validation-20261130`、`codex_work/dwa-B-validation-20261130`；起点估计相差8.08cm/5.79°，B左轮>160区零PWM比例仍偏高，不能宣布所有顿挫或长期通信问题解决。
固件、几何参数、摇杆倒车、安全层、costmap、AMCL、EKF均不改。

下面的A→B→可选C流程保留为试验方法。安装新默认后再次加载core将直接是A+B，普通--stage A/B的旧前提不会满足；如果仅复查当前A+B录包，使用--stage B --resume-applied，不要为了重跑旧步骤恢复旧参数。

| 阶段 | 本次改动 | 前提 |
|---|---|---|
| baseline | 不改参数，仅可选录制 | 原参数 |
| A | min_vel_x: -0.015 → 0.0 | 原参数 |
| B | min_vel_theta: 0.08 → 0.13；acc_lim_theta: 2.0 → 1.5；acc_lim_x: 0.30 → 0.20 | A已生效、审核后再试 |
| C，可选 | oscillation_reset_angle: 0.05 → 0.2；oscillation_reset_dist: 0.05 → 0.10 | A+B已生效、审核后再试 |
| D，候选文件清理 | vtheta_samples → vth_samples，仍20；删除penalize_negative_x | 确认实际vth_samples=20；随最终选定组持久化 |

试参脚本只调用当前组的 dynamic_reconfigure，不重置其他组；参数不符合前提则退出。不使用 `rosparam set` 假装已更新DWA对象，不改文件，不自动还原/启用/发目标/停车。

## 必须保留的源码边界

- Noetic DWA使用 `vth_samples`；其评分器没有 `PreferForward`，也没有读取 `penalize_negative_x`。当前错误字段恰与默认20相同，不把更名说成改善效果已验证。
- A只禁止DWA负的车体x速度。原地转向仍需要左右轮反向，A不能消除单轮反转，也不改变摇杆倒车。
- B的 `min_vel_theta` 不是所有弯道的绝对下限：轨迹发生平移且满足 `min_vel_trans` 时，角速度可以更小。按44.3mm/103mm/1476与1473计算，纯旋转0.13rad/s约71counts/s，但内侧轮仍可能落入1～60区间。
- C监视车体x/y/theta速度方向，不监视左右轮。限制在变号后形成；相对参考位姿的位移**或**朝向变化超过阈值就可重置，非必须两者满足或累计路程。因此不能保证消除内侧轮过零。
- `a*0.1` 检查只是10Hz动态窗口的基本可达性，不是连续起转、严格加速度或平顺性的承诺。

官方源码：

- https://raw.githubusercontent.com/ros-planning/navigation/noetic-devel/dwa_local_planner/cfg/DWAPlanner.cfg
- https://raw.githubusercontent.com/ros-planning/navigation/noetic-devel/dwa_local_planner/src/dwa_planner.cpp
- https://raw.githubusercontent.com/ros-planning/navigation/noetic-devel/base_local_planner/src/simple_trajectory_generator.cpp
- https://raw.githubusercontent.com/ros-planning/navigation/noetic-devel/base_local_planner/src/oscillation_cost_function.cpp
- https://raw.githubusercontent.com/ros/dynamic_reconfigure/noetic-devel/src/dynamic_reconfigure/client.py

## 板端第一步：恢复导航core，但不使能

当前已由用户确认完整导航core、enable提供者/navigation_supervisor、未使能和零轮反馈；**无需再次加载1111**。以下恢复命令仅供服务再次缺失时使用，避免另开第二套nav_core：

```bash
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
rosservice call /manager/load_map "map_name: '1111'"
sleep 3
rosnode list
rosservice type /navigation/enable
```

应有上述4个core节点，服务类型 `std_srvs/SetBool`。若仍无服务，先返回完整输出及原app_base终端错误，不继续试参。manager返回launch started不是核心就绪保证。
重新加载会结束原定位/清除临时试参；先保持摇杆禁用、导航未使能。摆位与AMCL地图位置/朝向要重新确认，历史+81°只适用于当时1111的位姿，不应无条件重发。

## 传入工具

电脑PowerShell，IP变化时使用当前实机地址：

```powershell
scp 'E:\Work\ROS\outputs\dwa-readback-fix2-20261130\dwa-readback-fix2-20261130.tar.gz' 'E:\Work\ROS\outputs\dwa-readback-fix2-20261130\dwa-readback-fix2-20261130.tar.gz.sha256' robot@192.168.208.146:./
```

泰山派：

```bash
cd ~
sha256sum -c dwa-readback-fix2-20261130.tar.gz.sha256 &&
tar -xzf dwa-readback-fix2-20261130.tar.gz &&
cd dwa-readback-fix2-20261130 &&
sha256sum -c checksums.sha256
source /opt/ros/noetic/setup.bash
source /userdata/ROSWork/ros_ws/devel/setup.bash
```

工具放在用户目录，不覆盖板端项目。加载core后，先在App禁用导航和摇杆；工具需观察连续约2秒位置固定、目标/PWM全零、cmd_vel零和emergency-stop，才允许改参。

## 先做A，一次只执行一个阶段

```bash
# 当前A已经生效，只续录，不再次请求改参
python3 ~/dwa-readback-fix2-20261130/dwa_staged_trial.py --stage A --resume-applied --duration 120
```

脚本核对DWA、core、完整A参数及零反馈，保存配置和运行参数，启动录包，再独立读取实际配置并严格比较。当前续录不调用update_configuration；只有看到 `READY` 才说明参数和录制已就绪。脚本不会启动运动。

若以后core已重新加载、min_vel_x恢复-0.015，则应去掉--resume-applied，使用普通--stage A流程；工具会严格要求原参数，启动录包后只改A，并分别核对服务返回配置和新客户端配置。不要为了重跑工具而重置当前已生效的A。

定位和现场条件确认后，由操作者在App使能导航、选择与基线相同的短目标。小车仅电池供电/USB断开、只有app_base及其core控制，路线/目标区无人跟随且可随时禁用/断电。不要重放bag驱动车辆。
结束后禁用导航和摇杆、确认停稳，等待采集结束；录制120秒不是运动时间限制，也不是停车命令。发生异常先自行停止车辆，不等脚本。

A录包审核并决定后，保持同一core/图/起始物理位姿和场景，才能分别执行下列**后续**阶段，不能三条连续运行：

```bash
# 仅在A审核后：B只改变B组，保留A
python3 ~/dwa-readback-fix2-20261130/dwa_staged_trial.py --stage B --duration 120
# 仅在A+B审核后且仍有需要：C可选
python3 ~/dwa-readback-fix2-20261130/dwa_staged_trial.py --stage C --duration 120
```

如中途重载core，参数恢复启动文件值；再次试B须先重新应用并核验A。脚本不会自行恢复顺序或自动连续测试。
每轮输出目录 `/userdata/ROSWork/outputs/ros/dwa-staged-trials/run.<UTC时间>-<阶段>`，包含session、dynamic-before/after、parameters-before、navigation.bag、录制日志。将**整个目录**SCP回电脑。

## 离线对比与最终持久化

`analyze_dwa_trial.py BAG --output NEW_JSON` 使用电脑现有rosbag-review-env运行；不连接ROS。对比同一阶段范围的倒车占比、前后切换、左右轮目标变号、1～60/61～160/>160目标区占比及反馈PWM零比例，另看目标结果、receipt间隔和现场观感。

工具分别输出完整bag和 `navigation_armed_only`；后者按最近收到的supervisor状态筛选，T7摇杆数据不会冒充DWA导航。变号跳过零，但不跨0.3秒以上间隔、目标边界或使能状态边界。PWM采用反馈样本比例，非50Hz真实控制周期占比，也非时间加权统计。发送目标话题没有PWM，不对它计算零占空比。

三份旧bag已用同一工具重算保存在 `ROSWork/outputs/verification/dwa-staged-trial-20261130/baseline-*.json`：导航非零raw倒车占比约22.83%（205/898）、30.99%（66/213）、23.30%（24/103）。与用户23%～31%趋势一致，切换和归类因窗口/零桥接定义不同，不能直接宣称精确复现用户所有计数。
这些数据支持先试A，但不足以排除所有电机/固件故障，也不足以对每次变号唯一归因。

实车结果确认后，选择A+D、A+B+D或A+B+C+D中的一组；停止core、备份板端两个原配置，部署候选launch和yaml，重载后用dynamic_reconfigure读取真实值并与候选表核对。回退用同轮备份的**两个文件一起恢复**后重载core。当前没有执行这些持久化操作，不改安全层和固件来掩盖顿挫。
