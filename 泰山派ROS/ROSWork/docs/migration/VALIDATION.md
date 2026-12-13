# 整理后验证记录

## 2026-11-26：执行用户通信修复方案，v11-linkfix1候选编译及90项回归通过

- 主机优先修复：非零运动期间0.3秒未见新DIAG即发STOP并锁定终止；迟到缓存解析前也检查盲区，电压帧不续命；0.8秒完整性门槛/设备500ms看门狗不放宽。清理阶段只豁免采集丢失异常，仍验证序号/时钟/样本合法性、本窗口STOP接受及3新零输出，不以ACK单独判停。
- DIAG_CMD按设备序号差和target/stop内容同步pending，遗漏独立记录；新event_dropped不直接抛ring overflow，ring_dropped在正常采集仍中止，旧dropped按不确定混合丢失处理。出现事件缺失或其他丢失的最终结果仍标采集不完整，未伪造PASS。CSV新增两种计数，分析给接收间隔和相对缓存分布，未同步时钟不称绝对单向延迟。
- 独立固件v11-linkfix1从v11生成器输入实施：控制器/PWM函数、control_task/停车保护逐字保持，13dBm/5秒/ADC/传感器不变；拆ring/event计数，旧dropped保留合计，控制socket设TCP_NODELAY，DIAG_INFO加firmware=v11-batadc-linkfix1等标签。
- 构建outputs/firmware/v11-linkfix1/run.20261126-002750-930692应用839792字节，SHA326e75bfc2b784a1b2f2b9669c03f7176cb031d1f30c9ee2d17d9f1afb6667bf；应用余208784字节，完整961步编译成功、日志无warning/error。7组C回归和90项主机回归通过（含fixed18/原v11/旧固件兼容），新增原故障dropped样本清理回放及0.3秒STOP/接受事件缺失测试。
- 用户板端实际确认iw存在、省电原on，执行关闭并完整复查off。直接SSH BatchMode因密码认证不可用未能连接，本轮未代为修改网络；用户执行是该项完成证据。重连/重启仍须复查，无持久网络配置变更。
- 配套tspi_wifi_link_check.sh记录真实网关和省电状态，运行75秒双路ping；避免依赖不同ping实现中-D/-w的含义，用timeout/stdout逐行时间戳。analyze_wifi_link.py汇总RTT分位数/尖峰；只准备和本机样例验证，未执行板端ping或零目标。
- 来源为用户附件cbfc11c4-f6ff-4ef0-806e-0468071700fb；已记录2节18650/手机热点/v11。1.48秒停顿与TCP_RTO1500ms相容但未抓包证明；不采信“电机/固件无故障”或“ADC一定硬件原因”等绝对结论，不改分压/功率或起步控制参数。
- 本轮未烧录/未运行车辆；主机脚本/固件等待现场部署，先保持零目标做链路对照再决定177阶段。详见docs/V11_LINKFIX1.md；证据outputs/verification/linkfix-20261126、独立构建目录。

## 2026-11-25：固定18%独立测试模式，177阶段/443.7秒（未烧录/未运动）

- 用户要求改为18%占空比，并选择保持原约7分钟规模。新增独立build_duty18_firmware.py，复用v11 STA/电压/传感器链路，替换控制应用为开环固定值；原v11/v10维护源码与可选构建均保留。
- 固件只接受SET_DUTY的-18/0/+18、当前连接nonce和STOP，独立STAGE5M_DUTY18_V1握手；速度SET_EDGES命令拒绝，普通ROS速度驱动握手不匹配。正反向过渡120ms输出0，保持184/1023名义18%，没有速度PI输出调整。
- 控制采样/500ms看门狗任务、5秒上电/auto_start0/断连零输出不变；主机0.8秒超时、dropped完整性与本次STOP关联3新样本确认不放宽。target/requested单位在此模式明确为PWM百分比，measured仍counts/s，不做速度跟踪比或把采集单位混用。
- 主机测试74项通过（11项fixed18协议/回环/来源，10项原v11环境/来源，22项烧录门禁，5项电压记录，14项停车/零目标，12项旧诊断）；5组C（固定18命令/换向/184原值、PI、诊断、v9头、电压换算）通过。最终完整961步交叉编译run.20261126-000138-008717应用838240字节，SHA-256=2511af96788c8268e1164ef024ed704a261929eea95d337359747015157c0666；应用分区余210336字节，构建日志无warning/error。
- 验证日志在outputs/verification/duty18-20261125，独立构建位于outputs/firmware/v11-duty18-test。烧录profile新增v11-duty18，保留原备份/只写应用/回读/启动全零/STA/ADC门禁；普通v11/旧profile选择回归通过。
- ADC饱和/原启动前欠压/接收停顿问题仍未解决，此模式不作为故障修复结论；此次只实现与离线编译/回环，不连接车辆，不自动烧录或运行电机。操作见docs/FIXED_DUTY18_TEST.md。

## 2026-11-25：v11（v9控制+STA+GPIO8电压）完整构建通过，未烧录

- 用户授权新增v11恢复v9电机控制、保持其他模块，随后提供200k/100k分压及BAT_ADC→GPIO8原理图，要求加入电压采集，并说明两节锂电池各满电4.2V。最终范围为v9控制/输出替换和独立电压组件；没有修改原维护firmware目录、ROS驱动/launch、WiFi逻辑、雷达/IMU或控制保护参数。
- 独立源码/构建：`outputs/firmware/v11-sta-v9-control/run.20261125-225746-731426/`，最终版本 `chassis-motor-tracking-v11-sta-v9-control-batadc-wheel-only-delay5s-lidar40`，DIAG_INFO为motor-tracking-v9/baseline_controller=v9。v9头SHA33d183451c93fdd13a8dac116f3b5b6b04f8c13640b916931e9e8784884f26a7和apply_tracking_locked与冻结部署版本一致，control_task采样/看门狗文本保持。
- 源码审计37项基线中只改7项/新增4项；变更为电机控制头与PWM应用、启动标识、电压板卡常量/任务启动/构建依赖及只读TCP电压输出。其他文件和sdkconfig与v10逐字节一致。原v10构建和安全profile仍可用；早先不含电压的v11中间构建保留，但最终profile拒绝误选它。
- 电压ADC1_CH7/GPIO8，12位、12dB、eFuse曲线拟合校准，200k/100k倍率3。后台约10ms采样、串口1Hz、TCP8086约10Hz缓存快照；无ADC调用进入电机控制任务。DC_IN及启动以来采样最低值/valid/calibrated/saturated/errors/reset_reason明确记录；非校准时只报raw，不用猜测电压。按2S8.4V核对输入2.8V。
- 应用839536字节，SHA-256 `61640cdd9852d2293116b0461e02126de90265a272dd314f7438081ef9fec9d8`，1MiB应用分区剩209040字节；原分区表哈希不变。ESP-IDF5.1.4完整961步编译及链接成功，idf-build.log未见warning/error。
- 主机回归：7项来源/范围保留、20项烧录门禁（v11校准电压/STA/v9标识要求）、5项电压解析/CSV分析、14项停车/零目标和12项旧诊断，共58项通过；6组C测试（命令/编码器、PI、电机诊断、v9短包/换向、IMU协议、电压换算/格式）通过。POSIX TCP socketpair回归未在Windows执行；测试不连接车辆。
- 烧录入口新增v11-sta，读取独立review/源码/配置/产物哈希，保留身份/原备份/写前备份/只写应用/独立回读/上电零输出门禁；兼容v10/旧profile。诊断新版可保存BATTERY电压事件、battery.csv/范围，原协议字段和运动门槛不变。
- 验证证据 `outputs/verification/v11-sta-v9-control-20261125/` 的before、host-checks.json、各测试日志及run_checks.py；构建目录的source-review.json/source-changes.diff/roswork-v11-build.json包含审计及产物。详细使用见docs/V11_STA_V9_BATTERY.md。
- 未烧录/上电测压/电机复测；ADC额定/高阻分压误差、实际校准可用性、真实采样负载和TCP兼容需现场验证。DC_IN不是3.3V，10ms采样及网络传输无法保证捕获亚毫秒压降或掉电前最后数据；不能以软件监测加入认定原欠压假设已证实。

## 2026-11-25：用户单电池静止与手推零目标完整复核通过

- 按用户实际供电说明，run.i09z2_2c为单电池静止、run.zdu0zlhl为单电池手推；原软件默认USB-only字段保留并单独注明差异，不将其当作供电检测结果。
- 全量数据：静止3007样本/60.118653秒/最大主机间隔129.481ms，手推3008样本/60.139978秒/118.596ms。两轮seq连续、设备t_us与dt_us一致、ring dropped0、requested/target/duty全零，最终STOP关联3个新零输出样本确认通过。原始CAPTURE_COMPLETE_ANALYSIS_REQUIRED状态不改写，离线审核结论为PASS_RECORDED_ZERO_TARGET_LINK。
- 静止位置保持0/0；手推位置变化与正负测量符合人工推动，不能当作主动电机跟踪性能。每轮999条发送/998条接受，最终一条额外STOP未收到接受即关闭，但最终确认样本均对应已接受的清理STOP，未声称全部发送已确认。
- 证据及SHA-256在工作区codex_work/motor-diagnostic-battery-result-20261125/review.json、review_runs.py与复核结论.md；原始目录未修改。本轮没有连接设备或发送命令。
- 本结论不覆盖主动电机驱动。原run.ftpbaxa9失败原因仍待运行时间/复位或电压证据；无仪器时先补软件证据，不直接提高初速、重跑全套或放宽故障门槛。

## 2026-11-25：USB零目标60秒链路实采复核通过，电池对照仅准备

- run.9ler9etw：session确认USB单电源/电池断开、zero_only=true，1个60秒STOP阶段完成。3008样本seq18377～21384连续，设备时间跨度60.14秒，最大主机接收间隔0.131717秒，ring dropped0；目标/PWM/位置/delta全零，1010条发出命令全部有接受事件，最终STOP关联3个新零输出样本通过。
- 原始结果CAPTURE_COMPLETE_ANALYSIS_REQUIRED保留，离线复核结论为PASS_USB_ZERO_TARGET_LINK_ONLY。证据位于工作区codex_work/motor-diagnostic-zero-result-20261125，未改原采集文件。
- 用户怀疑低速负载导致供电压降/复位。目前原运动失败没有复位日志或电压证据，不能以USB零目标通过认定欠压根因。当前sdkconfig已启用ESP_BROWNOUT_DET，先前手动USB重启日志不代表原故障复位原因。
- 新增零目标工况供电声明 `--zero-only --zero-power battery`，固定60秒STOP及专用现场确认；缺少--zero-only时拒绝电池零模式选项，USB仍默认。14项停车/零模式测试及12项原诊断回归共26项通过，两个CLI plan-only均为60秒/无硬件访问。新选项仅电脑准备，未部署或执行电池对照。
- 不改变电机参数、启动速度、固件或超时门槛；原run.ftpbaxa9仍未通过，不能追认停车或地面运动性能。

## 2026-11-25：新USB启动日志与零目标通信采集入口（未硬件运行）

- 用户串口日志显示新启动在5秒稳定等待后正常进入v10-sta；7组motor_outputs均全0，BMI270初始化成功并出现8084 STREAM_READY。WiFi初始断开reason2/205后自动重连LI，10.857秒取得192.168.225.140；不能将这次启动过程外推为原运动失联原因。缺少ESP-ROM及RESET_REASON开头，按键复位有效性仍未确认。
- 新增主机诊断 `--zero-only`：固定60秒STOP阶段，发送入口拒绝非零目标，收到非零目标/PWM终止；保留0.8秒样本超时与已修复的独立1秒停车确认，现场USB单电源/电池断开口令为ZERO_TARGET_USB_ONLY。原177阶段运动模式和现场条件保持不变。
- 新增3项零模式回归加原9项停车确认、原12项诊断回归共24项通过；CLI零模式plan-only为1阶段/60秒且无硬件访问，原计划仍177阶段。ROSWork和原工程同源脚本已同步。
- 证据及分发：工作区codex_work/sta-usb-link-20261125（用户日志/结构化核对）、codex_work/motor-diagnostic-zero-link-20261125（脚本及LF校验文件）。尚未部署/运行到泰山派，不将准备工具视为网络故障修复通过。未改固件或访问设备。

## 2026-11-25：离地诊断接收中断与停车确认修复（未硬件复测）

- 用户真实采集run.ftpbaxa9完成8/177阶段、1364样本，第9阶段右30/左0开始后固件消息中断；原始error/cleanup_error均为诊断样本过期，最终停车未确认。最后零输出样本来自此前停车阶段，不能当作最终停车证据；原始失败不得追认通过。
- 确认并修复主机诊断清理复用过期last_progress的缺陷：使用独立1秒STOP-only窗口，关联本次DIAG_CMD接受事件，至少3条新样本cmd_seq/设备时间不早于该STOP且target/duty全零才确认。正常运动阶段0.8秒超时保持不变，未改固件或电机参数。
- ROSWork和原工程tools/ros的诊断脚本同步修复；新增9项回归，覆盖过期后迟到停车反馈、静默超时、旧样本、无STOP确认、少于3样本、非零输出、断连及原运动门槛。原12项诊断回归也通过。测试为电脑mock/本机回环，不连接车辆。
- 证据与说明：工作区 `codex_work/motor-diagnostic-failure-20261125/` 的evidence-review.json、regression-results.json、测试日志及复核结论.md；原始证据只读保留。修复分发文件为codex_work/motor-diagnostic-stopfix-20261125，尚未板端部署/硬件验证。
- 原先接收中断的根因仍待系统/ESP32日志；不放宽超时或完整采集门槛。当前要求物理断电、不重跑运动，未收到用户断电明确确认。此前固件烧录和静止话题/TF结果保留，不能覆盖本次失败。

## 2026-11-25：v10 STA 烧录回读与启动验收通过

- 用户执行原工程v10-sta安全烧录入口，证据 `../outputs/ros/stage5m-calibration-flashes/run.20261125-204616`（相对ROSWork）；flash-result/startup-result均PASS。独立读回825184字节，与候选SHA-256 `c14e53e51b6e66ca78be06f9dad2d6a7e5d05b722bf1388346ff8dafe69da4c9`一致；原应用1MiB已备份，没有写bootloader/分区表，未发送电机命令。
- 39组启动样本六路电机输出全零；STA连接LI取得192.168.225.140/24、网关192.168.225.206，13dBm与WIFI_PS_NONE检查通过。三服务8082/8084/8086出现READY，BMI270初始化成功；雷达UART接收递增且无帧/溢出错误，但尚无客户端传输或ROS话题验收。
- 电脑connection.yaml已把host更新为实际DHCP地址，README同步；泰山派同文件仍待修改。DHCP保留、电池供电网络、泰山派三端口、离地运动及地面导航均待验证，旧v9历史验收不作替代。
- I2C删除驱动报错发生在首次安装前的无条件清理调用，随后BMI270成功初始化并开启服务；本次仅记录，不修改固件或重刷。

## 2026-11-25：Windows ESP-IDF 5.1.4 安装与 v10 STA 完整构建通过

- 安装目录为用户更正后的 `E:\APPData\Espressif`：源码 `esp-idf-v5.1.4`、独立Python3.11.9 `python311`、配套工具 `tools`，虚拟环境 `tools/python_env/idf5.1_py3.11_env`。未修改全局 PATH。
- 全新PowerShell激活及重复激活均通过；工具版本为Xtensa GCC12.2.0（`esp-12.2.0_20230208`）、CMake3.24.0、Ninja1.10.2；`pip check` 返回无损坏依赖，官方Python依赖检查通过。SDK报告 `v5.1.4-dirty`：官方包在Windows解压后的可执行位差异与14个POSIX链接转换导致Git工作区标记；源码普通文件均与ZIP的长度/CRC一致，未修改SDK功能实现。
- 原生ESP32-S3配置、959步编译/链接及应用分区大小检查通过，`ros_car.bin` 为825184字节，1MiB应用分区剩余223392字节（21%），SHA-256为 `c14e53e51b6e66ca78be06f9dad2d6a7e5d05b722bf1388346ff8dafe69da4c9`。
- 已生成并实际通过 `v10-sta` 本地选择校验的元数据：`firmware/build/roswork-firmware-build.json`，状态 `BUILT_NOT_FLASHED`，网络版本为 `chassis-motor-tracking-v10-sta-wheel-only-delay5s-lidar40`。未连接串口、烧录或发送电机命令；实际DHCP IP及实车验收仍待完成。
- 证据：`outputs/verification/esp-idf-5.1.4-20261125/result.json`、工具版本/依赖/激活日志、`build-logs/`和`artifacts/`。安装过程日志在 `E:\APPData\Espressif\downloads\esp-idf-install-transcript.txt`，Python安装日志同目录。
- 同步修正 `update_inventory.py`：按现有 `.gitignore` 跳过固件/ROS编译目录和生成的sdkconfig，防止首次本机编译后把产物误收进源码清单；固件构建配置另由烧录元数据单独校验。
- 2026-11-24“缺少ESP-IDF环境、尚未编译”的限制在本轮已解除；ROS/真实网络、硬件与POSIX TCP回归的未验证边界不变。

## 2026-11-24：v10 STA 源码与安全烧录方案 A（未编译、未烧录）

- 按用户方案将 ROSWork 网络从 AP 改为 STA/DHCP，连接 `LI`，断线重连，设置 `WIFI_PS_NONE`，保留 13dBm、NVS 初始化、上电5秒等待和 v10 控制/通信源码。新网络版本为 `chassis-motor-tracking-v10-sta-wheel-only-delay5s-lidar40`。
- 原工程 `tools/ros/flash-stage5m-calibration.py` 新增 `v10-sta`，使用 ROSWork 的 `firmware/build/ros_car.bin`。`build_firmware.sh` 成功后生成哈希元数据，烧录前检查源码、sdkconfig、应用、分区表和 flasher_args；保留身份、备份、应用分区写入、回读及上电零输出门禁，并检查 GOT_IP/禁用省电，可选校验保留 IP。
- 电脑端验证通过：18项离线烧录/构建门禁；实际 `wifi_ap.c` 的主机桩编译及事件测试；5组原有 C 回归（命令/正交编码、PI、诊断、v10 跟踪模型、IMU 协议）；设备时钟与运动学10项；Python/XML/URDF 静态64文件、Bash语法及CLI。主机桩中的IP和烧录流程均为模拟数据，不代表连接真实设备。
- 哈希核对确认：`closed_loop.c`、`wheel_tracking.h`、`main.c` 与改动前 inventory 一致；`initialize_nvs()` 内容一致；`connection.yaml` 未修改，等待真实 DHCP 地址，未用示例地址代替。所有三路服务仍监听 `INADDR_ANY`。
- 证据：`outputs/verification/v10-sta-20261124/` 下的 `checks.json`、各检查日志、`run_validation.py`；改前文件与哈希见 `before/` 和 `before-sha256.json`。元数据生成器/烧录回归可在原工程运行 `python3 -B tools/ros/test-flash-stage5m-calibration.py -v`；STA主机测试在 ROSWork 运行 `python3 -B tests/firmware/test-wifi-sta.py`，也已接入固件容器验证入口。
- **未完成项**：当前 Windows 未配置 ESP-IDF 5.1.4/IDF_PATH，没有 Docker CLI 或已注册 WSL Linux 发行版；未生成新 `ros_car.bin`。MinGW 没有 POSIX socketpair 环境，TCP发送回归本次未执行；完整 Noetic 启动/编译及实车验证未执行。2026-11-22 的旧 AP 构建与实车 v9 验收均不能替代本次验证。
- 未访问串口、写 Flash、切换电脑/泰山派 WiFi 或发送电机命令。后续先在 ESP-IDF 5.1.4 环境构建，再按 USB 单电源/电池断开/轮子离地条件验收；读取 GOT_IP 更新 `connection.yaml`，完成网络、零速度和离地诊断后再落地。
- WiFi 事件和省电接口依据：[ESP-IDF 5.1.4 ESP32-S3 WiFi 官方指南](https://docs.espressif.com/projects/esp-idf/en/v5.1.4/esp32s3/api-guides/wifi.html)。本次只更新网络，未把协议时间戳或控制律问题归因于省电配置。

## 2026-11-24：补齐成功实车基线的 DWA 参数迁移

- 修正 `navigation_planners.launch` 的 `acc_lim_theta` 覆盖值：0.8 → 2.0；显式设置 `twirling_scale=1.0`，与现有 YAML 和 `run.ECy8TTce/parameters-ready.yaml` 一致。
- 更新 `tests/check_launch.py`，核验两项调优参数以及保持不变的速度、加速度、到点容差、位置锁存和全局/局部膨胀半径。
- 本次静态检查通过：Python/XML/URDF 等62个文件；核对导航 include 和参数加载顺序、10项DWA参数、0.15m膨胀半径、原YAML字节一致性，全部符合基线。与旧已安装 launch 对比，其余 param 覆盖值均未改变；最终运行参数预期仅 acc_lim_theta 从0.8变为2.0（twirling_scale 原已通过 YAML 生效为1.0）。
- 本机 UTF-8 模式下设备时钟与运动学10项回归通过；固件38个文件哈希与迁移清单一致，本次未修改固件。
- 证据：`outputs/verification/dwa-migration-20261124/audit.py`、`audit.json`、`native-tests.log`、`structure.log`。
- **验证限制**：当前会话 WSL 返回 `WSL_E_DISTRO_NOT_FOUND`，无法访问历史 `Ubuntu-22.04` 及 Noetic 镜像。本次没有重新执行 `roslaunch --dump-params`、`tests/check_launch.py` 或完整 Noetic 编译/冒烟；静态审计不是 ROS 参数展开验证。下方2026-11-22的PASS记录保留为历史，当时 acc_lim_theta 实际为0.8。
- 下次在可用 Noetic/Docker 环境运行 `ROSWORK_ROS_IMAGE=ros-course:noetic-stage7 bash tools/build/verify_ros_final.sh`，检查新生成的 `navigation-params.yaml` 中 `/move_base/DWAPlannerROS/acc_lim_theta: 2.0`、`twirling_scale: 1.0`，并要求更新后的参数检查通过。
- 本次未连接小车、烧录或发送运动命令；板上固件按历史记录仍为v9-comm1。`firmware/` 保留v10候选，不作为成功实车基线。ROSWork整理后的入口仍需独立实车复验；绕障、长距离、连续多目标和厘米级停车均未因本次迁移获得验收。

## 2026-11-22：初次整理验证（历史）

验证日期：2026-11-22。证据：`outputs/verification/20261122-163416/`。

| 检查 | 结果 |
|---|---|
| Python/XML/URDF 结构、功能包重名、脚本安装引用 | 通过 |
| ROS Noetic 六包 catkin 编译和 install | 通过 |
| 设备采样时钟、运动学、安全门、目标/路径生命周期 | 22项通过 |
| 建图/导航/EKF launch 展开及参数 | 通过；轮径/CPR/限速/TF 发布归属保持现行值 |
| 自定义连接 YAML 与 host 覆盖传递 | 通过，底盘/雷达/IMU 三路一致 |
| 隔离 roscore + 安全门 + supervisor | 通过；默认锁定，缺地图目标被拒绝，输出均为零 |
| 诊断分析工具包导入与 CLI | 通过 |
| 固件闭环命令、PI、诊断、跟踪模型、TCP发送、IMU协议 | 6组通过 |
| ESP-IDF 5.1.4 ESP32-S3 完整编译及链接 | 通过 |
| 实车 RViz 资源最终核对 | 通过；DWA 话题及5cm/5deg初始位姿参数，单独解析检查 |
| 实测地图来源 | 与已通过导航记录的 PGM SHA-256 一致 |

固件 `ros_car.bin` 为824832字节（应用分区剩余21%），SHA-256：

`c9686e4e43bd95652742f997f5a14acff9c2d8fd9311936c3dbbc95715ee19e1`

固件产物及其目录结构、flasher_args.json、sdkconfig、链接 map、SHA256SUMS 已保存于证据目录。日志中的烧录命令是 ESP-IDF 构建工具的标准提示，本次没有执行。

验证使用本机已有 `ros-course:noetic-stage7` 与 `espressif/idf:v5.1.4` 镜像，镜像 ID 有记录。源码绑定为只读，容器断网，从 ROSWork 复制到全新临时目录进行编译，不挂载原工程。没有使用原工程的 build/devel 结果。镜像名称保留历史名称，不影响源码来自 ROSWork。

最终 RViz 文件改为现行实车专用资源，以保留 DWA 显示与已调好的初始位姿协方差；此资源检查由 `tests/check_rviz.py` 完成。最终还同步导入期间更新的 DWA YAML，保留 Stage 启动覆盖顺序；上位机重新执行完整离线验证，最终证据目录见下文。

本机 Windows 的 Python 未安装 PyYAML，因此 RViz YAML 检查在既有 ROS 容器中执行通过，无需向 Windows 安装依赖。

没有连接小车、操作Wi-Fi、烧录Flash或发出实车速度命令。新的 supervisor 和固件分文件版本仍需实车复验；旧实车通过记录不能替代此版本验收。可选 IMU/EKF 只验证配置与 TF 归属，默认导航仍采用当前实测通过的纯轮里程计。

早期失败日志保留在其他时间戳目录供审计；以上最终证据为通过版本。日常复验运行 `bash tools/build/verify_in_containers.sh`。

最终上位机复验：`outputs/verification/final-ros-20261122-163913/ros.log`。最新 YAML、实车 RViz、地图安装均纳入此轮六包编译/安装、22项回归、launch参数检查及ROS冒烟测试，全部通过。固件仍以 `20261122-163416` 中的同一通过产物为准。
