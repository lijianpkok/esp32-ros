# 固定18%开环电机测试（v11独立测试版）

用户指定按原约7分钟规模测试，保留177阶段的顺序、时长和443.7秒计划总时长。每个非零轮目标按原方向变为+18或-18，0仍不驱动；不使用速度PI调PWM。原先按速度排列的重复阶段现在只是同样18%的重复保持，不再代表低/高目标速度。测得counts/s继续保存，不用PWM百分比做速度跟踪评分。

## 实现及边界

- 固件版本 `chassis-duty18-test-v11-sta-batadc-wheel-only-delay5s-lidar40`，构建入口 `tools/build/build_duty18_firmware.py`。原v11速度版保留，不覆盖基线。
- TCP8086握手为独立 `STAGE5M_DUTY18_V1`，指令 `SET_DUTY 18 -18 <nonce>`，只允许-18/0/+18，仍使用当前连接nonce。SET_EDGES速度指令拒绝；普通ROS驱动不匹配此握手。
- 10kHz/10位PWM，驱动周期设置184/1023（名义18%，量化约17.99%）。不按实测轮速调占空比。直接换向先PWM/方向脚全0，等待120ms再反向；因此换向等待、停车、断连、500ms看门狗、非法命令均为0，不是全程持续18%。
- 20ms原采样/看门狗任务不改；WiFi STA/13dBm/禁省电、雷达、IMU、ADC采样、诊断数据发送沿用v11。当前ADC全程饱和的问题没有解决，电压只记录，不据此定因。
- 主机仍保留0.8秒诊断样本超时、dropped严格检查、独立STOP及3个新零输出样本确认。此次没有通过放宽门槛修复之前背压/欠压问题，不能保证固定18%就不会失联。

## 构建与烧录

已激活ESP-IDF5.1.4的ROSWork目录：

```powershell
python -B tools/build/build_duty18_firmware.py
```

独立产物在outputs/firmware/v11-duty18-test/run.*。最终构建run.20261126-000138-008717，应用838240字节，SHA-256=`2511af96788c8268e1164ef024ed704a261929eea95d337359747015157c0666`。最终版本将启动日志max_duty也明确为18；之前中间构建保留，安全入口选择最新通过且匹配哈希的测试版。

现场电池断开、USB单电源、车轮固定离地且串口/其他控制程序关闭后，原工程ROS目录使用安全入口：

```powershell
python tools/ros/flash-stage5m-calibration.py --profile v11-duty18 --port COM7 --confirm-usb-only
```

沿用身份/备份/分区一致/只写应用/独立回读/上电全零/STA/ADC门禁。此文档仅给出准备步骤，本轮未烧录或运动；不能把旧次现场确认当成本次可自动烧录的依据。

## 泰山派测试

将本次最新motor_diagnostic_session.py及.sha256传入泰山派并校验、备份安装。运行前停止所有ROS/导航/其他8086控制客户端，断USB后只接电池，固定车轮离地，人在现场可物理断电。在交互终端：

```bash
cd /userdata/ROSWork
python3 tools/diagnostics/motor_diagnostic_session.py --host 192.168.225.140 --duty18 --plan-only
# 上条只显示计划，无硬件访问；真正运行：
python3 tools/diagnostics/motor_diagnostic_session.py --host 192.168.225.140 --duty18
```

条件满足后现场口令为 `DUTY18_FIXTURE_SAFE`。缺少--duty18的旧速度模式会因握手不符停止，带--duty18连接普通v11也会因握手不符停止，避免把18错当成18counts/s。空格/Q/ESC/Ctrl+C停止；未能确认输出归零或程序失去响应时物理断电。

保留Status/Final motor output zero/Evidence及完整events/CSV进行事后核查；这不是闭环跟踪、故障修复或导航验收。
