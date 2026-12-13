# v11通信修复1：执行范围与验证顺序

按用户2026-11-26粘贴方案执行，电池为两节18650，ESP32和泰山派同连手机热点LI。方案中的“固件完全无故障”“确定为TCP RTO”“ADC一定硬件故障”是待证实判断，不作为实现前提。

## 已执行

- 主机诊断：非零运动期间超过0.3秒未见DIAG即发STOP并锁定退出；后续反馈回来也不恢复非零目标。0.8秒完整性超时和设备500ms命令看门狗保留。过迟到达的缓存不能在解析时清掉已发生的盲区；电压消息也不刷新运动样本时钟。
- STOP清理：有界1秒窗口继续接收带丢失标记的样本，不因该标记立即中断；仍要求当前窗口已发送且被接受的STOP，以及其后3条设备序号/时间有效的新零目标/PWM样本。只有ACK、旧零样本、缺确认或非零输出仍不通过。
- 接受事件：按设备cmd_seq递增差值和目标/stop内容对齐pending，不盲目popleft；记录遗漏命令及不确定性。事件丢失不会伪造成完整采集：最终状态会标CAPTURE_INCOMPLETE_DIAGNOSTIC_EVENTS，环样本丢失正常采集仍中止。
- 独立v11-linkfix1固件：同一v9控制和PWM应用、同一control_task/看门狗/传感器/ADC/13dBm；新增ring_dropped/event_dropped，旧dropped保留两者之和，方便旧主机兼容。建立控制连接时要求设置TCP_NODELAY；DIAG_INFO追加firmware=v11-batadc-linkfix1 loss_counters=split tcp_nodelay=1。
- 泰山派：用户实际查询省电on、执行set power_save off，再查询得到off。已验证本次会话关闭，未改NetworkManager持久配置，重连/重启需复查。

新的构建入口为 `python -B tools/build/build_linkfix_firmware.py`，保留普通v11和固定18%测试固件，不覆盖原构建。通过构建为run.20261126-002750-930692，应用839792字节、SHA-256=326e75bfc2b784a1b2f2b9669c03f7176cb031d1f30c9ee2d17d9f1afb6667bf。

90项主机回归及7组C测试/完整交叉编译通过，无车辆操作；POSIX socketpair C回归未在Windows执行。新固件尚未烧录，修复主机脚本尚需传到泰山派。

## 先部署主机和做零目标验证

电脑发布目录 `E:\Work\ROS\outputs\v11-linkfix1-20261126` 包含主机脚本及SHA、WiFi采集脚本、分析脚本和固件。先在电脑PowerShell：

```powershell
Set-Location 'E:\Work\ROS\outputs\v11-linkfix1-20261126'
scp motor_diagnostic_session.py motor_diagnostic_session.py.sha256 tspi_wifi_link_check.sh analyze_wifi_link.py robot@192.168.225.146:./
```

泰山派robot终端：

```bash
cd ~
sha256sum -c motor_diagnostic_session.py.sha256
# 必须看到OK才继续
cp /userdata/ROSWork/tools/diagnostics/motor_diagnostic_session.py /userdata/ROSWork/tools/diagnostics/motor_diagnostic_session.py.before-linkfix1
install -m 644 motor_diagnostic_session.py /userdata/ROSWork/tools/diagnostics/motor_diagnostic_session.py
install -m 644 tspi_wifi_link_check.sh /userdata/ROSWork/tools/diagnostics/tspi_wifi_link_check.sh
install -m 644 analyze_wifi_link.py /userdata/ROSWork/tools/diagnostics/analyze_wifi_link.py
iw dev wlan0 get power_save
```

停止原ROS和其他8086客户端，按现场条件只使用电池、USB断开，车轮保持离地。第一个终端采集两路带时间戳ping75秒，并再次设置/验证当前省电关闭：

```bash
cd /userdata/ROSWork
sudo bash tools/diagnostics/tspi_wifi_link_check.sh 192.168.225.140 --disable-power-save
```

第二终端启动零目标（同现有v11握手兼容，不必先烧录新固件）：

```bash
cd /userdata/ROSWork
python3 tools/diagnostics/motor_diagnostic_session.py --host 192.168.225.140 --zero-only --zero-power battery
```

仅在供电/离地条件满足时输入ZERO_TARGET_BATTERY_ONLY。两轮结束后保留Evidence目录；ping目录可运行 `python3 tools/diagnostics/analyze_wifi_link.py 实际ping目录` 得到丢包/RTT的p50/p95/p99及>300ms尖峰。诊断analysis.json给主机样本间隔与相对缓存延迟分布；未做时钟同步，它不是绝对单向延迟，也不证明重传。

若iw缺失或没有网关，脚本会明确记录/停止相关变更，不猜网关、不安装依赖；不修改全局防火墙、网络拓扑或永久省电配置。5G手机热点与双跳路径仅是排查线索。

## 新固件部署门禁

本轮未烧录/未运动。需要部署固件时，在当次确认电池断开、仅USB供电、轮子离地且串口空闲后，原工程ROS目录用：

```powershell
python tools/ros/flash-stage5m-calibration.py --profile v11-linkfix --port COM7 --confirm-usb-only
```

保留身份/原备份/写前备份/只写应用/独立回读/上电零输出/STA和ADC数据门禁。先零目标链路与采集完整性验证，再决定是否有条件恢复177阶段；不根据本地回归就宣称热点失联已修复。

## 没有擅自更改的事项

TX功率保持13dBm，这是原先供电启动问题下的设定，不在此混改电机参数或功率。没有调低起步阈值、关闭欠压或扩大样本超时。ADC过去仅USB读到8.5V、本次电池全程4095，因此换算值仍无效；2S分压理论2.8V不等于已确认实物正常，未改硬件/倍率。USB对照结果也不能单凭raw高低唯一定位某一电阻开路或接错网络，需查实物连接与实际电压。
