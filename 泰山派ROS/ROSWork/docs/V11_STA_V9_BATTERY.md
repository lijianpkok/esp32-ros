# v11：v9电机控制、现行STA链路与DC_IN电压记录

v11是独立构建，保留当前v10 STA的WiFi、TCP部分发送/背压修复、设备时间ODOM、雷达、BMI270、GPIO标定及保护，仅恢复冻结v9电机控制/输出，并按用户新增需求加入电压监测。

## 产物与构建

在已激活ESP-IDF5.1.4的ROSWork目录执行：

```powershell
. 'E:\APPData\Espressif\Activate-ESP-IDF-5.1.4.ps1'
Set-Location 'E:\Work\ROS\ROS\ROSWork'
python -B tools/build/build_v11_firmware.py
```

每个新PowerShell都需激活；仅cd到项目目录不会设置IDF_PATH。构建入口现于生成目录/运行测试前检查IDF_PATH和5.1.4版本，未激活会提示上述命令，避免测试后才出现KeyError。

构建从已校验的v10基线复制到独立 `outputs/firmware/v11-sta-v9-control/run.*/source`，按哈希限定改动范围；不覆盖 `firmware/` 或原v10应用。冻结v9源来自原工程已核对构建，故本入口需要ROSWork外的原工程证据目录，不能只复制ROSWork后假定其存在。

最终标识为 `chassis-motor-tracking-v11-sta-v9-control-batadc-wheel-only-delay5s-lidar40`。DIAG_INFO沿用 `revision=motor-tracking-v9 baseline_controller=v9`，现有支持v9的诊断程序仍能握手；完整固件标识看启动日志/烧录结果。只有包含batadc的新v11产物被本次v11-sta入口接受，之前无电压的中间v11构建不是最终发布版。

## 电压接线及数据

用户原理图：DC_IN → R8(200kΩ) → BAT_ADC(GPIO8) → R9(100kΩ) → GND。ESP32-S3上为ADC1通道7，12位、12dB衰减，使用ESP-IDF曲线拟合/eFuse校准。

换算：`DC_IN_mV = calibrated_ADC_mV × (200k+100k)/100k = ADC_mV × 3`。用户说明两节锂电池每节满电4.2V；按2S满电8.4V核对，ADC端为2.8V。该算法按实际分压器测量，不依赖软件猜测电池节数；未实施自动低电关机、补偿控制或阈值停车。

- 独立低优先级任务名battery_adc，按10ms调度采样；电机20ms控制任务不调用ADC读取/校准，仅读取任务缓存。
- 串口约1Hz打印 `STAGE5I5_BATTERY {...}`，8086控制连接约10Hz追加 `BATTERY {...}`。沿用原三端口，不新增客户端或改变握手命令；诊断采样不因电压消息刷新0.8秒电机样本超时。
- 字段包括seq、t_us、raw、adc_mv、input_mv、启动以来采样最低min_input_mv、valid、calibrated、saturated、errors和reset_reason。电压单位为mV。
- 校准不可用时保留raw，adc_mv/input_mv为-1且valid=0；读取失败/饱和明确标志。USB单电源时DC_IN若未供电可能读到0，这不能当作已接入电池。
- 新诊断脚本显示DC_IN，原始事件为battery_voltage，分析导出battery.csv及电压范围；电机samples.csv格式保持原有字段，旧固件无BATTERY行仍能分析。两份CSV以设备t_us对齐。

记录的是**DC_IN，不是ESP32的3.3V**。10ms软件采样和启动以来采样最低值无法保证抓到更短的瞬态；芯片失电前最后一次读数也可能来不及传输。名义200k/100k阻值误差、较高源阻抗、噪声及ADC误差需实物核验，当前没有用户仪器校准或实测准确度结论。此次不更改硬件电路。

## 验证和烧录

v9控制头与历史已部署版本SHA-256一致，apply_tracking_locked函数逐字一致；v10采样/看门狗control_task不改。37个原固件文件中7个因控制/电压/版本标识更新，另新增4个电压组件文件；范围外的WiFi逻辑、传感器、协议、引脚及sdkconfig逐字节保持。

最终应用839536字节，SHA-256：`61640cdd9852d2293116b0461e02126de90265a272dd314f7438081ef9fec9d8`，应用分区余209040字节。ESP-IDF完整961步编译成功；7项来源/范围检查、20项烧录门禁、5项电压解析/保存、14项停车/零目标、12项旧诊断共58项主机测试及6组C测试通过。测试使用主机模拟/回环及交叉编译，未验证物理电压读数、真实TCP或电机运动。

实际烧录前确认锂电池断开、仅USB供电、车轮离地，停止原ROS/诊断并关闭占串口的软件；串口仍由身份门禁核实。在原工程ROS目录执行：

```powershell
python tools/ros/flash-stage5m-calibration.py --profile v11-sta --port COM7 --confirm-usb-only
```

保留板卡MAC/USB/Flash核验、原16MB备份检查、写前应用备份、只写0x10000、独立读回及至少5组上电六路零输出；STA必须拿到IP，v11需出现校准可用的电压采样（无电池时0允许）。不直接执行idf.py flash覆盖bootloader/分区表。

本轮未烧录；板上最后验证版本仍为v10 STA，不能把v9历史运动通过或v11离线通过当成v11现场验收。先USB零输出/电压验证，再按实际IP更新连接、单电池零目标对照；原失联原因仍未解决，不在本轮直接重跑运动。
