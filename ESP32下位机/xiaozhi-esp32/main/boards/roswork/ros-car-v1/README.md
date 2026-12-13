# ROSWork ROS Car V1

该板型用于 ESP32-S3 机器人板载音频验证。BOOT 短按触发小智对话，使用单路录音和扬声器输出。

| 信号 | 引脚或地址 |
| --- | --- |
| I²C SDA / SCL | GPIO1 / GPIO2 |
| ES8311 / ES7210 | 7 位地址 `0x18` / `0x40` |
| I²S MCLK / BCLK / WS | GPIO38 / GPIO13 / GPIO14 |
| I²S DIN / DOUT | GPIO12 / GPIO21 |
| BOOT | GPIO0 |

激活 ESP-IDF v6.1.1 后，在工程根目录构建。

```sh
python scripts/build.py roswork/ros-car-v1 --language zh-CN --wake-word disabled
```

本板使用 ESP32-S3-WROOM-1U-N16R8。固件采用 16 MB Flash 分区和八线 PSRAM 配置。电池验证步骤及记录见工作区根目录的《小智移植进度》。

## 电池供电时调试

- 配网热点下读取 `http://192.168.4.1:8080/diagnostics`。接入路由器后，读取 `http://<设备 IPv4>:8080/diagnostics`。
- 在配网模式或空闲状态，启动完成后长按 BOOT 约 1.5 秒播放本地提示音。短按 BOOT 使用小智语音会话。
- `i2c_bus`、`es8311` 和 `es7210` 是启动检测结果。音频芯片没有应答时，网络诊断仍可用。`codec_ready` 表示音频驱动对象已创建，`mic_nonzero_blocks` 表示收到过非零采样，`playback_blocks` 表示软件向播放驱动提交过数据。用耳听或仪器确认扬声器的实际输出。
- 接口仅提供只读诊断。首次从 ROS 底盘固件切换到小智时，仍需通过串口写入新分区布局。

## 网页音频测试

- 烧录含网页音频测试的固件后，打开 `http://<设备 IPv4>:8080/audio-test`。首启串口打印 `Local audio test key`，填入页面。密钥保存在板端 NVS，后续电池启动沿用同一密钥。请在首次启动前打开串口监视器，私下保存密钥。
- 点「录音 3 秒」后对车上麦克风说话，页面会加载单声道 24 kHz、16 位 WAV，可用手机或电脑回听。板端只在 RAM 保留最后一段，重新录音或设备断电后旧内容消失。
- 点「在板上播放提示音」后，查看 `/diagnostics` 的 `local_playback_tests` 和 `playback_blocks`。接口返回 `submitted` 表示提示音已提交给音频服务，物理发声需接扬声器验证。
- 测试命令在配网、等待激活或空闲时可用。正在录音或会话占用音频时返回忙状态。测试请求通过局域网 HTTP 鉴权，使用受信任的局域网并私下保管密钥。

## ES7210 单 RX 时钟对照

```sh
python scripts/build.py roswork/ros-car-v1 --name ros-car-v1-rx-test --language zh-CN --wake-word disabled
```

此变体仅让 ESP32 的 TDM RX 主机产生时钟，保留现车 24 kHz、16 位、四槽和板级引脚。`/diagnostics` 返回 `audio_mode=rx_only`，板载播放按钮不可用，浏览器仍可回听录音。录音期间在 ESP32 端和 ES7210 U8 两端测 WS、BCLK、MCLK，预期约为 24 kHz、1.536 MHz、6.144 MHz。对照完成后可用常规 `ros-car-v1` 变体恢复播放。

此录音变体在 ES7210 和 ES8311 的 I²C 探测均通过后，会在 Wi-Fi 初始化前自动开始持续采样。通过 `/diagnostics` 查看 `mic_capture_running`、`mic_reads_ok`、四槽峰值和读取错误计数。在 `/audio-test` 输入原测试密钥，点击「停止录音」可回听或下载最后约 3 秒，点「开始连续录音」可再次开始。板端使用固定长度的循环缓冲，录音无需连接网络。

## 单独测量 MCLK

```sh
python scripts/build.py roswork/ros-car-v1 --name ros-car-v1-mclk-test --language zh-CN --wake-word disabled
```

用于 `ES_MCLK` 接 GPIO38 的板子。启动时跳过音频 I²C，默认在 GPIO38 输出连续 MCLK。长按 BOOT 约 1.5 秒可关闭或重新打开。用示波器在 GPIO38 或 U8 第 5 脚测约 6.144 MHz，探头参考本板地。BCLK、WS、DIN 和 DOUT 均未分配给 I²S。`/diagnostics` 的 `audio_mode=mclk_test` 和 `mclk_test_running=true` 表示驱动已启用，实物输出以波形为准。

## 双麦克风与模拟回声参考通路

```sh
python scripts/build.py roswork/ros-car-v1 --name ros-car-v1-audio-path-test --language zh-CN --wake-word disabled
```

两颗 codec 应答后自动录音。在音频测试页输入原测试密钥，停止录音后可下载最后约 3 秒的原始四槽 WAV。点「开始连续录音」可重新开始。进行三次独立采集，每次停止前在最后 3 秒内完成刺激。

1. 靠近 U10 说话，观察响应最强的槽。
2. 靠近 U9 说同一句，再比较四槽。尽量保持距离和音量一致，检查是否能分别激励两路。
3. 保持安静，在连续录音期间点「在板上播放提示音」，等提示音播完立刻停止。可在未接扬声器的条件下查找 ES8311 经 OUTP/OUTN 回到 ES7210 MIC3 的电信号。音频服务提交提示音和参考槽出现信号是两项独立证据。

槽顺序以实测为准。参考实现的候选顺序是 MIC1、MIC3（参考）、MIC2、MIC4。四槽 WAV 用于验证模拟参考与两路麦克风。接好扬声器并复核参考通路后，再用同一播放音量和距离做 AEC 关闭／打开对照，检查回声衰减以及近端语音是否保留。

调试固件的 `/audio-test` 支持待机时从网页开始对话。

## ROS 正式集成版

`ros-car-v1-integrated` 通过 HTTPS `8080` 提供 `/diagnostics`、`/xiaozhi/status` 和 `/xiaozhi/chat`。上位机配对文件用于验证设备的 TLS 公钥和自动鉴权。正式版启动时清理旧的 `audio_test/key`，构建时排除测试网页和录音、播放测试接口。

使用 ESP-IDF 6.1.1 已激活的终端。在已选择 `ros-car-v1-integrated` 的工程中，为该车生成一次设备身份，后续常规构建沿用同一目录。

```powershell
$pairingDir = 'E:/Work/ROS/codex_work/xiaozhi-port/ros-car-pairing-private'
python scripts/create_ros_car_pairing.py $pairingDir
idf.py "-DROS_CAR_PAIRING_DIR=$pairingDir" build
```

上位机导入目录中的 `ros-car-v1.xiaozhi-pair`，文件绑定生成时的 Windows 账户。身份目录和生成的固件包含该车的 TLS 身份，只在部署这辆车时使用。
