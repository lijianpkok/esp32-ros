# 小智与 ROS 小车的集成固件

构建工程为工作区的 `codex_work/xiaozhi-port/xiaozhi-esp32`。该工程通过 ESP-IDF 的 `EXTRA_COMPONENT_DIRS` 引用这里的 `ros_chassis` 组件。为保持相对目录有效，构建时保留两者在工作区里的位置。

从小智工程根目录构建，使用 ESP-IDF 6.1.1。

```powershell
$env:IDF_TOOLS_PATH = 'E:\app\Espressif\v6.1.1\idf-tools'
$env:IDF_PY_BUILD_JOBS = '4'
. 'E:\app\Espressif\v6.1.1\esp-idf\export.ps1'
python scripts/build.py roswork/ros-car-v1 --name ros-car-v1-integrated --language zh-CN --wake-word disabled
```

`components/` 的底盘代码来自已冻结的 `v11-speed20-20261201`，提交 `b64d2d3e9d4f2568c77208458154407ceccdf5b4`。它保留原有速度协议、轮速闭环、雷达数据流、电池采样和 BMI270 数据格式。ESP-IDF 工程统一由小智启动，复用小智的 Wi-Fi、NVS 和 GPIO 中断服务。底盘电机脚在 `app_main` 入口置低，底盘工作任务等原先 5 秒的电源稳定期后启动。BMI270 在同一 I²C 总线上注册为独立设备，重试时只重新初始化 BMI270。

## 实车验收

1. 核对实车 ESP32 身份、现有应用和 Flash 分区。若当前为小智 16 MB OTA 版，按实际激活分区更新应用。现车 Wi-Fi、绑定和网页测试密钥保存在 NVS。
2. 先验车轮静止、PWM 和轮目标为零。用泰山派的 speed20 ROS 工作空间运行原 `app_base.launch`，将底盘 `host` 指向 ESP32 的 DHCP 地址，检查 `/scan`、`/odom` 和速度握手的 `max=2800`。检查可选 IMU 时沿用现有 8084 接口。
3. 在静止条件下用 ESP32 的 `/audio-test` 网页开始一轮对话，确认回复正常，同时观察 `/scan`、`/odom` 和底盘遥测是否连续。实车运动需另行验证。

此变体的语音用于单麦克风按键或网页对话，底盘速度入口为泰山派原有 ROS 控制链。语音运动指令、唤醒词及 AEC 不在本轮验收范围。
