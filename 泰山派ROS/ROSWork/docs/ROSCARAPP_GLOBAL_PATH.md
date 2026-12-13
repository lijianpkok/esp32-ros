# 上位机全局路径显示（2026-11-29）

> 同日导航反馈修复版已发布，当前使用`E:\Work\ROS\outputs\roscarapp-global-path-navfix1-20261129\release\RosCarApp.exe`。保留路径显示，地图加载/导航操作改状态栏提示，等待导航状态就绪才开放启用按钮，并处理服务外层失败、请求ID、重复响应及超时。下文无navfix1的路径是首版历史产物，原件保留。

维护副本apps/RosCarApp在收到当前导航目标对应的/move_base/GlobalPlanner/plan（nav_msgs/Path）后，在地图上绘制蓝色全局路径，白色描边用于区分黑色障碍。线条使用map米坐标，与地图一起缩放、拖动，并裁剪在地图图像区域内，车身红箭头绘制在路径上方。显示的是规划器实际产生的路径，不是App自画的直线或轨迹历史。

## 消息与生命周期

- 连接后订阅GlobalPlanner/plan、navigation/validated_goal、navigation/goal_state和navigation/mode_switching；路径200ms节流、queue_length1，只保留最新规划，仍可随重规划更新。
- 先收到supervisor转发的有效map目标，才接受时戳不早于本次提交且不倒退的路径；路径终点应距当前目标不超过0.20m，使用与supervisor终点关联一致的范围。不是把整个历史录包中的任意旧计划都叠到新目标上。
- 只绘制map帧（兼容/map）；数值需有限，拒绝缺失坐标/错误帧。空路径清除旧线，规划器未产生有效路径时不会伪造线条。此功能只显示，不能替代supervisor的路径安全校验。
- 新点选目标、导航禁用/取消/拒绝/完成/故障、地图切换、建图开始结束、mode_switching及断线均清除旧路径。旧目标提交时戳被记为已退役，延迟回来的旧目标/路径不能在取消后重新出现。
- 常规同地图/map刷新不会清路径；元信息（图像尺寸/平移/分辨率）变更时清除。当前运行地图1111的origin yaw=0，本次沿用既有坐标转换，不新增任意旋转地图支持。
- 新连接中途加入一个已在执行的任务时，没有看到本次validated_goal则不画旧计划；正常在该连接中选新目标即可。到达成功后路径清除，不保留为轨迹历史。

本次仅修改Windows Qt上位机，不改泰山派源码、固件、导航/安全限幅、地图或AMCL参数；不会因显示路径而发布新的速度、目标或服务控制。原T1～T8结果保留，新显示功能板端联机效果仍待用户观察，不另布置小车运动验收。

## 发布与使用

新独立发布目录：

```text
E:\Work\ROS\outputs\roscarapp-global-path-20261129\release\RosCarApp.exe
```

关闭旧上位机后运行新exe，保留整个release目录的DLL/插件/qt.conf；或将同目录发布zip整体解压。机器人IP填写现场当前泰山派地址192.168.208.146、端口9090，默认历史地址不能直接沿用。无需SCP或ESP32烧录。加载地图、确认正确当前初始位姿、按已有监督流程选择目标后，全局路径会自动显示；若仍在T8空闲状态，须先加载地图和定位，不能以没计划没线判故障。

任何路径显示测试都不取消原有导航安全条件，路径线也不证明目标已获安全放行。当前1111初始朝向约81°仅对应此前实测姿态；模式退出后不能自动恢复该AMCL运行态。

## 验证与复现

Qt5.15.2/MinGW8.1完整应用构建并部署同Kit运行库。tests/qt/global_path_test.pro为真实Qt组件/127.0.0.1 WebSocket假rosbridge回归，六项功能测试（Qt含init/cleanup计8项）覆盖订阅/绘制、不同缩放和平移坐标、画面裁剪、旧目标/旧路径/错误终点过滤、空/坏/错误帧消息清理、终态/模式切换/断线清理，以及从用户已完成T6原bag抽取的真实map/AMCL/validated goal/plan渲染。没有连接小车或ROS master，不发实际运动。

测试构建：同Qt工具链qmake tests/qt/global_path_test.pro，mingw32-make -j2。运行使用Windows原生平台配WA_DontShowOnScreen不可见窗口：

```powershell
$env:QT_QPA_PLATFORM = 'windows'
$env:ROS_PATH_FIXTURE = 'E:\Work\ROS\ROS\ROSWork\outputs\verification\roscarapp-global-path-20261129\real-path-fixture.json'
$env:ROS_PATH_SCREENSHOT = 'E:\Work\ROS\ROS\ROSWork\outputs\verification\roscarapp-global-path-20261129\global-path-preview.png'
# 在测试构建目录执行release\global_path_test.exe
```

fixture从原始成功T6包t6-map1111-heading81-20261129-035355/navigation.bag抽取，无硬件访问；证据在outputs/verification/roscarapp-global-path-20261129，原Qt模拟测试截图已打开核对。该截图底部连接127.0.0.1即模拟器，不是已联机小车的宣称。

构建受限进程环境无法启动g++，沿用此前已验证的正常Windows环境构建；未修改系统PATH/安装软件。测试最初findChild模板漏指针导致测试编译失败，已修正；offscreen平台字体/模态框不适合此Windows测试，改用隐藏原生窗口，最终结果为准，不将这些测试环境失败当作小车故障。

## 导航反馈修复1

用户截图确认：加载地图提示仅说明navigation launch started/verify nodes ready，随后点击启用收到“操作失败：”空白原因。源码确认原客户端只转发service_response.values，未解析rosbridge外层result/status错误；导航响应直接翻转状态并弹模态框，也没有重复/过期请求过滤或超时。截图没有给出服务端原始错误，不能据此唯一断言rosbridge版本或导航进程启动失败。

修复版在收到/navigation/goal_state后才认为导航服务已就绪；地图进程启动成功仍需等服务就绪。按钮提示等待状态，禁用/切图/断线恢复相应状态。每次/navigation/enable携唯一请求ID，同ID只处理一次，返回success时按本次请求布尔值设置按钮而非盲目翻转；外层result:false、status:error和5秒无回复均给出有内容的状态栏错误，恢复按钮，忽略旧请求迟到响应。没有自动重试或自动启用。正常rosbridge按协议回显调用ID，协议来源：[rosbridge服务调用与返回](https://github.com/RobotWebTools/rosbridge_suite/blob/ros1/ROSBRIDGE_PROTOCOL.md)。

地图服务和导航服务结果均用非模态状态栏显示，删除地图的危险操作确认及其它独立对话框保留；没有为了消除弹窗绕过后端安全校验。加载地图后按钮仍灰时先看后台是否发布goal_state/是否nav core运行，不连续点击目标促运动。

Qt测试扩展为11项功能测试（含初始化清理共13项），在127.0.0.1模拟真实WebSocket交互：原6项路径回归、地图未就绪不发启用/地图重复回执不弹框、启用禁用成功及重复回执幂等、transport失败有原因/空失败兜底/服务自身success:false、rosbridge status错误和超时/迟到回复隔离。修复版完整构建、PE依赖检查与隐藏Windows启动/正常退出/无网络通过；证据在outputs/verification/roscarapp-navfeedback-fix1-20261129。未连小车，也未宣称已在现场修复服务端具体异常。
