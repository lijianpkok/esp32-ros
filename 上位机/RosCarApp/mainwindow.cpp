// mainwindow.cpp
#include "mainwindow.h"
#include "xiaozhipanel.h"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QComboBox>
#include <QPushButton>
#include <QGroupBox>
#include <QTimer>
#include <QJsonArray>
#include <QDebug>
#include <QMessageBox>
#include <QInputDialog>
#include <QDoubleSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QShortcut>
#include <QLineF>
#include <QCryptographicHash>
#include <QJsonDocument>
#include <QRegularExpression>
#include <QSettings>
#include <algorithm>
#include <cmath>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent),
    m_rosClient(new RosBridgeClient(this)),                         // ROS连接
    m_robotIp("192.168.225.146"), m_port("9090"), m_topicPrefix("/"), // 连接信息
    m_currentLinear(0.0), m_currentAngular(0.0),                    // 当前控制速度
    m_maxLinearSpeed(0.10), m_maxAngularSpeed(0.50),                  // 摇杆默认速度
    m_followEnabled(false),                                         // 导航默认关闭
    m_lidarEnabled(false)                                          // 雷达默认关闭
{
    // 初始化UI
    setupUI();

    // 绑定ROS客户端连接和断开连接回调
    connect(m_rosClient, &RosBridgeClient::connected, this, &MainWindow::onConnected);
    connect(m_rosClient, &RosBridgeClient::disconnected, this, &MainWindow::onDisconnected);
    connect(m_rosClient, &RosBridgeClient::connectionStatus, this, [this](const QString &status) {
        statusBar()->showMessage(status);
    });
    // 绑定ROS客户端接收到消息的回调(比较核心的部分)
    connect(m_rosClient, &RosBridgeClient::messageReceived, this, &MainWindow::onMessageReceived);  // 话题处理
    connect(m_rosClient, &RosBridgeClient::serviceResponse, this, &MainWindow::onServiceResponse);  // 服务处理
    connect(m_rosClient, &RosBridgeClient::serviceCallFailed, this,
            [this](const QString &service, const QString &message) {
        if (service != "/navigation/enable" || !m_navigationRequestPending) return;
        m_navigationRequestPending = false;
        updateNavigationButton();
        statusBar()->showMessage("导航操作失败：" + message, 15000);
    });

    // 定时下发速度
    connect(&m_twistTimer, &QTimer::timeout, this, &MainWindow::onSendTwist);
    m_twistTimer.setInterval(100);
    connect(&m_voiceMotionTimer, &QTimer::timeout, this, &MainWindow::updateVoiceMotion);
    m_voiceMotionTimer.setInterval(100);
    // 设置摇杆焦点，使其可以接收键盘事件
    m_joystick->setFocus();
}

MainWindow::~MainWindow()
{
    m_twistTimer.stop();
    m_voiceMotionTimer.stop();
    if (m_rosClient->isConnected()) publishTwist(0.0, 0.0);
    // Socket teardown can emit status/disconnected; finish it while the UI
    // still exists and prevent callbacks during QMainWindow base teardown.
    disconnect(m_rosClient, nullptr, this, nullptr);
    m_rosClient->disconnectToRos();
}

void MainWindow::setupUI()
{
    // 创建窗口
    QWidget *centralWidget = new QWidget(this);
    setCentralWidget(centralWidget);
    // 主窗口布局
    QHBoxLayout *mainLayout = new QHBoxLayout(centralWidget);

    // 地图与小智面板之间可以拖动调整高度。
    QSplitter *leftSplitter = new QSplitter(Qt::Vertical);
    // 地图
    QGroupBox *mapBox = new QGroupBox("地图");
    m_mapWidget = new MapWidget();
    m_mapWidget->setMinimumHeight(100); // 防止被拉到 0
    QVBoxLayout *mapLayout = new QVBoxLayout(mapBox);
    mapLayout->addWidget(m_mapWidget);
    m_initialPoseBtn = new QPushButton("设置初始位姿");
    m_initialPoseBtn->setObjectName("initialPoseButton");
    auto *mapButtons = new QHBoxLayout;
    mapButtons->addWidget(m_initialPoseBtn);
    m_waypointId = new QComboBox;
    m_waypointId->setObjectName("waypointId");
    m_waypointId->setAccessibleName("点位号");
    m_waypointId->addItem("厨房", "A");
    m_waypointId->addItem("客厅", "B");
    m_waypointId->addItem("卧室", "C");
    mapButtons->addWidget(m_waypointId);
    m_waypointBtn = new QPushButton("标点");
    m_waypointBtn->setObjectName("waypointButton");
    mapButtons->addWidget(m_waypointBtn);
    mapButtons->addStretch();
    mapLayout->addLayout(mapButtons);
    connect(m_initialPoseBtn, &QPushButton::clicked, this, &MainWindow::onInitialPoseSelectClicked);
    connect(m_mapWidget, &MapWidget::initialPoseSelected, this, &MainWindow::onInitialPoseSelected);
    connect(m_waypointBtn, &QPushButton::clicked, this, [this] {
        setWaypointSelection(!m_selectingWaypoint);
    });
    connect(m_mapWidget, &MapWidget::mapClicked, this, &MainWindow::receiveWaypointClick);
    leftSplitter->addWidget(mapBox);
    m_xiaozhiPanel = new XiaozhiPanel;
    leftSplitter->addWidget(m_xiaozhiPanel);
    connect(m_xiaozhiPanel, &XiaozhiPanel::userUtterance, this, &MainWindow::receiveVoiceCommand);
    connect(m_xiaozhiPanel, &XiaozhiPanel::motionRequested, this, &MainWindow::onMotionToolRequested);
    connect(m_xiaozhiPanel, &XiaozhiPanel::voiceControlChanged, this, [this](bool enabled) {
        if (enabled)
            statusBar()->showMessage("语音控车已启用。小智同步对话后即可接收新指令。", 5000);
        else
            stopVoiceMotion("已关闭语音控车");
    });
    leftSplitter->setChildrenCollapsible(false);
    leftSplitter->setStretchFactor(0, 1);

    // 右侧：连接配置 → 设备控制 → 地图配置 → 控制
    QVBoxLayout *rightLayout = new QVBoxLayout();
    // 连接配置
    QGroupBox *configBox = new QGroupBox("连接配置");
    QVBoxLayout *configLayout = new QVBoxLayout();
    // 连接配置：IP
    QHBoxLayout *ipLayout = new QHBoxLayout();
    ipLayout->addWidget(new QLabel("IP:"));
    m_ipLineEdit = new QLineEdit(m_robotIp);
    ipLayout->addWidget(m_ipLineEdit);
    // 连接配置：端口
    QHBoxLayout *portLayout = new QHBoxLayout();
    portLayout->addWidget(new QLabel("端口:"));
    m_portLineEdit = new QLineEdit(m_port);
    portLayout->addWidget(m_portLineEdit);
    // 连接配置：连接按钮
    m_connectBtn = new QPushButton("连接");
    connect(m_connectBtn, &QPushButton::clicked, this, &MainWindow::onConnectClicked);
    // 连接配置：汇总
    configLayout->addLayout(ipLayout);
    configLayout->addLayout(portLayout);
    configLayout->addWidget(m_connectBtn);
    configBox->setLayout(configLayout);
    rightLayout->addWidget(configBox); // 添加到右侧布局

    // 电池信息
    QGroupBox *batteryBox = new QGroupBox("电池信息");
    QVBoxLayout *batteryLayout = new QVBoxLayout();
    // 电池电量进度条，显示电压值
    m_batteryBar = new QProgressBar();
    m_batteryBar->setRange(0, 100); // 设置范围为0-100%
    m_batteryBar->setValue(0);      // 初始值为0
    m_batteryBar->setTextVisible(true); // 显示文本
    m_batteryBar->setFormat("-- V"); // 初始显示格式
    batteryLayout->addWidget(m_batteryBar);
    batteryBox->setLayout(batteryLayout);
    rightLayout->addWidget(batteryBox); // 添加到右侧布局

    // 设备控制
    QGroupBox *deviceControlBox = new QGroupBox("设备控制");
    QVBoxLayout *deviceControlLayout = new QVBoxLayout();
    m_lidarBtn = new QPushButton("开启雷达");
    deviceControlLayout->addWidget(m_lidarBtn);
    connect(m_lidarBtn, &QPushButton::clicked, this, &MainWindow::onToggleLidarClicked);
    deviceControlBox->setLayout(deviceControlLayout);
    rightLayout->addWidget(deviceControlBox); // 添加到右侧布局

    // 地图配置
    QGroupBox *mapConfigBox = new QGroupBox("地图配置");
    QVBoxLayout *mapConfigLayout = new QVBoxLayout();
    // 地图配置：列表提示
    QHBoxLayout *mapSelectLayout = new QHBoxLayout();
    mapSelectLayout->addWidget(new QLabel("地图列表:"));
    // 地图配置：地图列表
    m_mapSelectCombo = new QComboBox();
    m_mapSelectCombo->setObjectName("mapSelect");
    m_mapSelectCombo->addItem("");
    mapSelectLayout->addWidget(m_mapSelectCombo);
    mapSelectLayout->setStretch(1, 1);
    // 地图配置：刷新按钮
    m_actionMapBtn = new QPushButton("刷新");
    m_actionMapBtn->setFixedWidth(60);
    connect(m_actionMapBtn, &QPushButton::clicked, this, &MainWindow::onActionMapClicked);
    mapSelectLayout->addWidget(m_actionMapBtn);
    // 地图配置：地图操作按钮
    QHBoxLayout *mapActionLayout = new QHBoxLayout();
    m_selectMapBtn = new QPushButton("选择");
    m_deleteMapBtn = new QPushButton("删除");
    m_saveMapBtn = new QPushButton("保存");
    m_newMapBtn = new QPushButton("新建");
    mapActionLayout->addWidget(m_selectMapBtn);
    mapActionLayout->addWidget(m_deleteMapBtn);
    mapActionLayout->addWidget(m_saveMapBtn);
    mapActionLayout->addWidget(m_newMapBtn);
    connect(m_selectMapBtn, &QPushButton::clicked, this, &MainWindow::onSelectMapClicked);
    connect(m_deleteMapBtn, &QPushButton::clicked, this, &MainWindow::onDeleteMapClicked);
    connect(m_saveMapBtn, &QPushButton::clicked, this, &MainWindow::onSaveMapClicked);
    connect(m_newMapBtn, &QPushButton::clicked, this, &MainWindow::onNewMapClicked);
    // 地图配置：汇总
    mapConfigLayout->addLayout(mapSelectLayout);
    mapConfigLayout->addLayout(mapActionLayout);
    mapConfigBox->setLayout(mapConfigLayout);
    rightLayout->addWidget(mapConfigBox); // 添加到右侧布局

    // 控制配置
    QGroupBox *controlBox = new QGroupBox("控制");
    QVBoxLayout *controlLayout = new QVBoxLayout();
    // 控制配置：自动控制部分
    controlLayout->addWidget(new QLabel("自动控制:"));
    QHBoxLayout *autoControlLayout = new QHBoxLayout();
    m_followBtn = new QPushButton("启用导航");
    m_followBtn->setObjectName("navigationToggle");
    m_navSelectBtn = new QPushButton("选择导航目标");
    autoControlLayout->addWidget(m_followBtn);
    autoControlLayout->addWidget(m_navSelectBtn);
    connect(m_followBtn, &QPushButton::clicked, this, &MainWindow::onToggleFollowClicked);
    connect(m_navSelectBtn, &QPushButton::clicked, this, &MainWindow::onNavSelectClicked);
    auto *cancelSelection = new QShortcut(QKeySequence(Qt::Key_Escape), this);
    connect(cancelSelection, &QShortcut::activated, this, [this]() {
        if (m_selectingNavGoal)
            cancelNavigationSelection();
        setInitialPoseSelection(false);
        setWaypointSelection(false);
        stopVoiceMotion("语音动作已取消");
    });
    controlLayout->addLayout(autoControlLayout);
    // 控制配置：控制摇杆
    controlLayout->addWidget(new QLabel("手动控制:"));
    m_joystick = new JoystickWidget();
    connect(m_joystick, &JoystickWidget::valueChanged, this, &MainWindow::onJoystickChanged);
    controlLayout->addWidget(m_joystick);
    // 控制配置：速度限制
    QGroupBox *speedControlBox = new QGroupBox("速度参数");
    QVBoxLayout *speedLayout = new QVBoxLayout();
    QHBoxLayout *linearSpeedLayout = new QHBoxLayout();
    linearSpeedLayout->addWidget(new QLabel("前进速度(m/s):"));
    m_maxLinearSpeedBox = new QDoubleSpinBox();
    m_maxLinearSpeedBox->setObjectName("forwardSpeed");
    m_maxLinearSpeedBox->setRange(0.01, 0.20);
    m_maxLinearSpeedBox->setValue(m_maxLinearSpeed);
    m_maxLinearSpeedBox->setSingleStep(0.01);
    linearSpeedLayout->addWidget(m_maxLinearSpeedBox);
    QHBoxLayout *reverseSpeedLayout = new QHBoxLayout();
    reverseSpeedLayout->addWidget(new QLabel("倒车速度(m/s):"));
    m_reverseSpeedBox = new QDoubleSpinBox();
    m_reverseSpeedBox->setObjectName("reverseSpeed");
    m_reverseSpeedBox->setRange(0.01, 0.05);
    m_reverseSpeedBox->setValue(0.05);
    m_reverseSpeedBox->setSingleStep(0.01);
    reverseSpeedLayout->addWidget(m_reverseSpeedBox);
    QHBoxLayout *angularSpeedLayout = new QHBoxLayout();
    angularSpeedLayout->addWidget(new QLabel("角速度(rad/s):"));
    m_maxAngularSpeedBox = new QDoubleSpinBox();
    m_maxAngularSpeedBox->setObjectName("angularSpeed");
    m_maxAngularSpeedBox->setRange(0.1, 1.0);
    m_maxAngularSpeedBox->setValue(m_maxAngularSpeed);
    m_maxAngularSpeedBox->setSingleStep(0.01);
    angularSpeedLayout->addWidget(m_maxAngularSpeedBox);
    m_applySpeedBtn = new QPushButton("使能摇杆");
    m_applySpeedBtn->setObjectName("joystickToggle");
    connect(m_applySpeedBtn, &QPushButton::clicked, this, &MainWindow::updateSpeedControls);
    speedLayout->addLayout(linearSpeedLayout);
    speedLayout->addLayout(reverseSpeedLayout);
    speedLayout->addLayout(angularSpeedLayout);
    speedLayout->addWidget(m_applySpeedBtn);
    speedControlBox->setLayout(speedLayout);
    controlLayout->addWidget(speedControlBox);
    QLabel *keyboardHelpLabel = new QLabel("鼠标拖动摇杆 或 键盘控制: ↑↓←→ 控制");
    keyboardHelpLabel->setStyleSheet("color: gray; font-size: 10px;");
    controlLayout->addWidget(keyboardHelpLabel);
    controlLayout->setSizeConstraint(QLayout::SetMinimumSize);
    controlBox->setLayout(controlLayout);
    rightLayout->addWidget(controlBox); // 添加到右侧布局

    // 设置右侧栏固定宽度
    // QWidget *leftWidget = new QWidget();
    // leftWidget->setLayout(leftLayout);
    // // leftWidget->setFixedWidth(450); // 左侧栏宽度固定 不随拉伸变大
    // leftWidget->setFixedHeight(820); // 左侧栏宽度固定 不随拉伸变大

    // 设置右侧栏固定宽度
    QWidget *rightWidget = new QWidget();
    rightWidget->setLayout(rightLayout);
    rightWidget->setFixedWidth(280); // 右侧栏宽度固定 不随拉伸变大
    rightWidget->setMinimumHeight(rightLayout->sizeHint().height());

    // 添加到总布局
    mainLayout->addWidget(leftSplitter);
    mainLayout->addWidget(rightWidget);

    // 自动固定窗口为一个合适的大小
    // setFixedSize(sizeHint());

    // 初始化连接界面
    onDisconnected();
}

// ========================================================== 连接状态 ========================================================== //
void MainWindow::onConnectClicked()
{
    if (m_connectBtn->text() == "连接")
    {
        m_robotIp = m_ipLineEdit->text().trimmed();
        m_port = m_portLineEdit->text().trimmed();
        QString url = QString("ws://%1:%2").arg(m_robotIp).arg(m_port);
        m_rosClient->connectToRos(url);
    }
    else
    {
        enableJoyCtrl(false);
        stopVoiceMotion();
        m_rosClient->disconnectToRos();
        m_connectBtn->setText("连接");
    }
}

void MainWindow::onConnected()
{
    m_connectBtn->setText("断开");
    m_xiaozhiPanel->setVoiceControlAvailable(true);

    // 禁止点击任何按钮
    m_lidarBtn->setEnabled(false);
    m_lidarBtn->setText("雷达常驻");
    m_lidarBtn->setToolTip("雷达是安全通路的常驻输入");
    m_actionMapBtn->setEnabled(true);
    m_selectMapBtn->setEnabled(true);
    m_deleteMapBtn->setEnabled(true);
    m_saveMapBtn->setEnabled(true);
    m_newMapBtn->setEnabled(true);
    m_navigationAvailable = false;
    m_navigationRequestPending = false;
    updateNavigationButton();
    m_navSelectBtn->setEnabled(true);

    // 声明上位机发布的话题
    m_rosClient->advertise(m_topicPrefix + "teleop/cmd_vel", "geometry_msgs/Twist");
    m_rosClient->advertise(m_topicPrefix + "move_base_simple/goal", "geometry_msgs/PoseStamped");
    m_rosClient->advertise(m_topicPrefix + "initialpose", "geometry_msgs/PoseWithCovarianceStamped");
    // 把需要订阅的话题定义在这里
    m_rosClient->subscribe(m_topicPrefix + "map", "nav_msgs/OccupancyGrid");                                        // 导航地图
    m_rosClient->subscribe(m_topicPrefix + "base_ctrl_node/battery", "std_msgs/Float32");                           // 订阅电池电压话题
    m_rosClient->subscribe(m_topicPrefix + "amcl_pose", "geometry_msgs/PoseWithCovarianceStamped");                 // AMCL提供的位姿
    clearGlobalPath();
    m_retiredGlobalPathStamp = 0.0;
    m_rosClient->subscribe("/move_base/GlobalPlanner/plan", "nav_msgs/Path");
    m_rosClient->subscribe("/navigation/validated_goal", "geometry_msgs/PoseStamped");
    m_rosClient->subscribe("/navigation/goal_state", "std_msgs/String");
    m_rosClient->subscribe("/navigation/mode_switching", "std_msgs/Bool");
    m_rosClient->subscribe("/navigation/safety_state", "std_msgs/String");
    m_rosClient->subscribe(m_topicPrefix + "odom", "nav_msgs/Odometry");
}

void MainWindow::onDisconnected()
{
    m_xiaozhiPanel->setVoiceControlAvailable(false);
    m_modeSwitching = false;
    m_navigationStateAge.invalidate();
    m_safetyStateAge.invalidate();
    m_odomAge.invalidate();
    m_odomStamp = 0.0;
    m_twistTimer.stop();
    m_currentLinear = m_currentAngular = 0.0;
    m_joystick->setEnabled(false);
    m_joystick->reset();
    m_applySpeedBtn->setText("使能摇杆");
    m_maxLinearSpeedBox->setEnabled(true);
    m_maxAngularSpeedBox->setEnabled(true);

    m_followEnabled = false;
    m_navigationAvailable = false;
    m_navigationRequestPending = false;
    m_followBtn->setText("启用导航");
    m_lidarEnabled = false;
    cancelNavigationSelection();
    m_hasRobotPose = false;

    m_lidarBtn->setEnabled(false);
    m_actionMapBtn->setEnabled(false);
    m_selectMapBtn->setEnabled(false);
    m_deleteMapBtn->setEnabled(false);
    m_saveMapBtn->setEnabled(false);
    m_newMapBtn->setEnabled(false);
    m_followBtn->setEnabled(false);
    m_navSelectBtn->setEnabled(false);

    m_lidarBtn->setText("打开雷达");

    resetMapDisplay();
    m_batteryBar->setValue(0);
    m_batteryBar->setFormat("-- V");

    m_connectBtn->setText("连接");
}

// 重置地图显示
void MainWindow::resetMapDisplay()
{
    setInitialPoseSelection(false);
    setWaypointSelection(false);
    m_waypointBtn->setEnabled(false);
    m_waypointId->setEnabled(false);
    m_waypointMap.clear();
    m_mapCells.clear();
    m_waypoints.clear();
    m_mapWidget->setWaypoints(m_waypoints);
    m_hasRobotPose = false;
    m_initialPoseBtn->setEnabled(false);
    clearGlobalPath();
    m_mapWidget->setMapImage(QImage()); // 设置为空图像
}

namespace {
constexpr double VoiceStepMetres = 0.20;
constexpr double QuarterTurn = 1.5707963267948966;
constexpr double TurnTolerance = 0.035;
constexpr int OdomMaxAgeMs = 500;
constexpr int SafetyMaxAgeMs = 500;
constexpr int VoiceMotionMaxMs = 10000;

QJsonObject planarPose(const QPointF &position, double yaw)
{
    return {
        {"position", QJsonObject{{"x", position.x()}, {"y", position.y()}, {"z", 0}}},
        {"orientation", QJsonObject{{"x", 0}, {"y", 0},
            {"z", std::sin(yaw / 2.0)}, {"w", std::cos(yaw / 2.0)}}}
    };
}

QString pathFrame(QString frame)
{
    while (frame.startsWith('/')) frame.remove(0, 1);
    return frame;
}

double messageStamp(const QJsonObject &header)
{
    const auto stamp = header["stamp"].toObject();
    const double secs = stamp["secs"].toDouble(-1);
    const double nsecs = stamp["nsecs"].toDouble(-1);
    if (!std::isfinite(secs) || !std::isfinite(nsecs) || secs < 0 || nsecs < 0 || nsecs >= 1e9)
        return -1.0;
    return secs + nsecs * 1e-9;
}

bool pointFromPose(const QJsonObject &pose, QPointF &point)
{
    const auto position = pose["position"].toObject();
    if (!position["x"].isDouble() || !position["y"].isDouble()) return false;
    const double x = position["x"].toDouble(), y = position["y"].toDouble();
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    point = QPointF(x, y);
    return true;
}

double normalizedAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

bool navigationIsMoving(const QString &state)
{
    return state.startsWith("armed:") || state.startsWith("validating");
}

QString voiceSafetyMessage(const QString &state)
{
    if (state.endsWith("-obstacle")) return "雷达检测到障碍";
    if (state == "scan-timeout") return "雷达数据超时";
    if (state.startsWith("wheel-stall")) return "底盘故障";
    if (state == "mode-switching") return "正在切换地图模式";
    if (state == "teleop-override") return "导航正在退出";
    if (state.endsWith("invalid-command")) return "速度指令无效";
    return {};
}
}

void MainWindow::clearGlobalPath()
{
    m_retiredGlobalPathStamp = std::max(m_retiredGlobalPathStamp, m_globalPathGoalStamp);
    m_hasGlobalPathGoal = false;
    m_globalPathGoalStamp = m_globalPathNewestStamp = 0.0;
    m_mapWidget->clearGlobalPath();
}

void MainWindow::updateNavigationButton()
{
    m_followBtn->setEnabled(m_rosClient->isConnected() && !m_navigationRequestPending &&
                           (m_navigationAvailable || m_followEnabled));
    m_followBtn->setText(m_navigationRequestPending ?
        (m_requestedNavigationEnabled ? "正在启用..." : "正在禁用...") :
        (m_followEnabled ? "禁用导航" : "启用导航"));
    m_followBtn->setToolTip(m_navigationAvailable ? "启用后选择导航目标" :
                           "请先选择加载地图，等待定位和导航服务就绪");
}

void MainWindow::receiveValidatedGoal(const QJsonObject &message)
{
    const auto header = message["header"].toObject();
    const double stamp = messageStamp(header);
    QPointF goal;
    if (pathFrame(header["frame_id"].toString()) != "map" || stamp <= 0 ||
        stamp <= m_retiredGlobalPathStamp || !pointFromPose(message["pose"].toObject(), goal))
        return;
    if (m_hasGlobalPathGoal && stamp <= m_globalPathGoalStamp) return;
    clearGlobalPath();
    m_globalPathGoal = goal;
    m_globalPathGoalStamp = stamp;
    m_hasGlobalPathGoal = true;
}

void MainWindow::receiveGlobalPath(const QJsonObject &message)
{
    if (!m_hasGlobalPathGoal || !m_mapWidget->m_hasMapInfo) return;
    const auto header = message["header"].toObject();
    const double stamp = messageStamp(header);
    if (stamp < m_globalPathGoalStamp || stamp < m_globalPathNewestStamp) return;
    m_globalPathNewestStamp = stamp;
    if (pathFrame(header["frame_id"].toString()) != "map" || !message["poses"].isArray())
    {
        m_mapWidget->clearGlobalPath();
        return;
    }
    QVector<QPointF> points;
    const auto poses = message["poses"].toArray();
    for (const auto &value : poses)
    {
        const auto entry = value.toObject();
        const QString frame = pathFrame(entry["header"].toObject()["frame_id"].toString());
        QPointF point;
        if ((!frame.isEmpty() && frame != "map") || !pointFromPose(entry["pose"].toObject(), point))
        {
            m_mapWidget->clearGlobalPath();
            return;
        }
        points.append(point);
    }
    if (!points.isEmpty() && QLineF(points.last(), m_globalPathGoal).length() > 0.20)
        return; // A delayed plan for a different target must not replace this path.
    m_mapWidget->setGlobalPath(points); // Empty plan also removes the old line.
}

// 更新电池显示
void MainWindow::updateBatteryDisplay(float voltage)
{
    // 假设电池满电电压为8.4V，最低工作电压为6.0V
    float minVoltage = 6.0f;
    float maxVoltage = 8.4f;

    // 限制范围 防止计算出意外情况
    voltage = voltage < minVoltage ? minVoltage : voltage;
    voltage = voltage > maxVoltage ? maxVoltage : voltage;

    // 计算电量百分比
    float percentage = ((voltage - minVoltage) / (maxVoltage - minVoltage)) * 100.0f;
    if(percentage > 100.0f) percentage = 100.0f;
    if(percentage < 0.0f) percentage = 0.0f;

    // 更新UI，进度条显示电压值
    m_batteryBar->setValue(static_cast<int>(percentage));
    m_batteryBar->setFormat(QString("%1 V").arg(voltage, 0, 'f', 2)); // 显示带两位小数的电压值

    // 根据电量显示不同的颜色
    QString style;
    if (percentage > 50.0f)
    {
        // 高电量：绿色
        style = QString(
            "QProgressBar {"
            "    border: 2px solid grey;"
            "    border-radius: 5px;"
            "    text-align: center;"
            "    color: black;"
            "}"
            "QProgressBar::chunk {"
            "    background-color: #4CAF50;"  // 绿色
            "    width: 10px;"
            "}"
            );
    }
    else if (percentage > 20.0f)
    {
        // 中电量：黄色
        style = QString(
            "QProgressBar {"
            "    border: 2px solid grey;"
            "    border-radius: 5px;"
            "    text-align: center;"
            "    color: black;"
            "}"
            "QProgressBar::chunk {"
            "    background-color: #FFC107;"  // 黄色
            "    width: 10px;"
            "}"
            );
    }
    else
    {
        // 低电量：红色
        style = QString(
            "QProgressBar {"
            "    border: 2px solid grey;"
            "    border-radius: 5px;"
            "    text-align: center;"
            "    color: black;"
            "}"
            "QProgressBar::chunk {"
            "    background-color: #F44336;"  // 红色
            "    width: 10px;"
            "}"
            );
    }
    m_batteryBar->setStyleSheet(style);
}

// ========================================================== 速度控制 ========================================================== //

void MainWindow::enableJoyCtrl(bool enable)
{
    if(enable)
    {
        m_currentLinear = m_currentAngular = 0.0;
        m_joystick->reset();
        m_joystick->setEnabled(true);
        m_applySpeedBtn->setText("禁用摇杆");

        // 获取输入框速度
        m_maxLinearSpeed = m_maxLinearSpeedBox->value();
        m_maxAngularSpeed = m_maxAngularSpeedBox->value();

        // 发送到摇杆设置
        if (m_joystick)
        {
            m_joystick->setMaxLinearVelocity(m_maxLinearSpeed);
            m_joystick->setMaxReverseVelocity(m_reverseSpeedBox->value());
            m_joystick->setMaxAngularVelocity(m_maxAngularSpeed);
        }

        // 禁用速度输入框，防止修改
        m_maxLinearSpeedBox->setEnabled(false);
        m_reverseSpeedBox->setEnabled(false);
        m_maxAngularSpeedBox->setEnabled(false);

        // 启动定时器发送摇杆速度
        m_twistTimer.start();

        // 提示信息
        QMessageBox::information(this, "速度参数",
                                 QString("前进: %1 m/s\n倒车: %2 m/s\n角速度: %3 rad/s")
                                 .arg(m_maxLinearSpeed).arg(m_reverseSpeedBox->value()).arg(m_maxAngularSpeed));
    }
    else
    {
        m_applySpeedBtn->setText("使能摇杆");

        // 重新启用速度输入框，允许修改
        m_maxLinearSpeedBox->setEnabled(true);
        m_reverseSpeedBox->setEnabled(true);
        m_maxAngularSpeedBox->setEnabled(true);

        // Release and send zero immediately; timeout remains a fallback.
        m_twistTimer.stop();
        m_currentLinear = m_currentAngular = 0.0;
        m_joystick->reset();
        m_joystick->setEnabled(false);
        if (m_rosClient->isConnected() && m_voiceMotion == VoiceMotion::None)
            publishTwist(0.0, 0.0);
    }
}

void MainWindow::updateSpeedControls()
{
    if (m_applySpeedBtn->text() == "使能摇杆")
    {
        enableJoyCtrl(true);
    }
    else
    {
        enableJoyCtrl(false);
    }
}

void MainWindow::publishTwist(float linear, float angular)
{
    linear = qBound(-0.05f, linear, 0.20f);
    angular = qBound(-1.0f, angular, 1.0f);
    QJsonObject msg;
    QJsonObject linearObj;
    linearObj["x"] = linear;
    linearObj["y"] = 0.0;
    linearObj["z"] = 0.0;

    QJsonObject angularObj;
    angularObj["x"] = 0.0;
    angularObj["y"] = 0.0;
    angularObj["z"] = angular;

    msg["linear"] = linearObj;
    msg["angular"] = angularObj;

    m_rosClient->publish(m_topicPrefix + "teleop/cmd_vel", msg);
}

void MainWindow::onSendTwist()
{
    if (!m_rosClient->isConnected() || m_voiceMotion != VoiceMotion::None)
    {
        return;
    }

    publishTwist(m_currentLinear, m_currentAngular);
}

void MainWindow::onJoystickChanged(float linear, float angular)
{
    m_currentLinear = linear;
    m_currentAngular = angular;
    if (joystickIsDriving())
        stopVoiceMotion("摇杆已接管，语音动作已停止。");
}

bool MainWindow::joystickIsDriving() const
{
    // Match the nonzero command threshold used by the ROS safety gate.
    return m_joystick->isEnabled() &&
        (std::abs(m_currentLinear) > 1e-3 || std::abs(m_currentAngular) > 1e-3);
}

// ========================================================== 消息处理 ========================================================== //

// 消息处理（TODO:有空了修改为注册的方式，解耦）
void MainWindow::onMessageReceived(const QString &topic, const QJsonValue &data)
{
    if (!m_rosClient->isConnected())
    {
        return;
    }

    if (topic == "/move_base/GlobalPlanner/plan")
    {
        receiveGlobalPath(data.toObject());
    }
    else if (topic == "/navigation/validated_goal")
    {
        receiveValidatedGoal(data.toObject());
    }
    else if (topic == "/navigation/goal_state")
    {
        const QString state = data.toObject()["data"].toString();
        if (!state.isEmpty())
        {
            m_navigationState = state;
            m_navigationStateAge.start();
            m_navigationAvailable = true;
            if (state.startsWith("disarmed:") || state.startsWith("fault:")) m_followEnabled = false;
            else if (state.startsWith("ready:")) m_followEnabled = true;
            updateNavigationButton();
        }
        if (state == "validating" || state.startsWith("ready:") ||
            state.startsWith("disarmed:") || state.startsWith("rejected:") ||
            state.startsWith("cancelled:") || state.startsWith("finished:") ||
            state.startsWith("fault:"))
            clearGlobalPath();
    }
    else if (topic == "/navigation/mode_switching")
    {
        m_modeSwitching = data.toObject()["data"].toBool();
        if (m_modeSwitching)
        {
            stopVoiceMotion("地图切换，语音动作已停止");
            resetMapDisplay();
            m_navigationStateAge.invalidate();
            m_navigationAvailable = m_followEnabled = false;
            m_navigationRequestPending = false;
            updateNavigationButton();
        }
        else
        {
            m_waypointId->setEnabled(!m_waypointMap.isEmpty());
            m_waypointBtn->setEnabled(!m_waypointMap.isEmpty());
            m_initialPoseBtn->setEnabled(m_mapWidget->m_hasMapInfo);
        }
    }
    else if (topic == "/navigation/safety_state")
    {
        m_safetyState = data.toObject()["data"].toString().section(' ', 0, 0);
        if (!m_safetyState.isEmpty()) m_safetyStateAge.start();
    }
    else if (topic == m_topicPrefix + "odom")
    {
        receiveOdometry(data.toObject());
    }
    else if (topic == m_topicPrefix + "map")
    {
        const auto mapData = data.toObject();
        const auto info = mapData["info"].toObject();
        const int width = info["width"].toInt();
        const int height = info["height"].toInt();
        const double resolution = info["resolution"].toDouble();
        const auto origin = info["origin"].toObject();
        QPointF originPoint;
        const auto mapArray = mapData["data"].toArray();
        if (width <= 0 || height <= 0 || qint64(width) * height != mapArray.size() ||
            !std::isfinite(resolution) || resolution <= 0 || !pointFromPose(origin, originPoint))
        {
            resetMapDisplay();
            return;
        }
        QImage img(width, height, QImage::Format_Grayscale8);
        if (img.isNull()) return;
        QByteArray cells(mapArray.size(), Qt::Uninitialized);
        for (int y = 0; y < height; ++y)
        {
            auto *row = img.scanLine(height - 1 - y);
            for (int x = 0; x < width; ++x)
            {
                const int i = y * width + x;
                const int val = mapArray.at(i).toInt(-1);
                cells[i] = val >= 0 && val <= 100 ? static_cast<char>(val) : char(-1);
                row[x] = val >= 0 && val <= 100 ? (100 - val) * 255 / 100 : 128;
            }
        }
        const double originX = originPoint.x(), originY = originPoint.y();
        if (m_mapWidget->m_mapImage.size() != img.size() ||
            m_mapWidget->m_originX != originX || m_mapWidget->m_originY != originY ||
            m_mapWidget->m_resolution != resolution)
        {
            setInitialPoseSelection(false);
            clearGlobalPath();
        }
        m_mapWidget->setMapInfo(img, originX, originY, resolution); // 使用带有图片信息的接口
        const QString frame = pathFrame(mapData["header"].toObject()["frame_id"].toString("map"));
        const auto rotation = origin["orientation"].toObject();
        const bool canMark = frame == "map" && rotation["x"].toDouble() == 0.0 &&
            rotation["y"].toDouble() == 0.0 && rotation["z"].toDouble() == 0.0;
        QString mapKey;
        if (canMark)
        {
            QCryptographicHash hash(QCryptographicHash::Sha256);
            hash.addData(QJsonDocument(QJsonArray{width, height, resolution, originX, originY})
                         .toJson(QJsonDocument::Compact));
            hash.addData(cells);
            mapKey = QString::fromLatin1(hash.result().toHex());
        }
        m_mapCells = cells;
        if (mapKey != m_waypointMap)
        {
            setWaypointSelection(false);
            m_waypointMap = mapKey;
            loadWaypoints();
        }
        m_waypointId->setEnabled(canMark && !m_modeSwitching);
        m_waypointBtn->setEnabled(canMark && !m_modeSwitching);
        m_initialPoseBtn->setEnabled(m_mapWidget->m_hasMapInfo && !m_modeSwitching);
    }
    else if (topic.endsWith("/battery"))
    {
        float voltage = data.toObject()["data"].toDouble();     // 解析数据
        updateBatteryDisplay(voltage);                          // 更新显示
        // qDebug() << "voltage:" << voltage;
    }
    else if (topic.endsWith("/amcl_pose"))
    {
        QJsonObject pose = data.toObject()["pose"].toObject()["pose"].toObject();
        QJsonObject ori = pose["orientation"].toObject();
        QPointF position;
        if (!pointFromPose(pose, position)) return;

        double qx = ori["x"].toDouble();
        double qy = ori["y"].toDouble();
        double qz = ori["z"].toDouble();
        double qw = ori["w"].toDouble();
        if (std::abs(qx*qx + qy*qy + qz*qz + qw*qw - 1.0) > 0.01) return;
        double yaw = atan2(2.0 * (qw * qz + qx * qy),
                           1.0 - 2.0 * (qy * qy + qz * qz));

        m_robotX = position.x();
        m_robotY = position.y();
        m_robotYaw = yaw;
        m_hasRobotPose = true;

        // qDebug() << "AMCL Pose:" << x << y << yaw;
        m_mapWidget->setRobotPose(m_robotX, m_robotY, m_robotYaw);
    }
#if 0  // 意义不大
    else if (topic.endsWith("/tf"))
    {

        // 如果已经收到 AMCL，跳过 TF
        if (m_amclReceived) return;

        QJsonArray transforms = data.toObject()["transforms"].toArray();
        for (const QJsonValue &val : transforms)
        {
            QJsonObject tf = val.toObject();
            QString headerFrame = tf["header"].toObject()["frame_id"].toString();
            QString childFrame = tf["child_frame_id"].toString();

            // 监听 map → base_footprint
            if (headerFrame == "map" && childFrame == "base_footprint")
            {
                QJsonObject trans = tf["transform"].toObject()["translation"].toObject();
                QJsonObject rot = tf["transform"].toObject()["rotation"].toObject();

                double x = trans["x"].toDouble();
                double y = trans["y"].toDouble();
                // z 可忽略（base_footprint 的 z 应为 0）

                double qx = rot["x"].toDouble();
                double qy = rot["y"].toDouble();
                double qz = rot["z"].toDouble();
                double qw = rot["w"].toDouble();

                // 仅提取 yaw（绕 Z 轴）
                double yaw = atan2(2.0 * (qw * qz + qx * qy),
                                   1.0 - 2.0 * (qy * qy + qz * qz));

                m_robotX = x;
                m_robotY = y;
                m_robotYaw = yaw;
                m_hasRobotPose = true;

                // qDebug() << "TF Pose (map→base_footprint):" << x << y << yaw;
                break;
            }
        }
    }
#endif
}

// 服务处理（TODO:有空了修改为注册的方式，解耦）
void MainWindow::onServiceResponse(const QString &service, const QJsonObject &resp)
{
    if (!m_rosClient->isConnected())
    {
        return;
    }

    if (service == "/manager/list_maps")
    {
        // 解析逗号分隔的地图名称字符串
        m_availableMaps.clear();
        QString mapNamesStr = resp["map_names"].toString();
        QStringList mapNamesList = mapNamesStr.split(",", Qt::SkipEmptyParts);

        // 去除首尾空格并添加到可用地图列表
        for (const QString &mapName : mapNamesList)
        {
            QString trimmedName = mapName.trimmed();
            if (!trimmedName.isEmpty())
            {
                m_availableMaps << trimmedName;
            }
        }

        // 添加到下拉框
        QString current = m_mapSelectCombo->currentText();  // 记录当前选择的地图
        m_mapSelectCombo->clear();
        if (!m_availableMaps.isEmpty())
        {
            m_mapSelectCombo->addItems(m_availableMaps);
        }
        // 重新选择原有地图
        int idx = m_mapSelectCombo->findText(current);
        if (idx != -1)
        {
            m_mapSelectCombo->setCurrentIndex(idx);
        }
    }
    else if (service == "/manager/save_map" || service == "/manager/load_map" ||
             service == "/manager/delete_map" || service == "/manager/start_mapping" ||
             service == "/manager/stop_mapping")
    {
        const bool success = resp["success"].toBool();
        const QString message = resp["message"].toString();
        m_newMapBtn->setEnabled(true);
        if (success)
        {
            if (service == "/manager/start_mapping") m_newMapBtn->setText("结束");
            if (service == "/manager/stop_mapping" || service == "/manager/load_map")
                m_newMapBtn->setText("新建");
            if (service == "/manager/load_map" || service == "/manager/start_mapping")
            {
                m_followEnabled = false;
                m_followBtn->setText("启用导航");
            }
            if (service == "/manager/start_mapping" || service == "/manager/stop_mapping")
                m_navigationAvailable = false;
            updateNavigationButton();
            statusBar()->showMessage(service == "/manager/load_map" ?
                "地图加载请求成功，等待定位和导航服务就绪" : "地图操作成功：" + message, 10000);
            onActionMapClicked();
        }
        else statusBar()->showMessage("地图操作失败：" + message, 15000);
    }
    // 处理雷达使能服务响应
    else if (service == "/enable_lidar")
    {
        bool success = resp["success"].toBool();
        QString message = resp["message"].toString();
        if (success)
        {
            m_lidarEnabled = !m_lidarEnabled; // 翻转状态
            m_lidarBtn->setText(m_lidarEnabled ? "关闭雷达" : "开启雷达");
            QMessageBox::information(this, "雷达控制", message);
        }
        else
        {
            QMessageBox::warning(this, "雷达控制", "操作失败：" + message);
        }
    }
    // 处理导航服务响应
    else if (service == "/navigation/enable")
    {
        if (!m_navigationRequestPending) return;
        m_navigationRequestPending = false;
        bool success = resp["success"].toBool();
        QString message = resp["message"].toString();
        if (success)
        {
            m_followEnabled = m_requestedNavigationEnabled;
            statusBar()->showMessage(m_followEnabled ? "导航已启用，请选择目标" : "导航已禁用", 10000);
        }
        else
        {
            if (message.isEmpty()) message = "服务未返回原因，请确认地图已加载且导航节点已启动";
            statusBar()->showMessage("导航操作失败：" + message, 15000);
        }
        updateNavigationButton();
    }
}

// ==================================================================== 地图处理逻辑 ==================================================================== //

// 点击刷新按钮后，发送地图列表请求
void MainWindow::onActionMapClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    QJsonObject emptyArgs;
    m_rosClient->callService("/manager/list_maps", emptyArgs);
}

// 点击加载按钮后：调用选择地图服务
void MainWindow::onSelectMapClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    QString selected = m_mapSelectCombo->currentText();
    if(selected.isEmpty())
    {
        QMessageBox::warning(this, "警告", "请选择一个地图");
        return;
    }

    QJsonObject args;
    args["map_name"] = selected;
    stopVoiceMotion("地图切换，语音动作已停止");
    setWaypointSelection(false);
    setInitialPoseSelection(false);
    clearGlobalPath();
    m_navigationAvailable = m_followEnabled = false;
    m_navigationRequestPending = false;
    updateNavigationButton();
    m_rosClient->callService("/manager/load_map", args);
}

// 点击删除按钮后：调用删除地图服务
void MainWindow::onDeleteMapClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    // 调用删除地图服务
    QString selected = m_mapSelectCombo->currentText();
    if(selected.isEmpty())
    {
        QMessageBox::warning(this, "警告", "请选择一个要删除的地图");
        return;
    }

    // 删除需要慎重
    int ret = QMessageBox::question(this, "确认删除",
                                    QString("确定要删除地图 “%1” 吗？").arg(selected),
                                    QMessageBox::Yes | QMessageBox::No);
    if (ret == QMessageBox::Yes)
    {
        QJsonObject args;
        args["map_name"] = selected;
        m_rosClient->callService("/manager/delete_map", args);
    }
}

// 点击保存按钮后：调用保存地图服务
void MainWindow::onSaveMapClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    if (m_newMapBtn->text() == "新建")
    {
        QMessageBox::information(this, "提示", "请先点击'新建'开始建图");
        return;
    }

    // 调用保存地图服务
    while(1)
    {
        bool ok;
        QString name = QInputDialog::getText(this, "保存地图",
                                             "请输入地图名称:",
                                             QLineEdit::Normal,
                                             "new_map",
                                             &ok);
        if (ok && !name.trimmed().isEmpty())
        {
            if (m_availableMaps.contains(name))
            {
                QMessageBox::warning(this, "错误", "该地图名已存在，请使用其他名称");
                continue;   // 重新输入
            }

            QJsonObject args;
            args["map_name"] = name;
            m_rosClient->callService("/manager/save_map", args);
            // Success is shown only after the service response.

            return;
        }
        else
        {
            QMessageBox::warning(this, "错误", "取消保存");
            return;
        }
    }
}

// 点击新建地图按钮后：调用开始建图服务
void MainWindow::onNewMapClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    stopVoiceMotion("地图模式切换，语音动作已停止");
    setWaypointSelection(false);
    setInitialPoseSelection(false);
    clearGlobalPath();
    m_navigationAvailable = m_followEnabled = false;
    m_navigationRequestPending = false;
    updateNavigationButton();
    if (m_newMapBtn->text() == "新建")
    {
        m_newMapBtn->setEnabled(false);
        enableJoyCtrl(false);

        // 调用开始建图服务
        QJsonObject emptyArgs;
        m_rosClient->callService("/manager/start_mapping", emptyArgs);

        // 更新UI状态
    }
    else
    {
        m_newMapBtn->setEnabled(false);

        // 调用开始结束服务
        QJsonObject emptyArgs;
        m_rosClient->callService("/manager/stop_mapping", emptyArgs);

        // 建图完成后 当前显示的地图应该还是建图的 需要清空 等选择地图后显示选择的静态地图
        resetMapDisplay();
    }
}

// ==================================================================== 雷达控制 ==================================================================== //

void MainWindow::onToggleLidarClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    QJsonObject args;
    args["data"] = !m_lidarEnabled; // 发送相反的状态
    m_rosClient->callService("/enable_lidar", args);
}

// ==================================================================== 导航控制 ==================================================================== //

void MainWindow::onToggleFollowClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    if (m_navigationRequestPending) return;
    if (!m_navigationAvailable && !m_followEnabled)
    {
        statusBar()->showMessage("请先选择加载地图，等待定位和导航服务就绪", 10000);
        return;
    }
    QJsonObject args;
    stopVoiceMotion("导航状态变更，语音动作已停止");
    m_requestedNavigationEnabled = !m_followEnabled;
    m_navigationRequestPending = true;
    updateNavigationButton();
    args["data"] = m_requestedNavigationEnabled;
    if (m_followEnabled) clearGlobalPath();
    m_rosClient->callService("/navigation/enable", args);
}

// ==================================================================== 导航控制 ==================================================================== //

void MainWindow::onNavSelectClicked()
{
    if (!m_rosClient->isConnected())
    {
        return;
    }

    if (!m_selectingNavGoal)
    {
        setWaypointSelection(false);
        setInitialPoseSelection(false);
        // 进入选择模式
        m_selectingNavGoal = true;
        m_navSelectBtn->setText("正在选择目标...");
        m_navSelectBtn->setStyleSheet("background-color: #FFD700;"); // 可选：高亮提示

        // 连接地图点击信号
        connect(m_mapWidget, &MapWidget::mapClicked, this, &MainWindow::onMapClicked);
    }
    else
    {
        // 二次点击：取消选择
        cancelNavigationSelection();
    }
}

void MainWindow::onMapClicked(const QPoint &pixelPos)
{
    if (!m_selectingNavGoal || !m_rosClient->isConnected())
    {
        return;
    }

    const QPointF position = m_mapWidget->pixelToMap(pixelPos);
    const double mapX = position.x();
    const double mapY = position.y();
    double targetYaw = 0;
    if (m_hasRobotPose)
    {
        double dx = mapX - m_robotX;
        double dy = mapY - m_robotY;
        targetYaw = atan2(dy, dx);
    }
    publishNavigationGoal(position, targetYaw);

    // 提示用户
    QMessageBox::information(this, "导航目标", QString("已发送目标点:\n(%1, %2)").arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2));

    // 退出选择模式
    cancelNavigationSelection();
}

void MainWindow::publishNavigationGoal(const QPointF &position, double yaw)
{
    stopVoiceMotion();
    clearGlobalPath();
    m_rosClient->publish("/move_base_simple/goal", {
        {"header", QJsonObject{{"frame_id", "map"}, {"stamp", QJsonObject{{"secs", 0}, {"nsecs", 0}}}}},
        {"pose", planarPose(position, yaw)}
    });
}

void MainWindow::cancelNavigationSelection()
{
    m_selectingNavGoal = false;
    m_navSelectBtn->setText("选择导航目标");
    m_navSelectBtn->setStyleSheet(""); // 清除样式

    // 断开信号，避免重复连接
    disconnect(m_mapWidget, &MapWidget::mapClicked, this, &MainWindow::onMapClicked);
}

void MainWindow::onInitialPoseSelectClicked()
{
    if (m_mapWidget->isSelectingInitialPose())
        setInitialPoseSelection(false);
    else if (m_rosClient->isConnected() && m_mapWidget->m_hasMapInfo)
    {
        if (m_selectingNavGoal)
            cancelNavigationSelection();
        setInitialPoseSelection(true);
    }
}

void MainWindow::setInitialPoseSelection(bool enabled)
{
    if (enabled)
        setWaypointSelection(false);
    if (m_mapWidget->isSelectingInitialPose() == enabled)
        return;

    m_mapWidget->setInitialPoseSelection(enabled);
    m_initialPoseBtn->setText(enabled ? "取消设置初始位姿" : "设置初始位姿");
    m_initialPoseBtn->setStyleSheet(enabled ? "background-color: #FFD700;" : "");
    const QString hint = "在小车所在位置按下左键，沿车头方向拖动后松开。按 Esc 取消。";
    if (enabled)
        statusBar()->showMessage(hint);
    else if (statusBar()->currentMessage() == hint)
        statusBar()->clearMessage();
}

void MainWindow::onInitialPoseSelected(const QPointF &position, double yaw)
{
    if (!m_rosClient->isConnected() || !m_mapWidget->m_hasMapInfo)
        return;

    // RViz 2D Pose Estimate 默认标准差为 0.5 m、0.5 m 和 15°。
    const double yawStdDev = std::acos(-1.0) / 12.0;
    QJsonArray covariance;
    for (int i = 0; i < 36; ++i)
        covariance.append(0.0);
    covariance[0] = 0.25;
    covariance[7] = 0.25;
    covariance[35] = yawStdDev * yawStdDev;

    // rosbridge 使用 ROS 端当前时间补齐 header.stamp。
    const QJsonObject message{
        {"header", QJsonObject{{"frame_id", "map"}}},
        {"pose", QJsonObject{{"pose", planarPose(position, yaw)}, {"covariance", covariance}}}
    };
    m_rosClient->publish(m_topicPrefix + "initialpose", message);
    setInitialPoseSelection(false);
    statusBar()->showMessage(QString("已发送初始位姿 (%1, %2)，等待 AMCL 更新车标")
        .arg(position.x(), 0, 'f', 2).arg(position.y(), 0, 'f', 2), 5000);
}

bool MainWindow::isFreeMapCell(const QPointF &point) const
{
    if (!m_mapWidget->m_hasMapInfo || m_mapCells.isEmpty()) return false;
    const double x = (point.x() - m_mapWidget->m_originX) / m_mapWidget->m_resolution;
    const double y = (point.y() - m_mapWidget->m_originY) / m_mapWidget->m_resolution;
    const auto size = m_mapWidget->m_mapImage.size();
    if (!std::isfinite(x) || !std::isfinite(y) ||
        x < 0 || y < 0 || x >= size.width() || y >= size.height())
        return false;
    return m_mapCells.at(static_cast<int>(y) * size.width() + static_cast<int>(x)) == 0;
}

void MainWindow::loadWaypoints()
{
    m_waypoints.clear();
    if (!m_waypointMap.isEmpty())
    {
        QSettings settings("ROSWork", "RosCarApp");
        settings.beginGroup("waypoints/" + m_waypointMap);
        for (int i = 0; i < m_waypointId->count(); ++i)
        {
            const QString id = m_waypointId->itemData(i).toString();
            QVariant value = settings.value(id);
            if (!value.isValid())
                value = settings.value(m_waypointId->itemText(i));
            if (value.canConvert<QPointF>() && isFreeMapCell(value.toPointF()))
                m_waypoints.insert(id, value.toPointF());
        }
    }
    m_mapWidget->setWaypoints(m_waypoints);
}

void MainWindow::setWaypointSelection(bool selecting)
{
    if (selecting)
    {
        if (m_modeSwitching || m_waypointMap.isEmpty()) return;
        cancelNavigationSelection();
        setInitialPoseSelection(false);
        statusBar()->showMessage("在地图空闲区域点击保存所选点位，按 Esc 取消。", 6000);
    }
    m_selectingWaypoint = selecting;
    m_waypointBtn->setText(selecting ? "取消标点" : "标点");
}

void MainWindow::receiveWaypointClick(const QPoint &pixel)
{
    if (!m_selectingWaypoint || m_modeSwitching || m_waypointMap.isEmpty()) return;
    const QPointF point = m_mapWidget->pixelToMap(pixel);
    if (!m_mapWidget->containsMapPixel(pixel) || !isFreeMapCell(point))
    {
        statusBar()->showMessage("请在地图的空闲区域标点。", 5000);
        return;
    }
    const QString id = m_waypointId->currentData().toString();
    QSettings settings("ROSWork", "RosCarApp");
    settings.setValue("waypoints/" + m_waypointMap + "/" + id, point);
    settings.sync();
    if (settings.status() != QSettings::NoError)
    {
        statusBar()->showMessage("点位保存失败，请检查上位机配置的写入权限。", 5000);
        return;
    }
    m_waypoints.insert(id, point);
    m_mapWidget->setWaypoints(m_waypoints);
    setWaypointSelection(false);
    statusBar()->showMessage(QString("已保存%1 (%2, %3)")
        .arg(m_waypointId->currentText()).arg(point.x(), 0, 'f', 2).arg(point.y(), 0, 'f', 2), 5000);
}

void MainWindow::receiveVoiceCommand(const QString &utterance)
{
    static const QRegularExpression trailingPunctuation(QStringLiteral("[。！？.!?]+$"));
    static const QRegularExpression waypointCommand(
        QStringLiteral("\\A(?:前往|去|到|带我去|导航到)?(厨房|客厅|卧室|[ABC])点?\\z"));
    static const QRegularExpression turnCommand(
        QStringLiteral("\\A([左右])转(?:(?:90[度°]|九十度)|\\((?:90[度°]|九十度)\\))?\\z"));
    QString text = utterance.normalized(QString::NormalizationForm_KC).trimmed().toUpper();
    text.remove(trailingPunctuation);
    text = text.trimmed();
    text.remove(QLatin1Char(' '));

    VoiceMotion motion = VoiceMotion::None;
    if (text == "前进" || text == "往前走" || text == "向前走" || text == "往前" || text == "向前")
        motion = VoiceMotion::Forward;
    else if (text == "后退" || text == "倒车" || text == "往后走" || text == "向后走" || text == "往后" || text == "向后")
        motion = VoiceMotion::Reverse;
    else
    {
        const auto turn = turnCommand.match(text);
        if (turn.hasMatch())
            motion = turn.captured(1) == "左" ? VoiceMotion::Left : VoiceMotion::Right;
    }

    const auto match = waypointCommand.match(text);
    const bool home = text == "回原点" || text == "返回原点" || text == "回远点";
    const bool stop = text == "停止" || text == "停车";
    if (!m_xiaozhiPanel->voiceControlEnabled() || !m_rosClient->isConnected() ||
        (motion == VoiceMotion::None && !home && !match.hasMatch() && !stop))
        return;

    if (stop)
    {
        stopVoiceMotion("已收到停车指令");
        if (m_joystick->isEnabled()) enableJoyCtrl(false);
        if (m_followEnabled && !m_navigationRequestPending) onToggleFollowClicked();
        return;
    }
    if (m_modeSwitching)
    {
        statusBar()->showMessage("正在切换地图，请等待切换完成后重说语音指令。", 5000);
        return;
    }
    if (joystickIsDriving())
    {
        statusBar()->showMessage("摇杆正在控制小车，请松开摇杆后重说语音指令。", 5000);
        return;
    }
    if (m_voiceMotion != VoiceMotion::None)
    {
        statusBar()->showMessage("正在执行上一条语音动作，请等小车停稳后重说。", 5000);
        return;
    }

    if (motion != VoiceMotion::None)
    {
        if (m_navigationRequestPending || navigationIsMoving(m_navigationState))
        {
            statusBar()->showMessage("请先结束当前导航，再执行语音移动。", 5000);
            return;
        }
        if (!m_odomAge.isValid() || m_odomAge.hasExpired(OdomMaxAgeMs) ||
            !m_safetyStateAge.isValid() || m_safetyStateAge.hasExpired(SafetyMaxAgeMs))
        {
            statusBar()->showMessage("等待底盘里程计和 ROS 安全节点。", 5000);
            return;
        }
        if (std::abs(m_odomLinear) > 0.02 || std::abs(m_odomAngular) > 0.08)
        {
            statusBar()->showMessage("请等小车停稳后再说移动指令。", 5000);
            return;
        }
        m_voiceStartPosition = m_odomPosition;
        m_voiceStartYaw = m_odomYaw;
        m_voiceMotion = motion;
        m_voiceMotionAge.start();
        statusBar()->showMessage("正在执行语音指令：" + utterance, VoiceMotionMaxMs);
        updateVoiceMotion();
        if (m_voiceMotion != VoiceMotion::None) m_voiceMotionTimer.start();
        return;
    }

    if (m_waypointMap.isEmpty())
    {
        statusBar()->showMessage("请先加载导航地图。", 5000);
        return;
    }
    if (!m_hasRobotPose)
    {
        statusBar()->showMessage("还未收到地图定位，请确认地图上的小车位置。", 5000);
        return;
    }
    if (!m_followEnabled || m_navigationRequestPending ||
        !m_navigationStateAge.isValid() || m_navigationStateAge.hasExpired(1000))
    {
        statusBar()->showMessage("导航尚未就绪，请确认导航已启用并等待状态更新。", 5000);
        return;
    }
    const QString destination = match.captured(1);
    QString id = destination;
    if (destination == "厨房") id = "A";
    else if (destination == "客厅") id = "B";
    else if (destination == "卧室") id = "C";
    if (!home && !m_waypoints.contains(id))
    {
        statusBar()->showMessage("当前地图还未保存 " + id + " 点。", 5000);
        return;
    }
    const QPointF target = home ? QPointF(0.0, 0.0) : m_waypoints.value(id);
    const double dx = target.x() - m_robotX, dy = target.y() - m_robotY;
    const double yaw = home ? 0.0 : (std::hypot(dx, dy) > 0.02 ? std::atan2(dy, dx) : m_robotYaw);
    publishNavigationGoal(target, yaw);
    statusBar()->showMessage(home ? "已发送原点导航目标，等待路径检查。"
                                  : "已发送前往" + destination + "的导航目标，等待路径检查。", 5000);
}

void MainWindow::receiveOdometry(const QJsonObject &message)
{
    const auto header = message["header"].toObject();
    const double stamp = messageStamp(header);
    if (stamp <= 0 || pathFrame(header["frame_id"].toString()) != "odom") return;
    if (stamp == m_odomStamp) return;

    const auto pose = message["pose"].toObject()["pose"].toObject();
    const auto orientation = pose["orientation"].toObject();
    const double z = orientation["z"].toDouble(), w = orientation["w"].toDouble();
    const double yaw = normalizedAngle(2.0 * std::atan2(z, w));
    const auto twist = message["twist"].toObject()["twist"].toObject();
    const double linear = twist["linear"].toObject()["x"].toDouble(NAN);
    const double angular = twist["angular"].toObject()["z"].toDouble(NAN);
    QPointF position;
    if (!pointFromPose(pose, position) || std::abs(std::hypot(z, w) - 1.0) > 0.01 ||
        !std::isfinite(yaw) || !std::isfinite(linear) || !std::isfinite(angular))
        return;
    if (m_odomAge.isValid() && (stamp < m_odomStamp ||
        QLineF(m_odomPosition, position).length() > 0.15 ||
        std::abs(normalizedAngle(yaw - m_odomYaw)) > 0.5))
        stopVoiceMotion("里程计数据跳变，语音动作已停止。");
    m_odomPosition = position;
    m_odomYaw = yaw;
    m_odomLinear = linear;
    m_odomAngular = angular;
    m_odomStamp = stamp;
    m_odomAge.start();
}

void MainWindow::updateVoiceMotion()
{
    if (m_voiceMotion == VoiceMotion::None) return;
    if (!m_rosClient->isConnected() || m_modeSwitching || joystickIsDriving() ||
        navigationIsMoving(m_navigationState))
    {
        stopVoiceMotion("控制状态已改变，语音动作已停止。");
        return;
    }
    if (m_odomAge.hasExpired(OdomMaxAgeMs) || m_safetyStateAge.hasExpired(SafetyMaxAgeMs) ||
        m_voiceMotionAge.hasExpired(VoiceMotionMaxMs))
    {
        stopVoiceMotion("反馈或动作超时，语音动作已停止。");
        return;
    }
    const QString safetyMessage = voiceSafetyMessage(m_safetyState);
    if (!safetyMessage.isEmpty())
    {
        stopVoiceMotion(safetyMessage + "，语音动作已停止。");
        return;
    }

    const bool turn = m_voiceMotion == VoiceMotion::Left || m_voiceMotion == VoiceMotion::Right;
    const double sign = (m_voiceMotion == VoiceMotion::Forward || m_voiceMotion == VoiceMotion::Left)
        ? 1.0 : -1.0;
    if (turn)
    {
        const double remaining = QuarterTurn - sign * normalizedAngle(m_odomYaw - m_voiceStartYaw);
        if (remaining <= TurnTolerance || remaining > QuarterTurn + 0.25)
        {
            stopVoiceMotion(remaining <= TurnTolerance ? "语音转向完成。" : "转向反馈异常，已停止。");
            return;
        }
        publishTwist(0.0, sign * qBound(0.16, remaining, 0.35));
    }
    else
    {
        const QPointF displacement = m_odomPosition - m_voiceStartPosition;
        const double travelled = sign * (displacement.x() * std::cos(m_voiceStartYaw) +
                                        displacement.y() * std::sin(m_voiceStartYaw));
        if (travelled >= VoiceStepMetres || travelled < -0.03 ||
            std::abs(normalizedAngle(m_odomYaw - m_voiceStartYaw)) > 0.25)
        {
            stopVoiceMotion(travelled >= VoiceStepMetres ? "语音移动完成。" : "直行反馈异常，已停止。");
            return;
        }
        publishTwist(sign * 0.05, 0.0);
    }
}

void MainWindow::stopVoiceMotion(const QString &message)
{
    if (m_voiceMotion == VoiceMotion::None) return;
    m_voiceMotion = VoiceMotion::None;
    m_voiceMotionTimer.stop();
    if (m_rosClient->isConnected()) publishTwist(0.0, 0.0);
    if (!m_activeMotionToolId.isEmpty()) {
        m_xiaozhiPanel->completeMotion(m_activeMotionToolId,
            message.isEmpty() ? "动作已停止。" : message);
        m_activeMotionToolId.clear();
    }
    if (!message.isEmpty()) statusBar()->showMessage(message, 5000);
}

void MainWindow::onMotionToolRequested(const QString &id, const QString &action, const QString &target)
{
    if (!m_xiaozhiPanel->voiceControlEnabled() || !m_rosClient->isConnected()) {
        m_xiaozhiPanel->completeMotion(id, "语音控车未启用或 ROS 未连接，动作没有执行。");
        return;
    }
    if (action == "stop") {
        stopVoiceMotion("已按要求停车。");
        m_xiaozhiPanel->completeMotion(id, "机器人已停止。");
        return;
    }
    if (action == "navigate") {
        const QString key = target == "厨房" ? "A" : target == "客厅" ? "B" : target == "卧室" ? "C" : QString();
        if (key.isEmpty() || !m_waypoints.contains(key) || !m_hasRobotPose || !m_followEnabled || m_navigationRequestPending) {
            m_xiaozhiPanel->completeMotion(id, "导航未执行。请确认目的地点位已保存、机器人已定位且导航已启用。");
            return;
        }
        const QPointF point = m_waypoints.value(key);
        const double dx = point.x() - m_robotX, dy = point.y() - m_robotY;
        publishNavigationGoal(point, std::hypot(dx, dy) > 0.02 ? std::atan2(dy, dx) : m_robotYaw);
        m_xiaozhiPanel->completeMotion(id, "导航目标已提交 ROS 安全导航。机器人正在前往" + target + "。");
        return;
    }
    if (m_voiceMotion != VoiceMotion::None || m_navigationRequestPending || navigationIsMoving(m_navigationState) ||
        !m_odomAge.isValid() || m_odomAge.hasExpired(OdomMaxAgeMs) ||
        !m_safetyStateAge.isValid() || m_safetyStateAge.hasExpired(SafetyMaxAgeMs) ||
        std::abs(m_odomLinear) > 0.02 || std::abs(m_odomAngular) > 0.08) {
        m_xiaozhiPanel->completeMotion(id, "机器人当前未满足安全移动条件，动作没有执行。");
        return;
    }
    if (action == "forward") m_voiceMotion = VoiceMotion::Forward;
    else if (action == "backward") m_voiceMotion = VoiceMotion::Reverse;
    else if (action == "left") m_voiceMotion = VoiceMotion::Left;
    else if (action == "right") m_voiceMotion = VoiceMotion::Right;
    else {
        m_xiaozhiPanel->completeMotion(id, "不支持该动作。");
        return;
    }
    m_activeMotionToolId = id;
    m_voiceStartPosition = m_odomPosition;
    m_voiceStartYaw = m_odomYaw;
    m_voiceMotionAge.start();
    updateVoiceMotion();
    if (m_voiceMotion != VoiceMotion::None) m_voiceMotionTimer.start();
}

