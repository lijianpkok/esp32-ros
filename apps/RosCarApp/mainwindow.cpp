// mainwindow.cpp
#include "mainwindow.h"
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
#include <algorithm>
#include <cmath>

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent),
    m_rosClient(new RosBridgeClient(this)),                         // ROS连接
    m_robotIp("192.168.225.146"), m_port("9090"), m_topicPrefix("/"), // 连接信息
    m_currentLinear(0.0), m_currentAngular(0.0),                    // 当前控制速度
    m_maxLinearSpeed(0.10), m_maxAngularSpeed(0.50),                  // 摇杆默认速度
    m_followEnabled(false),                                         // 导航默认关闭
    m_lidarEnabled(false),                                          // 雷达默认关闭
    m_cameraEnabled(false)                                          // 摄像头默认关闭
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
    // 设置摇杆焦点，使其可以接收键盘事件
    m_joystick->setFocus();
}

MainWindow::~MainWindow()
{
    m_twistTimer.stop();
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

    // 左侧：地图显示 → 摄像头显示（用垂直 QSplitter可以拖动大小）
    // QVBoxLayout *leftLayout = new QVBoxLayout();
    QSplitter *leftSplitter = new QSplitter(Qt::Vertical);
    // 地图
    QGroupBox *mapBox = new QGroupBox("地图");
    m_mapWidget = new MapWidget();
    m_mapWidget->setMinimumHeight(100); // 防止被拉到 0
    QVBoxLayout *mapLayout = new QVBoxLayout(mapBox);
    mapLayout->addWidget(m_mapWidget);
    m_initialPoseBtn = new QPushButton("设置初始位姿");
    m_initialPoseBtn->setObjectName("initialPoseButton");
    mapLayout->addWidget(m_initialPoseBtn, 0, Qt::AlignLeft);
    connect(m_initialPoseBtn, &QPushButton::clicked, this, &MainWindow::onInitialPoseSelectClicked);
    connect(m_mapWidget, &MapWidget::initialPoseSelected, this, &MainWindow::onInitialPoseSelected);
    leftSplitter->addWidget(mapBox);
    // 摄像头
    QGroupBox *cameraBox = new QGroupBox("摄像头");
    m_cameraLabel = new QLabel("等待摄像头数据...");
    m_cameraLabel->setMinimumHeight(100);
    m_cameraLabel->setStyleSheet("background-color: lightgray;");
    m_cameraLabel->setScaledContents(true);
    QVBoxLayout *cameraLayout = new QVBoxLayout(cameraBox);
    cameraLayout->addWidget(m_cameraLabel);
    leftSplitter->addWidget(cameraBox);
    // 左侧初始比例（1：1）
    leftSplitter->setChildrenCollapsible(false);// 禁止子控件被折叠到0高度 如果允许完全收起来就注释这一行上面的最小高度就不会生效
    leftSplitter->setStretchFactor(0, 2);       // mapBox
    leftSplitter->setStretchFactor(1, 2);       // cameraBox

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
    QHBoxLayout *deviceBtnLayout = new QHBoxLayout();
    m_lidarBtn = new QPushButton("开启雷达");
    m_cameraBtn = new QPushButton("开启摄像头");
    deviceBtnLayout->addWidget(m_lidarBtn);
    deviceBtnLayout->addWidget(m_cameraBtn);
    connect(m_lidarBtn, &QPushButton::clicked, this, &MainWindow::onToggleLidarClicked);
    connect(m_cameraBtn, &QPushButton::clicked, this, &MainWindow::onToggleCameraClicked);
    deviceControlLayout->addLayout(deviceBtnLayout);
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
        m_rosClient->disconnectToRos();
        m_connectBtn->setText("连接");
    }
}

void MainWindow::onConnected()
{
    m_connectBtn->setText("断开");

    // 禁止点击任何按钮
    m_lidarBtn->setEnabled(false);
    m_lidarBtn->setText("雷达常驻");
    m_lidarBtn->setToolTip("雷达是安全通路的常驻输入");
    m_cameraBtn->setEnabled(false);
    m_cameraBtn->setToolTip("当前底盘尚未部署摄像头服务");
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
    m_rosClient->subscribe(m_topicPrefix + "camera_node/image_raw/compressed", "sensor_msgs/CompressedImage");      // 压缩图像
    m_rosClient->subscribe(m_topicPrefix + "base_ctrl_node/battery", "std_msgs/Float32");                           // 订阅电池电压话题
    m_rosClient->subscribe(m_topicPrefix + "amcl_pose", "geometry_msgs/PoseWithCovarianceStamped");                 // AMCL提供的位姿
    clearGlobalPath();
    m_retiredGlobalPathStamp = 0.0;
    m_rosClient->subscribe("/move_base/GlobalPlanner/plan", "nav_msgs/Path");
    m_rosClient->subscribe("/navigation/validated_goal", "geometry_msgs/PoseStamped");
    m_rosClient->subscribe("/navigation/goal_state", "std_msgs/String");
    m_rosClient->subscribe("/navigation/mode_switching", "std_msgs/Bool");
}

void MainWindow::onDisconnected()
{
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
    m_cameraEnabled = false;
    cancelNavigationSelection();
    m_hasRobotPose = false;

    m_lidarBtn->setEnabled(false);
    m_cameraBtn->setEnabled(false);
    m_actionMapBtn->setEnabled(false);
    m_selectMapBtn->setEnabled(false);
    m_deleteMapBtn->setEnabled(false);
    m_saveMapBtn->setEnabled(false);
    m_newMapBtn->setEnabled(false);
    m_followBtn->setEnabled(false);
    m_navSelectBtn->setEnabled(false);

    m_lidarBtn->setText("打开雷达");
    m_cameraBtn->setText("打开摄像头");

    resetMapDisplay();
    resetCameraDisplay();           // 重置摄像头显示
    m_batteryBar->setValue(0);
    m_batteryBar->setFormat("-- V");

    m_connectBtn->setText("连接");
}

// 重置摄像头显示为初始状态
void MainWindow::resetCameraDisplay()
{
    m_cameraLabel->clear();                                         // 清空现有图像
    m_cameraLabel->setText("等待摄像头数据...");                       // 显示初始文字
    m_cameraLabel->setStyleSheet("background-color: lightgray;");   // 重置背景色
    m_cameraEnabled = false;                                        // 重置摄像头状态
    m_cameraBtn->setText("开启摄像头");                              // 重置按钮文本
}

// 重置地图显示
void MainWindow::resetMapDisplay()
{
    setInitialPoseSelection(false);
    m_initialPoseBtn->setEnabled(false);
    clearGlobalPath();
    m_mapWidget->setMapImage(QImage()); // 设置为空图像
}

namespace {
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
        if (m_rosClient->isConnected()) publishTwist(0.0, 0.0);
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
    if (!m_rosClient->isConnected())
    {
        return;
    }

    publishTwist(m_currentLinear, m_currentAngular);
}

void MainWindow::onJoystickChanged(float linear, float angular)
{
    m_currentLinear = linear;
    m_currentAngular = angular;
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
        if (data.toObject()["data"].toBool())
        {
            setInitialPoseSelection(false);
            clearGlobalPath();
            m_navigationAvailable = m_followEnabled = false;
            m_navigationRequestPending = false;
            updateNavigationButton();
        }
    }
    else if (topic.endsWith("map"))
    {
        QJsonObject mapData = data.toObject();
         QJsonObject info = mapData["info"].toObject();
        // 图像大小
        int width = info["width"].toInt();
        int height = info["height"].toInt();
        double resolution = info["resolution"].toDouble();
        double originX = info["origin"].toObject()["position"].toObject()["x"].toDouble();
        double originY = info["origin"].toObject()["position"].toObject()["y"].toDouble();
        // qDebug() << "width:" << width << "height:" << height << "resolution:" << resolution << "originX:" << originX << "originY:" << originY;

        // 图像内容
        QJsonArray mapArray = mapData["data"].toArray();
        QImage img(width, height, QImage::Format_Grayscale8);
        for (int i = 0; i < mapArray.size(); ++i)
        {
            int val = mapArray[i].toInt();
            uint8_t pixel;
            if (val == -1) pixel = 128;
            else pixel = (100 - val) * 255 / 100;
            int x = i % width;
            // int y = i / width;
            int y = height - 1 - (i / width); // 翻转Y坐标 ROS中图像原点在左下角 QT中QImage原点在左上角
            img.setPixel(x, y, qRgb(pixel, pixel, pixel));
        }
        // m_mapWidget->setMapImage(img);  // 设置地图图像到新组件
        if (m_mapWidget->m_mapImage.size() != img.size() ||
            m_mapWidget->m_originX != originX || m_mapWidget->m_originY != originY ||
            m_mapWidget->m_resolution != resolution)
        {
            setInitialPoseSelection(false);
            clearGlobalPath();
        }
        m_mapWidget->setMapInfo(img, originX, originY, resolution); // 使用带有图片信息的接口
        m_initialPoseBtn->setEnabled(m_mapWidget->m_hasMapInfo);
    }
    else if (topic.endsWith("/compressed"))     // 摄像头数据（这里需要摄像头话题名以这个结尾 不要有其他也是这个结尾的 或者继续加前缀 保证不一样）
    {
        if(!m_cameraEnabled)
        {
            resetCameraDisplay();
            return;
        }
        QString imageData = data.toObject()["data"].toString();
        QByteArray imgData = QByteArray::fromBase64(imageData.toLatin1());
        QImage image;
        image.loadFromData(imgData);
        m_cameraLabel->setPixmap(QPixmap::fromImage(image).scaled(m_cameraLabel->size(), Qt::KeepAspectRatio));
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
        QJsonObject pos = pose["position"].toObject();
        QJsonObject ori = pose["orientation"].toObject();

        double x = pos["x"].toDouble();
        double y = pos["y"].toDouble();

        double qx = ori["x"].toDouble();
        double qy = ori["y"].toDouble();
        double qz = ori["z"].toDouble();
        double qw = ori["w"].toDouble();
        double yaw = atan2(2.0 * (qw * qz + qx * qy),
                           1.0 - 2.0 * (qy * qy + qz * qz));

        m_robotX = x;
        m_robotY = y;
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
    // 处理摄像头使能服务响应
    else if (service == "/enable_camera")
    {
        bool success = resp["success"].toBool();
        QString message = resp["message"].toString();
        if (success)
        {
            m_cameraEnabled = !m_cameraEnabled; // 翻转状态
            m_cameraBtn->setText(m_cameraEnabled ? "关闭摄像头" : "开启摄像头");
            if(!m_cameraEnabled)
            {
                resetCameraDisplay();
            }
            QMessageBox::information(this, "摄像头控制", message);
        }
        else
        {
            QMessageBox::warning(this, "摄像头控制", "操作失败：" + message);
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

// ==================================================================== 雷达和摄像头控制 ==================================================================== //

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

void MainWindow::onToggleCameraClicked()
{
    if (!m_rosClient->isConnected())
    {
        QMessageBox::warning(this, "警告", "未连接");
        return;
    }

    QJsonObject args;
    args["data"] = !m_cameraEnabled; // 发送相反的状态
    m_rosClient->callService("/enable_camera", args);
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
    // === 构造 ROS Goal 消息 ===
    // 发布到 /move_base_simple/goal (geometry_msgs/PoseStamped)
    QJsonObject poseStamped;
    poseStamped["header"] = QJsonObject{
        {"stamp", QJsonObject{{"secs", 0}, {"nsecs", 0}}},
        {"frame_id", "map"}
    };

    poseStamped["pose"] = planarPose(position, targetYaw);

    // 发布目标
    clearGlobalPath();
    m_rosClient->publish("/move_base_simple/goal", poseStamped);

    // 提示用户
    QMessageBox::information(this, "导航目标", QString("已发送目标点:\n(%1, %2)").arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2));

    // 退出选择模式
    cancelNavigationSelection();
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

