// mainwindow.h
#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QTimer>
#include <QElapsedTimer>
#include <QLineEdit>
#include <QComboBox>
#include <QPushButton>
#include <QLabel>
#include <QDoubleSpinBox>
#include <QProgressBar>
#include "rosbridgeclient.h"
#include "joystickwidget.h"
#include "mapwidget.h"

class XiaozhiPanel;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

private slots:
    // 连接状态
    void onConnectClicked();          // 连接/断开按钮
    void onConnected();               // ROS连接成功回调
    void onDisconnected();            // ROS连接断开回调

    // 速度控制
    void enableJoyCtrl(bool enable);  // 允许摇杆控制
    void updateSpeedControls();       // 更新速度控制参数
    void onSendTwist();               // 发送速度指令
    void onJoystickChanged(float linear, float angular); // 摇杆值改变回调

    // 消息处理
    void onMessageReceived(const QString &topic, const QJsonValue &data); // ROS消息接收回调
    void onServiceResponse(const QString &service, const QJsonObject &resp); // ROS服务响应回调

    // 地图操作
    void onActionMapClicked();        // 刷新地图列表
    void onSelectMapClicked();        // 选择地图
    void onDeleteMapClicked();        // 删除地图
    void onSaveMapClicked();          // 保存地图
    void onNewMapClicked();           // 新建/结束地图

    // 设备控制
    void onToggleLidarClicked();      // 开启/关闭雷达

    // 控制部分
    void onToggleFollowClicked();     // 开启/关闭目标跟随
    void onNavSelectClicked();        // 导航选择
    void onMapClicked(const QPoint &pixelPos); // 新增：地图被点击
    void cancelNavigationSelection();   // 取消选择（Esc 或二次点击）
    void onInitialPoseSelectClicked();
    void onInitialPoseSelected(const QPointF &position, double yaw);
    void onMotionToolRequested(const QString &id, const QString &action, const QString &target);

private:
    void setupUI();                   // 初始化UI
    void publishTwist(float linear, float angular); // 发布速度消息
    void resetMapDisplay();                         // 重置地图显示
    void updateBatteryDisplay(float voltage);       // 更新电池显示
    void clearGlobalPath();
    void receiveValidatedGoal(const QJsonObject &message);
    void receiveGlobalPath(const QJsonObject &message);
    void updateNavigationButton();
    void setInitialPoseSelection(bool enabled);
    void publishNavigationGoal(const QPointF &position, double yaw);
    void receiveVoiceCommand(const QString &utterance);
    void receiveOdometry(const QJsonObject &message);
    void updateVoiceMotion();
    void stopVoiceMotion(const QString &message = {});
    QString m_activeMotionToolId;
    bool joystickIsDriving() const;
    void setWaypointSelection(bool selecting);
    void receiveWaypointClick(const QPoint &pixel);
    void loadWaypoints();
    bool isFreeMapCell(const QPointF &point) const;

private:
    // ROS通信
    RosBridgeClient *m_rosClient;     // ROS桥接客户端
    QString m_robotIp, m_port, m_topicPrefix; // 机器人IP、端口、话题前缀

    // 左侧UI组件
    MapWidget *m_mapWidget;           // 地图显示控件
    QPushButton *m_initialPoseBtn;
    XiaozhiPanel *m_xiaozhiPanel;
    QComboBox *m_waypointId;
    QPushButton *m_waypointBtn;
    bool m_selectingWaypoint = false;
    bool m_modeSwitching = false;
    QString m_waypointMap;
    QByteArray m_mapCells;
    QMap<QString, QPointF> m_waypoints;

    // 右侧UI组件
    // 连接配置
    QLineEdit *m_ipLineEdit;          // IP输入框
    QLineEdit *m_portLineEdit;        // 端口输入框
    QPushButton *m_connectBtn;        // 连接按钮
    // 电池信息
    QProgressBar *m_batteryBar;       // 电池电量进度条
    // 设备控制
    QPushButton *m_lidarBtn;          // 雷达控制按钮
    // 地图配置
    QComboBox *m_mapSelectCombo;      // 地图选择下拉框
    QPushButton *m_actionMapBtn;      // 地图操作按钮(刷新)
    QPushButton *m_selectMapBtn;      // 选择地图按钮
    QPushButton *m_deleteMapBtn;      // 删除地图按钮
    QPushButton *m_saveMapBtn;        // 保存地图按钮
    QPushButton *m_newMapBtn;         // 新建地图按钮
    // 控制方式
    QPushButton *m_followBtn;         // 目标跟随按钮
    QPushButton *m_navSelectBtn;      // 导航选择按钮
    JoystickWidget *m_joystick;       // 摇杆控件
    QDoubleSpinBox *m_maxLinearSpeedBox; // 最大线速度调节框
    QDoubleSpinBox *m_reverseSpeedBox;
    QDoubleSpinBox *m_maxAngularSpeedBox; // 最大角速度调节框
    QPushButton *m_applySpeedBtn;     // 应用速度参数按钮

    // 控制变量
    // 地图管理
    QStringList m_availableMaps;      // 可用地图列表
    // 速度控制
    QTimer m_twistTimer;                        // 发送速度定时器
    float m_currentLinear, m_currentAngular;    // 当前线速度和角速度
    float m_maxLinearSpeed, m_maxAngularSpeed;  // 最大线速度和角速度
    // 设备状态
    bool m_followEnabled;               // 目标跟随状态
    bool m_lidarEnabled;                // 雷达状态
    bool m_selectingNavGoal = false;    // 是否处于选择导航目标模式

private:
    // 机器人位姿（自动从 AMCL 或 TF 获取）
    double m_robotX = 0.0;
    double m_robotY = 0.0;
    double m_robotYaw = 0.0;
    bool m_hasRobotPose = false;
    bool m_hasGlobalPathGoal = false;
    QPointF m_globalPathGoal;
    double m_globalPathGoalStamp = 0.0;
    double m_globalPathNewestStamp = 0.0;
    double m_retiredGlobalPathStamp = 0.0;
    bool m_navigationAvailable = false;
    bool m_navigationRequestPending = false;
    bool m_requestedNavigationEnabled = false;
    QString m_navigationState;
    QElapsedTimer m_navigationStateAge;
    QString m_safetyState;
    QElapsedTimer m_safetyStateAge;

    enum class VoiceMotion { None, Forward, Reverse, Left, Right };
    VoiceMotion m_voiceMotion = VoiceMotion::None;
    QTimer m_voiceMotionTimer;
    QElapsedTimer m_voiceMotionAge;
    QElapsedTimer m_odomAge;
    double m_odomStamp = 0.0;
    QPointF m_odomPosition;
    double m_odomYaw = 0.0;
    double m_odomLinear = 0.0;
    double m_odomAngular = 0.0;
    QPointF m_voiceStartPosition;
    double m_voiceStartYaw = 0.0;
};

#endif // MAINWINDOW_H
