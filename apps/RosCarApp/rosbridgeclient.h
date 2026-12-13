// rosbridgeclient.h
#ifndef ROSBRIDGECLIENT_H
#define ROSBRIDGECLIENT_H

#include <QObject>
#include <QWebSocket>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTimer>

class RosBridgeClient : public QObject
{
    Q_OBJECT

public:
    explicit RosBridgeClient(QObject *parent = nullptr);

    // 连接
    void connectToRos(const QString &url);
    void disconnectToRos();

    void subscribe(const QString &topic, const QString &type);              // 消息处理之 订阅一个话题（话题数据类型 如"/map"）
    void publish(const QString &topic, const QJsonObject &msg);             // 消息处理之 发布一个话题消息（话题消息 json格式）
    void advertise(const QString &topic, const QString &type);              // 消息处理之 声明一个话题（消息类型）
    void callService(const QString &service, const QJsonObject &args);      // 消息处理之 处理一个服务（"/save_map"）
    bool isConnected() const;

signals:
    void connected();
    void disconnected();
    void connectionStatus(const QString &status);
    void messageReceived(const QString &topic, const QJsonValue &data);             // 收到话题消息处理
    void serviceResponse(const QString &service, const QJsonObject &response);      // 收到服务消息处理
    void serviceCallFailed(const QString &service, const QString &message);

private slots:
    void onConnected();
    void onDisconnected();
    void onError(QAbstractSocket::SocketError error);
    void onTextMessageReceived(const QString &message);     // 接收到消息后进行解析为话题或者服务 再调用对应的处理
    void onReconnectTimerTimeout();                         // 重连定时器超时处理

private:
    QWebSocket m_webSocket;
    QTimer m_reconnectTimer;
    QTimer m_connectTimer;
    QString m_url;
    QString m_navigationRequestId;
    quint64 m_serviceSerial = 0;
};

#endif // ROSBRIDGECLIENT_H
