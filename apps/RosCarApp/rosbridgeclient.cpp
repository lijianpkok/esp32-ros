// rosbridgeclient.cpp
#include "rosbridgeclient.h"
#include <QDebug>
#include <QNetworkProxy>

RosBridgeClient::RosBridgeClient(QObject *parent)
    : QObject(parent)
{
    // Robot LAN traffic must bypass the desktop system proxy.
    m_webSocket.setProxy(QNetworkProxy::NoProxy);
    m_connectTimer.setSingleShot(true);
    m_connectTimer.setInterval(5000);
    connect(&m_connectTimer, &QTimer::timeout, this, [this]() {
        m_webSocket.abort();
        emit connectionStatus("连接超时，请检查泰山派 IP 和 9090 端口");
    });
    connect(&m_webSocket, &QWebSocket::connected, this, &RosBridgeClient::onConnected);
    connect(&m_webSocket, &QWebSocket::disconnected, this, &RosBridgeClient::onDisconnected);
    connect(&m_webSocket, QOverload<QAbstractSocket::SocketError>::of(&QWebSocket::error), this, &RosBridgeClient::onError);
    connect(&m_webSocket, &QWebSocket::textMessageReceived, this, &RosBridgeClient::onTextMessageReceived);

    m_reconnectTimer.setSingleShot(true);
    connect(&m_reconnectTimer, &QTimer::timeout, this, &RosBridgeClient::onReconnectTimerTimeout);
}

void RosBridgeClient::onReconnectTimerTimeout()
{
    connectToRos(m_url);
}

void RosBridgeClient::connectToRos(const QString &url)
{
    m_url = url;
    emit connectionStatus("正在直连 " + url);
    m_connectTimer.start();
    m_webSocket.open(QUrl(url));
}

void RosBridgeClient::disconnectToRos()
{
    m_connectTimer.stop();
    m_webSocket.close();  // 使用QWebSocket的close方法断开连接
}

void RosBridgeClient::onConnected()
{
    m_connectTimer.stop();
    emit connectionStatus("已连接 " + m_url);
    qDebug() << "Connected to ROS Bridge";
    emit connected();
}

void RosBridgeClient::onDisconnected()
{
    m_navigationRequestId.clear();
    m_connectTimer.stop();
    emit connectionStatus("连接已断开");
    qDebug() << "Disconnected from ROS Bridge";
    emit disconnected();
    m_reconnectTimer.stop();  // 断开连接时停止重连定时器
}

void RosBridgeClient::onError(QAbstractSocket::SocketError error)
{
    m_connectTimer.stop();
    emit connectionStatus("连接失败：" + m_webSocket.errorString());
    qDebug() << "WebSocket Error:" << error;
}

void RosBridgeClient::onTextMessageReceived(const QString &message)
{
    QJsonDocument doc = QJsonDocument::fromJson(message.toUtf8());
    QJsonObject obj = doc.object();

    QString op = obj["op"].toString();
    if (op == "publish")
    {
        QString topic = obj["topic"].toString();
        QJsonValue data = obj["msg"];
        emit messageReceived(topic, data);
    }
    else if (op == "service_response")
    {
        QString service = obj["service"].toString();
        QJsonObject response = obj["values"].toObject();
        if (service == "/navigation/enable")
        {
            // Match exactly one in-flight request; duplicates and late replies
            // cannot toggle the button state or show feedback repeatedly.
            if (m_navigationRequestId.isEmpty() || obj["id"].toString() != m_navigationRequestId)
                return;
            m_navigationRequestId.clear();
            if (obj.contains("result") && !obj["result"].toBool())
            {
                QString reason = response["message"].toString();
                if (reason.isEmpty()) reason = obj["values"].toString();
                if (reason.isEmpty()) reason = obj["message"].toString();
                if (reason.isEmpty()) reason = "导航服务调用失败，请确认地图已加载且导航节点已启动";
                emit serviceCallFailed(service, reason);
                return;
            }
        }
        emit serviceResponse(service, response);
    }
    else if (op == "status" && obj["level"].toString() == "error" &&
             !m_navigationRequestId.isEmpty() && obj["id"].toString() == m_navigationRequestId)
    {
        m_navigationRequestId.clear();
        const QString reason = obj["msg"].toString("导航服务调用失败");
        emit serviceCallFailed("/navigation/enable", reason);
    }
}

void RosBridgeClient::subscribe(const QString &topic, const QString &type)
{
    QJsonObject msg;
    msg["op"] = "subscribe";
    msg["topic"] = topic;
    msg["type"] = type;
    if (topic.endsWith("/map") && msg["op"] == "subscribe")
    {
        msg["throttle_rate"] = 2000;
        msg["queue_length"] = 1;
    }
    else if (topic == "/move_base/GlobalPlanner/plan")
    {
        msg["throttle_rate"] = 200;
        msg["queue_length"] = 1;
    }
    m_webSocket.sendTextMessage(QJsonDocument(msg).toJson());
}

void RosBridgeClient::publish(const QString &topic, const QJsonObject &msg)
{
    QJsonObject pubMsg;
    pubMsg["op"] = "publish";
    pubMsg["topic"] = topic;
    pubMsg["msg"] = msg;
    m_webSocket.sendTextMessage(QJsonDocument(pubMsg).toJson());
}

void RosBridgeClient::advertise(const QString &topic, const QString &type)
{
    QJsonObject msg;
    msg["op"] = "advertise";
    msg["topic"] = topic;
    msg["type"] = type;
    m_webSocket.sendTextMessage(QJsonDocument(msg).toJson());
}

void RosBridgeClient::callService(const QString &service, const QJsonObject &args)
{
    QJsonObject msg;
    msg["op"] = "call_service";
    msg["service"] = service;
    msg["args"] = args;
    if (service == "/navigation/enable")
    {
        m_navigationRequestId = QString("navigation-enable-%1").arg(++m_serviceSerial);
        const QString requestId = m_navigationRequestId;
        msg["id"] = requestId;
        QTimer::singleShot(5000, this, [this, requestId]() {
            if (m_navigationRequestId != requestId) return;
            m_navigationRequestId.clear();
            emit serviceCallFailed("/navigation/enable", "导航服务响应超时，请检查连接和地图加载状态");
        });
    }
    m_webSocket.sendTextMessage(QJsonDocument(msg).toJson());
}

bool RosBridgeClient::isConnected() const
{
    return m_webSocket.state() == QAbstractSocket::ConnectedState;
}
