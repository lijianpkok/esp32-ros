#include "mainwindow.h"
#include <QtTest>
#include <QWebSocketServer>
#include <QJsonArray>
#include <QFile>
#include <QDir>
#include <QMessageBox>
#include <QStatusBar>
#include <QDoubleSpinBox>
#include <memory>

namespace {
QJsonObject header(double stamp, const QString &frame = "map")
{
    const int secs = static_cast<int>(stamp);
    return {{"frame_id", frame}, {"stamp", QJsonObject{{"secs", secs}, {"nsecs", (stamp-secs)*1e9}}}};
}
QJsonObject pose(double x, double y)
{
    return {{"position", QJsonObject{{"x", x}, {"y", y}, {"z", 0}}},
            {"orientation", QJsonObject{{"x", 0}, {"y", 0}, {"z", 0}, {"w", 1}}}};
}
QJsonObject goal(double stamp, double x = 1., double y = 1.)
{
    return {{"header", header(stamp)}, {"pose", pose(x, y)}};
}
QJsonObject plan(double stamp, const QString &frame = "map", double endX = 1.)
{
    return {{"header", header(stamp, frame)}, {"poses", QJsonArray{
        goal(stamp, -.8, -.8), goal(stamp, -.8, .6), goal(stamp, endX, 1.)}}};
}
int bluePixels(const QImage &image)
{
    int count = 0;
    for (int y = 0; y < image.height(); ++y)
        for (int x = 0; x < image.width(); ++x) {
            const QColor c = image.pixelColor(x,y);
            if (c.blue() > 180 && c.red() < 35 && c.green() > 60 && c.green() < 160) ++count;
        }
    return count;
}
bool hasBlueNear(const QImage &image, const QPoint &point)
{
    for (int y = point.y()-4; y <= point.y()+4; ++y)
        for (int x = point.x()-4; x <= point.x()+4; ++x)
            if (image.rect().contains(x,y)) {
                const QColor c = image.pixelColor(x,y);
                if (c.blue() > 180 && c.red() < 35 && c.green() > 60 && c.green() < 160) return true;
            }
    return false;
}
}

class GlobalPathTest : public QObject
{
    Q_OBJECT
    std::unique_ptr<MainWindow> window;
    std::unique_ptr<QWebSocketServer> server;
    QWebSocket *peer = nullptr;
    MapWidget *map = nullptr;
    QList<QJsonObject> outbound;

    void publish(const QString &topic, const QJsonObject &message)
    {
        QSignalSpy received(window->findChild<RosBridgeClient *>(), &RosBridgeClient::messageReceived);
        peer->sendTextMessage(QJsonDocument(QJsonObject{{"op", "publish"}, {"topic", topic}, {"msg", message}}).toJson());
        QTRY_COMPARE(received.count(), 1);
    }
    QImage rendered() { return map->grab().toImage(); }
    void activate(double stamp) { publish("/navigation/validated_goal", goal(stamp)); }
    QPushButton *navButton() { return window->findChild<QPushButton *>("navigationToggle"); }
    QList<QJsonObject> navRequests()
    {
        QList<QJsonObject> result;
        for (const auto &m : outbound)
            if (m["op"]=="call_service" && m["service"]=="/navigation/enable") result.append(m);
        return result;
    }
    void response(const QJsonObject &request, bool callSuccess, const QJsonValue &values)
    {
        peer->sendTextMessage(QJsonDocument(QJsonObject{{"op","service_response"},
            {"id",request["id"]},{"service","/navigation/enable"},{"result",callSuccess},{"values",values}}).toJson());
        QTest::qWait(100);
    }

private slots:
    void init()
    {
        server.reset(new QWebSocketServer("ROS fixture", QWebSocketServer::NonSecureMode));
        QVERIFY(server->listen(QHostAddress::LocalHost, 0));
        connect(server.get(), &QWebSocketServer::newConnection, this, [this]() {
            peer = server->nextPendingConnection();
            connect(peer, &QWebSocket::textMessageReceived, this, [this](const QString &text) {
                outbound.append(QJsonDocument::fromJson(text.toUtf8()).object());
            });
        });
        window.reset(new MainWindow);
        window->setAttribute(Qt::WA_DontShowOnScreen);
        window->resize(1100,900);
        window->show();
        auto client = window->findChild<RosBridgeClient *>();
        client->connectToRos(QString("ws://127.0.0.1:%1").arg(server->serverPort()));
        QTRY_VERIFY(peer && client->isConnected());
        QTRY_VERIFY(outbound.size() >= 10);
        map = window->findChild<MapWidget *>();
        QVERIFY(map);
        QJsonArray pixels;
        for (int i=0; i<10000; ++i) pixels.append(0);
        publish("/map", {{"info", QJsonObject{{"width",100},{"height",100},{"resolution",.05},
            {"origin",pose(-2.5,-2.5)}}},{"data",pixels}});
        QVERIFY(map->m_hasMapInfo);
    }
    void cleanup()
    {
        window.reset();
        if (peer) { peer->close(); delete peer; peer=nullptr; }
        server.reset();
        outbound.clear();
    }
    void requestedSpeedDefaultsAndAsymmetricJoystickScaling()
    {
        auto forward=window->findChild<QDoubleSpinBox *>("forwardSpeed");
        auto reverse=window->findChild<QDoubleSpinBox *>("reverseSpeed");
        auto angular=window->findChild<QDoubleSpinBox *>("angularSpeed");
        QVERIFY(forward && reverse && angular);
        QCOMPARE(forward->value(),.10); QCOMPARE(forward->maximum(),.20);
        QCOMPARE(reverse->value(),.05); QCOMPARE(reverse->maximum(),.05);
        QCOMPARE(angular->value(),.50); QCOMPARE(angular->maximum(),1.0);
        JoystickWidget joystick;
        QSignalSpy speed(&joystick,&JoystickWidget::valueChanged);
        QTest::keyPress(&joystick,Qt::Key_Up);
        QVERIFY(qAbs(speed.last()[0].toFloat()-.10f)<1e-6f);
        QTest::keyRelease(&joystick,Qt::Key_Up);
        QTest::keyPress(&joystick,Qt::Key_Down);
        QVERIFY(qAbs(speed.last()[0].toFloat()+.05f)<1e-6f);
        QTest::keyRelease(&joystick,Qt::Key_Down);
        QTest::keyPress(&joystick,Qt::Key_Left);
        QVERIFY(qAbs(speed.last()[1].toFloat()-.50f)<1e-6f);
        QTest::keyRelease(&joystick,Qt::Key_Left);
        joystick.setMaxLinearVelocity(.20f);joystick.setMaxAngularVelocity(1.0f);
        QTest::keyPress(&joystick,Qt::Key_Up);
        QTest::keyPress(&joystick,Qt::Key_Left);
        QVERIFY(qAbs(speed.last()[0].toFloat()-.20f)<1e-6f);
        QVERIFY(qAbs(speed.last()[1].toFloat()-1.0f)<1e-6f);
        QTest::keyRelease(&joystick,Qt::Key_Left);QTest::keyRelease(&joystick,Qt::Key_Up);
        QTest::mousePress(&joystick,Qt::LeftButton,Qt::NoModifier,QPoint(100,180));
        QVERIFY(qAbs(speed.last()[0].toFloat()+.05f)<1e-6f);
        QTest::mouseRelease(&joystick,Qt::LeftButton);
        QVERIFY(qAbs(speed.last()[0].toFloat())<1e-6f);
    }
    void receivesRealPathSubscriptionAndDrawsScaledPannedPath()
    {
        bool subscribed=false;
        for (const auto &m : outbound)
            if (m["op"]=="subscribe" && m["topic"]=="/move_base/GlobalPlanner/plan") {
                subscribed=true;
                QCOMPARE(m["type"].toString(),QString("nav_msgs/Path"));
                QCOMPARE(m["queue_length"].toInt(),1);
                QCOMPARE(m["throttle_rate"].toInt(),200);
            }
        QVERIFY(subscribed);
        activate(10);publish("/move_base/GlobalPlanner/plan",plan(11));
        QVERIFY(bluePixels(rendered())>100);
        for (double scale : {.8, 2.1, 3.55}) {
            map->m_scale=scale;map->m_offset=QPoint(13,-9);map->update();
            const int sx=static_cast<int>(100*scale),sy=static_cast<int>(100*scale);
            const double px=13+(map->width()-sx)/2+(-.8+2.5)/.05*scale;
            const double py=-9+(map->height()-sy)/2+(100-(0.+2.5)/.05)*scale;
            const QImage image=rendered();
            QVERIFY2(hasBlueNear(image,QPoint(qRound(px),qRound(py))),"Map XY->pixel/zoom/pan path placement incorrect");
            const QRect imageRect(13+(map->width()-sx)/2,-9+(map->height()-sy)/2,sx,sy);
            for (int y=0; y<image.height(); ++y)
                for (int x=0; x<image.width(); ++x)
                    if (!imageRect.contains(x,y)) {
                        const QColor color=image.pixelColor(x,y);
                        QVERIFY(!(color.blue()>180 && color.red()<35 && color.green()>60 && color.green()<160));
                    }
        }
    }
    void ignoresStalePlanAndWrongEndpointForNewGoal()
    {
        publish("/move_base/GlobalPlanner/plan",plan(11));
        QCOMPARE(bluePixels(rendered()),0);
        activate(12);publish("/move_base/GlobalPlanner/plan",plan(11));
        QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(13,"map",-1));
        QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(14));
        QVERIFY(bluePixels(rendered())>100);
        activate(20);QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(14));QCOMPARE(bluePixels(rendered()),0);
    }
    void emptyMalformedAndWrongFrameClearOldLine()
    {
        activate(10);publish("/move_base/GlobalPlanner/plan",plan(11));
        QVERIFY(bluePixels(rendered())>100);
        publish("/move_base/GlobalPlanner/plan",{{"header",header(12)},{"poses",QJsonArray{}}});
        QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(13));QVERIFY(bluePixels(rendered())>100);
        publish("/move_base/GlobalPlanner/plan",plan(14,"odom"));QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(15));QVERIFY(bluePixels(rendered())>100);
        publish("/move_base/GlobalPlanner/plan",{{"header",header(16)},{"poses",QJsonArray{QJsonObject{}}}});
        QCOMPARE(bluePixels(rendered()),0);
        publish("/move_base/GlobalPlanner/plan",plan(14));QCOMPARE(bluePixels(rendered()),0);
    }
    void terminalStatesAndModeSwitchRejectDelayedMessages()
    {
        int stamp=10;
        for (const QString &state : {"cancelled:teleop-override","finished:status-3","rejected:unsafe-global-plan","disarmed:operator","fault:wheel-stall"}) {
            activate(stamp);publish("/move_base/GlobalPlanner/plan",plan(stamp+1));QVERIFY(bluePixels(rendered())>100);
            publish("/navigation/goal_state",{{"data",state}});QCOMPARE(bluePixels(rendered()),0);
            activate(stamp);publish("/move_base/GlobalPlanner/plan",plan(stamp+2));QCOMPARE(bluePixels(rendered()),0);
            stamp+=10;
        }
        activate(stamp);publish("/move_base/GlobalPlanner/plan",plan(stamp+1));
        publish("/navigation/mode_switching",{{"data",true}});QCOMPARE(bluePixels(rendered()),0);
    }
    void realRecordedGoalAndPlanFixture()
    {
        QFile fixture(qEnvironmentVariable("ROS_PATH_FIXTURE"));QVERIFY(fixture.open(QIODevice::ReadOnly));
        const auto obj=QJsonDocument::fromJson(fixture.readAll()).object();
        publish("/map",obj["map"].toObject());
        publish("/amcl_pose",obj["amcl"].toObject());
        publish("/navigation/validated_goal",obj["goal"].toObject());
        publish("/move_base/GlobalPlanner/plan",obj["plan"].toObject());
        QVERIFY(bluePixels(rendered())>5);
        // Enlarge the real map around the known room, then save an actual Qt render.
        map->m_scale=3.55;
        const int imageX=(map->width()-int(map->m_mapImage.width()*3.55))/2;
        const int imageY=(map->height()-int(map->m_mapImage.height()*3.55))/2;
        map->m_offset=QPoint(map->width()/2-imageX-int(200*3.55),map->height()/2-imageY-int(184*3.55));
        map->update();
        QVERIFY(bluePixels(rendered())>10);
        const QString output=qEnvironmentVariable("ROS_PATH_SCREENSHOT");
        QVERIFY(!output.isEmpty());QVERIFY(window->grab().save(output));
        publish("/navigation/goal_state",{{"data","finished:status-3"}});
        QCOMPARE(bluePixels(rendered()),0);
    }
    void disconnectAndLocalMapSwitchClearPathWithoutSendingMotion()
    {
        activate(10);publish("/move_base/GlobalPlanner/plan",plan(11));QVERIFY(bluePixels(rendered())>100);
        auto combo=window->findChild<QComboBox *>();QVERIFY(combo);
        combo->addItem("1111");combo->setCurrentIndex(combo->count()-1);
        QVERIFY(!combo->currentText().isEmpty());
        QVERIFY(QMetaObject::invokeMethod(window.get(),"onSelectMapClicked",Qt::DirectConnection));
        QCOMPARE(bluePixels(rendered()),0);
        activate(20);publish("/move_base/GlobalPlanner/plan",plan(21));QVERIFY(bluePixels(rendered())>100);
        peer->close();QTRY_VERIFY(!window->findChild<RosBridgeClient *>()->isConnected());
        QTRY_COMPARE(bluePixels(rendered()),0);
        for (const auto &m : outbound) {
            if (m["op"]=="publish") {
                QCOMPARE(m["topic"].toString(),QString("/teleop/cmd_vel"));
                const auto v=m["msg"].toObject();
                QCOMPARE(v["linear"].toObject()["x"].toDouble(),0.);
                QCOMPARE(v["angular"].toObject()["z"].toDouble(),0.);
            }
        }
    }
    void navigationWaitsForLoadedCoreWithoutModalDialogs()
    {
        QVERIFY(navButton());QVERIFY(!navButton()->isEnabled());
        QVERIFY(QMetaObject::invokeMethod(window.get(),"onToggleFollowClicked",Qt::DirectConnection));
        QCOMPARE(navRequests().size(),0);
        QVERIFY(window->statusBar()->currentMessage().contains("加载地图"));
        for (int i=0;i<3;++i)
            peer->sendTextMessage(QJsonDocument(QJsonObject{{"op","service_response"},
                {"service","/manager/load_map"},{"values",QJsonObject{{"success",true},
                {"message","navigation launch started, disabled until /navigation/enable; verify nodes ready"}}}}).toJson());
        QTest::qWait(150);
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
        QVERIFY(!navButton()->isEnabled());
        publish("/navigation/goal_state",{{"data","disarmed:enable-service-required"}});
        QVERIFY(navButton()->isEnabled());
    }
    void navigationEnableDisableAndDuplicateResponseAreIdempotent()
    {
        publish("/navigation/goal_state",{{"data","disarmed:enable-service-required"}});
        navButton()->click();QTRY_COMPARE(navRequests().size(),1);
        const auto enable=navRequests().last();
        QVERIFY(!enable["id"].toString().isEmpty());
        QVERIFY(enable["args"].toObject()["data"].toBool());
        QVERIFY(!navButton()->isEnabled());
        QVERIFY(QMetaObject::invokeMethod(window.get(),"onToggleFollowClicked",Qt::DirectConnection));
        QTest::qWait(50);QCOMPARE(navRequests().size(),1);
        response(enable,true,QJsonObject{{"success",true},{"message","ready:select-new-goal"}});
        QVERIFY(navButton()->isEnabled());QCOMPARE(navButton()->text(),QString("禁用导航"));
        response(enable,true,QJsonObject{{"success",true},{"message","ready:select-new-goal"}});
        QCOMPARE(navButton()->text(),QString("禁用导航"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
        navButton()->click();QTRY_COMPARE(navRequests().size(),2);
        const auto disable=navRequests().last();
        QVERIFY(!disable["args"].toObject()["data"].toBool());
        QVERIFY(disable["id"]!=enable["id"]);
        response(disable,true,QJsonObject{{"success",true},{"message","disarmed:operator"}});
        QCOMPARE(navButton()->text(),QString("启用导航"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
    }
    void failedTransportShowsReasonAndRecoversWithoutEmptyPopup()
    {
        publish("/navigation/goal_state",{{"data","disarmed:enable-service-required"}});
        navButton()->click();QTRY_COMPARE(navRequests().size(),1);
        response(navRequests().last(),false,QString("Service /navigation/enable does not exist"));
        QVERIFY(navButton()->isEnabled());QCOMPARE(navButton()->text(),QString("启用导航"));
        QVERIFY(window->statusBar()->currentMessage().contains("does not exist"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
        navButton()->click();QTRY_COMPARE(navRequests().size(),2);
        response(navRequests().last(),false,QJsonObject{});
        QVERIFY(window->statusBar()->currentMessage().contains("地图已加载"));
        QVERIFY(navButton()->isEnabled());
        navButton()->click();QTRY_COMPARE(navRequests().size(),3);
        response(navRequests().last(),true,QJsonObject{{"success",false},{"message","operator denied"}});
        QVERIFY(window->statusBar()->currentMessage().contains("operator denied"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
    }
    void rosbridgeErrorStatusRecoversButtonWithoutToggling()
    {
        publish("/navigation/goal_state",{{"data","disarmed:enable-service-required"}});
        navButton()->click();QTRY_COMPARE(navRequests().size(),1);
        peer->sendTextMessage(QJsonDocument(QJsonObject{{"op","status"},{"id",navRequests().last()["id"]},
            {"level","error"},{"msg","Service unavailable"}}).toJson());
        QTRY_VERIFY(navButton()->isEnabled());
        QVERIFY(window->statusBar()->currentMessage().contains("Service unavailable"));
        QCOMPARE(navButton()->text(),QString("启用导航"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
    }
    void navigationTimeoutIgnoresLateReplyAndNextRequestWorks()
    {
        publish("/navigation/goal_state",{{"data","disarmed:enable-service-required"}});
        navButton()->click();QTRY_COMPARE(navRequests().size(),1);
        const auto expired=navRequests().last();
        QTRY_VERIFY_WITH_TIMEOUT(navButton()->isEnabled(),7000);
        QVERIFY(window->statusBar()->currentMessage().contains("超时"));
        navButton()->click();QTRY_COMPARE(navRequests().size(),2);
        response(expired,true,QJsonObject{{"success",true},{"message","ready:select-new-goal"}});
        QVERIFY(!navButton()->isEnabled());
        response(navRequests().last(),true,QJsonObject{{"success",true},{"message","ready:select-new-goal"}});
        QVERIFY(navButton()->isEnabled());QCOMPARE(navButton()->text(),QString("禁用导航"));
        QVERIFY(window->findChildren<QMessageBox *>().isEmpty());
    }
};

QTEST_MAIN(GlobalPathTest)
#include "global_path_test.moc"
