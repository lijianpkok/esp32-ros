QT       += core gui

greaterThan(QT_MAJOR_VERSION, 4): QT += widgets

CONFIG += c++17

# You can make your code fail to compile if it uses deprecated APIs.
# In order to do so, uncomment the following line.
#DEFINES += QT_DISABLE_DEPRECATED_BEFORE=0x060000    # disables all the APIs deprecated before Qt 6.0.0

SOURCES += \
    joystickwidget.cpp \
    main.cpp \
    mainwindow.cpp \
    mapwidget.cpp \
    rosbridgeclient.cpp \
    xiaozhipanel.cpp

HEADERS += \
    joystickwidget.h \
    mainwindow.h \
    mapwidget.h \
    rosbridgeclient.h \
    xiaozhipanel.h

FORMS += \
    mainwindow.ui

QT += core gui widgets network websockets
win32: LIBS += -lcrypt32

# Windows下可能需要指定WebSocket库路径
# INCLUDEPATH += /path/to/websocket/headers
# LIBS += -lQt5WebSockets

# Default rules for deployment.
qnx: target.path = /tmp/$${TARGET}/bin
else: unix:!android: target.path = /opt/$${TARGET}/bin
!isEmpty(target.path): INSTALLS += target

!equals(QT_MAJOR_VERSION, 5): error("Use Qt 5.15 with WebSockets")
