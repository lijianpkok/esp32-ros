QT += core gui widgets network websockets testlib
CONFIG += console testcase c++17
CONFIG -= app_bundle
TARGET = global_path_test
INCLUDEPATH += ../../apps/RosCarApp
SOURCES += global_path_test.cpp \
    ../../apps/RosCarApp/mainwindow.cpp \
    ../../apps/RosCarApp/mapwidget.cpp \
    ../../apps/RosCarApp/joystickwidget.cpp \
    ../../apps/RosCarApp/rosbridgeclient.cpp
HEADERS += ../../apps/RosCarApp/mainwindow.h \
    ../../apps/RosCarApp/mapwidget.h \
    ../../apps/RosCarApp/joystickwidget.h \
    ../../apps/RosCarApp/rosbridgeclient.h
