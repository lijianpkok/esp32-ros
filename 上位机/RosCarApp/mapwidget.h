// mapwidget.h
#ifndef MAPWIDGET_H
#define MAPWIDGET_H

#include <QWidget>
#include <QImage>
#include <QPoint>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QVector>
#include <QMap>

class MapWidget : public QWidget
{
    Q_OBJECT

public:
    explicit MapWidget(QWidget *parent = nullptr);

    void setMapImage(const QImage &image);      // 设置要显示的图像
    void setMapInfo(const QImage &image, double originX, double originY, double resolution);    // 设置要显示的图像 带图像信息的
    void setRobotPose(double x, double y, double yaw);  // 设置小车位置
    void resetView();
    void setGlobalPath(const QVector<QPointF> &points);
    void clearGlobalPath();
    QPointF pixelToMap(const QPoint &pixelPos) const;
    bool containsMapPixel(const QPoint &pixelPos) const;
    void setWaypoints(const QMap<QString, QPointF> &waypoints);
    bool isSelectingInitialPose() const { return m_selectingInitialPose; }
    void setInitialPoseSelection(bool enabled);

protected:
    void paintEvent(QPaintEvent *event) override;       // 绘制事件
    void wheelEvent(QWheelEvent *event) override;       // 鼠标滚轮事件
    void mousePressEvent(QMouseEvent *event) override;  // 鼠标点击
    void mouseMoveEvent(QMouseEvent *event) override;   // 鼠标拖动
    void mouseReleaseEvent(QMouseEvent *event) override;// 鼠标释放
    void resizeEvent(QResizeEvent *event) override;

signals:
    void mapClicked(const QPoint &pixelPos); // 鼠标左键点击地图时发出（仅当启用交互时）
    void initialPoseSelected(const QPointF &position, double yaw);

public:
    QImage m_mapImage;
    qreal m_scale;
    QPoint m_offset;
    QPoint m_lastMousePos;
    bool m_dragging;
    qreal m_minScale;
    qreal m_maxScale;

    // 当前显示的图像信息
    double m_originX = 0.0;
    double m_originY = 0.0;
    double m_resolution = 0.0; // 米/像素
    bool m_hasMapInfo = false; // 标记是否设置了有效元信息

    // 区分点击和拖拽
    static const int CLICK_THRESHOLD = 3; // 像素，小于这个距离视为点击

    // 地图中显示的小车位置
    QPointF m_robotPos; // 位置 (x, y)
    double m_robotYaw; // 朝向 (yaw)

private:
    QRect mapTargetRect() const;

    QVector<QPointF> m_globalPath;
    QMap<QString, QPointF> m_waypoints;
    bool m_hasRobotPose = false;
    bool m_mapPressed = false;
    bool m_selectingInitialPose = false;
    bool m_draggingInitialPose = false;
    QPoint m_initialPoseStart;
    QPoint m_initialPoseEnd;
};

#endif // MAPWIDGET_H
