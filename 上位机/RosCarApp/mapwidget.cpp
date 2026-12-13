// mapwidget.cpp
#include "mapwidget.h"
#include <cmath>
#include <QLineF>
#include <QPainter>
#include <QWheelEvent>
#include <QMouseEvent>
#include <QDebug>
#include <QPainterPath>

MapWidget::MapWidget(QWidget *parent)
    : QWidget(parent)
    , m_scale(1.0)
    , m_offset(0, 0)
    , m_dragging(false)
    , m_minScale(0.1)
    , m_maxScale(10.0)
{
    setMouseTracking(true);
    setMinimumSize(400, 400);
}

void MapWidget::resetView()
{
    m_draggingInitialPose = false;
    if (m_mapImage.isNull())
    {
        m_scale = 1.0;
        m_offset = QPoint(0, 0);
    }
    else
    {
        // 默认缩放：使地图适应窗口
        qreal scaleX = static_cast<qreal>(width()) / m_mapImage.width();
        qreal scaleY = static_cast<qreal>(height()) / m_mapImage.height();
        m_scale = qMin(scaleX, scaleY);
        m_scale = qBound(m_minScale, m_scale, m_maxScale);
        m_offset = QPoint(0, 0);
    }
    update();
}

void MapWidget::setMapImage(const QImage &image)
{
    m_mapImage = image;
    m_hasMapInfo = false;
    m_hasRobotPose = false;
    m_mapPressed = false;
    m_dragging = false;
    clearGlobalPath();
    resetView();
}

void MapWidget::setMapInfo(const QImage &image, double originX, double originY, double resolution)
{
    const bool sameGeometry = m_hasMapInfo && image.size() == m_mapImage.size() &&
        originX == m_originX && originY == m_originY && resolution == m_resolution;
    if (!sameGeometry)
        clearGlobalPath();
    m_mapImage = image;
    m_originX = originX;
    m_originY = originY;
    m_resolution = resolution;
    m_hasMapInfo = (resolution > 0 && !image.isNull());
    if (sameGeometry && m_selectingInitialPose)
        update();
    else
        resetView();
}

void MapWidget::setGlobalPath(const QVector<QPointF> &points)
{
    m_globalPath = points;
    update();
}

void MapWidget::clearGlobalPath()
{
    m_globalPath.clear();
    update();
}

void MapWidget::setRobotPose(double x, double y, double yaw)
{
    m_robotPos = QPointF(x, y);
    m_robotYaw = yaw;
    m_hasRobotPose = true;
    update(); // 触发重绘
}

QRect MapWidget::mapTargetRect() const
{
    const QSize size(static_cast<int>(m_mapImage.width() * m_scale),
                     static_cast<int>(m_mapImage.height() * m_scale));
    const QPoint centerOffset((width() - size.width()) / 2, (height() - size.height()) / 2);
    return QRect(m_offset + centerOffset, size);
}

QPointF MapWidget::pixelToMap(const QPoint &pixelPos) const
{
    const QPoint relative = pixelPos - mapTargetRect().topLeft();
    const double imageX = relative.x() / m_scale;
    const double imageY = relative.y() / m_scale;
    return QPointF(m_originX + imageX * m_resolution,
                   m_originY + (m_mapImage.height() - imageY) * m_resolution);
}

bool MapWidget::containsMapPixel(const QPoint &pixelPos) const
{
    return m_hasMapInfo && mapTargetRect().contains(pixelPos);
}

void MapWidget::setWaypoints(const QMap<QString, QPointF> &waypoints)
{
    m_waypoints = waypoints;
    update();
}

void MapWidget::setInitialPoseSelection(bool enabled)
{
    m_selectingInitialPose = enabled;
    m_draggingInitialPose = false;
    m_mapPressed = false;
    m_dragging = false;
    if (enabled)
        setCursor(Qt::CrossCursor);
    else
        unsetCursor();
    update();
}

void MapWidget::resizeEvent(QResizeEvent *event)
{
    m_draggingInitialPose = false;
    QWidget::resizeEvent(event);
}

void MapWidget::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event)
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    if (!m_mapImage.isNull())
    {
        // 计算缩放后尺寸和绘制位置（居中 + offset）
        const QRect targetRect = mapTargetRect();
        const QSize scaledSize = targetRect.size();
        const int x = targetRect.x();
        const int y = targetRect.y();

        // 绘制地图图像
        painter.drawImage(targetRect, m_mapImage);

        // ====== 物理网格 + 坐标标注（仅当有地图元信息时） ======
        if (m_hasMapInfo && m_resolution > 0 && m_scale > 0.05)
        {
            const double gridSpacing = 0.5; // 米

            // 地图坐标 → widget 像素
            auto mapToPixel = [&](double mapX, double mapY) -> QPointF {
                double imgX = (mapX - m_originX) / m_resolution;
                double imgY = (m_originY + m_mapImage.height() * m_resolution - mapY) / m_resolution;
                double px = x + imgX * m_scale;
                double py = y + imgY * m_scale;
                return QPointF(px, py);
            };

            // 获取可视区域的地图坐标范围
            double minX = m_originX;
            double maxX = m_originX + m_mapImage.width() * m_resolution;
            double minY = m_originY;
            double maxY = m_originY + m_mapImage.height() * m_resolution;

            double startX = std::floor(minX / gridSpacing) * gridSpacing;
            double startY = std::floor(minY / gridSpacing) * gridSpacing;

            // 绘制网格
            QPen gridPen(QColor(140, 180, 180, 130)); // 中灰 + 半透明
            gridPen.setWidthF(std::max(0.5, 1.0 / m_scale));
            painter.setPen(gridPen);

            for (double gx = startX; gx <= maxX; gx += gridSpacing)
            {
                QPointF p1 = mapToPixel(gx, minY);
                QPointF p2 = mapToPixel(gx, maxY);
                if (p1.toPoint().y() >= y && p2.toPoint().y() <= y + scaledSize.height())
                    painter.drawLine(p1.toPoint(), p2.toPoint());
            }
            for (double gy = startY; gy <= maxY; gy += gridSpacing)
            {
                QPointF p1 = mapToPixel(minX, gy);
                QPointF p2 = mapToPixel(maxX, gy);
                if (p1.toPoint().x() >= x && p2.toPoint().x() <= x + scaledSize.width())
                    painter.drawLine(p1.toPoint(), p2.toPoint());
            }

            // 四个角的地图坐标（物理坐标）
            double left   = m_originX;
            double right  = m_originX + m_mapImage.width() * m_resolution;
            double bottom = m_originY;
            double top    = m_originY + m_mapImage.height() * m_resolution;
            QList<QPointF> corners = {QPointF(left, top), QPointF(right, top), QPointF(left, bottom), QPointF(right, bottom)};
            QStringList labels;
            for (const auto& pt : corners)
            {
                labels << QString::asprintf("(%.2f, %.2f)", pt.x(), pt.y());
            }
            // 绘制到图像外围
            painter.drawText(x + 5, y - 5, labels[0]); // 左上
            painter.drawText(x + scaledSize.width() - 100, y - 5, labels[1]); // 右上
            painter.drawText(x + 5, y + scaledSize.height() + 15, labels[2]); // 左下
            painter.drawText(x + scaledSize.width() - 100, y + scaledSize.height() + 15, labels[3]); // 右下

            // 绘制原点 (0,0)，如果在可视范围内
            QPointF originPoint = mapToPixel(0, 0);
            if(originPoint.x() >= x && originPoint.x() <= x + scaledSize.width() &&
                originPoint.y() >= y && originPoint.y() <= y + scaledSize.height())
            {
                // 原点大小
                double circleRadiusPx = (0.2 / 2.0) / m_resolution * m_scale;   // 固定物理长度0.2m
                // double circleRadiusPx = 3 / m_scale;                         // 跟随地图缩放 地图越小原点越大 地图越大原点越小（便于找原点）
                // double circleRadiusPx = 3;

                painter.setPen(Qt::NoPen);
                painter.setBrush(Qt::yellow);
                painter.drawEllipse(originPoint, circleRadiusPx, circleRadiusPx); // 根据缩放调整点的大小
            }

            // 缩放提示
            painter.setPen(Qt::black);
            painter.setFont(QFont("Arial", 10));
            painter.drawText(width() - 100, 20, QString("缩放: %1%").arg(static_cast<int>(m_scale * 100)));
            painter.drawText(width() - 100, 35, QString("网格大小: 0.5m"));
        }
        // 全局路径使用地图米坐标，与地图共享缩放、平移和Y轴转换。
        // White outline keeps the blue line visible on black occupied cells.
        if (m_hasMapInfo && m_resolution > 0 && m_globalPath.size() >= 2)
        {
            QPainterPath path;
            for (int i = 0; i < m_globalPath.size(); ++i)
            {
                const QPointF point = m_globalPath[i];
                const QPointF pixel(x + (point.x() - m_originX) / m_resolution * m_scale,
                    y + (m_mapImage.height() - (point.y() - m_originY) / m_resolution) * m_scale);
                if (i == 0) path.moveTo(pixel);
                else path.lineTo(pixel);
            }
            painter.save();
            painter.setClipRect(targetRect);
            painter.setBrush(Qt::NoBrush);
            painter.setPen(QPen(Qt::white, 6.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(path);
            painter.setPen(QPen(QColor(0, 112, 230), 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(path);
            painter.restore();
        }

        if (m_hasMapInfo && m_resolution > 0 && !m_waypoints.isEmpty())
        {
            painter.save();
            painter.setClipRect(targetRect);
            QFont labelFont = painter.font();
            labelFont.setBold(true);
            painter.setFont(labelFont);
            for (auto it = m_waypoints.cbegin(); it != m_waypoints.cend(); ++it)
            {
                const QPointF point = it.value();
                const QPointF pixel(x + (point.x() - m_originX) / m_resolution * m_scale,
                    y + (m_mapImage.height() - (point.y() - m_originY) / m_resolution) * m_scale);
                painter.setPen(QPen(Qt::white, 1.5));
                painter.setBrush(QColor(0, 117, 103));
                painter.drawEllipse(pixel, 22, 14);
                const QString label = it.key() == "A" ? "厨房"
                    : it.key() == "B" ? "客厅"
                    : it.key() == "C" ? "卧室" : it.key();
                painter.drawText(QRectF(pixel - QPointF(22, 14), QSizeF(44, 28)),
                                 Qt::AlignCenter, label);
            }
            painter.restore();
        }

        // ====== 小车位置与方向绘制 ======
        if (m_hasRobotPose && m_hasMapInfo && m_resolution > 0) {
            // 地图坐标 → widget 像素（复用你原有的逻辑）
            auto mapToPixel = [&](double mapX, double mapY) -> QPointF {
                double imgX = (mapX - m_originX) / m_resolution;
                double imgY = (m_originY + m_mapImage.height() * m_resolution - mapY) / m_resolution;
                double px = x + imgX * m_scale;
                double py = y + imgY * m_scale;
                return QPointF(px, py);
            };

            QPointF center = mapToPixel(m_robotPos.x(), m_robotPos.y());

            // 物理尺寸（米）
            const double arrowLenM = 0.2;   // 箭头总长
            const double arrowWidthM = 0.1; // 箭头尾部宽度

            // 转换为像素尺寸
            double lenPx = arrowLenM / m_resolution * m_scale;
            double widthPx = arrowWidthM / m_resolution * m_scale;

            // 定义箭头局部坐标（尖端在前，尾部在后）
            QVector<QPointF> localPoints;
            localPoints << QPointF( lenPx, 0 )          // 尖端
                        << QPointF( 0,  widthPx / 2 )   // 左尾
                        << QPointF(-lenPx * 0.3, 0 )     // 尾尖（可选，让箭头更美观）
                        << QPointF( 0, -widthPx / 2 );  // 右尾

            // 构造变换：平移到中心 + 旋转朝向
            QTransform trans;
            trans.translate(center.x(), center.y());
            trans.rotateRadians(-m_robotYaw); // 注意：必须是弧度！

            // 应用变换
            QVector<QPointF> worldPoints = trans.map(localPoints);

            // 绘制
            painter.setPen(QPen(Qt::red, 1));
            painter.setBrush(Qt::red);
            painter.drawPolygon(worldPoints);
        }

        if (m_draggingInitialPose && m_initialPoseStart != m_initialPoseEnd)
        {
            const QLineF arrow(m_initialPoseStart, m_initialPoseEnd);
            const QPointF direction = (arrow.p2() - arrow.p1()) / arrow.length();
            const QPointF perpendicular(-direction.y(), direction.x());
            const qreal headLength = qMin(12.0, arrow.length());
            const QPointF headBase = arrow.p2() - direction * headLength;
            const QPointF headSide = perpendicular * (headLength / 2.0);
            const QColor color(0, 150, 75);
            painter.setPen(QPen(color, 3.0, Qt::SolidLine, Qt::RoundCap));
            painter.drawLine(arrow.p1(), headBase);
            painter.setPen(Qt::NoPen);
            painter.setBrush(color);
            painter.drawPolygon(QPolygonF{QVector<QPointF>{arrow.p2(), headBase + headSide, headBase - headSide}});
        }
    }
    else
    {
        painter.fillRect(rect(), QColor(240, 240, 240));
        painter.setPen(QColor(150, 150, 150));
        painter.setFont(QFont("Arial", 12));
        painter.drawText(rect(), Qt::AlignCenter, "等待地图数据...");
    }
}

void MapWidget::wheelEvent(QWheelEvent *event)
{
    if (m_mapImage.isNull()) return;
    if (m_draggingInitialPose)
    {
        event->accept();
        return;
    }

    QPoint numPixels = event->pixelDelta();
    QPoint numDegrees = event->angleDelta() / 8;
    qreal delta = 0;

    if (!numPixels.isNull())
    {
        delta = numPixels.y() > 0 ? 1.1 : 0.9;
    } else if (!numDegrees.isNull())
    {
        delta = numDegrees.y() > 0 ? 1.1 : 0.9;
    }

    if (delta != 0)
    {
        qreal newScale = m_scale * delta;
        newScale = qBound(m_minScale, newScale, m_maxScale);

        // 以鼠标位置为中心缩放
        QPoint mousePos = event->position().toPoint();
        QSize oldSize(static_cast<int>(m_mapImage.width() * m_scale),
                      static_cast<int>(m_mapImage.height() * m_scale));
        QSize newSize(static_cast<int>(m_mapImage.width() * newScale),
                      static_cast<int>(m_mapImage.height() * newScale));

        int oldX = m_offset.x() + (width() - oldSize.width()) / 2;
        int oldY = m_offset.y() + (height() - oldSize.height()) / 2;
        int newX = mousePos.x() - (mousePos.x() - oldX) * (newSize.width() / static_cast<qreal>(oldSize.width()));
        int newY = mousePos.y() - (mousePos.y() - oldY) * (newSize.height() / static_cast<qreal>(oldSize.height()));

        m_offset = QPoint(newX - (width() - newSize.width()) / 2,
                          newY - (height() - newSize.height()) / 2);
        m_scale = newScale;
        update();
    }
    event->accept();
}

void MapWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton && m_selectingInitialPose)
    {
        m_draggingInitialPose = m_hasMapInfo && mapTargetRect().contains(event->pos());
        m_initialPoseStart = m_initialPoseEnd = event->pos();
        update();
        return;
    }
    if (event->button() == Qt::LeftButton && !m_mapImage.isNull())
    {
        m_mapPressed = true;
        m_dragging = false; // 先设为 false
        m_lastMousePos = event->pos();
        setCursor(Qt::OpenHandCursor); // 暂时保持 open hand
    }
    else if (event->button() == Qt::RightButton)
    {
        resetView();
    }
}

void MapWidget::mouseMoveEvent(QMouseEvent *event)
{
    if (m_selectingInitialPose)
    {
        if (m_draggingInitialPose && (event->buttons() & Qt::LeftButton))
        {
            m_initialPoseEnd = event->pos();
            update();
        }
        return;
    }
    if (m_mapPressed && (event->buttons() & Qt::LeftButton))
    {
        QPoint delta = event->pos() - m_lastMousePos;

        // 只有当移动超过阈值，才开始拖动
        if (!m_dragging && (qAbs(delta.x()) > CLICK_THRESHOLD || qAbs(delta.y()) > CLICK_THRESHOLD))
        {
            m_dragging = true;
            setCursor(Qt::ClosedHandCursor);
        }
        if (m_dragging)
        {
            m_offset += delta;
            m_lastMousePos = event->pos();
            update();
        }
    }
}

void MapWidget::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton)
    {
        if (m_selectingInitialPose)
        {
            if (!m_draggingInitialPose)
                return;

            m_draggingInitialPose = false;
            update();
            const QPoint drag = event->pos() - m_initialPoseStart;
            if (qAbs(drag.x()) <= CLICK_THRESHOLD && qAbs(drag.y()) <= CLICK_THRESHOLD)
                return;

            const QPointF start = pixelToMap(m_initialPoseStart);
            const QPointF direction = pixelToMap(event->pos()) - start;
            emit initialPoseSelected(start, std::atan2(direction.y(), direction.x()));
            return;
        }
        if (!m_mapPressed)
            return;
        m_mapPressed = false;
        if (m_dragging)
        {
            m_dragging = false;
            setCursor(Qt::OpenHandCursor);
        }
        else
        {
            // 是一次有效点击（未拖动）
            emit mapClicked(event->pos());
        }
    }
}
