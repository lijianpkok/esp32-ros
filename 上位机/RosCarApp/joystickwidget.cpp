// joystickwidget.cpp
#include "joystickwidget.h"
#include <QPainter>
#include <QMouseEvent>
#include <QKeyEvent>
#include <cmath>

JoystickWidget::JoystickWidget(QWidget *parent)
    : QWidget(parent),
    m_pressed(false),
    m_linear(0.0), m_angular(0.0)
{
    setFixedSize(200, 200);
    setFocusPolicy(Qt::StrongFocus); // 允许接收键盘事件
    reset();                         // 复位指示器显示
}

void JoystickWidget::reset()
{
    m_center = QPoint(width() / 2, height() / 2);
    m_joystickPos = m_center;
    m_linear = 0.0;
    m_angular = 0.0;
    update();
    emit valueChanged(m_linear, m_angular);
}

void JoystickWidget::paintEvent(QPaintEvent *)
{
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    // 绘制外圆圈
    painter.setPen(QPen(QColor(100, 100, 100), 2));
    painter.setBrush(QBrush(QColor(200, 200, 200, 150)));
    painter.drawEllipse(width() / 2 - 90, height() / 2 - 90, 180, 180);

    // 绘制十字线
    painter.setPen(QPen(QColor(150, 150, 150), 1));
    painter.drawLine(width() / 2, 10, width() / 2, height() - 10);
    painter.drawLine(10, height() / 2, width() - 10, height() / 2);

    // 绘制摇杆
    painter.setPen(QPen(QColor(70, 130, 180), 2));
    painter.setBrush(QBrush(QColor(100, 149, 237, 200)));
    painter.drawEllipse(m_joystickPos.x() - 15, m_joystickPos.y() - 15, 30, 30);

    // 如果当前是键盘控制模式，显示键盘控制提示
    if (m_keyboardControl)
    {
        painter.setPen(QPen(QColor(255, 0, 0), 2));
        painter.setFont(QFont("Arial", 10));
        painter.drawText(rect(), Qt::AlignCenter, "键盘控制");
    }
}

void JoystickWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_keyboardControl = false; // 鼠标控制时取消键盘控制
        m_pressed = true;
        m_joystickPos = event->pos();
        update();
        // 计算相对于中心的偏移量
        float dx = (m_joystickPos.x() - width() / 2);
        float dy = (height() / 2 - m_joystickPos.y());

        // 计算距离中心的距离
        float distance = sqrt(dx * dx + dy * dy);
        float maxDistance = width() / 2 - 20; // 减去摇杆半径

        // 如果距离超过最大距离，限制在圆形区域内
        if (distance > maxDistance)
        {
            dx = dx * maxDistance / distance;
            dy = dy * maxDistance / distance;
            m_joystickPos = QPoint(width() / 2 + dx, height() / 2 - dy);
        }

        // 归一化到[-1, 1]范围
        float normalizedDx = dx / maxDistance;
        float normalizedDy = dy / maxDistance;

        // 修正角速度方向：往左角速度为正，往右角速度为负
        m_linear = normalizedDy;
        m_angular = -normalizedDx;  // 反转角速度方向

        // 应用最大速度倍数
        m_linear *= m_linear < 0 ? m_maxReverseVelocity : m_maxLinearVelocity;
        m_angular *= m_maxAngularVelocity;

        update(); // 更新显示位置
        emit valueChanged(m_linear, m_angular);
    }
}

void JoystickWidget::mouseMoveEvent(QMouseEvent *event)
{
    if (m_pressed)
    {
        m_keyboardControl = false; // 鼠标控制时取消键盘控制
        // 计算相对于中心的偏移量
        float dx = (event->x() - width() / 2);
        float dy = (height() / 2 - event->y());

        // 计算距离中心的距离
        float distance = sqrt(dx * dx + dy * dy);
        float maxDistance = width() / 2 - 20; // 减去摇杆半径

        // 如果距离超过最大距离，限制在圆形区域内
        if (distance > maxDistance)
        {
            dx = dx * maxDistance / distance;
            dy = dy * maxDistance / distance;
        }

        // 更新摇杆位置
        m_joystickPos = QPoint(width() / 2 + dx, height() / 2 - dy);

        // 归一化到[-1, 1]范围
        float normalizedDx = dx / maxDistance;
        float normalizedDy = dy / maxDistance;

        // 修正角速度方向：往左角速度为正，往右角速度为负（符合ROS规范）
        m_linear = normalizedDy;
        m_angular = -normalizedDx;  // 反转角速度方向

        // 应用最大速度倍数
        m_linear = m_linear * (m_linear < 0 ? m_maxReverseVelocity : m_maxLinearVelocity);
        m_angular = m_angular * m_maxAngularVelocity;

        update();
        emit valueChanged(m_linear, m_angular);
    }
}

void JoystickWidget::mouseReleaseEvent(QMouseEvent *event)
{
    Q_UNUSED(event);
    if (m_pressed)
    {
        m_pressed = false;
        if (!m_keyboardControl)
        {
            reset();
        }
    }
}

void JoystickWidget::keyPressEvent(QKeyEvent *event)
{
    if (event->key() == Qt::Key_Up)
    {
        m_upPressed = true;
    }
    else if (event->key() == Qt::Key_Down)
    {
        m_downPressed = true;
    }
    else if (event->key() == Qt::Key_Left)
    {
        m_leftPressed = true;
    }
    else if (event->key() == Qt::Key_Right)
    {
        m_rightPressed = true;
    }

    m_keyboardControl = true;   // 启用键盘控制模式
    update();                   // 更新显示

    // 计算合成速度 这样可以前进和左右一起按
    float linear = 0.0f;
    float angular = 0.0f;

    if (m_upPressed) linear += 1.0f;
    if (m_downPressed) linear -= 1.0f;
    if (m_leftPressed) angular += 1.0f;     // 左转为正
    if (m_rightPressed) angular -= 1.0f;    // 右转为负

    // 应用最大速度倍数（直接使用最大限制的速度进行控制）
    m_linear = linear * (linear < 0 ? m_maxReverseVelocity : m_maxLinearVelocity);
    m_angular = angular * m_maxAngularVelocity;

    // 更新摇杆显示位置（映射到圆形区域内）
    float maxDistance = width() / 2 - 20;
    float dx = -angular; // 角速度对应X方向
    float dy = linear;   // 线速度对应Y方向

    // 计算合成向量的长度
    float length = sqrt(dx * dx + dy * dy);
    if (length > 1.0f)
    {
        dx = dx / length;
        dy = dy / length;
    }

    // 映射到实际像素位置
    m_joystickPos = QPoint(width() / 2 + dx * maxDistance,
                           height() / 2 - dy * maxDistance);

    update();
    emit valueChanged(m_linear, m_angular);
}

void JoystickWidget::keyReleaseEvent(QKeyEvent *event)
{
    if (event->key() == Qt::Key_Up)
    {
        m_upPressed = false;
    }
    else if (event->key() == Qt::Key_Down)
    {
        m_downPressed = false;
    }
    else if (event->key() == Qt::Key_Left)
    {
        m_leftPressed = false;
    }
    else if (event->key() == Qt::Key_Right)
    {
        m_rightPressed = false;
    }

    // 检查是否所有按键都释放了
    if (!m_upPressed && !m_downPressed && !m_leftPressed && !m_rightPressed)
    {
        m_keyboardControl = false;
        reset(); // 所有按键释放后重置
    }
    else
    {
        // 如果还有按键按下，重新计算速度
        float linear = 0.0f;
        float angular = 0.0f;

        if (m_upPressed) linear += 1.0f;
        if (m_downPressed) linear -= 1.0f;
        if (m_leftPressed) angular += 1.0f;
        if (m_rightPressed) angular -= 1.0f;

        // 应用最大速度倍数
        m_linear = linear * (linear < 0 ? m_maxReverseVelocity : m_maxLinearVelocity);
        m_angular = angular * m_maxAngularVelocity;

        // 更新摇杆显示位置
        float maxDistance = width() / 2 - 20;
        float dx = -angular; // 角速度对应X方向
        float dy = linear;   // 线速度对应Y方向

        // 计算合成向量的长度
        float length = sqrt(dx * dx + dy * dy);
        if (length > 1.0f)
        {
            dx = dx / length;
            dy = dy / length;
        }

        // 映射到实际像素位置
        m_joystickPos = QPoint(width() / 2 + dx * maxDistance,
                               height() / 2 - dy * maxDistance);

        update();
        emit valueChanged(m_linear, m_angular);
    }
}

void JoystickWidget::focusInEvent(QFocusEvent *event)
{
    Q_UNUSED(event);
    update(); // 获得焦点时更新显示
}

void JoystickWidget::focusOutEvent(QFocusEvent *event)
{
    Q_UNUSED(event);
    // 失去焦点时重置键盘状态
    if (m_keyboardControl)
    {
        m_upPressed = false;
        m_downPressed = false;
        m_leftPressed = false;
        m_rightPressed = false;
        m_keyboardControl = false;
        reset();
    }
}
