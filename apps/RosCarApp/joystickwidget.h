// joystickwidget.h
#ifndef JOYSTICKWIDGET_H
#define JOYSTICKWIDGET_H

#include <QWidget>
#include <QPainter>
#include <QMouseEvent>
#include <QKeyEvent>
#include <QPoint>

class JoystickWidget : public QWidget
{
    Q_OBJECT

public:
    explicit JoystickWidget(QWidget *parent = nullptr);
    // 复位显示
    void reset();
    // 指示器速度限制
    void setMaxLinearVelocity(float maxVel) { m_maxLinearVelocity = maxVel; }
    void setMaxReverseVelocity(float maxVel) { m_maxReverseVelocity = maxVel; }
    void setMaxAngularVelocity(float maxVel) { m_maxAngularVelocity = maxVel; }
    float getMaxLinearVelocity() const { return m_maxLinearVelocity; }
    float getMaxAngularVelocity() const { return m_maxAngularVelocity; }

signals:
    void valueChanged(float linear, float angular);

protected:
    void paintEvent(QPaintEvent *event) override;       // 指示器绘制
    void mousePressEvent(QMouseEvent *event) override;  // 鼠标事件
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void keyPressEvent(QKeyEvent *event) override;      // 键盘事件
    void keyReleaseEvent(QKeyEvent *event) override;
    void focusInEvent(QFocusEvent *event) override;
    void focusOutEvent(QFocusEvent *event) override;

private:
    QPoint m_center;
    QPoint m_joystickPos;
    bool m_pressed;
    float m_linear;
    float m_angular;
    float m_maxLinearVelocity = 0.10f;
    float m_maxReverseVelocity = 0.05f;
    float m_maxAngularVelocity = 0.50f;
    bool m_upPressed = false;
    bool m_downPressed = false;
    bool m_leftPressed = false;
    bool m_rightPressed = false;
    bool m_keyboardControl = false;
};

#endif // JOYSTICKWIDGET_H
