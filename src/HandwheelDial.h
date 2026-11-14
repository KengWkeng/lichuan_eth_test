#ifndef LC402_HANDWHEEL_DIAL_H
#define LC402_HANDWHEEL_DIAL_H

#include <QWidget>

class QMouseEvent;
class QPaintEvent;
class QResizeEvent;
class QTouchEvent;

/* 触摸屏虚拟手轮圆盘：按相对圆心的切向角度累计圈数。
   顺时针为正。跨越 ±π 时按最短弧展开，避免从 +π 跳到 -π 时出现一整圈增量。
   Qt 通常把触摸映射成鼠标事件，这里同时处理原生触摸和鼠标，并用标志避免重复计数。 */
class HandwheelDial : public QWidget {
    Q_OBJECT
public:
    explicit HandwheelDial(QWidget *parent = nullptr);

    void resetTracking();

    int heightForWidth(int width) const override;
    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

signals:
    /* 本段手势产生的圈数（可为小数、可为负）。调用方再乘以一圈脉冲和倍率。 */
    void turnsMoved(double turns);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;
    bool event(QEvent *event) override;

private:
    bool pointToAngle(const QPointF &pos, double *angle) const;
    void beginAt(const QPointF &pos);
    void moveAt(const QPointF &pos);
    void endDrag();
    bool handleTouch(QTouchEvent *touch);

    bool m_dragging = false;
    bool m_touchActive = false;
    bool m_haveAngle = false;
    double m_lastAngle = 0.0;
};

#endif
