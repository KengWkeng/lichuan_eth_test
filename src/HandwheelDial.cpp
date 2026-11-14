#include "HandwheelDial.h"

#include <QEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QTouchEvent>
#include <QtMath>
#include <QtGlobal>

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

HandwheelDial::HandwheelDial(QWidget *parent) : QWidget(parent)
{
    setAttribute(Qt::WA_AcceptTouchEvents, true);
    QSizePolicy policy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    policy.setHeightForWidth(true);
    setSizePolicy(policy);
    setMinimumSize(200, 200);
    setMaximumHeight(340);
    setFocusPolicy(Qt::NoFocus);
}

void HandwheelDial::resetTracking()
{
    m_dragging = false;
    m_touchActive = false;
    m_haveAngle = false;
}

int HandwheelDial::heightForWidth(int width) const
{
    return width;
}

QSize HandwheelDial::sizeHint() const
{
    return QSize(280, 280);
}

QSize HandwheelDial::minimumSizeHint() const
{
    return QSize(200, 200);
}

bool HandwheelDial::pointToAngle(const QPointF &pos, double *angle) const
{
    const QPointF c = QPointF(width() / 2.0, height() / 2.0);
    const double dx = pos.x() - c.x();
    const double dy = pos.y() - c.y();
    const double r = std::hypot(dx, dy);
    const double maxR = qMin(width(), height()) / 2.0;
    if (r < 8.0 || r > maxR + 8.0) {
        return false;
    }
    /* 屏幕 y 向下。atan2(-dy, dx) 为数学角（逆时针为正）；手轮以顺时针为正，取反。 */
    if (angle) {
        *angle = -std::atan2(-dy, dx);
    }
    return true;
}

void HandwheelDial::beginAt(const QPointF &pos)
{
    double angle = 0.0;
    if (!pointToAngle(pos, &angle)) {
        return;
    }
    m_dragging = true;
    m_haveAngle = true;
    m_lastAngle = angle;
}

void HandwheelDial::moveAt(const QPointF &pos)
{
    double angle = 0.0;
    if (!m_dragging || !pointToAngle(pos, &angle)) {
        return;
    }
    if (!m_haveAngle) {
        m_lastAngle = angle;
        m_haveAngle = true;
        return;
    }
    double delta = angle - m_lastAngle;
    if (delta > M_PI) {
        delta -= 2.0 * M_PI;
    } else if (delta < -M_PI) {
        delta += 2.0 * M_PI;
    }
    m_lastAngle = angle;
    if (delta != 0.0) {
        emit turnsMoved(delta / (2.0 * M_PI));
    }
}

void HandwheelDial::endDrag()
{
    m_dragging = false;
    m_haveAngle = false;
}

bool HandwheelDial::handleTouch(QTouchEvent *touch)
{
    if (!touch) {
        return false;
    }
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    const auto points = touch->points();
#else
    const auto points = touch->touchPoints();
#endif
    if (points.isEmpty()) {
        if (touch->type() == QEvent::TouchEnd || touch->type() == QEvent::TouchCancel) {
            m_touchActive = false;
            endDrag();
            touch->accept();
            return true;
        }
        return false;
    }
    const auto &pt = points.first();
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
    const QPointF pos = pt.position();
#else
    const QPointF pos = pt.pos();
#endif
    if (touch->type() == QEvent::TouchBegin) {
        m_touchActive = true;
        beginAt(pos);
        touch->accept();
        return true;
    }
    if (touch->type() == QEvent::TouchUpdate && m_touchActive) {
        moveAt(pos);
        touch->accept();
        return true;
    }
    if (touch->type() == QEvent::TouchEnd || touch->type() == QEvent::TouchCancel) {
        if (m_touchActive) {
            moveAt(pos);
        }
        m_touchActive = false;
        endDrag();
        touch->accept();
        return true;
    }
    return false;
}

bool HandwheelDial::event(QEvent *event)
{
    if (event) {
        const QEvent::Type type = event->type();
        if (type == QEvent::TouchBegin || type == QEvent::TouchUpdate
            || type == QEvent::TouchEnd || type == QEvent::TouchCancel) {
            if (handleTouch(static_cast<QTouchEvent *>(event))) {
                return true;
            }
        }
    }
    return QWidget::event(event);
}

void HandwheelDial::mousePressEvent(QMouseEvent *event)
{
    if (m_touchActive || !event || event->button() != Qt::LeftButton) {
        return;
    }
    beginAt(event->pos());
    event->accept();
}

void HandwheelDial::mouseMoveEvent(QMouseEvent *event)
{
    if (m_touchActive || !event) {
        return;
    }
    if (m_dragging) {
        moveAt(event->pos());
        event->accept();
    }
}

void HandwheelDial::mouseReleaseEvent(QMouseEvent *event)
{
    if (m_touchActive || !event) {
        return;
    }
    if (event->button() == Qt::LeftButton) {
        endDrag();
        event->accept();
    }
}

void HandwheelDial::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
}

void HandwheelDial::paintEvent(QPaintEvent *event)
{
    Q_UNUSED(event);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);

    const QRectF box = QRectF(rect()).adjusted(6, 6, -6, -6);
    const qreal side = qMin(box.width(), box.height());
    const QRectF dial(box.center().x() - side / 2.0, box.center().y() - side / 2.0, side, side);
    const QPointF c = dial.center();
    const qreal r = side / 2.0;

    p.setPen(QPen(QColor(30, 30, 30), 3));
    p.setBrush(QColor(245, 245, 245));
    p.drawEllipse(dial);

    p.setPen(QPen(QColor(80, 80, 80), 1.5));
    const int ticks = 20;
    for (int i = 0; i < ticks; ++i) {
        const double a = (2.0 * M_PI * i) / ticks;
        const QPointF n(std::sin(a), -std::cos(a));
        const qreal inner = (i % 5 == 0) ? r * 0.72 : r * 0.82;
        p.setPen(QPen(QColor(i % 5 == 0 ? 20 : 90, i % 5 == 0 ? 20 : 90, i % 5 == 0 ? 20 : 90),
                      i % 5 == 0 ? 3.0 : 1.5));
        p.drawLine(c + n * inner, c + n * (r - 6.0));
    }

    /* 指针：静止朝上；拖动时对准触点（angle 为从 +x 起顺时针）。 */
    QPointF dir(0.0, -1.0);
    if (m_haveAngle) {
        dir = QPointF(std::cos(m_lastAngle), std::sin(m_lastAngle));
    }
    QPainterPath tip;
    const QPointF tipPt = c + dir * (r * 0.70);
    const QPointF sideA = c + QPointF(-dir.y(), dir.x()) * (r * 0.10);
    const QPointF sideB = c + QPointF(dir.y(), -dir.x()) * (r * 0.10);
    tip.moveTo(tipPt);
    tip.lineTo(sideA);
    tip.lineTo(sideB);
    tip.closeSubpath();
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(27, 79, 138));
    p.drawPath(tip);
    p.setBrush(QColor(27, 79, 138));
    p.drawEllipse(c, r * 0.12, r * 0.12);

    p.setPen(QColor(20, 20, 20));
    QFont font = p.font();
    font.setPixelSize(qMax(14, int(r * 0.12)));
    font.setBold(true);
    p.setFont(font);
    p.drawText(dial, Qt::AlignCenter, QStringLiteral("手轮"));
}
