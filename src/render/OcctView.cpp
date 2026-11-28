#include "render/OcctView.h"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

namespace cam {

ContourPreview::ContourPreview(QWidget* parent)
    : QWidget(parent)
{
    setMinimumSize(420, 320);
    setMouseTracking(true);
    setFocusPolicy(Qt::WheelFocus);
    setAutoFillBackground(true);

    QPalette pal = palette();
    pal.setColor(QPalette::Window, QColor(28, 30, 34));
    setPalette(pal);
}

void ContourPreview::setContour(const Contour& contour)
{
    m_contour.clear();
    m_contour.reserve(static_cast<int>(contour.size()));
    for (const Point2& p : contour)
        m_contour.append(QPointF(p.x, p.y));

    computeBounds();
    fitToData();
    update();
}

void ContourPreview::setToolpath(const Toolpath& path)
{
    m_path.clear();
    m_path.reserve(static_cast<int>(path.size()));

    // Collapse consecutive duplicate XY positions so the preview does not show
    // the vertical plunge/retract moves as stacked points.
    QPointF last(std::nan(""), std::nan(""));
    for (const Point3& p : path)
    {
        const QPointF q(p.x, p.y);
        if (!std::isnan(last.x()) &&
            std::fabs(q.x() - last.x()) < 1e-9 &&
            std::fabs(q.y() - last.y()) < 1e-9)
            continue;
        m_path.append(q);
        last = q;
    }

    computeBounds();
    fitToData();
    update();
}

void ContourPreview::clearData()
{
    m_contour.clear();
    m_path.clear();
    m_hasData = false;
    update();
}

void ContourPreview::computeBounds()
{
    m_hasData = false;

    auto extend = [this](const QVector<QPointF>& pts)
    {
        for (const QPointF& p : pts)
        {
            if (!m_hasData)
            {
                m_minX = m_maxX = p.x();
                m_minY = m_maxY = p.y();
                m_hasData = true;
            }
            else
            {
                m_minX = std::min(m_minX, p.x());
                m_maxX = std::max(m_maxX, p.x());
                m_minY = std::min(m_minY, p.y());
                m_maxY = std::max(m_maxY, p.y());
            }
        }
    };

    extend(m_contour);
    extend(m_path);

    if (m_hasData && (m_maxX - m_minX) < 1e-9 && (m_maxY - m_minY) < 1e-9)
    {
        m_minX -= 10.0; m_maxX += 10.0;
        m_minY -= 10.0; m_maxY += 10.0;
    }
}

void ContourPreview::fitToData()
{
    if (!m_hasData || width() <= 0 || height() <= 0)
        return;

    const double w = std::max(m_maxX - m_minX, 1e-6);
    const double h = std::max(m_maxY - m_minY, 1e-6);

    const double margin = 40.0;
    const double sx = (width()  - margin) / w;
    const double sy = (height() - margin) / h;

    m_scale  = std::min(sx, sy);
    m_origin = QPointF((m_minX + m_maxX) * 0.5, (m_minY + m_maxY) * 0.5);
}

QPointF ContourPreview::toScreen(const QPointF& world) const
{
    // Y is flipped: world Y up, screen Y down.
    const double cx = width()  * 0.5;
    const double cy = height() * 0.5;
    return QPointF(cx + (world.x() - m_origin.x()) * m_scale,
                   cy - (world.y() - m_origin.y()) * m_scale);
}

QPointF ContourPreview::toWorld(const QPointF& screen) const
{
    const double cx = width()  * 0.5;
    const double cy = height() * 0.5;
    return QPointF(m_origin.x() + (screen.x() - cx) / m_scale,
                   m_origin.y() - (screen.y() - cy) / m_scale);
}

void ContourPreview::paintEvent(QPaintEvent* /*event*/)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), QColor(28, 30, 34));

    // ---- grid every 10 mm ----
    if (m_hasData)
    {
        const double stepWorld = 10.0;
        const double left  = toWorld(QPointF(0, 0)).x();
        const double right = toWorld(QPointF(width(), 0)).x();
        const double top   = toWorld(QPointF(0, 0)).y();
        const double bot   = toWorld(QPointF(0, height())).y();

        p.setPen(QPen(QColor(48, 52, 58), 1.0));
        for (double x = std::floor(left / stepWorld) * stepWorld; x <= right; x += stepWorld)
        {
            const QPointF a = toScreen(QPointF(x, 0));
            p.drawLine(QPointF(a.x(), 0), QPointF(a.x(), height()));
        }
        for (double y = std::floor(bot / stepWorld) * stepWorld; y <= top; y += stepWorld)
        {
            const QPointF a = toScreen(QPointF(0, y));
            p.drawLine(QPointF(0, a.y()), QPointF(width(), a.y()));
        }

        // ---- axes at world origin ----
        p.setPen(QPen(QColor(80, 86, 96), 1.4));
        const QPointF o = toScreen(QPointF(0, 0));
        p.drawLine(QPointF(0, o.y()), QPointF(width(), o.y()));
        p.drawLine(QPointF(o.x(), 0), QPointF(o.x(), height()));
    }

    // ---- part contour ----
    if (m_contour.size() >= 2)
    {
        QPainterPath path;
        path.moveTo(toScreen(m_contour.front()));
        for (int i = 1; i < m_contour.size(); ++i)
            path.lineTo(toScreen(m_contour[i]));
        path.closeSubpath();

        // filled area hint
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(120, 128, 140, 40));
        p.drawPath(path);

        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QColor(190, 196, 206), 2.0));
        p.drawPath(path);
    }

    // ---- tool centre path ----
    if (m_path.size() >= 2)
    {
        QPainterPath tp;
        tp.moveTo(toScreen(m_path.front()));
        for (int i = 1; i < m_path.size(); ++i)
            tp.lineTo(toScreen(m_path[i]));

        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(QColor(64, 196, 232), 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPath(tp);

        // start marker
        const QPointF s = toScreen(m_path.front());
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(120, 240, 140));
        p.drawEllipse(s, 4.5, 4.5);
    }

    // ---- overlay text ----
    p.setPen(QColor(150, 156, 166));
    QFont f = font();
    f.setPointSize(9);
    p.setFont(f);
    p.drawText(rect().adjusted(10, 8, -10, -10), Qt::AlignLeft | Qt::AlignTop,
               m_hasData ? QStringLiteral("轮廓 %1 点   刀路 %2 点   滚轮缩放 / 左键拖动平移")
                               .arg(m_contour.size()).arg(m_path.size())
                         : QStringLiteral("暂无数据"));
}

void ContourPreview::wheelEvent(QWheelEvent* event)
{
    const int delta = event->angleDelta().y();
    if (delta == 0)
        return;

    // Zoom around the cursor position.
    const QPointF mousePos = event->position();
    const QPointF before   = toWorld(mousePos);

    m_scale *= (delta > 0) ? 1.15 : 1.0 / 1.15;
    m_scale = std::clamp(m_scale, 0.05, 500.0);

    const QPointF after = toWorld(mousePos);
    m_origin += before - after;

    update();
    event->accept();
}

void ContourPreview::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_panning   = true;
        m_lastMouse = event->pos();
        setCursor(Qt::ClosedHandCursor);
    }
}

void ContourPreview::mouseMoveEvent(QMouseEvent* event)
{
    if (m_panning)
    {
        const QPoint delta = event->pos() - m_lastMouse;
        m_lastMouse = event->pos();

        m_origin.setX(m_origin.x() - delta.x() / m_scale);
        m_origin.setY(m_origin.y() + delta.y() / m_scale);

        update();
    }
}

void ContourPreview::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton)
    {
        m_panning = false;
        unsetCursor();
    }
}

} // namespace cam