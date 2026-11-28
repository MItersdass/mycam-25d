#pragma once

// 2D contour preview widget.
//
// Draws the part contour (grey), any holes (dashed), and the generated tool
// centre path (cyan) in the XY plane, with a grid and auto-fit.
//
// Naming note: the file is called OcctView.* for historical reasons (it will be
// replaced by the real OCCT 3D view in a later milestone), but the widget it
// currently provides is a plain QWidget that shows the toolpath in 2D.

#include <QWidget>
#include <QVector>
#include <QPointF>

#include "model/Tool.h"

namespace cam {

class ContourPreview : public QWidget
{
    Q_OBJECT

public:
    explicit ContourPreview(QWidget* parent = nullptr);

    // Part contour (implicitly closed, CCW).
    void setContour(const Contour& contour);

    // Holes inside the part (each implicitly closed, CCW).
    void setHoles(const std::vector<Contour>& holes);

    // Tool centre path (the XY points are drawn; Z is ignored for the preview).
    void setToolpath(const Toolpath& path);

    // Show or hide the holes.
    void setHolesVisible(bool visible);
    bool holesVisible() const { return m_holesVisible; }

    void clearData();

protected:
    void paintEvent(QPaintEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;

private:
    void fitToData();
    QPointF toScreen(const QPointF& world) const;
    QPointF toWorld(const QPointF& screen) const;
    void computeBounds();

    QVector<QPointF>              m_contour;   // part outline
    QVector<QVector<QPointF>>     m_holes;     // inner loops
    QVector<QPointF>              m_path;      // tool centre path

    bool m_holesVisible = true;

    // view transform
    double m_scale      = 2.0;    // pixels per millimetre
    QPointF m_origin{0.0, 0.0};   // world coordinate at widget centre

    // mouse panning
    bool   m_panning   = false;
    QPoint m_lastMouse;

    // data bounds
    double m_minX = 0.0, m_maxX = 100.0;
    double m_minY = 0.0, m_maxY = 100.0;
    bool   m_hasData = false;
};

} // namespace cam