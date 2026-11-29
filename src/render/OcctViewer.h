#pragma once

// 3D view for the part model and the toolpath, rendered with OpenCASCADE.
//
// Architecture
// ------------
// OCCT owns this widget's window: it creates its own OpenGL context through
// OpenGl_GraphicDriver and paints directly into the native window handle.
//
// This is deliberately NOT a QOpenGLWidget. QOpenGLWidget renders into an
// offscreen framebuffer that Qt then blits to the screen, which would overwrite
// everything OCCT drew. A plain QWidget with WA_PaintOnScreen + WA_NativeWindow
// gives OCCT an untouched window to draw into.
//
// Interaction
//   left drag    : rotate
//   middle drag  : pan
//   wheel        : zoom
//   double click : fit all
//
// Only compiled when OpenCASCADE is available.

#include <QWidget>

#include <memory>
#include <vector>

namespace cam {

class OcctViewer : public QWidget
{
    Q_OBJECT

public:
    explicit OcctViewer(QWidget* parent = nullptr);
    ~OcctViewer() override;

    // True once the OCCT viewer is bound to a valid window.
    bool isReady() const;

    // Loads a STEP file and displays its solids. Returns an error string, or an
    // empty string on success.
    QString loadStep(const QString& filePath);

    // One straight toolpath move.
    struct PathSegment
    {
        double x1, y1, z1;
        double x2, y2, z2;
        bool   rapid;
    };

    // Displays a toolpath as 3D lines: cuts solid cyan, rapids dashed grey.
    void setToolpath(const std::vector<PathSegment>& segments);

    // Show or hide the G00 traverses. Hidden by default, because a traverse
    // between two contours looks like the tool cutting across the part.
    void setRapidsVisible(bool visible);
    bool rapidsVisible() const { return m_showRapids; }

    void clearAll();
    void fitAll();

    // Standard views.
    void viewTop();
    void viewFront();
    void viewRight();
    void viewIsometric();

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;

private:
    // Creates the OCCT viewer/view and binds them to this window. Idempotent.
    void ensureInitialized();
    void redraw();

    struct Impl;
    std::unique_ptr<Impl> m_impl;

    bool m_showRapids = false;
};

} // namespace cam