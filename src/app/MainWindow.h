#pragma once

// Main window for the 2.5D contour milling milestone.
//
// Layout:
//   left   : parameter form (tool, cutting, contour)
//   centre : contour preview (shows the part outline and the tool centre path)
//   right  : generated G-code
//
// The window is deliberately self-contained: it owns the data model and calls
// ContourToolpath / GCodeWriter directly. STEP import and the 3D view come next.

#include <QMainWindow>

class QDoubleSpinBox;
class QSpinBox;
class QCheckBox;
class QPlainTextEdit;
class QLabel;

namespace cam {

class ContourPreview;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

private slots:
    void onGenerate();
    void onLoadContour();
    void onSaveGCode();
    void onResetToRectangle();

private:
    void buildUi();
    void buildMenu();
    void loadParametersIntoUi();
    void updateSummary();

    // --- parameter widgets ---
    QDoubleSpinBox* m_toolDiameter = nullptr;
    QSpinBox*       m_toolNumber   = nullptr;
    QDoubleSpinBox* m_feedRate     = nullptr;
    QDoubleSpinBox* m_plungeFeed   = nullptr;
    QSpinBox*       m_spindleSpeed = nullptr;
    QDoubleSpinBox* m_safeZ        = nullptr;
    QDoubleSpinBox* m_stockTopZ    = nullptr;
    QDoubleSpinBox* m_finalZ       = nullptr;
    QDoubleSpinBox* m_cutDepth     = nullptr;
    QDoubleSpinBox* m_allowance    = nullptr;
    QSpinBox*       m_programNo    = nullptr;
    QCheckBox*      m_climbMilling = nullptr;
    QCheckBox*      m_useG54       = nullptr;

    // --- output widgets ---
    ContourPreview* m_preview  = nullptr;
    QPlainTextEdit* m_gcode    = nullptr;
    QLabel*         m_summary  = nullptr;
    QLabel*         m_status   = nullptr;
};

} // namespace cam