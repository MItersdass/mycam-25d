#include "app/MainWindow.h"

#include <QAction>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMenuBar>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QSplitter>
#include <QStatusBar>
#include <QTextStream>
#include <QTimer>
#include <QVBoxLayout>

#include "app/GCodeHighlighter.h"
#include "gcode/GCodeWriter.h"
#include "model/Tool.h"
#include "render/OcctView.h"
#include "toolpath/ContourToolpath.h"

#include <cmath>

namespace cam {

namespace {

// 默认轮廓：100 x 60 矩形（与自测程序一致，便于对照）
Contour defaultContour()
{
    return Contour{
        Point2{0.0,  0.0},
        Point2{100.0, 0.0},
        Point2{100.0, 60.0},
        Point2{0.0, 60.0}
    };
}

QDoubleSpinBox* makeDoubleSpin(QWidget* parent, double min, double max,
                               double step, int decimals, const QString& suffix)
{
    auto* box = new QDoubleSpinBox(parent);
    box->setRange(min, max);
    box->setSingleStep(step);
    box->setDecimals(decimals);
    box->setSuffix(suffix);
    box->setKeyboardTracking(false);
    return box;
}

QSpinBox* makeSpin(QWidget* parent, int min, int max, int step, const QString& suffix)
{
    auto* box = new QSpinBox(parent);
    box->setRange(min, max);
    box->setSingleStep(step);
    if (!suffix.isEmpty())
        box->setSuffix(suffix);
    return box;
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle(QStringLiteral("MyCAM - 2.5D 轮廓铣"));
    resize(1440, 860);

    buildUi();          // creates widgets and calls loadParametersIntoUi()
    buildMenu();        // needs menuBar(), independent of parameters

    // Start with the default rectangle and generate immediately so the window
    // opens with a usable preview and G-code instead of an empty view.
    m_contour       = defaultContour();
    m_contourSource = QStringLiteral("默认矩形 100x60");

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1").arg(m_contourSource));

    regenerate(false);
}

MainWindow::~MainWindow() = default;

// ---------------------------------------------------------------------------
// UI construction
// ---------------------------------------------------------------------------
void MainWindow::buildUi()
{
    // ---- left: parameter form ----
    auto* paramPanel = new QWidget(this);
    auto* paramLayout = new QVBoxLayout(paramPanel);
    paramLayout->setContentsMargins(10, 10, 10, 10);
    paramLayout->setSpacing(10);

    // Tool group
    {
        auto* box = new QGroupBox(QStringLiteral("刀具"), paramPanel);
        auto* form = new QFormLayout(box);

        m_toolNumber   = makeSpin(box, 0, 999, 1, QString());
        m_toolDiameter = makeDoubleSpin(box, 0.1, 200.0, 0.5, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("刀号 T"), m_toolNumber);
        form->addRow(QStringLiteral("直径"), m_toolDiameter);
        paramLayout->addWidget(box);
    }

    // Cutting group
    {
        auto* box = new QGroupBox(QStringLiteral("切削参数"), paramPanel);
        auto* form = new QFormLayout(box);

        m_spindleSpeed = makeSpin(box, 0, 60000, 500, QStringLiteral(" rpm"));
        m_feedRate     = makeDoubleSpin(box, 1.0, 20000.0, 50.0, 1, QStringLiteral(" mm/min"));
        m_plungeFeed   = makeDoubleSpin(box, 1.0, 10000.0, 25.0, 1, QStringLiteral(" mm/min"));
        m_safeZ        = makeDoubleSpin(box, -100.0, 500.0, 1.0, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("主轴转速 S"), m_spindleSpeed);
        form->addRow(QStringLiteral("切削进给 F"), m_feedRate);
        form->addRow(QStringLiteral("下刀进给"), m_plungeFeed);
        form->addRow(QStringLiteral("安全高度 Z"), m_safeZ);

        m_climbMilling = new QCheckBox(QStringLiteral("顺铣"), box);
        form->addRow(QString(), m_climbMilling);

        paramLayout->addWidget(box);
    }

    // Depth group
    {
        auto* box = new QGroupBox(QStringLiteral("分层"), paramPanel);
        auto* form = new QFormLayout(box);

        m_stockTopZ = makeDoubleSpin(box, -500.0, 500.0, 1.0, 2, QStringLiteral(" mm"));
        m_finalZ    = makeDoubleSpin(box, -500.0, 500.0, 1.0, 2, QStringLiteral(" mm"));
        m_cutDepth  = makeDoubleSpin(box, 0.01, 200.0, 0.5, 2, QStringLiteral(" mm"));
        m_allowance = makeDoubleSpin(box, -20.0, 20.0, 0.1, 2, QStringLiteral(" mm"));

        form->addRow(QStringLiteral("毛坯顶面 Z"), m_stockTopZ);
        form->addRow(QStringLiteral("加工底面 Z"), m_finalZ);
        form->addRow(QStringLiteral("每刀深度"), m_cutDepth);
        form->addRow(QStringLiteral("径向余量"), m_allowance);

        paramLayout->addWidget(box);
    }

    // Output group
    {
        auto* box = new QGroupBox(QStringLiteral("输出"), paramPanel);
        auto* form = new QFormLayout(box);

        m_programNo = makeSpin(box, 1, 9999, 1, QString());
        m_useG54    = new QCheckBox(QStringLiteral("使用 G54"), box);
        m_useG54->setChecked(true);

        form->addRow(QStringLiteral("程序号 O"), m_programNo);
        form->addRow(QString(), m_useG54);

        paramLayout->addWidget(box);
    }

    // Buttons
    auto* btnRow = new QHBoxLayout();
    auto* btnGen    = new QPushButton(QStringLiteral("生成刀路 && G 代码"), paramPanel);
    auto* btnSave   = new QPushButton(QStringLiteral("保存 G 代码"), paramPanel);
    auto* btnRect   = new QPushButton(QStringLiteral("重置为矩形"), paramPanel);
    btnGen->setDefault(true);
    btnRow->addWidget(btnGen);
    btnRow->addWidget(btnSave);
    btnRow->addWidget(btnRect);
    paramLayout->addLayout(btnRow);

    m_summary = new QLabel(paramPanel);
    m_summary->setWordWrap(true);
    m_summary->setStyleSheet(QStringLiteral("color:#555c66;"));
    paramLayout->addWidget(m_summary);

    m_contourLabel = new QLabel(paramPanel);
    m_contourLabel->setWordWrap(true);
    m_contourLabel->setStyleSheet(QStringLiteral("color:#2c7a5c; font-weight:bold;"));
    paramLayout->addWidget(m_contourLabel);

    paramLayout->addStretch(1);

    auto* paramScroll = new QScrollArea(this);
    paramScroll->setWidget(paramPanel);
    paramScroll->setWidgetResizable(true);
    paramScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    paramScroll->setMinimumWidth(300);
    paramScroll->setMaximumWidth(380);

    // ---- centre: preview ----
    m_preview = new ContourPreview(this);
    m_preview->setMinimumWidth(260);

    // ---- right: G-code ----
    m_gcode = new QPlainTextEdit(this);
    m_gcode->setReadOnly(true);
    m_gcode->setLineWrapMode(QPlainTextEdit::NoWrap);
    m_gcode->setMinimumWidth(260);
    m_gcode->setPlaceholderText(QStringLiteral("点击「生成刀路 && G 代码」后在这里显示"));

    QFont mono(QStringLiteral("Consolas"));
    mono.setStyleHint(QFont::Monospace);
    mono.setPointSize(10);
    m_gcode->setFont(mono);

    // G-code syntax highlighting.
    m_highlighter = new GCodeHighlighter(m_gcode->document());

    // ---- assemble ----
    // Give the preview and the G-code pane equal stretch so neither is squeezed
    // out when the window is narrow.
    auto* splitter = new QSplitter(Qt::Horizontal, this);
    splitter->addWidget(paramScroll);
    splitter->addWidget(m_preview);
    splitter->addWidget(m_gcode);
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);
    splitter->setStretchFactor(2, 1);
    splitter->setChildrenCollapsible(false);
    splitter->setSizes({330, 480, 420});

    setCentralWidget(splitter);
    statusBar()->showMessage(QStringLiteral("就绪"));

    connect(btnGen,  &QPushButton::clicked, this, &MainWindow::onGenerate);
    connect(btnSave, &QPushButton::clicked, this, &MainWindow::onSaveGCode);
    connect(btnRect, &QPushButton::clicked, this, &MainWindow::onResetToRectangle);

    // Parameter changes regenerate automatically (debounced).
    m_debounce = new QTimer(this);
    m_debounce->setSingleShot(true);
    m_debounce->setInterval(350);
    connect(m_debounce, &QTimer::timeout, this, &MainWindow::onAutoRegenerate);
    connectAutoUpdate();

    loadParametersIntoUi();
}

void MainWindow::connectAutoUpdate()
{
    // Spin boxes: valueChanged fires while typing / spinning.
    for (QDoubleSpinBox* box : {m_toolDiameter, m_feedRate, m_plungeFeed, m_safeZ,
                                m_stockTopZ, m_finalZ, m_cutDepth, m_allowance})
    {
        connect(box, &QDoubleSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);
    }
    for (QSpinBox* box : {m_toolNumber, m_spindleSpeed})
    {
        connect(box, &QSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);
    }

    // Program number only affects the header, but regenerating is cheap enough.
    connect(m_programNo, &QSpinBox::valueChanged, this, &MainWindow::scheduleRegenerate);

    connect(m_climbMilling, &QCheckBox::toggled, this, &MainWindow::scheduleRegenerate);
    connect(m_useG54,       &QCheckBox::toggled, this, &MainWindow::scheduleRegenerate);
}

void MainWindow::scheduleRegenerate()
{
    if (m_suppressAutoUpdate || !m_debounce)
        return;
    m_debounce->start();   // restart: waits until the user stops changing values
}

void MainWindow::onAutoRegenerate()
{
    if (m_contour.size() < 3)
        return;
    regenerate(false);
}

void MainWindow::buildMenu()
{
    QMenu* fileMenu = menuBar()->addMenu(QStringLiteral("文件(&F)"));

    QAction* actLoad = fileMenu->addAction(QStringLiteral("打开轮廓(&O)..."));
    actLoad->setShortcut(QKeySequence::Open);
    connect(actLoad, &QAction::triggered, this, &MainWindow::onLoadContour);

    QAction* actSave = fileMenu->addAction(QStringLiteral("保存 G 代码(&S)..."));
    actSave->setShortcut(QKeySequence::Save);
    connect(actSave, &QAction::triggered, this, &MainWindow::onSaveGCode);

    fileMenu->addSeparator();
    QAction* actQuit = fileMenu->addAction(QStringLiteral("退出(&Q)"));
    actQuit->setShortcut(QKeySequence::Quit);
    connect(actQuit, &QAction::triggered, this, &QWidget::close);

    QMenu* helpMenu = menuBar()->addMenu(QStringLiteral("帮助(&H)"));
    QAction* actAbout = helpMenu->addAction(QStringLiteral("关于(&A)"));
    connect(actAbout, &QAction::triggered, this, [this]()
    {
        QMessageBox::about(this, QStringLiteral("关于 MyCAM"),
                           QStringLiteral("<b>MyCAM 0.2.0</b><br><br>"
                                          "2.5D 轮廓铣 CAM（学习项目）<br>"
                                          "Qt 6 + C++17<br><br>"
                                          "当前里程碑：轮廓偏置、分层刀路、G 代码输出。<br>"
                                          "STEP 导入与 3D 视图将在下一阶段加入。"));
    });
}

// ---------------------------------------------------------------------------
// Parameter sync
// ---------------------------------------------------------------------------
void MainWindow::loadParametersIntoUi()
{
    // Values are loaded from the defaults in model/Tool.h so the UI and the
    // algorithm always agree on defaults.
    const Tool defaultTool;
    const MachiningParams defaultParams;

    // Writing values fires valueChanged; suppress the auto-update while doing so.
    m_suppressAutoUpdate = true;

    m_toolNumber->setValue(defaultTool.number);
    m_toolDiameter->setValue(defaultTool.diameter);

    m_spindleSpeed->setValue(static_cast<int>(defaultParams.spindleSpeed));
    m_feedRate->setValue(defaultParams.feedRate);
    m_plungeFeed->setValue(defaultParams.plungeFeed);
    m_safeZ->setValue(defaultParams.safeZ);

    m_stockTopZ->setValue(defaultParams.stockTopZ);
    m_finalZ->setValue(defaultParams.finalZ);
    m_cutDepth->setValue(defaultParams.cutDepth);
    m_allowance->setValue(defaultParams.radialAllowance);

    m_climbMilling->setChecked(defaultParams.climbMilling);

    m_programNo->setValue(1000);
    m_useG54->setChecked(true);

    m_suppressAutoUpdate = false;
}

// ---------------------------------------------------------------------------
// Parameter access
// ---------------------------------------------------------------------------
Tool MainWindow::currentTool() const
{
    Tool tool;
    tool.number   = m_toolNumber->value();
    tool.diameter = m_toolDiameter->value();
    return tool;
}

MachiningParams MainWindow::currentParams() const
{
    MachiningParams params;
    params.spindleSpeed    = m_spindleSpeed->value();
    params.feedRate        = m_feedRate->value();
    params.plungeFeed      = m_plungeFeed->value();
    params.safeZ           = m_safeZ->value();
    params.stockTopZ       = m_stockTopZ->value();
    params.finalZ          = m_finalZ->value();
    params.cutDepth        = m_cutDepth->value();
    params.radialAllowance = m_allowance->value();
    params.climbMilling    = m_climbMilling->isChecked();
    return params;
}

// ---------------------------------------------------------------------------
// Core pipeline: contour -> toolpath -> G-code
// ---------------------------------------------------------------------------
void MainWindow::regenerate(bool reportErrors)
{
    if (m_contour.size() < 3)
    {
        m_preview->setContour(m_contour);
        m_preview->setToolpath({});
        m_gcode->clear();
        if (reportErrors)
            QMessageBox::warning(this, QStringLiteral("轮廓无效"),
                                 QStringLiteral("轮廓至少需要 3 个点。"));
        return;
    }

    const Tool            tool   = currentTool();
    const MachiningParams params = currentParams();

    ContourToolpath toolpathGen;
    const ToolpathResult result =
        toolpathGen.generate(m_contour, tool, params, TrimSide::Outside);

    m_preview->setContour(m_contour);

    if (!result.ok)
    {
        m_preview->setToolpath({});
        m_gcode->clear();
        const QString err = QString::fromLatin1(result.error);
        m_summary->setText(QStringLiteral("<span style='color:#c0392b;'>生成失败：%1</span>").arg(err));
        statusBar()->showMessage(QStringLiteral("生成失败：%1").arg(err));
        if (reportErrors)
            QMessageBox::warning(this, QStringLiteral("生成失败"), err);
        return;
    }

    m_preview->setToolpath(result.points);

    GCodeOptions options;
    options.programNumber = m_programNo->value();
    options.useG54        = m_useG54->isChecked();

    GCodeWriter writer;
    const QString code = QString::fromStdString(
        writer.build(result.points, tool, params, options));

    m_gcode->setPlainText(code);

    // Summary
    const std::vector<double> levels = planZLevels(params);
    m_summary->setText(
        QStringLiteral("轮廓：%1（%2 点）<br>"
                       "分层 %3 刀，总深 %4 mm<br>"
                       "刀路点数 %5<br>"
                       "G 代码 %6 行")
            .arg(m_contourSource)
            .arg(m_contour.size())
            .arg(static_cast<int>(levels.size()))
            .arg(params.stockTopZ - params.finalZ, 0, 'f', 2)
            .arg(result.points.size())
            .arg(code.count('\n')));

    statusBar()->showMessage(QStringLiteral("已生成 - %1 层，%2 个刀位点")
                                 .arg(static_cast<int>(levels.size()))
                                 .arg(result.points.size()));
}

// ---------------------------------------------------------------------------
// Slots
// ---------------------------------------------------------------------------
void MainWindow::onGenerate()
{
    regenerate(true);
}

void MainWindow::onLoadContour()
{
    const QString file = QFileDialog::getOpenFileName(
        this, QStringLiteral("打开轮廓文件"), QString(),
        QStringLiteral("轮廓文本 (*.txt *.csv);;所有文件 (*.*)"));

    if (file.isEmpty())
        return;

    QFile f(file);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, QStringLiteral("打开失败"), f.errorString());
        return;
    }

    // Format: one "X,Y" pair per line; "#" starts a comment.
    Contour contour;
    QTextStream in(&f);
    int lineNo = 0;
    while (!in.atEnd())
    {
        ++lineNo;
        const QString line = in.readLine().trimmed();
        if (line.isEmpty() || line.startsWith('#'))
            continue;

        const QStringList parts = line.split(',');
        if (parts.size() < 2)
        {
            QMessageBox::warning(this, QStringLiteral("格式错误"),
                                 QStringLiteral("第 %1 行不是 \"X,Y\" 格式").arg(lineNo));
            return;
        }

        bool okX = false, okY = false;
        const double x = parts.at(0).trimmed().toDouble(&okX);
        const double y = parts.at(1).trimmed().toDouble(&okY);
        if (!okX || !okY)
        {
            QMessageBox::warning(this, QStringLiteral("格式错误"),
                                 QStringLiteral("第 %1 行数值无法解析").arg(lineNo));
            return;
        }
        contour.push_back(Point2{x, y});
    }

    if (contour.size() < 3)
    {
        QMessageBox::warning(this, QStringLiteral("轮廓无效"),
                             QStringLiteral("至少需要 3 个点，实际读到 %1 个")
                                 .arg(contour.size()));
        return;
    }

    // Store as the active contour and generate immediately, so the operator sees
    // the result of loading a file without pressing a second button.
    m_contour       = contour;
    m_contourSource = QFileInfo(file).fileName();

    m_preview->setToolpath({});
    regenerate(false);

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1（%2 点）")
                                    .arg(m_contourSource)
                                    .arg(m_contour.size()));
}

void MainWindow::onResetToRectangle()
{
    m_contour       = defaultContour();
    m_contourSource = QStringLiteral("默认矩形 100x60");

    if (m_contourLabel)
        m_contourLabel->setText(QStringLiteral("当前轮廓：%1").arg(m_contourSource));

    m_gcode->clear();
    regenerate(false);
    statusBar()->showMessage(QStringLiteral("已重置为 100 x 60 矩形"));
}

void MainWindow::onSaveGCode()
{
    const QString text = m_gcode->toPlainText();
    if (text.isEmpty())
    {
        QMessageBox::information(this, QStringLiteral("没有内容"),
                                 QStringLiteral("请先生成 G 代码。"));
        return;
    }

    const QString file = QFileDialog::getSaveFileName(
        this, QStringLiteral("保存 G 代码"),
        QStringLiteral("O%1.nc").arg(m_programNo->value()),
        QStringLiteral("G 代码 (*.nc *.tap *.txt);;所有文件 (*.*)"));

    if (file.isEmpty())
        return;

    QFile f(file);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, QStringLiteral("保存失败"), f.errorString());
        return;
    }

    QTextStream out(&f);
    out << text;
    f.close();

    statusBar()->showMessage(QStringLiteral("已保存：%1").arg(file), 5000);
}

void MainWindow::updateSummary()
{
    // Reserved for incremental updates; currently refreshed in regenerate().
}

} // namespace cam