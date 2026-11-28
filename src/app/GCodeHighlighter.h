#pragma once

// Syntax highlighter for the G-code viewer.
//
// Colours:
//   G codes     : blue      (G00, G01, G21, G54, G90, G17, G28, G40, G43, G49, G91)
//   M codes     : purple    (M03, M05, M06, M30)
//   T / S       : orange    (tool number, spindle speed)
//   F words     : green     (feed rate)
//   X/Y/Z words : dark grey (coordinates, deliberately quiet so the codes stand out)
//   N numbers   : light grey (sequence numbers, quiet)
//   (comments)  : dark green, italic

#include <QSyntaxHighlighter>
#include <QTextCharFormat>
#include <QRegularExpression>

namespace cam {

class GCodeHighlighter : public QSyntaxHighlighter
{
    Q_OBJECT

public:
    explicit GCodeHighlighter(QTextDocument* document);

protected:
    void highlightBlock(const QString& text) override;

private:
    struct Rule
    {
        QRegularExpression pattern;
        QTextCharFormat    format;
    };

    QVector<Rule> m_rules;
};

} // namespace cam