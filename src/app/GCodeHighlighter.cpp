#include "app/GCodeHighlighter.h"

#include <QTextDocument>

namespace cam {

namespace {

QTextCharFormat makeFormat(const QColor& colour, bool bold = false, bool italic = false)
{
    QTextCharFormat fmt;
    fmt.setForeground(colour);
    if (bold)
        fmt.setFontWeight(QFont::Bold);
    if (italic)
        fmt.setFontItalic(true);
    return fmt;
}

} // namespace

GCodeHighlighter::GCodeHighlighter(QTextDocument* document)
    : QSyntaxHighlighter(document)
{
    // Order matters: earlier rules win because later ones skip already-formatted
    // ranges only if they overlap. We therefore put the most specific first.

    // G codes: G00, G01, G2, G28, G43, G54, G90, G91 ...
    m_rules.append({QRegularExpression(QStringLiteral("\\bG\\d{1,2}(\\.\\d)?"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0x1a, 0x5f, 0xb4), true)});

    // M codes: M03, M05, M06, M30 ...
    m_rules.append({QRegularExpression(QStringLiteral("\\bM\\d{1,3}\\b"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0x8e, 0x24, 0xaa), true)});

    // T / S words: T1, S6000
    m_rules.append({QRegularExpression(QStringLiteral("\\b[TS]\\d+(\\.\\d+)?\\b"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0xc0, 0x5a, 0x00), true)});

    // F words: F200.0
    m_rules.append({QRegularExpression(QStringLiteral("\\bF\\d+(\\.\\d+)?\\b"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0x1e, 0x7d, 0x32), true)});

    // H words (tool length offset): H1
    m_rules.append({QRegularExpression(QStringLiteral("\\bH\\d+\\b"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0x8e, 0x24, 0xaa))});

    // Coordinates: X3.0 Y-2.5 Z0.0
    m_rules.append({QRegularExpression(QStringLiteral("\\b[XYZ]-?\\d+(\\.\\d+)?\\b"),
                                        QRegularExpression::CaseInsensitiveOption),
                    makeFormat(QColor(0x5f, 0x6c, 0x7a))});

    // Sequence numbers at line start: N10, N20
    m_rules.append({QRegularExpression(QStringLiteral("^\\s*N\\d+")),
                    makeFormat(QColor(0x8b, 0x93, 0x9c))});
}

void GCodeHighlighter::highlightBlock(const QString& text)
{
    // Comments first so nothing else overpaints them.
    static const QRegularExpression commentRe(QStringLiteral("\\([^)]*\\)"));
    const QTextCharFormat commentFmt = makeFormat(QColor(0x2e, 0x7d, 0x32), false, true);

    auto it = commentRe.globalMatch(text);
    QVector<QPair<int, int>> commentRanges;
    while (it.hasNext())
    {
        const auto m = it.next();
        setFormat(m.capturedStart(), m.capturedLength(), commentFmt);
        commentRanges.append({m.capturedStart(), m.capturedLength()});
    }

    auto insideComment = [&commentRanges](int pos)
    {
        for (const auto& r : commentRanges)
            if (pos >= r.first && pos < r.first + r.second)
                return true;
        return false;
    };

    for (const Rule& rule : m_rules)
    {
        auto matches = rule.pattern.globalMatch(text);
        while (matches.hasNext())
        {
            const auto m = matches.next();
            if (insideComment(m.capturedStart()))
                continue;
            setFormat(m.capturedStart(), m.capturedLength(), rule.format);
        }
    }
}

} // namespace cam