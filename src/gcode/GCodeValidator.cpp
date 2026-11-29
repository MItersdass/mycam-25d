#include "gcode/GCodeValidator.h"

#include <cmath>
#include <cstdio>
#include <sstream>

namespace cam {

namespace {

// One parsed motion block.
struct Move
{
    int     line = 0;
    std::string code;      // "G00" / "G01"
    bool    hasX = false, hasY = false, hasZ = false;
    double  x = 0.0, y = 0.0, z = 0.0;
    bool    hasF = false;
    double  f = 0.0;
};

// Extracts the numeric value of a word such as "X12.5" -> 12.5.
bool parseWord(const std::string& token, char letter, double& out)
{
    if (token.size() < 2)
        return false;
    if (std::toupper(static_cast<unsigned char>(token[0])) != letter)
        return false;

    try
    {
        std::size_t used = 0;
        const double v = std::stod(token.substr(1), &used);
        if (used == 0)
            return false;
        out = v;
        return true;
    }
    catch (...)
    {
        return false;
    }
}

// Splits a line into whitespace-separated words, ignoring (comments).
std::vector<std::string> splitWords(const std::string& line)
{
    std::vector<std::string> words;
    std::string current;

    bool inComment = false;
    for (char ch : line)
    {
        if (inComment)
        {
            if (ch == ')')
                inComment = false;
            continue;
        }
        if (ch == '(')
        {
            inComment = true;
            if (!current.empty())
            {
                words.push_back(current);
                current.clear();
            }
            continue;
        }
        if (std::isspace(static_cast<unsigned char>(ch)))
        {
            if (!current.empty())
            {
                words.push_back(current);
                current.clear();
            }
            continue;
        }
        current.push_back(ch);
    }
    if (!current.empty())
        words.push_back(current);

    return words;
}

void addIssue(ValidationResult& res, int line, IssueSeverity sev,
              const char* code, const std::string& msg)
{
    res.issues.push_back(ValidationIssue{line, sev, code, msg});
    if (sev == IssueSeverity::Error)
    {
        ++res.errorCount;
        res.ok = false;
    }
    else if (sev == IssueSeverity::Warning)
    {
        ++res.warningCount;
    }
}

} // namespace

// ---------------------------------------------------------------------------
ValidationResult GCodeValidator::validate(const std::string&     program,
                                          const ValidationBounds& bounds)
{
    ValidationResult res;

    std::istringstream in(program);
    std::string line;
    int lineNo = 0;

    // Machine state.
    std::string motion = "G00";     // modal motion
    double curX = 0.0, curY = 0.0, curZ = 0.0;
    double prevZ = 0.0;             // Z at the start of the current block
    bool   started = false;         // has any position been established?
    bool   feedActive = false;
    double feed = 0.0;

    while (std::getline(in, line))
    {
        ++lineNo;

        const std::vector<std::string> words = splitWords(line);
        if (words.empty())
            continue;

        prevZ = curZ;

        Move mv;
        mv.line = lineNo;
        bool sawMotion = false;

        for (const std::string& w : words)
        {
            double value = 0.0;

            if ((w.size() >= 2) &&
                (w[0] == 'G' || w[0] == 'g') &&
                parseWord(w, 'G', value))
            {
                const int g = static_cast<int>(std::lround(value));
                if (g == 0 || g == 1)
                {
                    motion = (g == 0) ? "G00" : "G01";
                    mv.code = motion;
                    sawMotion = true;
                }
                // G17/G21/G40/G43/G49/G54/G90/G91 are accepted and ignored:
                // MyCAM always emits these in the header.
                continue;
            }
            if (parseWord(w, 'X', value)) { mv.hasX = true; mv.x = value; curX = value; continue; }
            if (parseWord(w, 'Y', value)) { mv.hasY = true; mv.y = value; curY = value; continue; }
            if (parseWord(w, 'Z', value)) { mv.hasZ = true; mv.z = value; curZ = value; continue; }
            if (parseWord(w, 'F', value))
            {
                mv.hasF = true;
                mv.f = value;
                feed = value;
                feedActive = true;
                continue;
            }
            // N, T, S, M, H words are not relevant to the geometry checks.
        }

        const bool hasGeometry = mv.hasX || mv.hasY || mv.hasZ;
        if (!hasGeometry)
        {
            // A pure "G00"/"G01" on its own line changes the modal motion only.
            if (sawMotion)
                motion = mv.code;
            continue;
        }

        if (!sawMotion)
            mv.code = motion;   // modal

        ++res.movesChecked;

        if (!started)
        {
            // The very first positioned move establishes the start point.
            started = true;
            continue;
        }

        const bool isRapid = (mv.code == "G00");

        // ---- 1. rapid through stock ----
        // Only a RAPID that moves in XY while staying below the stock top is
        // dangerous: the tool would fly through material at full speed.
        //
        // A rapid that also changes Z is the normal retract/approach pattern and
        // is not flagged; the depth checks below cover the dangerous part.
        const bool movesInXY = mv.hasX || mv.hasY;
        const bool changesZ  = mv.hasZ && std::fabs(curZ - prevZ) > 1e-6;

        if (isRapid && movesInXY && !changesZ && prevZ < bounds.stockTopZ - 1e-6)
        {
            char buf[240];
            std::snprintf(buf, sizeof(buf),
                          "G00 in XY at Z%.3f, below the stock top %.3f (line %d) "
                          "- the tool would rapid through material",
                          prevZ, bounds.stockTopZ, lineNo);
            addIssue(res, lineNo, IssueSeverity::Error, "RAPID_THROUGH_STOCK", buf);
        }

        // ---- 3. below floor ----
        if (mv.hasZ && curZ < bounds.minZ - 1e-6)
        {
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "Z%.3f is below the floor %.3f (line %d)",
                          curZ, bounds.minZ, lineNo);
            addIssue(res, lineNo, IssueSeverity::Error, "BELOW_FLOOR", buf);
        }

        // ---- 2. out of bounds ----
        if (mv.hasX && (curX < bounds.minX - 1e-6 || curX > bounds.maxX + 1e-6))
        {
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "X%.3f outside [%.3f, %.3f] (line %d)",
                          curX, bounds.minX, bounds.maxX, lineNo);
            addIssue(res, lineNo, IssueSeverity::Error, "OUT_OF_BOUNDS", buf);
        }
        if (mv.hasY && (curY < bounds.minY - 1e-6 || curY > bounds.maxY + 1e-6))
        {
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "Y%.3f outside [%.3f, %.3f] (line %d)",
                          curY, bounds.minY, bounds.maxY, lineNo);
            addIssue(res, lineNo, IssueSeverity::Error, "OUT_OF_BOUNDS", buf);
        }

        // ---- 4. cutting move without feed ----
        if (!isRapid && !feedActive)
        {
            addIssue(res, lineNo, IssueSeverity::Error, "NO_FEED",
                     "G01 move with no F word active before it");
        }
    }

    return res;
}

// ---------------------------------------------------------------------------
std::string GCodeValidator::format(const ValidationResult& result)
{
    std::ostringstream os;

    if (result.ok && result.warningCount == 0)
    {
        os << "校验通过：检查了 " << result.movesChecked << " 条移动指令，未发现问题。\n";
        return os.str();
    }

    os << "校验结果：";
    if (result.ok)
        os << "无错误，" << result.warningCount << " 条警告。\n";
    else
        os << result.errorCount << " 条错误，" << result.warningCount << " 条警告。\n";

    os << "（共检查 " << result.movesChecked << " 条移动指令）\n\n";

    for (const ValidationIssue& i : result.issues)
    {
        const char* sev = (i.severity == IssueSeverity::Error)   ? "错误"
                        : (i.severity == IssueSeverity::Warning) ? "警告"
                                                                 : "提示";
        os << "[" << sev << "] 行 " << i.line << "  " << i.code << "  "
           << i.message << "\n";
    }

    return os.str();
}

} // namespace cam