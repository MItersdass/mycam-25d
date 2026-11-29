#pragma once

// Static checks for generated G-code, run before the file reaches a machine.
//
// This is NOT a full G-code interpreter. It validates the subset MyCAM emits
// (G00/G01 in absolute XY/Z, with F, S, T and M06/M03/M05/M30) and looks for the
// failure modes that actually wreck parts or tools:
//
//   1. RAPID_THROUGH_STOCK - a G00 that moves in XY below the stock top, i.e.
//      the tool would fly through material at rapid speed.
//   2. OUT_OF_BOUNDS       - a move outside the stock bounding box.
//   3. BELOW_FLOOR         - Z below the configured final depth.
//   4. NO_FEED             - a cutting (G01) move with no F word active.
//
// Each finding carries the 1-based line number so it can be located in the
// G-code pane.

#include <string>
#include <vector>

namespace cam {

enum class IssueSeverity
{
    Info,
    Warning,
    Error
};

struct ValidationIssue
{
    int             line = 0;      // 1-based line number in the program
    IssueSeverity   severity = IssueSeverity::Warning;
    std::string     code;          // short machine-readable tag
    std::string     message;       // human readable, ASCII
};

struct ValidationResult
{
    bool                          ok = true;     // no Error-severity issues
    std::vector<ValidationIssue>  issues;
    int                           movesChecked = 0;
    int                           errorCount = 0;
    int                           warningCount = 0;
};

// The region the tool is allowed to move inside.
struct ValidationBounds
{
    double minX = -1e9;
    double maxX =  1e9;
    double minY = -1e9;
    double maxY =  1e9;
    double minZ = -1e9;   // deepest allowed Z (the finished floor)
    double maxZ =  1e9;   // highest allowed Z
    double stockTopZ = 0.0;   // material sits below this plane
};

class GCodeValidator
{
public:
    GCodeValidator() = default;

    // Parses the program and runs every check.
    static ValidationResult validate(const std::string& program,
                                     const ValidationBounds& bounds);

    // Formats a result as human-readable text (one issue per line).
    static std::string format(const ValidationResult& result);
};

} // namespace cam