#pragma once

// G-code output for Fanuc-compatible machining centres.
//
// Only linear moves (G00/G01) are emitted: the toolpath is already a polyline,
// so no arc interpolation (G02/G03) is required. This keeps the post-processor
// portable across Fanuc / Mitsubishi / HNC controllers, which all handle G01
// identically.

#include <string>
#include <vector>

#include "model/Tool.h"

namespace cam {

// Post-processor settings.
struct GCodeOptions
{
    int  programNumber   = 1000;   // program number (O)
    bool useG54          = true;   // emit G54 work offset
    bool useG21          = true;   // G21 metric (true) or G20 inch (false)
    bool useG90          = true;   // absolute coordinates
    bool useG43          = true;   // emit G43 H<n> tool length compensation
    bool emitLineNumbers = true;   // emit N10 / N20 sequence numbers
    int  lineNumberStep  = 10;     // sequence number increment
    bool emitComments    = true;   // emit ( ... ) comments
};

class GCodeWriter
{
public:
    GCodeWriter() = default;

    // Builds a complete program for the given toolpath.
    //
    // The generated program has the shape:
    //   O1000 / header / G90 G54 G21
    //   T1 M06 / S6000 M03
    //   G43 H1 Z<safeZ>
    //   G00 X.. Y.. Z..   per pass: position, plunge, loop, retract
    //   M05 / ...
    //   G00 Z<safeZ> / M30
    std::string build(const Toolpath&        path,
                      const Tool&            tool,
                      const MachiningParams& params,
                      const GCodeOptions&    options = GCodeOptions()) const;

    // Preferred overload: the motion type of every point is authoritative, so a
    // traverse between two contours is emitted as G00 instead of being guessed
    // from the geometry (a move at constant Z between contours looks exactly
    // like a cutting move to the geometric heuristic).
    std::string build(const AnnotatedToolpath& path,
                      const Tool&              tool,
                      const MachiningParams&   params,
                      const GCodeOptions&      options = GCodeOptions()) const;

private:
    // Appends one block, adding the line number prefix when enabled.
    //
    // NOTE: this cannot be called "emit": Qt defines `emit` as an empty macro
    // in qobjectdefs.h, which would strip the name and break this declaration.
    void appendBlock(std::string& out, int& lineNo, const GCodeOptions& opts,
                     const std::string& block) const;

    // Formats a coordinate value with 3 decimals and no trailing zeros.
    static std::string coord(double v);
};

} // namespace cam