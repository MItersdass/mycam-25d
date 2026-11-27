#pragma once

// G-code output for Fanuc-compatible machining centres.
//
// Only linear moves (G00/G01) are emitted: the toolpath is already a polyline,
// so no arc interpolation (G02/G03) is required. This keeps the post-processor
// portable across Fanuc / 三菱 / 华中 等常见控制器，因为它们对 G01 的处理一致。

#include <string>
#include <vector>

#include "gcode/GCodeWriter.h"
#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

namespace cam {

// Post-processor settings.
struct GCodeOptions
{
    int    programNumber   = 1000;   // O 号
    bool   useG54          = true;   // 是否输出 G54 工件坐标系
    bool   useG21          = true;   // 是否输出 G21 公制（true）或 G20 英制（false）
    bool   useG90          = true;   // 绝对坐标（true）或增量（false，暂不支持）
    bool   useG43          = true;   // 是否输出刀具长度补偿 G43 H<n>
    bool   emitLineNumbers = true;   // 是否输出 N10 / N20 行号
    int    lineNumberStep  = 10;     // 行号增量
    bool   emitComments    = true;   // 是否输出 ( ... ) 注释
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
    //   G00 X.. Y.. Z..   (每层：抬刀 → 定位 → 下刀 → 走轮廓 → 抬刀)
    //   M05 / ...
    //   G00 Z<safeZ> / M30
    std::string build(const Toolpath&        path,
                      const Tool&            tool,
                      const MachiningParams& params,
                      const GCodeOptions&    options = GCodeOptions()) const;

private:
    // Appends one block, adding the line number prefix when enabled.
    void emit(std::string& out, int& lineNo, const GCodeOptions& opts,
              const std::string& block) const;

    // Formats a coordinate value with 3 decimals and no trailing zeros.
    static std::string coord(double v);
};

} // namespace cam