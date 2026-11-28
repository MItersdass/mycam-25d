#pragma once

// 2.5D contour milling toolpath generation.
//
// Given a closed 2D contour on the XY plane and a tool, this module produces
// the tool centre path: the contour offset inward/outward by the tool radius
// (plus an optional radial allowance), repeated over several Z passes.
//
// Design notes
// ------------
// * The contour must be counter-clockwise (CCW). Use cam::makeCounterClockwise
//   when the source data winding is unknown.
// * No Clipper2 dependency: the offset works on polygons with convex vertices
//   handled by miter joins. Concave (reflex) vertices of an offset inward are
//   where self-intersections can appear; run offsetContour() and validate the
//   result area before cutting.

#include "model/Tool.h"

namespace cam {

// Which side of the contour the finished part lies on.
enum class TrimSide
{
    Outside,   // 外轮廓加工：材料在轮廓内部，刀具走在轮廓内侧
    Inside     // 内轮廓（型腔）加工：材料在轮廓外部，刀具走在轮廓外侧
};

// Result of a toolpath computation.
struct ToolpathResult
{
    Toolpath points;              // 刀具中心点序列（含下刀/抬刀）
    bool     ok = false;
    char     error[160] = {0};    // 失败原因（ASCII，便于直接打印）
};

class ContourToolpath
{
public:
    ContourToolpath() = default;

    // Computes the tool centre path for one contour.
    //
    // contour : closed CCW contour (last point != first point).
    // tool    : cutter geometry.
    // params  : machining parameters (Z levels, feeds, allowance).
    // side    : which side of the contour the part is on.
    //
    // The returned path contains, for every Z level:
    //   rapid above the contour start  ->  plunge  ->  contour loop  ->  retract
    ToolpathResult generate(const Contour&         contour,
                            const Tool&            tool,
                            const MachiningParams& params,
                            TrimSide               side = TrimSide::Outside) const;

    // Offsets a closed CCW contour by `distance`.
    // Negative values move the boundary inward (towards the part centre).
    // Returns an empty contour when the offset collapses the shape.
    //
    // LIMITATION: this is a miter-join offset WITHOUT self-intersection cleanup.
    // Convex contours are exact. A contour with REFLEX vertices (L shape, notch)
    // can produce self-intersecting loops when offset inward; validate the
    // result with offsetIsSimple() before cutting real material.
    static Contour offsetContour(const Contour& contour, double distance);

    // Tests whether a closed polygon is simple (no self-intersections).
    // O(n^2); intended for validating offset results.
    static bool offsetIsSimple(const Contour& contour);

private:
    static bool isUsable(const Contour& c);
};

} // namespace cam