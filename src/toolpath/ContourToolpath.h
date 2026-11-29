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

#include <string>
#include <vector>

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
    Toolpath          points;      // 刀具中心点序列（含下刀/抬刀）
    AnnotatedToolpath annotated;   // same points with their motion type
    bool              ok = false;
    char              error[160] = {0};   // 失败原因（ASCII，便于直接打印）
    int               passes = 0;         // number of Z passes generated
    int               loops  = 0;         // number of contours machined
};

// Runs several contours in one program: the outer boundary first, then holes.
struct MultiToolpathResult
{
    Toolpath          points;
    AnnotatedToolpath annotated;
    bool              ok = false;
    std::string       error;
    int               passes   = 0;
    int               contours = 0;
    int               emptyHoles = 0;     // holes skipped: the tool does not fit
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

    // Machines an outer contour followed by its holes.
    //
    // The outer contour is cut on the outside (TrimSide::Outside), each hole on
    // the inside (TrimSide::Inside) so the tool centre runs within the hole.
    // A hole whose opening is smaller than the cutter is skipped and counted in
    // `emptyHoles` instead of failing the whole program.
    MultiToolpathResult generateOuterAndHoles(const Contour&              outer,
                                              const std::vector<Contour>& holes,
                                              const Tool&                 tool,
                                              const MachiningParams&      params) const;

    // Clears the material inside a closed contour (pocket milling).
    //
    // The area is filled with concentric offset loops:
    //   loop 0 : the contour offset inward by (toolRadius + allowance)  - finishes the wall
    //   loop k : loop (k-1) offset inward by `stepOver`
    // Offset loops continue while they still enclose area, so the centre of the
    // pocket is always reached. Each loop is machined over every Z level.
    //
    // stepOverRatio: fraction of the tool DIAMETER advanced per loop.
    //                0.7 = 30% radial overlap (typical), 1.0 = full width.
    //                Values below 0.2 are clamped: they make the path needlessly
    //                long without improving the finish.
    //
    // The result's `annotated` path is ready for both the preview and the G-code
    // writer.
    MultiToolpathResult generatePocket(const Contour&         contour,
                                       const Tool&            tool,
                                       const MachiningParams& params,
                                       double                 stepOverRatio = 0.7) const;

    // Same as generatePocket() but keeps the tool out of the given islands
    // (holes inside the pocket).
    //
    // Approach: every offset loop is clipped against the islands. Walk the loop
    // point by point; when a segment would enter an island, cut the loop there
    // and resume once the path is clear again. The tool radius is added to the
    // islands first, so the cutter body - not just its centre - stays clear.
    MultiToolpathResult generatePocketAvoiding(const Contour&              contour,
                                               const std::vector<Contour>& islands,
                                               const Tool&                 tool,
                                               const MachiningParams&      params,
                                               double                      stepOverRatio = 0.7) const;

    // Number of concentric loops a pocket needs, for UI feedback before cutting.
    static int countPocketLoops(const Contour& contour,
                                const Tool&    tool,
                                const MachiningParams& params,
                                double         stepOverRatio = 0.7);

    // Offsets a closed CCW contour by `distance`.
    // Negative values move the boundary inward (towards the part centre).
    // Returns an empty contour when the offset collapses the shape.
    //
    // With Clipper2 compiled in (MYCAM_HAS_CLIPPER2) this is a robust
    // unioned offset: self-intersections are removed and a shape that splits
    // into several pieces returns the largest one. Without Clipper2 it falls
    // back to a hand-written miter join, which is only exact for convex input.
    //
    // Use offsetContourMulti() when the split pieces matter.
    static Contour offsetContour(const Contour& contour, double distance);

    // Robust offset that keeps every resulting piece.
    //
    // With Clipper2 the result is the true offset outline, split into as many
    // closed loops as the shape requires (an inward offset of an L shape can
    // become two separate loops, or none if the tool does not fit).
    // Without Clipper2 this simply wraps offsetContour().
    //
    // Pieces are returned with positive (counter-clockwise) winding and ordered
    // by descending area.
    static std::vector<Contour> offsetContourMulti(const Contour& contour, double distance);

    // Subtracts the islands from a contour using Clipper2 boolean difference.
    // Returns the surviving pieces (zero or more), largest first.
    //
    // Without Clipper2 this removes whole loops that intersect an island and
    // keeps the rest unchanged, which is a coarse approximation.
    static std::vector<Contour> subtractIslands(const Contour&              contour,
                                                const std::vector<Contour>& islands);

    // Tests whether a closed polygon is simple (no self-intersections).
    // O(n^2); intended for validating offset results.
    static bool offsetIsSimple(const Contour& contour);

    // True when this build uses Clipper2 for offsetting and booleans.
    static bool hasClipper2();

private:
    static bool isUsable(const Contour& c);
};

} // namespace cam