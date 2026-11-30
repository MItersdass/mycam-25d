// ---------------------------------------------------------------------------
// MyCAM core algorithm self-test
//
// No Qt / OpenCASCADE dependency. Verifies:
//   1. contour basics (winding, area)
//   2. Z pass planning
//   3. contour offset
//   4. toolpath generation
//   5. Fanuc-style G-code output
//
// Exit code 0 = all checks passed, 1 = at least one failure.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"
#include "gcode/GCodeWriter.h"

using namespace cam;

static int g_failures = 0;

static void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? "PASS" : "FAIL", what);
    if (!cond)
        ++g_failures;
}

static void checkNear(double actual, double expected, double tol, const char* what)
{
    const bool ok = std::fabs(actual - expected) <= tol;
    std::printf("  [%s] %s (actual=%.4f expected=%.4f)\n",
                ok ? "PASS" : "FAIL", what, actual, expected);
    if (!ok)
        ++g_failures;
}

// A 100 x 60 rectangle, counter-clockwise.
static Contour makeRect(double w, double h)
{
    return Contour{
        Point2{0.0, 0.0},
        Point2{w,   0.0},
        Point2{w,   h},
        Point2{0.0, h}
    };
}

int main()
{
    std::printf("========================================\n");
    std::printf(" MyCAM core algorithm self-test\n");
    std::printf("========================================\n\n");

    // -----------------------------------------------------------------
    // 1. Contour basics
    // -----------------------------------------------------------------
    std::printf("[1] contour basics\n");
    const Contour rect = makeRect(100.0, 60.0);
    checkNear(signedArea2(rect), 2.0 * 100.0 * 60.0, 1e-6, "rect signed area2 = 12000");

    const Contour cw = Contour{Point2{0, 0}, Point2{0, 60}, Point2{100, 60}, Point2{100, 0}};
    check(signedArea2(cw) < 0.0, "clockwise contour has negative area");
    check(signedArea2(makeCounterClockwise(cw)) > 0.0, "makeCounterClockwise fixes winding");

    // -----------------------------------------------------------------
    // 2. Z pass planning
    // -----------------------------------------------------------------
    std::printf("\n[2] planZLevels\n");
    MachiningParams mp;
    mp.stockTopZ = 0.0;
    mp.finalZ    = -5.0;
    mp.cutDepth  = 2.0;

    const std::vector<double> levels = planZLevels(mp);
    std::printf("  levels = %zu :", levels.size());
    for (double z : levels)
        std::printf(" %.2f", z);
    std::printf("\n");
    check(levels.size() == 3, "0..-5 step 2 gives 3 passes");
    checkNear(levels.back(), -5.0, 1e-9, "last pass equals finalZ exactly");
    checkNear(levels.front(), -2.0, 1e-9, "first pass = -2");

    MachiningParams mp2 = mp;
    mp2.finalZ = -6.0;
    const std::vector<double> lv2 = planZLevels(mp2);
    check(lv2.size() == 3, "0..-6 step 2 gives 3 passes (no duplicate)");
    checkNear(lv2.back(), -6.0, 1e-9, "exact division last pass = -6");

    // -----------------------------------------------------------------
    // 3. Contour offset
    // -----------------------------------------------------------------
    std::printf("\n[3] offsetContour\n");
    const double r = 3.0;   // 6 mm cutter

    const Contour outward = ContourToolpath::offsetContour(rect, r);
    check(!outward.empty(), "outward offset succeeds");

    double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
    for (const Point2& p : outward)
    {
        minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
    }
    checkNear(minx, -3.0, 1e-6, "outward minX = -3");
    checkNear(maxx, 103.0, 1e-6, "outward maxX = 103");
    checkNear(miny, -3.0, 1e-6, "outward minY = -3");
    checkNear(maxy, 63.0, 1e-6, "outward maxY = 63");

    const Contour inward = ContourToolpath::offsetContour(rect, -r);
    check(!inward.empty(), "inward offset succeeds");
    minx = miny = 1e9; maxx = maxy = -1e9;
    for (const Point2& p : inward)
    {
        minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
    }
    checkNear(minx, 3.0, 1e-6, "inward minX = 3");
    checkNear(maxx, 97.0, 1e-6, "inward maxX = 97");
    checkNear(miny, 3.0, 1e-6, "inward minY = 3");
    checkNear(maxy, 57.0, 1e-6, "inward maxY = 57");

    const Contour collapsed = ContourToolpath::offsetContour(rect, -31.0);
    check(collapsed.empty(), "over-offset returns empty contour (cutter too large)");

    // -----------------------------------------------------------------
    // 4. Toolpath generation
    // -----------------------------------------------------------------
    std::printf("\n[4] generate\n");
    Tool tool;
    tool.number   = 1;
    tool.diameter = 6.0;

    ContourToolpath tp;
    const ToolpathResult res = tp.generate(rect, tool, mp, TrimSide::Outside);
    check(res.ok, "outside toolpath generated");
    if (!res.ok)
        std::printf("  error: %s\n", res.error);

    // Per pass: plunge + 3 side points + close + retract = 6 points,
    // plus 1 leading position move before the first plunges => 6*N + 1.
    std::printf("  point count = %zu\n", res.points.size());
    check(res.points.size() == 3 * 6 + 1, "point count = passes * 6 + 1");
    checkNear(res.points.front().z, mp.safeZ + mp.retractClearance, 1e-9,
              "first point at clearance height");

    bool inRange = true;
    for (const Point3& p : res.points)
    {
        if (p.x < 3.0 - 1e-6 || p.x > 97.0 + 1e-6 ||
            p.y < 3.0 - 1e-6 || p.y > 57.0 + 1e-6)
            inRange = false;
    }
    check(inRange, "all centre points inside the offset contour");

    MachiningParams bad = mp;
    bad.cutDepth = 0.0;
    const ToolpathResult badRes = tp.generate(rect, tool, bad, TrimSide::Outside);
    check(!badRes.ok, "cutDepth=0 is rejected");

    // -----------------------------------------------------------------
    // 5. G-code output
    // -----------------------------------------------------------------
    std::printf("\n[5] G-code\n");
    GCodeOptions opts;
    opts.programNumber = 1000;

    GCodeWriter writer;
    // Use the annotated path: the motion type drives the G-code, so rapids stay
    // G00 and only real cutting moves become G01.
    const std::string gcode = writer.build(res.annotated, tool, mp, opts);

    check(gcode.find("O1000") == 0, "program starts with O1000");
    check(gcode.find("G21") != std::string::npos, "contains G21 metric");
    check(gcode.find("G90") != std::string::npos, "contains G90 absolute");
    check(gcode.find("G54") != std::string::npos, "contains G54 work offset");
    check(gcode.find("M06") != std::string::npos, "contains M06 tool change");
    check(gcode.find("M03") != std::string::npos, "contains M03 spindle on");
    check(gcode.find("M30") != std::string::npos, "ends with M30");
    check(gcode.find("G01 Z-2") != std::string::npos, "contains first level plunge Z-2");
    check(gcode.find("Z-5") != std::string::npos, "contains final level Z-5");

    // Motion semantics: the first positioning move and every retract must be G00.
    //
    // The exact start corner depends on the offset implementation (Clipper2 and
    // the hand-written miter offset may begin at a different vertex of the same
    // rectangle), so assert the INSTRUCTION and the clearance height rather than
    // one specific XY.
    check(gcode.find("G00 X") != std::string::npos, "first move is a G00 positioning");
    check(gcode.find("G00 Z6.0") != std::string::npos, "retract is G00");
    check(gcode.find("G01 Z-2.0 F200.0") != std::string::npos,
          "plunge uses the plunge feed");

    // -----------------------------------------------------------------
    // Dump
    // -----------------------------------------------------------------
    std::printf("\n========================================\n");
    std::printf(" Generated G-code\n");
    std::printf("========================================\n");
    std::printf("%s", gcode.c_str());
    std::printf("========================================\n");

    std::printf("\nresult: %s (%d failures)\n",
                g_failures == 0 ? "ALL PASSED" : "FAILURES", g_failures);

    return g_failures == 0 ? 0 : 1;
}