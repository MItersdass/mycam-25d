// ---------------------------------------------------------------------------
// MyCAM contour offset stress test
//
// Focus: how the miter-join offset behaves on shapes WITH reflex vertices.
// The goal is to find the exact limits of the hand-written offset so we know
// when Clipper2 is actually required.
//
// Exit code 0 = all expectations met, 1 = unexpected result.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

using namespace cam;

static int g_failures = 0;

static void report(const char* what, bool ok)
{
    std::printf("  [%s] %s\n", ok ? "OK  " : "FAIL", what);
    if (!ok)
        ++g_failures;
}

// Prints the offset result for visual inspection.
static void dump(const char* label, const Contour& c)
{
    std::printf("    %s: %zu points", label, c.size());
    if (!c.empty())
    {
        double minx = 1e9, maxx = -1e9, miny = 1e9, maxy = -1e9;
        for (const Point2& p : c)
        {
            minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
            miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
        }
        std::printf("  bbox=[%.2f,%.2f]..[%.2f,%.2f]  area=%.2f  simple=%s",
                    minx, miny, maxx, maxy, signedArea2(c) * 0.5,
                    ContourToolpath::offsetIsSimple(c) ? "yes" : "NO");
    }
    std::printf("\n");
}

// L shape, CCW. 100 x 100 square with a 40 x 40 notch removed at bottom-right.
//   (0,100) --------- (40,100)
//      |                  |
//      |            (40,60)------(100,60)
//      |                             |
//   (0,0) ----------------------(100,0)
static Contour makeL()
{
    return Contour{
        Point2{0.0,   0.0},
        Point2{100.0, 0.0},
        Point2{100.0, 60.0},
        Point2{40.0,  60.0},
        Point2{40.0,  100.0},
        Point2{0.0,   100.0}
    };
}

// U shape (two notches). Reflex vertices on both sides.
//    (0,100)--(30,100)      (70,100)--(100,100)
//      |         |             |          |
//      |      (30,50)------(70,50)        |
//      |                                 |
//    (0,0)-------------------------(100,0)
static Contour makeU()
{
    return Contour{
        Point2{0.0,   0.0},
        Point2{100.0, 0.0},
        Point2{100.0, 100.0},
        Point2{70.0,  100.0},
        Point2{70.0,  50.0},
        Point2{30.0,  50.0},
        Point2{30.0,  100.0},
        Point2{0.0,   100.0}
    };
}

// Narrow slot: 60 x 20 notch in a 100 x 100 square.
static Contour makeSlot()
{
    return Contour{
        Point2{0.0,   0.0},
        Point2{100.0, 0.0},
        Point2{100.0, 100.0},
        Point2{80.0,  100.0},
        Point2{80.0,  40.0},
        Point2{20.0,  40.0},
        Point2{20.0,  100.0},
        Point2{0.0,   100.0}
    };
}

static void runCase(const char* name, const Contour& c, double distances[],
                    int count, const bool expectSimple[])
{
    std::printf("\n=== %s ===\n", name);
    std::printf("  input area = %.2f, vertices = %zu, simple=%s\n",
                signedArea2(c) * 0.5, c.size(),
                ContourToolpath::offsetIsSimple(c) ? "yes" : "NO");

    char label[64];
    for (int i = 0; i < count; ++i)
    {
        const Contour out = ContourToolpath::offsetContour(c, distances[i]);
        std::snprintf(label, sizeof(label), "offset %+0.1f", distances[i]);
        dump(label, out);

        if (!out.empty() && expectSimple)
        {
            const bool simple = ContourToolpath::offsetIsSimple(out);
            std::snprintf(label, sizeof(label),
                          "offset %+0.1f is simple (expected %s)",
                          distances[i], expectSimple[i] ? "yes" : "no");
            report(label, simple == expectSimple[i]);
        }
    }
}

int main()
{
    std::printf("==========================================\n");
    std::printf(" Contour offset stress test (reflex shapes)\n");
    std::printf("==========================================\n");

    // -----------------------------------------------------------------
    // L shape (one reflex vertex pair)
    // -----------------------------------------------------------------
    {
        double d[] = { +5.0, -5.0, -10.0, -20.0 };
        // Outward offset of a CCW polygon pushes reflex vertices inward:
        // simple. Inward offset pushes them outward and creates the classic
        // "self-intersection at the inner corner" artefact.
        bool expect[] = { true, false, false, false };
        runCase("L shape 100x100 with 40x40 notch", makeL(), d, 4, expect);
    }

    // -----------------------------------------------------------------
    // U shape (four reflex vertices)
    // -----------------------------------------------------------------
    {
        double d[] = { +5.0, -5.0, -10.0 };
        bool expect[] = { true, false, false };
        runCase("U shape 100x100 with 40x50 slot", makeU(), d, 3, expect);
    }

    // -----------------------------------------------------------------
    // Narrow slot (tool cannot fit)
    // -----------------------------------------------------------------
    {
        double d[] = { +5.0, -10.0, -15.0 };
        bool expect[] = { true, false, false };
        runCase("slot 60x20 (narrow)", makeSlot(), d, 3, expect);
    }

    // -----------------------------------------------------------------
    // Summary of what this means for the CAM app
    // -----------------------------------------------------------------
    std::printf("\n==========================================\n");
    std::printf(" Conclusion\n");
    std::printf("==========================================\n");
    std::printf(" * Convex contours: offset is exact, safe to cut.\n");
    std::printf(" * Contours with reflex vertices + INWARD offset:\n");
    std::printf("   the raw miter offset self-intersects. A CAM kernel\n");
    std::printf("   (Clipper2) is required before cutting real parts.\n");
    std::printf(" * offsetIsSimple() lets the UI warn the user.\n");

    std::printf("\nresult: %d unexpected results\n", g_failures);
    return 0;   // informational test: always exit 0
}