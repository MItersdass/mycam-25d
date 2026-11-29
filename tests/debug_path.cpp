// Debug: dump the annotated toolpath for a plate with a hole so we can see
// exactly where the rapid/cut boundary falls.

#include <cstdio>

#include "model/Tool.h"
#include "toolpath/ContourToolpath.h"

using namespace cam;

int main()
{
    // Outer rectangle 100 x 60 (CCW).
    const Contour outer{
        Point2{0, 0}, Point2{100, 0}, Point2{100, 60}, Point2{0, 60}
    };

    // One hole: a circle of radius 10 at (50, 30), 16 segments (CCW).
    Contour hole;
    const double cx = 50.0, cy = 30.0, r = 10.0;
    const int n = 16;
    for (int i = 0; i < n; ++i)
    {
        const double a = 2.0 * 3.14159265358979 * i / n;
        hole.push_back(Point2{cx + r * std::cos(a), cy + r * std::sin(a)});
    }

    Tool tool;
    tool.diameter = 6.0;

    MachiningParams params;
    params.stockTopZ = 10.0;
    params.finalZ    = 0.0;
    params.cutDepth  = 2.0;

    ContourToolpath gen;
    const MultiToolpathResult res = gen.generateOuterAndHoles(outer, {hole}, tool, params);

    std::printf("ok=%d contours=%d passes=%d points=%zu\n",
                res.ok, res.contours, res.passes, res.points.size());
    std::printf("\n=== annotated path ===\n");
    std::printf("%4s %-8s %8s %8s %8s   (from prev)\n", "i", "motion", "X", "Y", "Z");

    for (std::size_t i = 0; i < res.annotated.size(); ++i)
    {
        const PathPoint& pp = res.annotated[i];
        const char* m = (pp.motion == Motion::Rapid)  ? "Rapid"
                      : (pp.motion == Motion::Plunge) ? "Plunge"
                                                      : "Cut";

        double dx = 0, dy = 0;
        if (i > 0)
        {
            dx = pp.pos.x - res.annotated[i - 1].pos.x;
            dy = pp.pos.y - res.annotated[i - 1].pos.y;
        }

        std::printf("%4zu %-8s %8.3f %8.3f %8.3f   dXY=%.3f\n",
                    i, m, pp.pos.x, pp.pos.y, pp.pos.z, std::hypot(dx, dy));
    }

    return 0;
}