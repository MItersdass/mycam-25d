#include "geometry/ContourExtractor.h"

#include <algorithm>
#include <cmath>

namespace cam {

ContourSelection ContourExtractor::select(const StepImportResult& imported,
                                          double minHoleArea)
{
    ContourSelection sel;

    if (!imported.ok)
    {
        sel.error = imported.error.empty() ? "import failed" : imported.error;
        return sel;
    }

    // Largest outer loop wins.
    const ContourLoop* bestOuter = nullptr;
    for (const ContourLoop& loop : imported.loops)
    {
        if (!loop.isOuter)
            continue;
        if (!bestOuter || loop.area > bestOuter->area)
            bestOuter = &loop;
    }

    if (!bestOuter || bestOuter->points.size() < 3)
    {
        sel.error = "import produced no usable outer contour";
        return sel;
    }

    sel.outer = makeCounterClockwise(bestOuter->points);

    // Holes: keep the ones big enough to matter, all CCW.
    for (const ContourLoop& loop : imported.loops)
    {
        if (loop.isOuter)
            continue;
        if (loop.area < minHoleArea)
            continue;
        if (loop.points.size() < 3)
            continue;

        sel.holes.push_back(makeCounterClockwise(loop.points));
    }

    // Biggest hole first, so a UI list is stable between runs.
    std::stable_sort(sel.holes.begin(), sel.holes.end(),
                     [](const Contour& a, const Contour& b)
                     { return std::fabs(signedArea2(a)) > std::fabs(signedArea2(b)); });

    sel.ok = true;
    return sel;
}

} // namespace cam