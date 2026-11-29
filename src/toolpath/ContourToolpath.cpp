#include "toolpath/ContourToolpath.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace cam {
namespace {

// 计算顶点的 2D 法向量（指向轮廓外侧，假设轮廓为 CCW）。
// 对相邻两条边的法向量取平均后归一化；角度过大时按斜接（miter）处理，
// 并限制斜接长度，避免尖角处产生极长的偏移点。
Point2 outwardNormal(const Point2& prev, const Point2& cur, const Point2& next)
{
    const Point2 d1 = normalized(cur - prev);
    const Point2 d2 = normalized(next - cur);

    // 边的左法向量（CCW 多边形的外侧在右，这里统一取右法向的外侧方向）
    auto edgeRightNormal = [](const Point2& d) { return Point2{d.y, -d.x}; };

    const Point2 n1 = edgeRightNormal(d1);
    const Point2 n2 = edgeRightNormal(d2);

    Point2 n = normalized(n1 + n2);
    if (length(n) < 0.5)
    {
        // 180 度回折边，退化情况，直接使用前一条边的法向
        n = n1;
    }

    // 斜接长度补偿：1/cos(theta/2)
    const double cosHalf = std::max(dot(n, n1), 0.2); // 限制在 ~78 度以内
    const double miter   = 1.0 / cosHalf;
    return n * miter;
}

void appendPoint(Toolpath& path, double x, double y, double z)
{
    path.push_back(Point3{x, y, z});
}

} // namespace

// ---------------------------------------------------------------------------
// 轮廓偏置
// ---------------------------------------------------------------------------
Contour ContourToolpath::offsetContour(const Contour& contour, double distance)
{
    const Contour c = removeDuplicates(contour);
    if (c.size() < 3)
        return {};

    const std::size_t n = c.size();
    Contour out;
    out.reserve(n);

    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& prev = c[(i + n - 1) % n];
        const Point2& cur  = c[i];
        const Point2& next = c[(i + 1) % n];

        // CCW 轮廓的外法向指向右侧（顺时针为正时为左），这里统一按外侧处理
        const Point2 nrm = outwardNormal(prev, cur, next);

        // distance > 0 → 向外偏移；distance < 0 → 向内偏移
        out.push_back(cur + nrm * distance);
    }

    // 偏移后若面积反转或过小，说明形状被吃掉，判定失败
    const double area = signedArea2(out);
    if (std::fabs(area) < 1e-6 || area * signedArea2(c) <= 0.0)
        return {};

    return out;
}

namespace {

// 判断两条线段 a1-a2 与 b1-b2 是否真正相交（不含共享端点的相邻边）
bool segmentsIntersect(const Point2& a1, const Point2& a2,
                       const Point2& b1, const Point2& b2)
{
    const Point2 r = a2 - a1;
    const Point2 s = b2 - b1;
    const double denom = cross(r, s);
    if (std::fabs(denom) < 1e-12)
        return false;                       // 平行或共线，忽略

    const double t = cross(b1 - a1, s) / denom;
    const double u = cross(b1 - a1, r) / denom;

    const double tol = 1e-9;
    return (t > tol && t < 1.0 - tol && u > tol && u < 1.0 - tol);
}

} // namespace

bool ContourToolpath::offsetIsSimple(const Contour& contour)
{
    const Contour c = removeDuplicates(contour);
    const std::size_t n = c.size();
    if (n < 3)
        return false;

    for (std::size_t i = 0; i < n; ++i)
    {
        const Point2& a1 = c[i];
        const Point2& a2 = c[(i + 1) % n];

        for (std::size_t j = i + 1; j < n; ++j)
        {
            // 相邻边共享端点，跳过自身与相邻的那条
            if (j == i)
                continue;
            if (j == (i + 1) % n || i == (j + 1) % n)
                continue;

            const Point2& b1 = c[j];
            const Point2& b2 = c[(j + 1) % n];

            if (segmentsIntersect(a1, a2, b1, b2))
                return false;
        }
    }
    return true;
}

bool ContourToolpath::isUsable(const Contour& c)
{
    if (c.size() < 3)
        return false;

    for (const Point2& p : c)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y))
            return false;
    }
    return std::fabs(signedArea2(c)) > 1e-9;
}

// ---------------------------------------------------------------------------
// 刀路生成
// ---------------------------------------------------------------------------
ToolpathResult ContourToolpath::generate(const Contour&         contour,
                                         const Tool&            tool,
                                         const MachiningParams& params,
                                         TrimSide               side) const
{
    ToolpathResult result;

    // ---- 输入校验 ----
    const Contour clean = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(clean))
    {
        std::snprintf(result.error, sizeof(result.error),
                      "contour is degenerate (need >=3 distinct points)");
        return result;
    }

    if (tool.diameter <= 0.0)
    {
        std::snprintf(result.error, sizeof(result.error), "tool diameter must be > 0");
        return result;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        std::snprintf(result.error, sizeof(result.error),
                      "invalid Z range (cutDepth=%.3f, stockTopZ=%.3f, finalZ=%.3f)",
                      params.cutDepth, params.stockTopZ, params.finalZ);
        return result;
    }

    // ---- 刀具半径 + 余量 ----
    const double offsetDist = tool.radius() + params.radialAllowance;

    // 外轮廓：材料在内部，刀具中心向轮廓内偏移（负值）
    // 内轮廓：材料在外部，刀具中心向轮廓外偏移（正值）
    const double signedOffset = (side == TrimSide::Outside) ? -offsetDist : offsetDist;

    const Contour centerPath = offsetContour(clean, signedOffset);
    if (centerPath.empty())
    {
        std::snprintf(result.error, sizeof(result.error),
                      "offset collapsed the contour (tool diameter %.2f too large?)",
                      tool.diameter);
        return result;
    }

    // ---- 生成逐层刀路 ----
    // 安全高度必须高于毛坯顶面，否则刀具会在材料内部做快速移动。
    // 如果用户把 safeZ 设得低于 stockTopZ（例如顶面 10、安全高度 5），
    // 抬刀点仍然要高于材料，取两者较大值再加退刀余量。
    const double rapidZ = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;
    const Point2 start  = centerPath.front();
    const std::size_t m = centerPath.size();

    // 每层 5 个点：定位起点上方 → 下刀 → 走轮廓（含闭合回起点）→ 抬刀
    // 首层的「定位起点上方」由前一层抬刀覆盖，因此总点数为 5 * 层数 + 0。
    result.points.reserve(levels.size() * (m + 3));
    result.annotated.reserve(levels.size() * (m + 3));

    auto add = [&result](double x, double y, double z, Motion motion)
    {
        result.points.push_back(Point3{x, y, z});
        result.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    bool firstPass = true;

    for (double z : levels)
    {
        // 1) 快速移动到起点上方（首层需要；后续层已在起点上方）
        if (firstPass)
        {
            add(start.x, start.y, rapidZ, Motion::Rapid);
            firstPass = false;
        }

        // 2) 下刀到当前层
        add(start.x, start.y, z, Motion::Plunge);

        // 3) 沿轮廓走一圈（从第 1 个点开始，依次连到末尾）
        for (std::size_t i = 1; i < m; ++i)
            add(centerPath[i].x, centerPath[i].y, z, Motion::Cut);

        // 4) 回到起点闭合
        add(start.x, start.y, z, Motion::Cut);

        // 5) 抬刀回安全高度
        add(start.x, start.y, rapidZ, Motion::Rapid);
    }

    result.ok     = true;
    result.passes = static_cast<int>(levels.size());
    result.loops  = 1;
    return result;
}

// ---------------------------------------------------------------------------
// Outer contour + holes
// ---------------------------------------------------------------------------
MultiToolpathResult ContourToolpath::generateOuterAndHoles(const Contour&              outer,
                                                           const std::vector<Contour>& holes,
                                                           const Tool&                 tool,
                                                           const MachiningParams&      params) const
{
    MultiToolpathResult out;

    // Outer boundary first: the part is the material inside it.
    const ToolpathResult outerRes = generate(outer, tool, params, TrimSide::Outside);
    if (!outerRes.ok)
    {
        out.error = outerRes.error;
        return out;
    }

    out.points.insert(out.points.end(), outerRes.points.begin(), outerRes.points.end());
    out.annotated.insert(out.annotated.end(), outerRes.annotated.begin(), outerRes.annotated.end());
    out.passes   += outerRes.passes;
    out.contours  = 1;

    // Then each hole, cut from inside.
    for (const Contour& hole : holes)
    {
        const ToolpathResult holeRes = generate(hole, tool, params, TrimSide::Inside);

        if (!holeRes.ok)
        {
            // A hole smaller than the cutter cannot be machined: skip it rather
            // than aborting the whole program.
            ++out.emptyHoles;
            continue;
        }

        out.points.insert(out.points.end(), holeRes.points.begin(), holeRes.points.end());
        out.annotated.insert(out.annotated.end(), holeRes.annotated.begin(), holeRes.annotated.end());
        out.passes += holeRes.passes;
        ++out.contours;
    }

    out.ok = true;
    return out;
}

// ---------------------------------------------------------------------------
// Pocket milling: concentric offset loops
// ---------------------------------------------------------------------------

namespace {

// Sanitises the step-over ratio: 0.2 .. 1.0 of the tool diameter.
double clampStepOver(double ratio)
{
    if (!(ratio > 0.0))          // also catches NaN
        ratio = 0.7;
    if (ratio < 0.2) ratio = 0.2;
    if (ratio > 1.0) ratio = 1.0;
    return ratio;
}

} // namespace

int ContourToolpath::countPocketLoops(const Contour&         contour,
                                      const Tool&            tool,
                                      const MachiningParams& params,
                                      double                 stepOverRatio)
{
    if (tool.diameter <= 0.0)
        return 0;

    Contour cur = removeDuplicates(makeCounterClockwise(contour));
    if (cur.size() < 3)
        return 0;

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;

    int loops = 0;

    // Loop 0: finish the wall.
    cur = offsetContour(cur, -wallDist);
    if (cur.empty())
        return 0;
    ++loops;

    // Further loops: step inward until the offset collapses.
    // Guard against runaway loops for degenerate input.
    const int kMaxLoops = 5000;
    while (loops < kMaxLoops)
    {
        const Contour next = offsetContour(cur, -stepOver);
        if (next.empty())
            break;
        cur = next;
        ++loops;
    }

    return loops;
}

MultiToolpathResult ContourToolpath::generatePocket(const Contour&         contour,
                                                    const Tool&            tool,
                                                    const MachiningParams& params,
                                                    double                 stepOverRatio) const
{
    MultiToolpathResult out;

    const Contour base = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(base))
    {
        out.error = "pocket contour is degenerate (need >= 3 distinct points)";
        return out;
    }

    if (tool.diameter <= 0.0)
    {
        out.error = "tool diameter must be > 0";
        return out;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        out.error = "invalid Z range";
        return out;
    }

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;
    const double rapidZ   = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;

    // Build the concentric loops first, then emit the path.
    std::vector<Contour> loops;

    Contour cur = offsetContour(base, -wallDist);
    if (cur.empty())
    {
        out.error = "tool does not fit inside the pocket";
        return out;
    }
    loops.push_back(cur);

    const int kMaxLoops = 5000;
    while (static_cast<int>(loops.size()) < kMaxLoops)
    {
        const Contour next = offsetContour(cur, -stepOver);
        if (next.empty())
            break;
        cur = next;
        loops.push_back(cur);
    }

    // Emit the path: for every Z level, every loop.
    auto add = [&out](double x, double y, double z, Motion motion)
    {
        out.points.push_back(Point3{x, y, z});
        out.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    for (double z : levels)
    {
        for (const Contour& loop : loops)
        {
            if (loop.size() < 3)
                continue;

            const Point2 start = loop.front();
            const std::size_t m = loop.size();

            // Position above the loop start, plunge, cut the loop, retract.
            add(start.x, start.y, rapidZ, Motion::Rapid);
            add(start.x, start.y, z, Motion::Plunge);

            for (std::size_t i = 1; i < m; ++i)
                add(loop[i].x, loop[i].y, z, Motion::Cut);

            // Close the loop.
            add(start.x, start.y, z, Motion::Cut);
            add(start.x, start.y, rapidZ, Motion::Rapid);
        }
    }

    out.ok        = true;
    out.passes    = static_cast<int>(levels.size());
    out.contours  = static_cast<int>(loops.size());
    out.emptyHoles = 0;
    return out;
}

// ---------------------------------------------------------------------------
// Pocket milling that avoids islands (holes)
// ---------------------------------------------------------------------------

namespace {

// True when the point is inside any island (islands are already inflated by the
// tool radius, so this tests the cutter body, not just its centre).
bool insideAnyIsland(const Point2& p, const std::vector<Contour>& islands)
{
    for (const Contour& isl : islands)
    {
        if (pointInPolygon(p, isl))
            return true;
    }
    return false;
}

// True when the segment crosses an island boundary.
bool hitsAnyIsland(const Point2& a, const Point2& b, const std::vector<Contour>& islands)
{
    for (const Contour& isl : islands)
    {
        if (segmentHitsPolygon(a, b, isl))
            return true;
    }
    return false;
}

// Splits one closed loop into the sub-paths that stay clear of every island.
//
// The loop is walked point by point. A segment is kept while neither endpoint is
// inside an island and the segment does not cross an island boundary; otherwise
// the current sub-path is closed and a new one starts at the next clear point.
std::vector<Contour> clipLoopAgainstIslands(const Contour&              loop,
                                            const std::vector<Contour>& islands)
{
    std::vector<Contour> pieces;

    const std::size_t m = loop.size();
    if (m < 3)
        return pieces;

    if (islands.empty())
    {
        pieces.push_back(loop);
        return pieces;
    }

    Contour current;

    auto flush = [&pieces, &current]()
    {
        if (current.size() >= 3)
            pieces.push_back(current);
        current.clear();
    };

    // Walk the loop, then wrap around to close it.
    for (std::size_t step = 0; step < m; ++step)
    {
        const Point2& a = loop[step];
        const Point2& b = loop[(step + 1) % m];

        const bool aClear = !insideAnyIsland(a, islands);
        const bool bClear = !insideAnyIsland(b, islands);

        if (aClear && bClear && !hitsAnyIsland(a, b, islands))
        {
            if (current.empty())
                current.push_back(a);
            current.push_back(b);
        }
        else
        {
            // Blocked: close the run that ended at `a`.
            flush();
            if (aClear)
                current.push_back(a);
        }
    }

    flush();

    // A run that wrapped around the loop start is already contiguous, but the
    // first and last pieces may actually belong together; joining them would be
    // an optimisation, not a correctness issue, so they stay split.
    return pieces;
}

} // namespace

MultiToolpathResult ContourToolpath::generatePocketAvoiding(const Contour&              contour,
                                                            const std::vector<Contour>& islands,
                                                            const Tool&                 tool,
                                                            const MachiningParams&      params,
                                                            double                      stepOverRatio) const
{
    MultiToolpathResult out;

    const Contour base = removeDuplicates(makeCounterClockwise(contour));
    if (!isUsable(base))
    {
        out.error = "pocket contour is degenerate (need >= 3 distinct points)";
        return out;
    }

    if (tool.diameter <= 0.0)
    {
        out.error = "tool diameter must be > 0";
        return out;
    }

    const std::vector<double> levels = planZLevels(params);
    if (levels.empty())
    {
        out.error = "invalid Z range";
        return out;
    }

    const double ratio    = clampStepOver(stepOverRatio);
    const double wallDist = tool.radius() + params.radialAllowance;
    const double stepOver = tool.diameter * ratio;
    const double rapidZ   = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;

    // Inflate the islands by the tool radius: clipping against the inflated
    // shape keeps the whole cutter out, not only its centre.
    std::vector<Contour> inflatedIslands;
    inflatedIslands.reserve(islands.size());
    for (const Contour& isl : islands)
    {
        const Contour clean = removeDuplicates(makeCounterClockwise(isl));
        if (clean.size() < 3)
            continue;

        // Offsetting a CCW hole outward means a negative distance here, because
        // offsetContour() moves counter-clockwise contours inward for negative
        // values.
        Contour grown = offsetContour(clean, -tool.radius());
        if (grown.empty())
            grown = clean;   // hole smaller than the tool: use it unchanged
        inflatedIslands.push_back(grown);
    }

    // Concentric loops, then clipped against the islands.
    std::vector<Contour> pieces;

    Contour cur = offsetContour(base, -wallDist);
    if (cur.empty())
    {
        out.error = "tool does not fit inside the pocket";
        return out;
    }

    {
        const std::vector<Contour> clipped = clipLoopAgainstIslands(cur, inflatedIslands);
        pieces.insert(pieces.end(), clipped.begin(), clipped.end());
    }

    const int kMaxLoops = 5000;
    int loopCount = 1;
    while (loopCount < kMaxLoops)
    {
        const Contour next = offsetContour(cur, -stepOver);
        if (next.empty())
            break;
        cur = next;
        ++loopCount;

        const std::vector<Contour> clipped = clipLoopAgainstIslands(cur, inflatedIslands);
        pieces.insert(pieces.end(), clipped.begin(), clipped.end());
    }

    if (pieces.empty())
    {
        out.error = "every pocket loop is blocked by the islands";
        return out;
    }

    // Emit the path.
    auto add = [&out](double x, double y, double z, Motion motion)
    {
        out.points.push_back(Point3{x, y, z});
        out.annotated.push_back(PathPoint{Point3{x, y, z}, motion});
    };

    for (double z : levels)
    {
        for (const Contour& piece : pieces)
        {
            if (piece.size() < 3)
                continue;

            const Point2 start = piece.front();
            const std::size_t m = piece.size();

            add(start.x, start.y, rapidZ, Motion::Rapid);
            add(start.x, start.y, z, Motion::Plunge);

            for (std::size_t i = 1; i < m; ++i)
                add(piece[i].x, piece[i].y, z, Motion::Cut);

            // Close the sub-path back to its own start.
            add(start.x, start.y, z, Motion::Cut);
            add(start.x, start.y, rapidZ, Motion::Rapid);
        }
    }

    out.ok         = true;
    out.passes     = static_cast<int>(levels.size());
    out.contours   = static_cast<int>(pieces.size());
    out.emptyHoles = 0;
    return out;
}

} // namespace cam