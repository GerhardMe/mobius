#include "mobius/shapes/triangulate.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace mobius
{
namespace
{
// Points in doubles, so the cuts' tests are sure.
struct Point
{
    double x, y;
};

double area2(Point a, Point b, Point c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }

double loopArea2(const std::vector<int> &loop, const std::vector<Point> &pts)
{
    double a = 0.0;
    for (size_t i = 0; i < loop.size(); i++)
    {
        const Point p = pts[loop[i]], q = pts[loop[(i + 1) % loop.size()]];
        a += p.x * q.y - p.y * q.x;
    }
    return a;
}

// Whether p is inside loop (crossings of a ray to +x, even-odd).
bool inLoop(Point p, const std::vector<int> &loop, const std::vector<Point> &pts)
{
    bool in = false;
    for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
    {
        const Point a = pts[loop[i]], b = pts[loop[j]];
        if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
            in = !in;
    }
    return in;
}

// Whether m lies in the corner of a counter-clockwise polygon at v
// (between the side from prev and the side to next, inside it).
bool inCorner(Point prev, Point v, Point next, Point m)
{
    if (area2(prev, v, next) >= 0.0) // convex
        return area2(v, next, m) >= 0.0 && area2(prev, v, m) >= 0.0;
    return area2(v, next, m) >= 0.0 || area2(prev, v, m) >= 0.0;
}

// The hole (clockwise) joined into poly (counter-clockwise) by a cut from
// its rightmost corner m to the corner of poly it sees to its right: the
// side a ray from m to +x first meets, that side's corner farther right,
// unless a corner of poly turning inwards lies in the triangle between
// them (then the one of those nearest the ray's way).
void bridge(std::vector<int> &poly, const std::vector<int> &hole, const std::vector<Point> &pts)
{
    size_t mi = 0;
    for (size_t i = 1; i < hole.size(); i++)
        if (pts[hole[i]].x > pts[hole[mi]].x)
            mi = i;
    const Point m = pts[hole[mi]];
    const size_t n = poly.size();
    double bestX = INFINITY;
    long target = -1;
    for (size_t k = 0; k < n; k++)
    {
        const Point a = pts[poly[k]], b = pts[poly[(k + 1) % n]];
        if ((a.y > m.y) == (b.y > m.y) && a.y != m.y && b.y != m.y)
            continue;
        double x;
        size_t corner;
        if (a.y == b.y)
        {
            if (a.y != m.y)
                continue;
            corner = a.x < b.x ? k : (k + 1) % n;
            x = std::min(a.x, b.x);
        }
        else
        {
            x = a.x + (m.y - a.y) * (b.x - a.x) / (b.y - a.y);
            corner = a.y == m.y ? k : b.y == m.y ? (k + 1) % n : (a.x > b.x ? k : (k + 1) % n);
        }
        if (x < m.x || x >= bestX)
            continue;
        bestX = x;
        target = static_cast<long>(corner);
    }
    if (target < 0) // no side to its right (not inside poly after all): the nearest corner
    {
        double best = INFINITY;
        for (size_t k = 0; k < n; k++)
        {
            const Point p = pts[poly[k]];
            const double d = (p.x - m.x) * (p.x - m.x) + (p.y - m.y) * (p.y - m.y);
            if (d < best)
            {
                best = d;
                target = static_cast<long>(k);
            }
        }
    }
    const Point hit = {bestX, m.y}, seen = pts[poly[target]];
    if (std::isfinite(bestX) && (seen.x != hit.x || seen.y != hit.y))
    {
        // A corner turning inwards inside the triangle m, hit, seen hides
        // seen: take the one nearest the ray's way.
        const bool up = area2(m, hit, seen) > 0.0;
        double bestCos = -2.0, bestD = INFINITY;
        for (size_t k = 0; k < n; k++)
        {
            const Point p = pts[poly[k]];
            if (area2(pts[poly[(k + n - 1) % n]], p, pts[poly[(k + 1) % n]]) >= 0.0)
                continue;
            const double s1 = area2(m, hit, p), s2 = area2(hit, seen, p), s3 = area2(seen, m, p);
            if (up ? (s1 < 0.0 || s2 < 0.0 || s3 < 0.0) : (s1 > 0.0 || s2 > 0.0 || s3 > 0.0))
                continue;
            const double dx = p.x - m.x, dy = p.y - m.y, d = std::sqrt(dx * dx + dy * dy);
            if (d == 0.0)
                continue;
            const double c = dx / d;
            if (c > bestCos || (c == bestCos && d < bestD))
            {
                bestCos = c;
                bestD = d;
                target = static_cast<long>(k);
            }
        }
    }
    // Where the corner is in poly more than once (an earlier cut's), the
    // place whose corner m lies in.
    for (size_t k = 0; k < n; k++)
        if (poly[k] == poly[target] &&
            inCorner(pts[poly[(k + n - 1) % n]], pts[poly[k]], pts[poly[(k + 1) % n]], m))
        {
            target = static_cast<long>(k);
            break;
        }
    std::vector<int> joined(poly.begin(), poly.begin() + target + 1);
    for (size_t i = 0; i <= hole.size(); i++)
        joined.push_back(hole[(mi + i) % hole.size()]);
    joined.insert(joined.end(), poly.begin() + target, poly.end());
    poly = std::move(joined);
}

// Ears cut off a counter-clockwise polygon (corners as point indices; a
// cut's corners in it twice): a corner turning its way, no other corner in
// or on its triangle. Corners in a line with their neighbours from the
// start are left out (on a side: no triangle meets them there); one that
// comes into line as ears are cut waits (dropping it would leave the
// triangles cut at it already meeting a side through it: a T), and only
// where no ear is left are such dropped, then, if none is, what is left
// fanned (its sides cross).
void earClip(std::vector<int> v, const std::vector<Point> &pts, double tiny,
             std::vector<std::array<int, 3>> &out)
{
    for (size_t i = 0; v.size() > 3 && i < v.size();)
    {
        const size_t n = v.size();
        if (std::fabs(area2(pts[v[(i + n - 1) % n]], pts[v[i]], pts[v[(i + 1) % n]])) <= tiny)
            v.erase(v.begin() + static_cast<long>(i));
        else
            i++;
    }
    size_t i = 0, tries = 0;
    while (v.size() > 3)
    {
        const size_t n = v.size();
        i %= n;
        const int a = v[(i + n - 1) % n], b = v[i], c = v[(i + 1) % n];
        const Point pa = pts[a], pb = pts[b], pc = pts[c];
        const double turn = area2(pa, pb, pc);
        bool ear = turn > tiny;
        for (size_t j = 0; j < n && ear; j++)
        {
            const int k = v[j];
            if (k == a || k == b || k == c)
                continue;
            const Point p = pts[k];
            if ((p.x == pa.x && p.y == pa.y) || (p.x == pb.x && p.y == pb.y) || (p.x == pc.x && p.y == pc.y))
                continue;
            ear = !(area2(pa, pb, p) >= 0.0 && area2(pb, pc, p) >= 0.0 && area2(pc, pa, p) >= 0.0);
        }
        if (ear)
        {
            out.push_back({a, b, c});
            v.erase(v.begin() + static_cast<long>(i));
            i = i == 0 ? 0 : i - 1;
            tries = 0;
            continue;
        }
        if (++tries > n)
        {
            size_t dropped = 0;
            for (size_t k = 0; v.size() > 3 && k < v.size();)
            {
                const size_t m = v.size();
                if (std::fabs(area2(pts[v[(k + m - 1) % m]], pts[v[k]], pts[v[(k + 1) % m]])) <= tiny)
                {
                    v.erase(v.begin() + static_cast<long>(k));
                    dropped++;
                }
                else
                    k++;
            }
            if (dropped > 0)
            {
                tries = 0;
                continue;
            }
            for (size_t k = 1; k + 1 < n; k++)
                if (area2(pts[v[0]], pts[v[k]], pts[v[k + 1]]) > tiny)
                    out.push_back({v[0], v[k], v[k + 1]});
            return;
        }
        i++;
    }
    if (v.size() == 3 && area2(pts[v[0]], pts[v[1]], pts[v[2]]) > tiny)
        out.push_back({v[0], v[1], v[2]});
}

} // namespace

// ---------------------------------------------------------------------------
// triangulate — see the header.
// ---------------------------------------------------------------------------
Triangulation triangulate(const std::vector<std::vector<Vec2>> &loops, float longest)
{
    Triangulation out;
    std::vector<Point> pts;
    double lo[2] = {INFINITY, INFINITY}, hi[2] = {-INFINITY, -INFINITY};
    for (const std::vector<Vec2> &loop : loops)
        for (Vec2 p : loop)
        {
            lo[0] = std::min(lo[0], double(p.x));
            lo[1] = std::min(lo[1], double(p.y));
            hi[0] = std::max(hi[0], double(p.x));
            hi[1] = std::max(hi[1], double(p.y));
        }
    const double size = std::max(hi[0] - lo[0], hi[1] - lo[1]);
    for (const std::vector<Vec2> &loop : loops)
        out.given.push_back(std::vector<int>(loop.size(), -1));
    if (!(size > 0.0))
        return out;
    const double same = 1e-6 * size, tiny = 1e-6 * size * size; // (the drawing in floats)

    // The loops, each corner once (none on the one before, the last not
    // on the first); each given point's place among the kept (given).
    for (size_t l = 0; l < loops.size(); l++)
    {
        std::vector<int> kept, place;
        for (Vec2 p : loops[l])
        {
            const Point q = {p.x, p.y};
            if (!kept.empty())
            {
                const Point last = pts[kept.back()];
                if (std::fabs(q.x - last.x) <= same && std::fabs(q.y - last.y) <= same)
                {
                    place.push_back(static_cast<int>(kept.size()) - 1);
                    continue;
                }
            }
            place.push_back(static_cast<int>(kept.size()));
            kept.push_back(static_cast<int>(pts.size()));
            pts.push_back(q);
        }
        while (kept.size() > 1 && std::fabs(pts[kept.front()].x - pts[kept.back()].x) <= same &&
               std::fabs(pts[kept.front()].y - pts[kept.back()].y) <= same)
            kept.pop_back();
        if (kept.size() < 3 || std::fabs(loopArea2(kept, pts)) <= tiny)
        {
            pts.resize(kept.empty() ? pts.size() : static_cast<size_t>(kept.front()));
            continue;
        }
        for (size_t i = 0; i < place.size(); i++)
            out.given[l][i] = kept[place[i] < static_cast<int>(kept.size()) ? place[i] : 0];
        out.loops.push_back(kept);
    }

    // Which loop is a hole in which: how many others it lies in (even: an
    // outer loop), and the one round it a level up.
    const size_t count = out.loops.size();
    std::vector<int> depth(count, 0), parent(count, -1);
    for (size_t i = 0; i < count; i++)
        for (size_t j = 0; j < count; j++)
            if (j != i && inLoop(pts[out.loops[i][0]], out.loops[j], pts))
                depth[i]++;
    for (size_t i = 0; i < count; i++)
    {
        if (depth[i] % 2 == 0)
            continue;
        double smallest = INFINITY;
        for (size_t j = 0; j < count; j++)
            if (j != i && depth[j] == depth[i] - 1 && inLoop(pts[out.loops[i][0]], out.loops[j], pts))
            {
                const double a = std::fabs(loopArea2(out.loops[j], pts));
                if (a < smallest)
                {
                    smallest = a;
                    parent[i] = static_cast<int>(j);
                }
            }
    }
    for (size_t o = 0; o < count; o++)
    {
        if (depth[o] % 2 != 0 && parent[o] >= 0)
            continue;
        std::vector<int> poly = out.loops[o];
        if (loopArea2(poly, pts) < 0.0)
            std::reverse(poly.begin(), poly.end());
        std::vector<std::vector<int>> holes;
        for (size_t h = 0; h < count; h++)
            if (parent[h] == static_cast<int>(o))
            {
                holes.push_back(out.loops[h]);
                if (loopArea2(holes.back(), pts) > 0.0)
                    std::reverse(holes.back().begin(), holes.back().end());
            }
        auto right = [&](const std::vector<int> &l) {
            double x = -INFINITY;
            for (int k : l)
                x = std::max(x, pts[k].x);
            return x;
        };
        std::sort(holes.begin(), holes.end(),
                  [&](const std::vector<int> &a, const std::vector<int> &b) { return right(a) > right(b); });
        for (const std::vector<int> &hole : holes)
            bridge(poly, hole, pts);
        earClip(poly, pts, tiny, out.triangles);
    }

    // Sides longer than `longest` split in half, each triangle by those of
    // its sides that are (one: in two; two: in three, the four-sided rest
    // by its shorter diagonal; three: in four), until none is.
    std::map<std::pair<int, int>, int> halves;
    auto key = [](int a, int b) { return a < b ? std::make_pair(a, b) : std::make_pair(b, a); };
    auto dist = [&](int a, int b) { return std::hypot(pts[a].x - pts[b].x, pts[a].y - pts[b].y); };
    for (int round = 0; longest > 0.0f && round < 64; round++)
    {
        std::map<std::pair<int, int>, int> split;
        for (const std::array<int, 3> &t : out.triangles)
            for (int s = 0; s < 3; s++)
            {
                const int a = t[s], b = t[(s + 1) % 3];
                if (dist(a, b) > longest && !split.count(key(a, b)))
                {
                    split[key(a, b)] = static_cast<int>(pts.size());
                    pts.push_back({0.5 * (pts[a].x + pts[b].x), 0.5 * (pts[a].y + pts[b].y)});
                }
            }
        if (split.empty())
            break;
        halves.insert(split.begin(), split.end());
        std::vector<std::array<int, 3>> next;
        for (std::array<int, 3> t : out.triangles)
        {
            int halved[3], marked = 0;
            for (int s = 0; s < 3; s++)
            {
                const auto h = split.find(key(t[s], t[(s + 1) % 3]));
                halved[s] = h == split.end() ? -1 : h->second;
                marked += halved[s] >= 0;
            }
            if (marked == 0)
                next.push_back(t);
            else if (marked == 3)
            {
                const int m = halved[0], n = halved[1], o = halved[2];
                next.push_back({t[0], m, o});
                next.push_back({m, t[1], n});
                next.push_back({o, n, t[2]});
                next.push_back({m, n, o});
            }
            else
            {
                // Turned so side 0 (a to b) is halved, and with two, side 1 too.
                int r = 0;
                if (marked == 1)
                    while (halved[r] < 0)
                        r++;
                else
                    while (halved[r] < 0 || halved[(r + 1) % 3] < 0)
                        r++;
                const int a = t[r], b = t[(r + 1) % 3], c = t[(r + 2) % 3], m = halved[r];
                if (marked == 1)
                {
                    next.push_back({a, m, c});
                    next.push_back({m, b, c});
                }
                else
                {
                    const int n = halved[(r + 1) % 3];
                    next.push_back({m, b, n});
                    if (dist(a, n) < dist(m, c))
                    {
                        next.push_back({a, m, n});
                        next.push_back({a, n, c});
                    }
                    else
                    {
                        next.push_back({a, m, c});
                        next.push_back({m, n, c});
                    }
                }
            }
        }
        out.triangles = std::move(next);
    }

    // The loops with their sides' halves in them.
    for (std::vector<int> &loop : out.loops)
    {
        std::vector<int> full;
        auto walk = [&](auto &&self, int a, int b) -> void {
            const auto h = halves.find(key(a, b));
            if (h == halves.end())
            {
                full.push_back(a);
                return;
            }
            self(self, a, h->second);
            self(self, h->second, b);
        };
        for (size_t i = 0; i < loop.size(); i++)
            walk(walk, loop[i], loop[(i + 1) % loop.size()]);
        loop = std::move(full);
    }
    for (const Point &p : pts)
        out.points.push_back({static_cast<float>(p.x), static_cast<float>(p.y)});
    return out;
}

} // namespace mobius
