#include "mobius/shapes/laid_shapes.hpp"
#include "mobius/shapes/laid_cache.hpp"
#include <glm/geometric.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace mobius
{
bool LaidShapes::add(const std::string &path, const std::string &file, const Surface::Place &place, float rotation,
                     float scale)
{
    Object object;
    object.file = file;
    object.place = place;
    if (!object.shape.load(path, rotation, scale))
        return false;
    objects.push_back(std::move(object));
    return true;
}

void LaidShapes::add(const SvgShape &shape, const std::string &file, const Surface::Place &place)
{
    Object object;
    object.file = file;
    object.place = place;
    object.shape = shape;
    objects.push_back(std::move(object));
}

namespace
{
// ---------------------------------------------------------------------------
// layObject — the corners walked to from the anchor (or as given); per outline each
// corner's path to the next (aim from it); per closed outline its fill.
// The checks: one more aim from the anchor to every corner (a corner
// walked to lies at its offset's length along the surface, so the way aim
// finds should be as long), and each fill's area in 3D.
// ---------------------------------------------------------------------------
double layObject(const Surface &surface, LaidShapes::Object &object)
{
    std::vector<std::vector<std::array<Surface::Place, 3>>> &fills = object.fills;
    const auto t0 = std::chrono::steady_clock::now();
    glm::vec3 x, y;
    surface.frame(object.place, x, y);
    int stopped = 0;
    std::vector<float> offsets;
    object.cornerStart.clear();
    object.corners.clear();
    object.sides.clear();
    fills.clear();
    object.fillRatio.clear();
    object.worstCorner = 0.0f;
    size_t points = 0;
    for (const SvgShape::Outline &o : object.shape.outlines)
        points += o.points.size();
    const bool given = !object.given.empty() && object.given.size() == points;
    for (const SvgShape::Outline &o : object.shape.outlines)
    {
        object.cornerStart.push_back(object.corners.size());
        for (Vec2 p : o.points)
        {
            Surface::Place at;
            if (given)
                at = object.given[object.corners.size()];
            else if (!surface.walk(object.place, x * p.x + y * p.y, at))
                stopped++;
            object.corners.push_back(at);
            offsets.push_back(p.length());
        }
    }
    object.cornerStart.push_back(object.corners.size());

    std::vector<glm::vec3> ways;
    if (!given) // a placed corner's way from the anchor need not be its offset
    {
        surface.aim(object.place, object.corners, ways, nullptr);
        for (size_t i = 0; i < ways.size(); i++)
            object.worstCorner = std::max(object.worstCorner, std::fabs(glm::length(ways[i]) - offsets[i]));
    }

    for (size_t k = 0; k < object.shape.outlines.size(); k++)
    {
        const SvgShape::Outline &o = object.shape.outlines[k];
        const size_t begin = object.cornerStart[k], n = object.cornerStart[k + 1] - begin;
        std::vector<Surface::Place> boundary;
        for (size_t i = 0; i < n; i++)
        {
            std::vector<std::vector<Surface::Place>> paths;
            if (o.closed || i + 1 < n)
            {
                surface.aim(object.corners[begin + i], {object.corners[begin + (i + 1) % n]}, ways, &paths);
                object.sides.push_back(paths[0]);
            }
            else
                object.sides.push_back({});
            boundary.insert(boundary.end(), object.sides.back().begin(), object.sides.back().end());
        }
        fills.emplace_back();
        if (!o.closed)
            continue;
        if (o.hollow)
        {
            object.fillRatio.push_back(0.0f);
            continue;
        }
        const float drawn = 0.5f * std::fabs(o.area2());
        surface.fillRegion(object.corners[begin], boundary, fills.back());
        float area = 0.0f;
        for (const std::array<Surface::Place, 3> &p : fills.back())
        {
            const glm::vec3 a = surface.position(p[0]), b = surface.position(p[1]), c = surface.position(p[2]);
            area += 0.5f * glm::length(glm::cross(b - a, c - a));
        }
        object.fillRatio.push_back(drawn > 0.0f ? area / drawn : 0.0f);
    }
    if (stopped)
        printf("  %s: %d corners stopped at an open edge\n", object.file.c_str(), stopped);
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// What an object came to: its corners' worst error and its fills' areas
// over their drawn areas; the time laying it took (where it was laid).
void report(const LaidShapes::Object &object, double ms)
{
    printf("  %s: %zu outlines, %zu corners, worst corner %.2f off, fills", object.file.c_str(),
           object.shape.outlines.size(), object.corners.size(), object.worstCorner);
    for (float r : object.fillRatio)
        printf(r > 0.0f ? " %.3f" : " hollow", r);
    printf(ms >= 0.0 ? " of drawn; laid in %.0f ms\n" : " of drawn\n", ms);
}
} // namespace

// ---------------------------------------------------------------------------
// lay — see the header. The pieces filed by triangle, dropping slivers (a
// piece thinner than SLIVER of its longest side, in the triangle's
// weights: clipping along the triangles' sides leaves them, and one lying
// along a side took the pixels on it, painting long lines past the shape).
// The walls: each side's stretches between its path's points, each in the
// one triangle holding both its ends (a point where the path crosses an
// edge may be filed under either triangle it meets there, so it is put
// into the other where need be, or into a neighbour holding both).
// ---------------------------------------------------------------------------
void LaidShapes::lay(const Surface &surface, SurfaceWalls &walls, const std::string &cachePath, uint64_t hash)
{
    static constexpr float SLIVER = 1e-5f;
    const size_t triangleCount = surface.triangles.size();
    std::vector<std::vector<Piece>> piecesBy(triangleCount);
    std::vector<std::vector<SurfaceWalls::Wall>> wallsBy(triangleCount);
    for (size_t t = 0; t + 1 < walls.start.size(); t++)
        wallsBy[t].assign(walls.walls.begin() + walls.start[t], walls.walls.begin() + walls.start[t + 1]);
    colours.assign(1, {});
    size_t lost = 0;
    const bool cached = !cachePath.empty() && readLaidCache(cachePath, hash, objects);
    if (cached)
    {
        printf("  Laid-out objects read from %s\n", cachePath.c_str());
        for (const Object &object : objects)
            report(object, -1.0);
    }
    else
    {
        for (Object &object : objects)
            report(object, layObject(surface, object));
        if (!cachePath.empty())
            printf(writeLaidCache(cachePath, hash, objects) ? "  Laid-out objects written to %s\n"
                                                            : "  Could not write %s\n",
                   cachePath.c_str());
    }
    for (Object &object : objects)
    {
        const std::vector<std::vector<std::array<Surface::Place, 3>>> &fills = object.fills;
        for (size_t k = 0; k < object.shape.outlines.size(); k++)
        {
            const int shape = static_cast<int>(colours.size());
            colours.push_back(object.shape.outlines[k].colour);
            for (const std::array<Surface::Place, 3> &p : fills[k])
            {
                const Vec2 a = {p[0].w1, p[0].w2}, b = {p[1].w1, p[1].w2}, c = {p[2].w1, p[2].w2};
                const float area2 = std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
                const float longest = std::sqrt(std::max({(b - a).lengthSq(), (c - a).lengthSq(), (c - b).lengthSq()}));
                if (longest > 0.0f && area2 > SLIVER * longest)
                    piecesBy[p[0].triangle].push_back({a, b, c, shape});
            }
            for (size_t i = object.cornerStart[k]; i < object.cornerStart[k + 1]; i++)
            {
                const std::vector<Surface::Place> &side = object.sides[i];
                for (size_t j = 1; j < side.size(); j++)
                {
                    const Surface::Place &p = side[j - 1], &q = side[j];
                    Surface::Place a, b;
                    int tri = -1;
                    if (surface.placeIn(q, p.triangle, b))
                    {
                        tri = p.triangle;
                        a = p;
                    }
                    else if (surface.placeIn(p, q.triangle, a))
                    {
                        tri = q.triangle;
                        b = q;
                    }
                    else
                        for (int n : surface.neighbours[p.triangle])
                            if (n >= 0 && surface.placeIn(p, n, a) && surface.placeIn(q, n, b))
                            {
                                tri = n;
                                break;
                            }
                    if (tri < 0)
                    {
                        lost++;
                        continue;
                    }
                    const Vec2 wa = {a.w1, a.w2}, wb = {b.w1, b.w2};
                    if ((wb - wa).lengthSq() >= 1e-12f) // no length: the path only touches the triangle
                        wallsBy[tri].push_back({wa, wb, shape});
                }
            }
        }
    }
    pieceStart.assign(triangleCount + 1, 0);
    pieces.clear();
    for (size_t t = 0; t < triangleCount; t++)
    {
        pieces.insert(pieces.end(), piecesBy[t].begin(), piecesBy[t].end());
        pieceStart[t + 1] = static_cast<int>(pieces.size());
    }
    walls.set(wallsBy);
    printf("  %zu objects laid: %zu fill pieces, %zu wall pieces%s\n", objects.size(), pieces.size(),
           walls.walls.size(), lost ? (" (" + std::to_string(lost) + " stretches found no triangle)").c_str() : "");
}

} // namespace mobius
