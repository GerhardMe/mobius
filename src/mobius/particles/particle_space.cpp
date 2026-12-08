#include "mobius/particles/particle_space.hpp"
#include "mobius/surface/surface_ray.hpp"
#include <glm/geometric.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <unordered_map>

namespace mobius
{
// ---------------------------------------------------------------------------
// SurfaceParticleSpace — see the header: the surface copied into its cells
// (MeshCell), each chart's frame in 3D as Surface::buildCharts makes the
// charts: x along corner 0 to 1, y the outward normal crossed with x.
// ---------------------------------------------------------------------------
SurfaceParticleSpace::SurfaceParticleSpace(const Surface &surface, const SurfaceWalls &walls)
    : ParticleSpace(false), walls(walls)
{
    static std::atomic<unsigned> made{0};
    serial = ++made;
    cells.resize(surface.triangles.size());
    float edges = 0.0f;
    for (size_t t = 0; t < surface.triangles.size(); t++)
    {
        const std::array<int, 3> &v = surface.triangles[t];
        const glm::vec3 o = surface.positions[v[0]];
        const glm::vec3 e1 = surface.positions[v[1]] - o, e2 = surface.positions[v[2]] - o;
        const float l1 = glm::length(e1);
        const glm::vec3 x = l1 > 0.0f ? e1 / l1 : glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 n = glm::cross(e1, e2);
        const float ln = glm::length(n);
        const glm::vec3 y = ln > 0.0f ? glm::cross(n / ln, x) : glm::vec3(0.0f, 1.0f, 0.0f);
        edges += l1 + glm::length(e2) + glm::length(surface.positions[v[2]] - surface.positions[v[1]]);
        const Surface::Chart &chart = surface.charts[t];
        const Vec2 c1 = chart.corner[1], c2 = chart.corner[2];
        const float det = c1.x * c2.y - c1.y * c2.x;
        MeshCell &cell = cells[t];
        cell.corner = chart.corner;
        cell.turnCos = chart.turnCos;
        cell.turnSin = chart.turnSin;
        cell.shift = chart.shift;
        cell.twin = chart.twin;
        cell.neighbours = surface.neighbours[t];
        cell.origin = o;
        cell.x = x;
        cell.y = y;
        cell.inverseDet = std::fabs(det) > 1e-12f ? 1.0f / det : 0.0f;
    }
    meanEdge = surface.triangles.empty() ? 0.0f : edges / static_cast<float>(3 * surface.triangles.size());
    std::vector<glm::vec3> vertexNormal(surface.positions.size(), glm::vec3(0.0f));
    for (const std::array<int, 3> &v : surface.triangles)
    {
        const glm::vec3 n = glm::cross(surface.positions[v[1]] - surface.positions[v[0]],
                                       surface.positions[v[2]] - surface.positions[v[0]]); // its length twice the area
        for (int k : v)
            vertexNormal[k] += n;
    }
    cornerNormals.resize(surface.triangles.size());
    for (size_t t = 0; t < surface.triangles.size(); t++)
        for (int k = 0; k < 3; k++)
        {
            const glm::vec3 n = vertexNormal[surface.triangles[t][k]];
            const float l = glm::length(n);
            cornerNormals[t][k] = l > 0.0f ? n / l : glm::cross(cells[t].x, cells[t].y);
        }
}

// ---------------------------------------------------------------------------
// smoothNormal — see the header.
// ---------------------------------------------------------------------------
glm::vec3 SurfaceParticleSpace::smoothNormal(SpacePoint p) const
{
    const MeshCell &f = cells[p.cell];
    const Vec2 c1 = f.corner[1], c2 = f.corner[2];
    const float w1 = (p.p.x * c2.y - p.p.y * c2.x) * f.inverseDet, w2 = (c1.x * p.p.y - c1.y * p.p.x) * f.inverseDet;
    const std::array<glm::vec3, 3> &n = cornerNormals[p.cell];
    const glm::vec3 blend = n[0] * (1.0f - w1 - w2) + n[1] * w1 + n[2] * w2;
    const float l = glm::length(blend);
    return l > 0.0f ? blend / l : glm::cross(f.x, f.y);
}

SpacePoint SurfaceParticleSpace::move(SpacePoint from, Vec2 v, Vec2 *carry) const
{
    // Most moves (a substep's, a correction's) are a hair long and end in
    // the triangle they start in: no walk.
    const MeshCell &f = cells[from.cell];
    const Vec2 to = from.p + v;
    const Vec2 c1 = f.corner[1], c2 = f.corner[2];
    const float w1 = (to.x * c2.y - to.y * c2.x) * f.inverseDet, w2 = (c1.x * to.y - c1.y * to.x) * f.inverseDet;
    static constexpr float INSIDE = 1e-6f;
    if (w1 > INSIDE && w2 > INSIDE && 1.0f - w1 - w2 > INSIDE)
        return {from.cell, to};
    const float length = v.length();
    if (length <= 0.0f)
        return from;
    int triangle = from.cell;
    const Vec2 start = v * (1.0f / length);
    Vec2 point = from.p, dir = start;
    // A point a hair outside its triangle (a walk through a corner ends
    // there, within the side's slack) is put back inside it first: a walk
    // from outside finds no side to leave by and stays, and so did a shape
    // whose middle came to rest on a mesh vertex.
    const float w0 = (from.p.x * c2.y - from.p.y * c2.x) * f.inverseDet,
                w3 = (c1.x * from.p.y - c1.y * from.p.x) * f.inverseDet;
    if (w0 < 0.0f || w3 < 0.0f || 1.0f - w0 - w3 < 0.0f)
    {
        float a1 = std::max(w0, INSIDE), a2 = std::max(w3, INSIDE), a0 = std::max(1.0f - w0 - w3, INSIDE);
        const float sum = a0 + a1 + a2;
        point = c1 * (a1 / sum) + c2 * (a2 / sum);
    }
    walkSurfaceRay(walked(), triangle, point, dir, length, [](int, Vec2, Vec2, float, float) { return false; });
    if (carry && triangle != from.cell)
    {
        const float c = start.dot(dir), s = start.x * dir.y - start.y * dir.x;
        *carry = {c * carry->x - s * carry->y, s * carry->x + c * carry->y};
    }
    return {triangle, point};
}

Vec2 SurfaceParticleSpace::between(SpacePoint a, SpacePoint b) const
{
    if (a.cell == b.cell)
        return b.p - a.p;
    const MeshCell &chart = cells[a.cell];
    for (int k = 0; k < 3; k++)
        if (cells[a.cell].neighbours[k] == b.cell && chart.twin[k] >= 0)
        {
            // Across side k: a's chart to b's is turn then shift; back is
            // the shift taken off, then the turn undone.
            const Vec2 q = b.p - chart.shift[k];
            const float c = chart.turnCos[k], s = chart.turnSin[k];
            return Vec2{c * q.x + s * q.y, -s * q.x + c * q.y} - a.p;
        }
    Vec2 turn;
    return between(a, b, turn);
}

// ---------------------------------------------------------------------------
// unfold — see the header. Each triangle reached laid beside the one it was
// reached from: its chart into that one's (the shared side's turn undone,
// its shift taken off), then on into from's. The search's queue and its
// marks (a number per triangle, the search's own: none to clear) are kept
// per thread between searches: allocated and hashed afresh each time, a
// search was mostly malloc and a hash map's inserts (a body flung apart
// asked thousands a step, each up to UNFOLD_MOST triangles).
// ---------------------------------------------------------------------------
bool SurfaceParticleSpace::unfold(int from, int to, Unfold &out) const
{
    struct Laid
    {
        int triangle;
        Unfold into; // its chart into from's
    };
    struct Kept
    {
        unsigned owner = 0;
        std::unordered_map<uint64_t, Unfold> found;
        std::vector<Laid> queue;
        std::vector<unsigned> mark; // per triangle: the search that reached it
        unsigned search = 0;
    };
    thread_local Kept kept;
    if (kept.owner != serial || kept.found.size() > 4000000)
    {
        kept.owner = serial;
        kept.found.clear();
    }
    const uint64_t key = (static_cast<uint64_t>(from) << 32) | static_cast<uint32_t>(to);
    const auto hit = kept.found.find(key);
    if (hit != kept.found.end())
    {
        out = hit->second;
        return out.c != 0.0f || out.s != 0.0f;
    }
    if (kept.mark.size() != cells.size() || ++kept.search == 0)
    {
        kept.mark.assign(cells.size(), 0);
        kept.search = 1;
    }
    const unsigned search = kept.search;
    std::vector<Laid> &queue = kept.queue;
    queue.clear();
    queue.push_back({from, Unfold{}});
    kept.mark[from] = search;
    Unfold found{0.0f, 0.0f, {0.0f, 0.0f}}; // none: no turn
    for (size_t head = 0; head < queue.size() && queue.size() < static_cast<size_t>(UNFOLD_MOST); head++)
    {
        const Laid u = queue[head];
        const MeshCell &chart = cells[u.triangle];
        for (int k = 0; k < 3; k++)
        {
            const int n = cells[u.triangle].neighbours[k];
            if (n < 0 || chart.twin[k] < 0 || kept.mark[n] == search)
                continue;
            kept.mark[n] = search;
            const float c = chart.turnCos[k], sn = chart.turnSin[k];
            Laid next;
            next.triangle = n;
            next.into.c = u.into.c * c + u.into.s * sn;
            next.into.s = u.into.s * c - u.into.c * sn;
            const Vec2 back = {-(c * chart.shift[k].x + sn * chart.shift[k].y),
                               -(-sn * chart.shift[k].x + c * chart.shift[k].y)};
            next.into.shift = Vec2{u.into.c * back.x - u.into.s * back.y, u.into.s * back.x + u.into.c * back.y} +
                              u.into.shift;
            if (n == to)
            {
                found = next.into;
                head = queue.size();
                break;
            }
            queue.push_back(next);
        }
    }
    kept.found[key] = found;
    out = found;
    return found.c != 0.0f || found.s != 0.0f;
}

Vec2 SurfaceParticleSpace::between(SpacePoint a, SpacePoint b, Vec2 &turn) const
{
    turn = {1.0f, 0.0f};
    if (a.cell == b.cell)
        return b.p - a.p;
    const MeshCell &chart = cells[a.cell];
    for (int k = 0; k < 3; k++)
        if (cells[a.cell].neighbours[k] == b.cell && chart.twin[k] >= 0)
        {
            const Vec2 q = b.p - chart.shift[k];
            const float c = chart.turnCos[k], s = chart.turnSin[k];
            turn = {c, s};
            return Vec2{c * q.x + s * q.y, -s * q.x + c * q.y} - a.p;
        }
    // Farther: unfolded through the triangles between.
    Unfold u;
    if (unfold(a.cell, b.cell, u))
    {
        turn = {u.c, -u.s}; // a's chart into b's: the unfolding's turn undone
        return Vec2{u.c * b.p.x - u.s * b.p.y, u.s * b.p.x + u.c * b.p.y} + u.shift - a.p;
    }
    return farBetween(a, b, turn);
}

// ---------------------------------------------------------------------------
// farBetween — see the header: a's x axis laid into b's plane gives the
// turn, the 3D offset laid into a's plane the way.
// ---------------------------------------------------------------------------
Vec2 SurfaceParticleSpace::farBetween(SpacePoint a, SpacePoint b, Vec2 &turn) const
{
    turn = {1.0f, 0.0f};
    const MeshCell &fa = cells[a.cell], &fb = cells[b.cell];
    const Vec2 x = {glm::dot(fa.x, fb.x), glm::dot(fa.x, fb.y)};
    const float lx = x.length();
    if (lx > 1e-6f)
        turn = x * (1.0f / lx);
    const glm::vec3 d = position(b) - position(a);
    const Vec2 flat = {glm::dot(d, fa.x), glm::dot(d, fa.y)};
    const float laid = flat.length(), chord = glm::length(d);
    return laid > 1e-9f ? flat * (chord / laid) : flat;
}

// ---------------------------------------------------------------------------
// link, between from a link — see the header. The same numbers, in the same
// order, as between(a, b, turn) finds them: the same way and turn to the
// bit. (Composing a side's step onto the link as a particle crosses it,
// instead of searching, was tried: the links then follow the way the two
// particles went, and once a cone point passes between them that is the
// long way round it; through the throat, where triangles are a unit wide
// and joins four, a rigid lattice went from 39,200 to 155,000 in energy.
// The search's shortest way, the same for a pair of triangles every time,
// is the right one.)
// ---------------------------------------------------------------------------
void SurfaceParticleSpace::link(ChartLink &l, int from, int to) const
{
    l.from = from;
    l.to = to;
    if (from == to)
    {
        l.kind = ChartLink::Same;
        return;
    }
    const MeshCell &chart = cells[from];
    for (int k = 0; k < 3; k++)
        if (cells[from].neighbours[k] == to && chart.twin[k] >= 0)
        {
            l.kind = ChartLink::Side;
            l.c = chart.turnCos[k];
            l.s = chart.turnSin[k];
            l.shift = chart.shift[k];
            return;
        }
    Unfold u;
    if (unfold(from, to, u))
    {
        l.kind = ChartLink::Unfolded;
        l.c = u.c;
        l.s = u.s;
        l.shift = u.shift;
    }
    else
        l.kind = ChartLink::Far;
}

Vec2 SurfaceParticleSpace::between(SpacePoint a, SpacePoint b, Vec2 &turn, const ChartLink &l) const
{
    switch (l.kind)
    {
    case ChartLink::Same:
        turn = {1.0f, 0.0f};
        return b.p - a.p;
    case ChartLink::Side:
    {
        const Vec2 q = b.p - l.shift;
        turn = {l.c, l.s};
        return Vec2{l.c * q.x + l.s * q.y, -l.s * q.x + l.c * q.y} - a.p;
    }
    case ChartLink::Unfolded:
        turn = {l.c, -l.s};
        return Vec2{l.c * b.p.x - l.s * b.p.y, l.s * b.p.x + l.c * b.p.y} + l.shift - a.p;
    default:
        return farBetween(a, b, turn);
    }
}

void SurfaceParticleSpace::wallsNear(SpacePoint p, float reach, std::vector<NearWall> &out) const
{
    // A triangle unfolded into p's chart: a point q of its chart lands at
    // turn(q) + shift there.
    struct Unfolded
    {
        int triangle;
        float c, s;
        Vec2 shift;
    };
    static constexpr int MOST = 256; // triangles looked at, at most
    Unfolded queue[MOST];
    int head = 0, tail = 0;
    queue[tail++] = {p.cell, 1.0f, 0.0f, {0.0f, 0.0f}};
    auto seen = [&](int t)
    {
        for (int i = 0; i < tail; i++)
            if (queue[i].triangle == t)
                return true;
        return false;
    };
    while (head < tail)
    {
        const Unfolded u = queue[head++];
        const MeshCell &chart = cells[u.triangle];
        auto place = [&](Vec2 q) { return Vec2{u.c * q.x - u.s * q.y, u.s * q.x + u.c * q.y} + u.shift; };
        for (int w = walls.start.empty() ? 0 : walls.start[u.triangle];
             !walls.start.empty() && w < walls.start[u.triangle + 1]; w++)
        {
            const SurfaceWalls::Wall &wall = walls.walls[w];
            const Vec2 a = place(chart.corner[1] * wall.a.x + chart.corner[2] * wall.a.y);
            const Vec2 b = place(chart.corner[1] * wall.b.x + chart.corner[2] * wall.b.y);
            if (Vec2::distToSegment(p.p, a, b) <= reach)
                out.push_back({a, b});
        }
        for (int k = 0; k < 3 && tail < MOST; k++)
        {
            const int n = cells[u.triangle].neighbours[k];
            if (n < 0 || chart.twin[k] < 0)
            {
                // The surface's open edge: a wall (what reaches it bounces
                // back, as off any wall).
                const Vec2 a = place(chart.corner[k]), b = place(chart.corner[(k + 1) % 3]);
                if (Vec2::distToSegment(p.p, a, b) <= reach)
                    out.push_back({a, b});
                continue;
            }
            if (seen(n))
                continue;
            if (Vec2::distToSegment(p.p, place(chart.corner[k]), place(chart.corner[(k + 1) % 3])) > reach)
                continue;
            // The neighbour's chart into this one's (the side's turn and
            // shift undone), then into p's.
            const float c = chart.turnCos[k], s = chart.turnSin[k];
            const Vec2 back = {-(c * chart.shift[k].x + s * chart.shift[k].y), -(-s * chart.shift[k].x + c * chart.shift[k].y)};
            // n's q -> this chart: turn by -angle, then + back; then u's turn and shift.
            const float nc = u.c * c + u.s * s, ns = u.s * c - u.c * s;
            queue[tail++] = {n, nc, ns, place(back)};
        }
    }
}

} // namespace mobius
