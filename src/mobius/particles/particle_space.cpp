#include "mobius/particles/particle_space.hpp"
#include "mobius/surface/surface_ray.hpp"
#include <glm/geometric.hpp>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <new>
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
        cell.mirror = chart.mirror;
        oneSided = oneSided || chart.mirror[0] || chart.mirror[1] || chart.mirror[2];
        cell.neighbours = surface.neighbours[t];
        cell.origin = o;
        cell.x = x;
        cell.y = y;
        cell.inverseDet = std::fabs(det) > 1e-12f ? 1.0f / det : 0.0f;
    }
    meanEdge = surface.triangles.empty() ? 0.0f : edges / static_cast<float>(3 * surface.triangles.size());
    // Each vertex's normal: its triangles' normals (each its area twice
    // over) summed, each turned to agree with the first's across the fan
    // (walked side to side round the vertex, flipped across a mirrored
    // side: a one-sided surface's seam, where the windings disagree); each
    // corner's then in its own triangle's sense.
    std::vector<std::vector<int>> around(surface.positions.size());
    for (size_t t = 0; t < surface.triangles.size(); t++)
        for (int v : surface.triangles[t])
            around[v].push_back(static_cast<int>(t));
    cornerNormals.resize(surface.triangles.size());
    std::vector<int> sign(surface.triangles.size(), 0);
    for (size_t v = 0; v < surface.positions.size(); v++)
    {
        if (around[v].empty())
            continue;
        std::vector<int> stack = {around[v][0]};
        sign[around[v][0]] = 1;
        while (!stack.empty())
        {
            const int t = stack.back();
            stack.pop_back();
            const std::array<int, 3> &tv = surface.triangles[t];
            for (int k = 0; k < 3; k++)
            {
                const int n = surface.neighbours[t][k];
                if (n < 0 || sign[n] != 0 || (tv[k] != static_cast<int>(v) && tv[(k + 1) % 3] != static_cast<int>(v)))
                    continue; // (across a side at v only)
                sign[n] = surface.charts[t].mirror[k] ? -sign[t] : sign[t];
                stack.push_back(n);
            }
        }
        // (Summed in the triangles' order, as before signs: the same sum
        // to the bit on a two-sided surface.)
        glm::vec3 sum(0.0f);
        for (int t : around[v])
        {
            const std::array<int, 3> &tv = surface.triangles[t];
            const glm::vec3 n = glm::cross(surface.positions[tv[1]] - surface.positions[tv[0]],
                                           surface.positions[tv[2]] - surface.positions[tv[0]]);
            sum += sign[t] < 0 ? n * -1.0f : n;
        }
        const float l = glm::length(sum);
        for (int t : around[v])
        {
            const int k = surface.triangles[t][0] == static_cast<int>(v) ? 0 : surface.triangles[t][1] == static_cast<int>(v) ? 1 : 2;
            cornerNormals[t][k] = l > 0.0f ? sum / l * static_cast<float>(sign[t] ? sign[t] : 1) : glm::cross(cells[t].x, cells[t].y);
            sign[t] = 0; // (for the next vertex's walk)
        }
    }
}

// ---------------------------------------------------------------------------
// smoothNormal — see the header (in the sense of p's triangle's own normal).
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

SpacePoint SurfaceParticleSpace::move(SpacePoint from, Vec2 v, Vec2 *carry, bool *mirrored) const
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
    bool flipped = false;
    walkSurfaceRay(
        walked(), triangle, point, dir, length, [](int, Vec2, Vec2, float, float) { return false; }, &flipped);
    if (carry && triangle != from.cell)
        *carry = Turn::between(start, dir, flipped).apply(*carry);
    if (mirrored && flipped)
        *mirrored = !*mirrored;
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
            return chart.turn(k).undo(b.p - chart.shift[k]) - a.p;
        }
    Turn turn;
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
        return out.found;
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
    Unfold found{Turn{}, {0.0f, 0.0f}, false};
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
            // n's chart into u's (the side's shift taken off, its turn
            // undone), then on into from's.
            const Turn back = chart.turn(k).inverse();
            Laid next;
            next.triangle = n;
            next.into.turn = u.into.turn.after(back);
            next.into.shift = u.into.turn.apply(back.apply(chart.shift[k] * -1.0f)) + u.into.shift;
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
    return found.found;
}

Vec2 SurfaceParticleSpace::between(SpacePoint a, SpacePoint b, Turn &turn) const
{
    turn = {};
    if (a.cell == b.cell)
        return b.p - a.p;
    const MeshCell &chart = cells[a.cell];
    for (int k = 0; k < 3; k++)
        if (cells[a.cell].neighbours[k] == b.cell && chart.twin[k] >= 0)
        {
            turn = chart.turn(k);
            return turn.undo(b.p - chart.shift[k]) - a.p;
        }
    // Farther: unfolded through the triangles between.
    Unfold u;
    if (unfold(a.cell, b.cell, u))
    {
        turn = u.turn.inverse(); // a's chart into b's: the unfolding's turn undone
        return u.turn.apply(b.p) + u.shift - a.p;
    }
    return farBetween(a, b, turn);
}

// ---------------------------------------------------------------------------
// farBetween — see the header: a's x axis laid into b's plane gives the
// turn (on a one-sided surface, a mirror where the two charts' normals face
// apart: their windings disagree; a two-sided one's far parts may face
// apart, the wormhole's sheets, and mirror nothing), the 3D offset laid
// into a's plane the way.
// ---------------------------------------------------------------------------
Vec2 SurfaceParticleSpace::farBetween(SpacePoint a, SpacePoint b, Turn &turn) const
{
    turn = {};
    const MeshCell &fa = cells[a.cell], &fb = cells[b.cell];
    const Vec2 x = {glm::dot(fa.x, fb.x), glm::dot(fa.x, fb.y)};
    const float lx = x.length();
    if (lx > 1e-6f)
    {
        const Vec2 unit = x * (1.0f / lx);
        turn = {unit.x, unit.y, oneSided && glm::dot(glm::cross(fa.x, fa.y), glm::cross(fb.x, fb.y)) < 0.0f};
    }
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
            l.turn = chart.turn(k);
            l.shift = chart.shift[k];
            return;
        }
    Unfold u;
    if (unfold(from, to, u))
    {
        l.kind = ChartLink::Unfolded;
        l.turn = u.turn;
        l.shift = u.shift;
    }
    else
        l.kind = ChartLink::Far;
}

Vec2 SurfaceParticleSpace::between(SpacePoint a, SpacePoint b, Turn &turn, const ChartLink &l) const
{
    switch (l.kind)
    {
    case ChartLink::Same:
        turn = {};
        return b.p - a.p;
    case ChartLink::Side:
        turn = l.turn;
        return l.turn.undo(b.p - l.shift) - a.p;
    case ChartLink::Unfolded:
        turn = l.turn.inverse();
        return l.turn.apply(b.p) + l.shift - a.p;
    default:
        return farBetween(a, b, turn);
    }
}

// ---------------------------------------------------------------------------
// wallsNear — see the header. A large triangle can hold hundreds of walls
// (Displaced's flask, its triangles 900 wide: 481 round the start) and each
// particle asks for a few of them, so a wall is first looked at as it is
// filed, by its ends' corner weights: the reach round p is a box in those
// weights, and a wall wholly beside that box lies farther off than the reach.
// Only the others are laid into p's chart and measured, as all once were: the
// same walls, in the same order, to the bit. Nothing is kept from one question
// to the next (the walls may be filed anew between two).
// ---------------------------------------------------------------------------
void SurfaceParticleSpace::wallsNear(SpacePoint p, float reach, std::vector<NearWall> &out) const
{
    // A triangle unfolded into p's chart: a point q of its chart lands at
    // turn(q) + shift there.
    struct Unfolded
    {
        int triangle;
        Turn turn;
        Vec2 shift;
    };
    // (Room for them, each made as it is reached: mostly two or three are, and
    // to make them all took longer than the looking.)
    static constexpr int MOST = 256; // triangles looked at, at most
    alignas(Unfolded) unsigned char room[MOST * sizeof(Unfolded)];
    Unfolded *queue = reinterpret_cast<Unfolded *>(room);
    int head = 0, tail = 0;
    new (&queue[tail++]) Unfolded{p.cell, Turn{}, {0.0f, 0.0f}};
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
        auto place = [&](Vec2 q) { return u.turn.apply(q) + u.shift; };
        const int first = walls.start.empty() ? 0 : walls.start[u.triangle];
        const int end = walls.start.empty() ? 0 : walls.start[u.triangle + 1];
        // The reach round p in this triangle's corner weights (a step of the
        // chart changes weight 1 by at most corner 2's length over the
        // determinant, weight 2 by corner 1's). A hair wider than the reach,
        // by the size of the numbers it is worked out from, so that rounding
        // leaves out no wall the measuring would take; all of the weights
        // where the triangle has no area.
        Vec2 lo = {-INFINITY, -INFINITY}, hi = {INFINITY, INFINITY};
        if (first < end && chart.inverseDet != 0.0f)
        {
            static constexpr float HAIR = 1e-4f;
            const Vec2 c1 = chart.corner[1], c2 = chart.corner[2], q = u.turn.undo(p.p - u.shift);
            const float l1 = c1.length(), l2 = c2.length();
            const float wide = reach + HAIR * (reach + p.p.length() + u.shift.length() + l1 + l2);
            const Vec2 at = {(q.x * c2.y - q.y * c2.x) * chart.inverseDet, (c1.x * q.y - c1.y * q.x) * chart.inverseDet};
            const Vec2 half = Vec2{l2, l1} * (wide * std::fabs(chart.inverseDet));
            lo = at - half;
            hi = at + half;
        }
        for (int w = first; w < end; w++)
        {
            const SurfaceWalls::Wall &wall = walls.walls[w];
            // (Without a branch for each side: most walls are beside it.)
            if ((std::max(wall.a.x, wall.b.x) < lo.x) | (std::min(wall.a.x, wall.b.x) > hi.x) |
                (std::max(wall.a.y, wall.b.y) < lo.y) | (std::min(wall.a.y, wall.b.y) > hi.y))
                continue;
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
            // The neighbour's chart into this one's (the side's shift taken
            // off, its turn undone), then into p's.
            const Turn back = chart.turn(k).inverse();
            new (&queue[tail++]) Unfolded{n, u.turn.after(back), place(back.apply(chart.shift[k] * -1.0f))};
        }
    }
}

} // namespace mobius
