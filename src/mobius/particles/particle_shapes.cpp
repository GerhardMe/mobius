#include "mobius/particles/particle_shapes.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace mobius
{
// At each particle, an ideal angle between each two of its neighbours next
// to each other round it, less than a half turn apart.
static void addAnglesRound(ParticleWorld &world, int centre, const std::vector<int> &neighbours, float compliance)
{
    if (neighbours.size() < 2)
        return;
    const ParticleSpace &space = world.space;
    const SpacePoint at = world.particles()[centre].at;
    std::vector<std::pair<float, int>> round;
    for (int n : neighbours)
    {
        const Vec2 v = space.between(at, world.particles()[n].at);
        round.push_back({std::atan2(v.y, v.x), n});
    }
    std::sort(round.begin(), round.end());
    for (size_t i = 0; i < round.size(); i++)
    {
        const auto &a = round[i], &b = round[(i + 1) % round.size()];
        float gap = b.first - a.first;
        if (gap <= 0.0f)
            gap += 2.0f * static_cast<float>(M_PI);
        if (gap < static_cast<float>(M_PI) - 1e-3f)
            world.addAngle(a.second, centre, b.second, compliance);
    }
}

// ---------------------------------------------------------------------------
// addParticleLattice — see the header. Rows of columns particles, every
// other row half a spacing along, rows √3/2 spacing apart: each particle's
// neighbours the next along its row and the two touching it in the row
// above.
// ---------------------------------------------------------------------------
ParticleBody addParticleLattice(ParticleWorld &world, SpacePoint centre, Vec2 along, int columns, int rows,
                                float spacing, const ParticleMaterial &m)
{
    ParticleBody body;
    body.body = world.addBody();
    const Vec2 x = along.normalized(), y = {-x.y, x.x};
    const float rowStep = spacing * std::sqrt(3.0f) * 0.5f;
    const Vec2 origin = x * (-0.5f * spacing * static_cast<float>(columns - 1) - 0.25f * spacing) +
                        y * (-0.5f * rowStep * static_cast<float>(rows - 1));
    auto index = [&](int c, int r) { return r * columns + c; };
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            const Vec2 offset = origin + x * (spacing * (static_cast<float>(c) + 0.5f * static_cast<float>(r % 2))) +
                                y * (rowStep * static_cast<float>(r));
            body.particles.push_back(
                world.addParticle(world.space.move(centre, offset), m.radius, m.mass, body.body, m.drag));
        }
    std::vector<std::vector<int>> neighbours(body.particles.size());
    auto link = [&](int a, int b)
    {
        world.addDistance(body.particles[a], body.particles[b], m.distanceCompliance);
        neighbours[a].push_back(body.particles[b]);
        neighbours[b].push_back(body.particles[a]);
    };
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            if (c + 1 < columns)
                link(index(c, r), index(c + 1, r));
            if (r + 1 < rows)
            {
                // The row above: odd rows sit half a spacing along.
                const int left = r % 2 ? c : c - 1, right = left + 1;
                if (left >= 0)
                    link(index(c, r), index(left, r + 1));
                if (right < columns)
                    link(index(c, r), index(right, r + 1));
                // Its triangles: with the next along and the one above both,
                // and with the two above (to draw it solid).
                auto id = [&](int cc, int rr) { return body.particles[index(cc, rr)]; };
                if (c + 1 < columns && right < columns)
                    body.triangles.push_back({id(c, r), id(c + 1, r), id(right, r + 1)});
                if (left >= 0 && right < columns)
                    body.triangles.push_back({id(c, r), id(right, r + 1), id(left, r + 1)});
            }
        }
    for (size_t i = 0; i < body.particles.size(); i++)
        addAnglesRound(world, body.particles[i], neighbours[i], m.angleCompliance);
    return body;
}

// Whether p lies inside the loops (even-odd: a crossing count of a ray along
// +x).
static bool insideLoops(Vec2 p, const std::vector<std::vector<Vec2>> &loops)
{
    bool inside = false;
    for (const std::vector<Vec2> &loop : loops)
        for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
        {
            const Vec2 a = loop[i], b = loop[j];
            if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y))
                inside = !inside;
        }
    return inside;
}

// The points of a filling and its joins (pairs of indices into points) and
// triangles (between joined points).
struct Net
{
    std::vector<Vec2> points;
    std::vector<std::array<int, 2>> joins;
    std::vector<std::array<int, 3>> triangles;
};

// How many whole steps fit in length, a thousandth of a step short counted
// as a whole one: a shape's box turned back from its turn comes out a
// rounding short (23.999998 for 24), and one step fewer moved the lattice
// half a spacing (a 24-unit square on a 4 spacing: its front 4 particles
// instead of 3, and it bounced back off a wall at 23.1 units/s instead of
// 25.0, 3 joins broken).
static int stepsIn(float length, float step) { return static_cast<int>(length / step + 1e-3f); }

// The triangular lattice over the box lo..hi, every other row half a
// spacing along, its points centred in the box; a point kept where inside.
// Each point joined to the next along its row and the two touching it in
// the row above; triangles between a point, the next along its row and the
// one above both, and between a point and the two above it.
template <class Inside>
static Net triangleNet(Vec2 lo, Vec2 hi, float spacing, Inside inside)
{
    Net net;
    const float rowStep = spacing * std::sqrt(3.0f) * 0.5f;
    const int columns = stepsIn(hi.x - lo.x, spacing) + 2;
    const int rows = stepsIn(hi.y - lo.y, rowStep) + 1;
    // The lattice's offset within the box: its points centred in it.
    const Vec2 start = {lo.x + 0.5f * (hi.x - lo.x - spacing * static_cast<float>(columns - 1)) - 0.25f * spacing,
                        lo.y + 0.5f * (hi.y - lo.y - rowStep * static_cast<float>(rows - 1))};
    std::vector<int> grid(static_cast<size_t>(columns) * rows, -1); // grid point to index in points
    auto at = [&](int c, int r) { return c < 0 || c >= columns || r < 0 || r >= rows ? -1 : grid[r * columns + c]; };
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            const Vec2 p = start + Vec2{spacing * (static_cast<float>(c) + 0.5f * static_cast<float>(r % 2)),
                                        rowStep * static_cast<float>(r)};
            if (!inside(p))
                continue;
            grid[r * columns + c] = static_cast<int>(net.points.size());
            net.points.push_back(p);
        }
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            const int self = at(c, r);
            if (self < 0)
                continue;
            const int left = r % 2 ? c : c - 1; // the row above: odd rows sit half a spacing along
            const int next = at(c + 1, r), upLeft = at(left, r + 1), upRight = at(left + 1, r + 1);
            for (int other : {next, upLeft, upRight})
                if (other >= 0)
                    net.joins.push_back({self, other});
            if (next >= 0 && upRight >= 0)
                net.triangles.push_back({self, next, upRight});
            if (upLeft >= 0 && upRight >= 0)
                net.triangles.push_back({self, upRight, upLeft});
        }
    return net;
}

// A square grid spacing apart over the box, centred in it; a point kept
// where inside, joined to the next along its row, the one above, and the
// two diagonally above (both diagonals of each square: held without
// angles too); two triangles a whole square.
template <class Inside>
static Net squareNet(Vec2 lo, Vec2 hi, float spacing, Inside inside)
{
    Net net;
    const int columns = stepsIn(hi.x - lo.x, spacing) + 1;
    const int rows = stepsIn(hi.y - lo.y, spacing) + 1;
    const Vec2 start = {lo.x + 0.5f * (hi.x - lo.x - spacing * static_cast<float>(columns - 1)),
                        lo.y + 0.5f * (hi.y - lo.y - spacing * static_cast<float>(rows - 1))};
    std::vector<int> grid(static_cast<size_t>(columns) * rows, -1);
    auto at = [&](int c, int r) { return c < 0 || c >= columns || r < 0 || r >= rows ? -1 : grid[r * columns + c]; };
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            const Vec2 p = start + Vec2{spacing * static_cast<float>(c), spacing * static_cast<float>(r)};
            if (!inside(p))
                continue;
            grid[r * columns + c] = static_cast<int>(net.points.size());
            net.points.push_back(p);
        }
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < columns; c++)
        {
            const int self = at(c, r);
            if (self < 0)
                continue;
            const int next = at(c + 1, r), up = at(c, r + 1), upRight = at(c + 1, r + 1), upLeft = at(c - 1, r + 1);
            for (int other : {next, up, upRight, upLeft})
                if (other >= 0)
                    net.joins.push_back({self, other});
            if (next >= 0 && up >= 0 && upRight >= 0)
            {
                net.triangles.push_back({self, next, upRight});
                net.triangles.push_back({self, upRight, up});
            }
        }
    return net;
}

// The Delaunay triangulation of points (Bowyer–Watson: each point added in
// turn, the triangles whose circumcircle holds it taken out and the hole
// they leave fanned from it), counter-clockwise. The points are first moved
// by a ten-thousandth of their spread at most (a fixed sequence): four on
// one circle (a circle's outline) made the circle test a coin toss, the
// hole no longer one, and a circle of 51 points 5,326 triangles.
static std::vector<std::array<int, 3>> delaunay(const std::vector<Vec2> &points)
{
    const int n = static_cast<int>(points.size());
    std::vector<Vec2> p = points;
    Vec2 lo = {1e30f, 1e30f}, hi = {-1e30f, -1e30f};
    for (Vec2 q : points)
    {
        lo = {std::min(lo.x, q.x), std::min(lo.y, q.y)};
        hi = {std::max(hi.x, q.x), std::max(hi.y, q.y)};
    }
    std::mt19937 random(54321);
    std::uniform_real_distribution<float> nudge(-1e-4f, 1e-4f);
    const float spread = std::max({hi.x - lo.x, hi.y - lo.y, 1.0f});
    for (Vec2 &q : p)
        q = q + Vec2{nudge(random), nudge(random)} * spread;
    const Vec2 mid = (lo + hi) * 0.5f;
    const float size = 20.0f * std::max({hi.x - lo.x, hi.y - lo.y, 1.0f});
    p.push_back(mid + Vec2{-size, -size});
    p.push_back(mid + Vec2{size, -size});
    p.push_back(mid + Vec2{0.0f, size});
    std::vector<std::array<int, 3>> tris = {{n, n + 1, n + 2}};
    auto inCircle = [&](const std::array<int, 3> &t, Vec2 q) {
        const Vec2 a = p[t[0]] - q, b = p[t[1]] - q, c = p[t[2]] - q;
        const double det = (static_cast<double>(a.x) * a.x + static_cast<double>(a.y) * a.y) *
                               (static_cast<double>(b.x) * c.y - static_cast<double>(c.x) * b.y) -
                           (static_cast<double>(b.x) * b.x + static_cast<double>(b.y) * b.y) *
                               (static_cast<double>(a.x) * c.y - static_cast<double>(c.x) * a.y) +
                           (static_cast<double>(c.x) * c.x + static_cast<double>(c.y) * c.y) *
                               (static_cast<double>(a.x) * b.y - static_cast<double>(b.x) * a.y);
        return det > 0.0; // a, b, c counter-clockwise
    };
    for (int i = 0; i < n; i++)
    {
        std::vector<std::array<int, 2>> hole;
        std::vector<std::array<int, 3>> kept;
        for (const std::array<int, 3> &t : tris)
        {
            if (!inCircle(t, p[i]))
            {
                kept.push_back(t);
                continue;
            }
            for (int e = 0; e < 3; e++)
            {
                const std::array<int, 2> edge = {t[e], t[(e + 1) % 3]};
                const auto twin = std::find(hole.begin(), hole.end(), std::array<int, 2>{edge[1], edge[0]});
                if (twin != hole.end())
                    hole.erase(twin); // shared by two taken out: inside the hole
                else
                    hole.push_back(edge);
            }
        }
        for (const std::array<int, 2> &edge : hole)
            kept.push_back({edge[0], edge[1], i});
        tris.swap(kept);
    }
    std::vector<std::array<int, 3>> out;
    for (const std::array<int, 3> &t : tris)
        if (t[0] < n && t[1] < n && t[2] < n)
            out.push_back(t);
    return out;
}

// Delaunay triangles of a net's points kept as its own: those whose middle
// and the middles of their sides lie inside (its middle alone let a
// fitted cow shrine's triangles bridge its gaps: 1.27 of its area filled),
// whose sides are under `longest` and which are not slivers (three points
// along a straight side); joins along their sides.
template <class Inside>
static void joinByDelaunay(Net &net, Inside inside, float longest)
{
    for (const std::array<int, 3> &t : delaunay(net.points))
    {
        const Vec2 a = net.points[t[0]], b = net.points[t[1]], c = net.points[t[2]];
        const float side = std::max({(b - a).length(), (c - b).length(), (a - c).length()});
        const float area = 0.5f * std::fabs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
        if (side > longest || area < 1e-3f * side * side || !inside((a + b + c) * (1.0f / 3.0f)) ||
            !inside((a + b) * 0.5f) || !inside((b + c) * 0.5f) || !inside((c + a) * 0.5f))
            continue;
        net.triangles.push_back(t);
        for (int e = 0; e < 3; e++)
        {
            const std::array<int, 2> join = {std::min(t[e], t[(e + 1) % 3]), std::max(t[e], t[(e + 1) % 3])};
            if (std::find(net.joins.begin(), net.joins.end(), join) == net.joins.end())
                net.joins.push_back(join);
        }
    }
}

// Points at random inside, none nearer another than a spacing (Bridson's
// Poisson-disc sampling: each new point one of 30 tries in the ring a
// spacing to two out from one already kept, kept if it is inside and
// clear; a fixed sequence, so a body is the same each time), started from
// the triangular lattice's points (each one clear of those kept starts the
// spread again, so every part of a drawing is filled); joined by their
// Delaunay triangles whose middle lies inside and whose sides are under 2
// spacings. It was the lattice jittered by up to a quarter spacing each
// way: neighbours came as near as 0.54 of touching (a spacing is two radii),
// their discs well into each other. Random points this far apart are
// sparser than the lattice (about 0.7 against 1.15 a square spacing), so
// such a body is lighter by as much.
template <class Inside>
static Net irregularNet(Vec2 lo, Vec2 hi, float spacing, Inside inside)
{
    Net net;
    const float cell = spacing / std::sqrt(2.0f); // at most one point a cell
    const int columns = static_cast<int>((hi.x - lo.x) / cell) + 3, rows = static_cast<int>((hi.y - lo.y) / cell) + 3;
    std::vector<int> grid(static_cast<size_t>(columns) * rows, -1);
    auto cellOf = [&](Vec2 p) {
        return std::array<int, 2>{static_cast<int>((p.x - lo.x) / cell) + 1, static_cast<int>((p.y - lo.y) / cell) + 1};
    };
    auto clear = [&](Vec2 p) {
        const std::array<int, 2> c = cellOf(p);
        if (c[0] < 0 || c[0] >= columns || c[1] < 0 || c[1] >= rows)
            return false;
        for (int y = std::max(0, c[1] - 2); y <= std::min(rows - 1, c[1] + 2); y++)
            for (int x = std::max(0, c[0] - 2); x <= std::min(columns - 1, c[0] + 2); x++)
            {
                const int k = grid[y * columns + x];
                if (k >= 0 && (net.points[k] - p).length() < spacing)
                    return false;
            }
        return true;
    };
    auto keep = [&](Vec2 p) {
        const std::array<int, 2> c = cellOf(p);
        grid[c[1] * columns + c[0]] = static_cast<int>(net.points.size());
        net.points.push_back(p);
    };
    std::mt19937 random(12345);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    std::vector<int> active;
    for (Vec2 seed : triangleNet(lo, hi, spacing, inside).points)
    {
        if (!clear(seed))
            continue;
        active.push_back(static_cast<int>(net.points.size()));
        keep(seed);
        while (!active.empty())
        {
            const size_t pick = std::min(active.size() - 1, static_cast<size_t>(unit(random) * active.size()));
            const Vec2 from = net.points[active[pick]];
            bool found = false;
            for (int t = 0; t < 30 && !found; t++)
            {
                const float angle = 2.0f * static_cast<float>(M_PI) * unit(random);
                const float r = spacing * std::sqrt(1.0f + 3.0f * unit(random)); // even over the ring's area
                const Vec2 p = from + Vec2{std::cos(angle), std::sin(angle)} * r;
                if (inside(p) && clear(p))
                {
                    active.push_back(static_cast<int>(net.points.size()));
                    keep(p);
                    found = true;
                }
            }
            if (!found)
            {
                active[pick] = active.back();
                active.pop_back();
            }
        }
    }
    joinByDelaunay(net, inside, 2.0f * spacing);
    return net;
}

// Points along the loops, a spacing apart at least: each loop cut at its
// corners (where it turns more than 30°), each stretch between two (the
// whole loop where there are none: a circle) cut into as many even steps
// along it as fit, so the corners are exact and a circle's points even
// round it; and the triangular lattice's points inside at least a spacing
// from the outline; joined by Delaunay (sides under 2.5 spacings: between
// the outline and the first row inside they reach 2, and at 2 a square of
// 35 or a triangle of 14 was left with holes, a third of it filled). It was
// each side its own rounded number of steps, the inside 0.6 spacings off:
// a circle (48 sides, each shorter than a spacing) a point at every corner
// of it, its discs well into each other, and the inside's into the
// outline's (0.68 of touching).
template <class Inside>
static Net fittedNet(const std::vector<std::vector<Vec2>> &loops, Vec2 lo, Vec2 hi, float spacing, Inside inside)
{
    Net net;
    const float sharp = std::cos(static_cast<float>(M_PI) / 6.0f);
    for (const std::vector<Vec2> &loop : loops)
    {
        const int n = static_cast<int>(loop.size());
        if (n < 2)
            continue;
        std::vector<int> corners;
        for (int i = 0; i < n; i++)
        {
            const Vec2 in = loop[i] - loop[(i + n - 1) % n], out = loop[(i + 1) % n] - loop[i];
            const float lengths = in.length() * out.length();
            if (lengths > 0.0f && (in.x * out.x + in.y * out.y) / lengths < sharp)
                corners.push_back(i);
        }
        if (corners.empty())
            corners.push_back(0);
        for (size_t c = 0; c < corners.size(); c++)
        {
            // The stretch from this corner to the next (round to itself if
            // it is the only one).
            const int from = corners[c], to = corners[(c + 1) % corners.size()];
            std::vector<Vec2> stretch = {loop[from]};
            for (int i = (from + 1) % n;; i = (i + 1) % n)
            {
                stretch.push_back(loop[i]);
                if (i == to)
                    break;
            }
            float length = 0.0f;
            for (size_t i = 0; i + 1 < stretch.size(); i++)
                length += (stretch[i + 1] - stretch[i]).length();
            const int steps = std::max(1, stepsIn(length, spacing));
            // Each step's point, walked along the stretch (its end the next
            // stretch's start).
            size_t piece = 0;
            float done = 0.0f;
            for (int k = 0; k < steps; k++)
            {
                const float want = length * static_cast<float>(k) / static_cast<float>(steps);
                while (piece + 2 < stretch.size() && done + (stretch[piece + 1] - stretch[piece]).length() < want)
                {
                    done += (stretch[piece + 1] - stretch[piece]).length();
                    piece++;
                }
                const Vec2 a = stretch[piece], b = stretch[piece + 1];
                const float side = (b - a).length();
                net.points.push_back(side > 0.0f ? a + (b - a) * ((want - done) / side) : a);
            }
        }
    }
    auto clear = [&](Vec2 p) {
        if (!inside(p))
            return false;
        for (const std::vector<Vec2> &loop : loops)
            for (size_t i = 0; i < loop.size(); i++)
                if (Vec2::distToSegment(p, loop[i], loop[(i + 1) % loop.size()]) < 0.999f * spacing)
                    return false;
        return true;
    };
    const Net inner = triangleNet(lo, hi, spacing, clear);
    net.points.insert(net.points.end(), inner.points.begin(), inner.points.end());
    // None inside (a small shape the lattice missed): its middle, if clear,
    // so it is not a hollow ring.
    const Vec2 middle = (lo + hi) * 0.5f;
    if (inner.points.empty() && clear(middle))
        net.points.push_back(middle);
    joinByDelaunay(net, inside, 2.5f * spacing);
    return net;
}

// ---------------------------------------------------------------------------
// addParticleFill — see the header. The net of the material's structure
// over the loops' box, made in the drawing's terms and only then turned into
// the chart: made in the chart, its rows ran along the triangle's first
// side, so the same square came out with its lattice turned 45° where its
// middle fell in the other half of a plane's grid square (its front
// ragged, it met a wall a particle or two at a time and broke in 8 pieces,
// where one with its rows along the push bounced back whole); a particle a
// point, laid from centre; a distance a join; angles round each particle as
// addParticleLattice's.
// ---------------------------------------------------------------------------
ParticleFill addParticleFill(ParticleWorld &world, SpacePoint centre, const std::vector<std::vector<Vec2>> &loops,
                             float spacing, const ParticleMaterial &m, Vec2 x, Vec2 y, bool anyLoop, int body)
{
    auto chart = [&](Vec2 p) { return x * p.x + y * p.y; };
    ParticleFill fill;
    fill.body = body >= 0 ? body : world.addBody();
    // A point on an outline (within a thousandth of a spacing) is inside:
    // the square net of a 24-unit square on a 4 spacing has a row on each
    // side, which the crossing count took on one side and not the other,
    // or on neither, by the rounding of the shape's turn (25 to 44
    // particles for one square at different turns).
    auto inside = [&](Vec2 p)
    {
        for (const std::vector<Vec2> &loop : loops)
            for (size_t i = 0; i < loop.size(); i++)
                if (Vec2::distToSegment(p, loop[i], loop[(i + 1) % loop.size()]) < 1e-3f * spacing)
                    return true;
        if (!anyLoop)
            return insideLoops(p, loops);
        for (const std::vector<Vec2> &loop : loops)
            if (insideLoops(p, {loop}))
                return true;
        return false;
    };
    Vec2 lo = {1e30f, 1e30f}, hi = {-1e30f, -1e30f};
    for (const std::vector<Vec2> &loop : loops)
        for (Vec2 p : loop)
        {
            lo = {std::min(lo.x, p.x), std::min(lo.y, p.y)};
            hi = {std::max(hi.x, p.x), std::max(hi.y, p.y)};
        }
    if (lo.x > hi.x)
        return fill;
    const Net net = m.structure == Structure::Square      ? squareNet(lo, hi, spacing, inside)
                    : m.structure == Structure::Irregular ? irregularNet(lo, hi, spacing, inside)
                    : m.structure == Structure::Fitted    ? fittedNet(loops, lo, hi, spacing, inside)
                                                          : triangleNet(lo, hi, spacing, inside);
    for (Vec2 p : net.points)
    {
        fill.particles.push_back(world.addParticle(world.space.move(centre, chart(p)), m.radius, m.mass, fill.body, m.drag));
        fill.rest.push_back(chart(p));
    }
    if (fill.particles.empty())
    {
        const Vec2 middle = chart((lo + hi) * 0.5f);
        fill.particles.push_back(world.addParticle(world.space.move(centre, middle), m.radius, m.mass, fill.body, m.drag));
        fill.rest.push_back(middle);
        return fill;
    }
    std::vector<std::vector<int>> neighbours(fill.particles.size());
    for (const std::array<int, 2> &j : net.joins)
    {
        world.addDistance(fill.particles[j[0]], fill.particles[j[1]], m.distanceCompliance);
        neighbours[j[0]].push_back(fill.particles[j[1]]);
        neighbours[j[1]].push_back(fill.particles[j[0]]);
    }
    for (const std::array<int, 3> &t : net.triangles)
        fill.triangles.push_back({fill.particles[t[0]], fill.particles[t[1]], fill.particles[t[2]]});
    for (size_t i = 0; i < fill.particles.size(); i++)
        addAnglesRound(world, fill.particles[i], neighbours[i], m.angleCompliance);
    return fill;
}

// ---------------------------------------------------------------------------
// shapeArea — see the header. Each loop's area, first and second moments
// (the polygon formulas), counted positive or negative by how many loops it
// lies inside (even-odd: a hole's taken out, an island in it put back).
// ---------------------------------------------------------------------------
ShapeArea shapeArea(const std::vector<std::vector<Vec2>> &loops)
{
    double area = 0.0, mx = 0.0, my = 0.0, second = 0.0;
    for (size_t k = 0; k < loops.size(); k++)
    {
        const std::vector<Vec2> &loop = loops[k];
        if (loop.size() < 3)
            continue;
        int depth = 0;
        for (size_t o = 0; o < loops.size(); o++)
            if (o != k && loops[o].size() >= 3 && insideLoops(loop[0], {loops[o]}))
                depth++;
        double a = 0.0, x = 0.0, y = 0.0, j = 0.0;
        for (size_t i = 0; i < loop.size(); i++)
        {
            const Vec2 p = loop[i], q = loop[(i + 1) % loop.size()];
            const double c = static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
            a += c;
            x += (p.x + q.x) * c;
            y += (p.y + q.y) * c;
            j += c * (static_cast<double>(p.x) * p.x + static_cast<double>(p.x) * q.x + static_cast<double>(q.x) * q.x +
                      static_cast<double>(p.y) * p.y + static_cast<double>(p.y) * q.y + static_cast<double>(q.y) * q.y);
        }
        const double sign = (a < 0.0 ? -1.0 : 1.0) * (depth % 2 ? -1.0 : 1.0);
        area += sign * a / 2.0;
        mx += sign * x / 6.0;
        my += sign * y / 6.0;
        second += sign * j / 12.0;
    }
    ShapeArea out;
    if (area <= 0.0)
        return out;
    out.area = static_cast<float>(area);
    out.middle = {static_cast<float>(mx / area), static_cast<float>(my / area)};
    // About the middle: the second moment about the origin less the area's
    // at the middle's distance (parallel axes), over the area.
    out.inertia = static_cast<float>((second - area * (out.middle.x * out.middle.x + out.middle.y * out.middle.y)) / area);
    return out;
}

float shapeMass(float area, float spacing, float particleMass)
{
    return area * particleMass / (0.5f * std::sqrt(3.0f) * spacing * spacing); // a triangular lattice's share each
}

// ---------------------------------------------------------------------------
// simplifyLoop — see the header. From the corner farthest from the first,
// each half (first to it, it back to the first) kept as its farthest
// corner from its chord while that is over tolerance, split there.
// ---------------------------------------------------------------------------
std::vector<Vec2> simplifyLoop(const std::vector<Vec2> &loop, float tolerance)
{
    const size_t n = loop.size();
    if (n <= 3)
        return loop;
    size_t far = 0;
    for (size_t i = 1; i < n; i++)
        if ((loop[i] - loop[0]).lengthSq() > (loop[far] - loop[0]).lengthSq())
            far = i;
    std::vector<char> keep(n, 0);
    keep[0] = keep[far] = 1;
    std::vector<std::pair<size_t, size_t>> stack = {{0, far}, {far, n}}; // n: the first again
    while (!stack.empty())
    {
        const auto [a, b] = stack.back();
        stack.pop_back();
        const Vec2 pa = loop[a], pb = loop[b % n];
        float worst = -1.0f;
        size_t at = a;
        for (size_t i = a + 1; i < b; i++)
        {
            const float d = Vec2::distToSegment(loop[i], pa, pb);
            if (d > worst)
            {
                worst = d;
                at = i;
            }
        }
        if (worst > tolerance)
        {
            keep[at] = 1;
            stack.push_back({a, at});
            stack.push_back({at, b});
        }
    }
    std::vector<Vec2> out;
    for (size_t i = 0; i < n; i++)
        if (keep[i])
            out.push_back(loop[i]);
    // At least a triangle: the corner farthest from the two kept added.
    while (out.size() < 3)
    {
        size_t best = 0;
        float worst = -1.0f;
        for (size_t i = 0; i < n; i++)
            if (!keep[i] && Vec2::distToSegment(loop[i], out[0], out.back()) > worst)
            {
                worst = Vec2::distToSegment(loop[i], out[0], out.back());
                best = i;
            }
        keep[best] = 1;
        out.clear();
        for (size_t i = 0; i < n; i++)
            if (keep[i])
                out.push_back(loop[i]);
    }
    return out;
}

// ---------------------------------------------------------------------------
// addParticleShape — see the header. The corners' masses: weights w as
// even as can be (the least change from all 1) whose middle is the
// drawing's (Σ w (p − c) = 0; a weight below 0 held at 0 and the rest
// found again), scaled so their turning inertia Σ w |p − c|² is the
// drawing's; what is left of the mass at the middle. A corner is never
// massless (a massless particle is a fixed one): at least a thousandth of
// an even share.
// ---------------------------------------------------------------------------
ParticleFill addParticleShape(ParticleWorld &world, SpacePoint centre, const std::vector<std::vector<Vec2>> &loops,
                              float tolerance, float mass, const ParticleMaterial &m, Vec2 x, Vec2 y, int body)
{
    auto chart = [&](Vec2 p) { return x * p.x + y * p.y; };
    ParticleFill fill;
    fill.body = body >= 0 ? body : world.addBody();
    const ShapeArea drawn = shapeArea(loops);
    // The outer loops, simplified, counter-clockwise, their corners set in.
    std::vector<std::vector<Vec2>> outer;
    for (size_t k = 0; k < loops.size(); k++)
    {
        if (loops[k].size() < 3)
            continue;
        bool inside = false;
        for (size_t o = 0; o < loops.size() && !inside; o++)
            inside = o != k && loops[o].size() >= 3 && insideLoops(loops[k][0], {loops[o]});
        if (inside)
            continue;
        std::vector<Vec2> loop = simplifyLoop(loops[k], tolerance);
        float area2 = 0.0f;
        for (size_t i = 0; i < loop.size(); i++)
            area2 += loop[i].x * loop[(i + 1) % loop.size()].y - loop[(i + 1) % loop.size()].x * loop[i].y;
        if (area2 < 0.0f)
            std::reverse(loop.begin(), loop.end());
        std::vector<Vec2> in(loop.size());
        for (size_t i = 0; i < loop.size(); i++)
        {
            const Vec2 before = loop[(i + loop.size() - 1) % loop.size()], at = loop[i], after = loop[(i + 1) % loop.size()];
            const Vec2 d1 = (at - before).normalized(), d2 = (after - at).normalized();
            const Vec2 n1 = {-d1.y, d1.x}, n2 = {-d2.y, d2.x}; // inwards (counter-clockwise)
            const float bend = 1.0f + n1.dot(n2);
            // (A hairpin's two sides nearly opposite: set in no more than
            // four radii along their middle.)
            const Vec2 shift = bend > 1.0f / 16.0f ? (n1 + n2) * (m.radius / bend) : (n1 + n2).normalized() * (4.0f * m.radius);
            in[i] = at + shift;
        }
        outer.push_back(in);
    }
    std::vector<Vec2> points;
    for (const std::vector<Vec2> &loop : outer)
        points.insert(points.end(), loop.begin(), loop.end());
    if (points.size() < 3 || drawn.area <= 0.0f)
        return fill;
    // The weights (see above).
    const Vec2 c = drawn.middle;
    const size_t n = points.size();
    std::vector<float> w(n, 1.0f);
    std::vector<char> held(n, 0);
    for (int round = 0; round < 8; round++)
    {
        // w = 1 − R λ over those not held, λ from Rᵀ R λ = Rᵀ 1.
        double a = 0.0, b = 0.0, d = 0.0, rx = 0.0, ry = 0.0;
        for (size_t i = 0; i < n; i++)
            if (!held[i])
            {
                const Vec2 r = points[i] - c;
                a += r.x * r.x;
                b += r.x * r.y;
                d += r.y * r.y;
                rx += r.x;
                ry += r.y;
            }
        const double det = a * d - b * b;
        if (std::fabs(det) < 1e-12)
            break;
        const double lx = (d * rx - b * ry) / det, ly = (a * ry - b * rx) / det;
        bool changed = false;
        for (size_t i = 0; i < n; i++)
        {
            const Vec2 r = points[i] - c;
            w[i] = held[i] ? 0.0f : static_cast<float>(1.0 - r.x * lx - r.y * ly);
            if (w[i] < 0.0f)
            {
                held[i] = 1;
                w[i] = 0.0f;
                changed = true;
            }
        }
        if (!changed)
            break;
    }
    float sumW = 0.0f, spread = 0.0f;
    for (size_t i = 0; i < n; i++)
    {
        sumW += w[i];
        spread += w[i] * (points[i] - c).lengthSq();
    }
    float scale = spread > 0.0f ? mass * drawn.inertia / spread : 0.0f;
    const bool middle = scale * sumW < 0.99f * mass;
    if (!middle)
        scale = mass / sumW;
    std::vector<int> ids;
    for (size_t i = 0; i < n; i++)
    {
        const float mi = std::max(scale * w[i], 1e-3f * mass / static_cast<float>(n));
        ids.push_back(world.addParticle(world.space.move(centre, chart(points[i])), m.radius, mi, fill.body, m.drag));
        fill.particles.push_back(ids.back());
        fill.rest.push_back(chart(points[i]));
    }
    std::vector<Vec2> all = points;
    if (middle)
    {
        float carried = 0.0f;
        for (size_t i = 0; i < n; i++)
            carried += 1.0f / world.particles()[ids[i]].inverseMass;
        const int mid = world.addParticle(world.space.move(centre, chart(c)), m.radius, mass - carried, fill.body, m.drag);
        ParticleWorld::Particle &p = world.particles()[mid];
        p.category = p.mask = 0; // meets nothing: only a mass
        ids.push_back(mid);
        fill.particles.push_back(mid);
        fill.rest.push_back(chart(c));
        all.push_back(c);
    }
    // Joined as a 2-tree (see the header): the corners' Delaunay triangle
    // with the most area first, then, while particles are left, a particle
    // joined to both ends of a join already made: by a Delaunay triangle of
    // the corners where one has two joined corners and a third not yet in,
    // else (the middle, last; a concave outline's corners Delaunay leaves
    // out) by the roundest triangle it makes with any join (its least
    // angle's sine the largest). The corners' triangles so cover a convex
    // outline whole, which the skin binds to (the middle among them in the
    // Delaunay left a square's fourth quarter to no triangle of the body,
    // its skin there bound to the next one along and stretched 20 times
    // the body's strain).
    const std::vector<std::array<int, 3>> tris = delaunay(points);
    auto area = [&](int a, int b, int c) { return 0.5f * std::fabs((all[b] - all[a]).x * (all[c] - all[a]).y - (all[c] - all[a]).x * (all[b] - all[a]).y); };
    std::vector<std::array<int, 2>> joins;
    std::vector<char> in(all.size(), 0);
    auto triangle = [&](int a, int b, int c) {
        // Counter-clockwise in the drawing's terms, as the fills' triangles.
        const float turn = (all[b] - all[a]).x * (all[c] - all[a]).y - (all[c] - all[a]).x * (all[b] - all[a]).y;
        fill.triangles.push_back(turn >= 0.0f ? std::array<int, 3>{ids[a], ids[b], ids[c]} : std::array<int, 3>{ids[a], ids[c], ids[b]});
    };
    auto join = [&](int a, int b) {
        joins.push_back({std::min(a, b), std::max(a, b)});
        world.addDistance(ids[a], ids[b], m.distanceCompliance);
    };
    auto joinedPair = [&](int a, int b) {
        return std::find(joins.begin(), joins.end(), std::array<int, 2>{std::min(a, b), std::max(a, b)}) != joins.end();
    };
    if (!tris.empty())
    {
        size_t best = 0;
        for (size_t k = 1; k < tris.size(); k++)
            if (area(tris[k][0], tris[k][1], tris[k][2]) > area(tris[best][0], tris[best][1], tris[best][2]))
                best = k;
        const std::array<int, 3> t = tris[best];
        join(t[0], t[1]);
        join(t[1], t[2]);
        join(t[2], t[0]);
        in[t[0]] = in[t[1]] = in[t[2]] = 1;
        triangle(t[0], t[1], t[2]);
    }
    for (size_t added = 3; added < all.size(); added++)
    {
        int p = -1, a = -1, b = -1;
        for (const std::array<int, 3> &t : tris)
            for (int e = 0; e < 3 && p < 0; e++)
            {
                const int u = t[e], v = t[(e + 1) % 3], w = t[(e + 2) % 3];
                if (in[u] && in[v] && !in[w] && joinedPair(u, v))
                    p = w, a = u, b = v;
            }
        if (p < 0)
        {
            float roundest = -1.0f;
            for (size_t q = 0; q < all.size(); q++)
                if (!in[q])
                    for (const std::array<int, 2> &j : joins)
                    {
                        const Vec2 pq = all[q], pa = all[j[0]], pb = all[j[1]];
                        const float twice = 2.0f * area(static_cast<int>(q), j[0], j[1]);
                        const float la = (pa - pq).length(), lb = (pb - pq).length(), lab = (pb - pa).length();
                        const float sine = std::min({twice / (la * lb), twice / (la * lab), twice / (lb * lab)});
                        if (sine > roundest)
                            roundest = sine, p = static_cast<int>(q), a = j[0], b = j[1];
                    }
        }
        if (p < 0)
            break;
        join(p, a);
        join(p, b);
        in[p] = 1;
        triangle(a, b, p);
    }
    size_t first = 0;
    for (const std::vector<Vec2> &loop : outer)
    {
        for (size_t i = 0; i < loop.size(); i++)
            world.addEdge(ids[first + i], ids[first + (i + 1) % loop.size()]);
        first += loop.size();
    }
    return fill;
}

ParticleFill addParticleCircle(ParticleWorld &world, SpacePoint centre, float radius, float mass,
                               const ParticleMaterial &m, int body)
{
    ParticleFill fill;
    fill.body = body >= 0 ? body : world.addBody();
    fill.particles.push_back(world.addParticle(centre, radius, mass, fill.body, m.drag));
    fill.rest.push_back({0.0f, 0.0f});
    return fill;
}

// ---------------------------------------------------------------------------
// addParticleChain — see the header.
// ---------------------------------------------------------------------------
ParticleBody addParticleChain(ParticleWorld &world, SpacePoint start, Vec2 along, int count, float spacing,
                              const ParticleMaterial &m)
{
    ParticleBody body;
    body.body = world.addBody();
    const Vec2 x = along.normalized();
    for (int i = 0; i < count; i++)
        body.particles.push_back(world.addParticle(world.space.move(start, x * (spacing * static_cast<float>(i))),
                                                   m.radius, m.mass, body.body, m.drag));
    for (int i = 0; i + 1 < count; i++)
        world.addDistance(body.particles[i], body.particles[i + 1], m.distanceCompliance);
    for (int i = 1; i + 1 < count; i++)
        world.addAngle(body.particles[i - 1], body.particles[i], body.particles[i + 1], m.angleCompliance);
    return body;
}

// ---------------------------------------------------------------------------
// addParticleBall — see the header.
// ---------------------------------------------------------------------------
ParticleBody addParticleBall(ParticleWorld &world, SpacePoint centre, float radius, int ringCount,
                             const ParticleMaterial &m)
{
    ParticleBody body;
    body.body = world.addBody();
    const float ring = std::max(0.0f, radius - m.radius);
    body.particles.push_back(world.addParticle(centre, m.radius, m.mass, body.body, m.drag));
    for (int i = 0; i < ringCount; i++)
    {
        const float a = 2.0f * static_cast<float>(M_PI) * static_cast<float>(i) / static_cast<float>(ringCount);
        body.particles.push_back(world.addParticle(world.space.move(centre, Vec2{std::cos(a), std::sin(a)} * ring),
                                                   m.radius, m.mass, body.body, m.drag));
    }
    for (int i = 1; i <= ringCount; i++)
    {
        const int next = i % ringCount + 1;
        world.addDistance(body.particles[0], body.particles[i], m.distanceCompliance);
        world.addDistance(body.particles[i], body.particles[next], m.distanceCompliance);
        const int previous = (i + ringCount - 2) % ringCount + 1;
        world.addAngle(body.particles[previous], body.particles[i], body.particles[next], m.angleCompliance);
        body.triangles.push_back({body.particles[0], body.particles[i], body.particles[next]});
    }
    return body;
}

// ---------------------------------------------------------------------------
// setParticleBodyVelocity — see the header.
// ---------------------------------------------------------------------------
void setParticleBodyVelocity(ParticleWorld &world, const ParticleBody &body, SpacePoint from, Vec2 v)
{
    for (int i : body.particles)
    {
        ParticleWorld::Particle &p = world.particles()[i];
        p.velocity = world.space.carried(from, p.at, v);
    }
}

} // namespace mobius
