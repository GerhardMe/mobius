#pragma once
#include "mobius/core/space_point.hpp"
#include "mobius/core/turn.hpp"
#include "mobius/surface/surface.hpp"
#include "mobius/surface/walls.hpp"
#include <glm/vec3.hpp>
#include <array>
#include <cstdint>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// The space particles live in (docs/CURVED_SPACE.md, stage E): what the
// particle engine (ParticleWorld) asks of it, so one engine runs on the flat
// level and on a map's surface. Every answer is local to a particle: in its
// own cell's chart (SpacePoint), so a constraint is measured where its
// particles are, and curvature bends what cannot keep its shape there.
// ---------------------------------------------------------------------------

// A wall near a particle: a segment in that particle's chart.
struct NearWall
{
    Vec2 a, b;
};

// How one cell's chart lies in another's, kept by a join for its two
// particles' cells (from: the particle it measures from; to: the other):
// worked out again only when either particle is in another cell, so the
// solver does not search the surface between two particles every substep.
// Same: one cell. Side: to across one side of from (to's chart is from's
// turned (turn: after a mirror across a one-sided surface's seam), then
// moved by shift: the side's own numbers). Unfolded: a point q of to's
// chart lies at turn(q) + shift in from's. Far: neither (the 3D offset,
// worked out each time).
struct ChartLink
{
    enum Kind : int32_t
    {
        None,
        Same,
        Side,
        Unfolded,
        Far
    };
    Kind kind = None;
    int from = -1, to = -1;
    Turn turn;
    Vec2 shift = {0.0f, 0.0f};
};

// A triangle as the particles' surface holds it: its chart (Surface::Chart:
// the corners, each side's turn and shift into the neighbour's chart and
// its number there), its neighbours, its chart in 3D (corner 0, the x and y
// axes) and 1 / the cross product of corners 1 and 2 (to tell a chart
// point's corner weights). All in one record, so the mesh is one array.
struct MeshCell
{
    std::array<Vec2, 3> corner;
    std::array<float, 3> turnCos, turnSin;
    std::array<Vec2, 3> shift;
    std::array<int, 3> twin;
    std::array<bool, 3> mirror;
    std::array<int, 3> neighbours; // across each side; -1 across an open edge
    glm::vec3 origin, x, y;
    float inverseDet;
    Turn turn(int k) const { return {turnCos[k], turnSin[k], mirror[k]}; }
};

class ParticleSpace
{
public:
    explicit ParticleSpace(bool flat) : flat(flat) {}
    virtual ~ParticleSpace() = default;

    // Whether this is the flat level (one cell; move and between plain
    // vector sums): the engine then does them itself, inline.
    const bool flat;

    // The point reached from `from` going straight along v (a vector in
    // from's chart) for v's length; carry, if given (a vector in from's
    // chart), is turned into the chart of the point reached; mirrored, if
    // given, flipped where that chart sees things mirrored against from's
    // (the walk crossed a one-sided surface's seam: what has a hand, a
    // shape's, an angle's, changes it).
    virtual SpacePoint move(SpacePoint from, Vec2 v, Vec2 *carry = nullptr, bool *mirrored = nullptr) const = 0;

    // The vector from a to b, in a's chart: the way and the distance along
    // the space (b near a: a few particle spacings).
    virtual Vec2 between(SpacePoint a, SpacePoint b) const = 0;
    // The surface's normal at p, smooth across it (each triangle's corners'
    // normals blended by where p lies). Here (a space that does not say):
    // the chart's own up.
    virtual glm::vec3 smoothNormal(SpacePoint) const { return {0.0f, 0.0f, 1.0f}; }
    // The same, and the turn that takes a vector in a's chart into b's
    // (what carried does): one question instead of three, for the solver,
    // which turns each correction into its particle's chart. Here (a space
    // that does not say): the turn between the way there and the way back
    // (never a mirror).
    virtual Vec2 between(SpacePoint a, SpacePoint b, Turn &turn) const
    {
        const Vec2 ab = between(a, b);
        turn = {};
        if (a.cell != b.cell)
        {
            const Vec2 back = between(b, a) * -1.0f;
            const float la = ab.length(), lb = back.length();
            if (la >= 1e-6f && lb >= 1e-6f)
                turn = Turn::between(ab * (1.0f / la), back * (1.0f / lb), false);
        }
        return ab;
    }

    // The link brought up to date for the cells from and to (see
    // ChartLink), and the way and turn of between(a, b, turn) from it
    // (a.cell and b.cell the link's): what that would give, without
    // searching. Here (a space that does not say): Far, between asked each
    // time.
    virtual void link(ChartLink &l, int from, int to) const
    {
        l.kind = from == to ? ChartLink::Same : ChartLink::Far;
        l.from = from;
        l.to = to;
    }
    // A cell's typical size (level units; 0: none, the flat level): how
    // finely a shape is cut to be drawn (meshBodies).
    virtual float cellSize() const { return 0.0f; }
    virtual Vec2 between(SpacePoint a, SpacePoint b, Turn &turn, const ChartLink &) const
    {
        return between(a, b, turn);
    }

    // Where a point is in 3D (level units), to find quickly which particles
    // may touch.
    virtual glm::vec3 position(SpacePoint p) const = 0;
    // A 3D vector as p's chart sees it: its part along the surface there,
    // in the chart's terms (a solid's way out, its velocity). Here (a space
    // that does not say): along the chart's axes as position lays them.
    virtual Vec2 inChart(SpacePoint p, glm::vec3 v) const
    {
        const glm::vec3 o = position(p);
        const glm::vec3 x = position({p.cell, p.p + Vec2{1.0f, 0.0f}}) - o;
        const glm::vec3 y = position({p.cell, p.p + Vec2{0.0f, 1.0f}}) - o;
        return {v.x * x.x + v.y * x.y + v.z * x.z, v.x * y.x + v.y * y.y + v.z * y.z};
    }

    // The walls within reach of p, as segments in p's chart (appended).
    virtual void wallsNear(SpacePoint p, float reach, std::vector<NearWall> &out) const = 0;

    // v, a vector in from's chart, as seen in to's (turned as the way from
    // `from` to `to` is turned between the two charts; to near from).
    Vec2 carried(SpacePoint from, SpacePoint to, Vec2 v) const
    {
        if (from.cell == to.cell)
            return v;
        // (The turn between the way there and the way back, as it always
        // was; where the charts see each other mirrored, the charts' own.)
        Turn turn;
        const Vec2 a = between(from, to, turn), b = between(to, from) * -1.0f;
        if (turn.mirror)
            return turn.apply(v);
        const float la = a.length(), lb = b.length();
        if (la < 1e-6f || lb < 1e-6f)
            return v;
        const float c = a.dot(b) / (la * lb), s = (a.x * b.y - a.y * b.x) / (la * lb);
        return {c * v.x - s * v.y, s * v.x + c * v.y};
    }
};

// ---------------------------------------------------------------------------
// SurfaceParticleSpace — a map's surface (docs/CURVED_SPACE.md, stage E, P6):
// the cells its triangles, each point in its triangle's own chart
// (Surface::charts); its walls the walls laid on the triangles
// (SurfaceWalls), and its open edge.
//
// move walks the surface as the eyes' rays do (walkSurfaceRay), off an open
// edge stopping there. between: in one triangle the difference; in a
// neighbour the point unfolded across their shared side; farther (a
// particle's neighbours lie a few units off: across a corner, or several
// small triangles away at the throat) unfolded the same way through the
// triangles between (unfold), so the way, the length and the turn between
// the charts are all the mesh's own. (They were the 3D offset laid into a's
// plane and a's axes laid into b's: near enough in length, but a turn and a
// way that did not agree with each other, so the joins' corrections did
// work of their own: a rigid lattice forced through the throat left it with
// 18% more energy than it came with.) Only where b is not reached within
// UNFOLD_MOST triangles (across the gap between the wormhole's sheets) the
// 3D offset still.
// wallsNear unfolds the triangles round p into its chart, outwards while
// their sides lie within reach, and brings their walls along, and the
// surface's open edge among their sides as walls too.
// ---------------------------------------------------------------------------
class SurfaceParticleSpace final : public ParticleSpace
{
public:
    SurfaceParticleSpace(const Surface &surface, const SurfaceWalls &walls);

    SpacePoint move(SpacePoint from, Vec2 v, Vec2 *carry = nullptr, bool *mirrored = nullptr) const override;
    Vec2 between(SpacePoint a, SpacePoint b) const override;
    Vec2 between(SpacePoint a, SpacePoint b, Turn &turn) const override;
    void link(ChartLink &l, int from, int to) const override;
    Vec2 between(SpacePoint a, SpacePoint b, Turn &turn, const ChartLink &l) const override;
    glm::vec3 position(SpacePoint p) const override
    {
        const MeshCell &f = cells[p.cell];
        return f.origin + f.x * p.p.x + f.y * p.p.y;
    }
    Vec2 inChart(SpacePoint p, glm::vec3 v) const override
    {
        const MeshCell &f = cells[p.cell];
        return {v.x * f.x.x + v.y * f.x.y + v.z * f.x.z, v.x * f.y.x + v.y * f.y.y + v.z * f.y.z};
    }
    // The mesh as the particles hold it (see MeshCell), and the walls.
    const std::vector<MeshCell> &mesh() const { return cells; }
    const SurfaceWalls &wallList() const { return walls; }
    void wallsNear(SpacePoint p, float reach, std::vector<NearWall> &out) const override;
    glm::vec3 smoothNormal(SpacePoint p) const override;
    // A cell's typical size: the mesh's mean edge length.
    float cellSize() const override { return meanEdge; }

    static constexpr int UNFOLD_MOST = 4096;

private:
    // Triangle to's chart laid into from's: a point p of to's lands at
    // turn(p) + shift (found: whether it was reached). Breadth first across shared sides from `from` (so
    // the same each time), kept per pair (per thread: the solver's threads
    // ask at once; for this space only, by its serial); false if `to` is not
    // reached within UNFOLD_MOST triangles.
    struct Unfold
    {
        Turn turn;
        Vec2 shift = {0.0f, 0.0f};
        bool found = true;
    };
    bool unfold(int from, int to, Unfold &out) const;
    // Between a and b where neither one triangle, a neighbour nor
    // unfolded reaches (across the gap between the wormhole's sheets).
    Vec2 farBetween(SpacePoint a, SpacePoint b, Turn &turn) const;
    unsigned serial;
    const SurfaceWalls &walls;
    std::vector<MeshCell> cells;
    // Per cell, its corners' normals (the triangles round each vertex
    // weighed by their area): smoothNormal's.
    std::vector<std::array<glm::vec3, 3>> cornerNormals;
    float meanEdge; // the mesh's mean edge length (see cellSize)
    bool oneSided = false; // some side mirrored (a Möbius strip's seam)
    // The cells as walkSurfaceRay asks for a mesh: charts[t], neighbours[t].
    struct Charts
    {
        const MeshCell *cells;
        const MeshCell &operator[](int t) const { return cells[t]; }
    };
    struct Neighbours
    {
        const MeshCell *cells;
        const std::array<int, 3> &operator[](int t) const { return cells[t].neighbours; }
    };
    struct Walked
    {
        Charts charts;
        Neighbours neighbours;
    };
    Walked walked() const { return {{cells.data()}, {cells.data()}}; }
};

} // namespace mobius
