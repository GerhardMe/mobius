#include "mobius/particles/particle_world.hpp"
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <algorithm>
#include <cmath>

namespace mobius
{
static Vec2 perp(Vec2 v) { return {-v.y, v.x}; } // v turned a quarter counter-clockwise

// How steeply a solid's distance may at least be taken to grow along the
// surface (its way out laid into the chart): where its side lies along the
// surface (a box's face sinking flat through it) the edge is nowhere near
// and the way out is no way at all; so taken, a point inside is pushed
// out by at most twenty times its depth a substep, and finds the edge in a
// few.
static constexpr float LEAST_SLOPE = 0.05f;
// The steps of the search for a side's deepest point in a solid (each a
// third of what is left off: 0.67²⁴, a ten-thousandth of the side).
static constexpr int SIDE_STEPS = 24;
// What rounding may make of a distance in 3D, far from the space's middle (units).
static constexpr float SURE = 0.1f;

// ---------------------------------------------------------------------------
// Solid::distance, velocityAt, extent — see the header. A rounded box's
// distance: the point brought into the box's frame (its middle at 0, its
// sides along the axes), folded into one corner (|q|), its reach past the
// box's half sizes; outside, the length of what lies past them, inside
// the nearest side's (the most negative's least), less the rounding. A
// diamond's: from the plane of the face the point lies over (|q|·k = 1,
// k the tips' 1 / half), its distance not true past its edges and tips
// (less), but true on and near the faces, where the surface cuts it: the
// cross-section's edge, and the way out there, are exact.
// ---------------------------------------------------------------------------
float ParticleWorld::Solid::distance(glm::vec3 at, glm::vec3 &way) const
{
    const glm::vec3 q = glm::conjugate(turn) * (at - where());
    if (form == Form::Diamond)
    {
        const glm::vec3 k = 1.0f / glm::max(half, glm::vec3(1e-6f));
        const float across = glm::length(k);
        const glm::vec3 side(q.x >= 0.0f ? 1.0f : -1.0f, q.y >= 0.0f ? 1.0f : -1.0f, q.z >= 0.0f ? 1.0f : -1.0f);
        way = turn * (side * k / across);
        return (glm::dot(glm::abs(q), k) - 1.0f) / across - radius;
    }
    const glm::vec3 past = glm::abs(q) - half;
    const glm::vec3 out = glm::max(past, glm::vec3(0.0f));
    const float outside = glm::length(out);
    const glm::vec3 side(q.x >= 0.0f ? 1.0f : -1.0f, q.y >= 0.0f ? 1.0f : -1.0f, q.z >= 0.0f ? 1.0f : -1.0f);
    glm::vec3 local(0.0f);
    float d;
    if (outside > 0.0f)
    {
        local = out * side / outside;
        d = outside;
    }
    else
    {
        const int k = past.x >= past.y && past.x >= past.z ? 0 : past.y >= past.z ? 1 : 2;
        local[k] = side[k];
        d = past[k];
    }
    way = turn * local;
    return d - radius;
}

glm::vec3 ParticleWorld::Solid::where() const
{
    if (period <= 0.0f)
        return middle;
    return middle + swing * static_cast<float>(std::sin(2.0 * M_PI * time / period));
}

glm::vec3 ParticleWorld::Solid::velocityAt(glm::vec3 at) const
{
    glm::vec3 v = velocity + glm::cross(spin, at - where());
    if (period > 0.0f)
    {
        const double rate = 2.0 * M_PI / period;
        v += swing * static_cast<float>(rate * std::cos(rate * time));
    }
    return v;
}

float ParticleWorld::Solid::extent() const
{
    return (form == Form::Diamond ? std::max({half.x, half.y, half.z}) : glm::length(half)) + radius;
}

// ---------------------------------------------------------------------------
// moveSolids — see the header: each moved by its velocity, its clock on
// (the swing's), and turned about its middle by its spin.
// ---------------------------------------------------------------------------
void ParticleWorld::moveSolids(float h)
{
    for (Solid &s : solids)
    {
        s.middle += s.velocity * h;
        if (s.period > 0.0f)
            s.time = std::fmod(s.time + h, static_cast<double>(s.period));
        const float rate = glm::length(s.spin);
        if (rate > 0.0f)
            s.turn = glm::normalize(glm::angleAxis(rate * h, s.spin / rate) * s.turn);
    }
}

// ---------------------------------------------------------------------------
// gatherSolids — see the header: what lies within a solid's extent, its
// travel in the step (twice, as the margin takes the particles'), and the
// thing's own reach and margin, by 3D distance (never more than along the
// surface). Those that meet the walls only.
// ---------------------------------------------------------------------------
void ParticleWorld::gatherSolids(float stepTime)
{
    solidParticles.clear();
    solidShapes.clear();
    for (size_t k = 0; k < solids.size(); k++)
    {
        const Solid &s = solids[k];
        const float extent = s.extent();
        const float swinging = s.period > 0.0f ? 2.0f * static_cast<float>(M_PI) / s.period * glm::length(s.swing) : 0.0f;
        const float travel =
            2.0f * stepTime * (glm::length(s.velocity) + swinging + glm::length(s.spin) * extent);
        const float reach = extent + travel + 2.0f * margin;
        for (size_t i = 0; i < points.size(); i++)
        {
            const Particle &p = points[i];
            if (p.gone || p.inverseMass <= 0.0f || !(p.mask & WALLS))
                continue;
            const glm::vec3 d = space.position(p.at) - s.where();
            const float r = reach + p.radius;
            if (glm::dot(d, d) < r * r)
                solidParticles.push_back({static_cast<int>(k), static_cast<int>(i)});
        }
        for (size_t j = 0; j < shapeBodies.size(); j++)
        {
            const Shape &o = shapeBodies[j];
            if (o.gone || o.inverseMass + o.inverseInertia <= 0.0f || !(o.mask & WALLS))
                continue;
            const glm::vec3 d = space.position(o.at) - s.where();
            const float r = reach + shapeNear[j].reach;
            if (glm::dot(d, d) < r * r)
                solidShapes.push_back({static_cast<int>(k), static_cast<int>(j)});
        }
    }
}

// ---------------------------------------------------------------------------
// solidPush — see the header. The solid's distance d at the point and its
// way out (3D) laid into the chart, g: along the surface the distance
// grows at |g| a unit, so the cross-section's edge lies d / |g| away (to
// first order; inside, behind), and a point of reach r overlaps it by
// r − d / |g|. At a fixed point the distance changes at −(way · v) (v the
// solid's velocity there), so the edge moves out at (way · v) / |g|. In
// 3D the point lies at least d from the solid, along the surface farther:
// d ≥ r meets nothing.
// ---------------------------------------------------------------------------
bool ParticleWorld::solidPush(const Solid &solid, SpacePoint at, glm::vec3 position, float reach, Vec2 &out,
                              float &push, float &edgeSpeed) const
{
    glm::vec3 way;
    const float d = solid.distance(position, way);
    if (d >= reach)
        return false;
    Vec2 g = space.inChart(at, way);
    float slope = g.length();
    if (slope > 1e-6f)
        out = g * (1.0f / slope);
    else
    {
        // Its side lies along the surface here: out the way from its middle.
        const Vec2 from = space.inChart(at, position - solid.where());
        out = from.lengthSq() > 1e-12f ? from.normalized() : Vec2{1.0f, 0.0f};
    }
    slope = std::max(slope, LEAST_SLOPE);
    const float along = d / slope;
    if (along >= reach)
        return false;
    push = reach - along;
    edgeSpeed = std::clamp(glm::dot(way, solid.velocityAt(position)) / slope, -CORRECTION_SPEED, CORRECTION_SPEED);
    return true;
}

// ---------------------------------------------------------------------------
// collideSolids — see the header. A particle: its speed out at least the
// edge's (it rides with it, no bounce: shoved, not batted, as by an
// obstacle), its slide along it against the solid's own motion there cut
// back by friction (by up to friction × how far it is pushed, as at a
// wall), then pushed out (place: the speed is the pass above's).
// ---------------------------------------------------------------------------
void ParticleWorld::collideSolids()
{
    for (const auto &[k, i] : solidParticles)
    {
        Particle &p = points[i];
        const Solid &s = solids[k];
        const glm::vec3 at = space.position(p.at);
        Vec2 normal;
        float push, edge;
        if (!solidPush(s, p.at, at, p.radius, normal, push, edge))
            continue;
        const float out = p.velocity.dot(normal);
        if (out < edge)
            p.velocity = p.velocity + normal * (edge - out);
        const Vec2 relative = p.velocity - space.inChart(p.at, s.velocityAt(at));
        const Vec2 slide = relative - normal * relative.dot(normal);
        const float slideSpeed = slide.length();
        if (slideSpeed > 1e-6f)
            p.velocity = p.velocity - slide * std::min(1.0f, friction * push / (slideSpeed * substepTime));
        place(p, normal * push);
    }
    for (const auto &[k, j] : solidShapes)
        collideSolidShape(k, j);
}

// ---------------------------------------------------------------------------
// collideSolidShape — each corner (round, of the shape's radius) against
// the solid as a particle is, the push and speeds at the corner moving and
// turning the whole (as at a wall: collideShapeWalls); then each side at
// its deepest point in the solid, the side a straight chord between its
// corners in 3D (a solid is convex, so its distance along a line has one
// least: found by thirds), seen from its first corner's chart. The corners
// placed again after each push. A side that cannot reach the solid is not
// searched: going along it the distance falls no faster than one goes, so it is
// nowhere less than half of what its two ends' come to less its length (each
// solid near a creature's head, touching or not, had all its sides searched, 48
// distances each: a third of the step beside six of Displaced's eggs).
// ---------------------------------------------------------------------------
void ParticleWorld::collideSolidShape(int solid, int shape)
{
    const Solid &s = solids[solid];
    const float radius = shapeBodies[shape].radius;
    auto meet = [&](const Hold &hold, SpacePoint at, glm::vec3 position)
    {
        Vec2 normal;
        float push, edge;
        if (!solidPush(s, at, position, radius, normal, push, edge))
            return;
        const float w = weightAt(hold, normal);
        if (w <= 0.0f)
            return;
        pushAt(hold, normal, push / w);
        const float now = velocityAt(hold).dot(normal);
        if (now < edge)
            impulseAt(hold, normal, (edge - now) / w);
        const Vec2 along = perp(normal);
        const float slide = (velocityAt(hold) - space.inChart(at, s.velocityAt(position))).dot(along);
        const float wt = weightAt(hold, along);
        if (std::fabs(slide) > 1e-6f && wt > 0.0f)
        {
            const float cut = std::min(std::fabs(slide), friction * push / substepTime);
            impulseAt(hold, along, (slide > 0.0f ? -cut : cut) / wt);
        }
    };
    const size_t n = placedShape(shape).corners.size();
    for (size_t c = 0; c < n; c++)
    {
        const ShapePoint point = placedShape(shape).corners[c];
        meet({shape, point.arm, point.turn}, point.at, space.position(point.at));
    }
    const std::vector<int> loopStart = placedShape(shape).loopStart;
    for (size_t l = 0; l + 1 < loopStart.size(); l++)
        for (int c = loopStart[l]; c < loopStart[l + 1]; c++)
        {
            const int next = c + 1 < loopStart[l + 1] ? c + 1 : loopStart[l];
            const ShapePoint a = placedShape(shape).corners[c], b = placedShape(shape).corners[next];
            const glm::vec3 A = space.position(a.at), B = space.position(b.at);
            glm::vec3 way;
            if (0.5f * (s.distance(A, way) + s.distance(B, way) - glm::length(B - A)) > radius + SURE)
                continue;
            float lo = 0.0f, hi = 1.0f;
            for (int step = 0; step < SIDE_STEPS; step++)
            {
                const float u = lo + (hi - lo) / 3.0f, v = hi - (hi - lo) / 3.0f;
                if (s.distance(A + (B - A) * u, way) < s.distance(A + (B - A) * v, way))
                    hi = v;
                else
                    lo = u;
            }
            const float t = 0.5f * (lo + hi);
            if (t <= 1e-3f || t >= 1.0f - 1e-3f)
                continue; // at a corner: the corner's
            Turn turn;
            towards(a.at, b.at, turn);
            meet({shape, a.arm + (b.arm - a.arm) * t, t < 0.5f ? a.turn : turn.inverse().after(b.turn)}, a.at,
                 A + (B - A) * t);
        }
}

} // namespace mobius
