#include "mobius/particles/particle_world.hpp"
#include <glm/geometric.hpp>
#include <algorithm>
#include <cmath>

// The shapes (ParticleWorld::Shape): rigid bodies as a pose, their corners
// walked from their middle, their contacts with the walls, the particles
// and each other. See particle_world.hpp.

namespace mobius
{
static float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
static Vec2 perp(Vec2 v) { return {-v.y, v.x}; } // v turned a quarter counter-clockwise
// v turned by angle (radians, counter-clockwise).
static Vec2 turned(Vec2 v, float angle)
{
    const float c = std::cos(angle), s = std::sin(angle);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}
// Turns (cos, sin) composed: first b, then a.
static Vec2 compose(Vec2 a, Vec2 b) { return {a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x}; }
static Vec2 undone(Vec2 t) { return {t.x, -t.y}; }

// ---------------------------------------------------------------------------
// addShape, placeShapePoint, shapeCorners — see the header. A point is
// walked from the middle along its arm (the offset turned into the
// middle's chart as the axis lies), the arm's direction carried along: the
// turn between it as it set out and as it arrived is the turn from the
// middle's chart into the point's.
// ---------------------------------------------------------------------------
int ParticleWorld::addShape(const Shape &shape)
{
    shapeBodies.push_back(shape);
    return static_cast<int>(shapeBodies.size()) - 1;
}

ParticleWorld::ShapePoint ParticleWorld::placeShapePoint(const Shape &shape, Vec2 offset) const
{
    ShapePoint out;
    out.arm = shape.axis * offset.x + perp(shape.axis) * (shape.hand * offset.y);
    const float length = out.arm.length();
    if (length < 1e-6f)
    {
        out.at = shape.at;
        return out;
    }
    const Vec2 way = out.arm * (1.0f / length);
    Vec2 carried = way;
    out.at = go(shape.at, out.arm, &carried);
    const float l = carried.length();
    if (l > 1e-6f)
        carried = carried * (1.0f / l);
    out.turn = {way.dot(carried), cross(way, carried)};
    return out;
}

std::vector<std::vector<SpacePoint>> ParticleWorld::shapeCorners(int shape) const
{
    std::vector<std::vector<SpacePoint>> out;
    const Shape &s = shapeBodies[shape];
    for (const std::vector<Vec2> &loop : s.loops)
    {
        out.emplace_back();
        for (const Vec2 c : loop)
            out.back().push_back(placeShapePoint(s, c).at);
    }
    return out;
}

// ---------------------------------------------------------------------------
// placedShape — see the header.
// ---------------------------------------------------------------------------
ParticleWorld::ShapeNear &ParticleWorld::placedShape(int shape)
{
    if (static_cast<int>(shapeNear.size()) <= shape)
        shapeNear.resize(shapeBodies.size());
    ShapeNear &near = shapeNear[shape];
    if (near.placed)
        return near;
    const Shape &s = shapeBodies[shape];
    near.corners.clear();
    near.loopStart.clear();
    for (const std::vector<Vec2> &loop : s.loops)
    {
        near.loopStart.push_back(static_cast<int>(near.corners.size()));
        for (const Vec2 c : loop)
            near.corners.push_back(placeShapePoint(s, c));
    }
    near.loopStart.push_back(static_cast<int>(near.corners.size()));
    near.placed = true;
    return near;
}

// ---------------------------------------------------------------------------
// carryAlong — see the header: the axis carried by the walk into the cell
// reached, kept a unit, and the velocity turned with it by a unit turn,
// only when it crossed (a carry's rounding, taken at every crossing, shrank
// the axis and the velocity with it: a shape lost 0.9% of its energy in
// 10 s on flat ground; turned every substep by a turn a hair over 1, one
// gained 0.3%).
// ---------------------------------------------------------------------------
void ParticleWorld::carryAlong(Shape &s, Vec2 v) const
{
    const Vec2 before = s.axis;
    const int cell = s.at.cell;
    s.at = go(s.at, v, &s.axis);
    if (s.at.cell == cell)
        return; // the same chart: nothing to turn
    const float l = s.axis.length();
    if (l < 1e-6f)
    {
        s.axis = before;
        return;
    }
    s.axis = s.axis * (1.0f / l);
    const Vec2 turn = {before.dot(s.axis), cross(before, s.axis)};
    s.velocity = compose(turn * (1.0f / turn.length()), s.velocity);
}

// ---------------------------------------------------------------------------
// moveShapes — see the header: each shape slowed by its drag, turned by its
// spin, its middle moved by its velocity along the surface (the axis
// carried into the chart reached, and the velocity with it); a fixed one
// stopped.
// ---------------------------------------------------------------------------
void ParticleWorld::moveShapes(float h)
{
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        Shape &s = shapeBodies[k];
        if (s.gone)
            continue;
        const float slow = std::exp(-s.drag * h);
        if (s.inverseInertia > 0.0f)
        {
            s.spin *= slow;
            s.axis = turned(s.axis, s.spin * h).normalized();
        }
        else
            s.spin = 0.0f;
        if (s.inverseMass > 0.0f)
        {
            s.velocity = s.velocity * slow;
            carryAlong(s, s.velocity * h);
        }
        else
            s.velocity = {0.0f, 0.0f};
        if (k < shapeNear.size())
            shapeNear[k].placed = false;
    }
}

// ---------------------------------------------------------------------------
// weightAt, velocityAt, pushAt, impulseAt — see the header. n is in the
// contact's chart, taken back into the middle's (n_m); the point's arm r:
// its weight 1/M + (r × n_m)² / I; a push of Δλ moves the middle by
// n_m Δλ / M and turns it by (r × n_m) Δλ / I; an impulse likewise changes
// the velocity and the spin.
// ---------------------------------------------------------------------------
float ParticleWorld::weightAt(const Hold &h, Vec2 n) const
{
    const Shape &s = shapeBodies[h.shape];
    const float k = cross(h.arm, turnBack(n, h.turn, false));
    return s.inverseMass + s.inverseInertia * k * k;
}

Vec2 ParticleWorld::velocityAt(const Hold &h) const
{
    const Shape &s = shapeBodies[h.shape];
    return turnBy(s.velocity + perp(h.arm) * s.spin, h.turn, false);
}

void ParticleWorld::pushAt(const Hold &h, Vec2 n, float lambda)
{
    Shape &s = shapeBodies[h.shape];
    const Vec2 m = turnBack(n, h.turn, false);
    s.axis = turned(s.axis, s.inverseInertia * cross(h.arm, m) * lambda);
    const Vec2 move = m * (s.inverseMass * lambda);
    if (move.x != 0.0f || move.y != 0.0f)
    {
        carryAlong(s, move);
    }
    shapeNear[h.shape].placed = false;
}

void ParticleWorld::impulseAt(const Hold &h, Vec2 n, float impulse)
{
    Shape &s = shapeBodies[h.shape];
    const Vec2 m = turnBack(n, h.turn, false);
    s.velocity = s.velocity + m * (s.inverseMass * impulse);
    s.spin += s.inverseInertia * cross(h.arm, m) * impulse;
}

// ---------------------------------------------------------------------------
// meetsShape, shapesMeet — see the header.
// ---------------------------------------------------------------------------
bool ParticleWorld::meetsShape(int shape, const Particle &p) const
{
    const Shape &s = shapeBodies[shape];
    if (!(s.mask & p.category) || !(p.mask & s.category) || s.body == p.body)
        return false;
    return apart.empty() || std::find(apart.begin(), apart.end(),
                                      std::make_pair(std::min(s.body, p.body), std::max(s.body, p.body))) == apart.end();
}

bool ParticleWorld::shapesMeet(int a, int b) const
{
    const Shape &s = shapeBodies[a], &o = shapeBodies[b];
    if (!(s.mask & o.category) || !(o.mask & s.category) || s.body == o.body)
        return false;
    return apart.empty() || std::find(apart.begin(), apart.end(),
                                      std::make_pair(std::min(s.body, o.body), std::max(s.body, o.body))) == apart.end();
}

// ---------------------------------------------------------------------------
// collideShapes — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapes()
{
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        const Shape &s = shapeBodies[k];
        if (!s.gone && s.inverseMass + s.inverseInertia > 0.0f && (s.mask & WALLS))
            collideShapeWalls(static_cast<int>(k));
    }
    for (const auto &[k, i] : shapeParticles)
        collideShapeParticle(k, i);
    for (const auto &[a, b] : shapePairs)
        collideShapeShape(a, b);
}

// ---------------------------------------------------------------------------
// collideShapeWalls — each corner against the walls near it, as a particle
// is (collideWalls: pushed out, the slide along the wall slowed by
// friction, the speed into it before set to bounce by restitution, none
// for slow touches), the push and the speeds at the corner moving and
// turning the whole; the corner placed again after each push (in another
// chart: the rest next substep). Then each side against the walls'
// corners near it (measured from its first corner, the side a straight
// segment in that corner's chart; a wall's corner at a side's own corner
// is that corner's against the wall): pushed out from the corner, the
// speed into it taken off.
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapeWalls(int shape)
{
    static constexpr float SLOW = 2.0f; // units/s: as bounce's
    const float radius = shapeBodies[shape].radius;
    const size_t n = placedShape(shape).corners.size();
    for (size_t c = 0; c < n; c++)
    {
        ShapePoint point = placedShape(shape).corners[c];
        Nearby &near = shapeNear[shape].walls[c];
        if (near.cell != point.at.cell)
        {
            near.cell = point.at.cell;
            near.walls.clear();
            space.wallsNear(point.at, radius + margin, near.walls);
        }
        const int cell = point.at.cell;
        for (const NearWall &wall : near.walls)
        {
            const Vec2 nearest = Vec2::closestPointOnSegment(point.at.p, wall.a, wall.b);
            const Vec2 away = point.at.p - nearest;
            const float distance = away.length();
            if (distance >= radius)
                continue;
            const Hold hold = {shape, point.arm, point.turn};
            Vec2 normal;
            if (distance > 1e-6f)
                normal = away * (1.0f / distance);
            else
            {
                normal = perp(wall.b - wall.a).normalized();
                if (normal.dot(velocityAt(hold)) > 0.0f)
                    normal = normal * -1.0f;
            }
            const float w = weightAt(hold, normal);
            if (w <= 0.0f)
                continue;
            const float push = radius - distance;
            const float before = velocityAt(hold).dot(normal);
            pushAt(hold, normal, push / w);
            // The speed into the wall: bounced, or taken off.
            const float now = velocityAt(hold).dot(normal);
            const float wanted = before < -SLOW ? -restitution * before : std::max(now, 0.0f);
            impulseAt(hold, normal, (wanted - now) / w);
            // Friction: the slide along the wall slowed by at most what
            // the push gives it.
            const Vec2 along = perp(normal);
            const float slide = velocityAt(hold).dot(along);
            const float wt = weightAt(hold, along);
            if (std::fabs(slide) > 1e-6f && wt > 0.0f)
            {
                const float cut = std::min(std::fabs(slide), friction * push / substepTime);
                impulseAt(hold, along, (slide > 0.0f ? -cut : cut) / wt);
            }
            point = placedShape(shape).corners[c];
            if (point.at.cell != cell)
                break;
        }
    }
    ShapeNear &near = placedShape(shape);
    for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
        for (int c = near.loopStart[l]; c < near.loopStart[l + 1]; c++)
        {
            const int next = c + 1 < near.loopStart[l + 1] ? c + 1 : near.loopStart[l];
            ShapeNear &placed = placedShape(shape);
            const ShapePoint a = placed.corners[c], b = placed.corners[next];
            if (placed.sideCell[c] != a.at.cell)
            {
                placed.sideCell[c] = a.at.cell;
                placed.sideCorners[c].clear();
                cornersNear(a.at, (b.arm - a.arm).length() + radius + 2.0f * margin, placed.sideCorners[c]);
            }
            Vec2 turn;
            const Vec2 side = towards(a.at, b.at, turn);
            const float lengthSq = side.lengthSq();
            if (lengthSq < 1e-12f)
                continue;
            for (const Vec2 corner : placed.sideCorners[c])
            {
                const Vec2 to = corner - a.at.p;
                const float s = to.dot(side) / lengthSq;
                if (s <= 0.0f || s >= 1.0f)
                    continue;
                const Vec2 away = side * s - to; // from the wall's corner to the side
                const float distance = away.length();
                if (distance >= radius)
                    continue;
                Vec2 normal = distance > 1e-6f ? away * (1.0f / distance) : perp(side).normalized() * -1.0f;
                const Hold hold = {shape, a.arm + (b.arm - a.arm) * s,
                                   s < 0.5f ? a.turn : compose(undone(turn), b.turn)};
                const float w = weightAt(hold, normal);
                if (w <= 0.0f)
                    continue;
                const float into = velocityAt(hold).dot(normal);
                pushAt(hold, normal, (radius - distance) / w);
                if (into < 0.0f)
                    impulseAt(hold, normal, -into / w);
                break; // moved: its other corners next substep
            }
        }
}

// ---------------------------------------------------------------------------
// collideShapeParticle — the particle against the shape's outline: its
// corners seen from the particle, each side a straight segment in its
// chart, the side it overlaps most pushed apart from it as two particles
// are (collideParticles), the shape's share by its weight at the side's
// nearest point (measured from the nearer of the side's corners), the speed
// at which they still close taken off (inelastic, momentum kept).
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapeParticle(int shape, int particle)
{
    Particle &p = points[particle];
    const ShapeNear &near = placedShape(shape);
    const size_t n = near.corners.size();
    const float reach = p.radius + shapeBodies[shape].radius;
    std::vector<Vec2> to(n), turns(n);
    for (size_t c = 0; c < n; c++)
        to[c] = towards(p.at, near.corners[c].at, turns[c]);
    float best = 0.0f, bestS = 0.0f;
    int bestC = -1, bestNext = -1;
    Vec2 bestAway = {0.0f, 0.0f};
    for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
        for (int c = near.loopStart[l]; c < near.loopStart[l + 1]; c++)
        {
            const int next = c + 1 < near.loopStart[l + 1] ? c + 1 : near.loopStart[l];
            const Vec2 A = to[c], side = to[next] - A;
            const float lengthSq = side.lengthSq();
            const float s = lengthSq > 1e-12f ? std::clamp(-A.dot(side) / lengthSq, 0.0f, 1.0f) : 0.0f;
            const Vec2 away = (A + side * s) * -1.0f; // from the side's nearest point to p
            const float overlap = reach - away.length();
            if (overlap > best)
            {
                best = overlap;
                bestS = s;
                bestC = c;
                bestNext = next;
                bestAway = away;
            }
        }
    if (bestC < 0)
        return;
    const float distance = bestAway.length();
    const Vec2 normal = distance > 1e-6f ? bestAway * (1.0f / distance)
                                         : perp(to[bestNext] - to[bestC]).normalized() * -1.0f;
    const int end = bestS < 0.5f ? bestC : bestNext;
    const Hold hold = {shape, near.corners[bestC].arm + (near.corners[bestNext].arm - near.corners[bestC].arm) * bestS,
                       compose(undone(turns[end]), near.corners[end].turn)};
    const float wp = p.inverseMass, w = wp + weightAt(hold, normal);
    if (w <= 0.0f)
        return;
    const float lambda = best / w;
    place(p, normal * (wp * lambda));
    pushAt(hold, normal * -1.0f, lambda);
    const float closing = (velocityAt(hold) - p.velocity).dot(normal);
    if (closing > 0.0f)
    {
        const float impulse = closing / w;
        p.velocity = p.velocity + normal * (wp * impulse);
        impulseAt(hold, normal * -1.0f, impulse);
    }
}

// ---------------------------------------------------------------------------
// collideShapeShape — each one's corners against the other's outline, as a
// particle against it (collideShapeParticle), the corner's shape pushed by
// its weight at the corner, the other's at its side's nearest point; both
// placed again before each corner.
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapeShape(int a, int b)
{
    const float reach = shapeBodies[a].radius + shapeBodies[b].radius;
    for (int round = 0; round < 2; round++)
    {
        const int x = round == 0 ? a : b, y = round == 0 ? b : a;
        const size_t corners = placedShape(x).corners.size();
        for (size_t k = 0; k < corners; k++)
        {
            const ShapePoint point = placedShape(x).corners[k];
            const ShapeNear &other = placedShape(y);
            const size_t n = other.corners.size();
            std::vector<Vec2> to(n), turns(n);
            for (size_t c = 0; c < n; c++)
                to[c] = towards(point.at, other.corners[c].at, turns[c]);
            float best = 0.0f, bestS = 0.0f;
            int bestC = -1, bestNext = -1;
            Vec2 bestAway = {0.0f, 0.0f};
            for (size_t l = 0; l + 1 < other.loopStart.size(); l++)
                for (int c = other.loopStart[l]; c < other.loopStart[l + 1]; c++)
                {
                    const int next = c + 1 < other.loopStart[l + 1] ? c + 1 : other.loopStart[l];
                    const Vec2 A = to[c], side = to[next] - A;
                    const float lengthSq = side.lengthSq();
                    const float s = lengthSq > 1e-12f ? std::clamp(-A.dot(side) / lengthSq, 0.0f, 1.0f) : 0.0f;
                    const Vec2 away = (A + side * s) * -1.0f;
                    const float overlap = reach - away.length();
                    if (overlap > best)
                    {
                        best = overlap;
                        bestS = s;
                        bestC = c;
                        bestNext = next;
                        bestAway = away;
                    }
                }
            if (bestC < 0)
                continue;
            const float distance = bestAway.length();
            const Vec2 normal = distance > 1e-6f ? bestAway * (1.0f / distance)
                                                 : perp(to[bestNext] - to[bestC]).normalized() * -1.0f;
            const int end = bestS < 0.5f ? bestC : bestNext;
            const Hold mine = {x, point.arm, point.turn};
            const Hold theirs = {y, other.corners[bestC].arm + (other.corners[bestNext].arm - other.corners[bestC].arm) * bestS,
                                 compose(undone(turns[end]), other.corners[end].turn)};
            const float w = weightAt(mine, normal) + weightAt(theirs, normal);
            if (w <= 0.0f)
                continue;
            const float lambda = best / w;
            pushAt(mine, normal, lambda);
            pushAt(theirs, normal * -1.0f, lambda);
            const float closing = (velocityAt(theirs) - velocityAt(mine)).dot(normal);
            if (closing > 0.0f)
            {
                impulseAt(mine, normal, closing / w);
                impulseAt(theirs, normal * -1.0f, closing / w);
            }
        }
    }
}

} // namespace mobius
