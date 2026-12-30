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

// ---------------------------------------------------------------------------
// addShape, placeShapePoint, shapeCorners — see the header. A point's arm:
// the offset turned into the middle's chart as the axis lies. On a surface
// it is laid from the middle in the surface's smooth tangent plane there
// (its normal blended across the triangle: smoothNormal), as far as lands
// it its arm's length along the surface (tan θ / θ, θ the turn of the
// normal from the middle to where a walk along the arm ends), and the
// point is the surface's whose smooth normal runs through where that lands
// (found from the walk's end); the turn from the middle's chart into the
// point's: the arm's way there, laid into the point's triangle. A walk alone was exact but not continuous:
// the mesh's curvature sits at its vertices, so a walk passing a vertex on
// one side ended apart from one passing on the other, and a square of 30
// sliding over the hump's crest had its corners hop by up to 0.43 units.
// On flat ground the two are the same. (The flat level walks.)
// ---------------------------------------------------------------------------
int ParticleWorld::addShape(const Shape &shape)
{
    shapeBodies.push_back(shape);
    return static_cast<int>(shapeBodies.size()) - 1;
}

ParticleWorld::ShapePoint ParticleWorld::placeShapePoint(const Shape &shape, Vec2 offset, const SpacePoint *near) const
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
    bool mirrored = false; // the point's chart mirrored against the middle's
    // (Where it lay is no help once the shape has been put somewhere far off:
    // the search from there ended anywhere on the way.)
    if (near && !space.flat)
    {
        const glm::vec3 d = space.position(*near) - space.position(shape.at);
        if (glm::dot(d, d) > 4.0f * length * length)
            near = nullptr;
    }
    if (space.flat || !near)
        out.at = go(shape.at, out.arm, &carried, &mirrored);
    else
        out.at = *near;
    if (!space.flat)
    {
        // (A chart's axes in 3D: where a unit step along each lands.)
        auto axes = [&](int cell, glm::vec3 &x, glm::vec3 &y) {
            const glm::vec3 o = space.position({cell, {0.0f, 0.0f}});
            x = space.position({cell, {1.0f, 0.0f}}) - o;
            y = space.position({cell, {0.0f, 1.0f}}) - o;
        };
        const glm::vec3 middle = space.position(shape.at), normal = space.smoothNormal(shape.at);
        // The arm in 3D, in the middle's triangle, turned into the smooth
        // tangent plane by the least turn that takes the triangle's normal
        // to the smooth one (keeping its length: laid across, it was
        // shortened differently in each triangle, and the corners hopped as
        // the middle crossed between them).
        glm::vec3 fx, fy;
        axes(shape.at.cell, fx, fy);
        const glm::vec3 inChart = fx * out.arm.x + fy * out.arm.y, face = glm::cross(fx, fy);
        const glm::vec3 axis = glm::cross(face, normal);
        const float sine = glm::length(axis), cosine = glm::dot(face, normal);
        glm::vec3 laid = inChart;
        if (sine > 1e-7f)
        {
            const glm::vec3 k = axis / sine;
            laid = inChart * cosine + glm::cross(k, inChart) * sine + k * (glm::dot(k, inChart) * (1.0f - cosine));
        }
        const float l = glm::length(laid);
        if (l > 1e-9f)
        {
            // Laid out as far as lands it its arm's length along the
            // surface: as on a sphere bent by the angle between the normals
            // at the middle and where the walk ended (θ: tan θ / θ).
            // (|dot|: the two charts' normals may face apart, across a
            // one-sided surface's seam.)
            const float turn =
                std::acos(std::clamp(std::fabs(glm::dot(normal, space.smoothNormal(out.at))), 0.0f, 1.0f));
            const float reach = turn > 1e-4f ? length * std::tan(std::min(turn, 1.2f)) / std::min(turn, 1.2f) : length;
            const glm::vec3 there = middle + laid * (reach / l);
            // The surface point whose smooth normal runs through there:
            // from where the walk ended, moved along the surface by what of
            // the way there lies across the normal, until still.
            for (int k = 0; k < 8; k++)
            {
                const glm::vec3 p = space.position(out.at), n = space.smoothNormal(out.at);
                const glm::vec3 off = (there - p) - n * glm::dot(there - p, n);
                glm::vec3 x, y;
                axes(out.at.cell, x, y);
                const Vec2 step = {glm::dot(off, x), glm::dot(off, y)};
                if (step.lengthSq() < 1e-6f) // within a thousandth of a unit
                    break;
                out.at = space.move(out.at, step);
            }
            glm::vec3 x, y;
            axes(out.at.cell, x, y);
            carried = {glm::dot(laid, x), glm::dot(laid, y)};
            // Mirrored where the point's chart faces apart from the
            // middle's (near enough on a shape's span: across a seam).
            mirrored = glm::dot(glm::cross(x, y), face) < 0.0f;
        }
    }
    const float l = carried.length();
    if (l > 1e-6f)
        carried = carried * (1.0f / l);
    out.turn = Turn::between(way, carried, mirrored);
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
// shapeAt — see the header: the point seen from each shape's middle, in its
// frame; inside a loop (even-odd), or within its radius of a side.
// ---------------------------------------------------------------------------
int ParticleWorld::shapeAt(SpacePoint p, Vec2 &offset) const
{
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        const Shape &s = shapeBodies[k];
        if (s.gone)
            continue;
        const Vec2 d = towards(s.at, p);
        const Vec2 o = {d.dot(s.axis), s.hand * d.dot(perp(s.axis))};
        bool inside = false;
        float nearest = 1e30f;
        for (const std::vector<Vec2> &loop : s.loops)
            for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
            {
                const Vec2 a = loop[i], b = loop[j];
                if ((a.y > o.y) != (b.y > o.y) && o.x < (b.x - a.x) * (o.y - a.y) / (b.y - a.y) + a.x)
                    inside = !inside;
                nearest = std::min(nearest, (o - Vec2::closestPointOnSegment(o, a, b)).length());
            }
        if (inside || nearest <= s.radius)
        {
            offset = o;
            return static_cast<int>(k);
        }
    }
    return -1;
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
    // Each corner found from where it lay last (if it has been placed).
    std::vector<ShapePoint> before;
    before.swap(near.corners);
    near.loopStart.clear();
    for (const std::vector<Vec2> &loop : s.loops)
    {
        near.loopStart.push_back(static_cast<int>(near.corners.size()));
        for (const Vec2 c : loop)
        {
            const size_t k = near.corners.size();
            near.corners.push_back(placeShapePoint(s, c, k < before.size() ? &before[k].at : nullptr));
        }
    }
    near.loopStart.push_back(static_cast<int>(near.corners.size()));
    near.placed = true;
    if (before.size() != near.corners.size())
        near.hops++;
    else
    {
        float farthest = 0.0f;
        for (size_t c = 0; c < before.size(); c++)
            near.movedOn(before[c].at, near.corners[c].at, farthest);
        near.travelled += std::sqrt(farthest);
    }
    return near;
}

// ---------------------------------------------------------------------------
// movedOn, forgetApart — see the header. farthest: the square of the farthest any
// corner went in this move, so far.
// ---------------------------------------------------------------------------
void ParticleWorld::ShapeNear::movedOn(const SpacePoint &from, const SpacePoint &to, float &farthest)
{
    if (from.cell != to.cell)
        hops++;
    else
        farthest = std::max(farthest, (to.p - from.p).lengthSq());
}

void ParticleWorld::forgetApart()
{
    for (ShapeNear &near : shapeNear)
    {
        near.travelled = 0.0f;
        near.hops = 0;
    }
    particlesApart.assign(shapeParticles.size(), {});
    shapesApart.resize(shapePairs.size());
    for (ShapesApart &apart : shapesApart)
        apart.hops = -1;
}

// ---------------------------------------------------------------------------
// carryAlong — see the header: the axis carried by the walk into the cell
// reached, kept a unit, and the velocity turned with it by a unit turn
// (after a mirror where the walk crossed a one-sided surface's seam: the
// hand and the spin then flipped),
// only when it crossed (a carry's rounding, taken at every crossing, shrank
// the axis and the velocity with it: a shape lost 0.9% of its energy in
// 10 s on flat ground; turned every substep by a turn a hair over 1, one
// gained 0.3%).
// ---------------------------------------------------------------------------
void ParticleWorld::carryAlong(Shape &s, Vec2 v) const
{
    const Vec2 before = s.axis;
    const int cell = s.at.cell;
    bool mirrored = false;
    s.at = go(s.at, v, &s.axis, &mirrored);
    if (s.at.cell == cell)
        return; // the same chart: nothing to turn
    const float l = s.axis.length();
    if (l < 1e-6f)
    {
        s.axis = before;
        return;
    }
    s.axis = s.axis * (1.0f / l);
    Turn turn = Turn::between(before, s.axis, mirrored);
    const float unit = 1.0f / Vec2{turn.c, turn.s}.length();
    turn.c *= unit;
    turn.s *= unit;
    s.velocity = turn.apply(s.velocity);
    // Across a one-sided surface's seam the chart sees the shape mirrored:
    // its drawing's y the other way from its axis, its spin the other way.
    if (mirrored)
    {
        s.hand = -s.hand;
        s.spin = -s.spin;
    }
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
        if (s.gone || (anyAsleep && sleeping(s.body)))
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
    const float turn = s.inverseInertia * cross(h.arm, m) * lambda;
    s.axis = turned(s.axis, turn);
    const Vec2 move = m * (s.inverseMass * lambda);
    const int cell = s.at.cell;
    if (move.x != 0.0f || move.y != 0.0f)
        carryAlong(s, move);
    // Its corners, if placed, carried with it as a rigid body's points
    // move (the middle's step and the turn at each arm, into each corner's
    // chart): placed afresh, as the pose places them, once a substep
    // (moveShapes), or now if the middle crossed into another chart.
    ShapeNear &near = shapeNear[h.shape];
    if (!near.placed || s.at.cell != cell)
    {
        near.placed = false;
        return;
    }
    float farthest = 0.0f;
    for (ShapePoint &c : near.corners)
    {
        const Vec2 step = move + perp(c.arm) * turn;
        const SpacePoint was = c.at;
        c.at = space.move(c.at, turnBy(step, c.turn, false));
        c.arm = turned(c.arm, turn);
        near.movedOn(was, c.at, farthest);
    }
    near.travelled += std::sqrt(farthest);
}

void ParticleWorld::impulseAt(const Hold &h, Vec2 n, float impulse)
{
    Shape &s = shapeBodies[h.shape];
    const Vec2 m = turnBack(n, h.turn, false);
    s.velocity = s.velocity + m * (s.inverseMass * impulse);
    s.spin += s.inverseInertia * cross(h.arm, m) * impulse;
}

// ---------------------------------------------------------------------------
// tell — see the header. (The two last told of are mostly these two again: their
// next corner, their next substep. Few touch at once, so a search does.)
// ---------------------------------------------------------------------------
void ParticleWorld::tell(int a, int b, int particle, SpacePoint at, float impulse, float closing, float parting,
                         float slide)
{
    auto c = std::find_if(contactsTold.rbegin(), contactsTold.rend(),
                          [&](const Contact &k) { return k.a == a && k.b == b && k.particle == particle; });
    if (c == contactsTold.rend())
    {
        contactsTold.push_back({a, b, particle, at});
        c = contactsTold.rbegin();
    }
    c->at = at;
    c->impulse += impulse;
    c->taken += 0.5f * impulse * (closing - parting);
    c->rubbed += impulse * std::fabs(slide);
}

// ---------------------------------------------------------------------------
// constraintPoint, shiftAt — see the header.
// ---------------------------------------------------------------------------
ParticleWorld::ShapePoint ParticleWorld::constraintPoint(Constraint &c) const
{
    const ShapePoint at = placeShapePoint(shapeBodies[c.c], c.offset, &c.target);
    c.target = at.at;
    return at;
}

void ParticleWorld::shiftAt(const Hold &h, Vec2 n, float lambda)
{
    pushAt(h, n, lambda);
    impulseAt(h, n, lambda / substepTime);
}

// ---------------------------------------------------------------------------
// solveShapeJoint — XPBD for the particle at its point of the shape (rest
// 0): C its distance from it, n the way there; Δλ = C / (w_p + w_s + α / h²),
// w_s the shape's weight at the point along n (1/M + (r × n)² / I); the
// particle moved w_p Δλ along n, the point w_s Δλ back.
// ---------------------------------------------------------------------------
void ParticleWorld::solveShapeJoint(Constraint &c, float h)
{
    Particle &p = points[c.a];
    if (shapeBodies[c.c].gone)
        return;
    const ShapePoint at = constraintPoint(c);
    Turn turn;
    const Vec2 d = towards(p.at, at.at, turn, c.link[0]);
    const float length = d.length();
    if (length < 1e-6f)
        return;
    const Vec2 n = d * (1.0f / length), nAt = turnBy(n, turn, p.at.cell == at.at.cell);
    const Hold hold = {c.c, at.arm, at.turn};
    const float ws = weightAt(hold, nAt);
    if (ws > 0.0f && corded[c.a] && worst[c.a] > CAUGHT && !shapePressed(c.c, turnBack(nAt * -1.0f, at.turn, false)))
    {
        // (The limb caught: the shape held at its root, its speed away from
        // there taken off; drawn there by at most its thickness a substep,
        // what its contacts with the walls can answer: all the way at once,
        // a head was hauled in over a wall's corner. Not against a wall it is
        // pressed on: the limb gives then, or the two held each other there
        // for good.)
        const float away = velocityAt(hold).dot(nAt);
        pushAt(hold, nAt * -1.0f, std::min(length, shapeBodies[c.c].radius) / ws);
        if (away > 0.0f)
            impulseAt(hold, nAt * -1.0f, away / ws);
        return;
    }
    const float wp = p.inverseMass, denominator = wp + ws + c.compliance / (h * h);
    if (denominator <= 0.0f)
        return;
    const float lambda = length / denominator;
    shift(p, n * (wp * lambda));
    shiftAt(hold, nAt * -1.0f, lambda);
}

// ---------------------------------------------------------------------------
// solveShapeAngle — solveAngle's with its i a point of the shape: its
// weight along its gradient g the shape's there (|g|² (1/M + (r × ĝ)² / I)),
// moved by it as a rigid body's point (shiftAt), its velocity the shape's
// there.
// ---------------------------------------------------------------------------
void ParticleWorld::solveShapeAngle(Constraint &c, float h)
{
    Particle &pj = points[c.b], &pk = points[c.a];
    if (shapeBodies[c.c].gone)
        return;
    const ShapePoint at = constraintPoint(c);
    const Hold hold = {c.c, at.arm, at.turn};
    Turn toI, toK;
    const bool sameI = at.at.cell == pj.at.cell, sameK = pk.at.cell == pj.at.cell;
    const Vec2 u = towards(pj.at, at.at, toI, c.link[0]), w = towards(pj.at, pk.at, toK, c.link[1]);
    const float uu = u.lengthSq(), ww = w.lengthSq();
    if (uu < 1e-10f || ww < 1e-10f)
        return;
    constexpr float PI = static_cast<float>(M_PI);
    float turn = pj.hand * std::atan2(cross(u, w), u.dot(w)) - c.last;
    turn -= turn > PI ? 2.0f * PI : turn < -PI ? -2.0f * PI : 0.0f;
    c.last += turn;
    const float error = c.last - c.rest;
    const Vec2 gi = perp(u) * (-pj.hand / uu), gk = perp(w) * (pj.hand / ww), gj = (gi + gk) * -1.0f;
    const float gl = gi.length();
    const Vec2 way = gl > 0.0f ? turnBy(gi * (1.0f / gl), toI, sameI) : Vec2{0.0f, 0.0f};
    const float wi = gl > 0.0f ? weightAt(hold, way) * gl * gl : 0.0f;
    const float wj = pj.inverseMass, wk = pk.inverseMass;
    const float stiff = wi + wj * gj.lengthSq() + wk * gk.lengthSq(), alpha = c.compliance / (h * h);
    if (stiff + alpha <= 0.0f)
        return;
    float lambda;
    if (c.damping > 0.0f && c.compliance > 0.0f)
    {
        const float rate = gi.dot(turnBack(velocityAt(hold), toI, sameI)) + gj.dot(pj.velocity) +
                           gk.dot(turnBack(pk.velocity, toK, sameK));
        const float gamma = c.compliance * c.damping / h;
        lambda = -(error + gamma * h * rate) / ((1.0f + gamma) * stiff + alpha);
    }
    else
        lambda = -error / (stiff + alpha);
    if (c.limit > 0.0f && stiff > 0.0f)
    {
        const float turned = c.last + lambda * stiff - c.shape;
        const float over = turned > c.limit ? turned - c.limit : turned < -c.limit ? turned + c.limit : 0.0f;
        lambda -= over / stiff;
    }
    if (gl > 0.0f)
        shiftAt(hold, way, lambda * gl);
    shift(pk, turnBy(gk * (wk * lambda), toK, sameK));
    shift(pj, gj * (wj * lambda));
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
        if (!s.gone && s.inverseMass + s.inverseInertia > 0.0f && (s.mask & WALLS) && !sleeping(s.body))
            collideShapeWalls(static_cast<int>(k));
    }
    for (size_t k = 0; k < shapeParticles.size(); k++)
        collideShapeParticle(shapeParticles[k].first, shapeParticles[k].second, particlesApart[k]);
    for (size_t k = 0; k < shapePairs.size(); k++)
        collideShapeShape(shapePairs[k].first, shapePairs[k].second, shapesApart[k]);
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
    shapeNear[shape].pressed.clear();
    shapeNear[shape].pressedCell = shapeBodies[shape].at.cell;
    regatherShape(shape);
    pushCornersOut(shape);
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
            shapeNear[shape].pressed.push_back(turnBack(normal, hold.turn, false));
            const float before = velocityAt(hold).dot(normal);
            pushAt(hold, normal, push / w);
            // The speed into the wall: bounced, or taken off.
            const float now = velocityAt(hold).dot(normal);
            const float wanted = before < -SLOW ? -restitution * before : std::max(now, 0.0f);
            impulseAt(hold, normal, (wanted - now) / w);
            if (now < 0.0f)
                tell(shape, -1, -1, point.at, (wanted - now) / w, -now, wanted, velocityAt(hold).dot(perp(normal)));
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
            Turn turn;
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
                                   s < 0.5f ? a.turn : turn.inverse().after(b.turn)};
                const float w = weightAt(hold, normal);
                if (w <= 0.0f)
                    continue;
                const float into = velocityAt(hold).dot(normal);
                shapeNear[shape].pressed.push_back(turnBack(normal, hold.turn, false));
                pushAt(hold, normal, (radius - distance) / w);
                if (into < 0.0f)
                {
                    impulseAt(hold, normal, -into / w);
                    tell(shape, -1, -1, a.at, -into / w, -into, 0.0f, velocityAt(hold).dot(perp(normal)));
                }
                break; // moved: its other corners next substep
            }
        }
}

// shapePressed — see the header.
bool ParticleWorld::shapePressed(int shape, Vec2 way) const
{
    const ShapeNear &near = shapeNear[shape];
    if (near.pressedCell != shapeBodies[shape].at.cell)
        return false;
    for (const Vec2 n : near.pressed)
        if (n.dot(way) < -PINNED)
            return true;
    return false;
}

// ---------------------------------------------------------------------------
// insideShape, wallsRound — see the header. (Even-odd, over the corners'
// arms.) The walls are found again when the middle is in another chart.
// ---------------------------------------------------------------------------
bool ParticleWorld::insideShape(const ShapeNear &near, Vec2 offset) const
{
    bool inside = false;
    for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
        for (int i = near.loopStart[l], j = near.loopStart[l + 1] - 1; i < near.loopStart[l + 1]; j = i++)
        {
            const Vec2 a = near.corners[i].arm - offset, b = near.corners[j].arm - offset;
            if ((a.y > 0.0f) != (b.y > 0.0f) && 0.0f < (b.x - a.x) * -a.y / (b.y - a.y) + a.x)
                inside = !inside;
        }
    return inside;
}

const std::vector<NearWall> &ParticleWorld::wallsRound(int shape)
{
    ShapeNear &near = shapeNear[shape];
    const SpacePoint &at = shapeBodies[shape].at;
    if (near.whole.cell != at.cell)
    {
        near.whole.cell = at.cell;
        near.whole.walls.clear();
        space.wallsNear(at, near.reach + margin, near.whole.walls);
    }
    return near.whole.walls;
}

// ---------------------------------------------------------------------------
// pushCornersOut — a wall's corner inside the shape's outline pushed out
// through its nearest side, by at most the shape's thickness a substep, the
// speed further in taken off: the contacts of the sides (collideShapeWalls)
// push a corner off the way it lies, so one past a side by more than the
// thickness was let be, and one just past it pushed on in. A shape put down
// over a wall's corner gets off it by this, unless as much of the wall pushes
// it the other way; one that moves is kept from getting there (keepShapes).
// ---------------------------------------------------------------------------
void ParticleWorld::pushCornersOut(int shape)
{
    const float radius = shapeBodies[shape].radius;
    const int cell = shapeBodies[shape].at.cell;
    const std::vector<NearWall> &walls = wallsRound(shape);
    for (size_t w = 0; w < 2 * walls.size() && shapeBodies[shape].at.cell == cell; w++)
    {
        const ShapeNear &near = placedShape(shape);
        const Vec2 corner = (w % 2 ? walls[w / 2].b : walls[w / 2].a) - shapeBodies[shape].at.p;
        if (corner.lengthSq() >= near.reach * near.reach || !insideShape(near, corner))
            continue;
        Vec2 way = {0.0f, 0.0f}; // from its nearest side to the corner
        float least = INFINITY;
        for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
            for (int i = near.loopStart[l], j = near.loopStart[l + 1] - 1; i < near.loopStart[l + 1]; j = i++)
            {
                const Vec2 from = corner - Vec2::closestPointOnSegment(corner, near.corners[i].arm, near.corners[j].arm);
                if (from.lengthSq() < least)
                {
                    least = from.lengthSq();
                    way = from;
                }
            }
        const float distance = way.length();
        if (distance < 1e-6f)
            continue;
        const Vec2 normal = way * (1.0f / distance);
        const Hold hold = {shape, corner, {}};
        const float weight = weightAt(hold, normal);
        if (weight <= 0.0f)
            continue;
        const float into = velocityAt(hold).dot(normal);
        pushAt(hold, normal, std::min(radius, distance + radius) / weight);
        if (into < 0.0f)
            impulseAt(hold, normal, -into / weight);
    }
}

// ---------------------------------------------------------------------------
// shapeCrossed, keepShapes — at the end of the substep: a shape left lying
// across a wall it did not lie across before (hauled, or pushed by another,
// further in a substep than its thickness) is put back as it lay, stopped:
// whether a corner of its outline has gone through a wall, or a wall's
// corner in through its outline. Then how it lies is kept. (One put
// elsewhere by the host, further than anything solved moves it, is taken as
// it lies.)
// ---------------------------------------------------------------------------
bool ParticleWorld::shapeCrossed(int shape)
{
    ShapeNear &near = placedShape(shape);
    const Shape &s = shapeBodies[shape];
    for (size_t c = 0; c < near.corners.size(); c++)
    {
        const SpacePoint &at = near.corners[c].at;
        Nearby &by = near.walls[c];
        if (by.cell != at.cell)
        {
            by.cell = at.cell;
            by.walls.clear();
            space.wallsNear(at, s.radius + margin, by.walls);
        }
        if (by.walls.empty())
            continue;
        const Vec2 from = at.p + towards(at, near.wasCorners[c]);
        for (const NearWall &wall : by.walls)
            if (crossesWall(from, at.p, wall))
                return true;
    }
    const std::vector<NearWall> &walls = wallsRound(shape);
    for (size_t w = 0; w < 2 * walls.size(); w++)
    {
        const Vec2 corner = w % 2 ? walls[w / 2].b : walls[w / 2].a, offset = corner - s.at.p;
        if (offset.lengthSq() >= near.reach * near.reach || !insideShape(near, offset))
            continue;
        // (Where it was, in the shape's own frame, laid out as it lies now.)
        const Vec2 was = towards(near.wasAt, {s.at.cell, corner});
        const Vec2 own = {was.dot(near.wasAxis), near.wasHand * was.dot(perp(near.wasAxis))};
        if (!insideShape(near, s.axis * own.x + perp(s.axis) * (s.hand * own.y)))
            return true;
    }
    return false;
}

void ParticleWorld::keepShapes()
{
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        Shape &s = shapeBodies[k];
        if (s.gone || s.inverseMass + s.inverseInertia <= 0.0f || !(s.mask & WALLS) || (anyAsleep && sleeping(s.body)))
            continue;
        regatherShape(static_cast<int>(k));
        ShapeNear &near = placedShape(static_cast<int>(k));
        bool known = near.wasAt.cell >= 0 && near.wasCorners.size() == near.corners.size();
        if (known && near.wasAt.cell != s.at.cell)
        {
            const glm::vec3 d = space.position(near.wasAt) - space.position(s.at);
            const float far = 8.0f * (s.radius + margin);
            known = glm::dot(d, d) < far * far;
        }
        else if (known)
            known = (near.wasAt.p - s.at.p).length() < 8.0f * (s.radius + margin);
        if (known && shapeCrossed(static_cast<int>(k)))
        {
            s.at = near.wasAt;
            s.axis = near.wasAxis;
            s.hand = near.wasHand;
            s.velocity = {0.0f, 0.0f};
            s.spin = 0.0f;
            near.placed = false;
            placedShape(static_cast<int>(k));
        }
        near.wasAt = s.at;
        near.wasAxis = s.axis;
        near.wasHand = s.hand;
        near.wasCorners.resize(near.corners.size());
        for (size_t c = 0; c < near.corners.size(); c++)
            near.wasCorners[c] = near.corners[c].at;
    }
}

// ---------------------------------------------------------------------------
// collideShapeParticle — the particle against the shape's outline: its
// corners seen from the particle, each side a straight segment in its
// chart, the side it overlaps most pushed apart from it as two particles
// are (collideParticles), the shape's share by its weight at the side's
// nearest point (measured from the nearer of the side's corners), the speed
// at which they still close taken off (inelastic, momentum kept). A
// particle whose middle is inside the outline is pushed out through its
// nearest side (pushed off that side the way it lay, one hauled in past it
// was driven on through the shape), by at most its reach a substep.
//
// Measuring takes every corner of the outline, and a creature among rocks has
// some hundred particles by some hundred corners: so one found outside, and
// clear of every side (its cord's link too, of every corner), is let be until it
// and the outline together have moved as far as it was clear (apart). It could
// not have touched before, nor come inside: it would have had to cross a side.
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapeParticle(int shape, int particle, ParticleApart &apart)
{
    Particle &p = points[particle];
    const ShapeNear &near = placedShape(shape);
    const int after = cordNext[particle];
    if (apart.by > 0.0f && apart.hops == near.hops && apart.at.cell == p.at.cell &&
        (after < 0 || apart.next.cell == points[after].at.cell))
    {
        float moved = (p.at.p - apart.at.p).length();
        if (after >= 0)
            moved = std::max(moved, (points[after].at.p - apart.next.p).length());
        if (moved + (near.travelled - apart.travelled) < apart.by)
            return;
    }
    apart.by = 0.0f;
    const size_t n = near.corners.size();
    const float reach = p.radius + shapeBodies[shape].radius;
    std::vector<Vec2> to(n);
    std::vector<Turn> turns(n);
    // (Corners one after another are mostly in one chart: its link once.)
    ChartLink link;
    bool fixed = true; // (every corner carried over by a turn and a shift)
    auto look = [&]
    {
        for (size_t c = 0; c < n; c++)
        {
            to[c] = towards(p.at, near.corners[c].at, turns[c], link);
            fixed = fixed && (link.kind != ChartLink::Far || link.to != near.corners[c].at.cell);
        }
    };
    look();
    bool linked = false; // (its link pushed)
    if (after >= 0 && meetsShape(shape, points[after]))
        if (collideShapeLink(shape, particle, after, to, turns))
        {
            linked = true;
            placedShape(shape);
            link = {};
            look();
        }
    float best = -INFINITY, bestS = 0.0f;
    int bestC = -1, bestNext = -1;
    bool inside = false;
    Vec2 bestAway = {0.0f, 0.0f};
    for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
        for (int c = near.loopStart[l]; c < near.loopStart[l + 1]; c++)
        {
            const int next = c + 1 < near.loopStart[l + 1] ? c + 1 : near.loopStart[l];
            const Vec2 A = to[c], side = to[next] - A;
            if ((A.y > 0.0f) != (to[next].y > 0.0f) && A.x - A.y * side.x / side.y > 0.0f)
                inside = !inside;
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
    if (!inside && best < -ROUNDING && !linked && fixed)
    {
        float clear = -best;
        if (after >= 0)
        {
            Turn turn;
            ChartLink on;
            const Vec2 way = towards(p.at, points[after].at, turn, on);
            const float lengthSq = way.lengthSq();
            float nearest = INFINITY;
            for (const Vec2 c : to)
                nearest = std::min(nearest, (c - way * (lengthSq > 1e-12f ? std::clamp(c.dot(way) / lengthSq, 0.0f, 1.0f) : 0.0f)).lengthSq());
            clear = on.kind == ChartLink::Far ? 0.0f
                                              : std::min(clear, std::sqrt(nearest) - std::max(p.radius, points[after].radius) - shapeBodies[shape].radius);
        }
        if (clear > ROUNDING)
            apart = {clear - ROUNDING, near.travelled, near.hops, p.at, after >= 0 ? points[after].at : p.at};
    }
    if (bestC < 0 || (!inside && best <= 0.0f))
        return;
    const float distance = bestAway.length();
    if (inside)
        best = std::min(reach + distance, reach);
    const Vec2 normal = distance > 1e-6f ? bestAway * ((inside ? -1.0f : 1.0f) / distance)
                                         : perp(to[bestNext] - to[bestC]).normalized() * -1.0f;
    const int end = bestS < 0.5f ? bestC : bestNext;
    const Hold hold = {shape, near.corners[bestC].arm + (near.corners[bestNext].arm - near.corners[bestC].arm) * bestS,
                       turns[end].inverse().after(near.corners[end].turn)};
    // (A limb's between the shape and a wall: the shape gives way.)
    const float ws = weightAt(hold, normal);
    const float wp = ws > 0.0f && corded[particle] && pinned(particle, normal) ? 0.0f : p.inverseMass, w = wp + ws;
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
        tell(shape, -1, particle, p.at, impulse, closing, 0.0f, (velocityAt(hold) - p.velocity).dot(perp(normal)));
    }
}

// ---------------------------------------------------------------------------
// collideShapeLink — a cord's link from particle a to b (as thick as they
// are) against the shape's corners (as a sees them: to, turns), as
// pushOffCorners does the walls': the corner that lies deepest in between the
// two pushed out on the side of the link it is on, the link's ends the other
// way, by their masses and shares, the speed at which they close taken off. A
// link pressed against a wall there does not give (pinned). Without it a claw
// or a shard was driven in between two particles like a wedge, and their link
// stretched round it.
// ---------------------------------------------------------------------------
bool ParticleWorld::collideShapeLink(int shape, int ia, int ib, const std::vector<Vec2> &to,
                                     const std::vector<Turn> &turns)
{
    Particle &a = points[ia], &b = points[ib];
    Turn turn;
    const Vec2 link = towards(a.at, b.at, turn);
    const float lengthSq = link.lengthSq();
    if (lengthSq < 1e-12f)
        return false;
    float best = 0.0f, s = 0.0f;
    int corner = -1;
    for (size_t c = 0; c < to.size(); c++)
    {
        const float along = to[c].dot(link) / lengthSq;
        if (along <= 0.0f || along >= 1.0f)
            continue;
        const float reach = a.radius + (b.radius - a.radius) * along + shapeBodies[shape].radius;
        const float overlap = reach - (to[c] - link * along).length();
        if (overlap > best)
        {
            best = overlap;
            s = along;
            corner = static_cast<int>(c);
        }
    }
    if (corner < 0)
        return false;
    const Vec2 away = link * s - to[corner]; // from the corner to the link
    const float distance = away.length();
    const Vec2 normal = distance > 1e-6f ? away * (1.0f / distance) : perp(link).normalized();
    const ShapePoint &point = shapeNear[shape].corners[corner];
    const Hold hold = {shape, point.arm, turns[corner].inverse().after(point.turn)};
    const Vec2 normalB = turnBy(normal, turn, a.at.cell == b.at.cell);
    const float ws = weightAt(hold, normal);
    const bool fast = ws > 0.0f && (pinned(ia, normal) || pinned(ib, normalB));
    const float wa = fast ? 0.0f : a.inverseMass * (1.0f - s), wb = fast ? 0.0f : b.inverseMass * s;
    const float w = wa * (1.0f - s) + wb * s + ws;
    if (w <= 0.0f)
        return false;
    const float lambda = best / w;
    const float closing =
        (velocityAt(hold).dot(normal) - a.velocity.dot(normal) * (1.0f - s) - b.velocity.dot(normalB) * s) / w;
    if (closing > 0.0f)
    {
        a.velocity = a.velocity + normal * (closing * wa);
        b.velocity = b.velocity + normalB * (closing * wb);
        impulseAt(hold, normal * -1.0f, closing);
        tell(shape, -1, s < 0.5f ? ia : ib, a.at, closing, closing * w, 0.0f, (velocityAt(hold) - a.velocity).dot(perp(normal)));
    }
    place(a, normal * (lambda * wa));
    place(b, normalB * (lambda * wb));
    pushAt(hold, normal * -1.0f, lambda);
    return true;
}

// ---------------------------------------------------------------------------
// collideShapeShape — each one's corners against the other's outline, as a
// particle against it (collideShapeParticle), the corner's shape pushed by
// its weight at the corner, the other's at its side's nearest point; both
// placed again before each corner. A corner clear of the other's outline is let
// be until the two have travelled as far as that (apart), as a particle is.
// ---------------------------------------------------------------------------
void ParticleWorld::collideShapeShape(int a, int b, ShapesApart &apart)
{
    const float reach = shapeBodies[a].radius + shapeBodies[b].radius;
    const size_t both = placedShape(a).corners.size() + placedShape(b).corners.size();
    auto known = [&] { return apart.hops == shapeNear[a].hops + shapeNear[b].hops && apart.until.size() == both; };
    auto travelled = [&] { return shapeNear[a].travelled + shapeNear[b].travelled; };
    if (known() && travelled() < apart.least)
        return;
    size_t own = 0; // (the corner's place in apart)
    std::vector<Vec2> to;
    std::vector<Turn> turns;
    for (int round = 0; round < 2; round++)
    {
        const int x = round == 0 ? a : b, y = round == 0 ? b : a;
        const size_t corners = placedShape(x).corners.size();
        for (size_t k = 0; k < corners; k++, own++)
        {
            const ShapePoint point = placedShape(x).corners[k];
            const ShapeNear &other = placedShape(y);
            if (!known())
            {
                apart.hops = shapeNear[a].hops + shapeNear[b].hops;
                apart.until.assign(both, -1.0f);
            }
            if (travelled() < apart.until[own])
                continue;
            const size_t n = other.corners.size();
            to.resize(n);
            turns.resize(n);
            ChartLink link;
            bool fixed = true;
            for (size_t c = 0; c < n; c++)
            {
                to[c] = towards(point.at, other.corners[c].at, turns[c], link);
                fixed = fixed && (link.kind != ChartLink::Far || link.to != other.corners[c].at.cell);
            }
            float nearest = -INFINITY; // (the most any side overlaps it, or misses it by least)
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
                    nearest = std::max(nearest, overlap);
                    if (overlap > best)
                    {
                        best = overlap;
                        bestS = s;
                        bestC = c;
                        bestNext = next;
                        bestAway = away;
                    }
                }
            apart.until[own] = fixed && nearest < -ROUNDING ? travelled() - nearest - ROUNDING : -1.0f;
            if (bestC < 0)
                continue;
            const float distance = bestAway.length();
            const Vec2 normal = distance > 1e-6f ? bestAway * (1.0f / distance)
                                                 : perp(to[bestNext] - to[bestC]).normalized() * -1.0f;
            const int end = bestS < 0.5f ? bestC : bestNext;
            const Hold mine = {x, point.arm, point.turn};
            const Hold theirs = {y, other.corners[bestC].arm + (other.corners[bestNext].arm - other.corners[bestC].arm) * bestS,
                                 turns[end].inverse().after(other.corners[end].turn)};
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
                tell(a, b, -1, point.at, closing / w, closing, 0.0f, (velocityAt(theirs) - velocityAt(mine)).dot(perp(normal)));
            }
        }
    }
    apart.least = known() ? *std::min_element(apart.until.begin(), apart.until.end()) : -1.0f;
}

} // namespace mobius
