#include "mobius/particles/particle_world.hpp"
#include "mobius/core/fast_math.hpp"
#include <glm/common.hpp>
#include <glm/geometric.hpp>
#include <glm/vec3.hpp>
#include <algorithm>
#include <cmath>

namespace mobius
{
static float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
static Vec2 perp(Vec2 v) { return {-v.y, v.x}; } // v turned a quarter counter-clockwise

// ---------------------------------------------------------------------------
// addParticle, addDistance, addAngle, addPin, addShapeJoint, addShapeAngle,
// removeConstraint, setApart, addSpring — see the header. Rests are measured as the constraints will
// measure them.
// ---------------------------------------------------------------------------
int ParticleWorld::addParticle(SpacePoint at, float radius, float mass, int body, float drag)
{
    Particle p;
    p.at = at;
    p.inverseMass = mass > 0.0f ? 1.0f / mass : 0.0f;
    p.radius = radius;
    p.drag = drag;
    p.body = body;
    points.push_back(p);
    joined.emplace_back();
    passing.emplace_back();
    return static_cast<int>(points.size()) - 1;
}

int ParticleWorld::addDistance(int a, int b, float compliance)
{
    const float rest = towards(points[a].at, points[b].at).length();
    joined[a].push_back(b);
    joined[b].push_back(a);
    return keep({Kind::Distance, a, b, -1, rest, space.flat ? compliance : std::max(compliance, distanceFloor), {}});
}

int ParticleWorld::addAngle(int i, int j, int k, float compliance, float damping, float limit)
{
    const Vec2 u = towards(points[j].at, points[i].at), w = towards(points[j].at, points[k].at);
    const float angle = points[j].hand * fastAtan2(cross(u, w), u.dot(w));
    return keep({Kind::Angle, i, j, k, angle, space.flat ? compliance : std::max(compliance, angleFloor), {}, angle,
                 damping, angle, limit});
}

int ParticleWorld::addPin(int a, SpacePoint target, float compliance)
{
    return keep({Kind::Pin, a, -1, -1, 0.0f, compliance, target});
}

int ParticleWorld::addShapeJoint(int particle, int shape, float compliance)
{
    const Shape &s = shapeBodies[shape];
    const Vec2 d = towards(s.at, points[particle].at);
    Constraint c{Kind::ShapeJoint, particle, -1, shape, 0.0f,
                 space.flat ? compliance : std::max(compliance, distanceFloor), points[particle].at};
    c.offset = {d.dot(s.axis), s.hand * d.dot(perp(s.axis))};
    return keep(c);
}

int ParticleWorld::addShapeAngle(int shape, Vec2 offset, int j, int k, float compliance, float damping, float limit)
{
    const ShapePoint i = placeShapePoint(shapeBodies[shape], offset);
    const Vec2 u = towards(points[j].at, i.at), w = towards(points[j].at, points[k].at);
    const float angle = points[j].hand * fastAtan2(cross(u, w), u.dot(w));
    Constraint c{Kind::ShapeAngle, k, j, shape, angle, space.flat ? compliance : std::max(compliance, angleFloor), i.at,
                 angle, damping, angle, limit};
    c.offset = offset;
    return keep(c);
}

int ParticleWorld::keep(const Constraint &c)
{
    islandsStale = true;
    if (freeConstraints.empty())
    {
        constraints.push_back(c);
        return static_cast<int>(constraints.size()) - 1;
    }
    const int slot = freeConstraints.back();
    freeConstraints.pop_back();
    constraints[slot] = c;
    return slot;
}

void ParticleWorld::removeConstraint(int constraint)
{
    drop(constraint);
}

void ParticleWorld::drop(int constraint)
{
    Constraint &c = constraints[constraint];
    if (c.kind == Kind::None)
        return;
    if (c.kind == Kind::Distance)
    {
        auto unjoin = [&](int from, int to)
        {
            const auto found = std::find(joined[from].begin(), joined[from].end(), to);
            if (found != joined[from].end())
                joined[from].erase(found);
        };
        unjoin(c.a, c.b);
        unjoin(c.b, c.a);
    }
    c.kind = Kind::None;
    c.broken = 0;
    freeConstraints.push_back(constraint);
    islandsStale = true;
}

// ---------------------------------------------------------------------------
// breakApart, split — see setBreaking and the header. A body's pieces: its
// particles joined by the distances left (union-find); its largest piece
// keeps it.
// ---------------------------------------------------------------------------
void ParticleWorld::breakApart()
{
    anyBroken.store(false);
    std::vector<int> hit;
    // Each angle by its arms (j and an end, the lower particle first), made
    // when the first distance breaks: the angles resting on a broken one
    // found there, not by looking through every constraint (on 431
    // lattices, thousands of breaks a frame times 100,000 constraints).
    std::vector<std::pair<uint64_t, int>> arms;
    auto key = [](int p, int q) { return uint64_t(uint32_t(std::min(p, q))) << 32 | uint32_t(std::max(p, q)); };
    for (size_t k = 0; k < constraints.size(); k++)
    {
        Constraint &c = constraints[k];
        if (!c.broken)
            continue;
        c.broken = 0;
        if (c.kind == Kind::None)
            continue;
        const int body = points[c.a].body;
        if (std::find(hit.begin(), hit.end(), body) == hit.end())
            hit.push_back(body);
        const Constraint broke = c;
        drop(static_cast<int>(k));
        broken++;
        // The break's cost, from the motion of the particles it held.
        const float cost = breakingOf(body).energy;
        if (cost > 0.0f)
        {
            // From their motion relative to their shared motion (momentum
            // kept): each one's velocity in the first's chart, their mean
            // (by mass), and what each moves beside it scaled down.
            const int held[3] = {broke.a, broke.b, broke.kind == Kind::Angle ? broke.c : -1};
            const Particle &first = points[held[0]];
            Vec2 seen[3];
            float mass = 0.0f;
            Vec2 momentum = {0.0f, 0.0f};
            for (int k = 0; k < 3; k++)
                if (held[k] >= 0 && points[held[k]].inverseMass > 0.0f)
                {
                    const Particle &p = points[held[k]];
                    seen[k] = k == 0 ? p.velocity : turnInto(p, first, p.velocity);
                    mass += 1.0f / p.inverseMass;
                    momentum = momentum + seen[k] * (1.0f / p.inverseMass);
                }
            if (mass > 0.0f)
            {
                const Vec2 shared = momentum * (1.0f / mass);
                float energy = 0.0f;
                for (int k = 0; k < 3; k++)
                    if (held[k] >= 0 && points[held[k]].inverseMass > 0.0f)
                        energy += 0.5f * (seen[k] - shared).lengthSq() / points[held[k]].inverseMass;
                const float keep = energy > 0.0f ? std::sqrt(std::max(0.0f, energy - cost) / energy) : 0.0f;
                for (int k = 0; k < 3; k++)
                    if (held[k] >= 0 && points[held[k]].inverseMass > 0.0f)
                    {
                        const Vec2 v = shared + (seen[k] - shared) * keep; // in first's chart
                        Particle &p = points[held[k]];
                        p.velocity = k == 0 ? v : turnInto(first, p, v);
                    }
            }
        }
        // An angle needs both its arms: those resting on a broken distance
        // go with it.
        if (broke.kind == Kind::Distance)
        {
            if (arms.empty())
            {
                for (size_t n = 0; n < constraints.size(); n++)
                    if (constraints[n].kind == Kind::Angle)
                    {
                        arms.push_back({key(constraints[n].b, constraints[n].a), static_cast<int>(n)});
                        arms.push_back({key(constraints[n].b, constraints[n].c), static_cast<int>(n)});
                    }
                std::sort(arms.begin(), arms.end());
                arms.push_back({~uint64_t(0), -1}); // (none: made)
            }
            const uint64_t arm = key(broke.a, broke.b);
            for (auto it = std::lower_bound(arms.begin(), arms.end(), std::make_pair(arm, -1));
                 it != arms.end() && it->first == arm; ++it)
                if (constraints[it->second].kind == Kind::Angle) // (dropped already: left)
                    drop(it->second);
        }
    }
    split(hit);
}

// All the bodies hit at once (one look through the particles and the
// constraints, not one each: hundreds hit in a frame on 431 lattices), each
// as it was alone: its pieces in index order, the largest (the first of
// equals) keeping it, new ids in the order the bodies came and their
// pieces' first particles; then the angles across pieces removed.
void ParticleWorld::split(const std::vector<int> &hit)
{
    if (hit.empty())
        return;
    std::vector<int> place(bodies, -1); // each body's place in hit
    for (size_t h = 0; h < hit.size(); h++)
        place[hit[h]] = static_cast<int>(h);
    std::vector<int> root(points.size(), -1);
    std::vector<std::vector<int>> members(hit.size());
    for (size_t i = 0; i < points.size(); i++)
    {
        const int body = points[i].body;
        if (body >= 0 && body < bodies && place[body] >= 0)
        {
            root[i] = static_cast<int>(i);
            members[place[body]].push_back(static_cast<int>(i));
        }
    }
    auto find = [&](int i)
    {
        while (root[i] != i)
            i = root[i] = root[root[i]];
        return i;
    };
    for (const Constraint &c : constraints)
        if (c.kind == Kind::Distance && root[c.a] >= 0)
            root[find(c.a)] = find(c.b);
    std::vector<int> size(points.size(), 0), newBody(points.size(), -1);
    bool any = false;
    for (size_t h = 0; h < hit.size(); h++)
    {
        const int body = hit[h];
        int pieces = 0, largest = -1;
        for (int i : members[h])
            if (size[find(i)]++ == 0)
                pieces++;
        if (pieces <= 1)
            continue;
        any = true;
        for (int i : members[h])
            if (largest < 0 || size[find(i)] > size[largest])
                largest = find(i);
        for (int i : members[h])
        {
            const int r = find(i);
            if (r == largest)
                continue;
            if (newBody[r] < 0)
            {
                newBody[r] = addBody(selfContacts[body] != 0);
                breaking[newBody[r]] = breaking[body];
                parents[newBody[r]] = body;
            }
            points[i].body = newBody[r];
        }
    }
    if (!any)
        return;
    for (size_t k = 0; k < constraints.size(); k++)
    {
        const Constraint &c = constraints[k];
        if (c.kind == Kind::Angle && (points[c.a].body != points[c.b].body || points[c.b].body != points[c.c].body))
            drop(static_cast<int>(k));
    }
}

void ParticleWorld::removeBody(int body)
{
    for (size_t k = 0; k < constraints.size(); k++)
    {
        const Constraint &c = constraints[k];
        const bool onShape = c.kind == Kind::ShapeJoint || c.kind == Kind::ShapeAngle;
        if (c.kind != Kind::None && (points[c.a].body == body || (onShape && shapeBodies[c.c].body == body)))
            removeConstraint(static_cast<int>(k));
    }
    for (Spring &s : springs)
    {
        if (s.particle >= 0 && (points[s.particle].body == body || (s.reaction >= 0 && points[s.reaction].body == body)))
            s.particle = -1;
        if (s.shape >= 0 && shapeBodies[s.shape].body == body)
            s.shape = -1;
    }
    for (Particle &p : points)
        if (p.body == body)
        {
            p.inverseMass = 0.0f;
            p.velocity = {0.0f, 0.0f};
            p.category = p.mask = 0;
            p.gone = true;
        }
    for (Shape &s : shapeBodies)
        if (s.body == body)
        {
            s.inverseMass = s.inverseInertia = 0.0f;
            s.velocity = {0.0f, 0.0f};
            s.spin = 0.0f;
            s.category = s.mask = 0;
            s.gone = true;
        }
}

void ParticleWorld::setApart(int bodyA, int bodyB, bool keepApart)
{
    const std::pair<int, int> pair = {std::min(bodyA, bodyB), std::max(bodyA, bodyB)};
    const auto found = std::find(apart.begin(), apart.end(), pair);
    if (keepApart && found == apart.end())
        apart.push_back(pair);
    else if (!keepApart && found != apart.end())
        apart.erase(found);
}

int ParticleWorld::addSpring(const Spring &s)
{
    for (size_t k = 0; k < springs.size(); k++)
        if (springs[k].particle < 0 && springs[k].shape < 0)
        {
            springs[k] = s;
            return static_cast<int>(k);
        }
    springs.push_back(s);
    return static_cast<int>(springs.size()) - 1;
}

// ---------------------------------------------------------------------------
// step — see the header: equal steps of at most MAX_STEP (so the world
// moves every frame), each `substeps` substeps.
// ---------------------------------------------------------------------------
void ParticleWorld::step(float dt)
{
    dt = std::min(dt, MAX_FRAME);
    if (dt <= 0.0f)
        return;
    if (shapeNear.size() < shapeBodies.size())
        shapeNear.resize(shapeBodies.size()); // (before the threads push shapes: shiftAt)
    const int steps = static_cast<int>(std::ceil(dt / MAX_STEP));
    const float h = dt / static_cast<float>(steps * substeps);
    for (int s = 0; s < steps; s++)
    {
        gatherNearby(h * static_cast<float>(substeps));
        if (!solids.empty())
            gatherSolids(h * static_cast<float>(substeps));
        findSleepers(h * static_cast<float>(substeps));
        markStacked();
        for (int i = 0; i < substeps; i++)
            substep(h, h * static_cast<float>((steps - s) * substeps - i - 1));
    }
}

// ---------------------------------------------------------------------------
// markStacked — see the header: each constraint's stacked word from its
// body's state. A body stacked at one point (laid past an open edge, or
// put there) opens out over the next steps; its joins read anything at
// all on the way — squashed to nothing, stretched to several times their
// rest — and were judged and broken on that, though the way out is not
// damage. What is judged is a body whose joins hold together: one whose
// distances read their rests to a few per cent on average, as the
// scenes' do even while one of them breaks (a crack is local; an
// unfolding is not). So a body whose distances are far off their rests
// ON AVERAGE has its joins not judged this step — the solving goes on,
// which is what pulls the body into its shape. A join whose rest is a
// fraction of its ends' radii added was measured on the collapsed body
// (two at one point, in different triangles): it is measured against the
// body's ordinary rest instead, or it would read settled for ever.
// ---------------------------------------------------------------------------
void ParticleWorld::markStacked()
{
    // Each body's ordinary rest (the mean of its distances' sane rests)
    // and, on the way back, the mean of how far its distances read from
    // what they should be.
    const int bodies = bodyCount();
    std::vector<float> sum(bodies, 0.0f), weight(bodies, 0.0f);
    for (const Constraint &c : constraints)
    {
        if (c.kind != Kind::Distance || c.broken != 0u)
            continue;
        const Particle &a = points[c.a], &b = points[c.b];
        const float span = a.radius + b.radius;
        const int body = std::max(0, a.body);
        if (c.rest >= 0.25f * span)
        {
            sum[body] += c.rest;
            weight[body] += 1.0f;
        }
    }
    if (static_cast<int>(stackedBody.size()) < bodies)
        stackedBody.resize(bodies, 0.0f);
    std::vector<float> off(bodies, 0.0f), count(bodies, 0.0f);
    for (Constraint &c : constraints)
    {
        if (c.kind != Kind::Distance || c.broken != 0u)
            continue;
        const Particle &a = points[c.a], &b = points[c.b];
        const float span = a.radius + b.radius;
        const int body = std::max(0, a.body);
        const bool sane = c.rest >= 0.25f * span;
        const float typical = weight[body] > 0.0f ? sum[body] / weight[body] : 0.0f;
        const float rest = sane ? c.rest : typical;
        if (rest <= 0.0f)
            continue;
        // Measured afresh, not through the join's link (which the solver
        // keeps and carries: a long join's is not to be searched again
        // here).
        const float length = towards(points[c.a].at, points[c.b].at).length();
        const float share = std::fabs(length - rest) / rest;
        off[body] += std::min(share, 4.0f);
        count[body] += 1.0f;
    }
    for (Constraint &c : constraints)
    {
        if (c.kind == Kind::None || c.broken != 0u)
        {
            c.stacked = 1u;
            continue;
        }
        const int body = std::max(0, points[c.a].body);
        const float mean = count[body] > 0.0f ? off[body] / count[body] : 0.0f;
        // Marked at a mean over a fifth; at ease once it has read under a
        // tenth (hysteresis, so a body wavering about the mark does not
        // flap its joins in and out of the judge).
        float &state = stackedBody[body];
        state = state > 0.5f ? (mean > 0.1f ? 1.0f : 0.0f) : (mean > 0.2f ? 1.0f : 0.0f);
        c.stacked = state > 0.5f ? 1u : 0u;
    }
}

// ---------------------------------------------------------------------------
// setMotion, setAngles, stopBody, stepAlone — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::setMotion(const std::vector<Motion> &motions)
{
    for (const Motion &m : motions)
    {
        points[m.particle].velocity = m.velocity;
        points[m.particle].inverseMass = m.inverseMass;
    }
}

void ParticleWorld::setAngles(const std::vector<std::pair<int, float>> &rests)
{
    for (const auto &[c, rest] : rests)
        constraints[c].rest = rest;
}

void ParticleWorld::stopBody(int body)
{
    std::vector<Motion> stopped;
    for (size_t i = 0; i < points.size(); i++)
        if (points[i].body == body && !points[i].gone)
            stopped.push_back({static_cast<int>(i), {0.0f, 0.0f}, points[i].inverseMass});
    setMotion(stopped);
    for (Shape &s : shapeBodies)
        if (s.body == body)
        {
            s.velocity = {0.0f, 0.0f};
            s.spin = 0.0f;
        }
}

void ParticleWorld::stepAlone(const std::vector<int> &bodies, float dt)
{
    held.clear();
    letGo.clear();
    for (size_t i = 0; i < points.size(); i++)
        if (std::find(bodies.begin(), bodies.end(), points[i].body) == bodies.end() && points[i].inverseMass > 0.0f)
        {
            held.push_back({static_cast<int>(i), points[i].velocity, 0.0f});
            letGo.push_back({static_cast<int>(i), points[i].velocity, points[i].inverseMass});
        }
    setMotion(held);
    // The other bodies' shapes held still likewise, and given back.
    std::vector<Shape> kept;
    for (Shape &s : shapeBodies)
    {
        kept.push_back(s);
        if (std::find(bodies.begin(), bodies.end(), s.body) == bodies.end())
            s.inverseMass = s.inverseInertia = 0.0f;
    }
    // The solids held where they are (still met), and set going again.
    std::vector<Solid> going = solids;
    for (Solid &s : solids)
    {
        s.velocity = s.spin = glm::vec3(0.0f);
        s.period = 0.0f;
    }
    step(dt);
    for (size_t k = 0; k < solids.size() && k < going.size(); k++)
    {
        solids[k].velocity = going[k].velocity;
        solids[k].spin = going[k].spin;
        solids[k].period = going[k].period;
    }
    setMotion(letGo);
    for (size_t k = 0; k < shapeBodies.size(); k++)
        if (std::find(bodies.begin(), bodies.end(), shapeBodies[k].body) == bodies.end())
        {
            shapeBodies[k].inverseMass = kept[k].inverseMass;
            shapeBodies[k].inverseInertia = kept[k].inverseInertia;
            shapeBodies[k].velocity = kept[k].velocity;
            shapeBodies[k].spin = kept[k].spin;
        }
}

// ---------------------------------------------------------------------------
// gatherNearby — see the header. The margin: twice the fastest particle's
// travel in the step (it may speed up within it), and at least a unit, but
// at most MARGIN_RADII of the widest particle's radii (a particle faster
// than that may miss a contact in this step: it is a runaway).
// Pairs are found by their 3D positions (a lower bound of their distance
// along the space), through a grid of cubes as wide as the farthest reach:
// two particles within reach lie in the same or neighbouring cubes, so each
// is compared with the 27 cubes round it, not every particle (at 21,119
// particles the n² search took most of a frame's two seconds). The cubes
// are hashed into buckets (twice as many as particles), the particles
// sorted into them by counting (each bucket in index order); each
// particle's candidates are sorted, so the pairs come out in the order the
// n² search made them (i, then j rising), and the contacts are solved in
// the same order: the same results to the bit.
// ---------------------------------------------------------------------------
void ParticleWorld::gatherNearby(float stepTime)
{
    float fastest = 0.0f, widest = 0.0f;
    for (const Particle &p : points)
    {
        fastest = std::max(fastest, p.velocity.length());
        widest = std::max(widest, p.radius);
    }
    // A shape's points move as fast as its middle and its turn at its
    // farthest corner.
    shapeNear.resize(shapeBodies.size());
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        const Shape &s = shapeBodies[k];
        float far = 0.0f;
        for (const std::vector<Vec2> &loop : s.loops)
            for (const Vec2 c : loop)
                far = std::max(far, c.length());
        shapeNear[k].reach = far + s.radius;
        shapeNear[k].placed = false;
        if (s.gone)
            continue;
        fastest = std::max(fastest, s.velocity.length() + std::fabs(s.spin) * far);
        widest = std::max(widest, s.radius);
    }
    margin = std::max(1.0f, std::min(2.0f * fastest * stepTime, MARGIN_RADII * widest));
    nearby.resize(points.size());
    stood.resize(points.size(), SpacePoint{-1, {0.0f, 0.0f}});
    for (size_t i = 0; i < points.size(); i++)
    {
        nearby[i].cell = points[i].at.cell;
        nearby[i].walls.clear();
        if (points[i].inverseMass > 0.0f && (points[i].mask & WALLS))
            space.wallsNear(points[i].at, points[i].radius + margin, nearby[i].walls);
    }
    // Each shape's corners' walls, and its sides' walls' corners (from the
    // side's first corner, as far as the side and its thickness, and twice
    // the margin).
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        const Shape &s = shapeBodies[k];
        ShapeNear &near = placedShape(static_cast<int>(k));
        const size_t n = near.corners.size();
        near.walls.assign(n, {});
        near.sideCell.assign(n, -1);
        near.sideCorners.assign(n, {});
        if (s.gone || s.inverseMass + s.inverseInertia <= 0.0f || !(s.mask & WALLS))
            continue;
        for (size_t c = 0; c < n; c++)
        {
            near.walls[c].cell = near.corners[c].at.cell;
            space.wallsNear(near.corners[c].at, s.radius + margin, near.walls[c].walls);
        }
        for (size_t l = 0; l + 1 < near.loopStart.size(); l++)
            for (int c = near.loopStart[l]; c < near.loopStart[l + 1]; c++)
            {
                const int next = c + 1 < near.loopStart[l + 1] ? c + 1 : near.loopStart[l];
                const float side = (near.corners[next].arm - near.corners[c].arm).length();
                near.sideCell[c] = near.corners[c].at.cell;
                cornersNear(near.corners[c].at, side + s.radius + 2.0f * margin, near.sideCorners[c]);
            }
    }
    pairs.clear();
    // The shapes against the particles and each other: those whose 3D
    // distance (never more than along the surface) is within their reaches.
    shapeParticles.clear();
    shapePairs.clear();
    for (size_t k = 0; k < shapeBodies.size(); k++)
    {
        const Shape &s = shapeBodies[k];
        if (s.gone)
            continue;
        const glm::vec3 at = space.position(s.at);
        for (size_t i = 0; i < points.size(); i++)
        {
            const Particle &p = points[i];
            if (p.gone || s.inverseMass + s.inverseInertia + p.inverseMass <= 0.0f || !meetsShape(static_cast<int>(k), p))
                continue;
            const float reach = shapeNear[k].reach + p.radius + 2.0f * margin;
            const glm::vec3 d = space.position(p.at) - at;
            if (glm::dot(d, d) < reach * reach)
                shapeParticles.push_back({static_cast<int>(k), static_cast<int>(i)});
        }
        for (size_t j = k + 1; j < shapeBodies.size(); j++)
        {
            const Shape &o = shapeBodies[j];
            if (o.gone || s.inverseMass + s.inverseInertia + o.inverseMass + o.inverseInertia <= 0.0f ||
                !shapesMeet(static_cast<int>(k), static_cast<int>(j)))
                continue;
            const float reach = shapeNear[k].reach + shapeNear[j].reach + 2.0f * margin;
            const glm::vec3 d = space.position(o.at) - at;
            if (glm::dot(d, d) < reach * reach)
                shapePairs.push_back({static_cast<int>(k), static_cast<int>(j)});
        }
    }
    const size_t n = points.size();
    if (n < 2)
        return;
    const float cube = 2.0f * widest + 2.0f * margin; // the farthest reach
    size_t buckets = 1;
    while (buckets < 2 * n)
        buckets *= 2;
    std::vector<glm::vec3> where(n);
    std::vector<glm::ivec3> cubeOf(n);
    std::vector<uint32_t> start(buckets + 1, 0), sorted(n);
    auto bucket = [&](glm::ivec3 c)
    {
        const uint32_t h = static_cast<uint32_t>(c.x) * 73856093u ^ static_cast<uint32_t>(c.y) * 19349663u ^
                           static_cast<uint32_t>(c.z) * 83492791u;
        return h & static_cast<uint32_t>(buckets - 1);
    };
    for (size_t i = 0; i < n; i++)
    {
        where[i] = space.position(points[i].at);
        cubeOf[i] = glm::ivec3(glm::floor(where[i] / cube));
        start[bucket(cubeOf[i]) + 1]++;
    }
    for (size_t b = 0; b < buckets; b++)
        start[b + 1] += start[b];
    {
        std::vector<uint32_t> fill(start.begin(), start.end() - 1);
        for (size_t i = 0; i < n; i++)
            sorted[fill[bucket(cubeOf[i])]++] = static_cast<uint32_t>(i);
    }
    std::vector<uint32_t> candidates;
    for (size_t i = 0; i < n; i++)
    {
        const Particle &a = points[i];
        candidates.clear();
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                for (int dz = -1; dz <= 1; dz++)
                {
                    const glm::ivec3 c = cubeOf[i] + glm::ivec3(dx, dy, dz);
                    const uint32_t b = bucket(c);
                    for (uint32_t k = start[b]; k < start[b + 1]; k++)
                        if (sorted[k] > i && cubeOf[sorted[k]] == c)
                            candidates.push_back(sorted[k]);
                }
        std::sort(candidates.begin(), candidates.end());
        for (const uint32_t j : candidates)
        {
            const Particle &b = points[j];
            if (a.inverseMass + b.inverseMass <= 0.0f || !meet(static_cast<int>(i), static_cast<int>(j)))
                continue;
            const float reach = a.radius + b.radius + 2.0f * margin;
            const glm::vec3 d = where[j] - where[i];
            if (d.x * d.x + d.y * d.y + d.z * d.z < reach * reach)
                pairs.push_back({static_cast<int>(i), static_cast<int>(j)});

        }
    }
}

// ---------------------------------------------------------------------------
// cornersNear — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::cornersNear(SpacePoint p, float reach, std::vector<Vec2> &out)
{
    wallScratch.clear();
    space.wallsNear(p, reach, wallScratch);
    for (const NearWall &w : wallScratch)
        for (const Vec2 c : {w.a, w.b})
            if ((c - p.p).lengthSq() <= reach * reach)
                out.push_back(c);
}

// ---------------------------------------------------------------------------
// meet — see the header.
// ---------------------------------------------------------------------------
bool ParticleWorld::meet(int i, int j) const
{
    const Particle &a = points[i], &b = points[j];
    if (!(a.mask & b.category) || !(b.mask & a.category))
        return false;
    if (!passing[i].empty() && std::find(passing[i].begin(), passing[i].end(), j) != passing[i].end())
        return false;
    if (a.body != b.body)
        return apart.empty() ||
               std::find(apart.begin(), apart.end(),
                         std::make_pair(std::min(a.body, b.body), std::max(a.body, b.body))) == apart.end();
    if (a.body >= 0 && a.body < static_cast<int>(selfContacts.size()) && !selfContacts[a.body])
        return false;
    return std::find(joined[i].begin(), joined[i].end(), j) == joined[i].end();
}

// ---------------------------------------------------------------------------
// substep — one substep of h seconds (see the header): drag and motion, the
// constraints once each, the contacts (their corrections changing the
// velocities as they go: shift), then the walls' bounce; the shapes and
// solids moved with the particles, their contacts after the particles'.
// ---------------------------------------------------------------------------
void ParticleWorld::substep(float h, float ahead)
{
    substepTime = h;
    pullSprings(h);
    moveParticles(points, h);
    if (!shapeBodies.empty())
        moveShapes(h);
    if (!solids.empty())
        moveSolids(h);
    solveAll(h);
    if (anyBroken.load(std::memory_order_relaxed))
        breakApart();

    touches.clear();
    for (size_t i = 0; i < points.size(); i++)
        if (points[i].inverseMass > 0.0f && (points[i].mask & WALLS) && !sleeping(points[i].body))
            collideWalls(static_cast<int>(i));
    collideParticles();
    if (!shapeBodies.empty())
        collideShapes();
    if (!solids.empty())
        collideSolids();
    // (What pushed them since may have pushed them through.)
    for (size_t i = 0; i < points.size(); i++)
        if (points[i].inverseMass > 0.0f && (points[i].mask & WALLS) && !nearby[i].walls.empty() &&
            !sleeping(points[i].body))
            keepSide(static_cast<int>(i));
    if (!obstacles.empty() && space.flat)
        collideObstacles(ahead);
    bounce();
}

// ---------------------------------------------------------------------------
// setMaySleep, findSleepers — see the header. A body ready to sleep is kept
// awake by anything awake that can move and is joined to it by a constraint,
// pulls it by a spring, or may touch it within the step (the pairs, shapes
// and moving solids gathered); what it keeps awake may in turn keep awake
// what is joined to that, so the looking goes on until nothing changes.
// ---------------------------------------------------------------------------
void ParticleWorld::setMaySleep(int body, bool may)
{
    if (static_cast<int>(maySleep.size()) <= body)
        maySleep.resize(static_cast<size_t>(body) + 1, 0);
    maySleep[body] = may;
}

void ParticleWorld::findSleepers(float h)
{
    anyAsleep = false;
    if (std::find(maySleep.begin(), maySleep.end(), 1) == maySleep.end())
    {
        asleep.clear();
        return;
    }
    const size_t n = static_cast<size_t>(bodies);
    maySleep.resize(n, 0);
    stillFor.resize(n, 0.0f);
    std::vector<uint8_t> moves(n, 0);
    for (const Particle &p : points)
        if (p.body >= 0 && p.velocity.lengthSq() > SLEEP_SPEED * SLEEP_SPEED)
            moves[p.body] = 1;
    bool ready = false;
    asleep.assign(n, 0);
    for (size_t b = 0; b < n; b++)
    {
        stillFor[b] = moves[b] ? 0.0f : stillFor[b] + h;
        asleep[b] = maySleep[b] && stillFor[b] >= SLEEP_TIME && obstacles.empty();
        ready = ready || asleep[b];
    }
    if (!ready)
        return;
    // Two particles that touch or are joined: a sleeper woken by the other's
    // being awake and free to move. True if one was.
    auto wake = [&](int i, int j) {
        const Particle &a = points[i], &b = points[j];
        const bool sa = sleeping(a.body), sb = sleeping(b.body);
        if (sa == sb || (sa ? b : a).inverseMass <= 0.0f)
            return false;
        asleep[sa ? a.body : b.body] = 0;
        return true;
    };
    auto wakeAlone = [&](int i) {
        if (sleeping(points[i].body))
            asleep[points[i].body] = 0;
    };
    for (const auto &[k, i] : shapeParticles)
        if (shapeBodies[k].inverseMass + shapeBodies[k].inverseInertia > 0.0f)
            wakeAlone(i);
    for (const auto &[k, i] : solidParticles)
        if (solids[k].period > 0.0f || glm::length(solids[k].velocity) + glm::length(solids[k].spin) > 0.0f)
            wakeAlone(i);
    for (const Constraint &c : constraints)
        if (c.kind == Kind::ShapeJoint || c.kind == Kind::ShapeAngle)
            wakeAlone(c.a);
    for (const Spring &s : springs)
        if (s.particle >= 0 && s.maxForce > 0.0f && s.reaction < 0)
            wakeAlone(s.particle);
    for (bool changed = true; changed;)
    {
        changed = false;
        for (const auto &[i, j] : pairs)
            changed = wake(i, j) || changed;
        for (const Constraint &c : constraints)
            if (c.kind == Kind::Distance || c.kind == Kind::Angle)
            {
                changed = wake(c.a, c.b) || changed;
                if (c.kind == Kind::Angle)
                    changed = wake(c.b, c.c) || changed;
            }
        for (const Spring &s : springs)
            if (s.particle >= 0 && s.maxForce > 0.0f && s.reaction >= 0)
                changed = wake(s.particle, s.reaction) || changed;
    }
    anyAsleep = std::find(asleep.begin(), asleep.end(), 1) != asleep.end();
    if (!anyAsleep)
        return;
    pairs.erase(std::remove_if(pairs.begin(), pairs.end(),
                               [&](const std::pair<int, int> &p)
                               { return sleeping(points[p.first].body) || sleeping(points[p.second].body); }),
                pairs.end());
    awakeConstraints.clear();
    for (size_t k = 0; k < constraints.size(); k++)
        if (constraints[k].kind != Kind::None && !sleeping(points[constraints[k].a].body))
            awakeConstraints.push_back(static_cast<int>(k));
}

// ---------------------------------------------------------------------------
// solveAll — every constraint once: by islands on the threads, each in its
// order, else in order.
// ---------------------------------------------------------------------------
void ParticleWorld::solveAll(float h)
{
    if (anyAsleep)
        for (int i : awakeConstraints)
            solve(constraints[i], h);
    else if (pool && pool->threadCount() > 1)
    {
        if (islandsStale)
            findIslands();
        pool->parallelFor(
            static_cast<int>(islands.size()),
            [&](int k)
            {
                for (int i : islands[k])
                    solve(constraints[i], h);
            },
            1);
    }
    else
        for (Constraint &c : constraints)
            solve(c, h);
}

// ---------------------------------------------------------------------------
// moveParticles — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::moveParticles(std::vector<Particle> &moved, float h) const
{
    for (Particle &p : moved)
    {
        if (p.inverseMass <= 0.0f || (anyAsleep && &moved == &points && sleeping(p.body)))
        {
            p.velocity = {0.0f, 0.0f};
            continue;
        }
        p.velocity = p.velocity * std::exp(-p.drag * h);
        bool mirrored = false;
        p.at = go(p.at, p.velocity * h, &p.velocity, &mirrored);
        if (mirrored)
            p.hand = -p.hand;
    }
}

// ---------------------------------------------------------------------------
// solve, findIslands — see the header. Islands: the particles joined by
// constraints (union-find; a shape one more, after the particles, so what
// holds to one shape is one island), each constraint filed under its
// particles'.
// ---------------------------------------------------------------------------
void ParticleWorld::solve(Constraint &c, float h)
{
    switch (c.kind)
    {
    case Kind::None:
        break;
    case Kind::Distance:
        solveDistance(c, h);
        break;
    case Kind::Angle:
        solveAngle(c, h);
        break;
    case Kind::Pin:
        solvePin(c, h);
        break;
    case Kind::ShapeJoint:
        solveShapeJoint(c, h);
        break;
    case Kind::ShapeAngle:
        solveShapeAngle(c, h);
        break;
    }
}

void ParticleWorld::findIslands()
{
    std::vector<int> root(points.size() + shapeBodies.size());
    for (size_t i = 0; i < root.size(); i++)
        root[i] = static_cast<int>(i);
    auto find = [&](int i)
    {
        while (root[i] != i)
            i = root[i] = root[root[i]];
        return i;
    };
    auto join = [&](int a, int b) { root[find(a)] = find(b); };
    for (const Constraint &c : constraints)
    {
        if (c.kind == Kind::Distance)
            join(c.a, c.b);
        else if (c.kind == Kind::Angle)
        {
            join(c.a, c.b);
            join(c.b, c.c);
        }
        else if (c.kind == Kind::ShapeJoint)
            join(c.a, static_cast<int>(points.size()) + c.c);
        else if (c.kind == Kind::ShapeAngle)
        {
            join(c.a, c.b);
            join(c.b, static_cast<int>(points.size()) + c.c);
        }
    }
    std::vector<int> islandOf(root.size(), -1);
    islands.clear();
    for (size_t k = 0; k < constraints.size(); k++)
    {
        if (constraints[k].kind == Kind::None)
            continue;
        const int r = find(constraints[k].a);
        if (islandOf[r] < 0)
        {
            islandOf[r] = static_cast<int>(islands.size());
            islands.emplace_back();
        }
        islands[islandOf[r]].push_back(static_cast<int>(k));
    }
    std::stable_sort(islands.begin(), islands.end(),
                     [](const std::vector<int> &a, const std::vector<int> &b) { return a.size() > b.size(); });
    islandsStale = false;
}

// ---------------------------------------------------------------------------
// pullSprings — each spring's force (stiffness × the way to its point, plus
// damping × the point's velocity less the particle's), at most its
// maxForce, changes its particle's velocity over the substep (and the
// opposite, its reaction particle's), or its shape's velocity and spin by
// where its point lies (placed as the shape places its corners); then its
// point moves on by its velocity.
// ---------------------------------------------------------------------------
void ParticleWorld::pullSprings(float h)
{
    for (Spring &s : springs)
    {
        if (s.shape >= 0)
        {
            Shape &shape = shapeBodies[s.shape];
            if (!shape.gone && shape.inverseMass + shape.inverseInertia > 0.0f)
            {
                const ShapePoint at = placeShapePoint(shape, s.offset);
                const Hold hold = {s.shape, at.arm, at.turn};
                Vec2 force = towards(at.at, s.target) * s.stiffness + (s.targetVelocity - velocityAt(hold)) * s.damping;
                const float size = force.length();
                if (size > s.maxForce)
                    force = force * (s.maxForce / size);
                if (size > 0.0f)
                    impulseAt(hold, force * (1.0f / force.length()), force.length() * h);
                shape.spin *= std::exp(-s.turnDamping * shape.inverseInertia * h);
                if (s.steady)
                    shape.spin = 0.0f;
            }
            s.target = go(s.target, s.targetVelocity * h, &s.targetVelocity);
            continue;
        }
        if (s.particle < 0)
            continue;
        Particle &p = points[s.particle];
        if (p.inverseMass > 0.0f)
        {
            Vec2 force = towards(p.at, s.target) * s.stiffness + (s.targetVelocity - p.velocity) * s.damping;
            const float size = force.length();
            if (size > s.maxForce)
                force = force * (s.maxForce / size);
            p.velocity = p.velocity + force * (p.inverseMass * h);
            if (s.reaction >= 0)
            {
                Particle &r = points[s.reaction];
                r.velocity = r.velocity - (r.at.cell == p.at.cell ? force : turnInto(p, r, force)) * (r.inverseMass * h);
            }
        }
        s.target = go(s.target, s.targetVelocity * h, &s.targetVelocity);
    }
}

// ---------------------------------------------------------------------------
// shift, apartWay, turnInto — see the header. The turn between two charts: in from's,
// the way to `to` is a; in to's, the way from `from` to it is the opposite
// of the way back, b; the turn takes a's direction to b's.
// ---------------------------------------------------------------------------
void ParticleWorld::place(Particle &p, Vec2 v) const
{
    if (v.x != 0.0f || v.y != 0.0f)
    {
        bool mirrored = false;
        p.at = go(p.at, v, &p.velocity, &mirrored);
        if (mirrored)
            p.hand = -p.hand;
    }
}

void ParticleWorld::shift(Particle &p, Vec2 v) const
{
    if (v.x == 0.0f && v.y == 0.0f)
        return;
    const float before = p.velocity.lengthSq();
    p.velocity = p.velocity + v * (1.0f / substepTime);
    const float after = p.velocity.lengthSq(), most = std::max(before, CORRECTION_SPEED * CORRECTION_SPEED);
    if (after > most)
        p.velocity = p.velocity * std::sqrt(most / after);
    bool mirrored = false;
    p.at = go(p.at, v, &p.velocity, &mirrored);
    if (mirrored)
        p.hand = -p.hand;
}

Vec2 ParticleWorld::apartWay(int i, int j)
{
    constexpr float GOLDEN = 2.39996323f; // the golden angle (rad)
    auto spot = [&](int k)
    {
        const float r = std::sqrt(static_cast<float>(k) + 1.0f), turn = GOLDEN * static_cast<float>(k);
        return Vec2{r * std::cos(turn), r * std::sin(turn)};
    };
    return (spot(j) - spot(i)).normalized();
}

Vec2 ParticleWorld::turnInto(const Particle &from, const Particle &to, Vec2 v) const
{
    if (from.at.cell == to.at.cell)
        return v;
    const Vec2 a = towards(from.at, to.at), b = towards(to.at, from.at) * -1.0f;
    const float la = a.length(), lb = b.length();
    if (la < 1e-6f || lb < 1e-6f)
        return v;
    const float c = a.dot(b) / (la * lb), s = cross(a, b) / (la * lb);
    return {c * v.x - s * v.y, s * v.x + c * v.y};
}

// ---------------------------------------------------------------------------
// solveDistance — XPBD for |b − a| = rest: its error C = length − rest, its
// gradient −n at a and n at b (n the way from a to b, at each); one step
// Δλ = −C / (w_a + w_b + α / h²), each moved by its w Δλ ∇C. Two at one
// point (a body laid on itself) are pushed apart along apartWay, not
// tested for breaking (they did nothing: a stack stayed one point).
// Measured through the join's link (searched again when an end is in
// another cell). A join long against the cells measures roughly: where the
// search's shortest way between its ends changes as an end crosses a
// cell, the measure jumps (rigid shapes are poses for this: ParticleWorld
// ::Shape).
// ---------------------------------------------------------------------------
void ParticleWorld::solveDistance(Constraint &c, float h)
{
    Particle &a = points[c.a], &b = points[c.b];
    const float wa = a.inverseMass, wb = b.inverseMass, alpha = c.compliance / (h * h);
    if (wa + wb + alpha <= 0.0f)
        return;
    Turn turn;
    const bool same = a.at.cell == b.at.cell;
    const Vec2 ab = towards(a.at, b.at, turn, c.link[0]);
    const float length = ab.length();
    const bool apart = length >= 1e-6f; // else at one point: no way between them
    const Vec2 nA = apart ? ab * (1.0f / length) : apartWay(c.a, c.b);
    const Vec2 nB = turnBy(nA, turn, same);
    // Not judged while its body's joins read far from their rests on
    // average (markStacked): what a body stacked at one point opens out
    // through is not the body's shape, and was broken by it. The solving
    // goes on: it pulls the body into its shape as it opens.
    if (apart && c.stacked == 0u && distanceShare(c, length) > 1.0f)
    {
        c.broken = true;
        anyBroken.store(true, std::memory_order_relaxed);
    }
    const float lambda = -(length - c.rest) / (wa + wb + alpha);
    c.force = std::fabs(lambda) / (h * h);
    shift(a, nA * (-wa * lambda));
    shift(b, nB * (wb * lambda));
}

// ---------------------------------------------------------------------------
// solveAngle — XPBD for the angle θ at j from u = i − j to w = k − j (in j's
// chart, unwrapped from its last measure, see Constraint::last): its error
// C = θ − rest, its gradient −u⊥ / |u|² at
// i, w⊥ / |w|² at k, and minus their sum at j (⊥: turned a quarter
// counter-clockwise); one step Δλ = −C / (Σ w |∇C|² + α / h²), each moved by
// its w Δλ ∇C (i's and k's turned into their own charts).
// ---------------------------------------------------------------------------
void ParticleWorld::solveAngle(Constraint &c, float h)
{
    Particle &pi = points[c.a], &pj = points[c.b], &pk = points[c.c];
    Turn toI, toK; // the turns from j's chart into i's and k's
    const bool sameI = pi.at.cell == pj.at.cell, sameK = pk.at.cell == pj.at.cell;
    const Vec2 u = towards(pj.at, pi.at, toI, c.link[0]), w = towards(pj.at, pk.at, toK, c.link[1]);
    const float uu = u.lengthSq(), ww = w.lengthSq();
    if (uu < 1e-10f || ww < 1e-10f)
        return;
    // Unwrapped: the angle moves far less than a half turn a substep.
    constexpr float PI = static_cast<float>(M_PI);
    // (Read through j's hand: the same angle however its chart sees it.)
    float turn = pj.hand * fastAtan2(cross(u, w), u.dot(w)) - c.last;
    turn -= turn > PI ? 2.0f * PI : turn < -PI ? -2.0f * PI : 0.0f;
    c.last += turn;
    const float error = c.last - c.rest;
    const Breaking &limit = breakingOf(pj.body);
    // Not judged while its body's joins read far from their rests on
    // average (markStacked): what a body stacked at one point opens out
    // through is not the body's shape, and was broken by it.
    if (limit.bend > 0.0f && c.stacked == 0u && std::fabs(error) > limit.bend)
    {
        c.broken = true;
        anyBroken.store(true, std::memory_order_relaxed);
    }
    const Vec2 gi = perp(u) * (-pj.hand / uu), gk = perp(w) * (pj.hand / ww), gj = (gi + gk) * -1.0f;
    const float wi = pi.inverseMass, wj = pj.inverseMass, wk = pk.inverseMass;
    const float denominator =
        wi * gi.lengthSq() + wj * gj.lengthSq() + wk * gk.lengthSq() + c.compliance / (h * h);
    if (denominator <= 0.0f)
        return;
    // Damping: the error's rate of change (∇C · v, the velocities turned
    // into j's chart), a share γ = α β / h of it taken off.
    float lambda;
    if (c.damping > 0.0f && c.compliance > 0.0f)
    {
        const float rate = gi.dot(turnBack(pi.velocity, toI, sameI)) + gj.dot(pj.velocity) +
                           gk.dot(turnBack(pk.velocity, toK, sameK));
        const float gamma = c.compliance * c.damping / h;
        lambda = -(error + gamma * h * rate) / ((1.0f + gamma) * (denominator - c.compliance / (h * h)) +
                                                c.compliance / (h * h));
    }
    else
        lambda = -error / denominator;
    // The limit: past it, held back to it outright.
    if (c.limit > 0.0f)
    {
        const float turned = c.last + lambda * (wi * gi.lengthSq() + wj * gj.lengthSq() + wk * gk.lengthSq()) - c.shape;
        const float over = turned > c.limit ? turned - c.limit : turned < -c.limit ? turned + c.limit : 0.0f;
        const float stiff = wi * gi.lengthSq() + wj * gj.lengthSq() + wk * gk.lengthSq();
        if (over != 0.0f && stiff > 0.0f)
            lambda -= over / stiff;
    }
    shift(pi, turnBy(gi * (wi * lambda), toI, sameI));
    shift(pk, turnBy(gk * (wk * lambda), toK, sameK));
    shift(pj, gj * (wj * lambda));
}

// ---------------------------------------------------------------------------
// solvePin — XPBD for the particle at its target: C its distance from it,
// moved towards it.
// ---------------------------------------------------------------------------
void ParticleWorld::solvePin(const Constraint &c, float h)
{
    Particle &a = points[c.a];
    const float wa = a.inverseMass;
    if (wa <= 0.0f)
        return;
    const Vec2 toTarget = towards(a.at, c.target);
    const float distance = toTarget.length();
    if (distance < 1e-6f)
        return;
    const float lambda = -distance / (wa + c.compliance / (h * h));
    shift(a, toTarget * (-wa * lambda / distance));
}

// Whether the way from `from` to `to` crosses the wall.
static bool crossesWall(Vec2 from, Vec2 to, const NearWall &wall)
{
    const Vec2 side = wall.b - wall.a, way = to - from;
    return cross(side, from - wall.a) * cross(side, to - wall.a) < 0.0f &&
           cross(way, wall.a - from) * cross(way, wall.b - from) <= 0.0f;
}

// ---------------------------------------------------------------------------
// stoodAt — where the particle stood after the walls last had it, in its
// chart now, and the walls near it reaching that far; false: not yet, or
// put elsewhere since (further off than anything solved moves it).
// ---------------------------------------------------------------------------
bool ParticleWorld::stoodAt(int index, Vec2 &from)
{
    const Particle &p = points[index];
    Nearby &near = nearby[index];
    const SpacePoint &last = stood[index];
    if (last.cell < 0)
        return false;
    const float far = 8.0f * (p.radius + margin);
    if (last.cell == p.at.cell)
        from = last.p;
    else
    {
        const glm::vec3 d = space.position(last) - space.position(p.at);
        if (glm::dot(d, d) >= far * far)
            return false;
        from = p.at.p + towards(p.at, last);
    }
    const float way = (p.at.p - from).length();
    if (way >= far)
        return false;
    if (near.cell != p.at.cell || way > margin)
    {
        near.cell = p.at.cell;
        near.walls.clear();
        space.wallsNear(p.at, p.radius + way + margin, near.walls);
    }
    return true;
}

// ---------------------------------------------------------------------------
// keepSide — the particle back where it stood if it lies across a wall from
// there.
// ---------------------------------------------------------------------------
void ParticleWorld::keepSide(int index)
{
    Particle &p = points[index];
    Vec2 from;
    if (!stoodAt(index, from))
        return;
    for (const NearWall &wall : nearby[index].walls)
        if (crossesWall(from, p.at.p, wall))
        {
            place(p, from - p.at.p);
            return;
        }
}

// ---------------------------------------------------------------------------
// collideWalls — the particle pushed out of every wall it overlaps (along
// the way from the wall's nearest point to it), its slide along the wall
// (its velocity along it over the substep) cut back by friction (by up to
// friction × how far it was pushed); each touch noted for its bounce.
// One driven across a wall since it last stood here (a limb caught between
// two bodies, or hauled round a corner, by what was solved after the walls)
// is pushed back out on the side it came from: pushed off the wall as it
// lay, it was let through, and then kept on the far side. Where the walls
// still leave it across one (a corner), it goes back to where it stood.
// ---------------------------------------------------------------------------
void ParticleWorld::collideWalls(int index)
{
    Particle &p = points[index];
    Nearby &near = nearby[index];
    if (near.cell != p.at.cell) // crossed into another cell's chart: ask again
    {
        near.cell = p.at.cell;
        near.walls.clear();
        space.wallsNear(p.at, p.radius + margin, near.walls);
    }
    Vec2 from = {0.0f, 0.0f};
    const bool kept = stoodAt(index, from);
    const int cell = p.at.cell;
    for (const NearWall &wall : near.walls)
    {
        const Vec2 nearest = Vec2::closestPointOnSegment(p.at.p, wall.a, wall.b);
        Vec2 away = p.at.p - nearest;
        float distance = away.length();
        const bool through = kept && p.at.cell == cell && crossesWall(from, p.at.p, wall);
        if (distance >= p.radius && !through)
            continue;
        Vec2 normal;
        if (through)
        {
            normal = perp(wall.b - wall.a).normalized();
            if (normal.dot(from - wall.a) < 0.0f)
                normal = normal * -1.0f;
            distance = normal.dot(p.at.p - wall.a); // (below 0: past it)
        }
        else if (distance > 1e-6f)
            normal = away * (1.0f / distance);
        else
        {
            // On the wall itself: out along its normal, the side it came from.
            normal = perp(wall.b - wall.a).normalized();
            if (normal.dot(p.velocity) > 0.0f)
                normal = normal * -1.0f;
        }
        const float push = p.radius - distance;
        const float speedBefore = normal.dot(p.velocity); // the velocity it moved with this substep
        place(p, normal * push);
        // Friction: the slide along the wall this substep, cut back.
        const Vec2 moved = p.velocity * substepTime;
        const Vec2 slide = moved - normal * moved.dot(normal);
        const float slideLength = slide.length();
        if (slideLength > 1e-7f)
            shift(p, slide * (-std::min(1.0f, friction * push / slideLength)));
        touches.push_back({index, p.at.cell, normal, speedBefore});
    }
    if (kept && !near.walls.empty())
        keepSide(index);
    stood[index] = p.at;
}

// ---------------------------------------------------------------------------
// collideParticles — every two particles that overlap (of the step's pairs:
// of different bodies, or of one body not joined by a distance; measured
// along the space), pushed apart along the way between them (two at one
// point along apartWay), each by its share of the masses. A pair in two
// cells whose straight (3D) distance is already a twentieth past touching
// is passed over before measuring along the surface (for a pair not in
// neighbouring cells a search through the triangles between: unfold). The
// measure along the surface is all but never shorter than the straight
// one: but where the straight line in the unfolding leaves the triangles
// laid (round a saddle's corner), it is, by up to 0.65% in the scenes
// (break.json; with a thousandth of slack the skip changed its timeline).
// The far pairs, the costly ones, are passed over all the same.
// ---------------------------------------------------------------------------
void ParticleWorld::collideParticles()
{
    for (const auto &[i, j] : pairs)
    {
        Particle &a = points[i], &b = points[j];
        const float reach = a.radius + b.radius;
        const float wa = a.inverseMass, wb = b.inverseMass;
        if (!space.flat && a.at.cell != b.at.cell)
        {
            const glm::vec3 d = space.position(b.at) - space.position(a.at);
            const float slack = 1.05f * reach;
            if (d.x * d.x + d.y * d.y + d.z * d.z >= slack * slack)
                continue;
        }
        Turn turn;
        const Vec2 ab = towards(a.at, b.at, turn);
        const float distance = ab.length();
        if (distance >= reach)
            continue;
        const Vec2 nA = distance >= 1e-6f ? ab * (1.0f / distance) : apartWay(i, j);
        const float overlap = (reach - distance) / (wa + wb);
        const bool same = a.at.cell == b.at.cell;
        const Vec2 nB = turnBy(nA, turn, same);
        place(a, nA * (-wa * overlap));
        place(b, nB * (wb * overlap));
        // The speed at which they still close: taken off, shared by their
        // masses (inelastic; momentum kept).
        const float closing = (a.velocity.dot(nA) - b.velocity.dot(nB));
        if (closing > 0.0f)
        {
            a.velocity = a.velocity - nA * (closing * wa / (wa + wb));
            b.velocity = b.velocity + nB * (closing * wb / (wa + wb));
        }
    }
}

// ---------------------------------------------------------------------------
// collideObstacles — each particle overlapping an obstacle (where that is
// `ahead` seconds before the end of the step) pushed out of it; overlapping,
// it moves with the obstacle (its velocity away from it no faster than the
// obstacle's own: no bounce, so it is shoved, not batted), its slide along
// it slowed by friction as against a wall.
// ---------------------------------------------------------------------------
void ParticleWorld::collideObstacles(float ahead)
{
    for (const Obstacle &o : obstacles)
    {
        const Vec2 a = o.a - o.velocityA * ahead, b = o.b - o.velocityB * ahead;
        const Vec2 ab = b - a;
        const float lengthSq = ab.lengthSq();
        for (Particle &p : points)
        {
            if (p.inverseMass <= 0.0f)
                continue;
            const float s = lengthSq > 1e-12f ? std::clamp((p.at.p - a).dot(ab) / lengthSq, 0.0f, 1.0f) : 0.0f;
            const Vec2 nearest = a + ab * s;
            const Vec2 away = p.at.p - nearest;
            const float reach = p.radius + o.radius, distance = away.length();
            if (distance >= reach)
                continue;
            const Vec2 normal = distance > 1e-6f ? away * (1.0f / distance) : Vec2{1.0f, 0.0f};
            const Vec2 obstacle = o.velocityA * (1.0f - s) + o.velocityB * s;
            const float push = reach - distance;
            shift(p, normal * push);
            // Riding with it: away from it no faster than it moves.
            const Vec2 relative = p.velocity - obstacle;
            const float out = relative.dot(normal);
            if (out > 0.0f)
                p.velocity = p.velocity - normal * out;
            // Friction along it.
            const Vec2 slide = (relative - normal * out) * substepTime; // out: all of it along the normal
            const float slideLength = slide.length();
            if (slideLength > 1e-7f)
                shift(p, slide * (-std::min(1.0f, friction * push / slideLength)));
        }
    }
}

// ---------------------------------------------------------------------------
// bounce — each particle that touched a wall this substep, still in the
// chart it touched it in: its velocity into the wall replaced by its speed
// into it before, reversed and scaled by restitution (none for slow
// touches, which would otherwise jitter against the wall).
// ---------------------------------------------------------------------------
void ParticleWorld::bounce()
{
    static constexpr float SLOW = 2.0f; // units/s
    for (const Touch &t : touches)
    {
        Particle &p = points[t.particle];
        if (p.at.cell != t.cell)
            continue;
        const float now = p.velocity.dot(t.normal);
        const float before = t.speedBefore;
        const float wanted = before < -SLOW ? -restitution * before : std::max(now, 0.0f);
        p.velocity = p.velocity + t.normal * (wanted - now);
    }
}

// ---------------------------------------------------------------------------
// strain — see the header.
// ---------------------------------------------------------------------------
ParticleWorld::Strain ParticleWorld::strain() const
{
    Strain s;
    for (const Constraint &c : constraints)
    {
        if (c.kind == Kind::Distance)
        {
            const float length = towards(points[c.a].at, points[c.b].at).length();
            if (c.rest > 0.0f)
                s.distance = std::max(s.distance, std::fabs(length - c.rest) / c.rest);
        }
        else if (c.kind == Kind::Angle)
        {
            s.angle = std::max(s.angle, std::fabs(c.last - c.rest)); // as last solved
        }
        else if (c.kind == Kind::Pin)
            s.pin = std::max(s.pin, towards(points[c.a].at, c.target).length());
    }
    return s;
}

} // namespace mobius
