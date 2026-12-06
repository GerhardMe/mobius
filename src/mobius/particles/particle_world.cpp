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
// addParticle, addDistance, addAngle, addPin, addEdge, removeConstraint,
// setApart, addSpring — see the header. Rests are measured as the constraints will
// measure them.
// ---------------------------------------------------------------------------
int ParticleWorld::addParticle(SpacePoint at, float radius, float mass, int body, float drag)
{
    pull();
    pointsChanged = true;
    Particle p;
    p.at = at;
    p.inverseMass = mass > 0.0f ? 1.0f / mass : 0.0f;
    p.radius = radius;
    p.drag = drag;
    p.body = body;
    points.push_back(p);
    joined.emplace_back();
    return static_cast<int>(points.size()) - 1;
}

int ParticleWorld::addDistance(int a, int b, float compliance)
{
    pull();
    const float rest = towards(points[a].at, points[b].at).length();
    joined[a].push_back(b);
    joined[b].push_back(a);
    return keep({Kind::Distance, a, b, -1, rest, space.flat ? compliance : std::max(compliance, distanceFloor), {}});
}

int ParticleWorld::addAngle(int i, int j, int k, float compliance, float damping, float limit)
{
    pull();
    const Vec2 u = towards(points[j].at, points[i].at), w = towards(points[j].at, points[k].at);
    const float angle = fastAtan2(cross(u, w), u.dot(w));
    return keep({Kind::Angle, i, j, k, angle, space.flat ? compliance : std::max(compliance, angleFloor), {}, angle,
                 damping, angle, limit});
}

int ParticleWorld::addPin(int a, SpacePoint target, float compliance)
{
    return keep({Kind::Pin, a, -1, -1, 0.0f, compliance, target});
}

int ParticleWorld::addEdge(int a, int b)
{
    pull();
    edges.push_back({a, b});
    return static_cast<int>(edges.size()) - 1;
}

int ParticleWorld::keep(const Constraint &c)
{
    pull();
    islandsStale = constraintsChanged = true;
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
    pull();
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
    dropped.push_back(constraint);
    islandsStale = constraintsChanged = true;
}

// ---------------------------------------------------------------------------
// breakApart, split — see setBreaking and the header. A body's pieces: its
// particles joined by the distances left (union-find); its largest piece
// keeps it.
// ---------------------------------------------------------------------------
void ParticleWorld::breakApart(bool costTaken)
{
    anyBroken.store(false);
    dropped.clear();
    rebodied.clear();
    if (!costTaken)
        pointsChanged = true; // velocities (the breaks' cost) and bodies (split)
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
        const uint32_t mark = c.broken;
        if (!mark)
            continue;
        c.broken = 0;
        if (c.kind == Kind::None || mark == 2)
            continue;
        const int body = points[c.a].body;
        if (std::find(hit.begin(), hit.end(), body) == hit.end())
            hit.push_back(body);
        const Constraint broke = c;
        drop(static_cast<int>(k));
        broken++;
        // The break's cost, from the motion of the particles it held.
        const float cost = costTaken ? 0.0f : breakingOf(body).energy;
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
            rebodied.push_back({i, newBody[r]});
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
    pull();
    pointsChanged = true;
    for (size_t k = 0; k < constraints.size(); k++)
        if (constraints[k].kind != Kind::None && points[constraints[k].a].body == body)
            removeConstraint(static_cast<int>(k));
    for (Spring &s : springs)
        if (s.particle >= 0 && (points[s.particle].body == body || (s.reaction >= 0 && points[s.reaction].body == body)))
            s.particle = -1;
    for (Particle &p : points)
        if (p.body == body)
        {
            p.inverseMass = 0.0f;
            p.velocity = {0.0f, 0.0f};
            p.category = p.mask = 0;
            p.gone = true;
        }
}

void ParticleWorld::setApart(int bodyA, int bodyB, bool keepApart)
{
    const std::pair<int, int> pair = {std::min(bodyA, bodyB), std::max(bodyA, bodyB)};
    const auto found = std::find(apart.begin(), apart.end(), pair);
    constraintsChanged = true; // who meets whom, given to the GPU with them
    if (keepApart && found == apart.end())
        apart.push_back(pair);
    else if (!keepApart && found != apart.end())
        apart.erase(found);
}

int ParticleWorld::addSpring(const Spring &s)
{
    for (size_t k = 0; k < springs.size(); k++)
        if (springs[k].particle < 0)
        {
            springs[k] = s;
            return static_cast<int>(k);
        }
    springs.push_back(s);
    return static_cast<int>(springs.size()) - 1;
}

// ---------------------------------------------------------------------------
// setGpu — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::setGpu(Gpu *to)
{
    if (to == gpu)
        return;
    pull();
    gpu = to;
    looked = false;
    pointsChanged = constraintsChanged = true;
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
    const int steps = static_cast<int>(std::ceil(dt / MAX_STEP));
    const float h = dt / static_cast<float>(steps * substeps);
    if (gpu && gpuCanStep())
    {
        stepOnGpu(h, steps);
        return;
    }
    if (gpu) // stepped here this time: given to it again after
    {
        pull();
        pointsChanged = constraintsChanged = true;
    }
    for (int s = 0; s < steps; s++)
    {
        gatherNearby(h * static_cast<float>(substeps));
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
        // here), as the GPU's Mark measures.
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
// setMotion, setAngles, stopBody, stepAlone — see the header. Where the GPU's world is
// newer the motions are patched there (and into the copy here, which reads
// take its velocities from and its masses are kept in); else changed here
// and given to the GPU, if any, with the rest before its next step.
// stepAlone steps with lateReads off (no copy made), puts the others back,
// then makes the copy, so the copy holds them as they were, not stopped.
// ---------------------------------------------------------------------------
void ParticleWorld::setMotion(const std::vector<Motion> &motions)
{
    if (motions.empty())
        return;
    for (const Motion &m : motions)
    {
        points[m.particle].velocity = m.velocity;
        points[m.particle].inverseMass = m.inverseMass;
    }
    if (onGpu)
        gpu->setMotion(motions);
    else
        pointsChanged = true;
}

void ParticleWorld::setAngles(const std::vector<std::pair<int, float>> &rests)
{
    if (rests.empty())
        return;
    for (const auto &[c, rest] : rests)
        constraints[c].rest = rest;
    if (onGpu)
        gpu->setRests(rests);
    else
        constraintsChanged = true;
}

void ParticleWorld::stopBody(int body)
{
    read();
    std::vector<Motion> stopped;
    for (size_t i = 0; i < points.size(); i++)
        if (points[i].body == body && !points[i].gone)
            stopped.push_back({static_cast<int>(i), {0.0f, 0.0f}, points[i].inverseMass});
    setMotion(stopped);
}

void ParticleWorld::stepAlone(const std::vector<int> &bodies, float dt)
{
    read();
    held.clear();
    letGo.clear();
    for (size_t i = 0; i < points.size(); i++)
        if (std::find(bodies.begin(), bodies.end(), points[i].body) == bodies.end() && points[i].inverseMass > 0.0f)
        {
            held.push_back({static_cast<int>(i), points[i].velocity, 0.0f});
            letGo.push_back({static_cast<int>(i), points[i].velocity, points[i].inverseMass});
        }
    setMotion(held);
    const bool late = lateReads;
    lateReads = false;
    step(dt);
    lateReads = late;
    setMotion(letGo);
    if (late && onGpu)
    {
        gpu->snap();
        looked = false;
    }
}

bool ParticleWorld::gpuCanStep() const
{
    if (!obstacles.empty() || !edges.empty())
        return false;
    for (const Spring &s : springs)
        if (s.particle >= 0 && (s.reaction >= 0 || s.targetVelocity.x != 0.0f || s.targetVelocity.y != 0.0f))
            return false;
    return true;
}

// ---------------------------------------------------------------------------
// stepOnGpu — the steps on the GPU (see Gpu): what the CPU changed given to
// it first, then every substep dispatched there, nothing read back but
// which constraints broke, a frame late (done there in the substep they
// broke in; here only the bookkeeping: removed, their bodies split, given
// back as patches). Its own kinds, particles and bodies are all the
// bookkeeping reads, and the GPU never changes those: no fetching.
// ---------------------------------------------------------------------------
void ParticleWorld::stepOnGpu(float h, int steps)
{
    if (pointsChanged || constraintsChanged)
        gpu->upload(*this, constraintsChanged);
    pointsChanged = constraintsChanged = false;
    dropped.clear(); // (given with the upload)
    rebodied.clear();
    gpu->setSprings(springs);
    for (int s = 0; s < steps; s++)
        gpu->step(h, substeps, friction, restitution);
    onGpu = true;
    looked = false;
    if (!gpu->broken(brokenList))
    {
        pull(); // more than it kept: all of them from their marks
        return;
    }
    if (!brokenList.empty())
    {
        for (int k : brokenList)
            if (constraints[k].kind != Kind::None)
                constraints[k].broken = 1;
        breakApart(true);
        gpu->settle(*this, constraints, dropped, rebodied);
        constraintsChanged = false;
    }
    if (lateReads)
        gpu->snap(); // after the bookkeeping's patches: its bodies in it
}

// ---------------------------------------------------------------------------
// read — see the header.
// ---------------------------------------------------------------------------
void ParticleWorld::read() const
{
    if (!onGpu)
        return;
    if (!lateReads)
    {
        pull();
        return;
    }
    if (looked)
        return;
    ParticleWorld &self = const_cast<ParticleWorld &>(*this);
    const Gpu::Seen seen = gpu->seen(self.points, self.constraints);
    if (seen == Gpu::SEEN_NONE)
    {
        pull();
        return;
    }
    self.looked = seen == Gpu::SEEN_LAST; // (an older one: the last asked for again at the next read)
}

// ---------------------------------------------------------------------------
// pull — see the header. Breaks the GPU marked but the world has not read
// yet are settled from their marks (their cost already taken), everything
// given back before the next step.
// ---------------------------------------------------------------------------
void ParticleWorld::pull() const
{
    if (!onGpu)
        return;
    ParticleWorld &self = const_cast<ParticleWorld &>(*this);
    gpu->download(self.points, self.constraints);
    gpu->forget();
    self.onGpu = false;
    for (const Constraint &c : constraints)
        if (c.broken && c.kind != Kind::None) // (removed ones are marked gone there)
        {
            self.breakApart(true);
            self.pointsChanged = self.constraintsChanged = true;
            break;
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
    margin = std::max(1.0f, std::min(2.0f * fastest * stepTime, MARGIN_RADII * widest));
    nearby.resize(points.size());
    for (size_t i = 0; i < points.size(); i++)
    {
        nearby[i].cell = points[i].at.cell;
        nearby[i].walls.clear();
        if (points[i].inverseMass > 0.0f && (points[i].mask & WALLS))
            space.wallsNear(points[i].at, points[i].radius + margin, nearby[i].walls);
    }
    // Each edge's walls' corners: from each end, as far as the edge's
    // middle (a corner nearer the other end is that end's) and its
    // thickness, and twice the margin (both ends may move).
    edgeCorners.resize(edges.size());
    std::vector<float> edgeLength(edges.size(), 0.0f);
    for (size_t e = 0; e < edges.size(); e++)
    {
        const Particle &a = points[edges[e].a], &b = points[edges[e].b];
        EdgeCorners &near = edgeCorners[e];
        near.corners[0].clear();
        near.corners[1].clear();
        near.cell[0] = a.at.cell;
        near.cell[1] = b.at.cell;
        edgeLength[e] = towards(a.at, b.at).length();
        near.reach = 0.5f * edgeLength[e] + std::max(a.radius, b.radius) + 2.0f * margin;
        if (a.gone || b.gone || a.inverseMass + b.inverseMass <= 0.0f || !(a.mask & WALLS))
            continue;
        cornersNear(a.at, near.reach, near.corners[0]);
        cornersNear(b.at, near.reach, near.corners[1]);
    }
    pairs.clear();
    edgePairs.clear();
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
    // The particles near each edge: those within its reach at some point of
    // it lie in an ellipse round its ends (in 3D, which is never longer
    // than along the space: |P − A| + |P − B| at most its length, a tenth
    // more for the bend of the chart it is measured in, and twice the
    // reach, and four margins as the three move), found among the cubes
    // round the segment between its ends as far as that ellipse's
    // half-width (or every particle, should those be more cubes than
    // particles), in index order.
    for (size_t e = 0; e < edges.size(); e++)
    {
        const Edge &edge = edges[e];
        const Particle &a = points[edge.a], &b = points[edge.b];
        if (a.gone || b.gone)
            continue;
        const float thick = std::max(a.radius, b.radius);
        const float longest = 1.1f * edgeLength[e] + 4.0f * margin;
        const glm::vec3 A = where[edge.a], B = where[edge.b];
        const float chord = glm::length(B - A), sum = longest + 2.0f * (widest + thick);
        const float half = 0.5f * std::sqrt(std::max(0.0f, sum * sum - chord * chord));
        const glm::ivec3 low = glm::ivec3(glm::floor((glm::min(A, B) - half) / cube));
        const glm::ivec3 high = glm::ivec3(glm::floor((glm::max(A, B) + half) / cube));
        const glm::ivec3 span = high - low + 1;
        candidates.clear();
        if (static_cast<double>(span.x) * span.y * span.z > static_cast<double>(n))
            for (size_t k = 0; k < n; k++)
                candidates.push_back(static_cast<uint32_t>(k));
        else
        {
            for (int x = low.x; x <= high.x; x++)
                for (int y = low.y; y <= high.y; y++)
                    for (int z = low.z; z <= high.z; z++)
                    {
                        const glm::ivec3 c(x, y, z);
                        const uint32_t bk = bucket(c);
                        for (uint32_t k = start[bk]; k < start[bk + 1]; k++)
                            if (cubeOf[sorted[k]] == c)
                                candidates.push_back(sorted[k]);
                    }
            std::sort(candidates.begin(), candidates.end());
        }
        for (const uint32_t k : candidates)
        {
            const Particle &p = points[k];
            if (static_cast<int>(k) == edge.a || static_cast<int>(k) == edge.b ||
                p.inverseMass + a.inverseMass + b.inverseMass <= 0.0f || !meetsEdge(static_cast<int>(k), edge))
                continue;
            const float ellipse = longest + 2.0f * (p.radius + thick);
            if (glm::length(where[k] - A) + glm::length(where[k] - B) < ellipse)
                edgePairs.push_back({static_cast<int>(e), static_cast<int>(k)});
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
// meet, meetsEdge — see the header.
// ---------------------------------------------------------------------------
bool ParticleWorld::meet(int i, int j) const
{
    const Particle &a = points[i], &b = points[j];
    if (!(a.mask & b.category) || !(b.mask & a.category))
        return false;
    if (a.body != b.body)
        return apart.empty() ||
               std::find(apart.begin(), apart.end(),
                         std::make_pair(std::min(a.body, b.body), std::max(a.body, b.body))) == apart.end();
    if (a.body >= 0 && a.body < static_cast<int>(selfContacts.size()) && !selfContacts[a.body])
        return false;
    return std::find(joined[i].begin(), joined[i].end(), j) == joined[i].end();
}

bool ParticleWorld::meetsEdge(int k, const Edge &e) const
{
    return points[k].body != points[e.a].body && meet(k, e.a);
}

// ---------------------------------------------------------------------------
// substep — one substep of h seconds (see the header): drag and motion, the
// constraints once each, the contacts (their corrections changing the
// velocities as they go: shift), then the walls' bounce.
// ---------------------------------------------------------------------------
void ParticleWorld::substep(float h, float ahead)
{
    substepTime = h;
    pullSprings(h);
    moveParticles(points, h);
    solveAll(h);
    if (anyBroken.load(std::memory_order_relaxed))
        breakApart();

    touches.clear();
    for (size_t i = 0; i < points.size(); i++)
        if (points[i].inverseMass > 0.0f && (points[i].mask & WALLS))
            collideWalls(static_cast<int>(i));
    collideParticles();
    if (!edges.empty())
        collideEdges();
    if (!obstacles.empty() && space.flat)
        collideObstacles(ahead);
    bounce();
}

// ---------------------------------------------------------------------------
// solveAll — every constraint once: by islands on the threads, each in its
// order, else in order.
// ---------------------------------------------------------------------------
void ParticleWorld::solveAll(float h)
{
    if (pool && pool->threadCount() > 1)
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
        if (p.inverseMass <= 0.0f)
        {
            p.velocity = {0.0f, 0.0f};
            continue;
        }
        p.velocity = p.velocity * std::exp(-p.drag * h);
        p.at = go(p.at, p.velocity * h, &p.velocity);
    }
}

// ---------------------------------------------------------------------------
// solve, findIslands — see the header. Islands: the particles joined by
// constraints (union-find), each constraint filed under its particles'.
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
    }
}

void ParticleWorld::findIslands()
{
    std::vector<int> root(points.size());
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
    }
    std::vector<int> islandOf(points.size(), -1);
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
// opposite, its reaction particle's); then its point moves on by its
// velocity.
// ---------------------------------------------------------------------------
void ParticleWorld::pullSprings(float h)
{
    for (Spring &s : springs)
    {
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
        p.at = go(p.at, v, &p.velocity);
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
    p.at = go(p.at, v, &p.velocity);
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
// A long join (past longJoin) measures through the link it keeps, carried
// over to its particles' new cells when it can be (towards, carryLink), so
// its measure does not jump where the search's shortest way changes as an
// end crosses a cell (which pumped a shape's energy over the hump, 10b).
// The kept measure is checked against the searched way every substep (the
// search's unfold kept between searches): a measure sitting over the
// searched way past KEPT_OVER of the rest is a path gone the long way
// round (a cone point passed between the particles; the throat's making),
// and the measure is searched afresh there and then. A measure under the
// searched way is not: the straight line to the unfolded other end has
// left the link's strip of triangles and cut short across it (at the
// hump's apex, whose chart gap is wide), which reads as the join at rest
// while the true way is longer — the body rides out the crossing
// squashed by that much, smoothly, instead of jumping (left open, 10b).
// ---------------------------------------------------------------------------
void ParticleWorld::solveDistance(Constraint &c, float h)
{
    Particle &a = points[c.a], &b = points[c.b];
    const float wa = a.inverseMass, wb = b.inverseMass, alpha = c.compliance / (h * h);
    if (wa + wb + alpha <= 0.0f)
        return;
    Vec2 turn;
    const bool same = a.at.cell == b.at.cell;
    const bool keep = !space.flat && c.rest > longJoin;
    Vec2 ab = towards(a.at, b.at, turn, c.link[0], keep);
    float length = ab.length();
    if (keep && !same && length > space.between(a.at, b.at).length() + c.rest * KEPT_OVER)
    {
        // The kept measure sitting over the searched way (the search's
        // unfold kept between searches) past KEPT_OVER of the rest: the
        // path the link holds has gone the long way round (a cone point
        // passed between the particles; the throat's making), and the
        // measure is searched afresh there and then. A measure under the
        // searched way is left: the straight line to the unfolded other
        // end has cut short across the link's strip of triangles (the
        // hump's apex, whose chart gap is wide), which reads as the join
        // at rest while the true way is longer — the body rides out the
        // crossing squashed by that much, smoothly, instead of jumping
        // (left open, 10b).
        static std::atomic<int> n{0};
        if (n++ < 30)
            fprintf(stderr, "FIRE drift=%f len=%f searched=%f\n", length - space.between(a.at, b.at).length(), length,
                    space.between(a.at, b.at).length());
        space.link(c.link[0], a.at.cell, b.at.cell);
        ab = towards(a.at, b.at, turn, c.link[0], keep);
        length = ab.length();
    }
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
    Vec2 toI, toK; // the turns from j's chart into i's and k's
    const bool sameI = pi.at.cell == pj.at.cell, sameK = pk.at.cell == pj.at.cell;
    const Vec2 u = towards(pj.at, pi.at, toI, c.link[0]), w = towards(pj.at, pk.at, toK, c.link[1]);
    const float uu = u.lengthSq(), ww = w.lengthSq();
    if (uu < 1e-10f || ww < 1e-10f)
        return;
    // Unwrapped: the angle moves far less than a half turn a substep.
    constexpr float PI = static_cast<float>(M_PI);
    float turn = fastAtan2(cross(u, w), u.dot(w)) - c.last;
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
    const Vec2 gi = perp(u) * (-1.0f / uu), gk = perp(w) * (1.0f / ww), gj = (gi + gk) * -1.0f;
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

// ---------------------------------------------------------------------------
// collideWalls — the particle pushed out of every wall it overlaps (along
// the way from the wall's nearest point to it), its slide along the wall
// (its velocity along it over the substep) cut back by friction (by up to
// friction × how far it was pushed); each touch noted for its bounce.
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
    for (const NearWall &wall : near.walls)
    {
        const Vec2 nearest = Vec2::closestPointOnSegment(p.at.p, wall.a, wall.b);
        Vec2 away = p.at.p - nearest;
        float distance = away.length();
        if (distance >= p.radius)
            continue;
        Vec2 normal;
        if (distance > 1e-6f)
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
        Vec2 turn;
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
// collideEdges — each particle of the step's edge pairs that overlaps its
// edge (both ends seen from the particle: the edge a straight segment in
// its chart; as thick as its ends' radii in step along it), pushed apart
// from the edge's nearest point, as collideParticles pushes two particles
// but with the edge's side shared by its ends by where along it the point
// falls (s from a: a takes 1 − s of it, b s; XPBD's weights: the particle
// w, the ends w (1 − s)², w s²), so a blow near one end turns the body;
// the speed at which they still close taken off likewise (inelastic,
// momentum kept); a particle on the edge itself pushed out to its left.
// Then each edge against the walls' corners.
// ---------------------------------------------------------------------------
void ParticleWorld::collideEdges()
{
    for (const auto &[e, k] : edgePairs)
    {
        Particle &p = points[k], &a = points[edges[e].a], &b = points[edges[e].b];
        Vec2 turnA, turnB;
        const Vec2 A = towards(p.at, a.at, turnA), B = towards(p.at, b.at, turnB);
        const Vec2 ab = B - A;
        const float lengthSq = ab.lengthSq();
        const float s = lengthSq > 1e-12f ? std::clamp(-A.dot(ab) / lengthSq, 0.0f, 1.0f) : 0.0f;
        const Vec2 away = (A + ab * s) * -1.0f; // from the edge's nearest point to p
        const float distance = away.length();
        const float reach = p.radius + a.radius * (1.0f - s) + b.radius * s;
        if (distance >= reach)
            continue;
        const float wp = p.inverseMass, wa = a.inverseMass * (1.0f - s), wb = b.inverseMass * s;
        const float w = wp + wa * (1.0f - s) + wb * s;
        if (w <= 0.0f)
            continue;
        // On the edge itself: out to its left (or, the edge of no length,
        // as from a particle at one point with its end).
        const Vec2 n = distance >= 1e-6f ? away * (1.0f / distance)
                       : lengthSq > 1e-12f ? perp(ab).normalized()
                                           : apartWay(edges[e].a, k);
        const bool sameA = a.at.cell == p.at.cell, sameB = b.at.cell == p.at.cell;
        const Vec2 nA = turnBy(n, turnA, sameA), nB = turnBy(n, turnB, sameB);
        const float push = (reach - distance) / w;
        place(p, n * (wp * push));
        place(a, nA * (-wa * push));
        place(b, nB * (-wb * push));
        // The speed at which they still close (the edge's at that point, its
        // ends' in step, turned into p's chart): taken off.
        const Vec2 edgeVelocity = turnBack(a.velocity, turnA, sameA) * (1.0f - s) + turnBack(b.velocity, turnB, sameB) * s;
        const float closing = edgeVelocity.dot(n) - p.velocity.dot(n);
        if (closing > 0.0f)
        {
            const float impulse = closing / w;
            p.velocity = p.velocity + n * (wp * impulse);
            a.velocity = a.velocity - nA * (wa * impulse);
            b.velocity = b.velocity - nB * (wb * impulse);
        }
    }
    for (size_t e = 0; e < edges.size(); e++)
        if (!edgeCorners[e].corners[0].empty() || !edgeCorners[e].corners[1].empty() ||
            points[edges[e].a].at.cell != edgeCorners[e].cell[0] || points[edges[e].b].at.cell != edgeCorners[e].cell[1])
            collideEdgeCorners(static_cast<int>(e));
}

// ---------------------------------------------------------------------------
// collideEdgeCorners — the edge against the walls' corners found near each
// end (asked again for an end that has crossed into another cell's chart),
// the edge measured from that end (the other end as it sees it): a corner
// inside the edge's thickness pushes it out as a particle's push does, the
// ends sharing it by where along the edge it falls (the walls do not
// move), the speed into the corner there taken off (no bounce, no
// friction: a corner is a point); after a push the edge is measured again,
// so a corner met twice (two walls end there) pushes once.
// ---------------------------------------------------------------------------
void ParticleWorld::collideEdgeCorners(int edge)
{
    EdgeCorners &near = edgeCorners[edge];
    const int ends[2] = {edges[edge].a, edges[edge].b};
    for (int side = 0; side < 2; side++)
    {
        Particle &o = points[ends[side]], &t = points[ends[1 - side]];
        if (o.gone || t.gone || o.inverseMass + t.inverseMass <= 0.0f || !(o.mask & WALLS))
            return;
        if (near.cell[side] != o.at.cell)
        {
            near.cell[side] = o.at.cell;
            near.corners[side].clear();
            cornersNear(o.at, near.reach, near.corners[side]);
        }
        const int cell = o.at.cell;
        Vec2 turn;
        Vec2 D = towards(o.at, t.at, turn); // the edge, from o
        for (const Vec2 corner : near.corners[side])
        {
            const Vec2 c = corner - o.at.p;
            const float lengthSq = D.lengthSq();
            const float s = lengthSq > 1e-12f ? std::clamp(c.dot(D) / lengthSq, 0.0f, 1.0f) : 0.0f;
            const Vec2 away = D * s - c; // from the corner to the edge's nearest point
            const float distance = away.length();
            const float reach = o.radius * (1.0f - s) + t.radius * s;
            if (distance >= reach)
                continue;
            Vec2 n;
            if (distance > 1e-6f)
                n = away * (1.0f / distance);
            else
            {
                // On the edge itself: out the side the edge came from.
                n = perp(D).normalized();
                if (n.dot(o.velocity) < 0.0f)
                    n = n * -1.0f;
            }
            const float wo = o.inverseMass * (1.0f - s), wt = t.inverseMass * s;
            const float w = wo * (1.0f - s) + wt * s;
            if (w <= 0.0f)
                continue;
            const bool same = o.at.cell == t.at.cell;
            const Vec2 nT = turnBy(n, turn, same);
            const float push = (reach - distance) / w;
            const float into = (o.velocity * (1.0f - s) + turnBack(t.velocity, turn, same) * s).dot(n);
            place(o, n * (wo * push));
            place(t, nT * (wt * push));
            if (into < 0.0f)
            {
                const float impulse = -into / w;
                o.velocity = o.velocity + n * (wo * impulse);
                t.velocity = t.velocity + nT * (wt * impulse);
            }
            if (o.at.cell != cell) // pushed into another chart: the rest next substep
                break;
            D = towards(o.at, t.at, turn);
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
    read();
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
