#include "mobius/gpu/gpu_physics.hpp"
#ifndef MOBIUS_NO_GL
#include "mobius/gpu/gl_device.hpp"
#endif
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <string>

namespace mobius
{
namespace
{
// The flags buffer (uints): broke, lostLinks, lostWalls, lostNeighbours,
// fastestBits, lostTouches; then the frame's breaks (MOST_BREAKS).
constexpr int FLAG_COUNT = 6, FASTEST = 4;
constexpr size_t FLAGS_BYTES = (FLAG_COUNT + GpuPhysics::MOST_BREAKS) * 4;

// The per-particle records' sizes, as the shaders declare them.
constexpr size_t NEAR_BYTES = (2 + 4 * GpuPhysics::MOST_WALLS) * 4;
constexpr size_t TOUCH_BYTES = (1 + 4 * GpuPhysics::MOST_TOUCHES) * 4;
constexpr size_t NEIGHBOUR_BYTES = (1 + 8 * GpuPhysics::MOST_NEIGHBOURS) * 4; // count; j and a link (7) each
static_assert(sizeof(SurfaceWalls::Wall) == 20 && std::is_trivially_copyable_v<SurfaceWalls::Wall>,
              "a wall: 5 numbers, as the shaders read it");
} // namespace

// ---------------------------------------------------------------------------
// init — see the header.
// ---------------------------------------------------------------------------
bool GpuPhysics::init(const SurfaceParticleSpace &space)
{
#ifndef MOBIUS_NO_GL
    auto gl = std::make_unique<GlDevice>();
    if (!gl->init())
        return false;
    glDevice = gl.get();
    return start(std::move(gl), space);
#else
    (void)space;
    return false; // (built without OpenGL: the web's)
#endif
}

// ---------------------------------------------------------------------------
// start — the device taken, the mesh and walls given, the flags, the kept
// unfoldings (every slot empty: from -1, not ready), the requests (none)
// and the long searches' stretches (queue, seen set, stamp: STRETCH in the
// shader, one for each of the search pass's threads, zeroed: no stamp)
// cleared.
// ---------------------------------------------------------------------------
bool GpuPhysics::start(std::unique_ptr<GpuDevice> taken, const SurfaceParticleSpace &space)
{
    device = std::move(taken);
    device->profileMs = profileMs;
    device->profileCount = profileCount;
    const std::vector<MeshCell> &mesh = space.mesh();
    fill(CELLS, mesh.data(), mesh.size() * sizeof(MeshCell));
    this->space = &space;
    giveWalls();
    const std::vector<unsigned> zero(FLAGS_BYTES / 4, 0);
    fill(FLAGS, zero.data(), FLAGS_BYTES);
    std::vector<int32_t> empty(static_cast<size_t>(KEPT) * 7, 0);
    for (size_t k = 0; k < empty.size(); k += 7)
        empty[k] = -1;
    fill(UNFOLDS, empty.data(), empty.size() * sizeof(int32_t));
    const std::vector<int32_t> requests(1 + 2 * static_cast<size_t>(MOST_REQUESTS) + 1, 0);
    fill(REQUESTS, requests.data(), requests.size() * sizeof(int32_t));
    const std::vector<int32_t> stretches(static_cast<size_t>(MOST_REQUESTS) * (6 * UNFOLD_MOST + 1), 0);
    fill(SCRATCH, stretches.data(), stretches.size() * sizeof(int32_t));
    return true;
}

// The surface's walls given (again), as filed by triangle.
void GpuPhysics::giveWalls()
{
    const SurfaceWalls &walls = space->wallList();
    std::vector<int> start = walls.start;
    if (start.empty())
        start.assign(space->mesh().size() + 1, 0);
    fill(WALL_LIST, walls.walls.data(), walls.walls.size() * sizeof(SurfaceWalls::Wall));
    fill(WALL_START, start.data(), start.size() * sizeof(int));
    wallsVersion = walls.version;
}

// ---------------------------------------------------------------------------
// fill, reserve — see the header.
// ---------------------------------------------------------------------------
void GpuPhysics::fill(GpuBuffer b, const void *data, size_t bytes) { device->fill(b, data, bytes); }

void GpuPhysics::reserve(GpuBuffer b, size_t bytes) { device->reserve(b, bytes); }

// ---------------------------------------------------------------------------
// upload — see the header. The particles; their per-particle records and
// the grid grown with them; with the constraints (or new particles) the
// rest (arrange).
// ---------------------------------------------------------------------------
void GpuPhysics::upload(const ParticleWorld &world, bool constraints)
{
    const std::vector<ParticleWorld::Particle> &points = world.particles();
    const bool grown = points.size() != particleCount;
    particleCount = points.size();
    fill(PARTICLES, points.data(), points.size() * sizeof(ParticleWorld::Particle));
    widest = 0.0f;
    longJoin = world.longJoin;
    for (const ParticleWorld::Particle &p : points)
        widest = std::max(widest, p.radius);
    if (grown)
    {
        buckets = 1024;
        while (buckets < 2 * particleCount)
            buckets *= 2;
        reserve(NEAR, particleCount * NEAR_BYTES);
        reserve(NEIGHBOURS, particleCount * NEIGHBOUR_BYTES);
        reserve(DELTAS, particleCount * 16);
        reserve(GRID, (3 * buckets + 1 + particleCount) * sizeof(int));
        // No touches yet (the bounce reads them).
        const std::vector<int> none(particleCount * TOUCH_BYTES / 4, 0);
        fill(TOUCHES, none.data(), none.size() * sizeof(int));
    }
    if (constraints || grown)
        arrange(world, world.constraintList(), true);
}

// ---------------------------------------------------------------------------
// arrange — the constraints and what goes with them: the bodies' breaking;
// who meets whom (per body its self contact, per particle the particles a
// distance joins it to, the bodies kept apart); the islands (union-find on
// the constraints), the colours (greedy in index order: each takes the
// first none of its particles has yet, a bit per colour per particle, 128
// at most; a triangle lattice's inner particle is in 6 distances and 18
// angles), and the batches: islands packed, in order, a workgroup's worth
// (BATCH constraints; a bigger island alone), each batch's constraints
// colour by colour.
// ---------------------------------------------------------------------------
void GpuPhysics::arrange(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &list, bool give)
{
    using Kind = ParticleWorld::Kind;
    constraintCount = list.size();
    if (give)
        fill(CONSTRAINTS, list.data(), list.size() * sizeof(ParticleWorld::Constraint));
    std::vector<int> meet;
    meetJoined = 0;
    meetList = meetJoined + static_cast<int>(particleCount) + 1;
    // Per particle the particles a distance joins it to, each with that
    // distance (world.joinedTo's, from the constraints).
    std::vector<std::vector<std::pair<int, int>>> joinedBy(particleCount);
    for (size_t k = 0; k < list.size(); k++)
        if (list[k].kind == Kind::Distance)
        {
            joinedBy[list[k].a].push_back({list[k].b, static_cast<int>(k)});
            joinedBy[list[k].b].push_back({list[k].a, static_cast<int>(k)});
        }
    std::vector<int> joinedList;
    for (size_t i = 0; i < particleCount; i++)
    {
        meet.push_back(static_cast<int>(joinedList.size() / 2));
        for (const auto &[to, k] : joinedBy[i])
        {
            joinedList.push_back(to);
            joinedList.push_back(k);
        }
    }
    meet.push_back(static_cast<int>(joinedList.size() / 2));
    meet.insert(meet.end(), joinedList.begin(), joinedList.end());
    meetApart = static_cast<int>(meet.size());
    apartCount = static_cast<int>(world.apartBodies().size());
    for (const auto &[a, b] : world.apartBodies())
    {
        meet.push_back(a);
        meet.push_back(b);
    }
    // The bodies' self contacts after, with room for as many bodies again
    // (pieces broken off: giveBodies).
    meetGiven = meet;
    meetSelf = static_cast<int>(meet.size());
    reserve(MEET, (meet.size() + 2 * static_cast<size_t>(world.bodyCount()) + 1024) * sizeof(int));
    fill(MEET, meet.data(), meet.size() * sizeof(int));
    giveBodies(world, list);

    std::vector<int> root(particleCount);
    for (size_t i = 0; i < particleCount; i++)
        root[i] = static_cast<int>(i);
    auto find = [&](int i)
    {
        while (root[i] != i)
            i = root[i] = root[root[i]];
        return i;
    };
    std::vector<std::array<uint64_t, 2>> used(particleCount, {0, 0});
    std::vector<int> colourOf(list.size(), -1);
    colourCount = 0;
    for (size_t k = 0; k < list.size(); k++)
    {
        const ParticleWorld::Constraint &c = list[k];
        if (c.kind == Kind::None)
            continue;
        const int held[3] = {c.a, c.kind == Kind::Pin ? -1 : c.b, c.kind == Kind::Angle ? c.c : -1};
        std::array<uint64_t, 2> taken = {0, 0};
        for (int p : held)
            if (p >= 0)
            {
                taken[0] |= used[p][0];
                taken[1] |= used[p][1];
            }
        int colour = 0;
        while (colour < 128 && (taken[colour / 64] >> (colour % 64) & 1u))
            colour++;
        if (colour == 128)
        {
            fprintf(stderr, "GPU: a constraint needs more than 128 colours; solved with the last\n");
            colour = 127;
        }
        for (int p : held)
            if (p >= 0)
                used[p][colour / 64] |= uint64_t(1) << (colour % 64);
        colourOf[k] = colour;
        colourCount = std::max(colourCount, colour + 1);
    }
    // A constraint's particles (-1: none).
    auto touchedBy = [&](int k)
    {
        const ParticleWorld::Constraint &c = list[k];
        return std::array<int, 3>{c.a, c.kind == Kind::Pin ? -1 : c.b, c.kind == Kind::Angle ? c.c : -1};
    };
    // Groups of constraints joined through their particles (the islands of
    // those constraints alone), in the order their first constraint comes,
    // and each one's particles in index order.
    std::vector<int> groupOf(particleCount, -1), seen(particleCount, -1);
    auto groups = [&](const std::vector<int> &constraints, std::vector<std::vector<int>> &held)
    {
        for (int k : constraints)
            for (int p : touchedBy(k))
                if (p >= 0)
                    root[p] = p;
        for (int k : constraints)
            for (int p : touchedBy(k))
                if (p >= 0)
                    root[find(p)] = find(list[k].a);
        std::vector<std::vector<int>> out;
        held.clear();
        for (int k : constraints)
        {
            const int r = find(list[k].a);
            if (groupOf[r] < 0)
            {
                groupOf[r] = static_cast<int>(out.size());
                out.emplace_back();
                held.emplace_back();
            }
            const int n = groupOf[r];
            out[n].push_back(k);
            for (int p : touchedBy(k))
                if (p >= 0 && seen[p] != n)
                {
                    seen[p] = n;
                    held[n].push_back(p);
                }
        }
        for (int k : constraints)
        {
            groupOf[find(list[k].a)] = -1;
            for (int p : touchedBy(k))
                if (p >= 0)
                    seen[p] = -1;
        }
        for (std::vector<int> &h : held)
            std::sort(h.begin(), h.end());
        return out;
    };
    // A group of more than MOST_SHARED particles cut into pieces of at most
    // that many: the particles in the order a walk through the constraints
    // reaches them (breadth first, from the far end of a first walk), cut
    // into even runs, so a lattice comes in bands across it. Returns each
    // particle's piece (in pieceOf).
    std::vector<int> pieceOf(particleCount, -1), localOf(particleCount, -1);
    auto cut = [&](const std::vector<int> &constraints, const std::vector<int> &particles)
    {
        const int n = static_cast<int>(particles.size());
        for (int t = 0; t < n; t++)
            localOf[particles[t]] = t;
        std::vector<int> start(n + 1, 0), next;
        for (int k : constraints)
            for (int p : touchedBy(k))
                if (p >= 0)
                    start[localOf[p] + 1] += 2;
        for (int t = 0; t < n; t++)
            start[t + 1] += start[t];
        next.resize(start[n]);
        std::vector<int> fill(start.begin(), start.end() - 1);
        for (int k : constraints)
        {
            const std::array<int, 3> t = touchedBy(k);
            for (int i = 0; i < 3; i++)
                if (t[i] >= 0)
                    for (int j = 0; j < 3; j++)
                        if (j != i && t[j] >= 0 && fill[localOf[t[i]]] < start[localOf[t[i]] + 1])
                            next[fill[localOf[t[i]]]++] = localOf[t[j]];
        }
        std::vector<int> walk, reached(n, 0);
        auto breadth = [&](int from, int mark)
        {
            walk.clear();
            walk.push_back(from);
            reached[from] = mark;
            for (size_t w = 0; w < walk.size(); w++)
                for (int e = start[walk[w]]; e < fill[walk[w]]; e++)
                    if (reached[next[e]] != mark)
                    {
                        reached[next[e]] = mark;
                        walk.push_back(next[e]);
                    }
        };
        breadth(0, 1);
        breadth(walk.back(), 2);
        for (int t = 0; t < n; t++) // (none: the group is joined throughout)
            if (reached[t] != 2)
                walk.push_back(t);
        const int pieces = (n + MOST_SHARED - 1) / MOST_SHARED, size = (n + pieces - 1) / pieces;
        for (int w = 0; w < n; w++)
            pieceOf[particles[walk[w]]] = w / size;
        return pieces;
    };
    // The batches by phase, a dispatch each (each phase's results the next
    // one's start): islands packed, in order, a workgroup's worth (BATCH
    // constraints, MOST_SHARED particles); a bigger island cut (cut), each
    // piece's constraints within it a batch, and the constraints across
    // pieces left to the next phase, grouped and packed (or cut) again. A
    // 71 × 71 lattice: 10 pieces, then the bands across the cuts, ~3 rows
    // each. What is left after MOST_PHASES (never, so far): a batch of each
    // group, its particles where they are (JOINS_BIG).
    struct Batch
    {
        std::vector<int> constraints, particles;
    };
    std::vector<Batch> batches;
    phases.clear();
    std::vector<int> left;
    for (size_t k = 0; k < list.size(); k++)
        if (colourOf[k] >= 0)
            left.push_back(static_cast<int>(k));
    std::vector<std::vector<int>> held;
    while (!left.empty() && static_cast<int>(phases.size()) < MOST_PHASES)
    {
        const int first = static_cast<int>(batches.size());
        const std::vector<std::vector<int>> islands = groups(left, held);
        left.clear();
        std::vector<Batch> pieces;
        bool packing = false;
        for (size_t n = 0; n < islands.size(); n++)
        {
            if (held[n].size() > static_cast<size_t>(MOST_SHARED))
            {
                const size_t from = pieces.size();
                pieces.resize(from + cut(islands[n], held[n]));
                for (int k : islands[n])
                {
                    const std::array<int, 3> t = touchedBy(k);
                    const int piece = pieceOf[t[0]];
                    if ((t[1] < 0 || pieceOf[t[1]] == piece) && (t[2] < 0 || pieceOf[t[2]] == piece))
                        pieces[from + piece].constraints.push_back(k);
                    else
                        left.push_back(k);
                }
                for (int p : held[n])
                    pieces[from + pieceOf[p]].particles.push_back(p);
                continue;
            }
            if (!packing || batches.back().constraints.size() + islands[n].size() > static_cast<size_t>(BATCH) ||
                batches.back().particles.size() + held[n].size() > static_cast<size_t>(MOST_SHARED))
                batches.emplace_back();
            packing = true;
            batches.back().constraints.insert(batches.back().constraints.end(), islands[n].begin(), islands[n].end());
            batches.back().particles.insert(batches.back().particles.end(), held[n].begin(), held[n].end());
        }
        for (Batch &piece : pieces)
            if (!piece.constraints.empty())
                batches.push_back(std::move(piece));
        std::sort(left.begin(), left.end());
        phases.push_back({first, static_cast<int>(batches.size()) - first});
    }
    sharedBatches = static_cast<int>(batches.size());
    if (!left.empty())
    {
        const std::vector<std::vector<int>> islands = groups(left, held);
        for (size_t n = 0; n < islands.size(); n++)
            batches.push_back({islands[n], held[n]});
    }
    batchCount = static_cast<int>(batches.size());
    // The order buffer (see the header): constraints, slots, ranges, particles.
    std::vector<int> order, slots, ranges, particlesHeld, table;
    std::vector<int> slotOf(particleCount, -1);
    for (size_t b = 0; b < batches.size(); b++)
    {
        const bool isShared = static_cast<int>(b) < sharedBatches;
        for (size_t t = 0; t < batches[b].particles.size(); t++)
            slotOf[batches[b].particles[t]] = isShared ? static_cast<int>(t) : batches[b].particles[t];
        ranges.push_back(static_cast<int>(particlesHeld.size()));
        ranges.push_back(static_cast<int>(batches[b].particles.size()));
        particlesHeld.insert(particlesHeld.end(), batches[b].particles.begin(), batches[b].particles.end());
        for (int colour = 0; colour < colourCount; colour++)
        {
            const int start = static_cast<int>(order.size());
            for (int k : batches[b].constraints)
                if (colourOf[k] == colour)
                {
                    const ParticleWorld::Constraint &c = list[k];
                    order.push_back(k);
                    slots.push_back(slotOf[c.a]);
                    slots.push_back(c.kind == Kind::Pin ? -1 : slotOf[c.b]);
                    slots.push_back(c.kind == Kind::Angle ? slotOf[c.c] : -1);
                }
            table.push_back(start);
            table.push_back(static_cast<int>(order.size()) - start);
        }
    }
    slotsAt = static_cast<int>(order.size());
    order.insert(order.end(), slots.begin(), slots.end());
    rangesAt = static_cast<int>(order.size());
    order.insert(order.end(), ranges.begin(), ranges.end());
    listAt = static_cast<int>(order.size());
    order.insert(order.end(), particlesHeld.begin(), particlesHeld.end());
    // Each distance's resting angles (the CPU's rule in breakApart: an
    // angle at one of its particles with an arm to the other): per
    // constraint where its list starts in the order buffer (and one more,
    // for the last one's end), then the lists.
    restsAt = static_cast<int>(order.size());
    {
        auto key = [](int p, int q) { return uint64_t(uint32_t(std::min(p, q))) << 32 | uint32_t(std::max(p, q)); };
        std::vector<std::pair<uint64_t, int>> arms; // (j and an arm's end, the angle)
        for (size_t k = 0; k < list.size(); k++)
            if (list[k].kind == Kind::Angle)
            {
                arms.push_back({key(list[k].b, list[k].a), static_cast<int>(k)});
                arms.push_back({key(list[k].b, list[k].c), static_cast<int>(k)});
            }
        std::sort(arms.begin(), arms.end());
        const int listStart = restsAt + static_cast<int>(list.size()) + 1;
        std::vector<int> rests;
        for (size_t k = 0; k < list.size(); k++)
        {
            order.push_back(listStart + static_cast<int>(rests.size()));
            if (list[k].kind != Kind::Distance)
                continue;
            const uint64_t arm = key(list[k].a, list[k].b);
            for (auto it = std::lower_bound(arms.begin(), arms.end(), std::make_pair(arm, -1));
                 it != arms.end() && it->first == arm; ++it)
            {
                const ParticleWorld::Constraint &d = list[it->second];
                if (d.b == list[k].a || d.b == list[k].b) // at one of its particles
                    rests.push_back(it->second);
            }
        }
        order.push_back(listStart + static_cast<int>(rests.size()));
        order.insert(order.end(), rests.begin(), rests.end());
    }
    fill(ORDER, order.data(), order.size() * sizeof(int));
    fill(BATCHES, table.data(), table.size() * sizeof(int));
    // The distances, for drawing (BodyDrawer).
    std::vector<int> drawn;
    for (size_t k = 0; k < list.size(); k++)
        if (list[k].kind == Kind::Distance)
            drawn.push_back(static_cast<int>(k));
    distanceCount = static_cast<int>(drawn.size());
    fill(DRAWN_JOINS, drawn.data(), drawn.size() * sizeof(int));
}

// ---------------------------------------------------------------------------
// uniforms, dispatch, step — see the header. Each dispatch waits for the
// one before; nothing is waited for here.
// ---------------------------------------------------------------------------
GpuUniforms GpuPhysics::uniforms(float h, float stepTime, float friction, float restitution) const
{
    GpuUniforms u;
    u.h = h;
    u.stepTime = stepTime;
    u.friction = friction;
    u.restitution = restitution;
    u.widest = widest;
    u.longJoin = longJoin;
    u.count = static_cast<int>(particleCount);
    u.buckets = static_cast<int>(buckets);
    u.colourCount = colourCount;
    u.bodyCount = bodyCount;
    u.meetJoined = meetJoined;
    u.meetList = meetList;
    u.meetApart = meetApart;
    u.apartCount = apartCount;
    u.slotsAt = slotsAt;
    u.rangesAt = rangesAt;
    u.listAt = listAt;
    u.restsAt = restsAt;
    u.constraintCount = static_cast<int>(constraintCount);
    u.springCount = springCount;
    u.meetSelf = meetSelf;
    return u;
}

void GpuPhysics::dispatch(Program p, size_t threads, size_t perGroup, const GpuUniforms &u)
{
    if (threads > 0)
        device->dispatch(p, (threads + perGroup - 1) / perGroup, u);
}

const char *GpuPhysics::programName(int program)
{
    static const char *names[PROGRAMS] = {"motion",  "joins",   "joins (big)", "mark", "mark2", "walls", "contacts",
                                          "settle",  "prepare", "count",       "scan", "filing", "gather",
                                          "search",  "patch",   "springs",     "lasts", "walls' gather", "draw"};
    return program >= 0 && program < PROGRAMS ? names[program] : "?";
}

void GpuPhysics::step(float h, int substeps, float friction, float restitution)
{
    if (particleCount == 0)
        return;
    if (space->wallList().version != wallsVersion)
        giveWalls();
    GpuUniforms u = uniforms(h, h * static_cast<float>(substeps), friction, restitution);
    // The fastest speed starts at none.
    const unsigned none = 0;
    device->write(FLAGS, FASTEST * 4, &none, 4);
    // The bodies' mark sums and counts at none: Mark's mean is this
    // step's, as markStacked's is.
    if (!noMarks.empty())
        device->write(BODY_STACKED, static_cast<size_t>(bodyCount) * 4, noMarks.data(), noMarks.size() * 4);
    device->profile = profile;
    // Only the step's run timed (gpuMs a step's time): WebGPU times one run
    // at a time, the first begun once the last time is read, which was the
    // snapshot's (a single small dispatch) every frame on the web.
    device->timing = true;
    device->begin();
    const size_t n = particleCount;
    dispatch(PREPARE, n, 128, u);
    dispatch(COUNT, n, 128, u);
    dispatch(SCAN, 1, 1, u);
    dispatch(FILING, n, 128, u);
    dispatch(GATHER, n, 128, u);
    dispatch(GATHER_WALLS, n, 128, u);
    // Each body's mark scratch (Mark): its joins summed, then Mark2 takes
    // the mean and marks. A body whose joins read far from their rests on
    // average is not judged for breaking this step: what a body stacked
    // at one point opens out through is not the body's shape, and was
    // broken by it.
    dispatch(MARK, constraintCount, 128, u);
    dispatch(MARK2, constraintCount, 128, u);
    for (int i = 0; i < substeps; i++)
    {
        if (i == 0 || springCount > 0)
        {
            dispatch(SPRINGS, static_cast<size_t>(springCount), 64, u);
            dispatch(MOVE, n, 128, u);
        }
        for (const std::array<int, 2> &phase : phases)
        {
            u.firstBatch = phase[0];
            dispatch(JOINS, static_cast<size_t>(phase[1]), 1, u);
        }
        u.firstBatch = sharedBatches;
        dispatch(JOINS_BIG, static_cast<size_t>(batchCount - sharedBatches), 1, u);
        u.firstBatch = 0;
        dispatch(WALLS, n, 128, u);
        dispatch(CONTACTS, n, 128, u);
        u.moveAfter = i + 1 < substeps && springCount == 0;
        dispatch(SETTLE, n, 128, u);
        u.moveAfter = 0;
    }
    // The pairs asked for in the step searched once, after it (each pass
    // waits for its longest search: every substep, it was a fifth of 115
    // lattices' frame); meanwhile they are measured by their 3D offset.
    dispatch(SEARCH, MOST_REQUESTS, 64, u);
    device->end();
    device->timing = false;
    steps++;
}

// ---------------------------------------------------------------------------
// broken, settle, forget, download — see the header. settle arranges
// nothing again: a removed constraint stays in its batch, marked gone
// (GONE: skipped as a broken one is, and its pair, joined by it, meet),
// the colours still hold with constraints taken out, and a body split
// still solves in its batch; only the patches and the bodies' breaking and
// self contact (new bodies) are given. (Arranging again, every frame with
// a break, was most of the CPU's time on 431 lattices: recolouring 100,000
// constraints.) broken reads what the
// last call copied out (the GPU has long finished that frame: no wait),
// then copies this frame's out behind a fence and starts its list again;
// the timers likewise, those done. download waits for the GPU.
// ---------------------------------------------------------------------------
bool GpuPhysics::broken(std::vector<int> &list)
{
    list.clear();
    bool whole = true;
    if (flagsAsked && !waitForBreaks && !device->ready(0))
    {
        device->collectTimes(gpuMs, timed);
        return true; // not back yet: read next frame
    }
    if (flagsAsked)
    {
        unsigned flags[FLAG_COUNT];
        device->read(0, 0, flags, sizeof flags);
        lostLinks = flags[1];
        lostWalls = flags[2];
        lostNeighbours = flags[3];
        lostTouches = flags[5];
        whole = flags[0] <= static_cast<unsigned>(MOST_BREAKS);
        if (flags[0] > 0 && whole)
        {
            std::vector<unsigned> read(flags[0]);
            device->read(0, FLAG_COUNT * 4, read.data(), read.size() * 4);
            list.assign(read.begin(), read.end());
        }
    }
    device->copy(0, {{FLAGS, FLAGS_BYTES}});
    flagsAsked = true;
    const unsigned none = 0;
    device->write(FLAGS, 0, &none, 4);
    device->collectTimes(gpuMs, timed);
    return whole;
}

void GpuPhysics::settle(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &constraints,
                        const std::vector<int> &dropped, const std::vector<std::pair<int, int>> &bodies)
{
    using Constraint = ParticleWorld::Constraint;
    using Particle = ParticleWorld::Particle;
    constexpr uint32_t CONSTRAINT = 0x80000000u, CONSTRAINT_WORDS = sizeof(Constraint) / 4,
                       PARTICLE_WORDS = sizeof(Particle) / 4;
    std::vector<uint32_t> patches;
    for (int k : dropped)
    {
        patches.push_back(CONSTRAINT | (k * CONSTRAINT_WORDS + offsetof(Constraint, kind) / 4));
        patches.push_back(static_cast<uint32_t>(ParticleWorld::Kind::None));
        patches.push_back(CONSTRAINT | (k * CONSTRAINT_WORDS + offsetof(Constraint, broken) / 4));
        patches.push_back(GONE);
    }
    for (const auto &[particle, body] : bodies)
    {
        patches.push_back(particle * PARTICLE_WORDS + offsetof(Particle, body) / 4);
        patches.push_back(static_cast<uint32_t>(body));
    }
    if (!patches.empty())
    {
        fill(PATCHES, patches.data(), patches.size() * 4);
        GpuUniforms u = uniforms(0.0f, 0.0f, 0.0f, 0.0f);
        u.patchCount = static_cast<int>(patches.size() / 2);
        device->begin();
        dispatch(PATCH, patches.size() / 2, 64, u);
        device->end();
    }
    giveBodies(world, constraints);
}

// Each body's breaking and self contact (bodies split off since added): the
// self contacts at the meet list's end (meetSelf; the room arrange left
// there taken, else the list given again whole: a shader may have no more
// than 16 storage buffers on NVIDIA's, and the contacts' have). Then each
// body's mark scratch (Mark): its ordinary rest, from the constraints as
// kept here and the particles as kept (nothing fetched: this runs after a
// break, in the frame), its sum, count and mark at none. (A body marked
// is so marked again at the next step's Mark, before anything is solved,
// while it still reads far: only one easing out, between a tenth and a
// fifth, loses its hysteresis for a step.)
void GpuPhysics::giveBodies(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &constraints)
{
    const std::vector<ParticleWorld::Breaking> &breaking = world.breakings();
    fill(BODIES, breaking.data(), breaking.size() * sizeof(ParticleWorld::Breaking));
    bodyCount = world.bodyCount();
    std::vector<int> self(std::max(bodyCount, 1), 1);
    for (int b = 0; b < bodyCount; b++)
        self[b] = world.selfContact(b) ? 1 : 0;
    const size_t end = (static_cast<size_t>(meetSelf) + self.size()) * sizeof(int);
    if (end > device->capacity(MEET))
    {
        std::vector<int> whole = meetGiven;
        whole.insert(whole.end(), self.begin(), self.end());
        fill(MEET, whole.data(), whole.size() * sizeof(int));
    }
    else
        device->write(MEET, static_cast<size_t>(meetSelf) * sizeof(int), self.data(), self.size() * sizeof(int));
    // Each body's ordinary rest (the mean of its distances' sane rests, as
    // markStacked takes it), then its mark scratch at none.
    const std::vector<ParticleWorld::Particle> &points = world.particlesKept();
    std::vector<double> sum(std::max(bodyCount, 1), 0.0);
    std::vector<int> weight(std::max(bodyCount, 1), 0);
    for (const ParticleWorld::Constraint &c : constraints)
    {
        if (c.kind != ParticleWorld::Kind::Distance || c.broken != 0u)
            continue;
        const int body = std::max(0, points[c.a].body);
        if (body < bodyCount && c.rest >= 0.25f * (points[c.a].radius + points[c.b].radius))
        {
            sum[body] += c.rest;
            weight[body]++;
        }
    }
    std::vector<uint32_t> scratch(4 * static_cast<size_t>(std::max(bodyCount, 1)), 0);
    for (int b = 0; b < bodyCount; b++)
    {
        const float typical = weight[b] > 0 ? static_cast<float>(sum[b] / weight[b]) : 0.0f;
        std::memcpy(&scratch[b], &typical, 4);
    }
    reserve(BODY_STACKED, scratch.size() * 4);
    fill(BODY_STACKED, scratch.data(), scratch.size() * 4);
    noMarks.assign(2 * static_cast<size_t>(std::max(bodyCount, 1)), 0);
}

void GpuPhysics::forget()
{
    device->drop(0);
    flagsAsked = false;
    made = 0; // the snapshots older than what was fetched
    snapAsked[0] = snapAsked[1] = owed = false;
    const unsigned none = 0;
    device->write(FLAGS, 0, &none, 4);
}

// ---------------------------------------------------------------------------
// drawBodies — see BodyDrawer: the four passes of DRAW_MAIN, the camera
// and the look as uniforms, each body's three colours packed as GLSL unpacks
// them (red in the lowest byte, as Rgba lies in memory).
// ---------------------------------------------------------------------------
bool GpuPhysics::drawBodies(const Look &look, unsigned &buffer, int &vertices)
{
    buffer = 0;
    if (particleCount == 0)
    {
        vertices = 0;
        return true;
    }
    std::vector<uint32_t> colours;
    auto packed = [](Rgba c) { return uint32_t(c.r) | uint32_t(c.g) << 8 | uint32_t(c.b) << 16 | uint32_t(c.a) << 24; };
    for (size_t b = 0; b < look.lineColour.size(); b++)
    {
        colours.push_back(packed(look.lineColour[b]));
        colours.push_back(packed(look.nodeColour[b]));
        colours.push_back(b < look.outlineColour.size() ? packed(look.outlineColour[b]) : 0u);
    }
    if (colours.empty())
        colours.assign(3, 0u);
    fill(BODY_COLOURS, colours.data(), colours.size() * 4);
    reserve(NODE_SHARES, particleCount * 8); // the shares, then the solid's flags
    // FILLED: the selected bodies' triangles, then the skins (SkinSheet:
    // its corners, its triangles, its shapes, its chains), as words.
    const int filledCount = static_cast<int>(look.filled.size() / 3);
    const size_t skinned = look.skins ? look.skins->shapes.size() : 0;
    std::vector<int32_t> filledWords(look.filled.begin(), look.filled.begin() + 3 * filledCount);
    std::vector<int32_t> skinWords;
    if (skinned > 0)
    {
        const SkinSheet &sheet = *look.skins;
        const int32_t *corners = reinterpret_cast<const int32_t *>(sheet.corners.data());
        const int32_t *triangles = reinterpret_cast<const int32_t *>(sheet.triangles.data());
        skinWords.insert(skinWords.end(), corners, corners + 6 * sheet.corners.size());
        skinWords.insert(skinWords.end(), triangles, triangles + 6 * sheet.triangles.size());
        skinWords.insert(skinWords.end(), sheet.shapes.begin(), sheet.shapes.end());
        skinWords.insert(skinWords.end(), sheet.chains.begin(), sheet.chains.end());
    }
    if (filledWords.empty() && skinWords.empty())
        filledWords.push_back(-1);
    // The buffer must hold the filled words then the skin words: grow
    // it to fit before the parts are written. Growing loses what it held,
    // so the skin is sent again then.
    const size_t bytes = (filledWords.size() + skinWords.size()) * sizeof(int32_t);
    if (bytes > filledCapacity)
    {
        reserve(FILLED, bytes);
        filledCapacity = bytes;
        sentSkin.clear();
    }
    // The filled part (the selected bodies' triangles) from the start.
    fill(FILLED, filledWords.data(), filledWords.size() * sizeof(int32_t));
    // The skin part: its words sit after the filled ones, sent only
    // when they change (the words, or the offset: the selected
    // bodies' count moves it).
    if (!skinWords.empty() &&
        (sentSkinBase != static_cast<int>(filledWords.size()) || skinWords != sentSkin))
    {
        device->write(FILLED, filledWords.size() * sizeof(int32_t), skinWords.data(),
                       skinWords.size() * sizeof(int32_t));
        sentSkin = std::move(skinWords);
        sentSkinBase = static_cast<int>(filledWords.size());
    }
    const size_t count = 12 * static_cast<size_t>(distanceCount) + 3 * static_cast<size_t>(filledCount) +
                         3 * static_cast<size_t>(2 * look.dotCorners + look.coreCorners) * particleCount +
                         static_cast<size_t>(solidVertices(look, particleCount));
    reserve(BODY_VERTICES, count * 16);
    const size_t threads[GpuDevice::DRAW_PASSES] = {
        particleCount, constraintCount, look.skins ? look.skins->triangles.size() : 0,
        static_cast<size_t>(distanceCount) + particleCount + static_cast<size_t>(filledCount) + skinned +
            (look.skins ? particleCount : 0)};
    if (!device->draw(look, uniforms(0.0f, 0.0f, 0.0f, 0.0f), distanceCount, filledCount, threads))
        return false;
#ifndef MOBIUS_NO_GL
    if (glDevice)
        buffer = glDevice->glBuffer(BODY_VERTICES);
#endif
    vertices = static_cast<int>(count);
    return true;
}

// ---------------------------------------------------------------------------
// setSprings, snap, seen — see the header.
// ---------------------------------------------------------------------------
void GpuPhysics::setSprings(const std::vector<ParticleWorld::Spring> &list)
{
    struct Packed
    {
        int particle, cell;
        float tx, ty, stiffness, damping, maxForce, unused;
    };
    std::vector<Packed> packed;
    for (const ParticleWorld::Spring &s : list)
        if (s.particle >= 0)
            packed.push_back({s.particle, s.target.cell, s.target.p.x, s.target.p.y, s.stiffness, s.damping,
                              s.maxForce, 0.0f});
    springCount = static_cast<int>(packed.size());
    if (springCount > 0)
        fill(SPRING_LIST, packed.data(), packed.size() * sizeof(Packed));
}

void GpuPhysics::snap()
{
    using Particle = ParticleWorld::Particle;
    int into = 1 - latest;
    if (!waitForBreaks)
    {
        into = freeSnapSlot();
        owed = into < 0;
        if (owed)
            return;
    }
    latest = into;
    const size_t pointBytes = particleCount * sizeof(Particle), lastBytes = constraintCount * 4;
    reserve(LAST_TURNS, lastBytes);
    device->begin();
    dispatch(LASTS, constraintCount, 128, uniforms(0.0f, 0.0f, 0.0f, 0.0f));
    device->end();
    device->copy(1 + latest, {{PARTICLES, pointBytes}, {LAST_TURNS, lastBytes}});
    snapPoints[latest] = particleCount;
    snapConstraints[latest] = constraintCount;
    made++;
    snapAt[latest] = made;
    snapAsked[latest] = true;
}

// Not waiting: the slot a copy may go into: one with none, else the older
// of two that are back; none (-1) while one is on its way and the other
// holds the newest back (kept to be read).
int GpuPhysics::freeSnapSlot()
{
    for (int k = 0; k < 2; k++)
        if (!snapAsked[k])
            return k;
    const bool back0 = device->ready(1), back1 = device->ready(2);
    if (back0 && back1)
        return snapAt[0] < snapAt[1] ? 0 : 1;
    return -1;
}

// setMotion: each particle's three words (velocity, inverse mass) written
// by the patch program, as settle's.
void GpuPhysics::setMotion(const std::vector<ParticleWorld::Motion> &motions)
{
    using Particle = ParticleWorld::Particle;
    constexpr uint32_t PARTICLE_WORDS = sizeof(Particle) / 4;
    auto bits = [](float f) {
        uint32_t u;
        std::memcpy(&u, &f, 4);
        return u;
    };
    std::vector<uint32_t> patches;
    for (const ParticleWorld::Motion &m : motions)
    {
        if (m.particle < 0 || static_cast<size_t>(m.particle) >= particleCount)
            continue;
        const uint32_t at = static_cast<uint32_t>(m.particle) * PARTICLE_WORDS;
        patches.insert(patches.end(), {at + static_cast<uint32_t>(offsetof(Particle, velocity) / 4), bits(m.velocity.x),
                                       at + static_cast<uint32_t>(offsetof(Particle, velocity) / 4) + 1, bits(m.velocity.y),
                                       at + static_cast<uint32_t>(offsetof(Particle, inverseMass) / 4), bits(m.inverseMass)});
    }
    if (patches.empty())
        return;
    fill(PATCHES, patches.data(), patches.size() * 4);
    GpuUniforms u = uniforms(0.0f, 0.0f, 0.0f, 0.0f);
    u.patchCount = static_cast<int>(patches.size() / 2);
    device->begin();
    dispatch(PATCH, patches.size() / 2, 64, u);
    device->end();
}

// setRests: each angle's rest word written by the patch program.
void GpuPhysics::setRests(const std::vector<std::pair<int, float>> &rests)
{
    using Constraint = ParticleWorld::Constraint;
    constexpr uint32_t CONSTRAINT = 0x80000000u, CONSTRAINT_WORDS = sizeof(Constraint) / 4;
    std::vector<uint32_t> patches;
    for (const auto &[c, rest] : rests)
    {
        if (c < 0 || c >= constraintCount)
            continue;
        uint32_t bits;
        std::memcpy(&bits, &rest, 4);
        patches.insert(patches.end(),
                       {CONSTRAINT | (static_cast<uint32_t>(c) * CONSTRAINT_WORDS + offsetof(Constraint, rest) / 4), bits});
    }
    if (patches.empty())
        return;
    fill(PATCHES, patches.data(), patches.size() * 4);
    GpuUniforms u = uniforms(0.0f, 0.0f, 0.0f, 0.0f);
    u.patchCount = static_cast<int>(patches.size() / 2);
    device->begin();
    dispatch(PATCH, patches.size() / 2, 64, u);
    device->end();
}

// seen: the last copy made (the window draws before it steps again: it is
// done); not waiting (waitForBreaks off), the last one back of the two.
ParticleWorld::Gpu::Seen GpuPhysics::seen(std::vector<ParticleWorld::Particle> &points,
                                          std::vector<ParticleWorld::Constraint> &constraints)
{
    using Particle = ParticleWorld::Particle;
    int before = latest;
    Seen found = SEEN_LAST;
    if (!waitForBreaks)
    {
        // The copy owed (the world not stepped since it was skipped) made
        // if it can be now; the newest back read.
        if (owed && made >= 1)
            snap();
        before = -1;
        for (int k = 0; k < 2; k++)
            if (snapAsked[k] && device->ready(1 + k) && (before < 0 || snapAt[k] > snapAt[before]))
                before = k;
        if (before < 0)
            return made >= 1 && snapPoints[latest] == points.size() && snapConstraints[latest] == constraints.size()
                       ? SEEN_OLDER
                       : SEEN_NONE;
        if (snapAt[before] != made || owed)
            found = SEEN_OLDER;
    }
    if (made < 1 || snapPoints[before] != points.size() || snapConstraints[before] != constraints.size())
        return SEEN_NONE;
    std::vector<Particle> read(points.size());
    std::vector<float> lasts(constraints.size());
    if (!device->read(1 + before, 0, read.data(), read.size() * sizeof(Particle)) ||
        !device->read(1 + before, read.size() * sizeof(Particle), lasts.data(), lasts.size() * 4))
        return SEEN_NONE;
    // What the GPU changes only: the world's own bodies, masses and the
    // rest may be newer (its bookkeeping since).
    for (size_t i = 0; i < points.size(); i++)
    {
        points[i].at = read[i].at;
        points[i].velocity = read[i].velocity;
    }
    for (size_t k = 0; k < constraints.size(); k++)
        if (constraints[k].kind == ParticleWorld::Kind::Angle)
            constraints[k].last = lasts[k];
    return found;
}

void GpuPhysics::download(std::vector<ParticleWorld::Particle> &points,
                          std::vector<ParticleWorld::Constraint> &constraints)
{
    if (points.size() == particleCount && particleCount > 0)
        device->readNow(PARTICLES, points.data(), particleCount * sizeof(ParticleWorld::Particle));
    if (constraints.size() == constraintCount && constraintCount > 0)
        device->readNow(CONSTRAINTS, constraints.data(), constraintCount * sizeof(ParticleWorld::Constraint));
}

GpuPhysics::~GpuPhysics() = default;

} // namespace mobius
