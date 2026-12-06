#include "mobius/gpu/gl_device.hpp"
#include "mobius/gpu/gl.hpp"
#include "mobius/gpu/gpu_physics.hpp"
#include <algorithm>
#include <cstddef>
#include <cstring>
#include <string>

namespace mobius
{
namespace
{
// What every program shares: the records as the CPU holds them (MeshCell,
// ParticleWorld::Particle, SurfaceWalls::Wall): 4-byte numbers read by the
// same offsets (std430 lays scalars and their arrays 4 bytes apart); the
// uniforms; the per-particle records; the walk across the mesh and the
// move (surface_ray.hpp's walkSurfaceRay, SurfaceParticleSpace::move); the
// way between two particles (between, link, unfold, farBetween); a
// particle moved (shift, place); the grid; the walls near a particle
// (wallsNear); who meets whom (meet).
const std::string COMMON = R"(
struct Cell
{
    float corner[6];
    float turnCos[3], turnSin[3];
    float shift[6];
    int twin[3];
    int neighbours[3];
    float origin[3], x[3], y[3];
    float inverseDet;
    float unused[2];
};
struct Particle
{
    int cell;
    float px, py, vx, vy;
    float inverseMass, radius, drag;
    int body;
    uint category, mask, gone;
};
layout(std430, binding = 0) readonly buffer Cells { Cell cells[]; };
layout(std430, binding = 1) coherent buffer Particles { Particle particles[]; };
layout(std430, binding = 5) coherent buffer Flags
{
    uint broke, lostLinks, lostWalls, lostNeighbours, fastestBits, lostTouches;
    uint breaks[]; // the frame's breaks (broke of them; MOST_BREAKS kept)
};
layout(std430, binding = 6) buffer Scratch { int scratch[]; }; // the searches' queues, a stretch a thread

uniform float h, stepTime, friction, restitution, widest, longJoin;
uniform int count, buckets, colourCount, bodyCount, meetJoined, meetList, meetApart, apartCount, meetSelf;
uniform int firstBatch, slotsAt, rangesAt, listAt, restsAt, constraintCount, springCount;

const int UNFOLD_MOST = )" + std::to_string(GpuPhysics::UNFOLD_MOST) + R"(;
const int MOST_WALLS = )" + std::to_string(GpuPhysics::MOST_WALLS) + R"(;
const int WALL_QUEUE = )" + std::to_string(GpuPhysics::WALL_QUEUE) + R"(;
const int MOST_NEIGHBOURS = )" + std::to_string(GpuPhysics::MOST_NEIGHBOURS) + R"(;
const int MOST_TOUCHES = )" + std::to_string(GpuPhysics::MOST_TOUCHES) + R"(;
const int MOST_SHARED = )" + std::to_string(GpuPhysics::MOST_SHARED) + R"(;
const int MOST_BREAKS = )" + std::to_string(GpuPhysics::MOST_BREAKS) + R"(;
#define JOIN_THREADS )" + std::to_string(GpuPhysics::JOIN_THREADS) + R"(
const uint WALLS_BIT = 0x80000000u;

vec2 corner(int t, int k) { return vec2(cells[t].corner[2 * k], cells[t].corner[2 * k + 1]); }
vec2 sideShift(int t, int k) { return vec2(cells[t].shift[2 * k], cells[t].shift[2 * k + 1]); }
vec3 position(int cell, vec2 p)
{
    return vec3(cells[cell].origin[0], cells[cell].origin[1], cells[cell].origin[2]) +
           vec3(cells[cell].x[0], cells[cell].x[1], cells[cell].x[2]) * p.x +
           vec3(cells[cell].y[0], cells[cell].y[1], cells[cell].y[2]) * p.y;
}
float cross2(vec2 a, vec2 b) { return a.x * b.y - a.y * b.x; }
vec2 perp(vec2 v) { return vec2(-v.y, v.x); }
vec2 turnBy(vec2 v, vec2 t, bool same) { return same ? v : vec2(t.x * v.x - t.y * v.y, t.y * v.x + t.x * v.y); }
vec2 turnBack(vec2 v, vec2 t, bool same) { return same ? v : vec2(t.x * v.x + t.y * v.y, -t.y * v.x + t.x * v.y); }
// The step's reach beyond touching (ParticleWorld::gatherNearby; at most
// MARGIN_RADII of the widest radius).
const float MARGIN_RADII = 16.0;
float margin() { return max(1.0, min(2.0 * uintBitsToFloat(fastestBits) * stepTime, MARGIN_RADII * widest)); }
// ParticleWorld::apartWay: the way from i to j, two at one point.
vec2 apartWay(int i, int j)
{
    const float GOLDEN = 2.39996323;
    float ri = sqrt(float(i) + 1.0), ti = GOLDEN * float(i);
    float rj = sqrt(float(j) + 1.0), tj = GOLDEN * float(j);
    return normalize(vec2(rj * cos(tj), rj * sin(tj)) - vec2(ri * cos(ti), ri * sin(ti)));
}
// ParticleWorld::shift's velocity: changed by v over the substep, to at
// most CORRECTION_SPEED (or its speed before, if more).
const float CORRECTION_SPEED = 500.0;
vec2 corrected(vec2 velocity, vec2 v)
{
    float before = dot(velocity, velocity);
    vec2 after = velocity + v * (1.0 / h);
    float most = max(before, CORRECTION_SPEED * CORRECTION_SPEED), now = dot(after, after);
    return now > most ? after * sqrt(most / now) : after;
}

float rayClosest(vec2 p, vec2 d, vec2 a, vec2 ab, float slack)
{
    float denominator = d.x * ab.y - d.y * ab.x;
    if (abs(denominator) < 1e-12)
        return -1e30;
    vec2 ap = a - p;
    float u = (ap.x * d.y - ap.y * d.x) / denominator;
    if (u < -slack || u > 1.0 + slack)
        return -1e30;
    return (ap.x * ab.y - ap.y * ab.x) / denominator;
}

void walk(inout int triangle, inout vec2 point, inout vec2 direction, float maxDistance)
{
    float gone = 0.0;
    int cameIn = -1;
    for (int step = 0; step < 8192; step++)
    {
        float leave = 1e30;
        int side = -1;
        for (int pass = 0; pass < 2; pass++)
        {
            float slack = pass == 0 ? 1e-5 : 1e-3;
            for (int k = 0; k < 3; k++)
            {
                if (k == cameIn)
                    continue;
                vec2 a = corner(triangle, k), ab = corner(triangle, (k + 1) % 3) - a;
                float outwards = direction.x * ab.y - direction.y * ab.x;
                if (outwards <= (pass == 1 ? -slack * sqrt(ab.x * ab.x + ab.y * ab.y) : 0.0))
                    continue;
                float t = rayClosest(point, direction, a, ab, slack);
                if (t >= -slack && t < leave)
                {
                    leave = max(0.0, t);
                    side = k;
                }
            }
            if (side >= 0)
                break;
        }
        if (side < 0)
            break;
        float reach = min(leave, maxDistance - gone);
        point = point + direction * reach;
        gone += reach;
        int next = cells[triangle].neighbours[side];
        if (reach < leave || gone >= maxDistance || next < 0 || cells[triangle].twin[side] < 0)
            break;
        float c = cells[triangle].turnCos[side], s = cells[triangle].turnSin[side];
        point = vec2(c * point.x - s * point.y, s * point.x + c * point.y) + sideShift(triangle, side);
        direction = vec2(c * direction.x - s * direction.y, s * direction.x + c * direction.y);
        cameIn = cells[triangle].twin[side];
        triangle = next;
    }
}

void go(inout int cell, inout vec2 p, vec2 v, inout vec2 carry)
{
    vec2 to = p + v;
    vec2 c1 = corner(cell, 1), c2 = corner(cell, 2);
    float w1 = (to.x * c2.y - to.y * c2.x) * cells[cell].inverseDet;
    float w2 = (c1.x * to.y - c1.y * to.x) * cells[cell].inverseDet;
    if (w1 > 1e-6 && w2 > 1e-6 && 1.0 - w1 - w2 > 1e-6)
    {
        p = to;
        return;
    }
    float len = sqrt(v.x * v.x + v.y * v.y);
    if (len <= 0.0)
        return;
    int triangle = cell;
    vec2 start = v * (1.0 / len), point = p, dir = start;
    walk(triangle, point, dir, len);
    if (triangle != cell)
    {
        float c = dot(start, dir), s = start.x * dir.y - start.y * dir.x;
        carry = vec2(c * carry.x - s * carry.y, s * carry.x + c * carry.y);
    }
    cell = triangle;
    p = point;
}

// SurfaceParticleSpace::unfold's answers: to's chart into from's (breadth
// first across shared sides), searched by the search pass and kept, as the
// CPU keeps them (per pair of triangles: a search's answer depends on
// nothing else), in one hash table all threads share: a slot is claimed by
// its `from`, then given its `to`, its answer, and marked ready. The joins
// and contacts only look (the search's code in their shaders made them
// four times slower, run or not); a pair not kept yet is asked for
// (requests), measured by its 3D offset meanwhile (farBetween), and kept
// by the next search pass.
struct Laid
{
    int triangle;
    float c, s;
    vec2 shift;
};
struct Kept
{
    int from, to;
    uint ready;
    float c, s, sx, sy;
};
layout(std430, binding = 16) coherent buffer Unfolds { Kept kept[]; };
layout(std430, binding = 17) coherent buffer Requests
{
    uint requested;
    ivec2 request[];
};
const int KEPT = )" + std::to_string(GpuPhysics::KEPT) + R"(;
const int MOST_REQUESTS = )" + std::to_string(GpuPhysics::MOST_REQUESTS) + R"(;
const int EMPTY = -1, DEAD = -2, PROBES = 32;
uint slotHash(int from, int to) { return (uint(from) * 2654435761u) ^ (uint(to) * 2246822519u); }
// 1: kept and reached (found), 0: kept, not reached; -1: not kept yet.
// A pair not there is claimed here, pending, and asked for by this thread
// alone (the request names its slot); one pending is not asked for again.
// (Every lookup that missed asked, before: the same pair by every
// constraint and contact on it, every substep.) A request past the
// queue's room leaves its slot dead (its `to` none): asked for again.
int lookUp(int from, int to, out Laid found)
{
    found = Laid(to, 0.0, 0.0, vec2(0.0));
    uint hash = slotHash(from, to);
    for (int probe = 0; probe < PROBES; probe++)
    {
        int slot = int((hash + uint(probe)) & uint(KEPT - 1));
        int was = kept[slot].from;
        if (was == EMPTY)
        {
            if (requested >= uint(MOST_REQUESTS))
                return -1; // the queue full: asked for once it has room
            was = atomicCompSwap(kept[slot].from, EMPTY, from);
            if (was == EMPTY)
            {
                kept[slot].to = to;
                uint n = atomicAdd(requested, 1u);
                if (n < uint(MOST_REQUESTS))
                    request[n] = ivec2(slot, 0);
                else
                    kept[slot].to = DEAD;
                return -1;
            }
        }
        if (was == from && kept[slot].to == to)
        {
            if (kept[slot].ready == 0u)
                return -1; // pending
            found = Laid(to, kept[slot].c, kept[slot].s, vec2(kept[slot].sx, kept[slot].sy));
            return found.c != 0.0 || found.s != 0.0 ? 1 : 0;
        }
    }
    return -1;
}

// ChartLink and SurfaceParticleSpace::link.
const int SAME = 1, SIDE = 2, UNFOLDED = 3, FAR = 4;
struct Link
{
    int kind, from, to;
    float c, s, sx, sy;
};
Link makeLink(int from, int to)
{
    Link l = Link(FAR, from, to, 1.0, 0.0, 0.0, 0.0);
    if (from == to)
    {
        l.kind = SAME;
        return l;
    }
    for (int k = 0; k < 3; k++)
        if (cells[from].neighbours[k] == to && cells[from].twin[k] >= 0)
        {
            vec2 sh = sideShift(from, k);
            return Link(SIDE, from, to, cells[from].turnCos[k], cells[from].turnSin[k], sh.x, sh.y);
        }
    Laid u;
    int known = lookUp(from, to, u);
    if (known == 1)
        return Link(UNFOLDED, from, to, u.c, u.s, u.shift.x, u.shift.y);
    if (known < 0)
        l.from = -1; // asked for: measured as far this once, looked up again next time
    return l;
}

// SurfaceParticleSpace::carryLink: a long join's link carried over to the
// cells it now measures between (each end having crossed into a neighbour
// at most), by composing the side it crossed onto it — the measure does not
// jump where the search's shortest way changes as an end crosses a cell.
// False if the link cannot be carried (the caller searches afresh).
bool carryLink(inout Link l, int from, int to)
{
    if (l.kind == FAR)
    {
        // No unfolding to carry: the 3D offset, which asks nothing of the
        // link. (A link never searched is not carried: the caller searches,
        // and the search's unfold is what a join measures by.)
        l.from = from;
        l.to = to;
        return true;
    }
    if (l.kind == 0 || (l.from == from && l.to == to))
        return false; // never searched, or its own cells: the caller searches
    if (l.kind == SIDE)
    {
        // The side's way as the unfolding it is: q at turn (c, −s) q, the
        // side's shift off it.
        l.kind = UNFOLDED;
        vec2 sh = vec2(-l.c * l.sx - l.s * l.sy, l.s * l.sx - l.c * l.sy);
        l.s = -l.s;
        l.sx = sh.x, l.sy = sh.y;
    }
    else if (l.kind == SAME)
    {
        l.kind = UNFOLDED; // the one cell's chart into itself
        l.c = 1.0, l.s = 0.0, l.sx = 0.0, l.sy = 0.0;
    }
    // The side each end crossed, if its new cell is a neighbour of its old.
    int fromSide = -1, toSide = -1;
    if (l.from != from)
        for (int k = 0; k < 3; k++)
            if (cells[from].neighbours[k] == l.from && cells[from].twin[k] >= 0)
                fromSide = k;
    if (l.to != to)
        for (int k = 0; k < 3; k++)
            if (cells[to].neighbours[k] == l.to && cells[to].twin[k] >= 0)
                toSide = k;
    if (fromSide < 0 && toSide < 0 && (l.from != from || l.to != to))
        return false; // an end moved into a cell the link does not reach
    l.from = from;
    l.to = to;
    if (fromSide >= 0)
    {
        // The entered cell's side composed at the end measured from: the
        // unfolding's turn turned by the side's, its shift carried along it.
        float c = cells[from].turnCos[fromSide], s = cells[from].turnSin[fromSide];
        vec2 sh = sideShift(from, fromSide);
        float nc = c * l.c + s * l.s, ns = c * l.s - s * l.c;
        vec2 u = vec2(l.sx - sh.x, l.sy - sh.y);
        l.sx = c * u.x + s * u.y;
        l.sy = -s * u.x + c * u.y;
        l.c = nc, l.s = ns;
    }
    if (toSide >= 0)
    {
        // The entered cell's side composed at the end measured to: the
        // side's turn under the unfolding's, its shift laid in first.
        float c = cells[to].turnCos[toSide], s = cells[to].turnSin[toSide];
        vec2 sh = sideShift(to, toSide);
        float nc = l.c * c - l.s * s, ns = l.c * s + l.s * c;
        vec2 laid = vec2(l.c * sh.x - l.s * sh.y, l.s * sh.x + l.c * sh.y);
        l.sx += laid.x, l.sy += laid.y;
        l.c = nc, l.s = ns;
    }
    if (toSide >= 0)
    {
        // The entered cell's side composed at the end measured to: the
        // side's turn under the unfolding's, its shift laid in first.
        float c = cells[to].turnCos[toSide], s = cells[to].turnSin[toSide];
        vec2 sh = sideShift(to, toSide);
        float nc = l.c * c - l.s * s, ns = l.c * s + l.s * c;
        vec2 laid = vec2(l.c * sh.x - l.s * sh.y, l.s * sh.x + l.c * sh.y);
        l.sx += laid.x, l.sy += laid.y;
        l.c = nc, l.s = ns;
    }
    return true;
}

// SurfaceParticleSpace::between from a link (cells different).
vec2 via(Link l, int cellA, vec2 a, int cellB, vec2 b, out vec2 turn)
{
    turn = vec2(1.0, 0.0);
    if (l.kind == SIDE)
    {
        vec2 q = b - vec2(l.sx, l.sy);
        turn = vec2(l.c, l.s);
        return vec2(l.c * q.x + l.s * q.y, -l.s * q.x + l.c * q.y) - a;
    }
    if (l.kind == UNFOLDED)
    {
        turn = vec2(l.c, -l.s);
        return vec2(l.c * b.x - l.s * b.y, l.s * b.x + l.c * b.y) + vec2(l.sx, l.sy) - a;
    }
    // farBetween
    vec3 ax = vec3(cells[cellA].x[0], cells[cellA].x[1], cells[cellA].x[2]);
    vec3 ay = vec3(cells[cellA].y[0], cells[cellA].y[1], cells[cellA].y[2]);
    vec3 bx = vec3(cells[cellB].x[0], cells[cellB].x[1], cells[cellB].x[2]);
    vec3 by = vec3(cells[cellB].y[0], cells[cellB].y[1], cells[cellB].y[2]);
    vec2 x = vec2(dot(ax, bx), dot(ax, by));
    float lx = length(x);
    if (lx > 1e-6)
        turn = x * (1.0 / lx);
    vec3 d = position(cellB, b) - position(cellA, a);
    vec2 inPlane = vec2(dot(d, ax), dot(d, ay));
    float laid = length(inPlane), chord = length(d);
    return laid > 1e-9 ? inPlane * (chord / laid) : inPlane;
}

// SurfaceParticleSpace::between (the way from a to b in a's chart, and the
// turn from a's chart into b's), searching where it must.
vec2 between(int cellA, vec2 a, int cellB, vec2 b, out vec2 turn)
{
    turn = vec2(1.0, 0.0);
    if (cellA == cellB)
        return b - a;
    return via(makeLink(cellA, cellB), cellA, a, cellB, b, turn);
}

vec2 at(int i) { return vec2(particles[i].px, particles[i].py); }
vec2 velocityOf(int i) { return vec2(particles[i].vx, particles[i].vy); }
void store(int i, int cell, vec2 p, vec2 velocity)
{
    particles[i].cell = cell;
    particles[i].px = p.x;
    particles[i].py = p.y;
    particles[i].vx = velocity.x;
    particles[i].vy = velocity.y;
}
// ParticleWorld::place: moved by v, its velocity only carried along.
void place(int i, vec2 v)
{
    if (v.x == 0.0 && v.y == 0.0)
        return;
    vec2 velocity = velocityOf(i);
    int cell = particles[i].cell;
    vec2 p = at(i);
    go(cell, p, v, velocity);
    store(i, cell, p, velocity);
}
// ParticleWorld::shift: moved by v, its velocity changed by v over the substep.
void shift(int i, vec2 v)
{
    if (v.x == 0.0 && v.y == 0.0)
        return;
    vec2 velocity = corrected(velocityOf(i), v);
    int cell = particles[i].cell;
    vec2 p = at(i);
    go(cell, p, v, velocity);
    store(i, cell, p, velocity);
}

#ifndef JOINS // (the joins use none of what follows: a shader has 16 storage buffers at most)
// The grid of ParticleWorld::gatherNearby: cubes as wide as the farthest
// reach, hashed into buckets. Its buffer: the counts, the starts (one more),
// the cursors, then the particles filed.
layout(std430, binding = 12) coherent buffer Grid { int grid[]; };
float cubeSize() { return 2.0 * widest + 2.0 * margin(); }
ivec3 cubeOf(int i) { return ivec3(floor(position(particles[i].cell, at(i)) / cubeSize())); }
int bucketOf(ivec3 c)
{
    uint hash = uint(c.x) * 73856093u ^ uint(c.y) * 19349663u ^ uint(c.z) * 83492791u;
    return int(hash & uint(buckets - 1));
}
int startAt() { return buckets; }
int cursorAt() { return 2 * buckets + 1; }
int filedAt() { return 3 * buckets + 1; }

// Per particle: the walls within its reach (in its chart then, and that
// chart's cell), its touches this substep, its neighbours this step, its
// contacts' sum (the push, xy; the velocity's change, zw).
struct Wall
{
    float ax, ay, bx, by;
    int shape;
};
layout(std430, binding = 8) readonly buffer WallList { Wall walls[]; };
layout(std430, binding = 9) readonly buffer WallStart { int wallStart[]; };
struct Near
{
    int cell, count;
    float w[4 * MOST_WALLS];
};
layout(std430, binding = 10) buffer NearList { Near near[]; };
struct Touches
{
    int count;
    int cell[MOST_TOUCHES];
    float nx[MOST_TOUCHES], ny[MOST_TOUCHES], before[MOST_TOUCHES];
};
layout(std430, binding = 11) buffer TouchList { Touches touches[]; };
struct Neighbours
{
    int count;
    int j[MOST_NEIGHBOURS];
    Link link[MOST_NEIGHBOURS]; // kept as the joins keep theirs
};
layout(std430, binding = 13) buffer NeighbourList { Neighbours neighbours[]; };
layout(std430, binding = 14) buffer Deltas { vec4 deltas[]; };
layout(std430, binding = 15) readonly buffer Meet { int meet[]; };
// Each constraint's broken word, all the contacts read of them.
layout(std430, binding = 2) readonly buffer ConstraintWords { uint constraintWords[]; };
const int CONSTRAINT_WORDS = )" + std::to_string(sizeof(ParticleWorld::Constraint) / 4) + R"(;
const int BROKEN_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, broken) / 4) + R"(;
const int LAST_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, last) / 4) + R"(;

vec2 closest(vec2 p, vec2 a, vec2 b)
{
    vec2 ab = b - a;
    float t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / (ab.x * ab.x + ab.y * ab.y);
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return a + ab * t;
}
float toSegment(vec2 p, vec2 a, vec2 b) { return length(p - closest(p, a, b)); }

// A wall (a, b in i's chart) kept in near[i]; the list full, it takes
// the farthest one's place if it is nearer to p (the walls that touch are
// the nearest: none of them dropped for one beyond).
void keepWall(int i, vec2 p, inout int found, inout bool lost, vec2 a, vec2 b)
{
    if (found == MOST_WALLS)
    {
        lost = true;
        int farthest = -1;
        float far = toSegment(p, a, b);
        for (int n = 0; n < found; n++)
        {
            float d = toSegment(p, vec2(near[i].w[4 * n], near[i].w[4 * n + 1]),
                                vec2(near[i].w[4 * n + 2], near[i].w[4 * n + 3]));
            if (d > far)
            {
                far = d;
                farthest = n;
            }
        }
        if (farthest < 0)
            return;
        near[i].w[4 * farthest] = a.x;
        near[i].w[4 * farthest + 1] = a.y;
        near[i].w[4 * farthest + 2] = b.x;
        near[i].w[4 * farthest + 3] = b.y;
        return;
    }
    near[i].w[4 * found] = a.x;
    near[i].w[4 * found + 1] = a.y;
    near[i].w[4 * found + 2] = b.x;
    near[i].w[4 * found + 3] = b.y;
    found++;
}

// SurfaceParticleSpace::wallsNear, into near[i] (its queue WALL_QUEUE long
// here, a thread's own: the CPU's 256).
void gatherWalls(int i, float reach)
{
    int cell = particles[i].cell;
    vec2 p = at(i);
    near[i].cell = cell;
    int found = 0;
    bool lost = false;
    int qt[WALL_QUEUE];
    vec4 qm[WALL_QUEUE]; // each one's turn (c, s) and shift into p's chart
    int head = 0, tail = 0;
    qt[tail] = cell;
    qm[tail++] = vec4(1.0, 0.0, 0.0, 0.0);
    while (head < tail)
    {
        int t = qt[head];
        vec4 u = qm[head++];
        for (int w = wallStart[t]; w < wallStart[t + 1]; w++)
        {
            vec2 wa = corner(t, 1) * walls[w].ax + corner(t, 2) * walls[w].ay;
            vec2 wb = corner(t, 1) * walls[w].bx + corner(t, 2) * walls[w].by;
            vec2 a = vec2(u.x * wa.x - u.y * wa.y, u.y * wa.x + u.x * wa.y) + u.zw;
            vec2 b = vec2(u.x * wb.x - u.y * wb.y, u.y * wb.x + u.x * wb.y) + u.zw;
            if (toSegment(p, a, b) <= reach)
                keepWall(i, p, found, lost, a, b);
        }
        for (int k = 0; k < 3 && tail < WALL_QUEUE; k++)
        {
            int n = cells[t].neighbours[k];
            vec2 ka = corner(t, k), kb = corner(t, (k + 1) % 3);
            vec2 a = vec2(u.x * ka.x - u.y * ka.y, u.y * ka.x + u.x * ka.y) + u.zw;
            vec2 b = vec2(u.x * kb.x - u.y * kb.y, u.y * kb.x + u.x * kb.y) + u.zw;
            if (n < 0 || cells[t].twin[k] < 0)
            {
                if (toSegment(p, a, b) <= reach) // the surface's open edge: a wall
                    keepWall(i, p, found, lost, a, b);
                continue;
            }
            bool seen = false;
            for (int q = 0; q < tail && !seen; q++)
                seen = qt[q] == n;
            if (seen || toSegment(p, a, b) > reach)
                continue;
            float c = cells[t].turnCos[k], s = cells[t].turnSin[k];
            vec2 sh = sideShift(t, k);
            vec2 back = vec2(-(c * sh.x + s * sh.y), -(-s * sh.x + c * sh.y));
            qt[tail] = n;
            qm[tail++] = vec4(u.x * c + u.y * s, u.y * c - u.x * s,
                              vec2(u.x * back.x - u.y * back.y, u.y * back.x + u.x * back.y) + u.zw);
            if (tail == WALL_QUEUE)
                lost = true;
        }
    }
    near[i].count = found;
    if (lost)
        atomicAdd(lostWalls, 1u);
}

// ParticleWorld::meet.
bool meets(int i, int j)
{
    if ((particles[i].mask & particles[j].category) == 0u || (particles[j].mask & particles[i].category) == 0u)
        return false;
    int bi = particles[i].body, bj = particles[j].body;
    if (bi != bj)
    {
        int lo = min(bi, bj), hi = max(bi, bj);
        for (int k = 0; k < apartCount; k++)
            if (meet[meetApart + 2 * k] == lo && meet[meetApart + 2 * k + 1] == hi)
                return false;
        return true;
    }
    if (bi >= 0 && bi < bodyCount && meet[meetSelf + bi] == 0)
        return false;
    // Joined by a distance: not, unless it broke (then they meet from the
    // next step, as on the CPU, not only once the world has settled it).
    for (int k = meet[meetJoined + i]; k < meet[meetJoined + i + 1]; k++)
        if (meet[meetList + 2 * k] == j && constraintWords[meet[meetList + 2 * k + 1] * CONSTRAINT_WORDS + BROKEN_WORD] == 0u)
            return false;
    return true;
}
#endif
)";

// The bodies' mark scratch (Mark): per body its ordinary rest (the CPU
// gives it), then the sum and count of how far its distances read from
// what they should, then the mark itself. Binding 21: free between the
// physics' (to 20) and the draw's (from 22).
const char *STACKED_WORDS = R"(
layout(std430, binding = 21) buffer BodyStacked { uint bodyStacked[]; };
)";

// The step's start: the fastest speed (for the margin), the buckets' counts
// cleared.
const char *PREPARE_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i == 0)
        requested = 0u; // the last step's search pass has answered them
    if (i >= count)
        return;
    for (int b = i; b < buckets; b += count)
        grid[b] = 0;
    atomicMax(fastestBits, floatBitsToUint(length(velocityOf(i))));
}
)";

const char *COUNT_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i < count)
        atomicAdd(grid[bucketOf(cubeOf(i))], 1);
}
)";

// The counts summed into each bucket's start (one workgroup: a share of the
// buckets a thread, then the threads' sums summed in shared memory).
const char *SCAN_MAIN = R"(
layout(local_size_x = 1024) in;
shared int sums[1024];
void main()
{
    int t = int(gl_LocalInvocationID.x), chunk = buckets / 1024, base = t * chunk;
    int own = 0;
    for (int k = 0; k < chunk; k++)
        own += grid[base + k];
    sums[t] = own;
    barrier();
    for (int offset = 1; offset < 1024; offset *= 2)
    {
        int before = t >= offset ? sums[t - offset] : 0;
        barrier();
        sums[t] += before;
        barrier();
    }
    int running = sums[t] - own;
    for (int k = 0; k < chunk; k++)
    {
        grid[startAt() + base + k] = running;
        grid[cursorAt() + base + k] = running;
        running += grid[base + k];
    }
    if (t == 1023)
        grid[startAt() + buckets] = sums[1023];
}
)";

const char *FILING_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i < count)
        grid[filedAt() + atomicAdd(grid[cursorAt() + bucketOf(cubeOf(i))], 1)] = i;
}
)";

// Each particle's neighbours within reach (in index order: the buckets file
// them in any order), and its walls within reach.
const char *GATHER_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i >= count)
        return;
    float m = margin(), cube = cubeSize();
    vec3 here = position(particles[i].cell, at(i));
    // Last step's neighbours, whose links are kept for those still near.
    int before = neighbours[i].count;
    int was[MOST_NEIGHBOURS];
    for (int n = 0; n < before; n++)
        was[n] = neighbours[i].j[n];
    ivec3 own = ivec3(floor(here / cube));
    int found = 0;
    bool lost = false;
    // A full list keeps the nearest (by their gap, reach less distance:
    // the most overlapping first), so the particles that touch are in both
    // lists and push each other alike. Kept first by index, as before, a
    // crumpled body (a fast particle in it widens every reach: 60 near,
    // and more) had pairs one of them did not see, each push one-sided,
    // momentum made from nothing: it blew up.
    float gap[MOST_NEIGHBOURS];
    for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
            for (int dz = -1; dz <= 1; dz++)
            {
                ivec3 c = own + ivec3(dx, dy, dz);
                int b = bucketOf(c);
                for (int k = grid[startAt() + b]; k < grid[startAt() + b + 1]; k++)
                {
                    int j = grid[filedAt() + k];
                    if (j == i || particles[i].inverseMass + particles[j].inverseMass <= 0.0)
                        continue;
                    vec3 there = position(particles[j].cell, at(j));
                    if (ivec3(floor(there / cube)) != c || !meets(i, j))
                        continue;
                    float reach = particles[i].radius + particles[j].radius + 2.0 * m;
                    vec3 d = there - here;
                    if (d.x * d.x + d.y * d.y + d.z * d.z >= reach * reach)
                        continue;
                    float g = length(d) - particles[i].radius - particles[j].radius;
                    if (found == MOST_NEIGHBOURS)
                    {
                        lost = true;
                        int farthest = 0;
                        for (int n = 1; n < found; n++)
                            if (gap[n] > gap[farthest])
                                farthest = n;
                        if (g >= gap[farthest])
                            continue;
                        for (int n = farthest; n + 1 < found; n++)
                        {
                            neighbours[i].j[n] = neighbours[i].j[n + 1];
                            gap[n] = gap[n + 1];
                        }
                        found--;
                    }
                    int slot = found++;
                    while (slot > 0 && neighbours[i].j[slot - 1] > j)
                    {
                        neighbours[i].j[slot] = neighbours[i].j[slot - 1];
                        gap[slot] = gap[slot - 1];
                        slot--;
                    }
                    neighbours[i].j[slot] = j;
                    gap[slot] = g;
                }
            }
    neighbours[i].count = found;
    // The links in step with the list (both rising by j): a neighbour
    // still near keeps its link, a new one has none yet (all read first:
    // an entry can move either way in the list).
    Link old[MOST_NEIGHBOURS];
    for (int n = 0; n < before; n++)
        old[n] = neighbours[i].link[n];
    int o = 0;
    for (int n = 0; n < found; n++)
    {
        int j = neighbours[i].j[n];
        while (o < before && was[o] < j)
            o++;
        if (o < before && was[o] == j)
            neighbours[i].link[n] = old[o];
        else
            neighbours[i].link[n].from = -1;
    }
    if (lost)
        atomicAdd(lostNeighbours, 1u);
}
)";

// Each particle's walls within its reach for the step, a dispatch of its
// own after the neighbours' (each with its own arrays: together in one
// shader, every thread carried both, ~600 numbers, in slow memory).
const char *GATHER_WALLS_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i >= count)
        return;
    if (particles[i].inverseMass > 0.0 && (particles[i].mask & WALLS_BIT) != 0u)
        gatherWalls(i, particles[i].radius + margin());
    else
    {
        near[i].cell = particles[i].cell;
        near[i].count = 0;
    }
}
)";

// A particle's motion in a substep (ParticleWorld::moveParticles).
const std::string MOVE_ONE = R"(
void moveOne(int i)
{
    if (particles[i].inverseMass <= 0.0)
    {
        particles[i].vx = 0.0;
        particles[i].vy = 0.0;
        return;
    }
    vec2 velocity = velocityOf(i) * exp(-particles[i].drag * h);
    int cell = particles[i].cell;
    vec2 p = at(i);
    go(cell, p, velocity * h, velocity);
    store(i, cell, p, velocity);
}
)";

// The substep's motion, a thread a particle: the first substep's, and each
// one's when springs pull first (else it comes with the last one's end:
// SETTLE).
const std::string MOVE_MAIN = MOVE_ONE + R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i < count)
        moveOne(i);
}
)";

// The constraints: a workgroup a batch of bodies, its colours in turn
// (ParticleWorld::solve and what it calls, line for line). SHARED: the
// batch's particles held in shared memory while it solves (slots there),
// else where they are (slots their indices).
const char *JOINS_MAIN = R"(
layout(local_size_x = JOIN_THREADS) in;
#ifdef SHARED
shared int sCell[MOST_SHARED];
shared vec2 sAt[MOST_SHARED], sVelocity[MOST_SHARED];
shared float sMass[MOST_SHARED]; // 1 / mass
shared int sBody[MOST_SHARED];
#define CELL(i) sCell[i]
#define AT(i) sAt[i]
#define VELOCITY(i) sVelocity[i]
#define W(i) sMass[i]
#define BODY(i) sBody[i]
void put(int i, int cell, vec2 p, vec2 velocity)
{
    sCell[i] = cell;
    sAt[i] = p;
    sVelocity[i] = velocity;
}
#else
#define CELL(i) particles[i].cell
#define AT(i) at(i)
#define VELOCITY(i) velocityOf(i)
#define W(i) particles[i].inverseMass
#define BODY(i) particles[i].body
void put(int i, int cell, vec2 p, vec2 velocity) { store(i, cell, p, velocity); }
#endif
// shift, on the slots.
void shiftSlot(int i, vec2 v)
{
    if (v.x == 0.0 && v.y == 0.0)
        return;
    vec2 velocity = corrected(VELOCITY(i), v);
    int cell = CELL(i);
    vec2 p = AT(i);
    go(cell, p, v, velocity);
    put(i, cell, p, velocity);
}
struct Constraint
{
    int kind;
    int a, b, c;
    float rest, compliance;
    int targetCell;
    float tx, ty;
    float last, damping, shape, limit;
    uint broken;
    float force;
    uint stacked; // far from its rest at the step's start: not judged for breaking this step
    Link link[2];
};
struct Breaking
{
    float stretch, bend, energy;
};
layout(std430, binding = 2) coherent buffer Constraints { Constraint constraints[]; };
layout(std430, binding = 3) readonly buffer Order { int order[]; };
layout(std430, binding = 4) readonly buffer Bodies { Breaking breaking[]; };
layout(std430, binding = 7) readonly buffer Batches { int batches[]; }; // per batch, per colour: start, count

const int DISTANCE = 1, ANGLE = 2, PIN = 3;
const float PI = 3.14159265359, HALF_PI = 1.57079632679;
const float COMPRESSION = 3.0;

Breaking breakingOf(int body)
{
    if (body >= 0 && body < bodyCount)
        return breaking[body];
    return Breaking(0.0, 0.0, 0.0);
}

// fastAtan2 (core/fast_math.hpp).
float atanUnit(float x)
{
    float z = x * x;
    return x * (9.999993356e-01 +
                z * (-3.332986080e-01 +
                     z * (1.994656576e-01 +
                          z * (-1.390862983e-01 +
                               z * (9.642197571e-02 +
                                    z * (-5.591232568e-02 + z * (2.186295495e-02 + z * -4.054565965e-03)))))));
}
float fastAtan2(float y, float x)
{
    float ax = abs(x), ay = abs(y);
    float hi = max(ax, ay);
    if (hi == 0.0)
        return 0.0;
    float r = atanUnit(min(ax, ay) / hi);
    float a = ay > ax ? HALF_PI - r : r;
    float b = x < 0.0 ? PI - a : a;
    return y < 0.0 || (y == 0.0 && 1.0 / y < 0.0) ? -b : b;
}

// ParticleWorld::towards through constraint ci's link li (brought up to
// date first: links).
// Whether a towards since it was cleared measured by the 3D offset while
// its unfolding was asked for and not kept yet (makeLink: from −1): across
// a sharp fold (the cube's edges) that is a chord, up to 29% short of the
// way along the surface, and a join solved on it was pulled that much in
// one substep (thousands of units/s) and broke its neighbours too (a
// lattice laid over the cube's edge broke 42 joins in half a second; the
// CPU, searching at once, none). Such a measure never breaks a join, and
// one plainly wrong (a distance off its rest by more than FAR_TRUST of it,
// an angle turned more than FAR_TURN in a substep) leaves the join alone
// that substep; the search pass keeps its unfolding for the next. (Leaving
// every such join alone loosened bodies where pairs cross into new
// triangles all the time: through the hump's throat the softer lattice
// broke 12 joins, the CPU none; break.json 394 breaks, its spread 115–275.)
bool measuredFar = false;
const float FAR_TRUST = 0.05, FAR_TURN = 0.1;
// ParticleWorld::KEPT_OVER: the most a kept join's measure may sit over the
// searched way before its link is searched afresh (its path gone the long
// way round). A measure under the searched way is left: the straight line
// to the unfolded other end cutting short across the link's strip (10b).
const float KEPT_OVER = 0.002;
vec2 towards(int ci, int li, int cellA, vec2 a, int cellB, vec2 b, out vec2 turn)
{
    turn = vec2(1.0, 0.0);
    if (cellA == cellB)
        return b - a;
    Link l = constraints[ci].link[li];
    measuredFar = measuredFar || (l.kind == FAR && l.from < 0);
    return via(l, cellA, a, cellB, b, turn);
}

// Constraint ci's links brought up to date for its particles' cells now
// (from, to: each link's; -1: none), as ParticleWorld::towards does before
// measuring. A long join's (kept: its rest past longJoin) link carried
// over to its cells when it can be, searched afresh when it cannot. In one
// place: GLSL copies a function into each call, and the search's arrays
// copied into every solve weighed the whole shader down (0.9 ms a substep
// against 0.2).
void links(int ci, ivec2 first, ivec2 second, bool kept)
{
    for (int li = 0; li < 2; li++)
    {
        ivec2 cells = li == 0 ? first : second;
        if (cells.x < 0 || cells.x == cells.y)
            continue;
        Link l = constraints[ci].link[li];
        if (l.from != cells.x || l.to != cells.y)
        {
            if (!(kept && carryLink(l, cells.x, cells.y)))
                l = makeLink(cells.x, cells.y);
            constraints[ci].link[li] = l;
        }
    }
}

// Constraint ci broken (ParticleWorld::breakApart, done here): marked
// (skipped from now on), listed for the world, and a distance's resting
// angles (its arms: the order buffer's rests) marked gone with it (2: not
// a break of their own). They may be solved in this colour by another
// thread: they are only marked.
void markBroken(int ci)
{
    constraints[ci].broken = 1u;
    uint n = atomicAdd(broke, 1u);
    if (n < uint(MOST_BREAKS))
        breaks[n] = uint(ci);
    if (constraints[ci].kind == DISTANCE)
        for (int r = order[restsAt + ci]; r < order[restsAt + ci + 1]; r++)
            atomicCompSwap(constraints[order[r]].broken, 0u, 2u);
}

// A break's cost (ParticleWorld::breakApart): taken from the motion of the
// particles it held beside their shared motion (momentum kept), each seen
// in p0's chart (t1, t2: the turns from it into p1's and p2's; p2 -1:
// none). Within its colour no other thread has these particles.
void pay(float cost, int p0, int p1, bool same1, vec2 t1, int p2, bool same2, vec2 t2)
{
    if (cost <= 0.0)
        return;
    int held[3] = int[3](p0, p1, p2);
    vec2 seen[3];
    float mass[3], total = 0.0;
    vec2 momentum = vec2(0.0);
    for (int k = 0; k < 3; k++)
    {
        seen[k] = vec2(0.0);
        mass[k] = held[k] >= 0 && W(held[k]) > 0.0 ? 1.0 / W(held[k]) : 0.0;
        if (mass[k] == 0.0)
            continue;
        vec2 v = VELOCITY(held[k]);
        seen[k] = k == 0 ? v : k == 1 ? turnBack(v, t1, same1) : turnBack(v, t2, same2);
        total += mass[k];
        momentum += seen[k] * mass[k];
    }
    if (total <= 0.0)
        return;
    vec2 together = momentum * (1.0 / total); // their shared motion
    float energy = 0.0;
    for (int k = 0; k < 3; k++)
        energy += 0.5 * mass[k] * dot(seen[k] - together, seen[k] - together);
    float keep = energy > 0.0 ? sqrt(max(0.0, energy - cost) / energy) : 0.0;
    for (int k = 0; k < 3; k++)
        if (mass[k] > 0.0)
        {
            vec2 v = together + (seen[k] - together) * keep;
            v = k == 0 ? v : k == 1 ? turnBy(v, t1, same1) : turnBy(v, t2, same2);
            put(held[k], CELL(held[k]), AT(held[k]), v);
        }
}

void solveDistance(int ci, int a, int b)
{
    float wa = W(a), wb = W(b);
    float alpha = constraints[ci].compliance / (h * h);
    if (wa + wb + alpha <= 0.0)
        return;
    vec2 turn;
    bool same = CELL(a) == CELL(b);
    measuredFar = false;
    vec2 ab = towards(ci, 0, CELL(a), AT(a), CELL(b), AT(b), turn);
    float len = sqrt(ab.x * ab.x + ab.y * ab.y);
    float rest = constraints[ci].rest, stretch = breakingOf(BODY(a)).stretch;
    if (measuredFar && abs(len - rest) > FAR_TRUST * rest)
    {
        // Left alone, searched after the step — unless its body is marked
        // (stacked: markStacked): then it is solved by its 3D offset, what
        // a body stacked at one point opens out through; the mark keeps it
        // from being judged, and the shifts are capped.
        if (constraints[ci].stacked == 0u)
            return;
    }
    bool apart = len >= 1e-6; // else at one point: pushed apart along apartWay, not broken
    bool breaks = false;
    // Not judged while its body's joins read far from their rests on
    // average (Mark), as ParticleWorld::solveDistance judges it.
    bool judged = constraints[ci].stacked == 0u;
    if (stretch > 0.0 && rest > 0.0 && judged && !measuredFar && apart)
    {
        float strain = (len - rest) / rest;
        breaks = (strain > 0.0 ? strain / stretch : -strain / (COMPRESSION * stretch)) > 1.0;
        if (breaks)
            markBroken(ci);
    }
    float lambda = -(len - rest) / (wa + wb + alpha);
    constraints[ci].force = abs(lambda) / (h * h);
    vec2 nA = apart ? ab * (1.0 / len) : apartWay(a, b);
    vec2 nB = turnBy(nA, turn, same);
    shiftSlot(a, nA * (-wa * lambda));
    shiftSlot(b, nB * (wb * lambda));
    if (breaks)
        pay(breakingOf(BODY(a)).energy, a, b, same, turn, -1, true, vec2(1.0, 0.0));
}

void solveAngle(int ci, int i, int j, int k)
{
    vec2 toI, toK;
    bool sameI = CELL(i) == CELL(j), sameK = CELL(k) == CELL(j);
    measuredFar = false;
    vec2 u = towards(ci, 0, CELL(j), AT(j), CELL(i), AT(i), toI);
    vec2 w = towards(ci, 1, CELL(j), AT(j), CELL(k), AT(k), toK);
    float uu = u.x * u.x + u.y * u.y, ww = w.x * w.x + w.y * w.y;
    if (uu < 1e-10 || ww < 1e-10)
        return;
    float last = constraints[ci].last;
    float turned = fastAtan2(cross2(u, w), dot(u, w)) - last;
    turned -= turned > PI ? 2.0 * PI : turned < -PI ? -2.0 * PI : 0.0;
    if (measuredFar && abs(turned) > FAR_TURN)
    {
        // Left alone (nor unwrapped: a wrong angle would throw that off) —
        // unless its body is marked (stacked): solved by its 3D offset,
        // the mark keeping it from being judged.
        if (constraints[ci].stacked == 0u)
            return;
    }
    last += turned;
    constraints[ci].last = last;
    float error = last - constraints[ci].rest;
    // Not judged while its body's joins read far from their rests on
    // average (Mark), as ParticleWorld::solveAngle judges it.
    bool judged = constraints[ci].stacked == 0u;
    float bend = breakingOf(BODY(j)).bend;
    bool breaks = bend > 0.0 && judged && abs(error) > bend && !measuredFar;
    if (breaks)
        markBroken(ci);
    vec2 gi = perp(u) * (-1.0 / uu), gk = perp(w) * (1.0 / ww), gj = (gi + gk) * -1.0;
    float wi = W(i), wj = W(j), wk = W(k);
    float compliance = constraints[ci].compliance, damping = constraints[ci].damping;
    float stiff = wi * dot(gi, gi) + wj * dot(gj, gj) + wk * dot(gk, gk);
    float denominator = stiff + compliance / (h * h);
    if (denominator <= 0.0)
        return;
    float lambda;
    if (damping > 0.0 && compliance > 0.0)
    {
        float rate = dot(gi, turnBack(VELOCITY(i), toI, sameI)) + dot(gj, VELOCITY(j)) +
                     dot(gk, turnBack(VELOCITY(k), toK, sameK));
        float gamma = compliance * damping / h;
        lambda = -(error + gamma * h * rate) /
                 ((1.0 + gamma) * (denominator - compliance / (h * h)) + compliance / (h * h));
    }
    else
        lambda = -error / denominator;
    float limit = constraints[ci].limit;
    if (limit > 0.0)
    {
        float t = last + lambda * stiff - constraints[ci].shape;
        float over = t > limit ? t - limit : t < -limit ? t + limit : 0.0;
        if (over != 0.0 && stiff > 0.0)
            lambda -= over / stiff;
    }
    shiftSlot(i, turnBy(gi * (wi * lambda), toI, sameI));
    shiftSlot(k, turnBy(gk * (wk * lambda), toK, sameK));
    shiftSlot(j, gj * (wj * lambda));
    if (breaks)
        pay(breakingOf(BODY(i)).energy, j, i, sameI, toI, k, sameK, toK);
}

void solvePin(int ci, int a)
{
    float wa = W(a);
    if (wa <= 0.0)
        return;
    vec2 turn;
    vec2 toTarget = towards(ci, 0, CELL(a), AT(a), constraints[ci].targetCell,
                            vec2(constraints[ci].tx, constraints[ci].ty), turn);
    float distance = sqrt(toTarget.x * toTarget.x + toTarget.y * toTarget.y);
    if (distance < 1e-6)
        return;
    float lambda = -distance / (wa + constraints[ci].compliance / (h * h));
    shiftSlot(a, toTarget * (-wa * lambda / distance));
}

#ifndef MARK2
void main()
{
#ifndef MARK
    int batch = firstBatch + int(gl_WorkGroupID.x), me = int(gl_LocalInvocationID.x);
#ifdef SHARED
    int first = order[rangesAt + 2 * batch], held = order[rangesAt + 2 * batch + 1];
    for (int t = me; t < held; t += JOIN_THREADS)
    {
        int g = order[listAt + first + t];
        put(t, particles[g].cell, at(g), velocityOf(g));
        sMass[t] = particles[g].inverseMass;
        sBody[t] = particles[g].body;
    }
    barrier();
#endif
    for (int colour = 0; colour < colourCount; colour++)
    {
        int entry = 2 * (batch * colourCount + colour);
        int start = batches[entry], n = batches[entry + 1];
        for (int t = me; t < n; t += JOIN_THREADS)
        {
            int ci = order[start + t];
            if (constraints[ci].broken != 0u)
                continue; // broken, or gone with its arm: the world removes it
            int kind = constraints[ci].kind, slot = slotsAt + 3 * (start + t);
            int a = order[slot], b = order[slot + 1], c = order[slot + 2];
            if (kind == DISTANCE)
                links(ci, ivec2(CELL(a), CELL(b)), ivec2(-1), constraints[ci].rest > longJoin);
            else if (kind == ANGLE)
                links(ci, ivec2(CELL(b), CELL(a)), ivec2(CELL(b), CELL(c)), false);
            else if (kind == PIN)
                links(ci, ivec2(CELL(a), constraints[ci].targetCell), ivec2(-1), false);
            if (kind == DISTANCE)
                solveDistance(ci, order[slot], order[slot + 1]);
            else if (kind == ANGLE)
                solveAngle(ci, order[slot], order[slot + 1], order[slot + 2]);
            else if (kind == PIN)
                solvePin(ci, order[slot]);
        }
#ifdef SHARED
        memoryBarrierShared();
#else
        memoryBarrierBuffer();
#endif
        barrier();
    }
#ifdef SHARED
    for (int t = me; t < held; t += JOIN_THREADS)
        store(order[listAt + first + t], sCell[t], sAt[t], sVelocity[t]);
#endif
#else
    // Mark: the bodies' joins are not judged for breaking while they read
    // far from their rests on average (markStacked on the CPU): what a
    // body stacked at one point opens out through is not the body's
    // shape, and was broken by it. This pass measures each distance and
    // sums how far it reads into its body's scratch; Mark2 takes the mean
    // and marks. Every distance is counted: a join whose link is stale is
    // measured by its 3D chord. (Skipping those, a body stacked at one
    // point — every link stale — was never counted, so never marked, and
    // its joins were judged and broken by what it opened out through.)
    int ci = int(gl_GlobalInvocationID.x);
    if (ci >= constraintCount)
        return;
    if (constraints[ci].broken != 0u || constraints[ci].kind != DISTANCE)
        return;
    int body = max(0, particles[constraints[ci].a].body);
    if (body >= bodyCount)
        return;
    int a = constraints[ci].a, b = constraints[ci].b;
    float rest = constraints[ci].rest;
    float span = particles[a].radius + particles[b].radius;
    float should = rest >= 0.25 * span ? rest : uintBitsToFloat(bodyStacked[body]);
    if (should <= 0.0)
        return;
    // The measure without touching anything the solver uses: one cell
    // plain; the join's own link where it is the cells' now (SIDE or
    // UNFOLDED); else the 3D chord (farBetween), near enough to tell far
    // from at rest. (Making a link looks the pair up in the unfolds the
    // search keeps, and asks for it if missing: the search's queue changed,
    // and with it the steps after, by a hair: break.json, drift.json.)
    vec2 turn;
    Link l = constraints[ci].link[0];
    if (l.from != CELL(a) || l.to != CELL(b) || l.kind == FAR)
        l = Link(FAR, CELL(a), CELL(b), 1.0, 0.0, 0.0, 0.0);
    vec2 ab = CELL(a) == CELL(b) ? AT(b) - AT(a) : via(l, CELL(a), AT(a), CELL(b), AT(b), turn);
    float off = min(abs(length(ab) - should) / should, 4.0);
    atomicAdd(bodyStacked[bodyCount + body], uint(off * 65536.0));
    atomicAdd(bodyStacked[bodyCount * 2 + body], 1u);
#endif
}
#endif
)";

// Mark2: each constraint's stacked word from its body's scratch (Mark
// summed it): the mean of how far the body's distances read from what
// they should, over everything so far (the scratch is not reset: a body
// that has ever read far stays marked until its mean settles under the
// tenth — the safe side, as markStacked's per-step mean is while a body
// opens out). A body marked at a mean over a fifth is at ease once it
// has read under a tenth (hysteresis, so a body wavering about the mark
// does not flap its joins in and out of the judge): marked, it stays
// marked while the mean reads over the tenth, as markStacked does. The
// state lives in the scratch's last word per body; the constraints of a
// body write the same word alike. A thread a constraint (only its word is
// written). The sum and count are taken back to none: the mean is this
// step's, not everything so far's.
const char *MARK2_MAIN = R"(
void main()
{
    int ci = int(gl_GlobalInvocationID.x);
    if (ci >= constraintCount)
        return;
    if (constraints[ci].broken != 0u)
    {
        constraints[ci].stacked = 1u;
        return;
    }
    int body = max(0, particles[constraints[ci].a].body);
    if (body >= bodyCount)
    {
        constraints[ci].stacked = 1u;
        return;
    }
    uint count = bodyStacked[bodyCount * 2 + body];
    float mean = count > 0u ? float(bodyStacked[bodyCount + body]) / (65536.0 * float(count)) : 0.0;
    uint state = bodyStacked[bodyCount * 3 + body];
    uint now = state != 0u ? (mean > 0.1 ? 1u : 0u) : (mean > 0.2 ? 1u : 0u);
    bodyStacked[bodyCount * 3 + body] = now;
    constraints[ci].stacked = now;
}
)";

// ParticleWorld::collideWalls: a thread a particle; its touches kept.
const char *WALLS_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i >= count)
        return;
    touches[i].count = 0;
    if (particles[i].inverseMass <= 0.0 || (particles[i].mask & WALLS_BIT) == 0u)
        return;
    if (near[i].cell != particles[i].cell) // crossed into another cell's chart: ask again
        gatherWalls(i, particles[i].radius + margin());
    float radius = particles[i].radius;
    int touched = 0;
    for (int w = 0; w < near[i].count; w++)
    {
        vec2 a = vec2(near[i].w[4 * w], near[i].w[4 * w + 1]), b = vec2(near[i].w[4 * w + 2], near[i].w[4 * w + 3]);
        vec2 p = at(i);
        vec2 away = p - closest(p, a, b);
        float distance = length(away);
        if (distance >= radius)
            continue;
        vec2 normal;
        if (distance > 1e-6)
            normal = away * (1.0 / distance);
        else
        {
            // On the wall itself: out along its normal, the side it came from.
            vec2 side = perp(b - a);
            float len = length(side);
            normal = len > 0.0 ? side / len : vec2(0.0);
            if (dot(normal, velocityOf(i)) > 0.0)
                normal = normal * -1.0;
        }
        float push = radius - distance;
        float speedBefore = dot(normal, velocityOf(i));
        place(i, normal * push);
        vec2 moved = velocityOf(i) * h;
        vec2 slide = moved - normal * dot(moved, normal);
        float slideLength = length(slide);
        if (slideLength > 1e-7)
            shift(i, slide * (-min(1.0, friction * push / slideLength)));
        if (touched < MOST_TOUCHES)
        {
            touches[i].cell[touched] = particles[i].cell;
            touches[i].nx[touched] = normal.x;
            touches[i].ny[touched] = normal.y;
            touches[i].before[touched] = speedBefore;
            touched++;
        }
        else
            atomicAdd(lostTouches, 1u);
    }
    touches[i].count = touched;
}
)";

// ParticleWorld::collideParticles, a thread a particle: what each of its
// neighbours, as they stand, would do to it (its share of the push apart
// and of the closing speed taken off), summed.
const char *CONTACTS_MAIN = R"(
layout(local_size_x = 128) in;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i >= count)
        return;
    vec2 push = vec2(0.0), dv = vec2(0.0);
    int cellA = particles[i].cell;
    vec2 a = at(i), va = velocityOf(i);
    float wa = particles[i].inverseMass;
    for (int n = 0; n < neighbours[i].count; n++)
    {
        int j = neighbours[i].j[n];
        float reach = particles[i].radius + particles[j].radius;
        float wb = particles[j].inverseMass;
        vec2 turn = vec2(1.0, 0.0);
        int cellB = particles[j].cell;
        vec2 ab;
        if (cellA == cellB)
            ab = at(j) - a;
        else
        {
            Link l = neighbours[i].link[n];
            if (l.from != cellA || l.to != cellB)
            {
                l = makeLink(cellA, cellB);
                neighbours[i].link[n] = l;
            }
            ab = via(l, cellA, a, cellB, at(j), turn);
        }
        float distance = length(ab);
        if (distance >= reach)
            continue;
        vec2 nA = distance >= 1e-6 ? ab * (1.0 / distance) : apartWay(i, j);
        float overlap = (reach - distance) / (wa + wb);
        vec2 nB = turnBy(nA, turn, cellA == cellB);
        push += nA * (-wa * overlap);
        float closing = dot(va, nA) - dot(velocityOf(j), nB);
        if (closing > 0.0)
            dv -= nA * (closing * wa / (wa + wb));
    }
    deltas[i] = vec4(push, dv);
}
)";

// The substep's end, a thread a particle (each needs only its own): the
// contacts' sums applied, then the bounce (ParticleWorld::bounce, its
// touches in order), then, moveAfter set, the next substep's motion. One
// dispatch where three were (each ~6 µs of waiting, 32 times a step).
const std::string SETTLE_MAIN = MOVE_ONE + R"(
layout(local_size_x = 128) in;
uniform int moveAfter;
void main()
{
    int i = int(gl_GlobalInvocationID.x);
    if (i >= count)
        return;
    vec4 d = deltas[i];
    particles[i].vx += d.z;
    particles[i].vy += d.w;
    place(i, d.xy);
    const float SLOW = 2.0; // units/s
    for (int t = 0; t < touches[i].count; t++)
    {
        if (particles[i].cell != touches[i].cell[t])
            continue;
        vec2 normal = vec2(touches[i].nx[t], touches[i].ny[t]);
        vec2 velocity = velocityOf(i);
        float now = dot(velocity, normal), before = touches[i].before[t];
        float wanted = before < -SLOW ? -restitution * before : max(now, 0.0);
        velocity += normal * (wanted - now);
        particles[i].vx = velocity.x;
        particles[i].vy = velocity.y;
    }
    if (moveAfter != 0)
        moveOne(i);
}
)";

const std::string SEARCH_MAIN = R"(

// The search pass: a thread a request (SurfaceParticleSpace::unfold, its
// breadth first search), its answer kept (claimed slot by slot: a pair kept
// already, or claimed by another thread, is left).
// The search with its queue in the thread's own memory (fast), for the
// usual short ones (23-31 triangles on average through the hump's throat);
// 0 reached, 1 not reached, 2 ran out of room (then the long search).
const int SHORT = 96;
const int SHORT_SEEN = 128; // the short search's seen set: slots (a triangle, or -1)
int searchShort(int from, int to, out Laid found)
{
    int triangle[SHORT], cameBy[SHORT], seenSet[SHORT_SEEN];
    for (int q = 0; q < SHORT_SEEN; q++)
        seenSet[q] = -1;
    seenSet[int(uint(from) * 2654435761u & uint(SHORT_SEEN - 1))] = from;
    int size = 1;
    triangle[0] = from;
    cameBy[0] = -1;
    int reached = -1, lastSide = 0;
    for (int head = 0; head < size && reached < 0; head++)
    {
        int t = triangle[head];
        for (int k = 0; k < 3; k++)
        {
            int n = cells[t].neighbours[k];
            if (n < 0 || cells[t].twin[k] < 0)
                continue;
            uint h = uint(n) * 2654435761u;
            while (seenSet[int(h & uint(SHORT_SEEN - 1))] != -1 && seenSet[int(h & uint(SHORT_SEEN - 1))] != n)
                h++;
            if (seenSet[int(h & uint(SHORT_SEEN - 1))] == n)
                continue;
            seenSet[int(h & uint(SHORT_SEEN - 1))] = n;
            if (n == to)
            {
                reached = head;
                lastSide = k;
                break;
            }
            if (size == SHORT)
                return 2;
            triangle[size] = n;
            cameBy[size++] = head * 4 + k;
        }
    }
    if (reached < 0)
        return 1;
    int way[64];
    int steps = 0;
    way[steps++] = reached * 4 + lastSide;
    for (int e = reached; cameBy[e] >= 0; e = cameBy[e] / 4)
        way[steps++] = cameBy[e];
    Laid u = Laid(from, 1.0, 0.0, vec2(0.0));
    for (int w = steps - 1; w >= 0; w--)
    {
        int t = triangle[way[w] / 4], k = way[w] % 4;
        float c = cells[t].turnCos[k], sn = cells[t].turnSin[k];
        vec2 sh = sideShift(t, k);
        Laid next;
        next.triangle = cells[t].neighbours[k];
        next.c = u.c * c + u.s * sn;
        next.s = u.s * c - u.c * sn;
        vec2 back = vec2(-(c * sh.x + sn * sh.y), -(-sn * sh.x + c * sh.y));
        next.shift = vec2(u.c * back.x - u.s * back.y, u.s * back.x + u.c * back.y) + u.shift;
        u = next;
    }
    found = u;
    return 0;
}

// The long search, in this thread's stretch of the scratch buffer: the
// queue (each triangle and the way it was reached), then the triangles seen
// (a hash set of SEEN slots, each a triangle and the search it was seen in:
// a stamp, so the set needs no clearing), then this thread's last stamp.
// Checking each new triangle against the whole queue instead cost up to
// 512² reads from the GPU's memory, a millisecond a search.
const int SEEN = 2 * UNFOLD_MOST, STRETCH = 2 * UNFOLD_MOST + 2 * SEEN + 1;
// Whether triangle n was seen in this search (stamp); seen from now on.
bool seenBefore(int table, int stamp, int n)
{
    for (uint h = uint(n) * 2654435761u;; h++)
    {
        int slot = table + 2 * int(h & uint(SEEN - 1));
        if (scratch[slot + 1] != stamp)
        {
            scratch[slot] = n;
            scratch[slot + 1] = stamp;
            return false;
        }
        if (scratch[slot] == n)
            return true;
    }
    return true;
}
bool searchLong(int from, int to, out Laid found)
{
    int base = int(gl_GlobalInvocationID.x) * STRETCH, table = base + 2 * UNFOLD_MOST;
    int stamp = scratch[base + STRETCH - 1] + 1;
    scratch[base + STRETCH - 1] = stamp;
    int size = 1;
    scratch[base] = from;
    scratch[base + 1] = -1;
    seenBefore(table, stamp, from);
    int reached = -1, lastSide = 0;
    for (int head = 0; head < size && size < UNFOLD_MOST && reached < 0; head++)
    {
        int t = scratch[base + 2 * head];
        for (int k = 0; k < 3; k++)
        {
            int n = cells[t].neighbours[k];
            if (n < 0 || cells[t].twin[k] < 0)
                continue;
            if (seenBefore(table, stamp, n))
                continue;
            if (n == to)
            {
                reached = head;
                lastSide = k;
                break;
            }
            if (size < UNFOLD_MOST)
            {
                scratch[base + 2 * size] = n;
                scratch[base + 2 * size + 1] = head * 4 + k;
                size++;
            }
        }
    }
    if (reached < 0)
        return false;
    int way[64];
    int steps = 0;
    way[steps++] = reached * 4 + lastSide;
    for (int e = reached; scratch[base + 2 * e + 1] >= 0; e = scratch[base + 2 * e + 1] / 4)
    {
        if (steps == 64)
            return false;
        way[steps++] = scratch[base + 2 * e + 1];
    }
    Laid u = Laid(from, 1.0, 0.0, vec2(0.0));
    for (int w = steps - 1; w >= 0; w--)
    {
        int t = scratch[base + 2 * (way[w] / 4)], k = way[w] % 4;
        float c = cells[t].turnCos[k], sn = cells[t].turnSin[k];
        vec2 sh = sideShift(t, k);
        Laid next;
        next.triangle = cells[t].neighbours[k];
        next.c = u.c * c + u.s * sn;
        next.s = u.s * c - u.c * sn;
        vec2 back = vec2(-(c * sh.x + sn * sh.y), -(-sn * sh.x + c * sh.y));
        next.shift = vec2(u.c * back.x - u.s * back.y, u.s * back.x + u.c * back.y) + u.shift;
        u = next;
    }
    found = u;
    return true;
}

bool search(int from, int to, out Laid found)
{
    int result = searchShort(from, to, found);
    return result == 2 ? searchLong(from, to, found) : result == 0;
}


layout(local_size_x = 64) in;
void main()
{
    int r = int(gl_GlobalInvocationID.x);
    if (r >= min(int(requested), MOST_REQUESTS))
        return;
    int slot = request[r].x, from = kept[slot].from, to = kept[slot].to;
    Laid found;
    if (!search(from, to, found))
    {
        found = Laid(to, 0.0, 0.0, vec2(0.0));
        atomicAdd(lostLinks, 1u);
    }
    kept[slot].c = found.c;
    kept[slot].s = found.s;
    kept[slot].sx = found.shift.x;
    kept[slot].sy = found.shift.y;
    memoryBarrierBuffer();
    atomicExchange(kept[slot].ready, 1u);
}
)";

// The world's bookkeeping of breaks given back (settle): words written
// into the particles' and constraints' buffers, a thread a patch (a pair:
// the word's index, bit 31 set for the constraints', and its value). Its
// own declarations (COMMON's would name those buffers' structs).
const char *PATCH_MAIN = R"(
layout(local_size_x = 64) in;
layout(std430, binding = 1) buffer ParticleWords { uint particleWords[]; };
layout(std430, binding = 2) buffer ConstraintWords { uint constraintWords[]; };
layout(std430, binding = 18) readonly buffer Patches { uint patches[]; };
uniform int patchCount;
void main()
{
    int n = int(gl_GlobalInvocationID.x);
    if (n >= patchCount)
        return;
    uint word = patches[2 * n], value = patches[2 * n + 1];
    if ((word & 0x80000000u) != 0u)
        constraintWords[word & 0x7fffffffu] = value;
    else
        particleWords[word] = value;
}
)";

// The grab's springs (ParticleWorld::pullSprings, those the GPU takes: no
// reaction, the target still), a thread a spring (each on a particle of
// its own), before the motion.
const char *SPRINGS_MAIN = R"(
layout(local_size_x = 64) in;
struct Spring
{
    int particle, cell;
    float tx, ty, stiffness, damping, maxForce, unused;
};
layout(std430, binding = 20) readonly buffer Springs { Spring springs[]; };
void main()
{
    int n = int(gl_GlobalInvocationID.x);
    if (n >= springCount)
        return;
    int i = springs[n].particle;
    float w = particles[i].inverseMass;
    if (w <= 0.0)
        return;
    int cell = particles[i].cell, targetCell = springs[n].cell;
    vec2 p = at(i), target = vec2(springs[n].tx, springs[n].ty), turn;
    vec2 way = cell == targetCell ? target - p : via(makeLink(cell, targetCell), cell, p, targetCell, target, turn);
    vec2 velocity = velocityOf(i);
    vec2 force = way * springs[n].stiffness - velocity * springs[n].damping;
    float size = length(force);
    if (size > springs[n].maxForce)
        force *= springs[n].maxForce / size;
    velocity += force * (w * h);
    particles[i].vx = velocity.x;
    particles[i].vy = velocity.y;
}
)";

// Each constraint's last turn (angles: as last solved) gathered for the
// snapshot: 4 bytes each, not the constraint's 116.
const char *LASTS_MAIN = R"(
layout(local_size_x = 128) in;
layout(std430, binding = 19) buffer LastTurns { float lastTurns[]; };
void main()
{
    int k = int(gl_GlobalInvocationID.x);
    if (k < constraintCount)
        lastTurns[k] = uintBitsToFloat(constraintWords[k * CONSTRAINT_WORDS + LAST_WORD]);
}
)";

// The bodies drawn (BodyDrawer), a pass at a time (drawPass): 0 each
// particle's worst angle cleared, 1 each angle's share of the way to
// breaking kept at its middle particle (the largest: its bits, as shares
// are not negative), 2 the triangles: a ribbon a distance (its strain and
// its middle, walked out halfway, by its way through its link: joinWay),
// then a particle's halo and core, their rims walked
// out along the surface (go), as MapView::drawJoin and drawDisc make them;
// what is not drawn (broken, gone, or no outline) left as empty triangles.
// Laid out as they are to be seen, every outline (a selected body's: a
// wider disc under each halo), the selected bodies' triangles filled (so
// the outline shows round their edge only), every halo, then every join,
// then every core: the
// frame's triangles are drawn in order without writing depth (GlMap), so
// with each particle's halo after the joins, the halos hid them.
const std::string DRAW_MAIN =
    COMMON.substr(0, COMMON.find("layout(std430, binding = 5)")) +
    COMMON.substr(COMMON.find("vec2 corner(int t"), COMMON.find("// The step's reach") - COMMON.find("vec2 corner(int t")) +
    COMMON.substr(COMMON.find("float rayClosest"),
                  COMMON.find("// SurfaceParticleSpace::unfold's answers") - COMMON.find("float rayClosest")) + R"(
// Its own declarations, not COMMON's (its 16 storage buffers are all a
// shader may declare on NVIDIA's): the cells and particles as there, the
// constraints as words.
layout(std430, binding = 2) readonly buffer ConstraintWords { uint constraintWords[]; };
uniform int count, constraintCount, bodyCount;
const int CONSTRAINT_WORDS = )" + std::to_string(sizeof(ParticleWorld::Constraint) / 4) + R"(;
const int BROKEN_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, broken) / 4) + R"(;
const int LAST_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, last) / 4) + R"(;
vec2 at(int i) { return vec2(particles[i].px, particles[i].py); }
vec3 axisX(int cell) { return vec3(cells[cell].x[0], cells[cell].x[1], cells[cell].x[2]); }
vec3 axisY(int cell) { return vec3(cells[cell].y[0], cells[cell].y[1], cells[cell].y[2]); }
layout(local_size_x = 128) in;
layout(std430, binding = 4) readonly buffer BreakingWords { float breakingWords[]; }; // per body: stretch, bend, energy
layout(std430, binding = 22) writeonly buffer BodyVertices { vec4 vertices[]; }; // x, y, z, colour's bits
layout(std430, binding = 23) coherent buffer NodeShares { uint nodeShares[]; };
layout(std430, binding = 24) readonly buffer BodyColours { uint bodyColours[]; }; // per body: line, node, outline
layout(std430, binding = 25) readonly buffer DrawnJoins { int drawnJoins[]; }; // the distances
layout(std430, binding = 26) readonly buffer Filled { int filled[]; }; // the selected bodies' triangles, then the skins
uniform int drawPass, distanceCount, filledCount, sampling, dotCorners, coreCorners, skinShapes, skinTriangles;
uniform float ambient, tear, discShare, solidLift;
const float LAYER_LIFT = )" + std::to_string(BodyDrawer::LAYER_LIFT) + R"(;
const float FOLD_START = )" + std::to_string(Skin::FOLD_START) + R"(, FOLD_EASE = )" + std::to_string(Skin::FOLD_EASE) + R"(;
uniform vec3 eye, camRight, camUp, camBack, blood;
uniform float outlineShare, outlinePixels, calm, focal, nearZ, lift, linePixels, dotPixels, bodyLift, layerStep, haloShade, coreShare, joinShare;
const int KIND_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, kind) / 4) + R"(;
const int A_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, a) / 4) + R"(;
const int REST_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, rest) / 4) + R"(;
const int LINK_WORD = )" + std::to_string(offsetof(ParticleWorld::Constraint, link) / 4) + R"(;
const float COMPRESSION = 3.0;
int word(int k, int w) { return int(constraintWords[k * CONSTRAINT_WORDS + w]); }
float wordFloat(int k, int w) { return uintBitsToFloat(constraintWords[k * CONSTRAINT_WORDS + w]); }
// Distance k's way from a to b in a's chart, through the unfolding it keeps
// (its link: as the physics' via measures it) where that is for these two
// triangles, else the 3D offset laid into a's plane at its chord's length
// (across the cube's edge that is a quarter short: measured so, a join
// over the edge was drawn blood red at rest).
vec2 joinWay(int k, int ca, vec2 a, int cb, vec2 b, vec3 d)
{
    if (ca == cb)
        return b - a;
    int kind = word(k, LINK_WORD), from = word(k, LINK_WORD + 1), to = word(k, LINK_WORD + 2);
    float c = wordFloat(k, LINK_WORD + 3), s = wordFloat(k, LINK_WORD + 4);
    vec2 shift = vec2(wordFloat(k, LINK_WORD + 5), wordFloat(k, LINK_WORD + 6));
    if (from == ca && to == cb && kind == 2) // a shared side
    {
        vec2 q = b - shift;
        return vec2(c * q.x + s * q.y, -s * q.x + c * q.y) - a;
    }
    if (from == ca && to == cb && kind == 3) // unfolded farther
        return vec2(c * b.x - s * b.y, s * b.x + c * b.y) + shift - a;
    vec2 inPlane = vec2(dot(d, axisX(ca)), dot(d, axisY(ca)));
    float laid = length(inPlane);
    return laid > 1e-9 ? inPlane * (length(d) / laid) : inPlane;
}
float breakingOf(int body, int w) { return body >= 0 && body < bodyCount ? breakingWords[3 * body + w] : 0.0; }
float ahead(vec3 p) { return -dot(p - eye, camBack); }
vec4 colourOf(int body, int which)
{
    return body >= 0 && body < bodyCount ? unpackUnorm4x8(bodyColours[3 * body + which]) : vec4(1.0);
}
vec3 stressed(vec3 c, float share) { return mix(c, blood, clamp((share - calm) / (1.0 - calm), 0.0, 1.0)); }
float packColour(vec3 c) { return uintBitsToFloat(packUnorm4x8(vec4(c, 1.0))); }
void putVertex(int v, vec3 p, float colour) { vertices[v] = vec4(p, colour); }
void empty(int from, int n)
{
    for (int v = from; v < from + n; v++)
        vertices[v] = vec4(0.0);
}
vec3 raised(vec3 p, float units, float hairs)
{
    vec3 towards = eye - p;
    float distance = length(towards);
    return distance > 0.0 ? p + towards * (min(units + hairs * lift * distance, 0.5 * distance) / distance) : p;
}
// A disc of radius r round (cell, p): its rim's corners walked out along
// the surface, a fan of triangles from its middle.
void fan(int base, int cell, vec2 p, float r, int corners, float units, float hairs, float colour)
{
    vec3 middle = raised(position(cell, p), units, hairs), first = middle, last = middle;
    for (int k = 0; k < corners; k++)
    {
        float angle = float(k) * 6.28318530718 / float(corners);
        int c = cell;
        vec2 q = p, carry = vec2(0.0);
        go(c, q, vec2(cos(angle), sin(angle)) * r, carry);
        vec3 next = raised(position(c, q), units, hairs);
        if (k == 0)
            first = next;
        else
        {
            putVertex(base + 3 * (k - 1), middle, colour);
            putVertex(base + 3 * (k - 1) + 1, last, colour);
            putVertex(base + 3 * (k - 1) + 2, next, colour);
        }
        last = next;
    }
    putVertex(base + 3 * (corners - 1), middle, colour);
    putVertex(base + 3 * (corners - 1) + 1, last, colour);
    putVertex(base + 3 * (corners - 1) + 2, first, colour);
}
void ribbon(int n)
{
    int k = drawnJoins[n], base = 6 * dotCorners * count + 3 * filledCount + 12 * n;
    int a = word(k, A_WORD), b = word(k, A_WORD + 1);
    if (word(k, KIND_WORD) != 1 || constraintWords[k * CONSTRAINT_WORDS + BROKEN_WORD] != 0u ||
        particles[a].gone != 0u)
    {
        empty(base, 12);
        return;
    }
    int ca = particles[a].cell, cb = particles[b].cell;
    vec3 pa = position(ca, at(a)), pb = position(cb, at(b));
    vec2 way = joinWay(k, ca, at(a), cb, at(b), pb - pa);
    float rest = wordFloat(k, REST_WORD), stretch = breakingOf(particles[a].body, 0), share = 0.0;
    if (stretch > 0.0 && rest > 0.0)
    {
        float strain = (length(way) - rest) / rest;
        share = strain > 0.0 ? strain / stretch : -strain / (COMPRESSION * stretch);
    }
    float colour = packColour(stressed(colourOf(particles[a].body, 0).rgb, share));
    if (ahead(pa) <= nearZ || ahead(pb) <= nearZ || colourOf(particles[a].body, 0).a == 0.0)
    {
        empty(base, 12);
        return;
    }
    int cm = ca;
    vec2 qm = at(a), carry = vec2(0.0);
    go(cm, qm, way * 0.5, carry);
    vec3 p[3] = vec3[3](pa, position(cm, qm), pb);
    int cell[3] = int[3](ca, cm, cb);
    float r = 0.5 * (particles[a].radius + particles[b].radius), units = (bodyLift + layerStep) * r;
    vec3 left[3], right[3];
    for (int m = 0; m < 3; m++)
    {
        vec3 way = p[min(m + 1, 2)] - p[max(m - 1, 0)];
        vec3 across = cross(cross(axisX(cell[m]), axisY(cell[m])), way);
        float l = length(across);
        across = l > 0.0 ? across / l : vec3(0.0);
        float halfWidth = 0.5 * max(joinShare * r, linePixels * float(sampling) * max(ahead(p[m]), nearZ) / focal);
        left[m] = raised(p[m] + across * halfWidth, units, 1.0);
        right[m] = raised(p[m] - across * halfWidth, units, 1.0);
    }
    for (int m = 0; m < 2; m++)
    {
        putVertex(base + 6 * m, left[m], colour);
        putVertex(base + 6 * m + 1, right[m], colour);
        putVertex(base + 6 * m + 2, right[m + 1], colour);
        putVertex(base + 6 * m + 3, left[m], colour);
        putVertex(base + 6 * m + 4, right[m + 1], colour);
        putVertex(base + 6 * m + 5, left[m + 1], colour);
    }
}
void drawDisc(int i)
{
    int outline = 3 * dotCorners * i, halo = 3 * dotCorners * (count + i) + 3 * filledCount;
    int core = 6 * dotCorners * count + 3 * filledCount + 12 * distanceCount + 3 * coreCorners * i;
    int cell = particles[i].cell;
    vec3 p = position(cell, at(i));
    float distance = ahead(p);
    if (particles[i].gone != 0u || distance <= nearZ)
    {
        empty(outline, 3 * dotCorners);
        empty(halo, 3 * dotCorners);
        empty(core, 3 * coreCorners);
        return;
    }
    vec4 rim = colourOf(particles[i].body, 2);
    if (rim.a == 0.0)
        empty(outline, 3 * dotCorners);
    else
        fan(outline, cell, at(i),
            particles[i].radius + max(outlineShare * particles[i].radius, outlinePixels * float(sampling) * distance / focal),
            dotCorners, (bodyLift - layerStep) * particles[i].radius, 1.0, packColour(rim.rgb));
    if (colourOf(particles[i].body, 1).a == 0.0) // drawn solid
    {
        empty(halo, 3 * dotCorners);
        empty(core, 3 * coreCorners);
        return;
    }
    vec3 c = colourOf(particles[i].body, 1).rgb;
    float least = 0.5 * dotPixels * float(sampling) * distance / focal, radius = particles[i].radius;
    float units = bodyLift * radius;
    fan(halo, cell, at(i), max(radius, least), dotCorners, units, 1.0, packColour(c * haloShade));
    fan(core, cell, at(i), max(coreShare * radius, least), coreCorners,
        units + 2.0 * layerStep * radius, 1.0,
        packColour(stressed(c, uintBitsToFloat(nodeShares[i]))));
}
// The skins (BodyDrawer::Look::skins; SkinSheet), in filled after the
// selected bodies' triangles: per corner six words (three particles, two
// weights, its body's triangle), per body's triangle six (three particles,
// its sides' rest lengths), per triangle of a skin its shape. A body's
// triangle whole: one body, not gone, no side over tear times its rest.
float shapeSample(uint shape, int cell, vec3 p);
bool skinWhole(int t)
{
    int w = 3 * filledCount + 18 * skinShapes + 6 * t;
    int a = filled[w], b = filled[w + 1], c = filled[w + 2];
    if (particles[a].gone != 0u || particles[a].body != particles[b].body || particles[a].body != particles[c].body)
        return false;
    vec3 pa = position(particles[a].cell, at(a)), pb = position(particles[b].cell, at(b)),
         pc = position(particles[c].cell, at(c));
    return length(pb - pa) <= tear * intBitsToFloat(filled[w + 3]) && length(pc - pb) <= tear * intBitsToFloat(filled[w + 4]) &&
           length(pa - pc) <= tear * intBitsToFloat(filled[w + 5]);
}
// A chain's corner (SkinSheet::chains, after the shapes in filled; body_mesh.cpp's
// chainPoint): on the curve through its chain's particles, laid in the
// plane of its segment's first particle's chart.
vec3 chainAt(int j, int list) { int i = filled[list + j]; return position(particles[i].cell, at(i)); }
vec2 curvePoint(vec2 a, vec2 b, vec2 ta, vec2 tb, float u, out vec2 d1, out float curvature)
{
    float chord = length(b - a);
    vec2 ma = ta * chord, mb = tb * chord;
    float u2 = u * u, u3 = u2 * u;
    vec2 point = a * (2.0 * u3 - 3.0 * u2 + 1.0) + ma * (u3 - 2.0 * u2 + u) + b * (-2.0 * u3 + 3.0 * u2) + mb * (u3 - u2);
    d1 = a * (6.0 * u2 - 6.0 * u) + ma * (3.0 * u2 - 4.0 * u + 1.0) + b * (-6.0 * u2 + 6.0 * u) + mb * (3.0 * u2 - 2.0 * u);
    vec2 d2 = a * (12.0 * u - 6.0) + ma * (6.0 * u - 4.0) + b * (-12.0 * u + 6.0) + mb * (6.0 * u - 2.0);
    float speed = length(d1);
    curvature = speed > 1e-6 ? (d1.x * d2.y - d1.y * d2.x) / (speed * speed * speed) : 0.0;
    return point;
}
vec3 chainPoint(int rel)
{
    int base = 3 * filledCount + 18 * skinShapes + 6 * skinTriangles + skinShapes;
    int corner = base + rel, chain = base + filled[corner], k = filled[corner + 1];
    float u = intBitsToFloat(filled[corner + 2]), lx = intBitsToFloat(filled[corner + 3]), ly = intBitsToFloat(filled[corner + 4]);
    int list = base + filled[chain], n = filled[chain + 1], parent = filled[chain + 2];
    float hand = intBitsToFloat(filled[chain + 3]);
    int first = filled[list + k], cell = particles[first].cell;
    vec3 o = position(cell, at(first)), ax = axisX(cell), ay = axisY(cell);
    #define LOCAL(q) vec2(dot((q) - o, ax), dot((q) - o, ay))
    vec2 here = normalize(LOCAL(chainAt(k + 1, list)) - LOCAL(chainAt(k, list)));
    vec2 b = k + 1 == n - 1 ? here * intBitsToFloat(filled[chain + 10]) : LOCAL(chainAt(k + 1, list));
    vec2 ta = here;
    if (k > 0)
    {
        vec2 mid = normalize(LOCAL(chainAt(k, list)) - LOCAL(chainAt(k - 1, list))) + here;
        ta = dot(mid, mid) > 1e-8 ? normalize(mid) : here;
    }
    else if (parent >= 0)
    {
        int w = 3 * filledCount + 18 * skinShapes + 6 * parent;
        int pa = filled[w], pb = filled[w + 1], pc = filled[w + 2];
        vec2 qa = LOCAL(position(particles[pa].cell, at(pa)));
        vec2 cb = LOCAL(position(particles[pb].cell, at(pb))) - qa, cc = LOCAL(position(particles[pc].cell, at(pc))) - qa;
        vec2 rb = vec2(intBitsToFloat(filled[chain + 6]), intBitsToFloat(filled[chain + 7]));
        vec2 rc = vec2(intBitsToFloat(filled[chain + 8]), intBitsToFloat(filled[chain + 9]));
        vec2 rest = vec2(intBitsToFloat(filled[chain + 4]), intBitsToFloat(filled[chain + 5]));
        float det = rb.x * rc.y - rb.y * rc.x;
        if (abs(det) > 1e-12)
        {
            float x = (rest.x * rc.y - rest.y * rc.x) / det, y = (rb.x * rest.y - rb.y * rest.x) / det;
            vec2 now = cb * x + cc * y;
            if (dot(now, now) > 1e-12)
                ta = normalize(now);
            hand = (cb.x * cc.y - cb.y * cc.x) * det < 0.0 ? -1.0 : 1.0;
        }
    }
    vec2 tb = here;
    if (k + 1 < n - 1)
    {
        vec2 next = normalize(LOCAL(chainAt(k + 2, list)) - LOCAL(chainAt(k + 1, list)));
        vec2 mid = here + next;
        tb = dot(mid, mid) > 1e-8 ? normalize(mid) : next;
    }
    #undef LOCAL
    vec2 d1;
    float curvature;
    vec2 on = curvePoint(vec2(0.0), b, ta, tb, u, d1, curvature);
    vec2 along = normalize(d1), left = vec2(-along.y, along.x) * hand;
    float across = ly, inward = across * curvature * hand;
    if (inward > FOLD_START)
        across *= (FOLD_START + FOLD_EASE * tanh((inward - FOLD_START) / FOLD_EASE)) / inward;
    vec2 v = on + along * lx + left * across;
    return o + ax * v.x + ay * v.y;
}
// A skin's triangle as a shape sample (its shape's number in red and green,
// its light in blue, alpha 128), lit as the surface under its first corner,
// raised as a halo; empty where torn or behind the camera.
void skinTriangle(int t)
{
    int base = 6 * dotCorners * count + 3 * filledCount + 12 * distanceCount + 3 * coreCorners * count + 3 * t;
    vec3 p[3];
    bool drawn = true;
    int body = -1;
    for (int m = 0; m < 3 && drawn; m++)
    {
        int w = 3 * filledCount + 18 * t + 6 * m;
        int a = filled[w], b = filled[w + 1], c = filled[w + 2], tri = filled[w + 5];
        vec3 pa = position(particles[a].cell, at(a));
        if (tri < 0)
            p[m] = chainPoint(-1 - tri);
        else
            p[m] = pa + (position(particles[b].cell, at(b)) - pa) * intBitsToFloat(filled[w + 3]) +
                   (position(particles[c].cell, at(c)) - pa) * intBitsToFloat(filled[w + 4]);
        drawn = (tri < 0 ? particles[a].gone == 0u : skinWhole(tri)) && (m == 0 || particles[a].body == body) &&
                ahead(p[m]) > nearZ;
        body = particles[a].body;
    }
    if (!drawn)
    {
        empty(base, 3);
        return;
    }
    int a = filled[3 * filledCount + 18 * t];
    uint word = uint(filled[3 * filledCount + 18 * skinShapes + 6 * skinTriangles + t]); // its shape's number, its layer
    float shaped = shapeSample(word & 0xffffu, particles[a].cell, p[0]);
    for (int m = 0; m < 3; m++)
        putVertex(base + m, raised(p[m], solidLift * (1.0 + LAYER_LIFT * float(word >> 16)), 1.0), shaped);
}
// A shape sample (shape's number, light, 128) lit as the surface at
// (cell, p) faces the eye.
float shapeSample(uint shape, int cell, vec3 p)
{
    vec3 normal = cross(axisX(cell), axisY(cell));
    float l = length(normal), toEye = length(eye - p);
    float facing = l > 0.0 && toEye > 0.0 ? dot(normal / l, (eye - p) / toEye) : 0.0;
    float light = clamp(ambient + (1.0 - ambient) * abs(facing), 0.0, 1.0);
    return uintBitsToFloat((shape & 255u) | (((shape >> 8) & 255u) << 8) | (uint(light * 255.0 + 0.5) << 16) | (128u << 24));
}
// A particle of a body drawn solid (its node colour's alpha 0, its shape's
// number in red and green) that touches a torn triangle, or no whole one:
// a disc of the halo's size in its body's shape, after the skins' triangles.
void solidDisc(int i)
{
    int base = 6 * dotCorners * count + 3 * filledCount + 12 * distanceCount + 3 * coreCorners * count +
               3 * skinShapes + 3 * dotCorners * i;
    vec4 node = colourOf(particles[i].body, 1);
    uint flags = nodeShares[count + i];
    int cell = particles[i].cell;
    vec3 p = position(cell, at(i));
    float distance = ahead(p);
    if (particles[i].gone != 0u || node.a != 0.0 || ((flags & 2u) == 0u && (flags & 1u) != 0u) || distance <= nearZ)
    {
        empty(base, 3 * dotCorners);
        return;
    }
    uint shape = uint(node.r * 255.0 + 0.5) | (uint(node.g * 255.0 + 0.5) << 8);
    float radius = particles[i].radius;
    fan(base, cell, at(i), max(discShare * radius, 0.5 * dotPixels * float(sampling) * distance / focal), dotCorners,
        solidLift, 1.0, shapeSample(shape, cell, p));
}
// A selected body's triangle, filled in its halos' colour, lifted between
// its outline and its halos.
void fillTriangle(int t)
{
    int base = 3 * dotCorners * count + 3 * t;
    for (int c = 0; c < 3; c++)
    {
        int i = filled[3 * t + c];
        vec3 p = position(particles[i].cell, at(i));
        float colour = packColour(colourOf(particles[i].body, 1).rgb * haloShade);
        putVertex(base + c, particles[i].gone != 0u ? vec3(0.0) : raised(p, (bodyLift - 0.5 * layerStep) * particles[i].radius, 1.0), colour);
    }
}
void main()
{
    int n = int(gl_GlobalInvocationID.x);
    if (drawPass == 0)
    {
        if (n < count)
        {
            nodeShares[n] = 0u;
            nodeShares[count + n] = 0u;
        }
    }
    else if (drawPass == 2) // which particles of the bodies drawn solid touch a whole or a torn triangle
    {
        if (n < skinTriangles)
        {
            int w = 3 * filledCount + 18 * skinShapes + 6 * n;
            uint flag = skinWhole(n) ? 1u : 2u;
            for (int c = 0; c < 3; c++)
                atomicOr(nodeShares[count + filled[w + c]], flag);
        }
    }
    else if (drawPass == 1)
    {
        if (n >= constraintCount || word(n, KIND_WORD) != 2 || constraintWords[n * CONSTRAINT_WORDS + BROKEN_WORD] != 0u)
            return;
        int j = word(n, A_WORD + 1);
        float bend = breakingOf(particles[j].body, 1);
        float share = bend > 0.0 ? abs(wordFloat(n, LAST_WORD) - wordFloat(n, REST_WORD)) / bend : 0.0;
        atomicMax(nodeShares[j], floatBitsToUint(share));
    }
    else if (n < distanceCount)
        ribbon(n);
    else if (n < distanceCount + count)
        drawDisc(n - distanceCount);
    else if (n < distanceCount + count + filledCount)
        fillTriangle(n - distanceCount - count);
    else if (n < distanceCount + count + filledCount + skinShapes)
        skinTriangle(n - distanceCount - count - filledCount);
    else if (skinShapes > 0 && n < distanceCount + count + filledCount + skinShapes + count)
        solidDisc(n - distanceCount - count - filledCount - skinShapes);
}
)";
// The uniforms' names, in GpuUniforms' order (its floats first).
const char *UNIFORMS[] = {"h",          "stepTime",   "friction", "restitution", "widest",  "longJoin",
                          "count",      "buckets",    "colourCount", "bodyCount", "meetJoined", "meetList",
                          "meetApart", "apartCount", "firstBatch", "slotsAt",  "rangesAt",    "listAt",
                          "restsAt",   "constraintCount", "springCount", "meetSelf", "patchCount", "moveAfter"};
constexpr int UNIFORM_COUNT = sizeof UNIFORMS / sizeof UNIFORMS[0], FLOAT_UNIFORMS = 6;
static_assert(sizeof(GpuUniforms) == UNIFORM_COUNT * 4, "GpuUniforms: the uniforms in order, 4 bytes each");
} // namespace

// ---------------------------------------------------------------------------
// init — see the header.
// ---------------------------------------------------------------------------
bool GlDevice::init()
{
    using P = GpuPhysics::Program;
    const std::string version = "#version 430 core\n", joins = "#define JOINS\n";
    const std::pair<P, std::string> sources[] = {
        {P::MOVE, MOVE_MAIN},
        {P::JOINS, joins + "#define SHARED\n" + COMMON + JOINS_MAIN},
        {P::JOINS_BIG, joins + COMMON + JOINS_MAIN},
        {P::MARK, joins + "#define MARK\n" + COMMON + STACKED_WORDS + std::string(JOINS_MAIN)},
        {P::MARK2, joins + "#define MARK\n#define MARK2\n" + COMMON + STACKED_WORDS + std::string(JOINS_MAIN) +
                       std::string(MARK2_MAIN)},
        {P::WALLS, WALLS_MAIN},
        {P::CONTACTS, CONTACTS_MAIN},
        {P::SETTLE, SETTLE_MAIN},
        {P::PREPARE, PREPARE_MAIN},
        {P::COUNT, COUNT_MAIN},
        {P::SCAN, SCAN_MAIN},
        {P::FILING, FILING_MAIN},
        {P::GATHER, GATHER_MAIN},
        {P::GATHER_WALLS, GATHER_WALLS_MAIN},
        {P::DRAW, DRAW_MAIN},
        {P::SEARCH, SEARCH_MAIN},
        {P::PATCH, PATCH_MAIN},
        {P::SPRINGS, SPRINGS_MAIN},
        {P::LASTS, LASTS_MAIN}};
    programs.assign(GpuPhysics::PROGRAMS, 0);
    locations.assign(GpuPhysics::PROGRAMS, std::vector<int>(UNIFORM_COUNT, -1));
    held.assign(GpuPhysics::PROGRAMS, std::vector<uint32_t>(UNIFORM_COUNT, 0));
    for (const auto &[program, source] : sources)
    {
        const bool whole = program == P::JOINS || program == P::JOINS_BIG || program == P::MARK ||
                           program == P::MARK2 || program == P::PATCH ||
                           program == P::DRAW; // COMMON in, or not wanted
        programs[program] = glComputeProgram((version + (whole ? source : COMMON + source)).c_str(),
                                             GpuPhysics::programName(program));
        if (!programs[program])
            return false;
        for (int u = 0; u < UNIFORM_COUNT; u++)
            locations[program][u] = gl.GetUniformLocation(programs[program], UNIFORMS[u]);
    }
    gl.GenBuffers(GPU_BUFFERS, buffers);
    gl.GenBuffers(SLOTS, slotBuffers);
    return gl.GetError() == GL_NO_ERROR;
}

// ---------------------------------------------------------------------------
// fill, reserve, write — see GpuDevice. Each waits for the dispatches
// before to have written (a barrier).
// ---------------------------------------------------------------------------
void GlDevice::fill(GpuBuffer b, const void *data, size_t bytes)
{
    gl.MemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, buffers[b]);
    if (bytes > capacities[b] || capacities[b] == 0)
    {
        capacities[b] = std::max<size_t>(bytes, 4);
        gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(capacities[b]), nullptr, GL_DYNAMIC_DRAW);
    }
    if (bytes > 0)
        gl.BufferSubData(GL_SHADER_STORAGE_BUFFER, 0, static_cast<GLsizeiptr>(bytes), data);
}

void GlDevice::reserve(GpuBuffer b, size_t bytes)
{
    if (bytes <= capacities[b] && capacities[b] > 0)
        return;
    capacities[b] = std::max<size_t>(bytes, 4);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, buffers[b]);
    gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(capacities[b]), nullptr, GL_DYNAMIC_DRAW);
}

void GlDevice::write(GpuBuffer b, size_t offset, const void *data, size_t bytes)
{
    gl.MemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, buffers[b]);
    gl.BufferSubData(GL_SHADER_STORAGE_BUFFER, static_cast<GLintptr>(offset), static_cast<GLsizeiptr>(bytes), data);
}

// ---------------------------------------------------------------------------
// begin, dispatch, end — see GpuDevice: every buffer bound by its binding,
// the run timed (a query; not when each dispatch is timed apart: queries do
// not nest), a barrier after each dispatch.
// ---------------------------------------------------------------------------
void GlDevice::begin()
{
    for (GLuint b = 0; b < GPU_BUFFERS; b++)
        gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, b, buffers[b]);
    timer = 0;
    if (profile || !timing)
        return;
    if (freeTimers.empty())
        gl.GenQueries(1, &timer);
    else
    {
        timer = freeTimers.back();
        freeTimers.pop_back();
    }
    gl.BeginQuery(GL_TIME_ELAPSED, timer);
}

void GlDevice::dispatch(int program, size_t groups, const GpuUniforms &u)
{
    if (groups == 0)
        return;
    gl.UseProgram(programs[program]);
    uint32_t words[UNIFORM_COUNT];
    std::memcpy(words, &u, sizeof words);
    for (int k = 0; k < UNIFORM_COUNT; k++)
    {
        const int at = locations[program][k];
        if (at < 0 || held[program][k] == words[k])
            continue;
        held[program][k] = words[k];
        if (k < FLOAT_UNIFORMS)
        {
            float f;
            std::memcpy(&f, &words[k], 4);
            gl.Uniform1f(at, f);
        }
        else
            gl.Uniform1i(at, static_cast<int>(words[k]));
    }
    if (profile)
    {
        if (!profileTimer)
            gl.GenQueries(1, &profileTimer);
        gl.BeginQuery(GL_TIME_ELAPSED, profileTimer);
    }
    gl.DispatchCompute(static_cast<GLuint>(groups), 1, 1);
    gl.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT);
    if (profile)
    {
        gl.EndQuery(GL_TIME_ELAPSED);
        GLuint64 ns = 0;
        gl.GetQueryObjectui64v(profileTimer, GL_QUERY_RESULT, &ns);
        profileMs[program] += static_cast<double>(ns) * 1e-6;
        profileCount[program]++;
    }
}

void GlDevice::end()
{
    if (!timer)
        return;
    gl.EndQuery(GL_TIME_ELAPSED);
    timers.push_back(timer);
    timer = 0;
}

// ---------------------------------------------------------------------------
// copy, ready, read, drop, readNow — see GpuDevice: a slot is a buffer
// copied into, then a fence.
// ---------------------------------------------------------------------------
void GlDevice::copy(int slot, const std::vector<std::pair<GpuBuffer, size_t>> &parts)
{
    drop(slot);
    size_t total = 0;
    for (const auto &part : parts)
        total += part.second;
    gl.MemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
    gl.BindBuffer(GL_COPY_WRITE_BUFFER, slotBuffers[slot]);
    if (slotBytes[slot] != total)
    {
        gl.BufferData(GL_COPY_WRITE_BUFFER, static_cast<GLsizeiptr>(std::max<size_t>(total, 4)), nullptr,
                      GL_STREAM_READ);
        slotBytes[slot] = total;
    }
    size_t at = 0;
    for (const auto &[b, bytes] : parts)
    {
        if (bytes > 0)
        {
            gl.BindBuffer(GL_COPY_READ_BUFFER, buffers[b]);
            gl.CopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 0, static_cast<GLintptr>(at),
                                 static_cast<GLsizeiptr>(bytes));
        }
        at += bytes;
    }
    fences[slot] = gl.FenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
}

bool GlDevice::ready(int slot)
{
    if (!fences[slot])
        return false;
    const GLenum status = gl.ClientWaitSync(static_cast<GLsync>(fences[slot]), GL_SYNC_FLUSH_COMMANDS_BIT, 0);
    return status == GL_ALREADY_SIGNALED || status == GL_CONDITION_SATISFIED;
}

bool GlDevice::read(int slot, size_t offset, void *out, size_t bytes)
{
    if (!fences[slot])
        return false;
    gl.ClientWaitSync(static_cast<GLsync>(fences[slot]), GL_SYNC_FLUSH_COMMANDS_BIT, 10'000'000'000ull);
    if (bytes > 0)
    {
        gl.BindBuffer(GL_COPY_READ_BUFFER, slotBuffers[slot]);
        gl.GetBufferSubData(GL_COPY_READ_BUFFER, static_cast<GLintptr>(offset), static_cast<GLsizeiptr>(bytes), out);
    }
    return true;
}

void GlDevice::drop(int slot)
{
    if (fences[slot])
        gl.DeleteSync(static_cast<GLsync>(fences[slot]));
    fences[slot] = nullptr;
}

void GlDevice::readNow(GpuBuffer b, void *out, size_t bytes)
{
    if (bytes == 0)
        return;
    gl.MemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, buffers[b]);
    gl.GetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, static_cast<GLsizeiptr>(bytes), out);
}

void GlDevice::collectTimes(double &ms, long &runs)
{
    std::vector<unsigned> waiting;
    for (GLuint t : timers)
    {
        GLint done = 0;
        gl.GetQueryObjectiv(t, GL_QUERY_RESULT_AVAILABLE, &done);
        if (!done)
        {
            waiting.push_back(t);
            continue;
        }
        GLuint64 ns = 0;
        gl.GetQueryObjectui64v(t, GL_QUERY_RESULT, &ns);
        ms += static_cast<double>(ns) * 1e-6;
        runs++;
        freeTimers.push_back(t);
    }
    timers = waiting;
}

// ---------------------------------------------------------------------------
// draw — see the header: the camera and the look as the draw program's
// uniforms (set by name: drawn once a frame), its three passes.
// ---------------------------------------------------------------------------
bool GlDevice::draw(const BodyDrawer::Look &look, const GpuUniforms &u, int distanceCount, int filledCount,
                    const size_t threads[DRAW_PASSES])
{
    for (GpuBuffer b : {CELLS, PARTICLES, CONSTRAINTS, BODIES, BODY_VERTICES, NODE_SHARES, BODY_COLOURS,
                        DRAWN_JOINS, FILLED})
        gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, b, buffers[b]);
    const unsigned program = programs[GpuPhysics::DRAW];
    gl.UseProgram(program);
    auto i1 = [&](const char *name, int v) { gl.Uniform1i(gl.GetUniformLocation(program, name), v); };
    auto f1 = [&](const char *name, float v) { gl.Uniform1f(gl.GetUniformLocation(program, name), v); };
    auto v3 = [&](const char *name, glm::vec3 v) { gl.Uniform3f(gl.GetUniformLocation(program, name), v.x, v.y, v.z); };
    i1("count", u.count);
    i1("constraintCount", u.constraintCount);
    i1("bodyCount", u.bodyCount);
    i1("distanceCount", distanceCount);
    i1("filledCount", filledCount);
    i1("sampling", look.sampling);
    i1("dotCorners", look.dotCorners);
    i1("coreCorners", look.coreCorners);
    v3("eye", look.cam.eye);
    v3("camRight", look.cam.right);
    v3("camUp", look.cam.up);
    v3("camBack", look.cam.back);
    v3("blood", glm::vec3(look.blood.r, look.blood.g, look.blood.b) / 255.0f);
    f1("focal", look.cam.focal);
    f1("nearZ", look.cam.nearZ);
    f1("lift", look.lift);
    f1("linePixels", look.linePixels);
    f1("dotPixels", look.dotPixels);
    f1("bodyLift", look.bodyLift);
    f1("calm", look.calm);
    f1("outlineShare", look.outlineShare);
    f1("outlinePixels", look.outlinePixels);
    f1("layerStep", look.layerStep);
    f1("haloShade", look.haloShade);
    f1("coreShare", look.coreShare);
    f1("joinShare", look.joinShare);
    i1("skinShapes", look.skins ? static_cast<int>(look.skins->shapes.size()) : 0);
    i1("skinTriangles", look.skins ? static_cast<int>(look.skins->triangles.size()) : 0);
    f1("ambient", look.ambient);
    f1("tear", SkinSheet::TEAR);
    f1("discShare", look.discShare);
    f1("solidLift", look.solidLift);
    gl.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_BUFFER_UPDATE_BARRIER_BIT);
    for (int pass = 0; pass < DRAW_PASSES; pass++)
    {
        gl.UseProgram(program);
        i1("drawPass", pass);
        gl.DispatchCompute(static_cast<GLuint>((threads[pass] + 127) / 128), 1, 1);
        gl.MemoryBarrier(GL_SHADER_STORAGE_BARRIER_BIT | GL_VERTEX_ATTRIB_ARRAY_BARRIER_BIT);
    }
    return gl.GetError() == GL_NO_ERROR;
}

GlDevice::~GlDevice()
{
    for (unsigned program : programs)
        if (program)
            gl.DeleteProgram(program);
    if (buffers[0])
        gl.DeleteBuffers(GPU_BUFFERS, buffers);
    for (GLuint t : timers)
        gl.DeleteQueries(1, &t);
    for (GLuint t : freeTimers)
        gl.DeleteQueries(1, &t);
    if (profileTimer)
        gl.DeleteQueries(1, &profileTimer);
    for (int s = 0; s < SLOTS; s++)
        drop(s);
    if (slotBuffers[0])
        gl.DeleteBuffers(SLOTS, slotBuffers);
}

} // namespace mobius
