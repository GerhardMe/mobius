#include "mobius/gpu/gpu_physics.hpp"
#include "mobius/gpu/webgpu_device.hpp"
#include <cstddef>
#include <string>

namespace mobius
{
// ---------------------------------------------------------------------------
// The physics' shaders in WGSL, for WebGpuDevice: gl_device.cpp's GLSL line
// for line (see there for why each is as it is), with WGSL's differences:
// - The uniforms one struct (uni), set per dispatch.
// - What is used atomically is declared atomic everywhere (the flags, the
//   requests' count, the kept slots' owner and ready, the grid, a
//   constraint's broken), read and written with atomicLoad and atomicStore
//   where GLSL reads it plainly. A compare-and-swap is WGSL's weak one,
//   tried again while it failed spuriously (GLSL's is strong).
// - Out and inout parameters are pointers; a ternary is select or an if;
//   bitwise and logical operators are bracketed apart (WGSL's grammar).
// - Names WGSL keeps for itself renamed: from (fromT; a kept slot's: owner),
//   pass, distance, step.
// - The joins' two kinds (in shared memory or not) by which helpers are put
//   in (CELL, AT, ...), not by #define.
// - The counts' sum (scan) on 256 threads (WebGPU's least limit) where GLSL
//   has 1024: each sums a quarter as many buckets more; the same sums.
// - The bodies' drawing's look in the spare room of its uniform slot.
// Every program is this library and its entry point; WebGpuDevice keeps
// only what the entry point reaches (so a program declares only the
// buffers it uses: WebGPU limits how many).
// ---------------------------------------------------------------------------
namespace
{
std::string n(long v) { return std::to_string(v); }

const std::string LIBRARY = R"(
struct Cell
{
    corner: array<f32, 6>,
    turnCos: array<f32, 3>,
    turnSin: array<f32, 3>,
    shift: array<f32, 6>,
    twin: array<i32, 3>,
    neighbours: array<i32, 3>,
    origin: array<f32, 3>,
    x: array<f32, 3>,
    y: array<f32, 3>,
    inverseDet: f32,
    unused: array<f32, 2>,
}
struct Particle
{
    cell: i32,
    px: f32, py: f32, vx: f32, vy: f32,
    inverseMass: f32, radius: f32, drag: f32,
    body: i32,
    category: u32, mask: u32, gone: u32,
}
struct Flags
{
    broke: atomic<u32>,
    lostLinks: atomic<u32>,
    lostWalls: atomic<u32>,
    lostNeighbours: atomic<u32>,
    fastestBits: atomic<u32>,
    lostTouches: atomic<u32>,
    breaks: array<u32>, // the frame's breaks (broke of them; MOST_BREAKS kept)
}
struct Uniforms
{
    h: f32, stepTime: f32, friction: f32, restitution: f32, widest: f32, longJoin: f32,
    count: i32, buckets: i32, colourCount: i32, bodyCount: i32, meetJoined: i32, meetList: i32, meetApart: i32,
    apartCount: i32, firstBatch: i32, slotsAt: i32, rangesAt: i32, listAt: i32, restsAt: i32,
    constraintCount: i32, springCount: i32, meetSelf: i32, patchCount: i32, moveAfter: i32,
}
@group(0) @binding(0) var<storage, read> cells: array<Cell>;
@group(0) @binding(1) var<storage, read_write> particles: array<Particle>;
@group(0) @binding(5) var<storage, read_write> flags: Flags;
@group(0) @binding(6) var<storage, read_write> scratch: array<i32>; // the searches' queues, a stretch a thread
@group(1) @binding(0) var<uniform> uni: Uniforms;

const UNFOLD_MOST: i32 = )" + n(GpuPhysics::UNFOLD_MOST) + R"(;
const MOST_WALLS: i32 = )" + n(GpuPhysics::MOST_WALLS) + R"(;
const WALL_FLOATS: i32 = )" + n(4 * GpuPhysics::MOST_WALLS) + R"(;
const WALL_QUEUE: i32 = )" + n(GpuPhysics::WALL_QUEUE) + R"(;
const MOST_NEIGHBOURS: i32 = )" + n(GpuPhysics::MOST_NEIGHBOURS) + R"(;
const MOST_TOUCHES: i32 = )" + n(GpuPhysics::MOST_TOUCHES) + R"(;
const MOST_SHARED: i32 = )" + n(GpuPhysics::MOST_SHARED) + R"(;
const MOST_BREAKS: i32 = )" + n(GpuPhysics::MOST_BREAKS) + R"(;
const JOIN_THREADS: i32 = )" + n(GpuPhysics::JOIN_THREADS) + R"(;
const WALLS_BIT: u32 = 0x80000000u;

fn corner(t: i32, k: i32) -> vec2f { return vec2f(cells[t].corner[2 * k], cells[t].corner[2 * k + 1]); }
fn sideShift(t: i32, k: i32) -> vec2f { return vec2f(cells[t].shift[2 * k], cells[t].shift[2 * k + 1]); }
fn axisX(cell: i32) -> vec3f { return vec3f(cells[cell].x[0], cells[cell].x[1], cells[cell].x[2]); }
fn axisY(cell: i32) -> vec3f { return vec3f(cells[cell].y[0], cells[cell].y[1], cells[cell].y[2]); }
fn position(cell: i32, p: vec2f) -> vec3f
{
    return vec3f(cells[cell].origin[0], cells[cell].origin[1], cells[cell].origin[2]) + axisX(cell) * p.x +
           axisY(cell) * p.y;
}
fn cross2(a: vec2f, b: vec2f) -> f32 { return a.x * b.y - a.y * b.x; }
fn perp(v: vec2f) -> vec2f { return vec2f(-v.y, v.x); }
fn turnBy(v: vec2f, t: vec2f, same: bool) -> vec2f
{
    if (same) { return v; }
    return vec2f(t.x * v.x - t.y * v.y, t.y * v.x + t.x * v.y);
}
fn turnBack(v: vec2f, t: vec2f, same: bool) -> vec2f
{
    if (same) { return v; }
    return vec2f(t.x * v.x + t.y * v.y, -t.y * v.x + t.x * v.y);
}
// The step's reach beyond touching (ParticleWorld::gatherNearby).
const MARGIN_RADII: f32 = 16.0; // ParticleWorld::MARGIN_RADII
fn margin() -> f32 { return max(1.0, min(2.0 * bitcast<f32>(atomicLoad(&flags.fastestBits)) * uni.stepTime, MARGIN_RADII * uni.widest)); }
// ParticleWorld::apartWay: the way from i to j, two at one point.
fn apartWay(i: i32, j: i32) -> vec2f
{
    let GOLDEN = 2.39996323;
    let ri = sqrt(f32(i) + 1.0);
    let ti = GOLDEN * f32(i);
    let rj = sqrt(f32(j) + 1.0);
    let tj = GOLDEN * f32(j);
    return normalize(vec2f(rj * cos(tj), rj * sin(tj)) - vec2f(ri * cos(ti), ri * sin(ti)));
}
// ParticleWorld::shift's velocity: changed by v over the substep, to at
// most CORRECTION_SPEED (or its speed before, if more).
const CORRECTION_SPEED: f32 = 500.0;
fn corrected(velocity: vec2f, v: vec2f) -> vec2f
{
    let before = dot(velocity, velocity);
    let after = velocity + v * (1.0 / uni.h);
    let most = max(before, CORRECTION_SPEED * CORRECTION_SPEED);
    let now = dot(after, after);
    return select(after, after * sqrt(most / now), now > most);
}

fn rayClosest(p: vec2f, d: vec2f, a: vec2f, ab: vec2f, slack: f32) -> f32
{
    let denominator = d.x * ab.y - d.y * ab.x;
    if (abs(denominator) < 1e-12) { return -1e30; }
    let ap = a - p;
    let along = (ap.x * d.y - ap.y * d.x) / denominator;
    if (along < -slack || along > 1.0 + slack) { return -1e30; }
    return (ap.x * ab.y - ap.y * ab.x) / denominator;
}

fn walk(triangleP: ptr<function, i32>, pointP: ptr<function, vec2f>, directionP: ptr<function, vec2f>, maxDistance: f32)
{
    var triangle = *triangleP;
    var point = *pointP;
    var direction = *directionP;
    var gone = 0.0;
    var cameIn = -1;
    for (var walkStep = 0; walkStep < 8192; walkStep++)
    {
        var leave = 1e30;
        var side = -1;
        for (var round = 0; round < 2; round++)
        {
            let slack = select(1e-3, 1e-5, round == 0);
            for (var k = 0; k < 3; k++)
            {
                if (k == cameIn) { continue; }
                let a = corner(triangle, k);
                let ab = corner(triangle, (k + 1) % 3) - a;
                let outwards = direction.x * ab.y - direction.y * ab.x;
                if (outwards <= select(0.0, -slack * sqrt(ab.x * ab.x + ab.y * ab.y), round == 1)) { continue; }
                let t = rayClosest(point, direction, a, ab, slack);
                if (t >= -slack && t < leave)
                {
                    leave = max(0.0, t);
                    side = k;
                }
            }
            if (side >= 0) { break; }
        }
        if (side < 0) { break; }
        let reach = min(leave, maxDistance - gone);
        point = point + direction * reach;
        gone += reach;
        let next = cells[triangle].neighbours[side];
        if (reach < leave || gone >= maxDistance || next < 0 || cells[triangle].twin[side] < 0) { break; }
        let c = cells[triangle].turnCos[side];
        let s = cells[triangle].turnSin[side];
        point = vec2f(c * point.x - s * point.y, s * point.x + c * point.y) + sideShift(triangle, side);
        direction = vec2f(c * direction.x - s * direction.y, s * direction.x + c * direction.y);
        cameIn = cells[triangle].twin[side];
        triangle = next;
    }
    *triangleP = triangle;
    *pointP = point;
    *directionP = direction;
}

fn go(cellP: ptr<function, i32>, pP: ptr<function, vec2f>, v: vec2f, carry: ptr<function, vec2f>)
{
    let cell = *cellP;
    let p = *pP;
    let to = p + v;
    let c1 = corner(cell, 1);
    let c2 = corner(cell, 2);
    let w1 = (to.x * c2.y - to.y * c2.x) * cells[cell].inverseDet;
    let w2 = (c1.x * to.y - c1.y * to.x) * cells[cell].inverseDet;
    if (w1 > 1e-6 && w2 > 1e-6 && 1.0 - w1 - w2 > 1e-6)
    {
        *pP = to;
        return;
    }
    let len = sqrt(v.x * v.x + v.y * v.y);
    if (len <= 0.0) { return; }
    var triangle = cell;
    let start = v * (1.0 / len);
    var point = p;
    var dir = start;
    walk(&triangle, &point, &dir, len);
    if (triangle != cell)
    {
        let c = dot(start, dir);
        let s = start.x * dir.y - start.y * dir.x;
        let was = *carry;
        *carry = vec2f(c * was.x - s * was.y, s * was.x + c * was.y);
    }
    *cellP = triangle;
    *pP = point;
}

// SurfaceParticleSpace::unfold's answers, kept (see the GLSL).
struct Laid
{
    triangle: i32,
    c: f32,
    s: f32,
    shift: vec2f,
}
struct Kept
{
    owner: atomic<i32>,
    to: i32,
    ready: atomic<u32>,
    c: f32, s: f32, sx: f32, sy: f32,
}
struct Requests
{
    requested: atomic<u32>,
    request: array<vec2i>,
}
@group(0) @binding(16) var<storage, read_write> kept: array<Kept>;
@group(0) @binding(17) var<storage, read_write> requests: Requests;
const KEPT: i32 = )" + n(GpuPhysics::KEPT) + R"(;
const MOST_REQUESTS: i32 = )" + n(GpuPhysics::MOST_REQUESTS) + R"(;
const EMPTY: i32 = -1;
const DEAD: i32 = -2;
const PROBES: i32 = 32;
fn slotHash(fromT: i32, to: i32) -> u32 { return (u32(fromT) * 2654435761u) ^ (u32(to) * 2246822519u); }
// 1: kept and reached, 0: kept, not reached; -1: not kept yet (claimed and
// asked for here, or pending).
fn lookUp(fromT: i32, to: i32, found: ptr<function, Laid>) -> i32
{
    *found = Laid(to, 0.0, 0.0, vec2f(0.0));
    let hash = slotHash(fromT, to);
    for (var probe = 0; probe < PROBES; probe++)
    {
        let slot = i32((hash + u32(probe)) & u32(KEPT - 1));
        var was = atomicLoad(&kept[slot].owner);
        if (was == EMPTY)
        {
            if (atomicLoad(&requests.requested) >= u32(MOST_REQUESTS)) { return -1; }
            var swapped = atomicCompareExchangeWeak(&kept[slot].owner, EMPTY, fromT);
            while (!swapped.exchanged && swapped.old_value == EMPTY)
            {
                swapped = atomicCompareExchangeWeak(&kept[slot].owner, EMPTY, fromT);
            }
            was = swapped.old_value;
            if (was == EMPTY)
            {
                kept[slot].to = to;
                let q = atomicAdd(&requests.requested, 1u);
                if (q < u32(MOST_REQUESTS)) { requests.request[q] = vec2i(slot, 0); }
                else { kept[slot].to = DEAD; }
                return -1;
            }
        }
        if (was == fromT && kept[slot].to == to)
        {
            if (atomicLoad(&kept[slot].ready) == 0u) { return -1; }
            *found = Laid(to, kept[slot].c, kept[slot].s, vec2f(kept[slot].sx, kept[slot].sy));
            if ((*found).c != 0.0 || (*found).s != 0.0) { return 1; }
            return 0;
        }
    }
    return -1;
}

// ChartLink and SurfaceParticleSpace::link.
const SAME: i32 = 1;
const SIDE: i32 = 2;
const UNFOLDED: i32 = 3;
const FAR: i32 = 4;
struct Link
{
    kind: i32,
    fromT: i32,
    to: i32,
    c: f32, s: f32, sx: f32, sy: f32,
}
fn makeLink(fromT: i32, to: i32) -> Link
{
    var l = Link(FAR, fromT, to, 1.0, 0.0, 0.0, 0.0);
    if (fromT == to)
    {
        l.kind = SAME;
        return l;
    }
    for (var k = 0; k < 3; k++)
    {
        if (cells[fromT].neighbours[k] == to && cells[fromT].twin[k] >= 0)
        {
            let sh = sideShift(fromT, k);
            return Link(SIDE, fromT, to, cells[fromT].turnCos[k], cells[fromT].turnSin[k], sh.x, sh.y);
        }
    }
    var laid: Laid;
    let known = lookUp(fromT, to, &laid);
    if (known == 1) { return Link(UNFOLDED, fromT, to, laid.c, laid.s, laid.shift.x, laid.shift.y); }
    if (known < 0) { l.fromT = -1; } // asked for: measured as far this once
    return l;
}

// SurfaceParticleSpace::carryLink: a long join's link carried over to the
// cells it now measures between (each end having crossed into a neighbour
// at most), by composing the side it crossed onto it — the measure does not
// jump where the search's shortest way changes as an end crosses a cell.
// False if the link cannot be carried (the caller searches afresh).
fn carryLink(l: ptr<function, Link>, fromT: i32, to: i32) -> bool
{
    if ((*l).kind == FAR)
    {
        // No unfolding to carry: the 3D offset, which asks nothing of the
        // link. (A link never searched is not carried: the caller searches,
        // and the search's unfold is what a join measures by.)
        (*l).fromT = fromT;
        (*l).to = to;
        return true;
    }
    if ((*l).kind == 0 || ((*l).fromT == fromT && (*l).to == to)) { return false; } // never searched, or its own cells
    if ((*l).kind == SIDE)
    {
        // The side's way as the unfolding it is: q at turn (c, −s) q, the
        // side's shift off it.
        (*l).kind = UNFOLDED;
        let sh = vec2f(-(*l).c * (*l).sx - (*l).s * (*l).sy, (*l).s * (*l).sx - (*l).c * (*l).sy);
        (*l).s = -(*l).s;
        (*l).sx = sh.x;
        (*l).sy = sh.y;
    }
    else if ((*l).kind == SAME)
    {
        (*l).kind = UNFOLDED; // the one cell's chart into itself
        (*l).c = 1.0;
        (*l).s = 0.0;
        (*l).sx = 0.0;
        (*l).sy = 0.0;
    }
    // The side each end crossed, if its new cell is a neighbour of its old.
    var fromSide = -1;
    var toSide = -1;
    if ((*l).fromT != fromT)
    {
        for (var k = 0; k < 3; k++)
        {
            if (cells[fromT].neighbours[k] == (*l).fromT && cells[fromT].twin[k] >= 0) { fromSide = k; }
        }
    }
    if ((*l).to != to)
    {
        for (var k = 0; k < 3; k++)
        {
            if (cells[to].neighbours[k] == (*l).to && cells[to].twin[k] >= 0) { toSide = k; }
        }
    }
    if (fromSide < 0 && toSide < 0 && ((*l).fromT != fromT || (*l).to != to)) { return false; }
    (*l).fromT = fromT;
    (*l).to = to;
    if (fromSide >= 0)
    {
        // The entered cell's side composed at the end measured from: the
        // unfolding's turn turned by the side's, its shift carried along it.
        let c = cells[fromT].turnCos[fromSide];
        let s = cells[fromT].turnSin[fromSide];
        let sh = sideShift(fromT, fromSide);
        let nc = c * (*l).c + s * (*l).s;
        let ns = c * (*l).s - s * (*l).c;
        let u = vec2f((*l).sx - sh.x, (*l).sy - sh.y);
        (*l).sx = c * u.x + s * u.y;
        (*l).sy = -s * u.x + c * u.y;
        (*l).c = nc;
        (*l).s = ns;
    }
    if (toSide >= 0)
    {
        // The entered cell's side composed at the end measured to: the
        // side's turn under the unfolding's, its shift laid in first.
        let c = cells[to].turnCos[toSide];
        let s = cells[to].turnSin[toSide];
        let sh = sideShift(to, toSide);
        let nc = (*l).c * c - (*l).s * s;
        let ns = (*l).c * s + (*l).s * c;
        let laid = vec2f((*l).c * sh.x - (*l).s * sh.y, (*l).s * sh.x + (*l).c * sh.y);
        (*l).sx += laid.x;
        (*l).sy += laid.y;
        (*l).c = nc;
        (*l).s = ns;
    }
    return true;
}

// SurfaceParticleSpace::between from a link (cells different).
fn via(l: Link, cellA: i32, a: vec2f, cellB: i32, b: vec2f, turn: ptr<function, vec2f>) -> vec2f
{
    *turn = vec2f(1.0, 0.0);
    if (l.kind == SIDE)
    {
        let q = b - vec2f(l.sx, l.sy);
        *turn = vec2f(l.c, l.s);
        return vec2f(l.c * q.x + l.s * q.y, -l.s * q.x + l.c * q.y) - a;
    }
    if (l.kind == UNFOLDED)
    {
        *turn = vec2f(l.c, -l.s);
        return vec2f(l.c * b.x - l.s * b.y, l.s * b.x + l.c * b.y) + vec2f(l.sx, l.sy) - a;
    }
    // farBetween
    let ax = axisX(cellA);
    let ay = axisY(cellA);
    let bx = axisX(cellB);
    let by = axisY(cellB);
    let x = vec2f(dot(ax, bx), dot(ax, by));
    let lx = length(x);
    if (lx > 1e-6) { *turn = x * (1.0 / lx); }
    let d = position(cellB, b) - position(cellA, a);
    let inPlane = vec2f(dot(d, ax), dot(d, ay));
    let laid = length(inPlane);
    let chord = length(d);
    if (laid > 1e-9) { return inPlane * (chord / laid); }
    return inPlane;
}

fn at(i: i32) -> vec2f { return vec2f(particles[i].px, particles[i].py); }
fn velocityOf(i: i32) -> vec2f { return vec2f(particles[i].vx, particles[i].vy); }
fn store(i: i32, cell: i32, p: vec2f, velocity: vec2f)
{
    particles[i].cell = cell;
    particles[i].px = p.x;
    particles[i].py = p.y;
    particles[i].vx = velocity.x;
    particles[i].vy = velocity.y;
}
// ParticleWorld::place: moved by v, its velocity only carried along.
fn place(i: i32, v: vec2f)
{
    if (v.x == 0.0 && v.y == 0.0) { return; }
    var velocity = velocityOf(i);
    var cell = particles[i].cell;
    var p = at(i);
    go(&cell, &p, v, &velocity);
    store(i, cell, p, velocity);
}
// ParticleWorld::shift: moved by v, its velocity changed by v over the substep.
fn shift(i: i32, v: vec2f)
{
    if (v.x == 0.0 && v.y == 0.0) { return; }
    var velocity = corrected(velocityOf(i), v);
    var cell = particles[i].cell;
    var p = at(i);
    go(&cell, &p, v, &velocity);
    store(i, cell, p, velocity);
}

// The grid of ParticleWorld::gatherNearby: the counts, the starts (one
// more), the cursors, then the particles filed.
@group(0) @binding(12) var<storage, read_write> grid: array<atomic<i32>>;
fn cubeSize() -> f32 { return 2.0 * uni.widest + 2.0 * margin(); }
fn cubeOf(i: i32) -> vec3i { return vec3i(floor(position(particles[i].cell, at(i)) / cubeSize())); }
fn bucketOf(c: vec3i) -> i32
{
    let hash = (u32(c.x) * 73856093u) ^ (u32(c.y) * 19349663u) ^ (u32(c.z) * 83492791u);
    return i32(hash & u32(uni.buckets - 1));
}
fn startAt() -> i32 { return uni.buckets; }
fn cursorAt() -> i32 { return 2 * uni.buckets + 1; }
fn filedAt() -> i32 { return 3 * uni.buckets + 1; }

// Per particle: the walls within its reach, its touches this substep, its
// neighbours this step, its contacts' sum.
struct Wall
{
    ax: f32, ay: f32, bx: f32, by: f32,
    shape: i32,
}
@group(0) @binding(8) var<storage, read> walls: array<Wall>;
@group(0) @binding(9) var<storage, read> wallStart: array<i32>;
struct Near
{
    cell: i32,
    count: i32,
    w: array<f32, WALL_FLOATS>,
}
@group(0) @binding(10) var<storage, read_write> near: array<Near>;
struct Touches
{
    count: i32,
    cell: array<i32, MOST_TOUCHES>,
    nx: array<f32, MOST_TOUCHES>,
    ny: array<f32, MOST_TOUCHES>,
    before: array<f32, MOST_TOUCHES>,
}
@group(0) @binding(11) var<storage, read_write> touches: array<Touches>;
struct Neighbours
{
    count: i32,
    j: array<i32, MOST_NEIGHBOURS>,
    link: array<Link, MOST_NEIGHBOURS>,
}
@group(0) @binding(13) var<storage, read_write> neighbours: array<Neighbours>;
@group(0) @binding(14) var<storage, read_write> deltas: array<vec4f>;
@group(0) @binding(15) var<storage, read> meet: array<i32>;
// Each constraint's words, as the contacts and the snapshot read them.
@group(0) @binding(2) var<storage, read> constraintWords: array<u32>;
const CONSTRAINT_WORDS: i32 = )" + n(sizeof(ParticleWorld::Constraint) / 4) + R"(;
const BROKEN_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, broken) / 4) + R"(;
const LAST_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, last) / 4) + R"(;

fn closest(p: vec2f, a: vec2f, b: vec2f) -> vec2f
{
    let ab = b - a;
    let t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / (ab.x * ab.x + ab.y * ab.y);
    return a + ab * clamp(t, 0.0, 1.0);
}
fn toSegment(p: vec2f, a: vec2f, b: vec2f) -> f32 { return length(p - closest(p, a, b)); }

// A wall (a, b in i's chart) kept in near[i]; the list full, it takes the
// farthest one's place if it is nearer to p.
fn keepWall(i: i32, p: vec2f, found: ptr<function, i32>, lost: ptr<function, bool>, a: vec2f, b: vec2f)
{
    if (*found == MOST_WALLS)
    {
        *lost = true;
        var farthest = -1;
        var far = toSegment(p, a, b);
        for (var k = 0; k < *found; k++)
        {
            let d = toSegment(p, vec2f(near[i].w[4 * k], near[i].w[4 * k + 1]),
                              vec2f(near[i].w[4 * k + 2], near[i].w[4 * k + 3]));
            if (d > far)
            {
                far = d;
                farthest = k;
            }
        }
        if (farthest < 0) { return; }
        near[i].w[4 * farthest] = a.x;
        near[i].w[4 * farthest + 1] = a.y;
        near[i].w[4 * farthest + 2] = b.x;
        near[i].w[4 * farthest + 3] = b.y;
        return;
    }
    near[i].w[4 * *found] = a.x;
    near[i].w[4 * *found + 1] = a.y;
    near[i].w[4 * *found + 2] = b.x;
    near[i].w[4 * *found + 3] = b.y;
    *found += 1;
}

// SurfaceParticleSpace::wallsNear, into near[i].
fn gatherWalls(i: i32, reach: f32)
{
    let cell = particles[i].cell;
    let p = at(i);
    near[i].cell = cell;
    var found = 0;
    var lost = false;
    var qt: array<i32, WALL_QUEUE>;
    var qm: array<vec4f, WALL_QUEUE>; // each one's turn (c, s) and shift into p's chart
    var head = 0;
    var tail = 0;
    qt[tail] = cell;
    qm[tail] = vec4f(1.0, 0.0, 0.0, 0.0);
    tail++;
    while (head < tail)
    {
        let t = qt[head];
        let m = qm[head];
        head++;
        for (var w = wallStart[t]; w < wallStart[t + 1]; w++)
        {
            let wa = corner(t, 1) * walls[w].ax + corner(t, 2) * walls[w].ay;
            let wb = corner(t, 1) * walls[w].bx + corner(t, 2) * walls[w].by;
            let a = vec2f(m.x * wa.x - m.y * wa.y, m.y * wa.x + m.x * wa.y) + m.zw;
            let b = vec2f(m.x * wb.x - m.y * wb.y, m.y * wb.x + m.x * wb.y) + m.zw;
            if (toSegment(p, a, b) <= reach) { keepWall(i, p, &found, &lost, a, b); }
        }
        for (var k = 0; k < 3 && tail < WALL_QUEUE; k++)
        {
            let nb = cells[t].neighbours[k];
            let ka = corner(t, k);
            let kb = corner(t, (k + 1) % 3);
            let a = vec2f(m.x * ka.x - m.y * ka.y, m.y * ka.x + m.x * ka.y) + m.zw;
            let b = vec2f(m.x * kb.x - m.y * kb.y, m.y * kb.x + m.x * kb.y) + m.zw;
            if (nb < 0 || cells[t].twin[k] < 0)
            {
                if (toSegment(p, a, b) <= reach) { keepWall(i, p, &found, &lost, a, b); } // the open edge: a wall
                continue;
            }
            var seen = false;
            for (var q = 0; q < tail && !seen; q++) { seen = qt[q] == nb; }
            if (seen || toSegment(p, a, b) > reach) { continue; }
            let c = cells[t].turnCos[k];
            let s = cells[t].turnSin[k];
            let sh = sideShift(t, k);
            let back = vec2f(-(c * sh.x + s * sh.y), -(-s * sh.x + c * sh.y));
            qt[tail] = nb;
            qm[tail] = vec4f(m.x * c + m.y * s, m.y * c - m.x * s,
                             vec2f(m.x * back.x - m.y * back.y, m.y * back.x + m.x * back.y) + m.zw);
            tail++;
            if (tail == WALL_QUEUE) { lost = true; }
        }
    }
    near[i].count = found;
    if (lost) { atomicAdd(&flags.lostWalls, 1u); }
}

// ParticleWorld::meet.
fn meets(i: i32, j: i32) -> bool
{
    if ((particles[i].mask & particles[j].category) == 0u || (particles[j].mask & particles[i].category) == 0u)
    {
        return false;
    }
    let bi = particles[i].body;
    let bj = particles[j].body;
    if (bi != bj)
    {
        let lo = min(bi, bj);
        let hi = max(bi, bj);
        for (var k = 0; k < uni.apartCount; k++)
        {
            if (meet[uni.meetApart + 2 * k] == lo && meet[uni.meetApart + 2 * k + 1] == hi) { return false; }
        }
        return true;
    }
    if (bi >= 0 && bi < uni.bodyCount && meet[uni.meetSelf + bi] == 0) { return false; }
    // Joined by a distance: not, unless it broke.
    for (var k = meet[uni.meetJoined + i]; k < meet[uni.meetJoined + i + 1]; k++)
    {
        if (meet[uni.meetList + 2 * k] == j &&
            constraintWords[meet[uni.meetList + 2 * k + 1] * CONSTRAINT_WORDS + BROKEN_WORD] == 0u)
        {
            return false;
        }
    }
    return true;
}

// A particle's motion in a substep (ParticleWorld::moveParticles).
fn moveOne(i: i32)
{
    if (particles[i].inverseMass <= 0.0)
    {
        particles[i].vx = 0.0;
        particles[i].vy = 0.0;
        return;
    }
    var velocity = velocityOf(i) * exp(-particles[i].drag * uni.h);
    var cell = particles[i].cell;
    var p = at(i);
    go(&cell, &p, velocity * uni.h, &velocity);
    store(i, cell, p, velocity);
}
)";

// The step's start: the fastest speed, the buckets' counts cleared.
const std::string PREPARE_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i == 0) { atomicStore(&requests.requested, 0u); }
    if (i >= uni.count) { return; }
    for (var b = i; b < uni.buckets; b += uni.count) { atomicStore(&grid[b], 0); }
    atomicMax(&flags.fastestBits, bitcast<u32>(length(velocityOf(i))));
}
)";

const std::string COUNT_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i < uni.count) { atomicAdd(&grid[bucketOf(cubeOf(i))], 1); }
}
)";

const std::string SCAN_MAIN = R"(
const SCAN_THREADS: i32 = 256;
var<workgroup> sums: array<i32, 256>;
@compute @workgroup_size(256)
fn main(@builtin(local_invocation_id) lid: vec3u)
{
    let t = i32(lid.x);
    let chunk = uni.buckets / SCAN_THREADS;
    let base = t * chunk;
    var own = 0;
    for (var k = 0; k < chunk; k++) { own += atomicLoad(&grid[base + k]); }
    sums[t] = own;
    workgroupBarrier();
    for (var offset = 1; offset < SCAN_THREADS; offset *= 2)
    {
        var before = 0;
        if (t >= offset) { before = sums[t - offset]; }
        workgroupBarrier();
        sums[t] += before;
        workgroupBarrier();
    }
    var running = sums[t] - own;
    for (var k = 0; k < chunk; k++)
    {
        atomicStore(&grid[startAt() + base + k], running);
        atomicStore(&grid[cursorAt() + base + k], running);
        running += atomicLoad(&grid[base + k]);
    }
    if (t == SCAN_THREADS - 1) { atomicStore(&grid[startAt() + uni.buckets], sums[SCAN_THREADS - 1]); }
}
)";

const std::string FILING_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i < uni.count)
    {
        let slot = atomicAdd(&grid[cursorAt() + bucketOf(cubeOf(i))], 1);
        atomicStore(&grid[filedAt() + slot], i);
    }
}
)";

// Each particle's neighbours within reach, in index order, the nearest kept
// when there are too many; the links kept for those still near.
const std::string GATHER_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i >= uni.count) { return; }
    let m = margin();
    let cube = cubeSize();
    let here = position(particles[i].cell, at(i));
    let before = neighbours[i].count;
    var was: array<i32, MOST_NEIGHBOURS>;
    for (var k = 0; k < before; k++) { was[k] = neighbours[i].j[k]; }
    let own = vec3i(floor(here / cube));
    var found = 0;
    var lost = false;
    var gap: array<f32, MOST_NEIGHBOURS>;
    for (var dx = -1; dx <= 1; dx++)
    {
        for (var dy = -1; dy <= 1; dy++)
        {
            for (var dz = -1; dz <= 1; dz++)
            {
                let c = own + vec3i(dx, dy, dz);
                let b = bucketOf(c);
                let end = atomicLoad(&grid[startAt() + b + 1]);
                for (var k = atomicLoad(&grid[startAt() + b]); k < end; k++)
                {
                    let j = atomicLoad(&grid[filedAt() + k]);
                    if (j == i || particles[i].inverseMass + particles[j].inverseMass <= 0.0) { continue; }
                    let there = position(particles[j].cell, at(j));
                    if (any(vec3i(floor(there / cube)) != c) || !meets(i, j)) { continue; }
                    let reach = particles[i].radius + particles[j].radius + 2.0 * m;
                    let d = there - here;
                    if (d.x * d.x + d.y * d.y + d.z * d.z >= reach * reach) { continue; }
                    let g = length(d) - particles[i].radius - particles[j].radius;
                    if (found == MOST_NEIGHBOURS)
                    {
                        lost = true;
                        var farthest = 0;
                        for (var q = 1; q < found; q++)
                        {
                            if (gap[q] > gap[farthest]) { farthest = q; }
                        }
                        if (g >= gap[farthest]) { continue; }
                        for (var q = farthest; q + 1 < found; q++)
                        {
                            neighbours[i].j[q] = neighbours[i].j[q + 1];
                            gap[q] = gap[q + 1];
                        }
                        found--;
                    }
                    var slot = found;
                    found++;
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
        }
    }
    neighbours[i].count = found;
    var old: array<Link, MOST_NEIGHBOURS>;
    for (var k = 0; k < before; k++) { old[k] = neighbours[i].link[k]; }
    var o = 0;
    for (var k = 0; k < found; k++)
    {
        let j = neighbours[i].j[k];
        while (o < before && was[o] < j) { o++; }
        if (o < before && was[o] == j) { neighbours[i].link[k] = old[o]; }
        else { neighbours[i].link[k].fromT = -1; }
    }
    if (lost) { atomicAdd(&flags.lostNeighbours, 1u); }
}
)";

const std::string GATHER_WALLS_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i >= uni.count) { return; }
    if (particles[i].inverseMass > 0.0 && (particles[i].mask & WALLS_BIT) != 0u)
    {
        gatherWalls(i, particles[i].radius + margin());
    }
    else
    {
        near[i].cell = particles[i].cell;
        near[i].count = 0;
    }
}
)";

const std::string MOVE_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i < uni.count) { moveOne(i); }
}
)";

// The constraints (ParticleWorld::solve and what it calls), a workgroup a
// batch; the slots' helpers (CELL, AT, ...) put in before this.
const std::string JOINS_LIBRARY = R"(
struct Constraint
{
    kind: i32,
    a: i32, b: i32, c: i32,
    rest: f32, compliance: f32,
    targetCell: i32,
    tx: f32, ty: f32,
    last: f32, damping: f32, shape: f32, limit: f32,
    broken: atomic<u32>,
    force: f32,
    stacked: u32, // far from its rest at the step's start: not judged for breaking this step
    link: array<Link, 2>,
}
struct Breaking
{
    stretch: f32, bend: f32, energy: f32,
}
@group(0) @binding(2) var<storage, read_write> constraints: array<Constraint>;
@group(0) @binding(3) var<storage, read> order: array<i32>;
@group(0) @binding(4) var<storage, read> breaking: array<Breaking>;
@group(0) @binding(7) var<storage, read> batches: array<i32>; // per batch, per colour: start, count

const DISTANCE: i32 = 1;
const ANGLE: i32 = 2;
const PIN: i32 = 3;
const PI: f32 = 3.14159265359;
const HALF_PI: f32 = 1.57079632679;
const COMPRESSION: f32 = 3.0;

fn shiftSlot(i: i32, v: vec2f)
{
    if (v.x == 0.0 && v.y == 0.0) { return; }
    var velocity = corrected(VELOCITY(i), v);
    var cell = CELL(i);
    var p = AT(i);
    go(&cell, &p, v, &velocity);
    put(i, cell, p, velocity);
}

fn breakingOf(body: i32) -> Breaking
{
    if (body >= 0 && body < uni.bodyCount) { return breaking[body]; }
    return Breaking(0.0, 0.0, 0.0);
}

// fastAtan2 (core/fast_math.hpp).
fn atanUnit(x: f32) -> f32
{
    let z = x * x;
    return x * (9.999993356e-01 +
                z * (-3.332986080e-01 +
                     z * (1.994656576e-01 +
                          z * (-1.390862983e-01 +
                               z * (9.642197571e-02 +
                                    z * (-5.591232568e-02 + z * (2.186295495e-02 + z * -4.054565965e-03)))))));
}
fn fastAtan2(y: f32, x: f32) -> f32
{
    let ax = abs(x);
    let ay = abs(y);
    let hi = max(ax, ay);
    if (hi == 0.0) { return 0.0; }
    let r = atanUnit(min(ax, ay) / hi);
    let a = select(r, HALF_PI - r, ay > ax);
    let b = select(a, PI - a, x < 0.0);
    if (y < 0.0 || (y == 0.0 && 1.0 / y < 0.0)) { return -b; }
    return b;
}

// ParticleWorld::towards through constraint ci's link li (see the GLSL: a
// measure by the 3D offset never breaks a join, and one plainly wrong
// leaves it alone that substep).
var<private> measuredFar: bool = false;
const FAR_TRUST: f32 = 0.05;
const FAR_TURN: f32 = 0.1;
// ParticleWorld::KEPT_OVER: the most a kept join's measure may sit over the
// searched way before its link is searched afresh (its path gone the long
// way round). A measure under the searched way is left: the straight line
// to the unfolded other end cutting short across the link's strip (10b).
const KEPT_OVER: f32 = 0.002;
fn towards(ci: i32, li: i32, cellA: i32, a: vec2f, cellB: i32, b: vec2f, turn: ptr<function, vec2f>) -> vec2f
{
    *turn = vec2f(1.0, 0.0);
    if (cellA == cellB) { return b - a; }
    let l = constraints[ci].link[li];
    measuredFar = measuredFar || (l.kind == FAR && l.fromT < 0);
    return via(l, cellA, a, cellB, b, turn);
}

// Constraint ci's links brought up to date for its particles' cells now.
// A long join's (kept: its rest past uni.longJoin) link carried over to its
// cells when it can be, searched afresh when it cannot.
fn links(ci: i32, first: vec2i, second: vec2i, kept: bool, pa: vec2f, pb: vec2f)
{
    for (var li = 0; li < 2; li++)
    {
        let pair = select(second, first, li == 0);
        if (pair.x < 0 || pair.x == pair.y) { continue; }
        var l = constraints[ci].link[li];
        if (l.fromT != pair.x || l.to != pair.y)
        {
            if (!(kept && carryLink(&l, pair.x, pair.y))) { l = makeLink(pair.x, pair.y); }
            constraints[ci].link[li] = l;
        }
        if (kept && li == 0)
        {
            // The kept measure checked against the searched way (makeLink's
            // unfold kept between searches): sitting over it past KEPT_OVER
            // of the rest is the link's path gone the long way round, and
            // the measure is searched afresh there and then. Here, not in
            // solveDistance: a branch in the measure's arithmetic changes
            // what the compiler makes of it, and the timelines of scenes
            // with no long joins drift by a hair.
            var turnK: vec2f;
            let lenK = length(via(l, pair.x, pa, pair.y, pb, &turnK));
            let fresh = makeLink(pair.x, pair.y);
            if (fresh.fromT >= 0)
            {
                var turnS: vec2f;
                let lenS = length(via(fresh, pair.x, pa, pair.y, pb, &turnS));
                if (lenK > lenS + constraints[ci].rest * KEPT_OVER) { constraints[ci].link[li] = fresh; }
            }
        }
    }
}

// Constraint ci broken (ParticleWorld::breakApart, done here).
fn markBroken(ci: i32)
{
    atomicStore(&constraints[ci].broken, 1u);
    let q = atomicAdd(&flags.broke, 1u);
    if (q < u32(MOST_BREAKS)) { flags.breaks[q] = u32(ci); }
    if (constraints[ci].kind == DISTANCE)
    {
        for (var r = order[uni.restsAt + ci]; r < order[uni.restsAt + ci + 1]; r++)
        {
            var swapped = atomicCompareExchangeWeak(&constraints[order[r]].broken, 0u, 2u);
            while (!swapped.exchanged && swapped.old_value == 0u)
            {
                swapped = atomicCompareExchangeWeak(&constraints[order[r]].broken, 0u, 2u);
            }
        }
    }
}

// A break's cost, taken from the motion of the particles it held beside
// their shared motion.
fn pay(cost: f32, p0: i32, p1: i32, same1: bool, t1: vec2f, p2: i32, same2: bool, t2: vec2f)
{
    if (cost <= 0.0) { return; }
    let held = array<i32, 3>(p0, p1, p2);
    var seen: array<vec2f, 3>;
    var mass: array<f32, 3>;
    var total = 0.0;
    var momentum = vec2f(0.0);
    for (var k = 0; k < 3; k++)
    {
        seen[k] = vec2f(0.0);
        mass[k] = 0.0;
        if (held[k] >= 0 && W(held[k]) > 0.0) { mass[k] = 1.0 / W(held[k]); }
        if (mass[k] == 0.0) { continue; }
        let v = VELOCITY(held[k]);
        if (k == 0) { seen[k] = v; }
        else if (k == 1) { seen[k] = turnBack(v, t1, same1); }
        else { seen[k] = turnBack(v, t2, same2); }
        total += mass[k];
        momentum += seen[k] * mass[k];
    }
    if (total <= 0.0) { return; }
    let together = momentum * (1.0 / total);
    var energy = 0.0;
    for (var k = 0; k < 3; k++) { energy += 0.5 * mass[k] * dot(seen[k] - together, seen[k] - together); }
    var keep = 0.0;
    if (energy > 0.0) { keep = sqrt(max(0.0, energy - cost) / energy); }
    for (var k = 0; k < 3; k++)
    {
        if (mass[k] > 0.0)
        {
            var v = together + (seen[k] - together) * keep;
            if (k == 1) { v = turnBy(v, t1, same1); }
            else if (k == 2) { v = turnBy(v, t2, same2); }
            put(held[k], CELL(held[k]), AT(held[k]), v);
        }
    }
}

fn solveDistance(ci: i32, a: i32, b: i32)
{
    let wa = W(a);
    let wb = W(b);
    let alpha = constraints[ci].compliance / (uni.h * uni.h);
    if (wa + wb + alpha <= 0.0) { return; }
    var turn: vec2f;
    let same = CELL(a) == CELL(b);
    measuredFar = false;
    var ab = towards(ci, 0, CELL(a), AT(a), CELL(b), AT(b), &turn);
    var len = sqrt(ab.x * ab.x + ab.y * ab.y);
    let rest = constraints[ci].rest;
    let stretch = breakingOf(BODY(a)).stretch;
    if (measuredFar && abs(len - rest) > FAR_TRUST * rest)
    {
        // Left alone, searched after the step — unless its body is marked
        // (stacked: markStacked): then it is solved by its 3D offset, what
        // a body stacked at one point opens out through; the mark keeps it
        // from being judged, and the shifts are capped.
        if (constraints[ci].stacked == 0u) { return; }
    }
    let apart = len >= 1e-6; // else at one point: pushed apart along apartWay, not broken
    var breaks = false;
    // Not judged while its body's joins read far from their rests on
    // average (Mark), as ParticleWorld::solveDistance judges it.
    let judged = constraints[ci].stacked == 0u;
    if (stretch > 0.0 && rest > 0.0 && judged && !measuredFar && apart)
    {
        let strain = (len - rest) / rest;
        breaks = select(-strain / (COMPRESSION * stretch), strain / stretch, strain > 0.0) > 1.0;
        if (breaks) { markBroken(ci); }
    }
    let lambda = -(len - rest) / (wa + wb + alpha);
    constraints[ci].force = abs(lambda) / (uni.h * uni.h);
    let nA = select(apartWay(a, b), ab * (1.0 / len), apart);
    let nB = turnBy(nA, turn, same);
    shiftSlot(a, nA * (-wa * lambda));
    shiftSlot(b, nB * (wb * lambda));
    if (breaks) { pay(breakingOf(BODY(a)).energy, a, b, same, turn, -1, true, vec2f(1.0, 0.0)); }
}

fn solveAngle(ci: i32, i: i32, j: i32, k: i32)
{
    var toI: vec2f;
    var toK: vec2f;
    let sameI = CELL(i) == CELL(j);
    let sameK = CELL(k) == CELL(j);
    measuredFar = false;
    let u = towards(ci, 0, CELL(j), AT(j), CELL(i), AT(i), &toI);
    let w = towards(ci, 1, CELL(j), AT(j), CELL(k), AT(k), &toK);
    let uu = u.x * u.x + u.y * u.y;
    let ww = w.x * w.x + w.y * w.y;
    if (uu < 1e-10 || ww < 1e-10) { return; }
    var last = constraints[ci].last;
    var turned = fastAtan2(cross2(u, w), dot(u, w)) - last;
    if (turned > PI) { turned -= 2.0 * PI; }
    else if (turned < -PI) { turned -= -2.0 * PI; }
    if (measuredFar && abs(turned) > FAR_TURN)
    {
        // Left alone (nor unwrapped: a wrong angle would throw that off) —
        // unless its body is marked (stacked): solved by its 3D offset,
        // the mark keeping it from being judged.
        if (constraints[ci].stacked == 0u) { return; }
    }
    last += turned;
    constraints[ci].last = last;
    let error = last - constraints[ci].rest;
    // Not judged while its body's joins read far from their rests on
    // average (Mark), as ParticleWorld::solveAngle judges it.
    let judged = constraints[ci].stacked == 0u;
    let bend = breakingOf(BODY(j)).bend;
    let breaks = bend > 0.0 && judged && abs(error) > bend && !measuredFar;
    if (breaks) { markBroken(ci); }
    let gi = perp(u) * (-1.0 / uu);
    let gk = perp(w) * (1.0 / ww);
    let gj = (gi + gk) * -1.0;
    let wi = W(i);
    let wj = W(j);
    let wk = W(k);
    let compliance = constraints[ci].compliance;
    let damping = constraints[ci].damping;
    let stiff = wi * dot(gi, gi) + wj * dot(gj, gj) + wk * dot(gk, gk);
    let denominator = stiff + compliance / (uni.h * uni.h);
    if (denominator <= 0.0) { return; }
    var lambda: f32;
    if (damping > 0.0 && compliance > 0.0)
    {
        let rate = dot(gi, turnBack(VELOCITY(i), toI, sameI)) + dot(gj, VELOCITY(j)) +
                   dot(gk, turnBack(VELOCITY(k), toK, sameK));
        let gamma = compliance * damping / uni.h;
        lambda = -(error + gamma * uni.h * rate) /
                 ((1.0 + gamma) * (denominator - compliance / (uni.h * uni.h)) + compliance / (uni.h * uni.h));
    }
    else { lambda = -error / denominator; }
    let limit = constraints[ci].limit;
    if (limit > 0.0)
    {
        let t = last + lambda * stiff - constraints[ci].shape;
        var over = 0.0;
        if (t > limit) { over = t - limit; }
        else if (t < -limit) { over = t + limit; }
        if (over != 0.0 && stiff > 0.0) { lambda -= over / stiff; }
    }
    shiftSlot(i, turnBy(gi * (wi * lambda), toI, sameI));
    shiftSlot(k, turnBy(gk * (wk * lambda), toK, sameK));
    shiftSlot(j, gj * (wj * lambda));
    if (breaks) { pay(breakingOf(BODY(i)).energy, j, i, sameI, toI, k, sameK, toK); }
}

fn solvePin(ci: i32, a: i32)
{
    let wa = W(a);
    if (wa <= 0.0) { return; }
    var turn: vec2f;
    let toTarget = towards(ci, 0, CELL(a), AT(a), constraints[ci].targetCell,
                           vec2f(constraints[ci].tx, constraints[ci].ty), &turn);
    let dist = sqrt(toTarget.x * toTarget.x + toTarget.y * toTarget.y);
    if (dist < 1e-6) { return; }
    let lambda = -dist / (wa + constraints[ci].compliance / (uni.h * uni.h));
    shiftSlot(a, toTarget * (-wa * lambda / dist));
}

// A colour's constraints, a thread each.
fn solveColour(batch: i32, colour: i32, me: i32)
{
    let entry = 2 * (batch * uni.colourCount + colour);
    let start = batches[entry];
    let count = batches[entry + 1];
    for (var t = me; t < count; t += JOIN_THREADS)
    {
        let ci = order[start + t];
        if (atomicLoad(&constraints[ci].broken) != 0u) { continue; } // broken, or gone with its arm
        let kind = constraints[ci].kind;
        let slot = uni.slotsAt + 3 * (start + t);
        let a = order[slot];
        let b = order[slot + 1];
        let c = order[slot + 2];
        if (kind == DISTANCE)
        {
            links(ci, vec2i(CELL(a), CELL(b)), vec2i(-1), constraints[ci].rest > uni.longJoin && uni.longJoin > 0.0, AT(a), AT(b));
        }
        else if (kind == ANGLE) { links(ci, vec2i(CELL(b), CELL(a)), vec2i(CELL(b), CELL(c)), false, AT(a), AT(b)); }
        else if (kind == PIN) { links(ci, vec2i(CELL(a), constraints[ci].targetCell), vec2i(-1), false, AT(a), AT(b)); }
        if (kind == DISTANCE) { solveDistance(ci, a, b); }
        else if (kind == ANGLE) { solveAngle(ci, a, b, c); }
        else if (kind == PIN) { solvePin(ci, a); }
    }
}
)";

// The slots in the workgroup's shared memory.
const std::string JOINS_SHARED = R"(
var<workgroup> sCell: array<i32, MOST_SHARED>;
var<workgroup> sAt: array<vec2f, MOST_SHARED>;
var<workgroup> sVelocity: array<vec2f, MOST_SHARED>;
var<workgroup> sMass: array<f32, MOST_SHARED>; // 1 / mass
var<workgroup> sBody: array<i32, MOST_SHARED>;
fn CELL(i: i32) -> i32 { return sCell[i]; }
fn AT(i: i32) -> vec2f { return sAt[i]; }
fn VELOCITY(i: i32) -> vec2f { return sVelocity[i]; }
fn W(i: i32) -> f32 { return sMass[i]; }
fn BODY(i: i32) -> i32 { return sBody[i]; }
fn put(i: i32, cell: i32, p: vec2f, velocity: vec2f)
{
    sCell[i] = cell;
    sAt[i] = p;
    sVelocity[i] = velocity;
}
@compute @workgroup_size(JOIN_THREADS)
fn main(@builtin(workgroup_id) wid: vec3u, @builtin(local_invocation_id) lid: vec3u)
{
    let batch = uni.firstBatch + i32(wid.x);
    let me = i32(lid.x);
    let first = order[uni.rangesAt + 2 * batch];
    let held = order[uni.rangesAt + 2 * batch + 1];
    for (var t = me; t < held; t += JOIN_THREADS)
    {
        let g = order[uni.listAt + first + t];
        put(t, particles[g].cell, at(g), velocityOf(g));
        sMass[t] = particles[g].inverseMass;
        sBody[t] = particles[g].body;
    }
    workgroupBarrier();
    for (var colour = 0; colour < uni.colourCount; colour++)
    {
        solveColour(batch, colour, me);
        workgroupBarrier();
    }
    for (var t = me; t < held; t += JOIN_THREADS) { store(order[uni.listAt + first + t], sCell[t], sAt[t], sVelocity[t]); }
}
)";

// The slots the particles' indices (a batch too big for shared memory).
const std::string JOINS_BIG = R"(
fn CELL(i: i32) -> i32 { return particles[i].cell; }
fn AT(i: i32) -> vec2f { return at(i); }
fn VELOCITY(i: i32) -> vec2f { return velocityOf(i); }
fn W(i: i32) -> f32 { return particles[i].inverseMass; }
fn BODY(i: i32) -> i32 { return particles[i].body; }
fn put(i: i32, cell: i32, p: vec2f, velocity: vec2f) { store(i, cell, p, velocity); }
@compute @workgroup_size(JOIN_THREADS)
fn main(@builtin(workgroup_id) wid: vec3u, @builtin(local_invocation_id) lid: vec3u)
{
    let batch = uni.firstBatch + i32(wid.x);
    let me = i32(lid.x);
    for (var colour = 0; colour < uni.colourCount; colour++)
    {
        solveColour(batch, colour, me);
        storageBarrier();
    }
}
)";

// The bodies' mark scratch (GLSL's STACKED_WORDS): per body its ordinary
// rest (the CPU gives it), then the sum and count of how far its distances
// read from what they should, then the mark itself.
const std::string STACKED_WORDS = R"(
@group(0) @binding(21) var<storage, read_write> bodyStacked: array<atomic<u32>>;
)";

// Mark (GLSL's JOINS_MAIN under MARK): each distance measured (a stale
// link by its 3D chord) and how far it reads from what it should summed
// into its body's scratch; Mark2 takes the mean and marks.
const std::string MARK_SLOTS = R"(
fn CELL(i: i32) -> i32 { return particles[i].cell; }
fn AT(i: i32) -> vec2f { return at(i); }
fn VELOCITY(i: i32) -> vec2f { return velocityOf(i); }
fn W(i: i32) -> f32 { return particles[i].inverseMass; }
fn BODY(i: i32) -> i32 { return particles[i].body; }
fn put(i: i32, cell: i32, p: vec2f, velocity: vec2f) { store(i, cell, p, velocity); }
)";
const std::string MARK_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let ci = i32(gid.x);
    if (ci >= uni.constraintCount) { return; }
    if (atomicLoad(&constraints[ci].broken) != 0u) { return; }
    if (constraints[ci].kind != DISTANCE) { return; }
    let body = max(0, particles[constraints[ci].a].body);
    if (body >= uni.bodyCount) { return; }
    let a = constraints[ci].a;
    let b = constraints[ci].b;
    let rest = constraints[ci].rest;
    let span = particles[a].radius + particles[b].radius;
    let should = select(bitcast<f32>(atomicLoad(&bodyStacked[body])), rest, rest >= 0.25 * span);
    if (should <= 0.0) { return; }
    // The measure without touching anything the solver uses: one cell
    // plain; the join's own link where it is the cells' now (SIDE or
    // UNFOLDED); else the 3D chord (farBetween), near enough to tell far
    // from at rest (making a link would ask the search for it: GLSL's Mark).
    var turn: vec2f;
    var l = constraints[ci].link[0];
    if (l.fromT != CELL(a) || l.to != CELL(b) || l.kind == FAR) { l = Link(FAR, CELL(a), CELL(b), 1.0, 0.0, 0.0, 0.0); }
    var ab = AT(b) - AT(a);
    if (CELL(a) != CELL(b)) { ab = via(l, CELL(a), AT(a), CELL(b), AT(b), &turn); }
    let off = min(abs(length(ab) - should) / should, 4.0);
    atomicAdd(&bodyStacked[uni.bodyCount + body], u32(off * 65536.0));
    atomicAdd(&bodyStacked[uni.bodyCount * 2 + body], 1u);
}
)";

// Mark2 (GLSL's MARK2_MAIN): each constraint's stacked word from its body's
// mean, with the hysteresis markStacked has (marked over a fifth, at ease
// under a tenth).
const std::string MARK2_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let ci = i32(gid.x);
    if (ci >= uni.constraintCount) { return; }
    if (atomicLoad(&constraints[ci].broken) != 0u)
    {
        constraints[ci].stacked = 1u;
        return;
    }
    let body = max(0, particles[constraints[ci].a].body);
    if (body >= uni.bodyCount)
    {
        constraints[ci].stacked = 1u;
        return;
    }
    let count = atomicLoad(&bodyStacked[uni.bodyCount * 2 + body]);
    var mean = 0.0;
    if (count > 0u) { mean = f32(atomicLoad(&bodyStacked[uni.bodyCount + body])) / (65536.0 * f32(count)); }
    let state = atomicLoad(&bodyStacked[uni.bodyCount * 3 + body]);
    var now = 0u;
    if (state != 0u) { now = select(0u, 1u, mean > 0.1); }
    else { now = select(0u, 1u, mean > 0.2); }
    atomicStore(&bodyStacked[uni.bodyCount * 3 + body], now);
    constraints[ci].stacked = now;
}
)";

// ParticleWorld::collideWalls: a thread a particle; its touches kept.
const std::string WALLS_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i >= uni.count) { return; }
    touches[i].count = 0;
    if (particles[i].inverseMass <= 0.0 || (particles[i].mask & WALLS_BIT) == 0u) { return; }
    if (near[i].cell != particles[i].cell) { gatherWalls(i, particles[i].radius + margin()); } // another chart: ask again
    let radius = particles[i].radius;
    var touched = 0;
    for (var w = 0; w < near[i].count; w++)
    {
        let a = vec2f(near[i].w[4 * w], near[i].w[4 * w + 1]);
        let b = vec2f(near[i].w[4 * w + 2], near[i].w[4 * w + 3]);
        let p = at(i);
        let away = p - closest(p, a, b);
        let dist = length(away);
        if (dist >= radius) { continue; }
        var normal: vec2f;
        if (dist > 1e-6) { normal = away * (1.0 / dist); }
        else
        {
            // On the wall itself: out along its normal, the side it came from.
            let side = perp(b - a);
            let len = length(side);
            normal = vec2f(0.0);
            if (len > 0.0) { normal = side / len; }
            if (dot(normal, velocityOf(i)) > 0.0) { normal = normal * -1.0; }
        }
        let push = radius - dist;
        let speedBefore = dot(normal, velocityOf(i));
        place(i, normal * push);
        let moved = velocityOf(i) * uni.h;
        let slide = moved - normal * dot(moved, normal);
        let slideLength = length(slide);
        if (slideLength > 1e-7) { shift(i, slide * (-min(1.0, uni.friction * push / slideLength))); }
        if (touched < MOST_TOUCHES)
        {
            touches[i].cell[touched] = particles[i].cell;
            touches[i].nx[touched] = normal.x;
            touches[i].ny[touched] = normal.y;
            touches[i].before[touched] = speedBefore;
            touched++;
        }
        else { atomicAdd(&flags.lostTouches, 1u); }
    }
    touches[i].count = touched;
}
)";

// ParticleWorld::collideParticles, a thread a particle, summed.
const std::string CONTACTS_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i >= uni.count) { return; }
    var push = vec2f(0.0);
    var dv = vec2f(0.0);
    let cellA = particles[i].cell;
    let a = at(i);
    let va = velocityOf(i);
    let wa = particles[i].inverseMass;
    for (var k = 0; k < neighbours[i].count; k++)
    {
        let j = neighbours[i].j[k];
        let reach = particles[i].radius + particles[j].radius;
        let wb = particles[j].inverseMass;
        var turn = vec2f(1.0, 0.0);
        let cellB = particles[j].cell;
        var ab: vec2f;
        if (cellA == cellB) { ab = at(j) - a; }
        else
        {
            var l = neighbours[i].link[k];
            if (l.fromT != cellA || l.to != cellB)
            {
                l = makeLink(cellA, cellB);
                neighbours[i].link[k] = l;
            }
            ab = via(l, cellA, a, cellB, at(j), &turn);
        }
        let dist = length(ab);
        if (dist >= reach) { continue; }
        let nA = select(apartWay(i, j), ab * (1.0 / dist), dist >= 1e-6);
        let overlap = (reach - dist) / (wa + wb);
        let nB = turnBy(nA, turn, cellA == cellB);
        push += nA * (-wa * overlap);
        let closing = dot(va, nA) - dot(velocityOf(j), nB);
        if (closing > 0.0) { dv -= nA * (closing * wa / (wa + wb)); }
    }
    deltas[i] = vec4f(push, dv);
}
)";

// The substep's end: the contacts' sums, the bounce, then (moveAfter) the
// next substep's motion.
const std::string SETTLE_MAIN = R"(
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let i = i32(gid.x);
    if (i >= uni.count) { return; }
    let d = deltas[i];
    particles[i].vx += d.z;
    particles[i].vy += d.w;
    place(i, d.xy);
    let SLOW = 2.0; // units/s
    for (var t = 0; t < touches[i].count; t++)
    {
        if (particles[i].cell != touches[i].cell[t]) { continue; }
        let normal = vec2f(touches[i].nx[t], touches[i].ny[t]);
        var velocity = velocityOf(i);
        let now = dot(velocity, normal);
        let before = touches[i].before[t];
        var wanted = max(now, 0.0);
        if (before < -SLOW) { wanted = -uni.restitution * before; }
        velocity += normal * (wanted - now);
        particles[i].vx = velocity.x;
        particles[i].vy = velocity.y;
    }
    if (uni.moveAfter != 0) { moveOne(i); }
}
)";

// The search pass: a thread a request (SurfaceParticleSpace::unfold).
const std::string SEARCH_MAIN = R"(
const SHORT: i32 = 96;
const SHORT_SEEN: i32 = 128;
fn laidAlong(fromT: i32, steps: i32, way: ptr<function, array<i32, 64>>, triangleOf: ptr<function, array<i32, 96>>, inScratch: bool, base: i32) -> Laid
{
    var u = Laid(fromT, 1.0, 0.0, vec2f(0.0));
    for (var w = steps - 1; w >= 0; w--)
    {
        var t: i32;
        if (inScratch) { t = scratch[base + 2 * ((*way)[w] / 4)]; }
        else { t = (*triangleOf)[(*way)[w] / 4]; }
        let k = (*way)[w] % 4;
        let c = cells[t].turnCos[k];
        let sn = cells[t].turnSin[k];
        let sh = sideShift(t, k);
        var next: Laid;
        next.triangle = cells[t].neighbours[k];
        next.c = u.c * c + u.s * sn;
        next.s = u.s * c - u.c * sn;
        let back = vec2f(-(c * sh.x + sn * sh.y), -(-sn * sh.x + c * sh.y));
        next.shift = vec2f(u.c * back.x - u.s * back.y, u.s * back.x + u.c * back.y) + u.shift;
        u = next;
    }
    return u;
}

// The short search, its queue in the thread's own memory: 0 reached, 1 not
// reached, 2 ran out of room.
fn searchShort(fromT: i32, to: i32, found: ptr<function, Laid>) -> i32
{
    var triangle: array<i32, 96>;
    var cameBy: array<i32, 96>;
    var seenSet: array<i32, 128>;
    for (var q = 0; q < SHORT_SEEN; q++) { seenSet[q] = -1; }
    seenSet[i32((u32(fromT) * 2654435761u) & u32(SHORT_SEEN - 1))] = fromT;
    var size = 1;
    triangle[0] = fromT;
    cameBy[0] = -1;
    var reached = -1;
    var lastSide = 0;
    for (var head = 0; head < size && reached < 0; head++)
    {
        let t = triangle[head];
        for (var k = 0; k < 3; k++)
        {
            let nb = cells[t].neighbours[k];
            if (nb < 0 || cells[t].twin[k] < 0) { continue; }
            var hh = u32(nb) * 2654435761u;
            loop
            {
                let q = i32(hh & u32(SHORT_SEEN - 1));
                if (seenSet[q] != -1 && seenSet[q] != nb) { hh++; }
                else { break; }
            }
            let q = i32(hh & u32(SHORT_SEEN - 1));
            if (seenSet[q] == nb) { continue; }
            seenSet[q] = nb;
            if (nb == to)
            {
                reached = head;
                lastSide = k;
                break;
            }
            if (size == SHORT) { return 2; }
            triangle[size] = nb;
            cameBy[size] = head * 4 + k;
            size++;
        }
    }
    if (reached < 0) { return 1; }
    var way: array<i32, 64>;
    var steps = 0;
    way[steps] = reached * 4 + lastSide;
    steps++;
    for (var e = reached; cameBy[e] >= 0; e = cameBy[e] / 4)
    {
        way[steps] = cameBy[e];
        steps++;
    }
    *found = laidAlong(fromT, steps, &way, &triangle, false, 0);
    return 0;
}

// The long search, in this thread's stretch of the scratch buffer.
const SEEN: i32 = 2 * UNFOLD_MOST;
const STRETCH: i32 = 2 * UNFOLD_MOST + 2 * SEEN + 1;
fn seenBefore(table: i32, stamp: i32, nb: i32) -> bool
{
    var hh = u32(nb) * 2654435761u;
    var seen = false;
    loop
    {
        let slot = table + 2 * i32(hh & u32(SEEN - 1));
        if (scratch[slot + 1] != stamp)
        {
            scratch[slot] = nb;
            scratch[slot + 1] = stamp;
            break;
        }
        if (scratch[slot] == nb)
        {
            seen = true;
            break;
        }
        hh++;
    }
    return seen;
}
fn searchLong(thread: i32, fromT: i32, to: i32, found: ptr<function, Laid>) -> bool
{
    let base = thread * STRETCH;
    let table = base + 2 * UNFOLD_MOST;
    let stamp = scratch[base + STRETCH - 1] + 1;
    scratch[base + STRETCH - 1] = stamp;
    var size = 1;
    scratch[base] = fromT;
    scratch[base + 1] = -1;
    seenBefore(table, stamp, fromT);
    var reached = -1;
    var lastSide = 0;
    for (var head = 0; head < size && size < UNFOLD_MOST && reached < 0; head++)
    {
        let t = scratch[base + 2 * head];
        for (var k = 0; k < 3; k++)
        {
            let nb = cells[t].neighbours[k];
            if (nb < 0 || cells[t].twin[k] < 0) { continue; }
            if (seenBefore(table, stamp, nb)) { continue; }
            if (nb == to)
            {
                reached = head;
                lastSide = k;
                break;
            }
            if (size < UNFOLD_MOST)
            {
                scratch[base + 2 * size] = nb;
                scratch[base + 2 * size + 1] = head * 4 + k;
                size++;
            }
        }
    }
    if (reached < 0) { return false; }
    var way: array<i32, 64>;
    var steps = 0;
    way[steps] = reached * 4 + lastSide;
    steps++;
    for (var e = reached; scratch[base + 2 * e + 1] >= 0; e = scratch[base + 2 * e + 1] / 4)
    {
        if (steps == 64) { return false; }
        way[steps] = scratch[base + 2 * e + 1];
        steps++;
    }
    var none: array<i32, 96>;
    *found = laidAlong(fromT, steps, &way, &none, true, base);
    return true;
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let r = i32(gid.x);
    if (r >= min(i32(atomicLoad(&requests.requested)), MOST_REQUESTS)) { return; }
    let slot = requests.request[r].x;
    let fromT = atomicLoad(&kept[slot].owner);
    let to = kept[slot].to;
    var found: Laid;
    var result = searchShort(fromT, to, &found);
    var reached = result == 0;
    if (result == 2) { reached = searchLong(r, fromT, to, &found); }
    if (!reached)
    {
        found = Laid(to, 0.0, 0.0, vec2f(0.0));
        atomicAdd(&flags.lostLinks, 1u);
    }
    kept[slot].c = found.c;
    kept[slot].s = found.s;
    kept[slot].sx = found.shift.x;
    kept[slot].sy = found.shift.y;
    atomicStore(&kept[slot].ready, 1u);
}
)";

// The world's bookkeeping of breaks given back (settle): words written,
// a thread a patch.
const std::string PATCH_MAIN = R"(
@group(0) @binding(1) var<storage, read_write> particleWords: array<u32>;
@group(0) @binding(2) var<storage, read_write> constraintWordsToWrite: array<u32>;
@group(0) @binding(18) var<storage, read> patches: array<u32>;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let q = i32(gid.x);
    if (q >= uni.patchCount) { return; }
    let word = patches[2 * q];
    let value = patches[2 * q + 1];
    if ((word & 0x80000000u) != 0u) { constraintWordsToWrite[word & 0x7fffffffu] = value; }
    else { particleWords[word] = value; }
}
)";

// The grab's springs, a thread a spring, before the motion.
const std::string SPRINGS_MAIN = R"(
struct Spring
{
    particle: i32, cell: i32,
    tx: f32, ty: f32, stiffness: f32, damping: f32, maxForce: f32, unused: f32,
}
@group(0) @binding(20) var<storage, read> springs: array<Spring>;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let q = i32(gid.x);
    if (q >= uni.springCount) { return; }
    let i = springs[q].particle;
    let w = particles[i].inverseMass;
    if (w <= 0.0) { return; }
    let cell = particles[i].cell;
    let targetCell = springs[q].cell;
    let p = at(i);
    let goal = vec2f(springs[q].tx, springs[q].ty);
    var turn: vec2f;
    var way = goal - p;
    if (cell != targetCell) { way = via(makeLink(cell, targetCell), cell, p, targetCell, goal, &turn); }
    var velocity = velocityOf(i);
    var force = way * springs[q].stiffness - velocity * springs[q].damping;
    let size = length(force);
    if (size > springs[q].maxForce) { force *= springs[q].maxForce / size; }
    velocity += force * (w * uni.h);
    particles[i].vx = velocity.x;
    particles[i].vy = velocity.y;
}
)";

// Each constraint's last turn gathered for the snapshot.
const std::string LASTS_MAIN = R"(
@group(0) @binding(19) var<storage, read_write> lastTurns: array<f32>;
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let k = i32(gid.x);
    if (k < uni.constraintCount) { lastTurns[k] = bitcast<f32>(constraintWords[k * CONSTRAINT_WORDS + LAST_WORD]); }
}
)";

// The bodies drawn (BodyDrawer), a pass at a time (look.drawPass): the
// GLSL's line for line (gl_device.cpp: what each pass does and why). The
// look in the uniform slot (DrawLook: the uniforms, then the draw's).
const std::string DRAW_MAIN = R"(
struct DrawLook
{
    h: f32, stepTime: f32, friction: f32, restitution: f32, widest: f32,
    count: i32, buckets: i32, colourCount: i32, bodyCount: i32, meetJoined: i32, meetList: i32, meetApart: i32,
    apartCount: i32, firstBatch: i32, slotsAt: i32, rangesAt: i32, listAt: i32, restsAt: i32,
    constraintCount: i32, springCount: i32, meetSelf: i32, patchCount: i32, moveAfter: i32, unused: i32,
    drawPass: i32, distanceCount: i32, filledCount: i32, sampling: i32, dotCorners: i32, coreCorners: i32,
    eyeX: f32, eyeY: f32, eyeZ: f32, rightX: f32, rightY: f32, rightZ: f32,
    upX: f32, upY: f32, upZ: f32, backX: f32, backY: f32, backZ: f32,
    bloodR: f32, bloodG: f32, bloodB: f32,
    outlineShare: f32, outlinePixels: f32, calm: f32, focal: f32, nearZ: f32, lift: f32, linePixels: f32,
    dotPixels: f32, bodyLift: f32, layerStep: f32, haloShade: f32, coreShare: f32, joinShare: f32,
    skinShapes: i32, skinTriangles: i32, ambient: f32, tear: f32, discShare: f32, solidLift: f32,
}
@group(1) @binding(0) var<uniform> look: DrawLook;
@group(0) @binding(4) var<storage, read> breakingWords: array<f32>; // per body: stretch, bend, energy
@group(0) @binding(22) var<storage, read_write> vertices: array<vec4f>; // x, y, z, colour's bits
@group(0) @binding(23) var<storage, read_write> nodeShares: array<atomic<u32>>;
@group(0) @binding(24) var<storage, read> bodyColours: array<u32>; // per body: line, node, outline
@group(0) @binding(25) var<storage, read> drawnJoins: array<i32>; // the distances
@group(0) @binding(26) var<storage, read> filled: array<i32>; // the selected bodies' triangles, then the skins
const KIND_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, kind) / 4) + R"(;
const A_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, a) / 4) + R"(;
const REST_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, rest) / 4) + R"(;
const LINK_WORD: i32 = )" + n(offsetof(ParticleWorld::Constraint, link) / 4) + R"(;
const DRAW_COMPRESSION: f32 = 3.0;
const FOLD_START: f32 = )" + std::to_string(Skin::FOLD_START) + R"(;
const LAYER_LIFT: f32 = )" + std::to_string(BodyDrawer::LAYER_LIFT) + R"(;
const FOLD_EASE: f32 = )" + std::to_string(Skin::FOLD_EASE) + R"(;
fn eye() -> vec3f { return vec3f(look.eyeX, look.eyeY, look.eyeZ); }
fn camBack() -> vec3f { return vec3f(look.backX, look.backY, look.backZ); }
fn word(k: i32, w: i32) -> i32 { return i32(constraintWords[k * CONSTRAINT_WORDS + w]); }
fn wordFloat(k: i32, w: i32) -> f32 { return bitcast<f32>(constraintWords[k * CONSTRAINT_WORDS + w]); }
// Distance k's way from a to b in a's chart, through the unfolding it keeps.
fn joinWay(k: i32, ca: i32, a: vec2f, cb: i32, b: vec2f, d: vec3f) -> vec2f
{
    if (ca == cb) { return b - a; }
    let kind = word(k, LINK_WORD);
    let fromT = word(k, LINK_WORD + 1);
    let to = word(k, LINK_WORD + 2);
    let c = wordFloat(k, LINK_WORD + 3);
    let s = wordFloat(k, LINK_WORD + 4);
    let sh = vec2f(wordFloat(k, LINK_WORD + 5), wordFloat(k, LINK_WORD + 6));
    if (fromT == ca && to == cb && kind == 2) // a shared side
    {
        let q = b - sh;
        return vec2f(c * q.x + s * q.y, -s * q.x + c * q.y) - a;
    }
    if (fromT == ca && to == cb && kind == 3) { return vec2f(c * b.x - s * b.y, s * b.x + c * b.y) + sh - a; } // unfolded
    let inPlane = vec2f(dot(d, axisX(ca)), dot(d, axisY(ca)));
    let laid = length(inPlane);
    if (laid > 1e-9) { return inPlane * (length(d) / laid); }
    return inPlane;
}
fn breakingOf(body: i32, w: i32) -> f32
{
    if (body >= 0 && body < look.bodyCount) { return breakingWords[3 * body + w]; }
    return 0.0;
}
fn ahead(p: vec3f) -> f32 { return -dot(p - eye(), camBack()); }
fn colourOf(body: i32, which: i32) -> vec4f
{
    if (body >= 0 && body < look.bodyCount) { return unpack4x8unorm(bodyColours[3 * body + which]); }
    return vec4f(1.0);
}
fn stressed(c: vec3f, share: f32) -> vec3f
{
    return mix(c, vec3f(look.bloodR, look.bloodG, look.bloodB), clamp((share - look.calm) / (1.0 - look.calm), 0.0, 1.0));
}
fn packColour(c: vec3f) -> f32 { return bitcast<f32>(pack4x8unorm(vec4f(c, 1.0))); }
fn putVertex(v: i32, p: vec3f, colour: f32) { vertices[v] = vec4f(p, colour); }
fn empty(start: i32, count: i32)
{
    for (var v = start; v < start + count; v++) { vertices[v] = vec4f(0.0); }
}
fn raised(p: vec3f, units: f32, hairs: f32) -> vec3f
{
    let towards = eye() - p;
    let dist = length(towards);
    if (dist > 0.0) { return p + towards * (min(units + hairs * look.lift * dist, 0.5 * dist) / dist); }
    return p;
}
// A disc of radius r round (cell, p): its rim's corners walked out along
// the surface, a fan of triangles from its middle.
fn fan(base: i32, cell: i32, p: vec2f, r: f32, corners: i32, units: f32, hairs: f32, colour: f32)
{
    let middle = raised(position(cell, p), units, hairs);
    var first = middle;
    var last = middle;
    for (var k = 0; k < corners; k++)
    {
        let angle = f32(k) * 6.28318530718 / f32(corners);
        var c = cell;
        var q = p;
        var carry = vec2f(0.0);
        go(&c, &q, vec2f(cos(angle), sin(angle)) * r, &carry);
        let next = raised(position(c, q), units, hairs);
        if (k == 0) { first = next; }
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
fn ribbon(q: i32)
{
    let k = drawnJoins[q];
    let base = 6 * look.dotCorners * look.count + 3 * look.filledCount + 12 * q;
    let a = word(k, A_WORD);
    let b = word(k, A_WORD + 1);
    if (word(k, KIND_WORD) != 1 || constraintWords[k * CONSTRAINT_WORDS + BROKEN_WORD] != 0u || particles[a].gone != 0u)
    {
        empty(base, 12);
        return;
    }
    let ca = particles[a].cell;
    let cb = particles[b].cell;
    let pa = position(ca, at(a));
    let pb = position(cb, at(b));
    let way = joinWay(k, ca, at(a), cb, at(b), pb - pa);
    let rest = wordFloat(k, REST_WORD);
    let stretch = breakingOf(particles[a].body, 0);
    var share = 0.0;
    if (stretch > 0.0 && rest > 0.0)
    {
        let strain = (length(way) - rest) / rest;
        share = select(-strain / (DRAW_COMPRESSION * stretch), strain / stretch, strain > 0.0);
    }
    let colour = packColour(stressed(colourOf(particles[a].body, 0).rgb, share));
    if (ahead(pa) <= look.nearZ || ahead(pb) <= look.nearZ || colourOf(particles[a].body, 0).a == 0.0)
    {
        empty(base, 12);
        return;
    }
    var cm = ca;
    var qm = at(a);
    var carry = vec2f(0.0);
    go(&cm, &qm, way * 0.5, &carry);
    var p = array<vec3f, 3>(pa, position(cm, qm), pb);
    var cell = array<i32, 3>(ca, cm, cb);
    let r = 0.5 * (particles[a].radius + particles[b].radius);
    let units = (look.bodyLift + look.layerStep) * r;
    var left: array<vec3f, 3>;
    var right: array<vec3f, 3>;
    for (var m = 0; m < 3; m++)
    {
        let along = p[min(m + 1, 2)] - p[max(m - 1, 0)];
        var across = cross(cross(axisX(cell[m]), axisY(cell[m])), along);
        let l = length(across);
        if (l > 0.0) { across = across / l; } else { across = vec3f(0.0); }
        let halfWidth = 0.5 * max(look.joinShare * r, look.linePixels * f32(look.sampling) * max(ahead(p[m]), look.nearZ) / look.focal);
        left[m] = raised(p[m] + across * halfWidth, units, 1.0);
        right[m] = raised(p[m] - across * halfWidth, units, 1.0);
    }
    for (var m = 0; m < 2; m++)
    {
        putVertex(base + 6 * m, left[m], colour);
        putVertex(base + 6 * m + 1, right[m], colour);
        putVertex(base + 6 * m + 2, right[m + 1], colour);
        putVertex(base + 6 * m + 3, left[m], colour);
        putVertex(base + 6 * m + 4, right[m + 1], colour);
        putVertex(base + 6 * m + 5, left[m + 1], colour);
    }
}
fn drawDisc(i: i32)
{
    let outline = 3 * look.dotCorners * i;
    let halo = 3 * look.dotCorners * (look.count + i) + 3 * look.filledCount;
    let core = 6 * look.dotCorners * look.count + 3 * look.filledCount + 12 * look.distanceCount + 3 * look.coreCorners * i;
    let cell = particles[i].cell;
    let p = position(cell, at(i));
    let dist = ahead(p);
    if (particles[i].gone != 0u || dist <= look.nearZ)
    {
        empty(outline, 3 * look.dotCorners);
        empty(halo, 3 * look.dotCorners);
        empty(core, 3 * look.coreCorners);
        return;
    }
    let rim = colourOf(particles[i].body, 2);
    if (rim.a == 0.0) { empty(outline, 3 * look.dotCorners); }
    else
    {
        fan(outline, cell, at(i),
            particles[i].radius + max(look.outlineShare * particles[i].radius, look.outlinePixels * f32(look.sampling) * dist / look.focal),
            look.dotCorners, (look.bodyLift - look.layerStep) * particles[i].radius, 1.0, packColour(rim.rgb));
    }
    if (colourOf(particles[i].body, 1).a == 0.0) // drawn solid
    {
        empty(halo, 3 * look.dotCorners);
        empty(core, 3 * look.coreCorners);
        return;
    }
    let c = colourOf(particles[i].body, 1).rgb;
    let least = 0.5 * look.dotPixels * f32(look.sampling) * dist / look.focal;
    let radius = particles[i].radius;
    let units = look.bodyLift * radius;
    fan(halo, cell, at(i), max(radius, least), look.dotCorners, units, 1.0, packColour(c * look.haloShade));
    fan(core, cell, at(i), max(look.coreShare * radius, least), look.coreCorners, units + 2.0 * look.layerStep * radius, 1.0,
        packColour(stressed(c, bitcast<f32>(atomicLoad(&nodeShares[i])))));
}
// A selected body's triangle, filled in its halos' colour.
fn fillTriangle(t: i32)
{
    let base = 3 * look.dotCorners * look.count + 3 * t;
    for (var c = 0; c < 3; c++)
    {
        let i = filled[3 * t + c];
        let p = position(particles[i].cell, at(i));
        let colour = packColour(colourOf(particles[i].body, 1).rgb * look.haloShade);
        var spot = vec3f(0.0);
        if (particles[i].gone == 0u) { spot = raised(p, (look.bodyLift - 0.5 * look.layerStep) * particles[i].radius, 1.0); }
        putVertex(base + c, spot, colour);
    }
}
// The skins (gl_device.cpp's skinWhole, skinTriangle).
fn skinWhole(t: i32) -> bool
{
    let w = 3 * look.filledCount + 18 * look.skinShapes + 6 * t;
    let a = filled[w];
    let b = filled[w + 1];
    let c = filled[w + 2];
    if (particles[a].gone != 0u || particles[a].body != particles[b].body || particles[a].body != particles[c].body)
    {
        return false;
    }
    let pa = position(particles[a].cell, at(a));
    let pb = position(particles[b].cell, at(b));
    let pc = position(particles[c].cell, at(c));
    return length(pb - pa) <= look.tear * bitcast<f32>(filled[w + 3]) &&
           length(pc - pb) <= look.tear * bitcast<f32>(filled[w + 4]) &&
           length(pa - pc) <= look.tear * bitcast<f32>(filled[w + 5]);
}
// A chain's corner (gl_device.cpp's chainPoint).
fn chainAt(j: i32, list: i32) -> vec3f
{
    let i = filled[list + j];
    return position(particles[i].cell, at(i));
}
fn laidIn(q: vec3f, o: vec3f, ax: vec3f, ay: vec3f) -> vec2f { return vec2f(dot(q - o, ax), dot(q - o, ay)); }
fn curvePoint(a: vec2f, b: vec2f, ta: vec2f, tb: vec2f, u: f32, d1: ptr<function, vec2f>, curvature: ptr<function, f32>) -> vec2f
{
    let chord = length(b - a);
    let ma = ta * chord;
    let mb = tb * chord;
    let u2 = u * u;
    let u3 = u2 * u;
    let point = a * (2.0 * u3 - 3.0 * u2 + 1.0) + ma * (u3 - 2.0 * u2 + u) + b * (-2.0 * u3 + 3.0 * u2) + mb * (u3 - u2);
    *d1 = a * (6.0 * u2 - 6.0 * u) + ma * (3.0 * u2 - 4.0 * u + 1.0) + b * (-6.0 * u2 + 6.0 * u) + mb * (3.0 * u2 - 2.0 * u);
    let d2 = a * (12.0 * u - 6.0) + ma * (6.0 * u - 4.0) + b * (-12.0 * u + 6.0) + mb * (6.0 * u - 2.0);
    let speed = length(*d1);
    *curvature = 0.0;
    if (speed > 1e-6) { *curvature = ((*d1).x * d2.y - (*d1).y * d2.x) / (speed * speed * speed); }
    return point;
}
fn chainPoint(rel: i32) -> vec3f
{
    let base = 3 * look.filledCount + 18 * look.skinShapes + 6 * look.skinTriangles + look.skinShapes;
    let corner = base + rel;
    let chain = base + filled[corner];
    let k = filled[corner + 1];
    let u = bitcast<f32>(filled[corner + 2]);
    let lx = bitcast<f32>(filled[corner + 3]);
    let ly = bitcast<f32>(filled[corner + 4]);
    let list = base + filled[chain];
    let n = filled[chain + 1];
    let parent = filled[chain + 2];
    var hand = bitcast<f32>(filled[chain + 3]);
    let first = filled[list + k];
    let cell = particles[first].cell;
    let o = position(cell, at(first));
    let ax = axisX(cell);
    let ay = axisY(cell);
    let here = normalize(laidIn(chainAt(k + 1, list), o, ax, ay) - laidIn(chainAt(k, list), o, ax, ay));
    var b = laidIn(chainAt(k + 1, list), o, ax, ay);
    if (k + 1 == n - 1) { b = here * bitcast<f32>(filled[chain + 10]); }
    var ta = here;
    if (k > 0)
    {
        let mid = normalize(laidIn(chainAt(k, list), o, ax, ay) - laidIn(chainAt(k - 1, list), o, ax, ay)) + here;
        if (dot(mid, mid) > 1e-8) { ta = normalize(mid); }
    }
    else if (parent >= 0)
    {
        let w = 3 * look.filledCount + 18 * look.skinShapes + 6 * parent;
        let pa = filled[w];
        let pb = filled[w + 1];
        let pc = filled[w + 2];
        let qa = laidIn(position(particles[pa].cell, at(pa)), o, ax, ay);
        let cb = laidIn(position(particles[pb].cell, at(pb)), o, ax, ay) - qa;
        let cc = laidIn(position(particles[pc].cell, at(pc)), o, ax, ay) - qa;
        let rb = vec2f(bitcast<f32>(filled[chain + 6]), bitcast<f32>(filled[chain + 7]));
        let rc = vec2f(bitcast<f32>(filled[chain + 8]), bitcast<f32>(filled[chain + 9]));
        let rest = vec2f(bitcast<f32>(filled[chain + 4]), bitcast<f32>(filled[chain + 5]));
        let det = rb.x * rc.y - rb.y * rc.x;
        if (abs(det) > 1e-12)
        {
            let x = (rest.x * rc.y - rest.y * rc.x) / det;
            let y = (rb.x * rest.y - rb.y * rest.x) / det;
            let now = cb * x + cc * y;
            if (dot(now, now) > 1e-12) { ta = normalize(now); }
            hand = select(1.0, -1.0, (cb.x * cc.y - cb.y * cc.x) * det < 0.0);
        }
    }
    var tb = here;
    if (k + 1 < n - 1)
    {
        let next = normalize(laidIn(chainAt(k + 2, list), o, ax, ay) - laidIn(chainAt(k + 1, list), o, ax, ay));
        let mid = here + next;
        tb = next;
        if (dot(mid, mid) > 1e-8) { tb = normalize(mid); }
    }
    var d1 = vec2f(0.0);
    var curvature = 0.0;
    let on = curvePoint(vec2f(0.0), b, ta, tb, u, &d1, &curvature);
    let along = normalize(d1);
    let left = vec2f(-along.y, along.x) * hand;
    var across = ly;
    let inward = across * curvature * hand;
    if (inward > FOLD_START) { across *= (FOLD_START + FOLD_EASE * tanh((inward - FOLD_START) / FOLD_EASE)) / inward; }
    let v = on + along * lx + left * across;
    return o + ax * v.x + ay * v.y;
}
fn skinTriangle(t: i32)
{
    let base = 6 * look.dotCorners * look.count + 3 * look.filledCount + 12 * look.distanceCount +
               3 * look.coreCorners * look.count + 3 * t;
    var p: array<vec3f, 3>;
    var drawn = true;
    var body = -1;
    for (var m = 0; m < 3 && drawn; m++)
    {
        let w = 3 * look.filledCount + 18 * t + 6 * m;
        let a = filled[w];
        let b = filled[w + 1];
        let c = filled[w + 2];
        let tri = filled[w + 5];
        let pa = position(particles[a].cell, at(a));
        var whole = false;
        if (tri < 0)
        {
            p[m] = chainPoint(-1 - tri);
            whole = particles[a].gone == 0u;
        }
        else
        {
            p[m] = pa + (position(particles[b].cell, at(b)) - pa) * bitcast<f32>(filled[w + 3]) +
                   (position(particles[c].cell, at(c)) - pa) * bitcast<f32>(filled[w + 4]);
            whole = skinWhole(tri);
        }
        drawn = whole && (m == 0 || particles[a].body == body) && ahead(p[m]) > look.nearZ;
        body = particles[a].body;
    }
    if (!drawn)
    {
        empty(base, 3);
        return;
    }
    let a = filled[3 * look.filledCount + 18 * t];
    let word = u32(filled[3 * look.filledCount + 18 * look.skinShapes + 6 * look.skinTriangles + t]); // shape, layer
    let shaped = shapeSample(word & 0xffffu, particles[a].cell, p[0]);
    let lift = look.solidLift * (1.0 + LAYER_LIFT * f32(word >> 16u));
    for (var m = 0; m < 3; m++) { putVertex(base + m, raised(p[m], lift, 1.0), shaped); }
}
// gl_device.cpp's shapeSample, solidDisc.
fn shapeSample(shape: u32, cell: i32, p: vec3f) -> f32
{
    let normal = cross(axisX(cell), axisY(cell));
    let l = length(normal);
    let toEye = length(eye() - p);
    var facing = 0.0;
    if (l > 0.0 && toEye > 0.0) { facing = dot(normal / l, (eye() - p) / toEye); }
    let light = clamp(look.ambient + (1.0 - look.ambient) * abs(facing), 0.0, 1.0);
    return bitcast<f32>((shape & 255u) | (((shape >> 8u) & 255u) << 8u) | (u32(light * 255.0 + 0.5) << 16u) | (128u << 24u));
}
fn solidDisc(i: i32)
{
    let base = 6 * look.dotCorners * look.count + 3 * look.filledCount + 12 * look.distanceCount +
               3 * look.coreCorners * look.count + 3 * look.skinShapes + 3 * look.dotCorners * i;
    let node = colourOf(particles[i].body, 1);
    let flags = atomicLoad(&nodeShares[look.count + i]);
    let cell = particles[i].cell;
    let p = position(cell, at(i));
    let dist = ahead(p);
    if (particles[i].gone != 0u || node.a != 0.0 || ((flags & 2u) == 0u && (flags & 1u) != 0u) || dist <= look.nearZ)
    {
        empty(base, 3 * look.dotCorners);
        return;
    }
    let shape = u32(node.r * 255.0 + 0.5) | (u32(node.g * 255.0 + 0.5) << 8u);
    let radius = particles[i].radius;
    fan(base, cell, at(i), max(look.discShare * radius, 0.5 * look.dotPixels * f32(look.sampling) * dist / look.focal),
        look.dotCorners, look.solidLift, 1.0, shapeSample(shape, cell, p));
}
@compute @workgroup_size(128)
fn main(@builtin(global_invocation_id) gid: vec3u)
{
    let q = i32(gid.x);
    if (look.drawPass == 0)
    {
        if (q < look.count)
        {
            atomicStore(&nodeShares[q], 0u);
            atomicStore(&nodeShares[look.count + q], 0u);
        }
    }
    else if (look.drawPass == 2)
    {
        if (q < look.skinTriangles)
        {
            let w = 3 * look.filledCount + 18 * look.skinShapes + 6 * q;
            let flag = select(2u, 1u, skinWhole(q));
            for (var c = 0; c < 3; c++) { atomicOr(&nodeShares[look.count + filled[w + c]], flag); }
        }
    }
    else if (look.drawPass == 1)
    {
        if (q >= look.constraintCount || word(q, KIND_WORD) != 2 || constraintWords[q * CONSTRAINT_WORDS + BROKEN_WORD] != 0u)
        {
            return;
        }
        let j = word(q, A_WORD + 1);
        let bend = breakingOf(particles[j].body, 1);
        var share = 0.0;
        if (bend > 0.0) { share = abs(wordFloat(q, LAST_WORD) - wordFloat(q, REST_WORD)) / bend; }
        atomicMax(&nodeShares[j], bitcast<u32>(share));
    }
    else if (q < look.distanceCount) { ribbon(q); }
    else if (q < look.distanceCount + look.count) { drawDisc(q - look.distanceCount); }
    else if (q < look.distanceCount + look.count + look.filledCount) { fillTriangle(q - look.distanceCount - look.count); }
    else if (q < look.distanceCount + look.count + look.filledCount + look.skinShapes)
    {
        skinTriangle(q - look.distanceCount - look.count - look.filledCount);
    }
    else if (look.skinShapes > 0 && q < look.distanceCount + look.count + look.filledCount + look.skinShapes + look.count)
    {
        solidDisc(q - look.distanceCount - look.count - look.filledCount - look.skinShapes);
    }
}
)";
} // namespace

// ---------------------------------------------------------------------------
// webGpuSource — see webgpu_device.hpp.
// ---------------------------------------------------------------------------
std::string webGpuSource(int program)
{
    using P = GpuPhysics::Program;
    switch (program)
    {
    case P::MOVE: return LIBRARY + MOVE_MAIN;
    case P::JOINS: return LIBRARY + JOINS_LIBRARY + JOINS_SHARED;
    case P::JOINS_BIG: return LIBRARY + JOINS_LIBRARY + JOINS_BIG;
    case P::MARK: return LIBRARY + JOINS_LIBRARY + STACKED_WORDS + MARK_SLOTS + MARK_MAIN;
    case P::MARK2: return LIBRARY + JOINS_LIBRARY + STACKED_WORDS + MARK_SLOTS + MARK2_MAIN;
    case P::WALLS: return LIBRARY + WALLS_MAIN;
    case P::CONTACTS: return LIBRARY + CONTACTS_MAIN;
    case P::SETTLE: return LIBRARY + SETTLE_MAIN;
    case P::PREPARE: return LIBRARY + PREPARE_MAIN;
    case P::COUNT: return LIBRARY + COUNT_MAIN;
    case P::SCAN: return LIBRARY + SCAN_MAIN;
    case P::FILING: return LIBRARY + FILING_MAIN;
    case P::GATHER: return LIBRARY + GATHER_MAIN;
    case P::GATHER_WALLS: return LIBRARY + GATHER_WALLS_MAIN;
    case P::SEARCH: return LIBRARY + SEARCH_MAIN;
    case P::PATCH: return LIBRARY + PATCH_MAIN;
    case P::SPRINGS: return LIBRARY + SPRINGS_MAIN;
    case P::LASTS: return LIBRARY + LASTS_MAIN;
    case P::DRAW: return LIBRARY + DRAW_MAIN;
    default: return "";
    }
}

} // namespace mobius
