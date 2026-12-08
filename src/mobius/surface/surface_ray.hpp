#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <glm/vec3.hpp>
#include "mobius/surface/surface.hpp"

namespace mobius
{
// ---------------------------------------------------------------------------
// Rays on a surface: straight across each triangle in its chart
// (Surface::charts), on into the neighbour it leaves by as if that lay flat
// beside it, so it follows a geodesic.
// ---------------------------------------------------------------------------

// Where the ray p + t·d meets the segment a..b: t (−1 if it does not, or
// runs along it) and u, how far along the segment (0..1, a hair either
// side allowed, so a ray through a corner is not lost between two sides).
inline float surfaceRayMeet(Vec2 p, Vec2 d, Vec2 a, Vec2 b, float &u)
{
    auto cross = [](Vec2 x, Vec2 y) { return x.x * y.y - x.y * y.x; };
    const Vec2 ab = b - a;
    const float denominator = cross(d, ab);
    if (std::fabs(denominator) < 1e-12f)
        return -1.0f;
    const Vec2 ap = a - p;
    u = cross(ap, d) / denominator;
    if (u < -1e-5f || u > 1.0f + 1e-5f)
        return -1.0f;
    return cross(ap, ab) / denominator;
}

// Where the ray p + t·d crosses the side a .. a + ab: t, or −1e30 if it
// misses the side by more than slack (of its length) either end, or runs
// along it; along, if given, how far along the side (0 at a, 1 at a + ab).
inline float surfaceRayClosest(Vec2 p, Vec2 d, Vec2 a, Vec2 ab, float slack, float *along = nullptr)
{
    const float denominator = d.x * ab.y - d.y * ab.x;
    if (std::fabs(denominator) < 1e-12f)
        return -1e30f;
    const Vec2 ap = a - p;
    const float u = (ap.x * d.y - ap.y * d.x) / denominator;
    if (u < -slack || u > 1.0f + slack)
        return -1e30f;
    if (along)
        *along = u;
    return (ap.x * ab.y - ap.y * ab.x) / denominator;
}

// ---------------------------------------------------------------------------
// walkSurfaceRay — the walk itself: from point (in triangle's chart) along
// direction (a unit vector there), calling visit(triangle, point,
// direction, gone, reach) in each triangle it crosses: where it is in that
// triangle's chart, how far it has come, how far it runs in the triangle
// (to the side it leaves by, or to maxDistance). visit returns true to stop
// there. Otherwise the walk ends at maxDistance or an open edge; triangle,
// point and direction are left where it ended, and it returns how far it
// went. In each triangle the side it leaves by is the nearest ahead that
// it heads out through (charts are counter-clockwise, so that is a side
// whose direction turns clockwise from the ray's), not the one it came in
// by: a ray starting on a corner or a side, heading out of the triangle,
// leaves at once by that side (at 0) into the neighbour it heads into,
// rather than by a side it heads in through. Should no side be found (the
// point outside its triangle by more than rounding), the walk stops there.
// Across, the point and direction are turned (after a mirror, across a
// one-sided surface's seam) and moved into the neighbour's chart; mirrored,
// if given, flipped at each mirror (whether the chart it ended in sees
// things mirrored against the one it set off in). The mesh: a Surface, or
// anything with its charts[t] (corner, turn(k), shift, twin) and
// neighbours[t] (the particles' flat copy, MeshCell): the same steps, the
// same numbers.
// ---------------------------------------------------------------------------
static constexpr int SURFACE_RAY_MAX_STEPS = 8192; // a ray along a seam of round numbers stops somewhere

template <typename Mesh, typename Visit>
float walkSurfaceRay(const Mesh &surface, int &triangle, Vec2 &point, Vec2 &direction, float maxDistance,
                     Visit visit, bool *mirrored = nullptr)
{
    float gone = 0.0f;
    int cameIn = -1; // the side it entered this triangle by
    for (int step = 0; step < SURFACE_RAY_MAX_STEPS; step++)
    {
        const auto &chart = surface.charts[triangle];
        float leave = 1e30f;
        int side = -1;
        // Strict first; if that finds none (a ray along a side, or one
        // starting on a corner that rounding puts a hair outside), again
        // with a looser hold on where along the side it crosses.
        for (float slack : {1e-5f, 1e-3f})
        {
            for (int k = 0; k < 3; k++)
            {
                if (k == cameIn)
                    continue;
                const Vec2 a = chart.corner[k], ab = chart.corner[(k + 1) % 3] - a;
                const float outwards = direction.x * ab.y - direction.y * ab.x;
                if (outwards <= (slack > 1e-5f ? -slack * std::sqrt(ab.lengthSq()) : 0.0f))
                    continue; // heading in through this side, or along it
                const float t = surfaceRayClosest(point, direction, a, ab, slack);
                if (t >= -slack && t < leave)
                {
                    leave = std::max(0.0f, t);
                    side = k;
                }
            }
            if (side >= 0)
                break;
        }
        if (side < 0)
            break; // lost: outside its triangle
        const float reach = std::min(leave, maxDistance - gone);
        if (visit(triangle, point, direction, gone, reach))
            return gone;

        point = point + direction * reach;
        gone += reach;
        const int next = surface.neighbours[triangle][side];
        // Gone as far as it may (ended short of the side: not by comparing
        // gone with maxDistance, which rounding can leave a hair short, so
        // the point, mid-triangle, was carried across a side it never
        // reached into the neighbour's chart, units off), or off an open
        // edge.
        if (reach < leave || gone >= maxDistance || next < 0 || chart.twin[side] < 0)
            break;
        const Turn turn = chart.turn(side);
        point = turn.apply(point) + chart.shift[side];
        direction = turn.apply(direction);
        if (mirrored && turn.mirror)
            *mirrored = !*mirrored;
        cameIn = chart.twin[side];
        triangle = next;
    }
    return gone;
}

} // namespace mobius
