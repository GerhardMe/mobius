#pragma once
#include "mobius/core/vec2.hpp"

namespace mobius
{
// ---------------------------------------------------------------------------
// Turn — how a vector in one chart lies in another: turned by (c, s) (cos
// and sin of the angle, counter-clockwise), after a mirror (y negated) if
// mirror. Across a side of a two-sided surface a turn alone; across the
// seam of a one-sided one (a Möbius strip), where the two triangles' charts
// go round their normals opposite ways, a mirror as well. apply takes a
// vector of the first chart into the second, undo back; after composes
// (this after first), inverse undoes. A mirror then a turn is its own
// inverse.
// ---------------------------------------------------------------------------
struct Turn
{
    float c = 1.0f, s = 0.0f;
    bool mirror = false;

    Vec2 apply(Vec2 v) const
    {
        const float y = mirror ? -v.y : v.y;
        return {c * v.x - s * y, s * v.x + c * y};
    }
    Vec2 undo(Vec2 v) const
    {
        const Vec2 r = {c * v.x + s * v.y, -s * v.x + c * v.y};
        return mirror ? Vec2{r.x, -r.y} : r;
    }
    // This turn after first: a vector of first's chart taken through both.
    Turn after(const Turn &first) const
    {
        const float s1 = mirror ? -first.s : first.s; // (a mirror reverses the turn before it)
        return {c * first.c - s * s1, s * first.c + c * s1, mirror != first.mirror};
    }
    Turn inverse() const { return mirror ? *this : Turn{c, -s, false}; }
    // The turn that takes unit vector from to unit vector to, after a mirror
    // if mirror.
    static Turn between(Vec2 from, Vec2 to, bool mirror)
    {
        if (mirror)
            from.y = -from.y;
        return {from.dot(to), from.x * to.y - from.y * to.x, mirror};
    }
};

} // namespace mobius
