#pragma once
#include <cmath>

namespace mobius
{
// ---------------------------------------------------------------------------
// Vec2 — a 2D vector: a point or a way in a chart (a triangle's own flat
// coordinates), and the few operations the physics and the surface need.
// ---------------------------------------------------------------------------
struct Vec2
{
    float x, y;

    Vec2 operator+(const Vec2 &o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2 &o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(float s) const { return {x * s, y * s}; }

    float dot(const Vec2 &o) const { return x * o.x + y * o.y; }
    float length() const { return std::sqrt(x * x + y * y); }
    float lengthSq() const { return x * x + y * y; }
    Vec2 normalized() const
    {
        float len = length();
        return len > 0.0f ? Vec2{x / len, y / len} : Vec2{0.0f, 0.0f};
    }

    static Vec2 closestPointOnSegment(Vec2 p, Vec2 a, Vec2 b)
    {
        Vec2 ab = b - a;
        float t = (p - a).dot(ab) / ab.lengthSq();
        t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
        return a + ab * t;
    }

    static float distToSegment(Vec2 p, Vec2 a, Vec2 b) { return (p - closestPointOnSegment(p, a, b)).length(); }
};

} // namespace mobius
