#pragma once
#include <algorithm>
#include <cmath>

namespace mobius
{
// ---------------------------------------------------------------------------
// fastAtan, fastAtan2 — atan and atan2 from a polynomial, inline, for the hot
// paths (the ray tracer's shadow-map and fog-table lookups and glow spans,
// the particles' angle constraints): libm's are calls the compiler cannot
// inline, and were about a tenth of the ray tracing and a fifth of the
// particles' stepping. Error at
// most FAST_ATAN_ERROR radians (measured 3.2e-7; the polynomial's own is
// 4e-8, float rounding adds the rest), far inside the shadow maps'
// ANGLE_MARGIN.
// ---------------------------------------------------------------------------
constexpr float FAST_ATAN_ERROR = 4e-7f;

// atan(x) for |x| ≤ 1: x · P(x²), P fitted to atan on [0, 1].
inline float fastAtanUnit(float x)
{
    const float z = x * x;
    return x * (9.999993356e-01f +
                z * (-3.332986080e-01f +
                     z * (1.994656576e-01f +
                          z * (-1.390862983e-01f +
                               z * (9.642197571e-02f +
                                    z * (-5.591232568e-02f + z * (2.186295495e-02f + z * -4.054565965e-03f)))))));
}

inline float fastAtan(float x)
{
    constexpr float HALF_PI = 1.57079632679f;
    if (std::abs(x) <= 1.0f)
        return fastAtanUnit(x);
    return std::copysign(HALF_PI, x) - fastAtanUnit(1.0f / x);
}

inline float fastAtan2(float y, float x)
{
    constexpr float PI = 3.14159265359f, HALF_PI = 1.57079632679f;
    const float ax = std::abs(x), ay = std::abs(y);
    const float hi = std::max(ax, ay);
    if (hi == 0.0f)
        return 0.0f;
    // Selects rather than branches: the octant is random from call to call.
    const float r = fastAtanUnit(std::min(ax, ay) / hi);
    const float a = ay > ax ? HALF_PI - r : r;
    const float b = x < 0.0f ? PI - a : a;
    return std::copysign(b, y);
}

} // namespace mobius
