#pragma once
#include "mobius/core/vec2.hpp"
#include <array>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// triangulate — a drawing's closed outlines (loops of points, either way
// round) cut into triangles: what lies inside them by the even-odd rule (a
// loop inside another a hole in it, one inside that an island, and so on;
// loops that cross, neither inside the other, each filled, overlapping, as
// SVG draws two shapes), each outer loop with its holes joined into one
// polygon by a cut from each hole to the loop round it (Eberly's, the
// hole's rightmost corner to the corner it sees to its right), then ears
// cut off it. No side longer
// than `longest` (0: any): those longer split in half, the triangles on
// both sides with them, until none is, so what is cut can bend as finely
// as that. Out: the points (the loops' own first, then the halves), the
// triangles (counter-clockwise: from +x towards +y) and the loops as
// points (each the way it was given, its sides' halves in it). Loops of
// fewer than three distinct points, or no area, are left out. given: per
// loop given, per point of it, its index in points: a point on the one
// before it (within a millionth of the drawing's size) that one's, the
// last ones on the first the first's; -1 throughout a loop left out.
// ---------------------------------------------------------------------------
struct Triangulation
{
    std::vector<Vec2> points;
    std::vector<std::array<int, 3>> triangles;
    std::vector<std::vector<int>> loops;
    std::vector<std::vector<int>> given;
};
Triangulation triangulate(const std::vector<std::vector<Vec2>> &loops, float longest = 0.0f);

} // namespace mobius
