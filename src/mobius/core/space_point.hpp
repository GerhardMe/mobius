#pragma once
#include "mobius/core/vec2.hpp"

namespace mobius
{
// A point in a space (the ray tracer's, render/space.hpp, and the
// particles', sim/particles/particle_space.hpp): p in the chart of cell
// `cell`. The flat level has one cell (0), its chart the level's own
// coordinates; a surface's cells are its triangles, each laid flat in its
// own chart (Surface::charts). Directions at a point are vectors in its
// cell's chart.
struct SpacePoint
{
    int cell = 0;
    Vec2 p = {0.0f, 0.0f};
};

} // namespace mobius
