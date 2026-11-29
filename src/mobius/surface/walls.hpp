#pragma once
#include "mobius/core/vec2.hpp"
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// SurfaceWalls — the walls on a surface, filed by the triangle they cross:
// each wall a straight stretch across one triangle, its ends as the
// triangle's corner weights (a, b: the weights of corners 1 and 2; corner
// 0's the rest), and the shape it is part of. Triangle t's walls are
// walls[start[t]] to walls[start[t + 1]] (start empty: no walls). What the
// particles bounce off (SurfaceParticleSpace) and the view draws.
// ---------------------------------------------------------------------------
struct SurfaceWalls
{
    struct Wall
    {
        Vec2 a, b;
        int shape = -1;
    };
    std::vector<int> start;
    std::vector<Wall> walls;
    int version = 0; // raised by each set (the GPU's copy given again)

    // Files walls given by triangle (byTriangle[t]: triangle t's).
    void set(const std::vector<std::vector<Wall>> &byTriangle)
    {
        version++;
        start.assign(byTriangle.size() + 1, 0);
        walls.clear();
        for (size_t t = 0; t < byTriangle.size(); t++)
        {
            walls.insert(walls.end(), byTriangle[t].begin(), byTriangle[t].end());
            start[t + 1] = static_cast<int>(walls.size());
        }
    }
};

} // namespace mobius
