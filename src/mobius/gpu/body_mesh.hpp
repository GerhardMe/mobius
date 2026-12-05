#pragma once
#include "mobius/gpu/body_drawer.hpp"
#include "mobius/particles/particle_world.hpp"
#include <vector>

namespace mobius
{

// A vertex of the bodies' triangles: a point and its colour's RGBA bytes
// (16 bytes, as GpuPhysics::drawBodies writes them on the GPU).
struct BodyVertex
{
    float x, y, z;
    Rgba colour;
};

// ---------------------------------------------------------------------------
// meshBodies — the bodies' triangles made on the CPU, for a world stepped
// there: the look GpuPhysics::drawBodies draws on the GPU (BodyDrawer:
// each selected body's outline and filled triangles, every halo, every
// join as a ribbon going to blood as it nears breaking, every core going to
// blood with its worst angle; discs' rims and ribbons' middles walked out
// along the surface, lifted towards the camera; bodies drawn solid: their
// skins' shape samples, last), the same layers in the same order, so a
// host draws one vertex buffer either way. Into out (cleared first).
// ---------------------------------------------------------------------------
void meshBodies(const ParticleWorld &world, const ParticleSpace &space, const BodyDrawer::Look &look,
                std::vector<BodyVertex> &out);

} // namespace mobius
