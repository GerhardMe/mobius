#pragma once

// ---------------------------------------------------------------------------
// Mobius — fast particle physics on curved 2D surfaces, on the CPU or the
// GPU. The library's front: everything a program needs to load a surface,
// put bodies on it and step them, in namespace mobius. The GPU's devices
// are included apart, as each brings its API's headers:
// "mobius/gpu/gl_device.hpp" (OpenGL; or just GpuPhysics::init) and
// "mobius/gpu/webgpu_device.hpp" (WebGPU).
//
//   mobius::Scene scene;                       // a scene file (or your own)
//   scene.load("hump.json", "surfaces");
//   mobius::ThreadPool pool;
//   mobius::ParticleWorld world(*scene.space);
//   world.pool = &pool;
//   scene.populate(world);
//   world.step(1.0f / 60.0f);                  // world.particles(): where
// ---------------------------------------------------------------------------
#include "mobius/core/space_point.hpp"
#include "mobius/core/thread_pool.hpp"
#include "mobius/core/vec2.hpp"
#include "mobius/gpu/body_mesh.hpp"
#include "mobius/gpu/gpu_physics.hpp"
#include "mobius/gpu/physics_choice.hpp"
#include "mobius/particles/grab.hpp"
#include "mobius/particles/jointed_body.hpp"
#include "mobius/particles/particle_shapes.hpp"
#include "mobius/particles/particle_space.hpp"
#include "mobius/particles/particle_world.hpp"
#include "mobius/particles/skin.hpp"
#include "mobius/scene/scene.hpp"
#include "mobius/shapes/laid_shapes.hpp"
#include "mobius/shapes/svg_shape.hpp"
#include "mobius/shapes/triangulate.hpp"
#include "mobius/surface/surface.hpp"
#include "mobius/surface/walls.hpp"
