# Mobius

Fast particle physics on curved 2D surfaces, in C++17, on the CPU or the GPU.

The world is a triangle mesh (a sphere, a wormhole, a hump, anything you can
model as an OBJ), and bodies live *in* the surface: they slide along it, over
its folds and through its throats, the way a 2D game's bodies live on a flat
plane. Bodies are particles held by joins, solved by XPBD (extended
position-based dynamics). They can be rigid or soft, they collide and they
break. The same step runs on the CPU (threaded) or entirely on the GPU
(OpenGL 4.3 compute shaders, the data kept there).

Pulled out of [Saddle](https://github.com/GerhardMe/saddle) (the sandbox and
map maker built on it), which came out of the game Displaced.

## What is in it

| Folder | What |
| --- | --- |
| `src/core/` | small shared things: 2D vectors, a thread pool, a JSON reader |
| `src/surface/` | the mesh as a surface: a flat chart per triangle, geodesic rays, walls |
| `src/particles/` | the engine: `ParticleWorld` (XPBD, contacts, breaking), `SurfaceParticleSpace`, body shapes |
| `src/shapes/` | SVG drawings laid onto the surface as bodies or walls (cached in `.cache/`) |
| `src/scene/` | scene files (JSON): a surface and bodies on it |
| `src/gpu/` | the whole step on the GPU (`GpuPhysics`), and the bodies drawn from its buffers |
| `tools/` | `mobius-check`, a headless run that prints a timeline and saves a PNG |
| `assets/` | test surfaces, drawings and scenes |

How it works, and what was learned building it: `docs/DESIGN.md`. What
comes next: `docs/PLAN.md`.

## Build

With Nix:

```bash
nix develop
make                # libmobius.a and mobius-check
./mobius-check assets/scenes/hump.json out.png
./mobius-check assets/scenes/wormhole.json out.png --gpu
```

For the web (the CPU's physics, threaded, as WebAssembly), in the same shell:

```bash
make wasm           # libmobius-wasm.a and mobius-check.js
node mobius-check.js assets/scenes/hump.json out.png
```

The dev shell builds geometry-central and pugixml for the web too (`flake.nix`).
The threads are Web Workers on shared memory, so a page using the library
must be served cross-origin isolated (`Cross-Origin-Opener-Policy: same-origin`,
`Cross-Origin-Embedder-Policy: require-corp`). The GPU's physics is not on
the web yet: WebGL2 has no compute shaders (see `docs/PLAN.md`).

Without Nix you need a C++17 compiler, [geometry-central](https://github.com/nmwsharp/geometry-central)
(with Eigen), GLM and pugixml, plus OpenGL's headers. The check also needs
SDL2. Includes are written from `src/` (`#include "particles/particle_world.hpp"`).

## Use

```cpp
#include "scene/scene.hpp"
#include "particles/particle_world.hpp"

Scene scene;
scene.load("assets/scenes/hump.json", "assets/surfaces");
ThreadPool pool;
ParticleWorld world(*scene.space);
world.pool = &pool;
scene.populate(world);
for (;;)
{
    world.step(1.0f / 60.0f);
    for (const ParticleWorld::Particle &p : world.particles())
        draw(scene.space->position(p.at)); // a 3D point on the surface
}
```

Scenes are optional: a `Surface` can be loaded and bodies added to a
`ParticleWorld` from your own code (see `src/scene/scene.cpp`).

### On the GPU

The library links no OpenGL and no windowing library. Make an OpenGL 4.3
context the way your program already does (SDL, GLFW, EGL), then hand the
library your loader:

```cpp
#include "gpu/gl.hpp"
#include "gpu/gpu_physics.hpp"

gl.load(SDL_GL_GetProcAddress);
gl.loadCompute(SDL_GL_GetProcAddress);
GpuPhysics gpu;
if (gpu.init(*scene.space))
    world.gpu = &gpu; // world.step now runs on the GPU
```

`GpuPhysics` can also write the bodies' triangles into a vertex buffer for
you to draw, with nothing read back (`BodyDrawer`). `tools/gpu_context.cpp`
shows a context made without a window.

## Licence

MIT (`LICENSE`).
