# Mobius

Fast particle physics on curved 2D surfaces, in C++17, on the CPU.

The world is a triangle mesh (a sphere, a wormhole, a hump, anything you can
model as an OBJ), and bodies live *in* the surface: they slide along it, over
its folds and through its throats, the way a 2D game's bodies live on a flat
plane. Bodies are particles held by joins, solved by XPBD (extended
position-based dynamics). They can be rigid or soft, they collide and they
break. The step runs on the CPU, threaded, natively or in the browser
(WebAssembly).

**See it in the browser:** [mobius.gerhard.page](https://mobius.gerhard.page) ([mobius-demo](https://github.com/GerhardMe/mobius-demo)).

Pulled out of [Saddle](https://github.com/GerhardMe/saddle) (the sandbox and
map maker built on it), which came out of the game Displaced.

## What is in it

| Folder | What |
| --- | --- |
| `src/mobius/mobius.hpp` | the front: one include for what a program needs |
| `src/mobius/core/` | small shared things: 2D vectors, a thread pool, a JSON reader |
| `src/mobius/surface/` | the mesh as a surface: a flat chart per triangle, geodesic rays, picking (a ray against it), walls |
| `src/mobius/particles/` | the engine: `ParticleWorld` (XPBD, contacts, breaking), `SurfaceParticleSpace`, body shapes, rigid shapes (`Shape`: a pose, its corners walked from its middle), `Grab` (a body held by a pointer), solids (`Solid`: 3D things moving through the surface, met where they cut it), joints between particles and shapes, jointed bodies (`JointedBody`: a rigid shape and soft limbs from an SVG; `bendLimb`, `holdLimbTip`; how they are numbered: `docs/DESIGN.md`) |
| `src/mobius/shapes/` | SVG drawings laid onto the surface as bodies or walls (cached in `.cache/`) |
| `src/mobius/scene/` | scene files (JSON): a surface and bodies on it |
| `src/mobius/draw/` | the bodies as triangles for a host to draw (`meshBodies`, `BodyLook`) |
| `tools/` | `mobius-check`, a headless run that prints a timeline and saves a PNG; `compare.sh`, every scene's timeline against a base commit's |
| `tools/data/` | the checks' surfaces, drawings and scenes (test data: Mobius ships none; programs bring their own) |

How it works, and what was learned building it: `docs/DESIGN.md`. What
is parked: `docs/PLAN.md`.

## Build

With Nix:

```bash
nix develop
make                # libmobius.a and mobius-check
./mobius-check tools/data/scenes/hump.json out.png
tools/compare.sh    # every scene's timeline against HEAD's: a change that keeps behaviour
```

For the web (WebAssembly, threaded), in the same shell:

```bash
make wasm           # libmobius-wasm.a and mobius-check.js
node mobius-check.js tools/data/scenes/hump.json out.png
```

The dev shell builds pugixml for the web too
(`flake.nix`). The threads are Web Workers on shared memory, so a page using
the library must be served cross-origin isolated
(`Cross-Origin-Opener-Policy: same-origin`,
`Cross-Origin-Embedder-Policy: require-corp`).

Without Nix you need a C++17 compiler, GLM and pugixml.

## Use

Everything is in namespace `mobius`; add `src/` to the include path and
link `libmobius.a` (and pugixml, threads). Includes are
written from `src/`, under `mobius/` (`#include "mobius/particles/particle_world.hpp"`),
so they never meet a program's own files of the same names.

```cpp
#include "mobius/mobius.hpp"
using namespace mobius;

Scene scene;
scene.load("my/scenes/hump.json", "my/surfaces");   // the objects' SVGs in my/objects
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
`ParticleWorld` from your own code (see `src/mobius/scene/scene.cpp`).

A body can be held by a pointer (`Grab`: dragged along the surface by
capped springs, by a grip or whole, eased so it does not tear, stepped
alone while the world is paused), the point under the pointer found by
`Surface::pick` (a ray against the surface); a shape anywhere on it
(`ParticleWorld::shapeAt` finds which and where, `Grab::startOnShape`
holds it there).

Solids (`ParticleWorld::solids`; a scene's `"solids"`) are 3D things
moving through the surface (a sphere, a box, a capsule, a diamond), moved
by the world at their velocity, swing and spin and pushed by nothing: the
bodies meet their cross-section with the surface, which changes as they
go through. A host draws them itself, in 3D.

The surface may be one-sided (a Möbius strip): across its seam charts
meet mirrored, and what has a hand (an angle join, a shape) is carried
through the mirror.

`meshBodies` writes the bodies' triangles (as their networks: halos,
joins, cores; or solid: particles as discs and bands of their size, shapes
as their drawings, piece by piece: `BodyLook`) into one vertex buffer for a
host's map view to draw.

## Licence

MIT (`LICENSE`).
