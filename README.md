# Mobius

Fast particle physics on curved 2D surfaces, in C++17, on the CPU or the GPU.

The world is a triangle mesh (a sphere, a wormhole, a hump, anything you can
model as an OBJ), and bodies live *in* the surface: they slide along it, over
its folds and through its throats, the way a 2D game's bodies live on a flat
plane. Bodies are particles held by joins, solved by XPBD (extended
position-based dynamics). They can be rigid or soft, they collide and they
break. The same step runs on the CPU (threaded) or entirely on the GPU,
the data kept there: OpenGL 4.3 compute shaders, or WebGPU (WGSL), which
runs on the desktop and in the browser alike.

**See it in the browser:** [mobius.gerhard.page](https://mobius.gerhard.page) ([mobius-demo](https://github.com/GerhardMe/mobius-demo)).

Pulled out of [Saddle](https://github.com/GerhardMe/saddle) (the sandbox and
map maker built on it), which came out of the game Displaced.

## What is in it

| Folder | What |
| --- | --- |
| `src/mobius/mobius.hpp` | the front: one include for what a program needs |
| `src/mobius/core/` | small shared things: 2D vectors, a thread pool, a JSON reader |
| `src/mobius/surface/` | the mesh as a surface: a flat chart per triangle, geodesic rays, picking (a ray against it), walls |
| `src/mobius/particles/` | the engine: `ParticleWorld` (XPBD, contacts, breaking), `SurfaceParticleSpace`, body shapes, `Grab` (a body held by a pointer), skins (`Skin`: a body's drawing moved with it, `posePoint` with its turn), jointed bodies (`JointedBody`: rigid parts and limbs from an SVG; `bendLimb`, `holdLimbTip`; how they are numbered: `docs/DESIGN.md`) |
| `src/mobius/shapes/` | SVG drawings laid onto the surface as bodies or walls (cached in `.cache/`) |
| `src/mobius/scene/` | scene files (JSON): a surface and bodies on it |
| `src/mobius/gpu/` | the whole step on the GPU (`GpuPhysics`) on OpenGL (`GlDevice`) or WebGPU (`WebGpuDevice`), and the bodies drawn from its buffers (OpenGL) |
| `tools/` | `mobius-check`, a headless run that prints a timeline and saves a PNG; the browser's page and the script that runs it |
| `tools/data/` | the checks' surfaces, drawings and scenes (test data: Mobius ships none; programs bring their own) |

How it works, and what was learned building it: `docs/DESIGN.md`. What
comes next: `docs/PLAN.md`.

## Build

With Nix:

```bash
nix develop
make                # libmobius.a and mobius-check
./mobius-check tools/data/scenes/hump.json out.png
./mobius-check tools/data/scenes/wormhole.json out.png --gpu      # OpenGL
./mobius-check tools/data/scenes/wormhole.json out.png --webgpu   # WebGPU (wgpu-native, Vulkan)
```

For the web (WebAssembly: the CPU's physics threaded, the GPU's through the
browser's WebGPU), in the same shell:

```bash
make wasm           # libmobius-wasm.a, mobius-check.js (Node) and build/web/ (the browser)
node mobius-check.js tools/data/scenes/hump.json out.png                    # the CPU, in Node
tools/web-check.sh "tools/data/scenes/hump.json out.png --webgpu"           # the GPU, in headless Chromium
```

The dev shell builds geometry-central and pugixml for the web too, and pins
Emscripten's WebGPU (emdawnwebgpu; `flake.nix`). The threads are Web Workers
on shared memory, so a page using the library must be served cross-origin
isolated (`Cross-Origin-Opener-Policy: same-origin`,
`Cross-Origin-Embedder-Policy: require-corp`; `tools/serve.mjs` does). The
web build waits for the GPU with JSPI (Chrome 137 and later), which hands
the browser its turn meanwhile.

Without Nix you need a C++17 compiler, [geometry-central](https://github.com/nmwsharp/geometry-central)
(with Eigen), GLM and pugixml, plus OpenGL's and WebGPU's headers (`make
WEBGPU=0` leaves WebGPU out). The check also needs SDL2 and wgpu-native.
## Use

Everything is in namespace `mobius`; add `src/` to the include path and
link `libmobius.a` (and geometry-central, pugixml, threads). Includes are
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

### On the GPU

The library links no OpenGL and no windowing library. Make an OpenGL 4.3
context the way your program already does (SDL, GLFW, EGL), then hand the
library your loader:

```cpp
#include "mobius/gpu/gl.hpp"

gl.load(SDL_GL_GetProcAddress);
gl.loadCompute(SDL_GL_GetProcAddress);
GpuPhysics gpu;
if (gpu.init(*scene.space))
    world.gpu = &gpu; // world.step now runs on the GPU
```

Or on WebGPU, with the instance and device your program made (wgpu-native
or Dawn on the desktop, the browser's on the web; the device must allow 9
storage buffers a shader, which desktop GPUs and browsers do):

```cpp
#include "mobius/gpu/webgpu_device.hpp"

auto device = std::make_unique<WebGpuDevice>(instance, wgpuDevice);
if (device->init() && gpu.start(std::move(device), *scene.space))
    world.gpu = &gpu;
```

Either way the step's results are the same (the checks' timelines are equal
line for line), and `gpu.gpuMs / gpu.timed` is the GPU's own time a step
(on WebGPU where the device has timestamp queries). A frame-driven program sets `gpu.waitForBreaks = false`,
so the CPU never waits for the GPU (breaks are then read when they are
back), and `world.lateReads = true`, so drawing reads the step before's
snapshot rather than waiting for this one.

Which is faster depends on the machine and the world: `PhysicsChoice`
advises (`src/mobius/gpu/physics_choice.hpp`). It starts by the particles
(the CPU under 500, the GPU over 2,000), keeps the CPU while its own step
costs under 10 ms and the display's rate holds, and otherwise has the host
measure both (frames a second, each for a second) and keeps the faster.
The host switches (`world.setGpu`) and measures; the demo does it in the
browser.

A body can be held by a pointer (`Grab`: dragged along the surface by
capped springs, by a grip or whole, eased so it does not tear, stepped
alone while the world is paused), the point under the pointer found by
`Surface::pick` (a ray against the surface). It never waits for the GPU
(velocities and masses are patched there: `ParticleWorld::setMotion`).

`GpuPhysics` can also write the bodies' triangles into a vertex buffer for
you to draw, with nothing read back (`drawBodies`; on WebGPU the buffer is
`WebGpuDevice::buffer(BODY_VERTICES)`). For a world stepped on the CPU,
`meshBodies` makes the same triangles there. `world.setGpu(gpu or nullptr)`
switches a running world between the GPU and the CPU.
`tools/gpu_context.cpp` shows an OpenGL context made without a window,
`tools/webgpu_context.cpp` a WebGPU device.

## Licence

MIT (`LICENSE`).
