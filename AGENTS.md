# AGENTS.md

Mobius: fast particle physics on curved 2D surfaces (C++17), on the CPU or the GPU, as a library. Pulled out of Saddle (`~/workspaces/saddle`, the sandbox built on it), which came out of the game Displaced (`~/workspaces/displaced`). Read, in order: `README.md`, `docs/DESIGN.md` (how the engine works and the lessons learned: read before changing the physics or the surface), `docs/PLAN.md` (the steps and what is done).

## Build, check

```bash
nix develop      # new files must be `git add`ed before Nix sees them (flake)
make
./mobius-check tools/data/scenes/hump.json out.png [--gpu [--profile] | --webgpu] [--no-wait] [--late-reads]
make wasm        # the web builds: node mobius-check.js scene.json out.png (CPU)
tools/web-check.sh "tools/data/scenes/hump.json out.png --webgpu"   # the browser (headless Chromium, the real GPU)
```

- `mobius-check` prints a timeline (each body's middle, speed, the worst strain, every half second). To check a change that should keep behaviour, compare the timelines before and after (save them to files and diff); Saddle's `--check` gives the same timelines; the wasm build the same until something breaks, then near (its maths library rounds differently: `docs/PLAN.md` 2).
- The GPU's physics runs on OpenGL (`--gpu`) and WebGPU (`--webgpu`) from one `GpuPhysics` (`src/mobius/gpu/gpu_device.hpp`); a change to a shader is made in both `gl_device.cpp` (GLSL) and `webgpu_shaders.cpp` (WGSL), and the two checks' timelines must stay equal. The browser's WebGPU is stricter than wgpu-native (it found a double `getMappedRange`): check there too (`tools/web-check.sh`).
- Laying a scene's objects is cached in `.cache/`; raise `LAYING_VERSION` in `src/mobius/shapes/laid_cache.cpp` when laying changes what it makes.

## Working with the user

- Plan, then one concrete step at a time; a step is done when checked and documented.
- Commit only when asked; push only when asked.
- Ask before adding a dependency (approved: geometry-central with Eigen, GLM, pugixml; SDL2 and wgpu-native for the check only; Emscripten, Node and Chromium for the web builds).
- Don't change behaviour silently: a change meant to keep behaviour keeps the timelines.
- Be plain and brief when reporting.

## Code

- Match the surrounding code: a block comment above each function saying what it does and why, the same naming, plain English.
- The library (`src/mobius/`) is in namespace `mobius`, its includes written from `src/` under `mobius/` (`#include "mobius/surface/surface.hpp"`), so a program's own files of the same names (Displaced's) never meet them; `mobius/mobius.hpp` is the front. It uses no windowing library and links no OpenGL; hosts hand it their GL loader or WebGPU device.
- Keep `README.md`, `docs/PLAN.md` and `docs/DESIGN.md` current with each change.
