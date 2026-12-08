# AGENTS.md

Mobius: fast particle physics on curved 2D surfaces (C++17), on the CPU, as a library. Pulled out of Saddle (`~/workspaces/saddle`, the sandbox built on it), which came out of the game Displaced (`~/workspaces/displaced`). Read, in order: `README.md`, `docs/DESIGN.md` (how the engine works and the lessons learned: read before changing the physics or the surface), `docs/PLAN.md` (what is parked; nothing is open).

## Build, check

```bash
nix develop      # new files must be `git add`ed before Nix sees them (flake)
make
./mobius-check tools/data/scenes/hump.json out.png
tools/compare.sh [base]   # every scene's timeline against base's (default HEAD)
make wasm        # the web build: node mobius-check.js scene.json out.png
```

- `mobius-check` prints a timeline (each body's middle, speed, the worst strain, every half second). A change that should keep behaviour passes `tools/compare.sh` (every scene `same`); the wasm build gives the same timelines until something breaks, then near (its maths library rounds differently: `docs/DESIGN.md`, "Lessons of the web").
- The physics is the CPU's only (the GPU was taken out: `docs/DESIGN.md`). Don't add GPU physics back without the user.
- Laying a scene's objects is cached in `.cache/`; raise `LAYING_VERSION` in `src/mobius/shapes/laid_cache.cpp` when laying changes what it makes.

## Working with the user

- Plan, then one concrete step at a time; a step is done when checked and documented.
- Ask before adding a dependency (approved: GLM, pugixml; Emscripten and Node for the web build; geometry-central with Eigen taken out 2026-12-08).
- Don't change behaviour silently: a change meant to keep behaviour keeps the timelines.
- Be plain and brief when reporting.

## Code

- Match the surrounding code: a block comment above each function saying what it does and why, the same naming, plain English.
- The library (`src/mobius/`) is in namespace `mobius`, its includes written from `src/` under `mobius/` (`#include "mobius/surface/surface.hpp"`), so a program's own files of the same names (Displaced's) never meet them; `mobius/mobius.hpp` is the front. It uses no windowing library and no graphics API; hosts draw what `meshBodies` makes.
- Keep `README.md`, `docs/PLAN.md` and `docs/DESIGN.md` current with each change.
