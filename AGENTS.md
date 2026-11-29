# AGENTS.md

Mobius: fast particle physics on curved 2D surfaces (C++17), on the CPU or the GPU, as a library. Pulled out of Saddle (`~/workspaces/saddle`, the sandbox built on it), which came out of the game Displaced (`~/workspaces/displaced`). Read, in order: `README.md`, `docs/DESIGN.md` (how the engine works and the lessons learned: read before changing the physics or the surface), `docs/PLAN.md` (the steps and what is done).

## Build, check

```bash
nix develop      # new files must be `git add`ed before Nix sees them (flake)
make
./mobius-check assets/scenes/hump.json out.png [--gpu [--profile]]
make wasm        # the web build (CPU): node mobius-check.js scene.json out.png
```

- `mobius-check` prints a timeline (each body's middle, speed, the worst strain, every half second). To check a change that should keep behaviour, compare the timelines before and after (save them to files and diff); Saddle's `--check` gives the same timelines; the wasm build the same until something breaks, then near (its maths library rounds differently: `docs/PLAN.md` 2).
- Laying a scene's objects is cached in `.cache/`; raise `LAYING_VERSION` in `src/shapes/laid_cache.cpp` when laying changes what it makes.

## Working with the user

- Plan, then one concrete step at a time; a step is done when checked and documented.
- Commit only when asked; push only when asked.
- Ask before adding a dependency (approved: geometry-central with Eigen, GLM, pugixml; SDL2 for the check only; Emscripten and Node for the web build).
- Don't change behaviour silently: a change meant to keep behaviour keeps the timelines.
- Be plain and brief when reporting.

## Code

- Match the surrounding code: a block comment above each function saying what it does and why, the same naming, plain English.
- The library (`src/`) uses no windowing library and links no OpenGL; hosts hand it their GL loader.
- Keep `README.md`, `docs/PLAN.md` and `docs/DESIGN.md` current with each change.
