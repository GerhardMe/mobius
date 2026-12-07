# Plan

What is still to be done, and what was decided on the way. Done work is
not kept here: the code, `docs/DESIGN.md` (how it works and the lessons)
and git's log hold it; this file as it was before this clean-up, every
step with its checks and numbers, is `git show 09e11d9:docs/PLAN.md`.

## Working on it

Read AGENTS.md first: a step at a time, each checked (pictures,
numbers) and written here; no frame may wait for the GPU (only `main`
and JSPI exports may); headless only.

- Where things are: skins `particles/skin.*` (Skin, SkinSheet), jointed
  bodies `particles/jointed_body.*`, shapes `particles/particle_shapes.*`,
  the drawing reader `shapes/svg_shape.*`, triangulation
  `shapes/triangulate.*`, the bodies' drawing `gpu/body_mesh.cpp` (CPU),
  `gpu/gl_device.cpp` (GLSL), `gpu/webgpu_shaders.cpp` (WGSL), packed by
  `gpu/gpu_physics.cpp`. The CPU, GLSL and WGSL do the same thing line for
  line: change all three. The GPU's limits and traps: DESIGN.md, "Lessons
  of the GPU and the web".
- Checks: `mobius-check scene.json out.png [--gpu|--webgpu]` prints a
  timeline. A change meant to keep behaviour: build the commit before it
  apart (`git archive HEAD | tar -x -C dir`, `git init` and `git add -A`
  there for Nix, make), run both, diff the timelines — and look at the
  line counts, so two failed runs never compare equal. Never `git stash`
  the work. `mobius-check scene.json --skins`. The browser:
  `tools/web-check.sh` inside `nix develop` (its png save fails at the
  end; the timeline is what counts). On this machine wgpu-native finds no
  device (`--webgpu`: "Parent device is lost"): the browser checks WGSL.
  Scratch programs linked against libmobius.a are kept out of the repo.
- Test data: tools/data (Mobius's checks only).

## Who does what, and in which order

Every open step is listed here. "Simple" means a smaller model (Sonnet)
can do it unattended, for example overnight. "Opus" means it needs
judgement: an investigation, or physics that may turn out wrong. "Ask
first" means the user approves the approach before any code is written:
the agent writes its plan here, then stops.

| Step | Who | Ask first | Needs first |
| --- | --- | --- | --- |
| T1. `tools/compare.sh` | Simple | no | — |
| T2. Numbers that pass or fail 12 | Opus | yes: the user approves the numbers | T1 |
| G1. The `JOINS_BIG` scene | Simple | no | T1 |
| G2. The stacked creature on the GPU | Opus | yes, before changing the solver | T1 |
| S1. Skins on the GPU, sent once | Simple | no | T1 |
| S2. Reads on WebGPU lag | Opus | yes, before changing the device | — |
| 12a. The pose on the CPU | Opus | yes | T2 |
| 12c. Contacts with particles and walls | Opus | yes | 12a |
| 12d. Shapes meeting shapes | Opus | yes | 12c |
| 12b. Drawn on the surface | Simple, Opus reviews | no | 12a (by order, after 12d) |
| 12f. On the GPU | Simple, Opus reviews | yes (large) | 12b, 12d, G2 |

Tonight's queue for simple agents: T1, then G1 and S1 (either order).

**T1. `tools/compare.sh`.** Checks that a change keeps behaviour, without
the hand steps under "Checks" above. `tools/compare.sh [base] [flags]`:
builds the commit `base` (default `HEAD`) in `.cache/base-<sha>/` (by
`git archive`, then `git init` and `git add -A` there so Nix sees it, then
make; kept, so a second run is quick), builds the working tree, runs both
`mobius-check` on every scene in `tools/data/scenes/*.json` with `flags`
(e.g. `--gpu`), and diffs each pair of timelines. It prints one line per
scene (same / differs / failed) and exits non-zero if any differ or
failed. A run with fewer than 10 timeline lines counts as failed, so two
crashed runs never compare equal. Checked: run on a clean tree (all the
same); with a one-character change to a constant in the solver (that
scene differs, the exit code is non-zero); then the change undone.

**Rules for a simple agent working unattended:**

- One step per session, exactly as written here. If the step turns out
  bigger than written, or needs a decision, stop and write what was
  found under the step.
- Work on `master`. Commit when the step's checks pass; a step's
  commits are pushed only once they are checked. Work that does not pass
  is kept on a branch `night/<step>-stopped`, never on `master`. Never
  force-push or rewrite pushed history: git's history is the way back.
- A change meant to keep behaviour must pass `tools/compare.sh` on the CPU
  and with `--gpu`, and `tools/web-check.sh` when WGSL changed. Never
  change a check, a scene or a threshold to make a step pass.
- A shader change is made in the CPU code, GLSL and WGSL alike.
- At the end, under the step here: what was done, the check's output, and
  anything left open.

**T1, done (2026-12-06).** `tools/compare.sh` as written: base `HEAD`
by default, built in `.cache/base-<sha>/` (git archive, git init, git add
-A, `nix develop -c make`; kept), the working tree with `make` in the
repo root; the checks are the freshly built ones there and in
`.cache/base-<sha>/`; both checks run on every scene in
`tools/data/scenes/*.json` with the flags, from the repo root (so the
`.cache/` laid-objects are read alike); the runs' stdout diffed after
the noise below is dropped; a run with fewer than 10 timeline lines is
failed. The per-run stdout and png are in `.cache/compare/` (gitignored),
cleaned each run. One line per scene (the scene path as
`tools/data/scenes/<name>.json`): `same`, `differs` or `failed`; the exit
status is 0 iff every line says `same`.

Interpretation decided for this step: (1) A run with fewer than 10
timeline lines counts as failed: a run's timeline lines are its stdout
lines that are part of the step-by-step record: the `  t ...` half-second
lines and the 4-space-indented body lines. (2) When diffing a base run
against a working-tree run, drop from both (they carry paths, device
names, timings or the png path, not the motion): lines starting with
`Surface:`, the `<scene> on <surface>: N bodies, M particles` line, any
`Physics on the GPU: ...` line, the `  N ms a frame` line, any `  GPU
...` lines, and the `Saved ...`/`Could not save ...` line. (3) The
per-scene output line: `<scene>: same`, `<scene>: differs` or
`<scene>: failed` (scene path as `tools/data/scenes/<name>.json`). Exit
status 0 iff every line says "same".

Checked: clean tree, `nix develop -c bash -c 'tools/compare.sh'`: all
eight scenes (break, creature-edge, creature, drift, hump, shapes,
shapes-stack, wormhole) `same`, exit 0. One character of
`CORRECTION_SPEED` (500.0f to 600.0f in
`src/mobius/particles/particle_world.hpp`): creature-edge.json
`differs` (its creature flies off; the other seven `same`), exit 1. The
change undone (`git checkout --`): all eight `same`, exit 0. An
unknown flag makes every scene `failed`, exit 1; `--webgpu` ran and
agreed with the CPU (its "finds no device" note does not hold here: WebGPU
on NVIDIA GeForce RTX 2080).

Left open: nothing.

## Shapes: decided (2026-12-05, with the user)

Large, simple bodies that move cheaply: a triangle, a square, a polygon
from a drawing, a circle; and jointed bodies made of them.

- A shape is an atom: it does not break (what breaks is made of node
  particles: lattices, fills).
- A shape is frozen or moving, as its scene's entry says: frozen ones are
  laid as walls (the scenery), moving ones bodies; one drawing either way.
- A circle is uniform: nothing about it turns to show; it does not roll.
- The creature's head: one shape, its eyes pieces of its drawing on it.
- What is there now (10a, 10b): edges (`addEdge`: a capsule between two
  particles, met by particles and walls' corners; CPU only, a world with
  edges steps on the CPU) and shape bodies of corner particles held by
  distances (`addParticleShape`, `"structure": "shape"` in a scene). 12a
  replaces the latter, and takes `addEdge` out with it.

## Before 12: the GPU agreeing with the CPU

12f leans on the GPU's solver doing what the CPU's does, so this first:

- **G2. A soft creature stacked on the GPU** (creature.json's, every particle
  at its middle) opens out to a spread of 693 against the CPU's 218, its
  strain thousands of per cent, unbroken: the GPU does not pull it back
  into shape as the CPU does (its far joins, solved by the 3D offset, may
  be why). The rigid one agrees (133 and 136). And the bodies' marks go
  back to none when the bodies change (a break anywhere): only a body
  easing out (a tenth to a fifth) loses its hysteresis for a step.
  Report what causes it (and why the rigid one agrees) before changing
  the solver.
- **G1. `JOINS_BIG` never run:** the joins of a batch too big for shared
  memory are reached by no scene, so unchecked (on WebGPU above all). Add
  a scene in `tools/data/scenes/` that reaches it (a body or batch over
  the shared-memory limit: read `gpu_physics.cpp` for the size) and
  confirm it is reached (a temporary print, removed before committing).
  Checked: it runs on `--gpu` and in `tools/web-check.sh` without errors,
  and its timeline on the GPU is near the CPU's (the middles within a few
  units over 10 s; write the numbers here). If the GPU and the CPU part
  far, stop and write it down here: that is a bug for Opus, not to be
  fixed overnight.

**G1, done (2026-12-07).** `tools/data/scenes/joins-big.json`: one
lattice body, columns 600, rows 200 (spacing 4, rigid, speed 0), 120000
particles on hump.obj, duration 10. The batch is over the shared-memory
limit (a batch of more than MOST_SHARED = 256 particles is left to
JOINS_BIG): the `--gpu` output line `... 29 colours, 3142 batches in 6
phases (868 big)`; a temporary print (removed before committing) in
`src/mobius/gpu/gpu_physics.cpp` before the JOINS_BIG dispatch printed
`JOINS_BIG: 868 big batches`.

Checked: `nix develop -c make`: builds. `./mobius-check
tools/data/scenes/joins-big.json out.png --gpu`: 1 body, 120000
particles; the GPU line above (its ms figure is an artefact at this
size: 27750228239.649 ms; a small scene prints a per-step figure); the
timeline (the middle stays 332.0 50.2 400.0, speed 0.0, nothing
broken); `Saved`. `make
wasm`, then `tools/web-check.sh "tools/data/scenes/joins-big.json
out.png --webgpu"` (TIMEOUT=1800): exit 0 (the png save fails at the
end, as for every web check). The WebGPU runs (native `--webgpu` and
the browser) part from the `--gpu` one: the lattice breaks (by t 0.5,
broken 213968, middle 349.4 50.5 403.5, speed 261.0, pieces 33569; by
t 10, middle 354.3 50.2 399.4, speed 220.6, pieces 35942) and their
GPU line says `649 batches in 4 phases (0 big)`.

Left open: the CPU's timeline for this scene: a 10 s run is not
feasible (a frame takes well over a minute at 120000 particles: the CPU
run with no flags reached only t 0.0 in 50 minutes), so the run needs
hours. The GPU (WebGPU) and the CPU part are far (the lattice breaks on
WebGPU) — a bug for Opus, not to be fixed overnight.

**G1, stopped (2026-12-07).** Not pushed to `master`: the step's check
could not be completed. The scene reaches JOINS_BIG on `--gpu` (29
colours, 3142 batches in 6 phases (868 big); a temporary print, removed
before committing, said `JOINS_BIG: 868 big batches`) and runs there and
in the browser, but the CPU's timeline is not feasible (a CPU frame at
120000 particles is far too slow) and the WebGPU runs part far from
`--gpu` (broken 213968 by t 0.5; 649 batches in 4 phases (0 big)).
The GPU and the CPU part far: a bug for Opus, not fixed overnight.

## Shapes as rigid bodies: a pose, the drawing walked from it (12) — planned (2026-12-06)

Why (seen in the demo's `shapes` scene, with the user): today's shapes
(10b) are a few corner particles held by distance joins. The joins are
stiff springs with a floor of softness (SURFACE_DISTANCE_COMPLIANCE), and
on a curve no flat shape keeps all its distances, so they fight: the
shapes jiggle (and gain energy over the hump, and fold at its apex, where
the kept links cut short across their strip). And they are drawn as
straight 3D chords between corners and flat triangles
across them, which cut through the hump or float over it: they read as
objects of their own, not as things on the surface.

The model. A shape is one point on the surface (its middle, the drawing's
centroid) and one angle there: a pose, with a velocity and a turning
speed, its mass and turning inertia the drawing's (`shapeArea`,
`shapeMass` as now). Every point of its drawing has its offset from the
middle as drawn; it is placed by walking the surface from the middle
along that offset, turned by the angle, for its length (`move`, as a
particle moves, across cells, carrying the direction). Corners, points
along the edges and the fill are all placed so; nothing holds them to
each other, so nothing jiggles.

- Flat ground: exactly rigid. A smooth curve (the hump): the shape bends
  with the surface, smoothly and the same every run; its distances change
  by about curvature × size² / 6 (a flat shape cannot lie on a dome
  unstretched; the joins had that too, and fought it). No measure jumps
  as a corner crosses a cell: each point's place is continuous in the
  pose (10a's and 10b's `between` re-searched and jumped).
- Moving: the middle moves as a particle does, its angle carried by the
  walk (`move`'s carry): a shape slid round the hump comes back turned by
  the curvature it went round (the surface's holonomy: right, not a fault).
- Contacts: the shape's corners (round, by their radius) and edges (10a's)
  against particles, walls and other shapes, found as now from the placed
  points; a push at a point moves and turns the whole pose by where it
  lands (XPBD for rigid bodies, Müller et al. 2020: the effective mass at
  a point 1/M + (r × n)² / I, r from the middle to the point in the
  middle's chart, through the walk's carry). Friction likewise.
- An open edge: a corner whose walk runs off the surface is a contact with
  the edge, pushed back by what is left of its walk (no stacking: a shape
  has no particles to stop at one point).
- A circle: the middle and a radius, no corners; it does not turn to show.
- Drawn on the surface: the drawing cut into pieces about a cell across,
  each piece's points walked as above (the skin, as Skin draws it now, but
  placed by the pose, not bound to particles' triangles), so it lies on
  the surface, curving with it; far, filled and outlined as now.
- Where it fails: a shape too big for the curve under it. If two points'
  walks from the middle cross (a triangle of side 60 pushed into a throat
  30 across), the mapping folds and the drawing turns inside out; no
  rigid body fits there. Detected by its corners' distances drifting far
  from their drawn ones; then (open, the user to decide) it stops as at a
  wall, or breaks if breakable. Cone points (mesh vertices pinched hard)
  may kink a walk passing them: small on these meshes, to be looked at.

Steps, each checked (pictures, numbers) and written here before the next.
Contacts come before the real drawing: they are where the pose could
prove wrong, so they are proved on the CPU first; until 12b a plain
picture of the placed points is enough.

- **12a. The pose on the CPU, alone.** A shape body as a pose (no
  particles' joins); its points placed by walks; moved and turned, no
  contacts yet. Its corners' distances against the drawn ones measured
  each step (the check here, and later the sign of a shape too big to
  fit). Checked: a triangle of side 60 and a square over the hump and
  towards the throat: no jiggle (its corners' distances move smoothly,
  frame to frame), energy kept to the surface's floor, the turn carried;
  pictures of the placed points. Then 10b's particle shapes
  (`addParticleShape`, `"structure": "shape"`) and `addEdge` as a
  feature of its own are taken out (only the shapes used edges); the
  edge's contact maths is kept for 12c.
- **12c. Contacts with particles and walls.** Corners and edges against
  lattices, crates and laid walls; the open edge. Checked: shapes.json and
  shapes-stack.json (pushed, piled against a wall, struck, glancing),
  momentum and turn kept through a hit.
- **12d. Shapes meeting shapes** (was 10c): corner against edge, edges
  crossing. Checked: a square dropped onto a triangle's side, two planks
  crossed at speed, the pile of squares.
- **12b. Drawn on the surface.** The drawing in cell-sized pieces placed
  by the pose (WebGPU, WebGL2, OpenGL as the skins are now). Checked:
  close up over the hump, nothing through the surface; far, filled and
  outlined as now.
- **12f. On the GPU** (was 10d): one pose per shape, its points walked in
  the shaders, its contacts in the solver's. Checked: the timelines on the
  CPU and the GPU together; no frame waits.

## Side jobs

Small and on their own, done between 12's steps:

- **S1. Skins on the GPU, sent once.** The skins drawn solid go to the GPU
  every frame (the whole SkinSheet): sent once, again only when the bodies
  or what is solid change (a body added or removed, a break, the solid
  look switched). Checked: `tools/compare.sh` and `tools/compare.sh
  --gpu` all the same (the physics is untouched). `mobius-check` does not
  draw solid skins, so the pictures come from the demo
  (`~/workspaces/mobius-demo`, built against this tree with `make
  MOBIUS=../mobius`; its `tools/shot.sh` with `SOLID=1`, see its README):
  the creatures scene and the break scene, before and after, the same
  pixel for pixel, the break scene shot after its first breaks. Nothing
  is committed in the demo.
- **S2. Reads on WebGPU lag two or three frames** (the step before's copy,
  back late): a held body's pull drawn from where it was; find why a
  mapping takes that long, and shorten it. Report the cause before
  changing `WebGpuDevice`.

## Parked

Not to be worked on until there is a reason; kept so the reason is
recognised when it comes.

- **Too big to fit** (was 12e). A shape too big for the curve under it
  (its walks cross, its corners' distances drift far from the drawn
  ones; 12a measures that): whether it stops as at a wall or breaks, to
  decide with the user when a real scene meets it.
- **Jointed bodies of shapes** (was 12g): the creature's
  head one shape, its limbs chains as now, a limb's root held at a point
  of the pose. After 12f.
- **The fill and outline pass in Mobius.** It is the demo's (each pixel's
  shape, then filled or outlined by its neighbours); when a second user
  needs it, Mobius gives it (shader text for WebGPU and
  WebGL2, or a pass of its own).
- **Speed, measured once on a quiet machine.** The GPU's step on the
  Intel was seen at 73–111 ms on break.json against 11–25 before (the
  demo's dev server, headless, the machine busy: not a measurement), and
  WebGPU 20–30% slower than OpenGL natively (the joins two thirds of it
  on the Intel; suspects: WGSL zero-fills every local array, the walls'
  search has two of 64, and what is atomic in WGSL is read atomically
  everywhere). Natively OpenGL is there, so this matters only if the web
  is found slow.
- **The web's reach.** WebGPU without waiting (Safari's, so every iPhone
  browser's: no JSPI, so no GPU physics there):
  the setup and the readbacks asynchronous, then one build for all
  browsers. The physics in a worker (the page's thread waits on the
  thread pool). A build without threads (every object, the libraries
  too, without `-pthread`), and the library's interface to JavaScript.
  Taken up when iPhones become a goal.

Dropped: ranking the CPU and the GPU where both hold the display's rate
(`PhysicsChoice`: they tie, the CPU is kept, nothing wrong).
