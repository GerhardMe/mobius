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
| ~~T1. `tools/compare.sh`~~ (done) | Simple | no | — |
| ~~S1. Skins on the GPU, sent once~~ (done, then dropped with the GPU) | Simple | no | T1 |
| R1. The demo off the GPU's physics | Opus | yes: commits in the demo | — |
| R2. The GPU taken out of Mobius | Opus | no (decided) | R1 |
| R3. The docs and the dev shell after it | Simple | no | R2 |
| T2. Numbers that pass or fail 12 | Opus | yes: the user approves the numbers | T1 |
| 12a. The pose on the CPU | Opus | yes | T2 |
| 12c. Contacts with particles and walls | Opus | yes | 12a |
| 12d. Shapes meeting shapes | Opus | yes | 12c |
| 12b. Drawn on the surface | Simple, Opus reviews | no | 12a (by order, after 12d) |

G1, G2 and S2 dropped with the GPU's physics (below); G1's stopped work stays on its branch `night/g1-joins-big-stopped`, not to be merged.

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

## Off the GPU: the physics on the CPU only — decided (2026-12-08, with the user)

Why: every physics change was made three times (the CPU, GLSL, WGSL) and
checked three times, and most open work was keeping the GPU agreeing with
the CPU, not new physics. Nothing needs it: Displaced steps its creature
and bodies on the CPU (0.98 ms a frame) and never made a `GpuPhysics`;
Saddle has its own copy; only the demo and `mobius-check` use it. The old
measurements (`git show 09e11d9:docs/PLAN.md`, steps 2, 3, 5, 11): the CPU
(laptop i7, 8 threads) hump 3.0 ms a frame, break 4.6, drift 18.6, 33 ms
at 1,764 particles; the Intel UHD 620's GPU a near flat 11–25 ms a step;
the RTX 2080 ahead on busy scenes (break about 6 ms, creatures 168 fps
against 40). Every scene here (42–864 particles) and Displaced's are the
CPU's. The web stays: the CPU's physics runs there as WebAssembly, within
about a sixth of native. Many cheap particles (Displaced's fog) would be a
kind of their own on the CPU (pushed by bodies, not meeting each other),
not full physics particles: planned when wanted.

- **R1. The demo off the GPU's physics** (`~/workspaces/mobius-demo`,
  its commits approved first): the physics always on the CPU; the bodies
  drawn from `meshBodies` on WebGPU as on WebGL2 (view.cpp already falls
  back to it); `PhysicsChoice`, `setGpu`, `GpuPhysics` and the waits for
  it gone, and JSPI if only the GPU needed it (then one build for every
  browser, Safari's too). Checked: `tools/shot.sh` with `PHYSICS=cpu`
  before and after, the scenes the same (creatures, break, shapes;
  solid and not); the demo built against the tree of R2.
- **R2. The GPU taken out of Mobius.** Gone: `gpu/gl*`, `gpu_device`,
  `gpu_physics`, `physics_choice`, `webgpu_*`; the check's
  `gpu_context`, `webgpu_context` and its flags (`--gpu`, `--webgpu`,
  `--profile`, `--no-wait`, `--late-reads`); `tools/web-check.sh`;
  `ParticleWorld::Gpu` and what serves it (`setGpu`, `gpuCurrent`, the
  changed flags, the late reads, what is kept "not fetched"). Kept and
  moved out of `gpu/` (to `draw/`): `BodyDrawer::Look` and `meshBodies`.
  The Makefile without `WEBGPU`, SDL2 and wgpu-native. Checked:
  `tools/compare.sh` on the CPU, every scene `same` (nothing the CPU
  steps changes); `make wasm` and its check in Node, the same as before.
- **R3. After it:** README, DESIGN.md (its GPU sections to a paragraph:
  why there is none, and the web's lessons that still hold), AGENTS.md,
  the flake (libGL, SDL2, wgpu-native out; emdawnwebgpu kept while the
  demo takes its dev shell from here). Displaced pins an older Mobius and
  builds it with `WEBGPU=0`: told what changed when it updates.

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
  by the pose (`meshBodies`, as the skins are now). Checked:
  close up over the hump, nothing through the surface; far, filled and
  outlined as now.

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

**S1, done (2026-12-08).** The skin part of the FILLED buffer (the
SkinSheet's words: its corners, its triangles, its shapes, its chains,
after the selected bodies' triangles' words) is sent only when it
changes: `GpuPhysics::drawBodies` writes the filled part from the start
each frame as before, and the skin part at its offset (with
`GpuDevice::write`) only when its words or its offset differ from the
last sent, or the buffer grew (growing loses what it held). The last
sent words, their offset and the buffer's size are kept in `GpuPhysics`
(`sentSkin`, `sentSkinBase`, `filledCapacity`), not in the SkinSheet: the
night's version kept them in the sheet, so a new `GpuPhysics` given the
same sheet (a scene reloaded, the physics switched) would never have
sent it. A break does not change the skin words (the tear is read at draw
time from the particles' distances), so it sends nothing. No shader
changed.

Checked: `tools/compare.sh 82c8fbd` and `tools/compare.sh 82c8fbd
--gpu`: all eight scenes `same`, exit 0. The demo (GPU physics,
`SOLID=1`, base 82c8fbd against this tree): the creatures scene
byte-identical; the break scene at 2 s is not pixel-stable from run to
run on the GPU's physics (the night saw ~10–100 of its pixels
move between two shots of one build), so the check was loosened (with
the user) to "base against new differs no more than run against run":
base/base 0, new/new 41, base/new 0 and 41 pixels. A temporary print (removed) in
the demo's break scene over 4 s: the skin sent once (48929 words) in 180
frames and more, through the first breaks; before, every frame.

## Parked

Not to be worked on until there is a reason; kept so the reason is
recognised when it comes.

- **Too big to fit** (was 12e). A shape too big for the curve under it
  (its walks cross, its corners' distances drift far from the drawn
  ones; 12a measures that): whether it stops as at a wall or breaks, to
  decide with the user when a real scene meets it.
- **Jointed bodies of shapes** (was 12g): the creature's
  head one shape, its limbs chains as now, a limb's root held at a point
  of the pose. After 12d.
- **The fill and outline pass in Mobius.** It is the demo's (each pixel's
  shape, then filled or outlined by its neighbours); when a second user
  needs it, Mobius gives it (shader text for WebGPU and
  WebGL2, or a pass of its own).
- **Faster physics on the CPU**, when a scene needs it: a fast path on
  flat patches (Displaced: about twice its old flat space), the physics on
  a worker in the browser.

Dropped: everything on the GPU's physics (G1, G2, S2, 12f, its speed,
WebGPU without waiting), with it (2026-12-08).
