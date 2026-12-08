# Plan

What is still to be done, and what was decided on the way. Done work is
not kept here: the code, `docs/DESIGN.md` (how it works and the lessons)
and git's log hold it; this file as it was before this clean-up, every
step with its checks and numbers, is `git show 09e11d9:docs/PLAN.md`.

## Working on it

Read AGENTS.md first: a step at a time, each checked (pictures,
numbers) and written here; headless only.

- Where things are: skins `particles/skin.*` (Skin, SkinSheet), jointed
  bodies `particles/jointed_body.*`, shapes `particles/particle_shapes.*`,
  the drawing reader `shapes/svg_shape.*`, triangulation
  `shapes/triangulate.*`, the bodies' drawing `draw/body_mesh.*`.
- Checks: `mobius-check scene.json out.png` prints a timeline;
  `mobius-check scene.json --skins` the skins. A change meant to keep
  behaviour passes `tools/compare.sh` (every scene `same` against the
  commit before it). Never `git stash` the work. Scratch programs linked
  against libmobius.a are kept out of the repo.
- Test data: tools/data (Mobius's checks only).

## Who does what, and in which order

Every open step is listed here. "Simple" means a smaller model (Sonnet)
can do it unattended, for example overnight. "Opus" means it needs
judgement: an investigation, or physics that may turn out wrong. "Ask
first" means the user approves the approach before any code is written:
the agent writes its plan here, then stops.

| Step | Who | Ask first | Needs first |
| --- | --- | --- | --- |
| ~~T2. Numbers that pass or fail 12~~ (measured: below) | Opus | — | — |
| ~~12a. The pose on the CPU~~ (done) | Opus | — | — |
| ~~12c. Contacts with particles and walls~~ (done) | Opus | — | — |
| ~~12d. Shapes meeting shapes~~ (done) | Opus | — | — |
| ~~12b. Drawn on the surface~~ (done) | Simple, Opus reviews | — | — |
| ~~12e. Cone points: corners hopping over the mesh's vertices~~ (done) | Opus | — | — |
| ~~A shape grabbed anywhere~~ (done) | Opus | — | — |

Where it stands (2026-12-08): nothing open. The engine has what the user
asked for: fixed walls laid from drawings, soft and breakable bodies of
particles, rigid shapes (a pose; circles are one big particle), all on
the CPU, natively and on the web. What is left is parked (below) or the
hosts' (the user: skins and rendering are not the engine's).

Done lately: `tools/compare.sh` (2026-12-06); the GPU taken out
(2026-12-08, below).

**T2. Numbers that pass or fail 12.** Started (2026-12-08): today's
shapes measured first, each alone for 10 s at 30 units/s, drag 0 (a
scratch program, kept out of the repo: every frame its joins' 3D chords
and searched lengths against their rests, the chords' change and jolt
frame to frame, its kinetic energy).

- Flat ground: exact (sides within 0.001%, energy constant). A lone
  particle and a circle (one big particle) over the hump: energy constant
  to 0.00%.
- Over the hump, before: a triangle of side 60 left 14% stretched and
  growing back on flat ground, energy −5 to +6%; a square of 30, 25%.
  The cause: a long join's carried link turned by the curvature between
  its ends' paths (DESIGN.md, Long joins). Fixed by easing it towards the
  searched link (`LINK_EASE`).
- After, with the middle particle also gone (the user's call: all the
  mass on the corners, turning inertia 3–4 times the drawing's): triangle
  sides within 2.5% (chord 7.9%), energy −7 to +59%, worst change a frame
  1.7%; square within 2.1%, energy −12 to +24%, 1.9% a frame. Without the
  link fix: 14% and 23% stretched, energy −9% and −8%.
- So corners held by distances are exact on flat ground and rough on a
  curve whatever the measure does: the mesh's measure of a long way is not
  consistent from place to place, and the solver chasing it gains energy.
  The user chose the pose (12), the corner-particle shapes scrapped.
- The pose (2026-12-08), the same runs: flat ground exact (corners'
  distances to 0.000%, energy 0.000%); over the hump a square of 30 keeps
  its energy to +0.06% (triangle and square alike), its corners bending
  with the surface up to 5.5% at the crest and back to 0.1% after; its
  corners hop by up to 0.43 units as their walks sweep over the mesh's
  vertices (12e), worst change a frame 3.6% of a side, there only.

**A shape dragged from anywhere on it** (saved by the user for after 12):
done (2026-12-08). `ParticleWorld::shapeAt` finds the shape at a point
and where on it; `Grab::startOnShape` holds it there by one spring at
that point, its turn slowed as a grip's (DESIGN.md, Springs and the
grab). Checked (a scratch program, flat and over the hump): a triangle of
60 held near a corner and dragged at 60 units/s swings until the hold
leads and settles, the hold on the pointer when it stops; held whole it
does not turn; let go, thrown or stopped. `tools/compare.sh` all the
same.

**Rules for a simple agent working unattended:**

- One step per session, exactly as written here. If the step turns out
  bigger than written, or needs a decision, stop and write what was
  found under the step.
- Work on `master`. Commit when the step's checks pass; a step's
  commits are pushed only once they are checked. Work that does not pass
  is kept on a branch `night/<step>-stopped`, never on `master`. Never
  force-push or rewrite pushed history: git's history is the way back.
- A change meant to keep behaviour must pass `tools/compare.sh`. Never
  change a check, a scene or a threshold to make a step pass.
- At the end, under the step here: what was done, the check's output, and
  anything left open.

## Shapes: decided (2026-12-05, with the user)

Large, simple bodies that move cheaply: a triangle, a square, a polygon
from a drawing, a circle; and jointed bodies made of them.

- A shape is an atom: it does not break (what breaks is made of node
  particles: lattices, fills).
- A shape is frozen or moving, as its scene's entry says: frozen ones are
  laid as walls (the scenery), moving ones bodies; one drawing either way.
- A circle is uniform: nothing about it turns to show; it does not roll.
- The creature's head: one shape, its eyes pieces of its drawing on it.
- What is there now (12, 2026-12-08): shapes as a pose
  (`ParticleWorld::Shape`, `addShapeBody`, `"structure": "shape"` in a
  scene); the corner-particle shapes and `addEdge` are gone.

## Off the GPU: the physics on the CPU only — done (2026-12-08, with the user)

Why (DESIGN.md, "The GPU: tried, and taken out"): every physics change
was made three times (the CPU, GLSL, WGSL) and checked three times, most
open work was keeping the GPU agreeing with the CPU, and nothing needed it
(Displaced steps on the CPU; every scene here is the CPU's). The web stays:
the CPU's physics runs there as WebAssembly. Many cheap particles
(Displaced's fog) would be a kind of their own on the CPU (pushed by
bodies, not meeting each other), not full physics particles: planned when
wanted.

Done: `gpu/` gone (OpenGL, WebGPU, `GpuPhysics`, `PhysicsChoice`), and
`ParticleWorld`'s side of it (`Gpu`, `setGpu`, `lateReads`, the fetches
and the changed flags, `particlesKept`); `meshBodies` and its look
(`BodyLook`, was `BodyDrawer::Look`) moved to `draw/`; the check's GPU
flags, `tools/web-check.sh`, `tools/serve.mjs` and the browser's check
build gone; the Makefile and the dev shell without OpenGL, SDL2,
wgpu-native, Vulkan, Chromium and emdawnwebgpu. Checked: `tools/compare.sh`
(base a118bb8) every scene `same`; `make wasm` and its check in Node,
every scene's timeline the same as the base's wasm build.

Left: the demo (`~/workspaces/mobius-demo`) is built on the GPU's physics
and the dev shell's emdawnwebgpu and Chromium; it pins an older Mobius
and is to be redesigned later, on `meshBodies`. Displaced pins an older
Mobius too and builds it with `WEBGPU=0` (now ignored); it never used the
GPU's physics.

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

Done 2026-12-08 at once, the user's call (the corner-particle shapes
scrapped): the pose, its contacts with walls, walls' corners, particles and
other shapes (DESIGN.md, Shapes). Checked: the measurements under T2;
`tools/compare.sh` every scene but the two shape scenes the same;
shapes.json (a triangle over the hump at 29.8 of 30 units/s, a plank
spun off a pillar, a crate struck by a lattice) and shapes-stack.json (a
triangle into a pile of squares against a frozen wall: pushed, one
knocked loose, nothing through anything) by their timelines and
pictures. Not drawn by `meshBodies` yet (12b), nor grabbed (after 12).

12c and 12d checked (2026-12-08), each case alone on the plane (a scratch
program summing momentum and turning momentum in 3D, and the worst
overlap of a shape with anything): a square into a lattice, squares
head-on (energy −49%: equal masses, inelastic) and glancing, a square into
a triangle's side, planks crossed at 120 units/s: momentum and turning
momentum kept to 0.001%, no overlap at any time; a square of 16 down the
throat (energy kept, corners within 0.24%) and one into the open edge
(bounced back). As scenes: `shapes-hits.json`, `shapes-throat.json`.
Found on the way: a shape's middle that landed exactly on a mesh vertex
stopped there for good (the walk through a corner had left it a hair
outside its triangle, and a walk from outside goes nowhere; particles
could too): `move` puts such a point back inside first. creature-edge's
and drift's timelines changed with it (drift by hairs after t 7;
creature-edge, a creature stacked on the open edge, chaotic either way).
And the shapes' energy drift (DESIGN.md, Shapes).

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
  Done (2026-12-08): `meshBodies` draws each shape as it meets things
  (DESIGN.md, Drawing the bodies), as its network or solid as one shape's
  samples. Checked with a scratch program: a picture close up over the
  hump's crest (the triangle of 60 bent over it, outline and round
  corners on it, nothing hidden by the surface), its points' heights (none
  more than 0.025 units under), and the solid look's samples last.
  The hosts' (not the engine's, the user): a shape's drawing as a skin
  of pieces in their own colours, its far look in a host's resolve pass.
- **12e. Cone points.** A corner's walk sweeping over a mesh vertex lands
  apart from one on the other side (the mesh's curvature sits at its
  vertices): up to 0.43 units on a square of 30 at the hump's crest. Ways:
  a finer mesh (the hops shrink with the angle each vertex holds), or a
  walk that turns smoothly through curvature spread over the triangles
  round a vertex. Report and propose before changing the walk.
  Done (2026-12-08, the user's go): corners placed along the smooth normal
  instead (DESIGN.md, Shapes): the largest step 0.042 units (was 0.43), a
  frame's worst change 0.24% (was 3.6%), energy and the hits' momentum
  as before, the cost the same (timed against the commit before, in
  turn). Particles' moves untouched.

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
- **Many cheap particles** (Displaced's fog, today its own): a kind of
  their own, pushed by bodies, not meeting each other; when wanted.
- **Faster physics on the CPU**, when a scene needs it: a fast path on
  flat patches (Displaced: about twice its old flat space), the physics on
  a worker in the browser.

Dropped (2026-12-08): everything on the GPU (G1, G2, S2, 12f, its speed,
WebGPU without waiting, the demo's fill and outline pass in Mobius: Mobius
has no graphics API).
