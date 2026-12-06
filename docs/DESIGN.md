# Design

How Mobius's engine works, why it is built so, and what was learned
building it. It was pulled out of Saddle (`github.com/GerhardMe/saddle`, at
53afcb1; Saddle's map view, editor and program are not part of it), which
came out of the game Displaced (its `docs/CURVED_SPACE.md`, stage E, has
the early history). What is still to be done is in `docs/PLAN.md`.

## The surface

A surface is a triangle mesh (OBJ; `Surface::load`, scaled to level units).

- **Charts.** Each triangle has its own flat 2D chart (`Surface::charts`):
  x along its corner 0 to 1, y the outward normal crossed with x
  (counter-clockwise seen from outside). Across each side a chart knows the
  turn and shift into its neighbour's (`turnCos`, `turnSin`, `shift`,
  `twin`), so the neighbour can be laid flat beside it.
- **A point** on the surface is a `SpacePoint` `{cell, p}`: a triangle and a
  point in its chart.
- **geometry-central** does the heavy geometry: loading, geodesic tracing
  (`Surface::trace`, `walk`, `aim`), the log map in `fillRegion`.
- **A surface ray** (`surface/surface_ray.hpp`, `walkSurfaceRay`) runs
  straight across a triangle in its chart, leaves by the side it heads out
  through, and is turned and shifted into the next chart: it follows a
  geodesic. It stops where it has gone its length, or at the open edge.
  "Gone its length" is tested as `reach < leave` within the triangle, not
  by summing distances: summing left a hair short and carried points across
  sides they never reached.

## Walls

- Walls are straight stretches **filed by the triangle they cross**
  (`SurfaceWalls`: ends as corner weights). A drawing laid on a surface has
  its sides walked as geodesics and cut into such pieces.
- The surface's **open edge** (a side with no neighbour) is a wall too:
  what reaches it bounces off.

## The particle engine (`particles/`)

`ParticleWorld`: particles (position as a SpacePoint, velocity in its own
chart, inverse mass, radius, drag, body, collision category and mask) held
by constraints, solved by **XPBD** (extended position-based dynamics).

### The step

- A frame is cut into steps of at most 1/60 s, each into **32 substeps**
  (at 8, a rigid lattice thrown at a wall at 150 units/s stretched 18%; at
  32, 0.1%). Each substep: springs pull, particles move by their velocity
  (a step along the surface, the velocity carried into the chart reached),
  every constraint is solved once, then contacts and bounces.
- **Each correction changes the velocity directly** (Δ/h added), rather
  than velocity being taken as a difference of positions: at 32 substeps a
  particle moves hundredths of a unit a substep, and positions hundreds of
  units out are good to ~1e-4 in floats, so drag was lost in rounding.
- **Islands:** the constraints fall into groups that share no particle
  (union-find, `findIslands`, redone when constraints come or go). With a
  thread pool they are solved at once, each in its order, so the result is
  bit for bit the serial one.

### Constraints

- Distance (two particles kept apart), angle (at particle j, the angle from
  i to k), pin. Each has a compliance (0 rigid); they can be removed (slots
  reused).
- An angle is **unwrapped**, followed through ±π (or a squashed shape
  turned inside out and stayed so); it has XPBD damping and a limit.
- **On a surface, compliance has a floor** (`SURFACE_DISTANCE_COMPLIANCE`
  1e-6, `SURFACE_ANGLE_COMPLIANCE` 1e-4). Where curvature leaves no shape
  that keeps all of a rigid body's constraints, rigid ones fight each
  substep and, as each correction also changes velocity, gain energy (a
  lattice pushed onto a hump at 27 units/s came away at 37). The floor is
  the world's (`ParticleWorld::distanceFloor`, `angleFloor`, set before
  constraints are added): a surface flat throughout (a host's flat map made
  a mesh) takes 0, where the floor only made rigid things floppy.

### Contacts

- Particles of different bodies meet; of one body too, unless a distance
  joins them (so a squashed soft shape cannot fold through itself) or the
  body is marked as not meeting itself. Categories and masks as Box2D's;
  `WALLS` in a mask meets the walls. Two bodies can be kept apart
  (`setApart`).
- **Finding pairs:** once a step (`gatherNearby`), through a grid of cubes
  as wide as the farthest reach, each particle against the 27 cubes round
  it, in the order of a search of every pair, so contacts are solved in the
  same order as that search would.
- **Position and speed apart.** A contact moves the particles apart without
  changing their speed (`place`); speed is a pass of its own: two particles
  still closing have that speed taken off, shared by their masses
  (inelastic, momentum kept); a wall's bounce reflects `restitution` of the
  speed the particle came in with. Taken as speed (XPBD's way), a push out
  of an overlap came out as overlap / substep time (1/1,920 s), and freed
  particles flew off at thousands of units/s.
- **Edges** (`addEdge`: a capsule of two particles' radii between them,
  used by shape bodies). A particle of another body is measured against it
  in the particle's chart (both ends by `between`), pushed from the nearest
  point, the edge's share split between its ends by where the point falls
  (so the body turns); each edge meets the walls' corners near its ends.
  Candidates come from the same grid, after the particle pairs, so a world
  without edges steps as before. CPU only: a world with edges steps on the
  CPU. To be replaced by the shapes' pose (plan, 12).

### Stacked particles

A body laid on itself (every particle at one point, as a creature placed
past the open edge is) once blew up: no way between two particles at one
point, the edge laying them in a line, corrections taken as speed flinging
them at 10⁴ units/s, and the pair grid growing until every particle was a
candidate against every other. Now:

- Two particles at one point (a contact, a distance) are pushed apart along
  `apartWay` (their spots on a sunflower: a stack opens out round its
  point, the same every run); such a distance is not tested for breaking.
- A correction may make a particle at most `CORRECTION_SPEED` (500 units/s)
  fast, or keep it as fast as it was; it may always slow it (a cap both
  ways kept the solver from taking back an overshoot).
- The pair margin is at most `MARGIN_RADII` (16) of the widest radius.
- A contact in two cells whose 3D distance is already a twentieth past
  touching is not measured along the surface.
- A body opening out is not judged for breaking (`markStacked`, once a
  step): one whose distances read far from their rests *on average* is
  marked past a fifth, at ease under a tenth. A crack is local and leaves
  the mean at a few per cent; an unfolding is not. Its joins are still
  solved, which is what opens it.

The sunflower, the speed cap and the margin are in the GPU's shaders too;
`unfold` keeps its queue and marks per thread. A creature stacked at the
hump's edge now steps in at most 67 ms, one stacked in the open in 6. None of this changed a scene's timeline.

### Breaking

- Per body (`ParticleWorld::setBreaking`). The solver measures each
  constraint's error anyway; one past its body's limit (a distance's
  stretch as a share of its rest, or its squash past `COMPRESSION` (3)
  times that; an angle's bend) is marked, and after the substep each one
  marked is removed, a distance with the angles resting on it.
- Each break costs its body's fracture energy (Griffith's;
  `Breaking::energy`), taken from the kinetic energy of the particles it
  held relative to their mass-weighted mean velocity (momentum kept: a
  crack is internal).
- A body then falls into pieces by its distances (union-find); the largest
  keeps its id, the others take new ones, angles across pieces go. How far
  a body breaks, into chunks or grains, is its limit's doing.

### Springs and the grab

- **Springs:** a particle pulled to a moving point with a capped force,
  optionally pushing back on another particle (holding, grips).
- **Grab** (`particles/grab.hpp`): a body held by a pointer, pulled to the
  point of the surface under it (`Surface::pick`: a ray against every
  triangle) by springs scaled to the mass they pull (a mass on a 3 Hz
  spring, damped to just not swing, at most 800 units/s²).
  - By a grip: the particle grabbed and those within 6 units, the body's
    mass shared; let go, it keeps its speed.
  - By the whole body: each particle to its slot round the target, laid
    out as round the point first grabbed and carried along the target's
    path, so it does not turn; let go, it stops.
  - Each frame the pull eases to what the grip's joins bear (a third less
    past 0.6 of the way to breaking, a tenth more under 0.3, starting at
    5%): pulled at its cap from one particle, a strong lattice tore in half
    a second.
  - Paused, the held body is stepped alone (`stepAlone`: the others held
    still for the step), so it still meets the walls and the others.

### Space: `ParticleSpace`

What the engine asks of space: `move` (walk, carrying a vector), `between`
(the way from a to b in a's chart, with the turn from a's chart into b's),
`position` (3D, for finding pairs), `wallsNear`. `SurfaceParticleSpace`
answers on a mesh, from one array of `MeshCell` (each triangle's chart,
sides, neighbours and frame in one record):

- `move`: a move that ends in the triangle it starts in is an addition
  (nearly all are); else the surface walk.
- `between`: in one triangle, the difference; a neighbour, unfolded across
  the shared side (exact); farther, the 3D offset laid into a's plane at
  its chord's length (off by the curvature's square, nothing at a few
  units). The turn likewise (none, the side's, or from the two planes'
  axes).
- `wallsNear`: the triangles round p unfolded into its chart while their
  sides are within reach, their walls (and open edges) brought along.
- **Links.** Each join keeps how its other particles' charts lie in the one
  it measures from (`ChartLink`), worked out again only when one of them is
  in another triangle (about 0.35% of its measures).
- **Long joins** (past `longJoin`, three cells across) keep their link and
  **carry** it as their particles cross cells (`carryLink`: the side each
  end crossed composed onto the link, as `move` carries a crossing vector),
  so the measure does not jump where the shortest way would change.
  - A carried measure is checked against the searched way: one over it past
    `KEPT_OVER` (a five-hundredth of the rest) has gone the long way round
    a cone point, and is searched afresh.
  - One *under* the searched way (the straight line cutting short across
    the link's strip, at the hump's apex) is left: the body rides the
    crossing out squashed, smoothly; re-searching there jolts worse. Open:
    measuring the shortest way *within* the strip would fix it without a
    jump.

The engine's data are held as the GPU holds them: `Particle` and
`Constraint` plain records of 4-byte numbers (asserted), and `MeshCell`.

Measured on the CPU (Displaced, hump map, ~300 particles): the surface's
geometry was over half the cost; the fast `move`, `between` with the turn,
and islands on threads took the physics from 9.9 to 4.7 ms a frame.

## The physics on the GPU (`gpu/`)

- **One `GpuPhysics`, two devices.** What it asks of the GPU goes through
  `GpuDevice` (buffers by binding, runs of dispatches, readback slots):
  `GlDevice` (OpenGL 4.3, GLSL, a memory barrier between dispatches,
  fences) or `WebGpuDevice` (WGSL, one compute pass a run; uniforms a
  256-byte slot each, bound at an offset; readbacks mapped). The WGSL is
  the GLSL line for line, so both give the same timelines; where WGSL
  differs (typed atomics, a weak compare-and-swap, pointers for out
  parameters) is listed in `webgpu_shaders.cpp`.
- **The data stay on the GPU.** The buffers are copies of the CPU's arrays
  (4-byte numbers; std430 lays them out the same). The world
  (`ParticleWorld::gpu`) fetches particles and constraints only when
  something reads or changes them, and reads a few bytes a frame (how many
  broke).
- **The solve order differs from the CPU's,** so results are near, not
  equal (`hump.json` equal to its printed decimal; energy through the
  throat within 0.1%):
  - joins by colour (greedy, no two of a colour sharing a particle) within
    a workgroup per batch of islands, held in shared memory; a body of more
    than 512 particles is cut into pieces along a walk through its joins, a
    workgroup a piece, the joins across the cuts in a second dispatch
    (`JOINS_BIG`);
  - contacts all at once, each particle summing its neighbours' pushes.
- **Unfoldings** between particles are searched in a pass of their own and
  kept in a hash table on the GPU (the search inside the joins' shader made
  it four times slower, run or not). A pair not kept yet is measured by its
  3D offset that once; across a sharp fold that is up to 29% short, so such
  a measure never breaks a join, and one plainly wrong (a distance off its
  rest by over 5%, an angle turned over 0.1 rad in a substep) leaves the
  join alone that substep.
- **Long joins' links** carry and check on the GPU in the joins' `links`,
  behind `#ifdef JOINS` so the other programs compile as they did.
- **Stacked bodies:** the marks are the Mark passes; a marked body's joins
  measured far are solved by their 3D offset. The mark only reads (through
  a join's own link or the 3D chord).
- **Breaks** are done on the GPU in their substep (marked, their resting
  angles with them, their cost taken from their particles). The world reads
  a frame's breaks a frame late and does the bookkeeping (bodies split) on
  its own copy of the topology, given back as patches.
- **No frame waits.** What only reads is served from a snapshot of the
  step before (`ParticleWorld::lateReads`). What changes the world fetches
  it first, but for velocities and masses, which are patched in place
  (`setMotion`: a grab let go, `stepAlone`). With `waitForBreaks` off (the
  browser) a snapshot is read only when its mapping is back (two or three
  frames there), and the newest back is never written over.
- **What falls back to the CPU:** obstacles, springs other than the grab's,
  edges.
- **WebGPU's buffer limit** (8 storage buffers promised, 10 to 16 given):
  each program is its library cut down to what its entry point reaches,
  its layout read from what is left (the joins use 9). In the browser,
  waiting suspends through JSPI.
- Measuring: `mobius-check scene.json out.png --gpu --profile`.

### Drawing the bodies, and switching

- The bodies are drawn where the physics is: on the GPU a compute pass
  (`BodyDrawer`) writes their triangles into the vertex buffer the host
  draws, laid out by layer; on the CPU `meshBodies` makes the same ones in
  the same order. A host draws one vertex buffer either way, and nothing is
  read back.
- **The Structure look:** a particle is a dim halo at its true radius
  (where it collides) with a bright core (0.4 of it), its joins ribbons
  0.22 of the radius wide, coloured from the body's colour to blood red by
  their share of the way past a tenth to breaking (`CALM`;
  `forEachDistanceStrain`, `forEachAngleStrain`).
- Halos, joins and cores lie along the surface: a rim's corners and a
  join's middle are walked out from the particle (`move`; on the GPU the
  physics' `go`), so over a fold they bend with it. A body is lifted half
  its radius towards the camera, its layers 0.15 of the radius apart,
  moved along the ray to the eye (so nothing moves on screen): a walked
  fan is a chord, up to a third of the radius under the surface.
- `setGpu` moves a running world between the two: the GPU's copy fetched
  first (it is newer), given to the new one at its first step.

## Bodies from drawings (`particles/particle_shapes`)

Every body is particles and joins (distances, and angles round each
particle), laid out from a point by steps along the surface, so on a
curved surface it lies on it and keeps its shape locally. A filled body
keeps its triangles (to outline it when selected, to freeze it).

- **Structures** (`Structure`):
  - triangular lattice, spacing apart;
  - square with both diagonals;
  - irregular: Poisson-disc points (Bridson's, started from the lattice's
    so every part is filled) joined by their Delaunay triangulation, so
    cracks do not run along rows;
  - **fitted**, the default: points along the outline a spacing apart at
    least, each stretch between sharp corners (over 30°) cut into even
    steps (corners exact, a circle's points even), the lattice inside at
    least a spacing from the outline, joined by Delaunay up to 2.5
    spacings, a triangle kept only if its middle and its sides' middles
    are inside (so none bridges a gap);
  - chains, balls (a centre and a ring).
- The Delaunay triangulation (Bowyer–Watson) nudges its points by a
  ten-thousandth of their spread first: four points on one circle made its
  circle test a coin toss (a 51-point circle came out as 5,326 triangles).
- **A drawing as a body:** its closed outlines filled in the body's
  structure in the drawing's own terms (its turn included), each point
  turned into the chart there through the surface's frame, so the lattice
  lies along the body, not along the triangle it starts in.
- **Frozen** (`"frozen": 1`): walls in its shape, never a body
  (`Scene::freeze`: the outline's edges walked along the surface from
  particle to particle; instant, no geodesic laying).
- **Shape bodies** (`addParticleShape`, `"structure": "shape"`; to be
  replaced by a pose, plan 12): not filled; the outline's corners
  (simplified) are its particles, set in by their radius, its sides edges;
  it never breaks. Its mass sits at the corners as far as they can carry
  the drawing's turning inertia, the rest at a middle particle that meets
  nothing, so mass, middle and inertia are the drawing's. Joined just
  rigid (a 2-tree: 2n − 3 distances, no angles): more joins than that have
  no shape that keeps them all on a curve, and fight. A circle is one
  particle as large as it.

## Laying drawings as walls (`shapes/`)

- A drawing is laid at a place: its corners walked from the anchor along
  their offsets turned into the anchor's frame (each at its true distance
  along the surface; 0.01 off at worst), each side the geodesic between
  corners (`aim`), each closed loop filled (`fillRegion`).
- The sides become walls by triangle (`SurfaceWalls`), the fills pieces by
  triangle (painted by the host).
- A hollow loop (its solid outside it) is not filled: round a wormhole's
  throat a loop encloses no one side.
- Laying is slow (the log map: ~23 s for the wormhole scene's nine
  objects), so it is cached on disk by a hash of all its inputs; raise
  `LAYING_VERSION` in `laid_cache.cpp` whenever laying changes what it
  makes.
- **`fillRegion`** fills with the log map, measures the fill on the surface
  against the loop's drawn area, and where it is off by more than a tenth,
  or the loop crosses itself in the chart, fills again by unfolding the
  triangles and keeps the one whose loop does not cross itself, else the
  nearer. Why both:
  - the log map folds loops on meshes of long thin triangles (the hump's
    rings: a wall of area 314 laid out as 3.8), and is approximate on a
    coarse mesh even on flat ground (a thin wall folded over, its area
    right, so the area alone missed it);
  - unfolding is exact there but underfills on strongly curved meshes (the
    cow).
- Triangles a quarter or four times their size in the chart (against the
  centre's) are not filled: the log map squashes far ones to slivers.
- Before ear clipping, a loop's points on straight runs and doubled points
  are dropped (they made corners of no area, and clipping found no ear).

## Jointed bodies: what is numbered (`shapes/svg_shape`, `particles/skin`, `particles/jointed_body`)

A game binds its own things to a jointed body (its edges, eyes and limbs by
name), so how its parts are numbered is promised, and depends only on the
SVG file: not on the world, the spacing, the placing or a mirrored frame
(load's rotation and scale move the points, not the numbers). One
exception, the spacing: rigid parts too small to fill a lattice at that
spacing leave the body empty (below).

- **Parts:** `SvgShape::parts[0]` is "no part", then the `data-part` groups
  from 1, in document order, depth first; an outline is its nearest
  enclosing group's (`Outline::part`). (Displaced's `player.svg`: 1
  left-tentacle, 2 right-tentacle, 3 left-arm, 4 right-arm, 5 head.)
- **Outlines:** in document order, an element's subpaths in path order;
  `Outline::element` counts the shape elements (path, rect, circle,
  ellipse, polygon, polyline, line; not anchors) in document order, one
  giving no outline counted too (a title, style or text counts nothing).
  Points as written (turned and scaled), never resampled: a point within
  1e-4 of the one before dropped, a closed outline's last dropped where it
  lies on its first; so outline point k is the file's point k.
- **Limbs:** `JointedBody::limbs[i]` is the i-th part with a spine of at
  least two points, in part order; `Skin::chains[i]` its chain; particle k
  spine point k (root first), segment k from k to k + 1, angle k the joint
  at particle k (0 the root's). Where the rigid parts fill no lattice the
  body is empty: no limbs, an empty skin, no anchors.
- **Anchors:** in document order; `SvgShape::anchor(name)` finds the first
  of a name (names are not checked unique); `JointedBody::anchors[i]` is
  `SvgShape::anchors[i]`.
- **Outlines in the skin:** `Skin::outlinePoint[o][k]` is the point of the
  skin (`drawing.points`, `binds`) that outline o's point k became; -1 for
  an open outline, one triangulate leaves out, or a part with nothing to
  bind to. Points added splitting sides come after their part's and have
  no entry; the indices change with the spacing, so a game reads the map,
  never keeps an index from another build.
- **A game's own points** bind as the skin's do: `bindToChain(c, p)` for a
  limb's (chain c is limb c), `bindPoint(p)` for the rest (on a side or
  corner several triangles share, both take the first in the body's
  order).
- Particle indices are the world's; only their order within a limb is
  promised. The rigid lattice's particles and triangles (and the skin's
  points over it) may change with the engine; the parts, limbs, chains,
  anchors, outline points and the outline-to-skin map will not.
- **Posed,** a point also gives the skin's turn there (`posePoint` with a
  `SkinTurn`: the drawing's x axis in the posed point's chart, and its
  hand), so a game can turn an edge's normals and texture frame with the
  skin: on a chain the curve's tangent against its rest tangent at the
  same place (the fold guard moves points, it does not turn them), in a
  triangle that triangle's rotation from rest (its stretch left out),
  carried along the walk into the posed point's chart.

## Lessons of the surface and the physics

- **Way and turn from one unfolding.** Two particles' way and the turn
  between their charts must agree, or a join's corrections do work of
  their own: through the throat an 18% gain of energy came from a 3D-offset
  way and a projected-axes turn.
- **Curvature fights rigidity.** A flat shape cannot lie on a dome
  unstretched; rigid constraints that cannot all be kept gain energy (hence
  the compliance floor, just-rigid shape bodies, and the pose of plan 12).
- **`between` far across a curve jumps** as an end crosses a cell (its
  unfolding takes another path): up to 1.2 units at 30 across the hump's
  crest. Long joins and edges measured by it jolt; kept links carry the
  measure instead.
- **What bent space does:** a body pushed over a gentle hump goes over it,
  bent aside (30–50 units over 300) as geodesics are, its strain under 1%.
  A nearly rigid lattice pushed into a wormhole's throat is turned back at
  the rim; a softer one (2e-4 / 2e-2) bends and goes through.
- **Mesh quality matters to the heat method:** long blunt triangles (over
  120°) warp its log map, and so a laid fill (`hump.obj` until its cells
  were split along their shorter diagonals; `tools/gen_surfaces.py`).
- **Laying a flat drawing** is exact on flat ground (under 0.05%) and 1–3%
  off over the hump and round the throat (it grows with the distance from
  the anchor); one running off an open edge is cut there.
- **Rays far out on a curved surface** (a cow's legs, horns) spiral and
  sparkle: true to the surface, not the mesh's resolution.

## Lessons of the GPU and the web

- **Nothing in a frame may fetch the GPU's world:** `particles()` and
  `constraintList()` do (they wait and hand everything back), so
  bookkeeping after a break reads `particlesKept()` and the lists it is
  given. One such fetch in `giveBodies` both waited and changed the steps
  after.
- **A shader pass must not touch what the solver uses.** Making a link
  looks the pair up in the search's kept unfolds and asks for it if
  missing: a pass that only meant to measure changed the search's queue,
  and the steps after, by a hair. Measure through a join's own link, or the
  3D chord.
- **A branch inside the measure's arithmetic** changes what the shader
  compiler makes of the code around it: scenes that never take the branch
  drifted by a hair. Keep decisions out of the arithmetic (in the links, or
  as a word read beside it).
- **Limits met:** 16 storage buffers a shader on NVIDIA's (WebGPU promises
  8; the joins use 9); WebGPU's uniform slot (`WebGpuDevice::Slot`, 256
  bytes) is full; the physics' bindings run to 21 (21: the bodies' mark
  scratch), the draw's from 22. A new number for a pass goes into a buffer
  or a constant. WGSL reserves more words than GLSL (`ref`).
- **Atomics decide which joins break first,** so a big crash
  (`bench/big.json`) differs from itself run to run on OpenGL; the scenes
  do not. Chaotic scenes (drift's crush) magnify any hair into different
  break counts: compare a change's timelines line for line against the
  build before it, never against a memory of them.
- **The wasm build** repeats itself exactly but its maths library
  (Emscripten's musl: `sin`, `cos`, `atan2`, `acos`) rounds some results
  otherwise than glibc, so its timelines are the native ones until
  something breaks, then near. The engine's own trigonometry
  (`core/fast_math.hpp`) everywhere would make them the same, changing the
  native timelines once.
- **The browser's WebGPU (Dawn) is stricter** than wgpu-native (a mapped
  range asked for twice). emdawnwebgpu forgets a mapping unmapped while
  pending and mapped again before its rejection returns (the buffer then
  never unmaps): `WebGpuDevice` retires such a buffer and gives the slot a
  new one.
- **Mesa's Intel driver** counts no compute work in a time-elapsed query
  and writes its timestamps before the work: GPU times there come from
  WebGPU's timestamp queries only.
