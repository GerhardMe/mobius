# Design

How Mobius's engine works, why it is built so, and what was learned
building it. It was pulled out of Saddle (`github.com/GerhardMe/saddle`, at
53afcb1; Saddle's map view, editor and program are not part of it), which
came out of the game Displaced (its `docs/CURVED_SPACE.md`, stage E, has
the early history). What is parked: `docs/PLAN.md`.

## The surface

A surface is a triangle mesh (OBJ; `Surface::load`, scaled to level units).

- **Charts.** Each triangle has its own flat 2D chart (`Surface::charts`):
  x along its corner 0 to 1, y the outward normal crossed with x
  (counter-clockwise seen from outside). Across each side a chart knows the
  turn and shift into its neighbour's (`turnCos`, `turnSin`, `shift`,
  `twin`), so the neighbour can be laid flat beside it.
- **A point** on the surface is a `SpacePoint` `{cell, p}`: a triangle and a
  point in its chart.
- **All of it is Mobius's own** (geometry-central, with Eigen, did the
  reading, the geodesic tracing and the log map until 2026-12-08): the OBJ
  read and checked manifold by `Surface::load`, walks by the surface ray
  below, `aim` by shooting, `fillRegion` by unfolding.
- **A surface ray** (`surface/surface_ray.hpp`, `walkSurfaceRay`) runs
  straight across a triangle in its chart, leaves by the side it heads out
  through, and is turned and shifted into the next chart: it follows a
  geodesic. It stops where it has gone its length, or at the open edge.
  "Gone its length" is tested as `reach < leave` within the triangle, not
  by summing distances: summing left a hair short and carried points across
  sides they never reached.

- **A mesh without UVs** (a sphere or torus made for a new map) has no
  map frame: `Surface::frame` lays the world's +x onto the triangle (its
  +z where the triangle faces along x) and `direction` gives none (it read
  past its arrays, and bodies dropped there were laid out along zero).

## One-sided surfaces (a Möbius strip)

- **A mirror across a side:** where two triangles run their shared edge the
  same way round (their windings disagree, as along a Möbius strip's seam
  they must), the carry from one chart into the other is a mirror then a
  turn (`Surface::Chart::mirror`, `Turn`: apply, undo, after, inverse).
  Neighbours are found by the edge either way round. Everything that
  carries a vector between charts uses `Turn`: the ray walker (which also
  says whether it crossed an odd number of mirrors), the particle space's
  move, between, unfold, link and wallsNear, the engine's contacts and
  joins. On a two-sided surface no side is mirrored and every number is as
  it was (tools/compare.sh: the same to the bit).
- **Hands:** what is measured with a handedness flips its hand where its
  chart sees things mirrored against the one it began in: a particle's
  `hand` (an angle join reads its angle through its middle particle's
  hand, so a joint crossing the seam keeps its shape) and a shape's
  `hand` and spin (`carryAlong`). A shape's corner in a chart facing away
  from its middle's is placed through a mirror (`placeShapePoint`: the
  two charts' normals compared).
- **Normals:** a vertex's normal sums its fan's triangles with signs walked
  across the fan (flipped at a mirror), given back in each triangle's own
  sense; a drawn band keeps its normal on one side along its path
  (`meshBodies`), or its sides swap at the seam.
- `farBetween` (no unfolding reaches) mirrors only on a one-sided
  surface: a two-sided one's far parts may face apart (the wormhole's
  sheets) and mirror nothing.

## Walls

- Walls are straight stretches **filed by the triangle they cross**
  (`SurfaceWalls`: ends as corner weights). A drawing laid on a surface has
  its sides walked as geodesics and cut into such pieces.
- A laid drawing's **corners** are walked from its anchor, unless the host
  places them (`LaidShapes::Object::given`, e.g. each located through the UV
  layout): walked from one anchor, whatever lies behind a wormhole's throat
  bends round it (Displaced's caves with a wormhole: fills thousands of
  times their drawn area).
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
- **A still body can sleep** (`setMaySleep`, off unless a host asks): slower
  than 0.15 units/s for half a second, with nothing awake joined to it or
  near enough to touch it in the step, it is left out of the step
  altogether. Something coming near, a velocity, a pull or a changed rest
  angle wakes it. Displaced's four hanging curtain halves were 480 of its 774
  constraints.
- **A shape sleeps so too**, but only once slower than 0.02 units/s at its
  farthest corner (a thing adrift goes on drifting while the eye can tell).
  Its corners and the walls near them are kept from the step it fell asleep
  in. Woken by anything awake and free near it, a solid that moves (one
  standing by lets it sleep), a spring on it, a joint to something awake; and
  by the host giving it any velocity at all (a current's push in one step is
  small) or putting it elsewhere. Six still boxes: 0.039 → 0.002 ms a step
  on open flat ground.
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
  turned inside out and stayed so); it has XPBD damping and a limit. One
  solving turns it at most half a radian (`TURN_MOST`): its correction moves
  the particles straight along the gradients, so one far off made the joint
  longer than it was, and more so each substep, until a limb pushed out of a
  ball all at once lay strewn over the whole map (Displaced's caves, about
  one 30 s swim in a hundred). The scenes never reach it but the creature
  stacked at the hump's edge, which is thrown about either way.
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
  (`setApart`), a body's meeting itself switched (`setSelfContact`), and two
  single particles let pass (`setPassing`: a chain that meets itself, but
  for its near neighbours).
- **A particle inside a shape** (its middle past the outline: a limb hauled
  in) is pushed out through the nearest side, at most its reach a substep;
  pushed off that side the way it lay, it was driven on through. Where a
  shape's corners last lay is not used once the shape has been put far off.
- **A wall has the side a particle came from.** Each particle keeps where it
  stood once the walls last had it (`stood`); driven across one since (caught
  between two bodies, hauled round a corner), it is pushed back out on that
  side, and after the bodies' contacts put back where it stood (`keepSide`).
  Pushed off the wall as it lay, it was let through, then kept on the far
  side.
- **A cord's links meet the walls** (`addCord`: a limb, a chain hauled by
  something far heavier). With only its particles meeting them, two
  neighbours came to lie on the two sides of a corner and the limb hung there
  by the link between, drawn out to nine times its length by the head until
  something gave way. So, each substep:
  - a link is a capsule pushed off the walls' corners between its ends, on
    the side it lay on at the last substep's end, without friction
    (`pushOffCorners`): the limb slides round;
  - at the end a link newly across a wall is put back as it was, and its
    neighbours with it until none crosses (`keepCords`): a limb does not get
    across a still wall, whatever pushes it. (A solid's cross-section, as a
    door's, is met by its particles only.)
  - a particle pressed against a wall does not give to a shape or a particle
    that would drive it in (`pinned`): the heavy thing gives;
  - what is thin or small is not driven in between two neighbours like a
    wedge: a shape's corners always (`collideShapeLink`), a particle once the
    link is past `GAPING` (`collideLinkParticle`);
  - a limb hauled past `GAPING` (1.15) is gone along once more by place
    (`tightenCords`), slips along the walls without friction, and bends past
    its joints' limits rather than stretch; past `CAUGHT` (1.6) the shape its
    root is joined to is held back at the root, drawn there by at most its
    thickness a substep (drawn all the way at once, a head pressed on a
    wall's corner was hauled in over it), and not against a wall it is
    pressed on, where the limb gives as any (`shapePressed`: else a head in an
    alcove and its arm, taut round the post, held each other there for good).

  Away from walls and things, a limb swimming moves as before to the last
  digit kept (Displaced's `--creature-trace`). A cord costs a measure of each
  link a substep, and more only near walls (Displaced, four of 24 to 41
  particles: 0.1–0.3 ms a frame of 3.5).
- **Finding pairs:** once a step (`gatherNearby`), through a grid of cubes
  as wide as the farthest reach, each particle against the 27 cubes round
  it, in the order of a search of every pair, so contacts are solved in the
  same order as that search would. How far off a candidate is is asked first,
  who meets whom after: the near ones that meet are a quarter of them in a
  creature whose limbs hang about it.
- **A pair that cannot have met is not measured.** How far off pairs are looked
  for goes by the fastest point of all, so a creature of 168 particles that
  swings its limbs has some 3,300 pairs for one contact in every four substeps
  (Displaced, a swim of 30 s in its caves). Each keeps by how much the two were
  clear of touching when found (`Pair::spare`, straight through 3D), and is
  passed over as long as the two together are no farther than that from where
  they were then. Exact: a straight distance falls by no more than its two ends
  go, whatever moved them and through whatever cells, for where they are is
  read anew each time (the constraints' pushes, the cords', a grip's, a wall's
  are all in it), and what is over a twentieth past touching was passed over
  before too, or is farther apart than touching in one cell.
- **Counted and not built: the walls.** In that swim the creature is beside walls
  some 6% of the time; then a substep has about 400 tests of a particle by a
  wall, 1,600 of a link by a wall's corner and 1,600 of a link or a particle
  crossing one, guessed at a tenth of the step. Each wall's distance kept from the
  first look in the step would leave out 95 to 99.9% of them (tried beside the
  full answers, none wrongly). It is the least gain for the most code.
- **Position and speed apart.** A contact moves the particles apart without
  changing their speed (`place`); speed is a pass of its own: two particles
  still closing have that speed taken off, shared by their masses
  (inelastic, momentum kept); a wall's bounce reflects `restitution` of the
  speed the particle came in with. Taken as speed (XPBD's way), a push out
  of an overlap came out as overlap / substep time (1/1,920 s), and freed
  particles flew off at thousands of units/s.

### Shapes (`particles/particle_world_shapes.cpp`)

Rigid bodies that are not particles (`ParticleWorld::Shape`):

- **A pose:** a middle (the drawing's middle of mass) and the way its
  drawing's x axis lies there, a velocity and a spin, the drawing's mass
  and turning inertia. Its outline's corners are offsets from the middle in
  its own frame, each placed from the middle (`placeShapePoint`, below),
  the turn from the middle's chart into the corner's kept. Nothing holds corners to each other, so nothing fights the
  curve: on flat ground it is exactly rigid; over the hump a square of 30
  bends with the surface (its corners' distances off by up to 5% at the
  crest, back to 0.1% after) and keeps its energy to 0.06% (corners held
  by distances: +59%).
- **Moving:** the middle moves as a particle does, the axis carried by the
  walk and kept a unit, the velocity turned with it by a unit turn, only
  when the middle crosses into another triangle (the carry's rounding
  drained 0.9% of a shape's energy in 10 s; a turn a hair over 1, taken
  every substep, added 0.3%). Alone, a shape's energy is kept to 0.000%,
  flat or over the hump; through hits (a lattice struck, squares head-on
  and glancing, one into a triangle's side, planks crossed at 120
  units/s) momentum and turning momentum are kept to 0.001%, and nothing
  overlaps (`shapes-hits.json`). A square of 16 goes down the throat
  with its energy kept and its corners within 0.24%; one into the open
  edge bounces off it (`shapes-throat.json`).
- **Contacts** push at a point, moving and turning the whole by where it
  lands (XPBD for rigid bodies: weight 1/M + (r × n)² / I, r the point's
  arm in the middle's chart, n brought back through the walk's turn), as
  particles' do: the push moves it, the speed still closing is taken off.
  Each corner (round, of the shape's radius) meets the walls (with
  friction and bounce, as a particle); each side the walls' corners; a
  particle or another shape's corner meets the outline's side it overlaps
  most (each corner seen from there, the sides straight in its chart).
  Candidates: the shapes against every particle and shape by their 3D
  distance within reach, once a step.
- **What touched is told** (`contacts`): after each step, once for each two
  that met (a shape and another, a particle or a wall), where, the impulses
  between them summed, the energy those took and how hard they pressed times
  how fast they slid. The solver has all of it in hand as it takes the speed
  off; a host cannot tell it from the bodies' motion alone (what is squeezed
  between two moves with neither). For sound and for blows felt. It changes
  nothing: the timelines of tools/compare.sh are the same.
- **What is clear of an outline is let be until it can have come there.**
  A meeting measures every corner of the outline, and the reach of a rock
  the size of a creature's surroundings takes in all of the creature: beside
  one of Displaced's, 86 corners by a hundred particles, 32 times a step,
  half to two thirds of the step. So a particle found outside and clear of
  every side (and its cord's link of every corner), or a shape's corner clear
  of the other's sides, is not measured again in the step until it and the
  outline have moved, together, as far as it was clear (`ParticleApart`,
  `ShapesApart`; how far a shape's corners went: `ShapeNear::travelled`). It is
  exact: between two cells' charts a point is carried by one turn and shift,
  so while nobody changes cells (`hops`) every side comes nearer by no more
  than that, and nothing comes inside without crossing one. Where the way
  between two cells is only a guess (`ChartLink::Far`) all is measured, as
  before. There 10.3 to 2.5 ms for each 1/60 s; nothing else changed: the
  timelines of tools/compare.sh the same, and Displaced's swims to the last bit.
- **A shape keeps to its side of the walls.** Its sides are only as thick as
  its radius: hauled further than that in a substep, a wall's corner was
  inside the outline, the contacts pushed it no way or further in, and the
  shape stayed on the wall for good (Displaced's head, in a narrow alcove).
  So at the end of each substep a shape newly across a wall is put back as
  it lay, stopped (`keepShapes`: a corner of its outline gone through a
  wall, or a wall's corner in through its outline), and its walls are found again
  once it has gone further than the margin within the step
  (`regatherShape`). A box of 12 thrown at a post at up to 900 units/s, or
  hauled at it, 288 ways: 120 across it before, none now. One put down
  across a wall's corner is pushed off through its nearest side, at most its
  radius a substep (`pushCornersOut`): about half such boxes get off a post
  of 4 under them, the others are pushed all ways at once. (Still walls
  only, not a solid's cross-section.)
- **Joined to particles** (`addShapeJoint`, `addShapeAngle`: a limb's root
  held at a point of a head, and its root joint's angle against the
  shape's far corner): XPBD constraints with one end a point of the shape,
  its weight there along the gradient (|g|² (1/M + (r × ĝ)² / I)), moved
  as a contact moves it and its velocity and spin changed by the move over
  the substep's time (as a particle's correction). The point is placed
  each substep from where it lay last. A shape and what holds to it are one
  island for the threads. They never break.
- **Overlapping outlines are one** (`unionLoops`): a head and its eyes,
  each drawn as its own loop, meet things as the outline round them all
  (each loop's sides cut where they cross, the pieces inside no other
  loop kept and chained). Their mass and inertia are the union's.
- **Its drawing** (`Shape::drawing`): the loops as drawn, by piece (a
  drawing's element: the head's skin, each eye), each cut into triangles
  of at most a cell, for a host to draw; the physics never reads it.
- **Placing a corner smoothly.** A walk along the arm is exact but not
  continuous: a mesh's curvature sits at its vertices, so a walk passing
  a vertex on one side lands apart from one on the other, and a square of
  30 sliding over the hump's crest had corners hopping by up to 0.43
  units. So on a surface the arm is turned into the smooth tangent plane
  at the middle (`smoothNormal`: each triangle's corners' normals blended;
  the least turn that takes the triangle's normal to it, keeping the
  arm's length), laid out as far as lands it its length along the surface
  (tan θ / θ, θ the turn of the normal from the middle to where the walk
  ends: right on a sphere), and the corner is the surface point whose
  smooth normal runs through there (moved to from the walk's end, or from
  where the corner lay a moment ago). Now the largest step a corner makes
  as the square slides by hundredths is 0.042 units, once, as the middle
  crosses between triangles (laid across instead of turned, 0.069;
  dropped to the nearest point, 0.1, and 14% short); a frame's worst
  change 0.24% (was 3.6%); on flat ground it is the walk exactly. A push
  carries the corners with it (the middle's step and the turn at each
  arm); placed afresh once a substep. The same cost as walking.
- A circle stays one particle as large as it (uniform: nothing turns to
  show).

### Solids (`particles/particle_world_solids.cpp`)

3D things moving through the surface (`ParticleWorld::Solid`), asked for
2026-12-09: a box rounded by a radius (a sphere, a capsule), or a diamond
(an octahedron), its middle and turn in 3D, moved by the world each
substep by its velocity, swing (back and forth along a vector once a
period: where it lies, `where()`, worked out from its clock each time;
its many small steps added to its middle drifted a bob 0.4 units in
30 s) and spin,
and pushed back by nothing: frozen in its motion. What the bodies meet
is its cross-section with the surface, which changes as it goes (a ball
sinking through: a disc growing, then shrinking; a turning diamond: a
square, a hexagon, a triangle).

- **The edge from the distance field.** At a point the solid's distance
  d and its way out (3D) laid into the chart (`ParticleSpace::inChart`), g:
  along the surface the distance grows at |g| a unit, so the edge lies
  d / |g| away and a point of radius r overlaps it by r − d / |g|; at a
  fixed point d changes at −(way · v), so the edge moves out at
  (way · v) / |g|. Exact for a flat face cut at an angle, to first order
  elsewhere (corrected each substep). The diamond's distance is the
  plane of its face's, not true past its edges (less), but true where the
  surface cuts it, which is all that is asked.
- **|g| at least 0.05:** where the solid's side lies along the surface (a
  box's face sinking flat through it) there is no way out locally; a
  point there is pushed out the way from the solid's middle, at most
  twenty times its depth a substep.
- **A particle** (that meets the walls) is pushed out (`place`), its speed
  out at least the edge's (no bounce: shoved, as by a wall that moves),
  its slide against the solid's own motion slowed by friction. **A
  shape's** corners likewise, through the push at a point (as at a wall),
  and each side at its deepest point in the solid: the side a chord
  between its corners in 3D, the distance along it having one least (a
  solid is convex), found by thirds. A side that cannot reach it is not
  searched: along the side the distance falls no faster than one goes, so it
  is nowhere less than half of its two ends' less the side's length.
- Candidates once a step by 3D distance (the solid's extent, its travel
  and the thing's reach), as the shapes'. No solid, no cost: every other
  scene's timeline the same to the bit.
- Checked (`solids.json`, `solids-hump.json`): a square slid into a still
  ball's disc stops with its side on the edge (262.3 = 230 + 17.3 + 15)
  and stays; a shape shoved by a rod rides at its 30 units/s exactly; a
  lattice beside a bobbing diamond is shoved at 25, the edge's speed (the
  bob's 42 times the faces' slope, 25/40), whole. An elastic body struck
  leaves faster than the solid (a rigid lattice hit by the rod at 30:
  55), as a body struck by a moving wall does. A disc appearing under a
  body (a ball's first touch) opens at nearly any speed: its edge's
  speed is capped at `CORRECTION_SPEED`, and a lattice right over it is
  torn.
- A host draws a solid itself, in 3D (it is not the surface's): the
  demo as lit faces depth-tested against the surface, so it is seen
  cutting through it; mobius-check draws its cross-section's outline.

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
  optionally pushing back on another particle (holding, grips); or a
  point of a shape (its offset in the shape's frame), the pull there
  moving and turning the shape.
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
  - A shape, anywhere on it (`startOnShape`; `ParticleWorld::shapeAt`
    finds the shape at a point and where on it): one spring at that
    point, at its mass's strength. Alone that is a pin: let the pointer
    stop and the shape spun on round it, faster as its speed went into the
    turn (3 rad/s). So its turn is slowed as a grip 6 units across slows
    it (the damping per unit mass over that disc's r² / 2): a triangle of
    60 held near a corner and dragged at 60 units/s swings round until
    the hold leads and settles (0.05 rad/s after 2 s), the hold 6.9 units
    behind the pointer while it moves, on it when it stops. Whole: its
    spin held at none; let go, it stops.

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
  sides are within reach, their walls (and open edges) brought along. A
  wall is first looked at as it is filed, by its corner weights, against the
  box the reach makes in them, and only one that meets it is laid out and
  measured: in Displaced's flask (481 walls in the start's triangle, 900
  wide) each of the creature's 143 particles measured every one, 4.2 µs a
  question; so it is 0.6, the walls found the same to the bit. (Boxes round
  every 16 walls, kept by triangle, gave 0.16, but must be made anew
  whenever walls are filed: not worth a wall missed for one kept too long.)
- **Links.** Each join keeps how its other particles' charts lie in the one
  it measures from (`ChartLink`), worked out again only when one of them is
  in another triangle (about 0.35% of its measures).
- **Long joins** (several cells across) measure roughly on a curve: the
  search's shortest way between their ends changes as an end crosses a
  cell, and the measure jumps. Carrying a join's link along with its ends
  instead (tried for the corner-particle shapes, 2026-12) followed the way
  the ends went, and came out turned by the curvature between their
  paths (a triangle's side read at rest while 13% long, and growing);
  easing it back towards the search kept the sides but pumped the
  energy (+59%). Taken out with those shapes: rigid shapes are poses, and
  no body here has a join over three cells (lattices' are a fraction of
  one). The history: `git show 5edf663:src/mobius/particles/`.

Measured on the CPU (Displaced, hump map, ~300 particles): the surface's
geometry was over half the cost; the fast `move`, `between` with the turn,
and islands on threads took the physics from 9.9 to 4.7 ms a frame.

## Drawing the bodies (`draw/`)

- `meshBodies` makes the bodies' triangles into one vertex buffer the host
  draws, laid out by layer (`BodyLook`), the solid bodies' shape samples
  last.
- **Solid** (a body's node colour of alpha 0): a body of particles as a
  disc of each particle's radius and a band along each distance as wide
  as its ends (a lattice filled, a limb tapering, a circle one disc, what
  broke off apart; a lattice's edge follows its particles, so a triangular
  lattice's sides are a little wavy); a shape as its drawing, each piece
  its own shape number (`BodyLook::pieceShapes`), each a layer nearer than
  the one before (eyes over a head). Each corner is lit by the surface's
  smooth normal at its own point (the flat normal of the triangle under
  each particle made a body patchy over a curve, jumping as a particle
  crossed into another triangle). A body's particles may be drawn wider
  than they collide (`BodyLook::solidScale`: a limb as wide as its
  drawing). No skins: drawings bound to particles
  (`Skin`, taken out 2026-12-08) bent a body's drawing with its lattice;
  what is rigid is a shape now, and is drawn as drawn.
- **As its network** (debug) a shape is its drawing see-through: each
  piece filled at `DEBUG_FILL` (what lies under it shows: a head under its
  eyes) and outlined in its colour (`BodyLook::pieceColours`).
- **A shape** was drawn as it meets things (until 2026-12-08): its outline's inside cut into
  pieces no wider than a cell (`triangulate`'s longest side), a band of its
  radius along its outline (split as finely) and a round fan at each
  corner, every point walked from its middle as its corners are, so it
  bends over the hump with the surface. As its network: in the halos'
  shade, its outline in the line colour, a wider rim under it if
  selected; solid: its drawing (above), lit as the surface under its
  middle. Close up over the hump's
  crest, of 3,640 points of a triangle of 60 (corners, side middles and
  middles of its triangles) none lies more than 0.025 units under the
  surface (its band's diagonals, laid flat across it).
- **The Structure look:** a particle is a dim halo at its true radius
  (where it collides) with a bright core (0.4 of it), its joins ribbons
  0.22 of the radius wide, coloured from the body's colour to blood red by
  their share of the way past a tenth to breaking (`CALM`;
  `forEachDistanceStrain`, `forEachAngleStrain`).
- Halos, joins and cores lie along the surface: a rim's corners and a
  join's middle are walked out from the particle (`move`), so over a fold they bend with it. A body is lifted half
  its radius towards the camera, its layers 0.15 of the radius apart,
  moved along the ray to the eye (so nothing moves on screen): a walked
  fan is a chord, up to a third of the radius under the surface.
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
  particle to particle, or a shape's corners; instant, no geodesic
  laying).
- **Shape bodies** (`addShapeBody`, `"structure": "shape"`): a shape (see
  Shapes), its outline's outer loops simplified, each corner round of the
  material's radius and set in by it so the rounded sides lie on the
  drawing's; it never breaks. Corners held by distances (2n − 3 of them,
  no angles) were exact on flat ground and rough on a curve, the mesh's
  measure of a long way not consistent from place to place (Long joins):
  a triangle of 60 over the hump gained up to 59% energy; as a pose it
  keeps it to 0.000%.

## Laying drawings as walls (`shapes/`)

- A drawing is laid at a place: its corners walked from the anchor along
  their offsets turned into the anchor's frame (each at its true distance
  along the surface; 0.01 off at worst), each side the geodesic between
  corners (`aim`), each closed loop filled (`fillRegion`).
- The sides become walls by triangle (`SurfaceWalls`), the fills pieces by
  triangle (painted by the host).
- A hollow loop (its solid outside it) is not filled: round a wormhole's
  throat a loop encloses no one side.
- Laying was slow (the log map: ~23 s for the wormhole scene's nine
  objects; by unfolding 16 ms), and is cached on disk by a hash of all its inputs: the
  scene's text of what is laid (surface, scale, map, objects, frozen shape
  bodies; not its other bodies, so editing them keeps the file), the mesh
  and the drawings; raise `LAYING_VERSION` in `laid_cache.cpp` whenever
  laying changes what it makes. Text, not the points worked out from it: a
  hash of the turned points differed between the native build (which lays
  the demo's files) and the web's (its maths library rounds otherwise), and
  the browser laid every object again (the ruins, ~70 s).
- **`fillRegion`** fills by unfolding the triangles round the loop's
  centre flat (each beside its neighbour): exact on a developable patch,
  a little under on a strongly curved one (the cow), where the log map it
  used besides (until 2026-12-08) was right; but the log map folded loops
  on meshes of long thin triangles (the hump's rings: a wall of area 314
  laid out as 3.8) and was approximate on a coarse mesh even on flat
  ground. Unfolding alone gave the wormhole scene's fills to within 0.1%
  of drawn, as both together had.
- Triangles a quarter or four times their size in the chart (against the
  centre's) are not filled: a far part of the surface laid over the
  region as slivers.
- Before ear clipping, a loop's points on straight runs and doubled points
  are dropped (they made corners of no area, and clipping found no ear).

## Jointed bodies (`shapes/svg_shape`, `particles/jointed_body`)

The creature as Displaced has it: its head and eyes one rigid shape (their
outlines' union; the drawing's pieces, skin and eyes, kept for the host to
colour), its arms and tentacles chains of particles, each root held at its
point of the shape (`addShapeJoint`) and its first joint's angle against
the shape (`addShapeAngle`, the shape's corner farthest from the root its
leverage). Each limb's base (its outline in front of its spine's root,
lying along the head in the drawing) is drawn with the shape, in the
limb's element, so the limb grows out of the head. Was a lattice of
particles filling the head and eyes (42 of the
creature's 122 particles) with a skin over it all; now 84 particles and a
shape, 1.70 ms a frame against 2.36 (creature.json), moving as it did
(its middle 0.6 units off after 8 s of sliding to rest).

A game binds its own things to a jointed body (its edges, eyes and limbs by
name), so how its parts are numbered is promised, and depends only on the
SVG file: not on the world, the spacing, the placing or a mirrored frame
(load's rotation and scale move the points, not the numbers).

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
  lies on its first; so outline point k is the file's point k. A shape's
  drawing's pieces carry their element (`Shape::Piece::piece`).
- **Limbs:** `JointedBody::limbs[i]` is the i-th part with a spine of at
  least two points, in part order; particle k spine point k (root first),
  segment k from k to k + 1, angle k the joint at particle k (0 the root's,
  against the shape). Where the rigid parts have no area the body is
  empty: no shape, no limbs, no anchors.
- **Anchors:** in document order; `SvgShape::anchor(name)` finds the first
  of a name (names are not checked unique); `JointedBody::anchors[i]` is
  `SvgShape::anchors[i]`, as an offset in the shape's frame (placed where
  it is now by `placeShapePoint`).
- Particle indices are the world's; only their order within a limb is
  promised.

## Lessons of the surface and the physics

- **A walk through a corner can end a hair outside its triangle** (the
  side's slack lets a ray through a corner into either neighbour), and a
  walk from outside finds no side to leave by: whatever started there
  stayed (a shape whose middle landed exactly on a vertex, its steps
  exact binary fractions). `move` puts such a point back inside first.

- **Way and turn from one unfolding.** Two particles' way and the turn
  between their charts must agree, or a join's corrections do work of
  their own: through the throat an 18% gain of energy came from a 3D-offset
  way and a projected-axes turn.
- **Curvature fights rigidity.** A flat shape cannot lie on a dome
  unstretched; rigid constraints that cannot all be kept gain energy (hence
  the compliance floor, and shapes as a pose).
- **`between` far across a curve jumps** as an end crosses a cell (its
  unfolding takes another path): up to 1.2 units at 30 across the hump's
  crest. Long joins measured by it jolt (see Long joins).
- **What bent space does:** a body pushed over a gentle hump goes over it,
  bent aside (30–50 units over 300) as geodesics are, its strain under 1%.
  A nearly rigid lattice pushed into a wormhole's throat is turned back at
  the rim; a softer one (2e-4 / 2e-2) bends and goes through.
- **Mesh quality mattered to the heat method** (the log map, until
  2026-12-08): long blunt triangles (over 120°) warped it, and so a laid
  fill (`hump.obj` until its cells were split along their shorter
  diagonals; `tools/gen_surfaces.py`).
- **Laying a flat drawing** is exact on flat ground (under 0.05%) and 1–3%
  off over the hump and round the throat (it grows with the distance from
  the anchor); one running off an open edge is cut there.
- **Rays far out on a curved surface** (a cow's legs, horns) spiral and
  sparkle: true to the surface, not the mesh's resolution.

## The GPU: tried, and taken out (2026-12-08)

The whole step once ran on the GPU too (OpenGL 4.3 and WebGPU, GLSL and
WGSL line for line with the CPU), the data kept there. It was taken out:
every physics change was made and checked three times, the GPU's solve
order made its results near the CPU's, never equal, and nothing needed it
(Displaced and every scene here are the CPU's: the Intel UHD 620's GPU
cost a near flat 11–25 ms a step, which the CPU beats under about 500
particles; the RTX 2080 won only busy scenes). The code is in git
(`git show a118bb8:src/mobius/gpu/`), its measurements in
`git show 09e11d9:docs/PLAN.md`.

## Lessons of the web

- **Chaotic scenes** (drift's crush) magnify any hair into different
  break counts: compare a change's timelines line for line against the
  build before it (`tools/compare.sh`), never against a memory of them.
- **The wasm build** repeats itself exactly but its maths library
  (Emscripten's musl: `sin`, `cos`, `atan2`, `acos`) rounds some results
  otherwise than glibc, so its timelines are the native ones until
  something breaks, then near. The engine's own trigonometry
  (`core/fast_math.hpp`) everywhere would make them the same, changing the
  native timelines once.
