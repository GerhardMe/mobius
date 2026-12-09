# Plan

Nothing is open (2026-12-09). The engine has what it was meant to: fixed
walls laid from drawings, soft and breakable bodies of particles, and rigid
shapes (a pose; a circle is one big particle), on the CPU, natively and on
the web, on any manifold triangle mesh, one-sided ones too. How it works: `docs/DESIGN.md`. The plan as it was, every step
with its checks and numbers: `git show c1e49bb:docs/PLAN.md`.

## Parked

Not to be worked on until there is a reason.

- **A shape too big for the curve under it** (its corners' distances drift
  far from the drawn ones): stop it as at a wall, or break it; to decide
  with the user when a real scene meets it.
- **"fitted" gains energy at rest** (the demo's starfish, one star outline
  at scale 0.3, spacing 0.7–1, soft: 2 to 24 units/s after 6 s at rest,
  more with lighter particles; "triangle" and "irregular" still): its
  outline points and lattice joined by Delaunay leave something that
  fights (slivers?). To look into when a scene needs fitted.
- **Many cheap particles** (Displaced's fog, today its own): a kind of
  their own, pushed by bodies, not meeting each other.
- **Speed:** the shapes are tested against every particle and shape each
  step (fine for tens of them; a grid for thousands); a fast path on flat
  patches; the physics on a worker in the browser. The demo's drift (906
  particles on the wormhole) takes 35 ms a frame natively, so it runs at
  about a third of real time in the browser (2026-12-09, gprof): the
  angles' solve 27%, each correction's walk along the surface (`shift`,
  `move`) ~49%, `between` 10%. Ideas, each a step of its own checked against
  every scene (all change the timelines): a particle walked along the
  surface once a substep, its corrections added up first, not after
  each (the walk is half the time); fewer substeps (cost goes with them;
  32 is what keeps rigid bodies rigid: DESIGN.md, The step); the physics
  on a worker in the browser (the drawing no longer waits on it).

## Done 2026-12-09: solids, 3D things through the surface

Asked by the user: 3D objects moving through the surface, each a frozen
but changing shape where it cuts it. docs/DESIGN.md ("Solids") has how
and the checks; every other scene's timeline the same
(tools/compare.sh), the web's near. The demo has a level of it (a
diamond bobbing through a plane, drawn as lit faces).

Left, until a scene needs it:

- **Drawing:** `meshBodies` does not draw solids (a host draws the 3D
  thing); a host that wants the cross-section on the surface has to cut
  it itself.
- **The flat-level obstacles** (`ParticleWorld::Obstacle`, moving 2D
  capsules, used by nothing here) are a solid lying in the plane: to go
  when no host uses them.

## Done 2026-12-08: one-sided surfaces, geometry-central out

Asked by the user: a Möbius strip, and the surface code Mobius's own.
docs/DESIGN.md ("One-sided surfaces", "The surface") has how; the steps,
each checked by tools/compare.sh:

1. Walking and aiming by Mobius's walker, filling by unfolding (no log
   map): the physics scenes the same, the laid ones a hair apart (wall
   pieces 3,707 to 3,701 in wormhole, fills as close to drawn), laying the
   wormhole scene 16 ms for ~23 s.
2. The OBJ read here, checked and counted; geometry-central and Eigen out
   of both builds: the same timelines. The demo's demo.wasm 1.15 MB to
   0.58 MB.
3. A mirror per side, one Turn type for every carry (the walker, the
   particle space, the engine's turns), a hand per particle and per shape:
   every scene the same to the bit on two-sided surfaces (laid scenes as
   after 1); on a Möbius strip (tools/data/scenes/mobius.json) a lattice
   and a square go round it through the seam, their strain under 0.02%
   (1.5% where the lattice meets the edge).

Left, until a scene needs it:

- **Laying on a one-sided surface:** fillRegion takes the unfolded chart's
  winding from its centre's triangle; across a seam it would need each
  triangle's own (parity from the unfolding).
- **A grab across the seam:** a whole grab's slots turn with a carried
  axis but no hand: a body held whole across the seam is laid out
  mirrored for a moment.

## The hosts'

Not the engine's (the user): rendering (the engine hands each shape's
drawing in pieces; the host colours them). Done 2026-12-08: jointed bodies
of shapes (the creature's head and eyes one shape, its limbs chains held
to it: docs/DESIGN.md, "Jointed bodies"), skins taken out. The demo
(`~/workspaces/mobius-demo`) draws on `meshBodies`. Displaced pins an
older Mobius: when it updates, its corner-particle shapes become poses,
its creature's head a shape (its skin, `Skin`, gone: its edges and eyes
bound to the shape's frame and the limbs' particles instead).
