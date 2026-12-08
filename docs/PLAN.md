# Plan

Nothing is open (2026-12-08). The engine has what it was meant to: fixed
walls laid from drawings, soft and breakable bodies of particles, and rigid
shapes (a pose; a circle is one big particle), on the CPU, natively and on
the web. How it works: `docs/DESIGN.md`. The plan as it was, every step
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
  patches; the physics on a worker in the browser.

## Next: a one-sided surface (asked by the user, 2026-12-08)

A Möbius strip for the demo. Today its OBJ fails to load (geometry-central's
ManifoldSurfaceMesh takes only oriented meshes), and were it loaded,
everything that carries a direction from one triangle's chart into the
next holds a rotation (cos, sin), where across the strip's seam the carry
is a mirror. Found (an exploration of the code; file:line in its notes):

- geometry-central is used only in surface/surface.cpp: loading
  (readParameterizedManifoldSurfaceMesh), `trace` (traceGeodesic), `aim`
  and `fillRegion` (the vector heat method's log map). All of these need
  an oriented mesh (its tangent spaces are not implemented for a general
  SurfaceMesh, and its connection is complex numbers: rotations).
- Mobius's own: findNeighbours / findSeams pair a side with its reverse
  (on the seam they would find none: the seam an open edge, silently);
  buildCharts stores a turn ("a turn, not a mirror"); walkSurfaceRay's
  carry, ParticleSpace's move / between / unfold / link / wallsNear, the
  engine's turnBy / compose, ShapePoint and Hold turns: all rotations.
  Handed state: angle joins' signed angles, a shape's hand and spin, the
  grab's slots, the drawing's bands (their normal per chart).

The plan (one surface, a mirror flag per side; behaviour on oriented
meshes bit-identical, mirror false everywhere there: tools/compare.sh):

1. Load without ManifoldSurfaceMesh (SimplePolygonMesh or the OBJ read
   directly; manifoldness, V − E + F and the boundary loops counted here).
2. Neighbours by the undirected edge, a flip flag per side; charts store a
   turn and a mirror (one transform type: apply, compose, inverse).
3. That transform everywhere a carry is: the ray walk (and the parity it
   crossed), move, between, unfold, link, wallsNear, the engine's turns.
4. Handed state flipped on a mirror: a shape's hand and spin, an angle
   join's reading (or a per-particle hand), the grab's slots.
5. smoothNormal summed with matched signs; bands keep their side along a
   path.
6. Walking and laying without geometry-central there (trace by the
   walker; aim and fillRegion by unfolding only): laid objects less exact
   on strongly curved parts. The log map unavailable on such a surface.

Steps 1–4 (and 5 for the picture) let particles and shapes run on a strip
with no laid objects: the demo's need. Each step checked by compare.sh
(oriented: same) and on the strip (a lattice once round comes back
mirrored, energy kept).

## The hosts'

Not the engine's (the user): rendering (the engine hands each shape's
drawing in pieces; the host colours them). Done 2026-12-08: jointed bodies
of shapes (the creature's head and eyes one shape, its limbs chains held
to it: docs/DESIGN.md, "Jointed bodies"), skins taken out. The demo
(`~/workspaces/mobius-demo`) draws on `meshBodies`. Displaced pins an
older Mobius: when it updates, its corner-particle shapes become poses,
its creature's head a shape (its skin, `Skin`, gone: its edges and eyes
bound to the shape's frame and the limbs' particles instead).
