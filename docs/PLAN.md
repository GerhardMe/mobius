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

## The hosts'

Not the engine's (the user): rendering (the engine hands each shape's
drawing in pieces; the host colours them). Done 2026-12-08: jointed bodies
of shapes (the creature's head and eyes one shape, its limbs chains held
to it: docs/DESIGN.md, "Jointed bodies"), skins taken out. The demo
(`~/workspaces/mobius-demo`) draws on `meshBodies`. Displaced pins an
older Mobius: when it updates, its corner-particle shapes become poses,
its creature's head a shape (its skin, `Skin`, gone: its edges and eyes
bound to the shape's frame and the limbs' particles instead).
