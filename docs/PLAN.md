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
- **Jointed bodies of shapes:** the creature's head one shape, its limbs
  chains as now, a limb's root held at a point of the pose.
- **Many cheap particles** (Displaced's fog, today its own): a kind of
  their own, pushed by bodies, not meeting each other.
- **Speed:** the shapes are tested against every particle and shape each
  step (fine for tens of them; a grid for thousands); a fast path on flat
  patches; the physics on a worker in the browser.

## The hosts'

Not the engine's (the user): skins on shapes in their own colours, and
rendering. The demo (`~/workspaces/mobius-demo`) and Displaced pin an older
Mobius: the demo still steps on the GPU and is to be redone on
`meshBodies`; Displaced's corner-particle shapes become poses when it
updates.
