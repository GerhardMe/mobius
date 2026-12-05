# Plan

## 1. The library on its own — done (2026-11-29)

Pulled out of Saddle at 53afcb1, Saddle left as it was: `core`, `surface`,
`particles`, `shapes`, the scene files (`scene/`, Saddle's `app/scene.*`)
and the GPU's physics (`gpu/`, with its OpenGL loader and `BodyDrawer`).
No SDL in the library: the GL functions are loaded through the host's
`getProcAddress`, `BodyDrawer`'s camera and colour types live with it, and
the window-less context (`GpuContext`) and the PNG writer moved to the
check (`tools/`). Built as `libmobius.a` and `mobius-check`.

Checked: the library has no SDL symbols; `mobius-check`'s timelines equal
`saddle --check`'s for hump, drift, break and wormhole on the CPU, and for
hump, break and wormhole with `--gpu` (Intel UHD 620, Mesa), only the
timings differing.

## 2. WebAssembly, the CPU's physics — done (2026-11-29)

`make wasm` (Emscripten 6.0.9, in the dev shell): the library without
`gpu/` as `libmobius-wasm.a`, the check as `mobius-check.js` for Node
(`NODERAWFS`: the real files). geometry-central and pugixml built for the
web by emcmake from the same sources (`flake.nix`: `geometryCentralWasm`,
`pugixmlWasm`). Threads on: `-pthread`, the pool's workers started with the
program (`PTHREAD_POOL_SIZE` = the machine's threads), memory growing as
needed (Emscripten warns that this slows JavaScript's reads of the memory,
not the wasm code's).

Checked against the native build (laptop, i7 with 8 threads, one run each):

| Scene | Native, ms a frame | Wasm in Node | Timeline |
| --- | --- | --- | --- |
| hump | 3.01 | 3.09 | the same |
| drift | 18.6 | 18.3 | the same until things break (t 7), then near (broken 151 for 156 at t 10) |
| break | 4.63 | 5.34 | near: a tenth of a unit, a break more or less |
| wormhole | 4.53 | 5.31 | the last printed digit, three lines |

The wasm build repeats itself exactly. The differences are its maths
library's (Emscripten's musl): `sin`, `cos`, `atan2`, `acos` over a million
floats each round some results differently from glibc's, and breaking
magnifies a last bit, as between the CPU's and the GPU's physics. The
engine's own trigonometry (in `core/fast_math.hpp`) would make the two the
same, at the cost of changing the native timelines once.

A page that cannot start threads (not cross-origin isolated: no
SharedArrayBuffer, as WebKitGTK) runs the threaded build on one thread: the
ThreadPool asks `emscripten_has_threading_support` and starts no workers
(2026-11-30; it aborted). Open: a build without threads (every object, the
libraries too, built without `-pthread`); the
library's interface to JavaScript (embind). (A page in the browser: the
check's, step 3d.)

## 3. The GPU's physics on WebGPU, desktop and web — done (2026-11-29)

WebGL2 has no compute shaders, so the GPU's physics on the web is WebGPU's.
A second backend beside OpenGL, not a translation: the same `GpuPhysics`,
the calls behind a small device interface.

**3a. The device layer.** `GpuPhysics` keeps everything but the calls (what
goes where, the dispatches' order, the bookkeeping); `GpuDevice`
(`gpu/gpu_device.hpp`) is what it asks of a GPU: buffers by binding (fill,
reserve, write), runs of dispatches with their uniforms, readback slots
(copy, ready, read, drop) and a blocking read. `GlDevice` holds the GLSL
and every `gl.` call, moved as they were (the shader text byte for byte).
Checked: the OpenGL timelines equal Saddle's for hump, break, wormhole and
drift (0 lines differ).

**3b. WebGPU on the desktop.** `WebGpuDevice` on `webgpu.h` (wgpu-native 29
on Vulkan for the check: `--webgpu`), the shaders ported by hand to WGSL
(`gpu/webgpu_shaders.cpp`; WGSL's differences listed there: atomics
declared as such, weak compare-and-swap retried, pointers for out
parameters, renamed keywords, the scan on 256 threads). Every program is
one library and its entry point, cut down to what the entry point reaches,
so it declares only the buffers it uses (the most, the joins', 9: WebGPU
promises 8, desktop GPUs and browsers give 10 to 16); the bindings' layout
is read from what is kept. Uniforms: a 256-byte slot each dispatch, bound
at an offset. Checked: the timelines equal OpenGL's line for line for hump,
break, wormhole and drift, and with `--late-reads` (the window's snapshot
path) for hump and break. Not reached by any scene, so not checked: the
joins of a batch too big for shared memory (`JOINS_BIG`), and the grab's
springs. The big lattice (`bench/big.json`, 3,200 breaks in a crash)
differs, but OpenGL differs from itself run to run by as much (the order of
atomic operations decides which joins break).

**3c. No waiting.** A readback waits for its copy's own submission, not the
queue's last (wgpu-native's submission index; OpenGL waits for the copy's
fence the same way): hump 11.7 → 10.4 ms a frame. `GpuPhysics::
waitForBreaks` off (`--no-wait`): the breaks read when back, never waited
for, so the CPU does not wait for the GPU at all (hump's CPU 1.2 ms a
frame); the checks keep waiting (the same breaks at the same step every
run; without it break.json ends with 243 breaks for 270). On the web the
waits that remain (a download, a snapshot) suspend through JSPI, handing
the browser its turn.

**3d. The browser.** `make wasm` builds `build/web/` too: the check with
the GPU's physics on the browser's WebGPU (Emscripten's emdawnwebgpu, its
release pinned in the flake by Emscripten's own hash), JSPI, the assets
packed in. `tools/web-check.sh` serves it cross-origin isolated
(`tools/serve.mjs`) and runs it in headless Chromium on the real GPU
(`--enable-features=Vulkan --use-angle=vulkan`; without them Chromium's
software SwiftShader: 681 ms a frame). The browser caught a fault
wgpu-native let pass: a mapped range asked for twice (now once a mapping).
Checked: hump's timeline equal to OpenGL's but for one last digit (t 7.0);
break.json near (equal to t 2.5, then 299 breaks for 270: Chrome's shader
compiler rounds otherwise, and breaking magnifies it; the CPU gives 284,
its wasm build 264); the CPU's physics in Chromium equal to native.

Timings (laptop, Intel UHD 620, Mesa 26.2.5; ms a frame, one run each; the
numbers drift as the laptop warms):

| Scene | OpenGL | WebGPU (wgpu-native) | WebGPU (Chromium) |
| --- | --- | --- | --- |
| hump | 9.9 | 12.0 | 17.5 |
| break | 13.8 | 18.0 | 21.7 |
| wormhole | 10.7 | 13.5 | |
| drift | 23.9 | 29.1 | |

Open: WebGPU 20–30% slower than OpenGL natively (measured, step 5); the bodies
drawn from the GPU's buffers (`BodyDrawer`) on WebGPU; the physics on a
worker in the browser (the thread pool now waits on the main thread, which
Emscripten warns of; WebGPU is there in workers too); not yet tried on the
eGPU or in other browsers.

## 4. A library to link beside other code — done (2026-11-29)

Everything in namespace `mobius`; the sources moved to `src/mobius/`, their
includes `"mobius/..."` (Displaced has its own `core/`, `particles/`, ...
of the same names: included from `src/` both, the wrong one could be
found); the OpenGL macros `MOBIUS_GL_*`; a front, `mobius/mobius.hpp`.
Checked: a program of a dozen lines built against the front and
`libmobius.a` steps a scene; the timelines unchanged on the CPU, OpenGL and
WebGPU (hump, break, wormhole, drift: 0 lines differ) and in Node.

## 5. Why WebGPU is slower — measured (2026-11-29)

The GPU's own time on WebGPU: timestamp queries (asked for where the
adapter has them), a run's whole pass read when back (`gpuMs`, as
OpenGL's timer), or with `--profile` each dispatch in a pass of its own,
read at once. wgpu-native gives raw ticks (scaled by
`wgpuQueueGetTimestampPeriod`), browsers nanoseconds. Timelines unchanged,
timed or not.

GPU time a step (Intel UHD 620, one run each; WebGPU's varies by about a
millisecond run to run, OpenGL's by a tenth):

| Scene | OpenGL | WebGPU (wgpu-native) | WebGPU (Chromium) |
| --- | --- | --- | --- |
| hump | 8.4 | 11.3 | 18.6 |
| break | 10.1 | 11.7 | |
| wormhole | 8.9 | 11.8 | |
| drift | 18.7 | 25.0 | |

Where WebGPU's time goes (hump, `--profile`): the joins 8.0 ms a frame
(0.25 ms a dispatch, 32 a frame: two thirds), the walls 3.5 (0.11 a
dispatch: they search a particle's walls again when it crossed into
another triangle), the walls' search of the step 0.66, the rest under 0.5
each. Ruled out: WebGPU's run-time checks (bounds checks, loop bounding:
wgpu-native's trusted modules without them, no difference beyond the
noise). Not found: OpenGL's time a program, to compare with. Mesa's Intel
driver counts no compute work in a time-elapsed query (Saddle's
`--profile` reads zeros here too; on the eGPU it worked), and its
timestamps are written before the work runs; running the programs that
give the same result twice (gathers, contacts, search) and reading the
whole step was lost in WebGPU's noise.

Next, if wanted: the same on the eGPU, where OpenGL's times work, program
by program; suspects to try then: WGSL zero-fills every local array (the
walls' search has two of 64, GLSL none), and what is atomic in WGSL is
read atomically everywhere (a constraint's broken word, each joins'
substep; the grid in the gather), where GLSL reads plainly.

## 6. What the demo asked for — done (2026-11-29)

The demo (github.com/GerhardMe/mobius-demo) found three gaps, filled here:
the bodies drawn from the GPU's buffers on WebGPU too (the draw program in
WGSL; its look in the spare room of the uniform slot); `meshBodies`, the
same triangles made on the CPU; `ParticleWorld::setGpu`, a running world
switched between the GPU and the CPU. Checked in the demo: CPU and GPU
drawings differ in 6 of 439,000 pixels; GPU → CPU → GPU in one run;
timelines unchanged.

## 7. An engine, no content — done (2026-12-04)

Mobius ships no scenes, surfaces or drawings: programs bring their own (the
demo's are in its `assets/`, its laid objects cached in its `cache/`).
What was `assets/` is now `tools/data/`, the checks' own test data
(mobius-check's scenes and benchmarks, unchanged). The scene format's
reader stays (`Scene`): a scene's surfaces are read from the folder it is
given, its drawings from the `objects` folder beside that. mobius-check
finds a scene's surfaces beside the nearest folder up from it that has a
`surfaces` folder, so any program's scenes can be checked as they are.
Checked: wormhole (its laid objects read from the cache: the hash is of
the files' contents, so moving them kept it), a benchmark, the Node build,
the web build.

Found by the demo, measured (a scene of 25 ruins over flat ground, the
hump and the throat; every pair of an object's corners, 3D distance
against drawn): laying is exact on flat ground (under 0.05%), 1–3% off
over the hump and round the throat (a flat drawing cannot lie on a curved
surface unstretched; the corners are walked out from the anchor, so it
grows with the distance from it), and an object running off the sheet's
open edge is cut there (its corners stop at the edge).

And a bug: `Surface::fillRegion` sometimes fills an outline wrongly on
flat ground, its corners exact: in the demo's ruins scene the ruin at
(120, 120) (unturned) has a wall 60 × 8 (× 0.35) filled as a spike, its
far end unfilled, a point 2.9 units outside it, slivers along an edge;
in wormhole the ruin at (150, 650) has its left wall's fill reach 32.6
units outside. 1 of 104 and 1 of 49 flat outlines. Its fill-area check
(within 2–4%) missed both. Fixed: the log map's chart is approximate on
a coarse mesh, and folded the thin wall over (its outline crossing
itself; ear clipping then gave up and fanned, the spike); and it laid far
triangles squashed to slivers over the region (wormhole's). `fillRegion`
now unfolds instead where the outline crosses itself, leaves out
triangles a quarter or four times their size in the chart, and drops a
loop's points on straight runs and doubled ones before clipping (they
left it no ear in simple walls). Checked: 0 of 104 and 0 of 49 flat
outlines filled outside themselves; walls and timelines (hump, break,
wormhole) unchanged; fill pieces 9407 → 5656 in wormhole; on the cow
(17 objects) every fill the same but one large triangle, off its drawn
area before and after (1.54 → 1.74: no chart fills it well).
`LAYING_VERSION` 2.

## 8. Grabbing and picking, never waiting — done (2026-12-05)

What the demo needed to let bodies be grabbed, selected and deleted with
a pointer, as Saddle does with the mouse:

- `Grab` (`particles/grab.hpp`): Saddle's, ported (a grip pulled by
  capped, damped springs; the whole body, not turning; eased so it does
  not tear; while paused, stepped alone). With the physics on the GPU it
  never waits: it reads as the world gives it (lateReads: the step
  before's copy), its springs are of the kind the GPU steps, and what
  Saddle's changed through `particles()` (which fetches the GPU's world)
  is now patched there: `ParticleWorld::setMotion` (velocities and
  inverse masses written by the patch program, nothing fetched), on it
  `stopBody` (a body let go stays) and `stepAlone` (a step with only one
  body moving: the others' masses taken for it and put back, with their
  velocities, before the step's copy is made).
- `Surface::pick`: where a ray first meets the surface, and how far along
  (Saddle's MapView::pick, every triangle; 50k in about a millisecond).
- The step before's copy in the browser (`lateReads` with `waitForBreaks`
  off): reading it waited (WebGPU's map, through JSPI, which a frame
  cannot), and made each frame over the last, a copy was never back when
  read (a mapping takes two or three frames there). Now a copy is read
  only when back, the newest back is never written over (a step's copy is
  skipped while none is free, and made later if nothing stepped since: a
  paused world's copy catches up), so reads are a few frames old at
  worst. The checks, which wait, are as they were.
- Found: emdawnwebgpu forgets a buffer's mapping when it is unmapped while
  the mapping is pending and mapped again before the old one's rejection
  comes back; the buffer is then never unmapped ("used in submit while
  mapped", every frame once copies were made each frame).
  `WebGpuDevice` now retires such a buffer (kept until its mapping
  settles) and gives the slot a new one.

Checked: the timelines (hump, break, wormhole; CPU, OpenGL, WebGPU) the
same line for line before and after; `--no-wait --late-reads` on OpenGL
and WebGPU run; in the demo (its plan, B2b), grabbing, selecting and
deleting with mouse and touch, on the GPU's physics and the CPU's,
switched while holding, paused or not, no WebGPU errors.

## 9. Bodies drawn as what they are: skins, and Displaced's creature — planned (2026-12-05)

The aim: Mobius reads jointed bodies (a rigid part, soft limbs, one
skin) from any SVG that describes them, as many as a project has, and
moves and draws them as Displaced moves and draws its creature: so
Displaced's `player.svg` loads as it is and Displaced can hand its
creature over with little change, and the demo shows it and others. On the way every body gets a solid
look (the demo's view from far: one shape, no nodes, no gaps), and the
look stops being only Saddle's network of nodes.

What Displaced does now (its `sim/player_model.*`, `sim/creature.*`,
`sim/particles/particle_physics.*`):

- The model: an SVG of parts (`data-part`): the rigid head (its skin and
  the eyes), and four soft limbs, each with a backbone (`data-spine`, root
  first) and how it behaves (`data-limb-*`); anchors (`data-anchor`:
  `left-eye`, `right-eye`); textures per shape (`data-texture`).
- The physics, on Mobius's world: the head a rigid lattice filling its
  outline with a core particle that alone meets the walls; a limb a
  particle per spine point (radii from the outline's thickness), distances
  and ideal angles, its root held to the head, its base segments not
  meeting the head; muscles (`bendLimb`: each joint's rest angle bent);
  a held tip (a capped spring to a point fixed to the head); grips (a
  touching particle welded to a body, or pinned to a wall).
- The skin (`PlayerModel::computeGeometry`): each limb outline point
  bound to its nearest spine segment (how far along, how far out, at
  rest), laid each frame over one smooth curve through the joints (cubic
  Hermite, tangents halfway between segments, the head's at the root), on
  the inside of a tight bend drawn in so it never folds; the head's
  points turn with the head. Out: the outline as edges (eye rays,
  shadows), with texture frames that keep the texture on the skin.
- The swimming (`Creature::animate`, `Swim`), walking and the hands from
  the mouse: the game's, not the engine's.

The plan, a step at a time, each checked:

- **9a. Skins, bound in triangles.** A skin: a body's drawing (its
  outline loops, holes kept), cut into triangles once, each corner (and
  each named point) bound to the body's rest triangle it lies in, by its
  place in it. Each frame: the skin's triangles, outline loops and named
  points where the particles are (on the surface: each corner from its
  triangle's particles, set down on the surface), and each corner's place
  in the drawing (so a texture stays on). CPU first. Every filled body
  gets one by default (its own outline). Checked: at rest, the skin's
  points on the drawing's to rounding; moved rigidly, the same.
  Done, on the CPU: `triangulate` (`shapes/`: loops with holes by the
  even-odd rule, crossing loops each filled, sides split down to a
  length), `Skin`, `makeSkin`, `pose` (`particles/skin.hpp`). Where the
  body breaks the skin tears: a triangle of it is kept only while the
  body's triangles it is bound to are whole and in one piece.
  `mobius-check scene.json --skins` measures them. Found: at the start
  the skins lie 0.0001–0.04 units from the drawing laid at the body's
  place (the most on the crate over the hump, laid over its curve); the
  skins' sides stretch at most 0.9% on the wormhole's rigid bodies through
  its whole run, none turned over; in break.json, once bodies break,
  under 1.5% on what is kept (before tearing, the struck crate's skin
  stretched 5000% across its cracks). The drawings cut: areas the
  drawing's, no triangle the wrong way round or overlapping (squares
  with holes and an island, the test objects, the ruin). Posing a skin
  of 600 points takes about 0.3 ms.
- **9b. Drawn solid.** The demo's two passes for the laid objects (each
  pixel the shape covering it; then the fill, and an outline where shapes
  meet) moved into Mobius, for the laid objects and the skins alike: a
  body one shape, its overlapping parts no inner edge. `BodyDrawer` draws
  a body solid or as its network, per body. Then on the GPU (WebGPU,
  OpenGL), the skin moved where the particles are, nothing read back.
  Checked: pictures beside the CPU's; the demo's far view solid.
  Done, but for where the passes live: `BodyDrawer::Look::skins` (a
  `SkinSheet`: the skins drawn solid, flattened) and the bodies' network
  left out where their colours' alpha is 0; each skin triangle written
  last, as a shape sample (its shape's number in red and green, its light
  in blue, alpha 128: what the demo's surface pass writes for a laid
  shape), raised as a halo, empty where torn (a body's triangle it is
  bound to parted or stretched past `SkinSheet::TEAR`) — on the CPU
  (`meshBodies`), OpenGL and WebGPU (the draw program's skin triangles,
  their data after the selected triangles in FILLED: no binding more).
  The fill and outline from the samples (the resolve pass) stays the
  demo's for now. Found on the way: posing from the first particle walked
  far across the throat for a corner on another particle (515% stretch):
  now from the particle weighed most; ear clipping dropped corners come
  into line, leaving T joins (duplicate points), now kept until no ear is
  left; collinear within float noise (1e-6 of the size²). Binding through
  a grid (a sheet of 2800 points: 50 → 12 ms). Lattices get a skin of
  their own triangles' outline. In the demo (its plan): far from WebGPU,
  WebGL2 and the CPU the same picture to 20 pixels.
  Redone (2026-12-05), where bodies break: drawn as skin only, a body's
  crumbs (pieces with no whole triangle left) vanished as it went solid
  (the struck crate's five pieces, gone), and cracks left jagged gaps. Now
  a solid body is its skin and discs, one shape: each of its particles
  that touches a torn triangle, or no whole one, a disc (`discShare`, 1.2,
  of its radius: past 1/√3 of a spacing, so a piece's discs close up),
  found by a pass of its own (the draw program's four: the triangles
  whole or torn marked on their particles, after the shares in
  NODE_SHARES); its shape's number in its node colour (alpha 0), so the
  pieces it broke into share it. Whole bodies as before (no discs);
  pieces chunks with round torn edges, crumbs dots, as the network shows
  them. Checked: break.json at 4 s and 8 s, solid against network, on the
  CPU, WebGPU and WebGL2.
- **9c. Skins bound to a curve.** A chain's skin points bound as
  Displaced binds them (segment, how far along, how far out), laid over
  the same smooth curve, with its fold guard; on a surface, the offsets in
  the tangent plane there. Checked: on a flat surface, against
  Displaced's `computeGeometry` point by point, the same poses given.
  Done, on the CPU: `Skin::Chain` (particles, rest spine, the triangle its
  root turns with, or a hand), `bindToChain`, the curve posed in the chart
  of the segment's first particle and walked to (`posePoint`); `makeSkin`
  over parts (each part's loops cut apart; -1 in the body's triangles, c
  along chain c). Against Displaced's `PlayerModel` (built beside it, its
  `player.svg`, the same particles given to both, bent up to a radian a
  joint at random, stretched 5%, the whole turned three ways): all 1092
  limb outline points within 0.00001 units. Not yet: drawn on the GPU
  (SkinSheet leaves chain triangles out), checked on a curved surface.
- **9d. Jointed bodies from any SVG.** Not Displaced's creature as a
  special case: a general kind of body that any project's SVG describes,
  as many as it likes, placed in a scene like any other object. The SVG's
  parts (`data-part`): a part without a spine a rigid lattice filling its
  outline; a part with one (`data-spine`, root first) a limb, a chain hung
  from the part its root lies in (its ideal angles, its base not meeting
  it), behaving as `data-limb-*` says; named points (`data-anchor`); one
  skin over all its parts, each point bound to the part it lies on (the
  tail's base to the head). Mobius's SVG reader reads it all, and a scene
  names the file. The engine's calls on such a body, from Displaced's
  physics, what is not the game's: muscles (a joint's rest angle bent), a
  held tip, grips, a part driven (Displaced's head, moved by walking).
  What drives them (walking, swimming, the mouse) stays with the game.
  Displaced's `player.svg` is one such file. Checked: Displaced's physics
  check (`physics_check.cpp`) the same with it.
  Done (but for grips, and Displaced's check, which waits for 9f):
  `SvgShape` reads parts, spines, `data-limb-*` and anchors (no longer
  filling an anchor's shape); `JointedBody` (`particles/jointed_body.hpp`):
  the rigid parts one lattice (category RIGID), each limb built as
  Displaced's addLimb builds it (radii, base, masses, root held to the
  three nearest, the root's angle on the farthest, springs on the
  segments' inertia), one skin over all of it, the anchors bound;
  `bendLimb`, `holdLimbTip` (the spring; a game loosens the joints with
  setAngleSpring, each joint's spring kept). A scene's body whose drawing
  has spines is one (`Scene::Made::jointed`); tools/data has Displaced's
  player.svg as creature.svg and scenes/creature.json. Checked against
  Displaced's PlayerModel from the same file: the same limbs, segments,
  bases, every radius (to 0.000000); the creature set moving slows under
  its limbs' drag, steady; every joint bent 0.1: the tips' joints there in
  10 s, the roots' slowly (the tentacles' spring damping 15, as Displaced
  has it); an arm's tip held 32 units off reaches its target in 2 s.
  Its skin at rest on the hump within 0.3 units of the drawing laid from
  its middle (the walk from a joint instead: the surface's curve). Not
  Mobius's: the head's core meeting the walls, walking, swimming, the hands'
  loosened joints, grips (a game's, with distances and springs).
- **9e. Jointed bodies in the demo.** `player.svg` and a second, different
  one (to show nothing is special to it) in the demo's assets, placed in a
  scene, drawn solid (their skin's colours) or as their network up close;
  grabbed and thrown like any body. Perhaps a slow sway of their limbs
  (muscles), so they are not limp.
  Done (in the demo's plan): the creature and two starfish (the demo's
  tools/gen_starfish.py). For it, in Mobius: a skin's chain corners drawn
  on the GPU (SkinSheet::chains: the curve laid in the plane of the
  segment's first particle's chart, the same on the CPU); `setAngles`
  (rest angles patched on the GPU, nothing fetched: bendLimb each frame);
  `stepAlone` and `Grab` over several bodies (a jointed body moved whole
  while paused); and what overlaps at rest kept from meeting (a limb's
  root meets only the walls; a limb's particle on the rigid part's, as the
  base; limbs on each other beyond their roots): the starfish's arms,
  crowded where they leave its middle, otherwise broke it apart at once
  (strain 56%), the creature as it was (its tentacles meet).
  Then (2026-12-05) a skin in pieces: each element of its drawing
  (`SvgShape::Outline::element`, with its `data-texture` name for a game
  to colour) cut apart and drawn in drawing order, the later on top (a
  layer each, LAYER_LIFT of `solidLift` higher: one lift for all shape
  samples, not each particle's radius, under which the creature's thick
  tentacle roots lifted the earlier piece over the later), a host giving
  each piece its shape (`SkinSheet::add` with pieceShape: the demo one a
  colour, so the creature is green with black eyes and no edge between
  its parts; in debug one a piece, every outline shown).
- **9f. Displaced on it.** Displaced's own copies (skinning, limbs,
  grips) replaced by Mobius's; its eyes trace the skin's outline, its
  minimap and body panel draw what Mobius gives. Checked: Displaced's eye
  strips before and after.

Not Mobius's: textures (Displaced's Perlin skins: Mobius gives where on
the drawing each point is, the game shades it), the eyes, swimming,
walking.

## Later

- Choosing the CPU or the GPU by the world's size: in the browser on the Intel UHD 620 the CPU steps break.json (291 particles) faster than the GPU.

- A small C interface, for other languages.
- Displaced and Saddle using Mobius instead of their own copies.
