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

Fixed (2026-12-06): the GPU ms a step on the web was the snapshot's.
WebGPU times one run at a time, the first begun after the last time is
read, which on the web (mapAsync answered after the frame) was the
snapshot's LASTS run every frame (0.01 ms). Now only GpuPhysics::step's
run is timed (`device->timing` around it; OpenGL's average no longer
diluted either): break 15–30 ms a step on the Intel UHD 620, 4–10 ms on
the RTX 2080, as native says (17 and 6 ms).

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
  its parts). (Every piece outlined in debug was tried and taken out: debug
  is to show how a body is built: 10e.)
- **9f. Displaced on it.** Displaced's own copies (skinning, limbs,
  grips) replaced by Mobius's; its eyes trace the skin's outline, its
  minimap and body panel draw what Mobius gives. Checked: Displaced's eye
  strips before and after.
  For it, in Mobius (2026-12-05), what Displaced's handover asked:
  `posePoint` with a `SkinTurn` (the drawing's axis where the point is
  posed, and its hand: a chain's tangent against its rest one, a
  triangle's nearest rotation from rest), so the game turns its edges'
  normals and texture frames; `holdLimbTip`'s target velocity (default 0:
  as before); how a jointed body is numbered written down and promised
  (DESIGN.md), `SvgShape::anchor(name)`, and `Skin::outlinePoint` (each
  outline point's point in the skin; triangulate gives `given`). Checked
  (a scratch program, Displaced's PlayerModel beside it): turned rigidly
  three ways, plain and mirrored, every one of 6305 skin points' turn the
  turn to 4e-6 rad, its hand right; limbs bent up to a radian a joint,
  stretched 5%, the head turned three ways and moved: all 6552 limb edge
  ends within 8e-6 units and 9e-6 rad of Displaced's (bound by
  bindToChain or through outlinePoint alike); every one of player.svg's
  772 outline points mapped, on its drawn point, posed at rest within
  3e-6, at spacings 2 and 1, plain and mirrored; a tip held to a target
  swinging 3 units at 2 rad/s lags 0.47 units on average with its
  velocity, 0.61 without; the scenes' timelines and the creature's
  `--skins` unchanged. Not checked: the turn on a curved surface.
  Then, as the lead decided: `Outline::element` counts only shape
  elements (a title or style counted nothing for creature.svg); rigid
  parts that fill no lattice leave the body empty, anchors too (they were
  listed unbound); makeSkin binds a point on a shared side to the first
  triangle in the body's order, as bindPoint (all 1053 and 2845 rigid skin
  points of player.svg at spacings 2 and 1 bound as bindPoint binds them).
  Timelines, pictures and `--skins` (creature, break, wormhole) unchanged.

Not Mobius's: textures (Displaced's Perlin skins: Mobius gives where on
the drawing each point is, the game shades it), the eyes, swimming,
walking.

## 10. Shapes: corners and long edges — planned (2026-12-05)

The aim: large, simple bodies that move, cheaply: a triangle three
particles, a square four, a circle one, each particle with a radius (its
corner's roundness; a circle's whole size) and the corners joined by long
rigid sides that are solid (they meet particles and walls along their
length, not only at their ends). Built from what is here, the particles,
distances, angles and contacts, the same solver on the CPU and the GPU,
breaking optional as now; far fewer particles than a lattice filling the
same shape (a triangle of side 100: 3 against some 600). And jointed
bodies made of them: Displaced's creature a head (and two eyes) as shapes,
its limbs the chains they are now, held to them.

What is new is one thing: a body's sides as solid edges (a segment
between two of its particles, as thick as theirs). The rest is the
engine's as it is.

Decided (2026-12-05, with the user):
- A shape is an atom: it does not break (a triangle is not three corners
  that may part). What breaks is made of node particles, as now (lattices,
  fills). The solver may well allow a shape's long distances to break, as
  it builds them from the same joins, but nothing asks for it: no strength
  for shapes, not offered in scenes.
- A shape is either frozen or moving, as its asset says in its JSON (a
  scene's entry): frozen ones are the static scenery (the ruins, the laid
  objects: walls as now), moving ones bodies. Not two kinds of thing: one
  drawing either laid as walls or made a shape body, by that flag.
- A circle is uniform: one particle; nothing about it turns to show, it
  does not roll.
- The creature's head: what is simplest to compute and to build: one
  shape, its eyes pieces of its drawing on it (not shapes of their own).

- **10a. Edges in the CPU's solver.** A body may list edges (two of its
  particles; a capsule of their radii between them). Contacts: a particle
  against another body's edge (its nearest point on the edge pushed apart
  from it, the push shared between the particle and the edge's two ends
  by where along the edge it falls, so the shape turns as it should); a
  wall's corner against an edge (a long side must not pass through a
  pillar between its corners). Found by the near-pairs grid: an edge filed
  in every cube it crosses, or by its middle and half its length. On a
  surface an edge is measured in the chart of the particle it is tested
  against (its ends as the space sees them from there: `between`), a
  straight segment in that chart; checked on the hump where that bends.
  Checked: the timelines of the scenes without edges the same line for
  line; a long side swept into a lattice, a wall's corner and a pillar,
  nothing through; the cost of a step against the same shape as a lattice.

  **Done (2026-12-05).** `ParticleWorld::addEdge(a, b)`, `edgeList()`:
  an `Edge` is `{int a, b}` (8 bytes, asserted, for the GPU's copy in
  10d), its thickness its ends' radii in step along it, its body its
  first end's. A world with edges steps on the CPU (`gpuCanStep`), as one
  with obstacles. Once a step (`gatherNearby`), after the particle pairs:
  each edge's candidate particles from the same grid, the cubes round the
  segment between its ends in 3D as far as an ellipse's half-width (any
  particle within reach of the edge lies within |P − A| + |P − B| < 1.1 ×
  its length + twice the reach + four margins: 3D is never longer than
  along the surface), or every particle should that be more cubes than
  particles; in edge order, then particle order (so the same each run);
  and the walls' corners (the ends of the walls `wallsNear` gives) near
  each end, out to the edge's middle and its thickness and two margins,
  in that end's chart (asked again when the end crosses into another
  cell). In each substep, after `collideParticles` (so nothing before
  changes): `collideEdges`, each pair measured from the particle (both
  ends by `between` with their turns, a straight segment there), pushed
  apart from the nearest point (weights w, w (1 − s)², w s²), the closing
  speed taken off likewise (inelastic, momentum kept); then each edge
  against its corners from either end (the walls fixed; no bounce, no
  friction: a corner is a point), measured again after each push, so a
  corner two walls share pushes once. Only another body's particles meet
  an edge (the filters as against its first end).

  Checked (a scratch program, a plank of 60 between two particles of
  radius 2 and mass 10; the same without the edge as the control):
  - The timelines (hump, break, wormhole, drift, creature, bench/pile,
    bench/lattices36; CPU and OpenGL) the same line for line as before.
  - Swept into a 7 × 7 lattice (spacing 4) at 60 and 200 units/s, at its
    middle and 20 off it: on the plane, without the edge 49 of 49 particles
    through, with it none (overlap at the frames 0.000), struck near an end
    it turned 140°; momentum kept exactly (1,200 before and after). On the
    hump's slope (x 290, moving up towards the peak) and over its crest:
    none through, strain at most 1%.
  - Into a pillar (a frozen square of side 6) at its middle and 20 off it, at
    60 and 200 units/s, and into a wall's corner (a frozen square of side 40
    turned to point at it, 10 off the middle), on the plane, the hump's slope
    and its crest: without the edge through every time it met the pillar
    in its middle, with it never; seen from either end, no corner ever
    nearer the edge than its radius (2.000).
  - Where it bends: from the pillar's own middle on the crest, the edge
    once seemed 1.4 into the pillar while both ends saw it 5.1 or more
    from its middle (3 + 2 needed): `between` 30 units across the crest
    changes by up to 1.2 units as an end crosses a cell (its unfolding
    takes another path through the triangles between). At rest the middle of
    a 60 plank walked from either end lands 0.20 apart on the slope, 0.14
    on the crest (0 on the plane). So on a curved surface an edge's place
    is good to about a unit at 30 from what it meets (well within a
    particle's radius and the edge's: nothing passes), and a contact far
    along a long edge may jolt by that much when an end crosses a cell.
  - Cost (the plane, one thread, the machine shared, so ±30%): a triangle of
    side 100 as 3 particles with edges 0.03 ms a step alone, filled as a
    lattice (fitted, 306 particles) 11–20 ms; driven at 40 units/s through 12
    lattices (588 particles), 20–26 ms against 36–50 ms. Its edges'
    contacts 1.6 ms of that (129 edge pairs a step, each about 0.4 µs a
    substep, five times a particle pair's: two `between`s with no link
    kept), gathering them 0.08 ms.
- **10b. Shape bodies.** From a drawing (or "shape": triangle, square,
  rectangle, circle in a scene; moving or frozen by its JSON, see above):
  its outline's corners (the drawing's own,
  or a long outline simplified to within a tolerance), each a particle; its
  sides edges; held rigid by distances (its corners' triangulation:
  rigid with no angles; angles only where a shape is meant to give);
  masses at the corners so the whole has the drawing's mass, middle and
  turning inertia (a centre particle where three corners cannot carry
  it); a circle one particle (uniform: it slides, nothing about it turns
  to show). Its skin the drawing, bound to the corners'
  triangles (Skin as it is). Not breakable (an atom). Frozen: laid as
  walls as the scene's objects are (LaidShapes), the same drawing.
  Checked: a triangle and a square spun and thrown: their
  momentum and turn kept (the energy against a lattice of the same
  shape); stacked, pushed, over the hump; pictures.

  **Done (2026-12-05), but for the hump (see the last point).**
  `addParticleShape`, `addParticleCircle`, `shapeArea`, `shapeMass`,
  `simplifyLoop` (`particles/particle_shapes.*`); a scene's body with
  `"structure": "shape"` (`Structure::Shape`), a drawing or an outline
  shape, is one (`Scene::BodySpec::shapeBody`; the format in `scene.hpp`):
  `"tolerance"` (default 1), `"mass"` (default: what the same shape filled
  "spacing" apart would weigh), `"particleRadius"` its corners' roundness;
  strength ignored (never breaks). With `"frozen": 1` it is laid as walls
  through LaidShapes from its drawing (`LaidShapes::add` of a loaded
  drawing; `Scene::laidBodies`, saved back as frozen bodies). Scenes:
  `tools/data/scenes/shapes.json` (the hump: a triangle over it, a
  circle and a square into a lattice, a pusher into three squares against
  a frozen block, a plank against a frozen pillar, the crate as a shape
  struck by a lattice) and `shapes-stack.json` (the plane: five squares
  piled against a frozen wall, struck by a triangle, a circle glancing
  off). `mobius-check` now draws edges (warm) and walls (grey).
  - The outer loops (inside none other; holes and marks inside are the
    skin's) simplified, each corner a particle set in by its radius
    (each side moved in by it), so the rounded sides lie on the drawing's.
  - Masses: weights as even as can be whose middle is the drawing's,
    scaled to its turning inertia; the rest a middle particle that meets
    nothing. Measured: a triangle of side 60, mass 112.5, turning
    inertia 33,750 = M a²/12 exactly (corners a quarter of it); a square
    of 40, 30,792 (30,800 the solid's; corners a third).
  - Joined just rigid: a 2-tree (2n − 3 distances: each particle to both
    ends of a join made; the corners' Delaunay triangles first, the
    middle last). Delaunay of every particle (the middle joined to all
    corners) was over-determined: on the hump no shape keeps it, the joins
    fought, and a triangle of 60 came over it with 65–78% more energy
    (a square 25–40%); just rigid, the gain went. The corners' triangles
    first, so they cover a convex outline whole for the skin: with the
    middle among them a square's fourth quarter had no triangle, its
    skin bound to the next and stretched 0.78% for 0.04% of the body
    (now 0.03%).
  - Checked: the timelines (hump, break, wormhole, drift, creature; CPU
    and OpenGL) the same line for line (also on the tree with the skin
    agent's edits). Spun (2 rad/s) and thrown (30 units/s) on the plane
    for 6 s: momentum kept to the printed digit (3,374.99 and 3,464.10),
    energy −1.42% (triangle) and −1.36% (square) against the lattices'
    −1.58% and −1.47% (the surface's compliance floor, both alike), spin
    2.000 to 1.97 (lattices the same); 0.07–0.09 ms a step against 9 ms.
    Stacked and pushed (`shapes-stack.json`, `shapes.json`): nothing
    through, the pile held against the wall, the square struck flew off,
    the pusher stopped by three squares against the block, the third
    slid out along its face. Skins (`--skins`): bound to the corners'
    triangles, at the start 0.0000 from the drawing (0.13 on the hump's
    slope).
  - **Over the hump, left open:** long joins jolt. A shape's distances
    are as long as the shape (60 for the triangle) and measured by
    `between` through an unfolding that takes another path when a corner
    crosses a cell (10a's finding). A rigid 3-particle triangle of side
    60 over the hump: its energy moves over 1% in 302 of 480 frames,
    ±2–6% from frame to frame, +224% at the worst; of side 20, 79
    frames, +11% at the worst. The shapes over the hump end −11% to +3%
    in energy (lattices −5% to +0.4%), the triangle in `shapes.json`
    strained up to 3.1% on its way (its speed 29–34). Softer joins
    (1e-3) calm it (+10% at worst) but stretch it 2.4%. The fix is a
    measure that does not jump: a chart link per join kept as the
    particles move (the lead to decide, before 10c).

  **Done (2026-12-06): long joins keep their chart link** (10b's last
  point). A join longer than `longJoin` (three cells across,
  `KEPT_JOIN_CELLS`, from the space's mean edge; the flat level none)
  measures through the link it keeps, **carried** over to its particles'
  new cells when each crossed into a neighbour (`ParticleSpace::carryLink`,
  `ParticleWorld::towards` with `keep`): the side each end crossed,
  composed onto the link, is the same relation `move` carries a crossing
  vector by, so the measure is continuous where the search's shortest way
  would change — the way and the turn from the one unfolding throughout.
  Short joins are measured as before, so **every ordinary scene's timeline
  is the same line for line** (break, hump, wormhole, drift, creature,
  shapes-stack; CPU, and on the GPU break, hump, wormhole, drift,
  creature, their pictures byte for byte). On the GPU the carry and the
  check live in the joins' `links`, behind `#ifdef JOINS`, and *not* in
  the measure itself: a branch in the measure's arithmetic changes what
  the compiler makes of it, and the timelines of scenes with no long
  joins drifted by a hair until it was moved out.
  - Checked (a scratch program, the triangle at `hump.json`'s "rigid over
    the hump" place, heading the same way at 30 units/s, run at five
    starting offsets — the run is chaotic, so one run is not a measure):
    of side 60, the worst energy excursion falls from +181% to +50%,
    +592% to +21%, and so at every offset (the frames with its energy
    moving over 1%, 414–430 of 480 to 195–299). Of side 20 (its joins
    just past three cells, so kept too): 170 frames to 81 — the plan's
    79 — the excursion as either build gives it here (+20%; the plan's
    +11% was its own scratch's setting).
  - `shapes.json`'s triangle (a scratch program over the scene itself):
    its energy excursion over the hump falls from +69% (213 of 480
    frames moving over 1%) to +6.3% (149 frames) — the plan's +224%/±2–6%
    was this body; its worst strain rises from 3.1% to 6.2% (the fold,
    below), and the scene's other shape bodies move with it (the
    squares' Delaunay joins cross `longJoin` too; the lattices stay put
    until a contact with a changed body, 10.3 to 10.2 units/s at the
    end).
  - The guard: a kept measure sitting **over** the searched way past
    `KEPT_OVER` (a twentieth of the rest) is the path gone the long way
    round a cone point (the throat's making: composed links once fed a
    rigid lattice four times its energy there), and is searched afresh
    there and then.
  - Checked in the browser (the WGSL side, which wgpu-native cannot run
    here): `shapes.json --webgpu` in headless Chromium runs the kept links
    with the guard firing as designed; against the native GL run the
    timeline agrees to the printed digit but the last decimal now and then
    (the wasm host's rounding, the known "near"), and the ordinary scenes'
    pictures stay byte for byte.
  - **Left open: the kept link's strip folded short.** The straight line
    to the unfolded other end can leave the strip of triangles the link
    carries (at the hump's apex, whose chart gap is wide) and cut short
    across it: the join then reads at rest while the true way is longer,
    and the body rides the crossing out squashed — smoothly, without the
    jolts (the triangle in `shapes.json` to 6.2%, climbing through the
    crossing; the baseline's 3.1%), but strained. Re-searching when it
    happens jolts worse than the baseline: each re-search is a jump of
    the fold's depth, and the fold appears at once (the segment leaving
    the strip is abrupt, up to a unit and a half), so no threshold tames
    it — guarding both ways at half a percent of the rest gave +226% to
    +482% in the scratch against the one-sided guard's +21% to +50%. An
    *eased* link (its turn and shift following the searched one at a
    bounded rate) pumps energy too: mid-ease the map is not a motion, and
    its measure swings. The honest measure without a jump is the shortest
    way *within the strip* — the funnel over the strip's triangles,
    bending round the apex — which needs the link to keep its strip (the
    path's triangles and their placements; ~10–20 for a shape's joins on
    this mesh, capped, past the cap the searched measure as now).
- **10c. Shapes meeting shapes.** Two shapes' sides against each other: a
  corner of each against the other's edges (what 10a gives), and two edges
  crossing in their middles (fast or thin: found by testing the segments
  for crossing, pushed apart along the shorter way out). Checked: a square
  dropped onto a triangle's side, two long planks crossed at speed.
- **10d. On the GPU.** The edges in the near-pairs grid on the GPU (WebGPU,
  OpenGL), their contacts in the solver's shaders, the drawing as it is.
  Checked: the timelines on the CPU and the GPU together (as now); no
  frame waits.
- **10e. Jointed bodies of shapes.** A jointed body's rigid parts as one
  shape (the creature's head, its eyes pieces of its drawing on it), its
  limbs chains as now, a limb's root held at a point of a shape (a new
  join: a particle held at fixed weights among one of the shape's
  triangles, so long sides need no particle there). The creature from
  player.svg so; measured against it as now (particles, a step's time,
  its limbs' motion). In the demo: the creature, starfish of a shape and
  limbs, a large triangle and square among the lattices; and in debug
  (G) each body as it is built, over its drawing: its hard parts (a
  shape's sides and corners) and its soft ones (a limb's particles and
  joins), so the creature shows as Displaced's is made, a head (and
  eyes) and limbs, not as many small particles.

## 11. The CPU or the GPU, chosen by the world's size — done (2026-12-06)

Which steps a world faster depends on the machine: measured in the browser
(threaded WebAssembly against WebGPU), the RTX 2080's GPU wins every scene;
the Intel UHD 620's GPU costs a near flat 11–25 ms a step whatever the
size, so its CPU wins under about 500 particles and the GPU from about
1,700. The CPU's cost does not follow the count alone (a 71 × 71 lattice
590 ms a step, 115 small lattices with more particles 159 ms).

`PhysicsChoice` (`src/mobius/gpu/physics_choice.hpp`) advises, the host
switching (`setGpu`) and measuring (frames a second, the CPU's ms a step,
each about a second): under `CPU_BELOW` (500) particles the CPU first,
kept while its step is under `CPU_STEP_MS` (10) and it holds `FULL_SPEED`
(0.9) of the display's rate; over `GPU_ABOVE` (2,000) the GPU, the CPU not
tried (its step would be past 10 ms: 33 ms at 1,764 particles, and trying
costs seconds of a frame or two); between, or where the start falls short
of the rate, the other measured too and the faster by `BETTER` (a tenth)
kept; a CPU step past 10 ms goes to the GPU at once. One measurement after
a start or a switch ignored (`SETTLE`). `why()` says what and why.

Run on the quiet measurements (60 Hz display): the Intel keeps the CPU
for ruins (42 particles), hump (98), break (291), wormhole (308) and
creatures (245: 41 fps against the GPU's 44, within a tenth), the GPU for
drift (864: the CPU's step 27 ms); the RTX 2080 likewise, but creatures
on the GPU (168 fps against 40). A 60 Hz display cannot tell the two
apart where both hold it (the CPU kept); at 144 Hz the RTX 2080 takes
break and wormhole too. In the demo each scene is chosen 2 s after it
loads (its plan). Open: ranking the two where both hold the rate (What
is left).

## Handover (2026-12-05)

For whoever picks this up: read AGENTS.md (here and in ~/workspaces/mobius-demo)
first: a step at a time, each checked (pictures, numbers) and written here;
commit and push only when asked; no frame may wait for the GPU (only `main`
and JSPI exports may); headless only.

- Where things are: skins `particles/skin.*` (Skin, SkinSheet), jointed
  bodies `particles/jointed_body.*`, the drawing reader `shapes/svg_shape.*`,
  triangulation `shapes/triangulate.*`, the bodies' drawing
  `gpu/body_mesh.cpp` (CPU), `gpu/gl_device.cpp` (GLSL), `gpu/webgpu_shaders.cpp`
  (WGSL), packed by `gpu/gpu_physics.cpp` (drawBodies). The three drawers
  do the same thing line for line: change all three.
- GPU limits met on the way: the draw program's storage buffers are many
  already (the skins ride in FILLED, after the selected triangles: no new
  binding); WebGPU's uniform slot (`WebGpuDevice::Slot`, 256 bytes) is
  full: a new number for the draw goes into a buffer or a constant; a
  change to the world made in a frame must not fetch it (`setAngle`
  pulls: `setAngles`, `setMotion` patch the GPU's copy instead).
- Checks: `mobius-check scene.json out.png [--gpu|--webgpu]` (timelines:
  compare against the last commit built apart: `git archive HEAD | tar -x
  -C dir`, make there, run both, diff the lines; never `git stash` the
  work); `mobius-check scene.json --skins`; scratch programs linked
  against libmobius.a (see 9c, 9d: Displaced's PlayerModel built beside
  Mobius for point-by-point checks). In the demo: `tools/shot.sh` (SOLID=1
  or 0; NOWEBGPU=1 for WebGL2, slow: TIMEOUT=300), `tools/input-check.mjs`
  (mouse, --touch, --no-webgpu), `make MOBIUS=../mobius`.
- Deploying the demo: Mobius pushed, the demo's submodule checked out at
  it, `nix flake update mobius`, `nix build .#site`, the demo pushed, then
  `ssh server 'cd ~/mobiusDemo && scripts/server/redeploy.sh'`.
- Test data: tools/data (Mobius's checks only); the demo's content in its
  assets/ (creature.svg is Displaced's player.svg; starfish.svg from its
  tools/gen_starfish.py).

## Stacked particles — fixed (2026-12-06)

Displaced placed a creature past the hump's open edge: `move` stopped all
its 82 particles there, at one point, and the next step took minutes, one
particle at 1.6 million units/s. The cause: every measure of two particles
at one point is passed over (no way between them), so the edge's push laid
the creature out in a line, its joins squashed and its angles turned over;
the solver corrected that in a substep, taken as speed (10⁴ units/s), and
it grew from there; the grid's margin grew with the fastest particle until
every pair was a candidate, and each far pair's `between` searched up to
4,096 triangles, allocating. Fixed (DESIGN.md, the contacts): two at one
point pushed apart along `apartWay` (a sunflower: the same every run); a
correction makes a particle at most `CORRECTION_SPEED` (500) fast; the
margin at most 16 radii; contacts whose 3D distance is past touching (a
twentieth of slack) not measured; `unfold` without allocating. The first
three in GLSL and WGSL too. Checked: every scene's timeline (CPU, `--gpu`,
`--webgpu`) the same line for line; break.json and drift.json the same CPU
time (10.4 and 110 s a run before, 9.9 and 108 after: the machine was too
loaded for steadier numbers). A scratch program stacks a creature
(scene creature.json, alone) at one point: at the edge its worst step was
6.8 s, then 90 s, its speed to 2.9 million; now at most 67 ms, then under
10, speed ~800 at worst; in the open it stayed one point, now it opens out
(6 ms a step). Not checked: the stacked case on the GPU. Left: a stacked
breakable body still breaks (its joins squashed past their limit).

**Both done (2026-12-06).** A stacked breakable body is not judged while it
opens out (`markStacked`, DESIGN.md, the contacts): once a step each body's
mean of how far its distances read from their rests (a join whose rest is
a fraction of its ends' radii, measured on the collapsed body, against the
body's ordinary rest); marked past a fifth, at ease under a tenth; its
joins' `stacked` word set while marked, and no join with it set is judged
(still solved). On the GPU the same in two passes before the substeps,
Mark (each distance summed into its body's scratch, binding 21) and Mark2
(the mean, the hysteresis, the words), GLSL and WGSL. On the way, three
things the first GPU version had wrong: its hysteresis inverted (a marked
body let go while it still read far); a stale link skipped rather than
measured (a body stacked at one point, every link stale, was never
counted, so never marked); and joins measured far left unsolved, which
while a body opens out is most of them (the cloud spread to 1,100 units).
A marked body's far joins are now solved by their 3D offset. Two more found
checking the ordinary scenes: `giveBodies` read the world through
`particles()` and `constraintList()`, which fetch it from the GPU — in the
frame, after a break (`particlesKept`, and the list settle is given, now);
and Mark making links (the unfolds' lookup asks the search for a missing
pair) changed the search's queue and the steps after by a hair (Mark now
measures through the join's own link or the 3D chord, touching nothing).
Checked (scratch program: every particle of creature.json's creature at its
middle; and `tools/data/scenes/creature-edge.json`, placed past the edge as
Displaced did): CPU spread 0 → 133 over 8 s, the GPU's 136, no breaks on
either (before: the GPU broke 89 joins, spread 1,100); the edge case runs
on the CPU, OpenGL and the browser's WebGPU, no breaks. Every scene's
timeline (break, hump, wormhole, shapes, shapes-stack, creature, drift; CPU
and `--gpu`) the same line for line as before, and the browser's WebGPU
break.json the same. Left: the scratch's mark goes back to none when the
bodies change (`giveBodies`: a break anywhere); a body still reading far is
marked again at the next step before anything is solved, so only one
easing out (a tenth to a fifth) loses its hysteresis for a step. Open:
creature.json's creature (not the rigid one above) stacked at its middle
opens out on the CPU to a spread of 218 over 8 s but on the GPU to 693,
its strain thousands of per cent, unbroken: the GPU does not pull it back
into its shape as the CPU does (its far-measured joins, solved by the 3D
offset, may be what differs).

## What is left (2026-12-05)

Besides 10, in Mobius:

- **The fill and outline pass in Mobius.** 9b left it in the demo (each
  pixel's shape, then filled or outlined by its neighbours); a game drawing
  shapes needs it (Displaced's minimap does it its own way now): Mobius to
  give it (shader text for WebGPU and WebGL2, or a pass of its own).
- **Skins on the GPU, sent once.** The skins drawn solid go to the GPU
  every frame (the whole SkinSheet): sent once, again only when the
  bodies or what is solid change.
- **Reads on WebGPU lag two or three frames** (what a window reads: the
  step before's copy, back late): a held body's pull drawn from where it
  was; find why a mapping takes that long, and shorten it.
- **A body dragged across the throat from far is pulled into it**: the
  grab's target laid through a far chart; aim it along the surface.
- **A grab's pull past the surface's edge.** Near an open edge the target
  stops at the edge (the pointer's ray misses the surface), so a strong
  drag there is cut short. The target to go on past it: the ray met in
  the plane of the edge's triangle, a point of its chart beyond the edge
  (charts go on past their triangles), the spring pulling towards it; the
  body itself still stopped at the edge (it does not leave the surface),
  the pull's line drawn to where the pointer is.
- **Limb skins on a curve.** Checked flat only (against Displaced); on
  the hump, posed (walked) against drawn (laid in a plane), and where they
  part.
- **Skins over lattices crushed in the throat turn over** (some triangles
  of the skin face down): its folds measured, kept from showing.
- **Ranking the CPU and the GPU where both hold the display's rate** (11:
  by frames a second they tie, so the CPU is kept; the GPU's own ms a step
  against the CPU's could rank them).
- **WebGPU without waiting** (Safari's: no JSPI): the setup and the
  readbacks asynchronous, then one build for all browsers.
- **The physics in a worker** (the page's thread waits on the thread pool).
- A small C interface, for other languages.

In the demo (its plan):

- B2c: a Shapes window: drop shapes (picker, material, size), copy and
  paste; with 10, shapes among them.
- Broken bodies drawn solid stay as they are (pieces touching share an
  outline).

Left to Displaced: 9f (its creature on Mobius's skins and limbs), its
grips, its swimming and its limbs' tuning. Outside both: the Firefox
setting in ~/GNOMS (home.nix) is not committed.
