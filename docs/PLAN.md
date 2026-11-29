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

Open: a build without threads, for pages that cannot be cross-origin
isolated (every object, the libraries too, built without `-pthread`); a
page in the browser; the library's interface to JavaScript (embind).

## 3. WebAssembly, the GPU's physics — next

WebGL2 has no compute shaders, so the GPU's physics on the web means
WebGPU: the shaders ported from GLSL to WGSL (or kept in one source and
translated), the buffers and dispatches through WebGPU (Emscripten's
`emdawnwebgpu`). Desktop could use the same path (Dawn, wgpu-native) and
drop OpenGL. To plan in detail.

## Later

- Names in a namespace (`mobius::`), so a program can hold the library beside code of the same names (Displaced's own copy).
- A small C interface, for other languages.
- Displaced and Saddle using Mobius instead of their own copies.
