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

## 2. WebAssembly, the CPU's physics — next

The library built by Emscripten: geometry-central and pugixml built for it
too, the thread pool on Web Workers (pthreads, which need the page served
cross-origin isolated) or one thread where not. Check: the same scenes run
in Node give the same timelines as the native build, and a timing of each.

## 3. WebAssembly, the GPU's physics — later

WebGL2 has no compute shaders, so the GPU's physics on the web means
WebGPU: the shaders ported from GLSL to WGSL (or kept in one source and
translated), the buffers and dispatches through WebGPU (Emscripten's
`emdawnwebgpu`). Desktop could use the same path (Dawn, wgpu-native) and
drop OpenGL. To plan in detail once 2 runs.

## Later

- Names in a namespace (`mobius::`), so a program can hold the library beside code of the same names (Displaced's own copy).
- A small C interface, for other languages.
- Displaced and Saddle using Mobius instead of their own copies.
