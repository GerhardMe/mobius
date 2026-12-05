#pragma once
#include <string>

// ---------------------------------------------------------------------------
// runCheck — a scene run without a window (mobius-check scene.json out.png):
// its bodies in one world, stepped for its duration; every half second each
// body's middle (3D), speed and the world's worst strain printed; at its
// moments everything drawn top down (x, z; coloured by height) into one PNG
// (a column per moment). False if the scene does not load or the PNG cannot
// be written. onGpu: the physics on the GPU (GpuPhysics; its time printed
// at the end; profile: each program's too); false if there is no OpenGL 4.3.
// onWebGpu: the same on WebGPU (where built with it: MOBIUS_WEBGPU).
// noWait: the breaks never waited for (GpuPhysics::waitForBreaks off);
// lateReads: what is printed read from the GPU's snapshot of the step
// before (ParticleWorld::lateReads, a window's way).
// ---------------------------------------------------------------------------
// runSkinCheck (mobius-check --skins): the scene's bodies' skins
// (Skin): per body its drawing's points, triangles and loops; at the
// start, how far its points lie from where the drawing laid at the body's
// place puts them; at each moment, its triangles' sides' stretch (3D over
// drawn; worst and mean) and how many have turned over.
bool runSkinCheck(const std::string &scenePath, const std::string &surfacesDir);

bool runCheck(const std::string &scenePath, const std::string &surfacesDir, const std::string &pngPath,
              bool onGpu = false, bool profile = false, bool onWebGpu = false, bool noWait = false,
              bool lateReads = false);
