#pragma once
#include <string>

namespace mobius
{
// ---------------------------------------------------------------------------
// PhysicsChoice — whether a world's physics should step on the CPU or the
// GPU here, whichever is faster: chosen by the world's size first, then,
// where that does not settle it, by measuring. It only advises; the host
// switches (ParticleWorld::setGpu, which waits for the GPU going to the
// CPU) and measures (its frames a second, the CPU's time a step).
//
//   count: under CPU_BELOW particles the CPU first, over GPU_ABOVE the GPU,
//     and between, the CPU first too, the GPU measured after it;
//   the CPU's step: kept while it costs under CPU_STEP_MS (its own time, a
//     cheap signal), else the GPU (the CPU's cost does not follow the count
//     alone: a 71 × 71 lattice, 5,041 particles, costs 590 ms a step, 115
//     small lattices with more particles 159 ms);
//   measure: where the start cannot hold the display's rate (FULL_SPEED of
//     it), or between the two counts, both measured and the one with the
//     more frames a second (by BETTER) kept.
//
// Over GPU_ABOVE the CPU is never tried: its step would be past CPU_STEP_MS
// (33 ms at 1,764 particles), and trying it there costs seconds of a frame
// or two. Measured in the browser (threaded WebAssembly against WebGPU):
// on an RTX 2080 the GPU wins every scene (1–2 ms a step up to 300
// particles); on an Intel UHD 620 the GPU's step costs a near flat 11–25 ms
// whatever the size, so the CPU wins under about 500 particles and the GPU
// from about 1,700.
//
//   PhysicsChoice choice;
//   world.setGpu(choice.start(particles, displayRate) ? &gpu : nullptr);
//   ... each second (not paused), where it runs:
//   const bool onGpu = choice.measured(world.gpu != nullptr, fps, cpuMsAStep);
//   if (onGpu != (world.gpu != nullptr)) ... switch;   choice.why(): what it chose
// ---------------------------------------------------------------------------
class PhysicsChoice
{
public:
    static constexpr int CPU_BELOW = 500, GPU_ABOVE = 2000; // particles
    static constexpr double CPU_STEP_MS = 10.0;              // the CPU's own time a step
    static constexpr double FULL_SPEED = 0.9;                // of the display's rate
    static constexpr double BETTER = 1.1;                    // the second's frames over the first's
    static constexpr int SETTLE = 1; // measurements ignored after a start or a switch

    // A world of `particles` to choose for, shown at `displayRate` frames a
    // second: where to start (true: the GPU). Forgets any choice before.
    bool start(int particles, double displayRate);
    // A measurement (over a second or so) where the physics is now: frames a
    // second, and the CPU's time a step (on the GPU, what the CPU spends on
    // it). Returns where it should be: unchanged, or switched to measure
    // the other or to keep it.
    bool measured(bool onGpu, double fps, double stepMs);
    // Still measuring (a choice not made yet).
    bool deciding() const { return phase != Phase::Done; }
    // What it chose and why, in a few words with the numbers ("" while
    // deciding), for a status line.
    const std::string &why() const { return said; }

private:
    enum class Phase { First, Second, Done };
    Phase phase = Phase::Done;
    int particles = 0, settle = 0;
    double rate = 60.0, firstFps = 0.0;
    std::string said;

    bool decide(bool onGpu, const std::string &because);
};
} // namespace mobius
