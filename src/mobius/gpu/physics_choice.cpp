#include "mobius/gpu/physics_choice.hpp"
#include <cstdio>

namespace mobius
{
namespace
{
// A number of frames a second or milliseconds, rounded for a status line.
std::string number(double v, int decimals = 0)
{
    char text[32];
    std::snprintf(text, sizeof text, "%.*f", decimals, v);
    return text;
}
} // namespace

// ---------------------------------------------------------------------------
// start — see the header: by the count alone; over GPU_ABOVE decided.
// ---------------------------------------------------------------------------
bool PhysicsChoice::start(int count, double displayRate)
{
    particles = count;
    rate = displayRate > 0.0 ? displayRate : 60.0;
    settle = SETTLE;
    firstFps = 0.0;
    said.clear();
    phase = Phase::First;
    if (particles > GPU_ABOVE)
        return decide(true, std::to_string(particles) + " particles");
    return false;
}

// ---------------------------------------------------------------------------
// measured — see the header. The first measurement (where it started, or
// where the host put it): the CPU dropped if its step is past CPU_STEP_MS;
// kept if it holds the display's rate and the count does not ask for both
// (the GPU anywhere, the CPU under CPU_BELOW); else the other measured. The
// second: the faster by BETTER kept (the CPU only while its step is under
// CPU_STEP_MS).
// ---------------------------------------------------------------------------
bool PhysicsChoice::measured(bool onGpu, double fps, double stepMs)
{
    if (phase == Phase::Done || settle-- > 0)
        return onGpu;
    const char *here = onGpu ? "GPU" : "CPU";
    const std::string numbers = number(fps) + " fps" + (onGpu ? "" : ", step " + number(stepMs, 1) + " ms");
    if (phase == Phase::First)
    {
        if (!onGpu && stepMs > CPU_STEP_MS)
            return decide(true, "the CPU's step " + number(stepMs, 1) + " ms");
        if (fps >= FULL_SPEED * rate && (onGpu || particles < CPU_BELOW))
            return decide(onGpu, std::string("full speed, ") + numbers);
        firstFps = fps;
        phase = Phase::Second;
        settle = SETTLE;
        return !onGpu;
    }
    const char *there = onGpu ? "CPU" : "GPU";
    const bool keep = fps > BETTER * firstFps && (onGpu || stepMs <= CPU_STEP_MS);
    if (keep)
        return decide(onGpu, numbers + " against " + number(firstFps) + " on the " + there);
    return decide(!onGpu, number(firstFps) + " fps against " + numbers + " on the " + here);
}

// Decided: onGpu, because (said with what was chosen).
bool PhysicsChoice::decide(bool onGpu, const std::string &because)
{
    phase = Phase::Done;
    said = std::string(onGpu ? "GPU" : "CPU") + ": " + because;
    return onGpu;
}
} // namespace mobius
