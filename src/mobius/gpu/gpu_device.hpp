#pragma once
#include "mobius/gpu/body_drawer.hpp"
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// GpuDevice — what GpuPhysics asks of the GPU, on OpenGL 4.3 (GlDevice) or
// WebGPU (WebGpuDevice): its storage buffers (by GpuBuffer; grown to fit,
// written, read back), its programs run in order (dispatch: each sees what
// the one before wrote), and copies read later without waiting (readback
// slots). GpuPhysics keeps everything else (what goes where, the order of
// the dispatches, the bookkeeping), so the two run the same steps.
// ---------------------------------------------------------------------------

// The storage buffers, by the binding the shaders give them.
enum GpuBuffer
{
    CELLS,
    PARTICLES,
    CONSTRAINTS,
    ORDER,
    BODIES,
    FLAGS,
    SCRATCH,
    BATCHES,
    WALL_LIST,
    WALL_START,
    NEAR,
    TOUCHES,
    GRID,
    NEIGHBOURS,
    DELTAS,
    MEET,
    UNFOLDS,
    REQUESTS,
    PATCHES,
    LAST_TURNS,
    SPRING_LIST,
    BODY_STACKED = 21, // the bodies' mark scratch: typical rest, the sum and count of how far their distances read, the mark
    BODY_VERTICES = 22, // (the draw's: bindings past the physics' 21)
    NODE_SHARES,
    BODY_COLOURS,
    DRAWN_JOINS,
    FILLED, // the selected bodies' triangles (BodyDrawer::Look::filled)
    GPU_BUFFERS
};

// What a dispatch's program reads besides the buffers (the shaders'
// uniforms), set for each dispatch.
struct GpuUniforms
{
    float h = 0.0f, stepTime = 0.0f, friction = 0.0f, restitution = 0.0f, widest = 0.0f, longJoin = 0.0f;
    int count = 0, buckets = 0, colourCount = 0, bodyCount = 0, meetJoined = 0, meetList = 0, meetApart = 0,
        apartCount = 0, firstBatch = 0, slotsAt = 0, rangesAt = 0, listAt = 0, restsAt = 0, constraintCount = 0,
        springCount = 0, meetSelf = 0, patchCount = 0, moveAfter = 0;
};

class GpuDevice
{
public:
    virtual ~GpuDevice() = default;

    // A buffer's contents replaced from its start, grown to fit (at least
    // 4 bytes); reserve only grows it (its contents then undefined); write
    // puts bytes at an offset within it.
    virtual void fill(GpuBuffer b, const void *data, size_t bytes) = 0;
    virtual void reserve(GpuBuffer b, size_t bytes) = 0;
    virtual void write(GpuBuffer b, size_t offset, const void *data, size_t bytes) = 0;
    virtual size_t capacity(GpuBuffer b) const = 0;

    // A run of dispatches: begin, each program on `groups` workgroups in
    // turn, end (sent to the GPU). Writes between runs come before the
    // runs after them and after those before.
    virtual void begin() = 0;
    virtual void dispatch(int program, size_t groups, const GpuUniforms &u) = 0;
    virtual void end() = 0;

    // Readback slots: copy (parts of buffers, each from its start, one after
    // the other) into the slot and ask for it back; ready (without waiting:
    // whether it is back); read (waiting if need be) bytes from it; drop
    // forgets the copy (not read).
    virtual void copy(int slot, const std::vector<std::pair<GpuBuffer, size_t>> &parts) = 0;
    virtual bool ready(int slot) = 0;
    virtual bool read(int slot, size_t offset, void *out, size_t bytes) = 0;
    virtual void drop(int slot) = 0;
    // A buffer's first bytes read now (waiting for the GPU).
    virtual void readNow(GpuBuffer b, void *out, size_t bytes) = 0;

    // The GPU's own time for a run of dispatches, where it can say (OpenGL's
    // timer queries, WebGPU's timestamps): started with begin when timing
    // (GpuPhysics::step's run alone: the patches', the snapshots' and the
    // drawing's are not steps), and the runs done since read (milliseconds
    // added up, how many).
    virtual void collectTimes(double &ms, long &runs) = 0;
    // The bodies' triangles written into BODY_VERTICES (GpuPhysics::
    // drawBodies: the draw program's four passes, the look as its
    // uniforms; threads: each pass's); false where the device cannot.
    static constexpr int DRAW_PASSES = 4;
    virtual bool draw(const BodyDrawer::Look &, const GpuUniforms &, int /*distanceCount*/, int /*filledCount*/,
                      const size_t /*threads*/[DRAW_PASSES])
    {
        return false;
    }

    // Each dispatch timed apart (waiting for each), into ms[program] and
    // count[program]: GpuPhysics::profile.
    double *profileMs = nullptr;
    long *profileCount = nullptr;
    bool profile = false;
    bool timing = false;
};

} // namespace mobius
