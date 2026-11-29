#pragma once
#include "mobius/gpu/body_drawer.hpp"
#include "mobius/gpu/gpu_device.hpp"

namespace mobius
{
// ---------------------------------------------------------------------------
// GlDevice — GpuDevice on OpenGL 4.3: the programs GLSL compute shaders,
// the buffers shader storage buffers bound by GpuBuffer, a memory barrier
// after each dispatch, the readback slots buffers copied into behind a
// fence. Needs a current OpenGL 4.3 context with gl's functions loaded
// (gl.load, gl.loadCompute).
// ---------------------------------------------------------------------------
class GlDevice final : public GpuDevice
{
public:
    GlDevice() = default;
    GlDevice(const GlDevice &) = delete;
    GlDevice &operator=(const GlDevice &) = delete;
    ~GlDevice() override;

    // The programs built and the buffers made; false, said why, if not.
    bool init();

    void fill(GpuBuffer b, const void *data, size_t bytes) override;
    void reserve(GpuBuffer b, size_t bytes) override;
    void write(GpuBuffer b, size_t offset, const void *data, size_t bytes) override;
    size_t capacity(GpuBuffer b) const override { return capacities[b]; }
    void begin() override;
    void dispatch(int program, size_t groups, const GpuUniforms &u) override;
    void end() override;
    void copy(int slot, const std::vector<std::pair<GpuBuffer, size_t>> &parts) override;
    bool ready(int slot) override;
    bool read(int slot, size_t offset, void *out, size_t bytes) override;
    void drop(int slot) override;
    void readNow(GpuBuffer b, void *out, size_t bytes) override;
    void collectTimes(double &ms, long &runs) override;

    // The bodies' triangles written (GpuPhysics::drawBodies: the draw
    // program's three passes, the look as its uniforms; threads: each
    // pass's); the buffer they are in.
    bool draw(const BodyDrawer::Look &look, const GpuUniforms &u, int distanceCount, int filledCount,
              const size_t threads[3], unsigned &buffer);

private:
    static constexpr int SLOTS = 3, UNIFORM_WORDS = sizeof(GpuUniforms) / 4;
    unsigned buffers[GPU_BUFFERS] = {};
    size_t capacities[GPU_BUFFERS] = {};
    std::vector<unsigned> programs;
    // Each program's uniforms' locations and the values they hold (set
    // again only when changed).
    std::vector<std::vector<int>> locations;
    std::vector<std::vector<uint32_t>> held;
    unsigned slotBuffers[SLOTS] = {};
    size_t slotBytes[SLOTS] = {};
    void *fences[SLOTS] = {};
    // The run's timer (a query), the runs' in flight, and the spare ones.
    unsigned timer = 0, profileTimer = 0;
    std::vector<unsigned> timers, freeTimers;
};

} // namespace mobius
