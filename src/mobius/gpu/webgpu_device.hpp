#pragma once
#include "mobius/gpu/gpu_device.hpp"
#include <string>
#include <webgpu/webgpu.h>

namespace mobius
{
// ---------------------------------------------------------------------------
// WebGpuDevice — GpuDevice on WebGPU (webgpu.h: wgpu-native or Dawn on the
// desktop, Emscripten's emdawnwebgpu in the browser): the programs WGSL
// compute pipelines (webgpu_shaders.cpp), the buffers storage buffers bound
// by GpuBuffer, a run of dispatches one compute pass (WebGPU makes each
// dispatch see the one before), the uniforms a slot each of a buffer bound
// at an offset, the readback slots buffers copied into and mapped.
//
// The caller makes the instance and device (as with OpenGL's context): the
// device must allow storage buffers enough for the widest program (the
// joins': 9; init says if not), and the instance be able to wait (on the
// web: Emscripten's JSPI or Asyncify, and the instance made with
// WGPUInstanceFeatureName_TimedWaitAny). Writes go through the queue, so
// they and the runs come in the order called. Where the device has
// timestamp queries (WGPUFeatureName_TimestampQuery, asked for when it was
// made), the GPU's time is measured: a run's whole pass, read when back
// (collectTimes), or with profile each dispatch in a pass of its own, read
// at the run's end (waiting).
// ---------------------------------------------------------------------------
class WebGpuDevice final : public GpuDevice
{
public:
    WebGpuDevice(WGPUInstance instance, WGPUDevice device);
    WebGpuDevice(const WebGpuDevice &) = delete;
    WebGpuDevice &operator=(const WebGpuDevice &) = delete;
    ~WebGpuDevice() override;

    // The pipelines built; false, said why, if not.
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
    bool draw(const BodyDrawer::Look &look, const GpuUniforms &u, int distanceCount, int filledCount,
              const size_t threads[DRAW_PASSES]) override;
    // A buffer (the bodies' triangles, for the host to draw: BODY_VERTICES,
    // made with vertex use: x, y, z floats then RGBA bytes a vertex).
    WGPUBuffer buffer(GpuBuffer b) const { return buffers[b]; }

    // The most storage buffers a program uses (the device must allow it).
    int storageBuffersNeeded() const { return widest; }

private:
    // A program: its pipeline, its bindings (group 0: the buffers it
    // declares, each read-only or not) and their bind group (made again
    // when a buffer it binds was made anew: generation).
    struct Program
    {
        WGPUComputePipeline pipeline = nullptr;
        WGPUBindGroupLayout layout = nullptr;
        std::vector<std::pair<GpuBuffer, bool>> bindings;
        WGPUBindGroup group = nullptr;
        long madeAt = -1;
    };
    // A readback slot: a buffer to map, its size, and whether it is asked
    // for (mapping) and back (mapped).
    struct Slot
    {
        WGPUBuffer buffer = nullptr;
        size_t bytes = 0, used = 0;
        bool asked = false, mapped = false, failed = false;
        long ticket = 0;
        WGPUFuture future{};
        uint64_t submission = 0; // (wgpu-native's: the copy's)
        const uint8_t *data = nullptr; // its mapped range, once asked for
    };
    static constexpr int SLOTS = 5, NOW = 3, TIMES = 4; // NOW: readNow's; TIMES: the timestamps'
    static constexpr int MOST_TIMED = 1024;            // passes timed in a run, at most
    static constexpr size_t UNIFORM_SLOT = 256;

    WGPUInstance instance;
    WGPUDevice device;
    WGPUQueue queue;
    WGPUBuffer buffers[GPU_BUFFERS] = {};
    size_t capacities[GPU_BUFFERS] = {};
    long generation = 0;
    std::vector<Program> programs;
    WGPUBindGroupLayout uniformLayout = nullptr;
    WGPUBuffer uniformBuffer = nullptr;
    WGPUBindGroup uniformGroup = nullptr;
    size_t uniformSlots = 0;
    int widest = 0;
    // The run being encoded: its encoder and pass, and the uniforms of its
    // dispatches (a slot each, written before it is sent).
    WGPUCommandEncoder encoder = nullptr;
    WGPUComputePassEncoder pass = nullptr;
    std::vector<uint8_t> runUniforms;
    // A dispatch with these uniform bytes (at most a slot's).
    void dispatchWith(int program, size_t groups, const void *uniforms, size_t bytes);
    Slot slots[SLOTS];
    // In the browser, a slot's buffer given up while its mapping is still
    // pending is not unmapped and used again: emdawnwebgpu's unmap of a
    // pending map rejects it later, and that late rejection forgets the
    // next mapping's bookkeeping, so the buffer is never unmapped again
    // ("used in submit while mapped"; seen with a snapshot made each
    // frame). It is kept here until its mapping settles, then let go
    // (retire, sweep), and the slot gets a new buffer.
    std::vector<WGPUBuffer> retired;
    void sweep();
    // The timestamps: whether the device has them, their query set (two a
    // pass) and the buffer they are resolved into; this run's timed passes
    // and, with profile, each one's program.
    bool timestamps = false;
    double tick = 1.0; // nanoseconds a timestamp's unit
    WGPUQuerySet querySet = nullptr;
    WGPUBuffer resolved = nullptr;
    int timedPasses = 0;
    bool timingRun = false;
    std::vector<int> timedPrograms;
    void openPass(bool timed);

    // A buffer made (or made bigger: its contents not kept).
    void make(GpuBuffer b, size_t bytes);
    void makeUniforms(size_t count);
    bool build(int program, const std::string &source);
    void ask(int slot, size_t bytes);
    bool wait(int slot);
    void unmap(int slot);
};

// The WGSL of a physics program (GpuPhysics::Program), whole (the library
// and its entry point, `main`); empty if WebGPU has none.
std::string webGpuSource(int program);

} // namespace mobius
