#pragma once
#include <string>
#include <webgpu/webgpu.h>

// ---------------------------------------------------------------------------
// WebGpuContext — a WebGPU device for the check (--webgpu): the instance
// (on the web able to wait: TimedWaitAny), the adapter (the fast one where
// there are two), and a device with all the adapter allows (the physics
// needs more storage buffers a shader than WebGPU's least: 9), its errors
// printed. On the desktop wgpu-native, on the web the browser's WebGPU
// (emdawnwebgpu).
// ---------------------------------------------------------------------------
class WebGpuContext
{
public:
    WebGpuContext() = default;
    WebGpuContext(const WebGpuContext &) = delete;
    WebGpuContext &operator=(const WebGpuContext &) = delete;
    ~WebGpuContext();

    // False, said why, where there is no WebGPU.
    bool open();
    // "WebGPU on <adapter>".
    std::string name() const { return described; }

    WGPUInstance instance = nullptr;
    WGPUAdapter adapter = nullptr;
    WGPUDevice device = nullptr;

private:
    std::string described;
};
