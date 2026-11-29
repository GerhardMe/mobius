#pragma once
#include <string>

struct SDL_Window;

// ---------------------------------------------------------------------------
// GpuContext — an OpenGL 4.3 core context without a window to see (for the
// physics on the GPU where nothing is drawn: --check --gpu): SDL's
// offscreen driver (EGL, on the machine's GPU: the NVIDIA eGPU where one
// is plugged in), else a hidden window on the usual driver. The GL
// functions and the compute ones loaded (view/gl.hpp).
// ---------------------------------------------------------------------------
class GpuContext
{
public:
    GpuContext() = default;
    GpuContext(const GpuContext &) = delete;
    GpuContext &operator=(const GpuContext &) = delete;
    ~GpuContext();

    // False, said why, where there is no OpenGL 4.3.
    bool open();
    // "OpenGL <version> on <GPU>".
    std::string device() const;

private:
    SDL_Window *window = nullptr;
    void *context = nullptr;
};
