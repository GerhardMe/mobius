#include "gpu_context.hpp"
#include "mobius/gpu/gl.hpp"
#include <SDL2/SDL.h>
#include <cstdio>
#include <cstdlib>

using namespace mobius;

// ---------------------------------------------------------------------------
// open — see the header. The offscreen driver first (never a window on the
// desktop), unless SDL_VIDEODRIVER says otherwise.
// ---------------------------------------------------------------------------
bool GpuContext::open()
{
    if (!getenv("SDL_VIDEODRIVER"))
        SDL_SetHint(SDL_HINT_VIDEODRIVER, "offscreen");
    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
        fprintf(stderr, "GPU: SDL_Init: %s\n", SDL_GetError());
        return false;
    }
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    window = SDL_CreateWindow("Mobius", 0, 0, 64, 64, SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN);
    context = window ? SDL_GL_CreateContext(window) : nullptr;
    if (!context)
    {
        fprintf(stderr, "GPU: no OpenGL 4.3 (%s)\n", SDL_GetError());
        return false;
    }
    return gl.load(SDL_GL_GetProcAddress) && gl.loadCompute(SDL_GL_GetProcAddress);
}

std::string GpuContext::device() const
{
    return std::string("OpenGL ") + reinterpret_cast<const char *>(gl.GetString(GL_VERSION)) + " on " +
           reinterpret_cast<const char *>(gl.GetString(GL_RENDERER));
}

GpuContext::~GpuContext()
{
    if (context)
        SDL_GL_DeleteContext(context);
    if (window)
        SDL_DestroyWindow(window);
    SDL_Quit();
}
