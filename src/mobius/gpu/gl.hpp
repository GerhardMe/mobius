#pragma once
#include <GL/gl.h>
#include <GL/glext.h>
#include <string>

namespace mobius
{
// ---------------------------------------------------------------------------
// The OpenGL functions the GPU path uses (OpenGL 3.3 core), loaded through
// the host's getProcAddress (SDL_GL_GetProcAddress, glfwGetProcAddress,
// eglGetProcAddress): no GL library is linked, so a program using the
// library still starts where there is none (and runs on the CPU).
// OpenGL 1.1's are declared by the header, the rest have function pointer
// types.
// ---------------------------------------------------------------------------
#define MOBIUS_GL_FUNCTIONS(X)                                                                                         \
    X(decltype(&glGetString), GetString)                                                                               \
    X(decltype(&glGetError), GetError)                                                                                 \
    X(decltype(&glViewport), Viewport)                                                                                 \
    X(decltype(&glClearColor), ClearColor)                                                                             \
    X(decltype(&glClear), Clear)                                                                                       \
    X(decltype(&glEnable), Enable)                                                                                     \
    X(decltype(&glDisable), Disable)                                                                                   \
    X(decltype(&glBlendFunc), BlendFunc)                                                                               \
    X(decltype(&glDepthFunc), DepthFunc)                                                                               \
    X(decltype(&glDepthMask), DepthMask)                                                                               \
    X(decltype(&glPixelStorei), PixelStorei)                                                                           \
    X(decltype(&glReadPixels), ReadPixels)                                                                             \
    X(decltype(&glDrawArrays), DrawArrays)                                                                             \
    X(decltype(&glGenTextures), GenTextures)                                                                           \
    X(decltype(&glDeleteTextures), DeleteTextures)                                                                     \
    X(decltype(&glBindTexture), BindTexture)                                                                           \
    X(decltype(&glTexImage2D), TexImage2D)                                                                             \
    X(decltype(&glTexSubImage2D), TexSubImage2D)                                                                       \
    X(decltype(&glTexParameteri), TexParameteri)                                                                       \
    X(PFNGLACTIVETEXTUREPROC, ActiveTexture)                                                                           \
    X(PFNGLGENBUFFERSPROC, GenBuffers)                                                                                 \
    X(PFNGLDELETEBUFFERSPROC, DeleteBuffers)                                                                           \
    X(PFNGLBINDBUFFERPROC, BindBuffer)                                                                                 \
    X(PFNGLBUFFERDATAPROC, BufferData)                                                                                 \
    X(PFNGLGENVERTEXARRAYSPROC, GenVertexArrays)                                                                       \
    X(PFNGLDELETEVERTEXARRAYSPROC, DeleteVertexArrays)                                                                 \
    X(PFNGLBINDVERTEXARRAYPROC, BindVertexArray)                                                                       \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, EnableVertexAttribArray)                                                       \
    X(PFNGLVERTEXATTRIBPOINTERPROC, VertexAttribPointer)                                                               \
    X(PFNGLCREATESHADERPROC, CreateShader)                                                                             \
    X(PFNGLDELETESHADERPROC, DeleteShader)                                                                             \
    X(PFNGLSHADERSOURCEPROC, ShaderSource)                                                                             \
    X(PFNGLCOMPILESHADERPROC, CompileShader)                                                                           \
    X(PFNGLGETSHADERIVPROC, GetShaderiv)                                                                               \
    X(PFNGLGETSHADERINFOLOGPROC, GetShaderInfoLog)                                                                     \
    X(PFNGLCREATEPROGRAMPROC, CreateProgram)                                                                           \
    X(PFNGLDELETEPROGRAMPROC, DeleteProgram)                                                                           \
    X(PFNGLATTACHSHADERPROC, AttachShader)                                                                             \
    X(PFNGLLINKPROGRAMPROC, LinkProgram)                                                                               \
    X(PFNGLGETPROGRAMIVPROC, GetProgramiv)                                                                             \
    X(PFNGLGETPROGRAMINFOLOGPROC, GetProgramInfoLog)                                                                   \
    X(PFNGLUSEPROGRAMPROC, UseProgram)                                                                                 \
    X(PFNGLGETUNIFORMLOCATIONPROC, GetUniformLocation)                                                                 \
    X(PFNGLUNIFORM1IPROC, Uniform1i)                                                                                   \
    X(PFNGLUNIFORM1FPROC, Uniform1f)                                                                                   \
    X(PFNGLUNIFORM3FPROC, Uniform3f)                                                                                   \
    X(PFNGLUNIFORM4FPROC, Uniform4f)                                                                                   \
    X(PFNGLUNIFORMMATRIX4FVPROC, UniformMatrix4fv)                                                                     \
    X(PFNGLGENFRAMEBUFFERSPROC, GenFramebuffers)                                                                       \
    X(PFNGLDELETEFRAMEBUFFERSPROC, DeleteFramebuffers)                                                                 \
    X(PFNGLBINDFRAMEBUFFERPROC, BindFramebuffer)                                                                       \
    X(PFNGLFRAMEBUFFERTEXTURE2DPROC, FramebufferTexture2D)                                                             \
    X(PFNGLCHECKFRAMEBUFFERSTATUSPROC, CheckFramebufferStatus)                                                         \
    X(PFNGLGENRENDERBUFFERSPROC, GenRenderbuffers)                                                                     \
    X(PFNGLDELETERENDERBUFFERSPROC, DeleteRenderbuffers)                                                               \
    X(PFNGLBINDRENDERBUFFERPROC, BindRenderbuffer)                                                                     \
    X(PFNGLRENDERBUFFERSTORAGEPROC, RenderbufferStorage)                                                               \
    X(PFNGLFRAMEBUFFERRENDERBUFFERPROC, FramebufferRenderbuffer)                                                       \
    X(PFNGLBLITFRAMEBUFFERPROC, BlitFramebuffer)                                                                       \
    X(PFNGLGENQUERIESPROC, GenQueries)                                                                                 \
    X(PFNGLDELETEQUERIESPROC, DeleteQueries)                                                                           \
    X(PFNGLBEGINQUERYPROC, BeginQuery)                                                                                 \
    X(PFNGLENDQUERYPROC, EndQuery)                                                                                     \
    X(PFNGLGETQUERYOBJECTIVPROC, GetQueryObjectiv)                                                                     \
    X(PFNGLGETQUERYOBJECTUI64VPROC, GetQueryObjectui64v)

// OpenGL 4.3's, for the physics on the GPU (compute shaders and storage
// buffers): loaded apart, so the view still draws where there are none.
#define MOBIUS_GL_COMPUTE_FUNCTIONS(X)                                                                                 \
    X(decltype(&glFinish), Finish)                                                                                     \
    X(PFNGLDISPATCHCOMPUTEPROC, DispatchCompute)                                                                       \
    X(PFNGLBINDBUFFERBASEPROC, BindBufferBase)                                                                         \
    X(PFNGLMEMORYBARRIERPROC, MemoryBarrier)                                                                           \
    X(PFNGLBUFFERSUBDATAPROC, BufferSubData)                                                                           \
    X(PFNGLGETBUFFERSUBDATAPROC, GetBufferSubData)                                                                     \
    X(PFNGLCOPYBUFFERSUBDATAPROC, CopyBufferSubData)                                                                   \
    X(PFNGLFENCESYNCPROC, FenceSync)                                                                                   \
    X(PFNGLCLIENTWAITSYNCPROC, ClientWaitSync)                                                                         \
    X(PFNGLDELETESYNCPROC, DeleteSync)

struct GlFunctions
{
#define MOBIUS_GL_MEMBER(type, name) type name = nullptr;
    MOBIUS_GL_FUNCTIONS(MOBIUS_GL_MEMBER)
    MOBIUS_GL_COMPUTE_FUNCTIONS(MOBIUS_GL_MEMBER)
#undef MOBIUS_GL_MEMBER

    // A function's address by its name ("glGetString"), in the current
    // context: the host's loader.
    using GetProcAddress = void *(*)(const char *name);
    // All of them from the current context; false, with the missing ones
    // named, if any is missing.
    bool load(GetProcAddress getProc);
    // The same for OpenGL 4.3's (after load).
    bool loadCompute(GetProcAddress getProc);
};

// The functions, once load() has run on a context.
extern GlFunctions gl;

// A program from a vertex and a fragment shader's source; 0, with the
// compiler's words printed, if either does not compile or they do not link.
unsigned glProgram(const char *vertex, const char *fragment, const std::string &name);
// The same, a compute shader's (OpenGL 4.3).
unsigned glComputeProgram(const char *source, const std::string &name);

} // namespace mobius
