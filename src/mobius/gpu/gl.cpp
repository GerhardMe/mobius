#include "mobius/gpu/gl.hpp"
#include <cstdio>
#include <initializer_list>

namespace mobius
{
GlFunctions gl;

bool GlFunctions::load(GetProcAddress getProc)
{
    bool ok = true;
#define MOBIUS_GL_LOAD(type, name)                                                                                     \
    name = reinterpret_cast<type>(getProc("gl" #name));                                                  \
    if (!name)                                                                                                         \
    {                                                                                                                  \
        fprintf(stderr, "OpenGL: gl" #name " missing\n");                                                              \
        ok = false;                                                                                                    \
    }
    MOBIUS_GL_FUNCTIONS(MOBIUS_GL_LOAD)
#undef MOBIUS_GL_LOAD
    return ok;
}

bool GlFunctions::loadCompute(GetProcAddress getProc)
{
    bool ok = true;
#define MOBIUS_GL_LOAD(type, name)                                                                                     \
    name = reinterpret_cast<type>(getProc("gl" #name));                                                  \
    if (!name)                                                                                                         \
    {                                                                                                                  \
        fprintf(stderr, "OpenGL: gl" #name " missing\n");                                                              \
        ok = false;                                                                                                    \
    }
    MOBIUS_GL_COMPUTE_FUNCTIONS(MOBIUS_GL_LOAD)
#undef MOBIUS_GL_LOAD
    return ok;
}

namespace
{
GLuint compile(GLenum kind, const char *source, const std::string &name)
{
    const GLuint shader = gl.CreateShader(kind);
    gl.ShaderSource(shader, 1, &source, nullptr);
    gl.CompileShader(shader);
    GLint ok = 0;
    gl.GetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok)
    {
        char log[2048];
        gl.GetShaderInfoLog(shader, sizeof log, nullptr, log);
        fprintf(stderr, "OpenGL: %s's %s shader does not compile:\n%s\n", name.c_str(),
                kind == GL_VERTEX_SHADER ? "vertex" : kind == GL_FRAGMENT_SHADER ? "fragment" : "compute", log);
        gl.DeleteShader(shader);
        return 0;
    }
    return shader;
}

// A program of the given shaders, linked (they are deleted); 0 if it does
// not link.
GLuint link(std::initializer_list<GLuint> shaders, const std::string &name)
{
    const GLuint program = gl.CreateProgram();
    for (GLuint shader : shaders)
        gl.AttachShader(program, shader);
    gl.LinkProgram(program);
    for (GLuint shader : shaders)
        gl.DeleteShader(shader);
    GLint ok = 0;
    gl.GetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok)
    {
        char log[2048];
        gl.GetProgramInfoLog(program, sizeof log, nullptr, log);
        fprintf(stderr, "OpenGL: %s does not link:\n%s\n", name.c_str(), log);
        gl.DeleteProgram(program);
        return 0;
    }
    return program;
}
} // namespace

unsigned glProgram(const char *vertex, const char *fragment, const std::string &name)
{
    const GLuint vs = compile(GL_VERTEX_SHADER, vertex, name), fs = compile(GL_FRAGMENT_SHADER, fragment, name);
    if (!vs || !fs)
    {
        if (vs)
            gl.DeleteShader(vs);
        if (fs)
            gl.DeleteShader(fs);
        return 0;
    }
    return link({vs, fs}, name);
}

unsigned glComputeProgram(const char *source, const std::string &name)
{
    const GLuint cs = compile(GL_COMPUTE_SHADER, source, name);
    return cs ? link({cs}, name) : 0;
}

} // namespace mobius
