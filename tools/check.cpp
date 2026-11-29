#include "check.hpp"
#include "mobius/scene/scene.hpp"
#include "png_file.hpp"
#include "mobius/core/thread_pool.hpp"
#include "mobius/gpu/gpu_physics.hpp"
#ifndef __EMSCRIPTEN__ // (no OpenGL 4.3 on the web)
#include "gpu_context.hpp"
#endif
#ifdef MOBIUS_WEBGPU
#include "mobius/gpu/webgpu_device.hpp"
#include "webgpu_context.hpp"
#endif
#include <glm/geometric.hpp>
#include <memory>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

using namespace mobius;

namespace
{
constexpr int TILE = 320;        // pixels a moment's picture is wide and tall
constexpr float FRAME = 1.0f / 60.0f;

// The world's particles drawn top down into the tile at column, framed
// round them all (a little margin), each a dot coloured by its height
// (low blue to high warm), the distances as lines.
void drawMoment(std::vector<uint8_t> &rgba, int width, int column, const ParticleWorld &world,
                const ParticleSpace &space)
{
    const auto &points = world.particles();
    glm::vec3 lo(1e30f), hi(-1e30f);
    for (const ParticleWorld::Particle &p : points)
    {
        lo = glm::min(lo, space.position(p.at));
        hi = glm::max(hi, space.position(p.at));
    }
    const float extent = std::max({hi.x - lo.x, hi.z - lo.z, 20.0f}) * 1.15f;
    const float scale = TILE / extent, midX = 0.5f * (lo.x + hi.x), midZ = 0.5f * (lo.z + hi.z);
    const float span = std::max(hi.y - lo.y, 1e-3f);
    auto dot = [&](int x, int y, uint8_t r, uint8_t g, uint8_t b)
    {
        if (x < 0 || y < 0 || x >= TILE || y >= TILE)
            return;
        uint8_t *p = &rgba[(static_cast<size_t>(y) * width + column * TILE + x) * 4];
        p[0] = r;
        p[1] = g;
        p[2] = b;
        p[3] = 255;
    };
    for (int y = 0; y < TILE; y++)
        for (int x = 0; x < TILE; x++)
            dot(x, y, 24, 26, 34);
    auto toPixel = [&](glm::vec3 q) { return Vec2{TILE * 0.5f + (q.x - midX) * scale, TILE * 0.5f + (q.z - midZ) * scale}; };
    world.forEachDistance([&](int a, int b) {
        const Vec2 pa = toPixel(space.position(points[a].at)), pb = toPixel(space.position(points[b].at));
        const int n = static_cast<int>((pb - pa).length()) + 1;
        for (int i = 0; i <= n; i++)
        {
            const Vec2 q = pa + (pb - pa) * (static_cast<float>(i) / n);
            dot(static_cast<int>(q.x), static_cast<int>(q.y), 70, 110, 170);
        }
    });
    for (const ParticleWorld::Particle &p : points)
    {
        const glm::vec3 at = space.position(p.at);
        const float h = (at.y - lo.y) / span;
        const Vec2 c = toPixel(at);
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
                dot(static_cast<int>(c.x) + dx, static_cast<int>(c.y) + dy, static_cast<uint8_t>(80 + 170 * h),
                    static_cast<uint8_t>(140 + 80 * h), static_cast<uint8_t>(250 - 150 * h));
    }
}
} // namespace

// ---------------------------------------------------------------------------
// runCheck — see the header.
// ---------------------------------------------------------------------------
bool runCheck(const std::string &scenePath, const std::string &surfacesDir, const std::string &pngPath, bool onGpu,
              bool profile, bool onWebGpu, bool noWait, bool lateReads)
{
    Scene scene;
    if (!scene.load(scenePath, surfacesDir))
        return false;
    ThreadPool pool;
    ParticleWorld world(*scene.space);
    world.pool = &pool;
    world.lateReads = lateReads;
    // The contexts before the physics: it lets go of its buffers first.
#ifndef __EMSCRIPTEN__
    GpuContext context;
#endif
#ifdef MOBIUS_WEBGPU
    WebGpuContext webGpu;
#endif
    GpuPhysics gpu;
    gpu.profile = profile;
    gpu.waitForBreaks = !noWait;
#ifndef __EMSCRIPTEN__
    if (onGpu)
    {
        if (!context.open() || !gpu.init(*scene.space))
            return false;
        printf("Physics on the GPU: %s\n", context.device().c_str());
        world.gpu = &gpu;
    }
#else
    if (onGpu)
    {
        fprintf(stderr, "No OpenGL in the WebAssembly build: --webgpu\n");
        return false;
    }
#endif
#ifdef MOBIUS_WEBGPU
    if (onWebGpu)
    {
        if (!webGpu.open())
            return false;
        auto device = std::make_unique<WebGpuDevice>(webGpu.instance, webGpu.device);
        if (!device->init() || !gpu.start(std::move(device), *scene.space))
            return false;
        printf("Physics on the GPU: %s\n", webGpu.name().c_str());
        world.gpu = &gpu;
    }
#else
    if (onWebGpu)
    {
        fprintf(stderr, "Built without WebGPU\n");
        return false;
    }
#endif
    const std::vector<ParticleBody> bodies = scene.populate(world).bodies;
    printf("%s on %s: %zu bodies, %zu particles\n", scenePath.c_str(), scene.surfaceFile.c_str(), bodies.size(),
           world.particles().size());

    const int columns = static_cast<int>(scene.moments.size());
    std::vector<uint8_t> rgba(static_cast<size_t>(TILE * columns) * TILE * 4, 0);
    int moment = 0;
    double stepping = 0.0;
    const int frames = static_cast<int>(std::lround(scene.duration / FRAME));
    for (int f = 0; f <= frames; f++)
    {
        const float t = static_cast<float>(f) * FRAME;
        if (f % 30 == 0)
        {
            const ParticleWorld::Strain strain = world.strain();
            printf("  t %4.1f  strain: distance %5.2f%% angle %5.2f°", t, 100.0f * strain.distance,
                   strain.angle * 180.0f / static_cast<float>(M_PI));
            if (world.brokenCount() > 0) // only once something broke: other timelines as they were
                printf("  broken %d", world.brokenCount());
            printf("\n");
            for (size_t b = 0; b < bodies.size(); b++)
            {
                glm::vec3 middle(0.0f);
                float speed = 0.0f;
                for (int i : bodies[b].particles)
                {
                    middle += scene.space->position(world.particles()[i].at);
                    speed += world.particles()[i].velocity.length();
                }
                middle /= static_cast<float>(bodies[b].particles.size());
                speed /= static_cast<float>(bodies[b].particles.size());
                printf("    %-20s middle (%7.1f %7.1f %7.1f)  speed %5.1f", scene.bodies[b].name.c_str(), middle.x,
                       middle.y, middle.z, speed);
                std::vector<int> pieces; // its particles' bodies now (broken: more than one; dust not counted)
                for (int i : bodies[b].particles)
                    if (!world.particles()[i].gone &&
                        std::find(pieces.begin(), pieces.end(), world.particles()[i].body) == pieces.end())
                        pieces.push_back(world.particles()[i].body);
                if (pieces.size() > 1)
                    printf("  pieces %zu", pieces.size());
                printf("\n");
            }
        }
        if (moment < columns && t + 0.5f * FRAME >= scene.moments[moment])
            drawMoment(rgba, TILE * columns, moment++, world, *scene.space);
        if (f == frames)
            break;
        const auto t0 = std::chrono::steady_clock::now();
        world.step(FRAME);
        stepping += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }
    printf("  %.2f ms a frame\n", stepping / frames);
    if (onGpu || onWebGpu)
        printf("  GPU: %.3f ms a step in its shaders; %d colours, %d batches in %zu phases (%d big); fell short: %u links, %u walls, %u "
               "neighbours, %u touches\n",
               gpu.gpuMs / std::max(1L, gpu.timed), gpu.colourCount, gpu.batchCount, gpu.phases.size(),
               gpu.batchCount - gpu.sharedBatches, gpu.lostLinks, gpu.lostWalls,
               gpu.lostNeighbours, gpu.lostTouches);
    for (int p = 0; p < GpuPhysics::PROGRAMS; p++)
        if (gpu.profileCount[p] > 0)
            printf("  GPU %-14s %.4f ms a dispatch, %.3f ms a frame\n", GpuPhysics::programName(p),
                   gpu.profileMs[p] / gpu.profileCount[p], gpu.profileMs[p] / frames);
    const bool ok = savePng(pngPath, TILE * columns, TILE, rgba);
    printf("%s %s\n", ok ? "Saved" : "Could not save", pngPath.c_str());
    return ok;
}
