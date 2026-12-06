#include "check.hpp"
#include "mobius/scene/scene.hpp"
#include "mobius/particles/skin.hpp"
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
// (low blue to high warm), the distances as lines, the bodies' edges (their
// solid sides) warm and the walls grey.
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
    auto line = [&](glm::vec3 a, glm::vec3 b, uint8_t r, uint8_t g, uint8_t bl) {
        const Vec2 pa = toPixel(a), pb = toPixel(b);
        const int n = static_cast<int>((pb - pa).length()) + 1;
        if (n > 4 * TILE)
            return;
        for (int i = 0; i <= n; i++)
        {
            const Vec2 q = pa + (pb - pa) * (static_cast<float>(i) / n);
            dot(static_cast<int>(q.x), static_cast<int>(q.y), r, g, bl);
        }
    };
    // The walls (grey) and the bodies' edges (warm: solid sides).
    if (const auto *surface = dynamic_cast<const SurfaceParticleSpace *>(&space))
    {
        const SurfaceWalls &walls = surface->wallList();
        for (size_t t = 0; t + 1 < walls.start.size(); t++)
            for (int w = walls.start[t]; w < walls.start[t + 1]; w++)
            {
                const MeshCell &c = surface->mesh()[t];
                const Vec2 a = c.corner[1] * walls.walls[w].a.x + c.corner[2] * walls.walls[w].a.y;
                const Vec2 b = c.corner[1] * walls.walls[w].b.x + c.corner[2] * walls.walls[w].b.y;
                line(space.position({static_cast<int>(t), a}), space.position({static_cast<int>(t), b}), 150, 150, 150);
            }
    }
    for (const ParticleWorld::Edge &e : world.edgeList())
        line(space.position(points[e.a].at), space.position(points[e.b].at), 240, 170, 80);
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

// ---------------------------------------------------------------------------
// runSkinCheck — see the header.
// ---------------------------------------------------------------------------
bool runSkinCheck(const std::string &scenePath, const std::string &surfacesDir)
{
    Scene scene;
    if (!scene.load(scenePath, surfacesDir))
        return false;
    ThreadPool pool;
    ParticleWorld world(*scene.space);
    world.pool = &pool;
    const Scene::Made made = scene.populate(world);
    const SurfaceParticleSpace &space = *scene.space;
    std::vector<Skin> skins(made.bodies.size());
    std::vector<std::vector<float>> turn(made.bodies.size()); // per skin triangle, its turn at the start
    printf("%s: skins\n", scenePath.c_str());
    for (size_t b = 0; b < made.bodies.size(); b++)
    {
        const Scene::BodySpec &spec = *made.specs[b];
        const bool drawn = !spec.file.empty() || spec.outlined(); // else its own triangles' outline
        const auto t0 = std::chrono::steady_clock::now();
        skins[b] = made.jointed[b] ? made.jointed[b]->skin
                                   : makeSkin(drawn ? spec.outlines() : std::vector<std::vector<Vec2>>{},
                                              made.bodies[b], made.rest[b], spec.spacing);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        const Skin &skin = skins[b];
        if (skin.binds.empty())
            continue;
        // Where the drawing laid at the body's place puts each point (as
        // restOf measures the particles: the surface's frame there).
        glm::vec3 fx, fy;
        scene.surface.frame(spec.place3, fx, fy);
        const Vec2 x = scene.surface.chartDirection(spec.place3.triangle, fx),
                   y = scene.surface.chartDirection(spec.place3.triangle, fy);
        const SpacePoint start = {spec.place3.triangle, scene.surface.chartPoint(spec.place3)};
        SkinPose now;
        pose(skin, world, space, now);
        float off = 0.0f;
        for (size_t i = 0; i < skin.drawing.points.size(); i++)
        {
            const Vec2 p = skin.drawing.points[i];
            off = std::max(off, glm::length(now.position[i] - space.position(space.move(start, x * p.x + y * p.y))));
        }
        size_t outside = 0;
        for (const Skin::Bind &bind : skin.binds)
            outside += bind.weight[0] < 0.0f || bind.weight[1] < 0.0f || bind.weight[2] < 0.0f;
        printf("  %-20s %4zu points (%zu outside the body's triangles), %4zu triangles, %zu loops; %.1f ms; "
               "at the start %.4f from the drawing\n",
               spec.name.c_str(), skin.drawing.points.size(), outside, skin.drawing.triangles.size(),
               skin.drawing.loops.size(), ms, off);
    }
    auto measure = [&](size_t b, const SkinPose &now, float &worst, float &mean, int &turned, int &torn) {
        const Skin &skin = skins[b];
        worst = mean = 0.0f;
        turned = torn = 0;
        int sides = 0;
        const bool first = turn[b].empty();
        for (size_t k = 0; k < skin.drawing.triangles.size(); k++)
        {
            const std::array<int, 3> &t = skin.drawing.triangles[k];
            if (!now.kept[k])
            {
                torn++;
                if (first)
                    turn[b].push_back(0.0f);
                continue;
            }
            for (int s = 0; s < 3; s++)
            {
                const int i = t[s], j = t[(s + 1) % 3];
                const float drawn = (skin.drawing.points[i] - skin.drawing.points[j]).length();
                const float off = std::fabs(glm::length(now.position[i] - now.position[j]) / drawn - 1.0f);
                worst = std::max(worst, off);
                mean += off;
                sides++;
            }
            const MeshCell &cell = space.mesh()[now.at[t[0]].cell];
            const glm::vec3 up = glm::cross(cell.x, cell.y);
            const float sign = glm::dot(glm::cross(now.position[t[1]] - now.position[t[0]],
                                                   now.position[t[2]] - now.position[t[0]]), up);
            if (first)
                turn[b].push_back(sign);
            else if ((sign > 0.0f) != (turn[b][k] > 0.0f))
                turned++;
        }
        mean = sides ? mean / sides : 0.0f;
    };
    int moment = 0;
    const int frames = static_cast<int>(std::lround(scene.duration / FRAME));
    for (int f = 0; f <= frames; f++)
    {
        const float t = static_cast<float>(f) * FRAME;
        if (moment < static_cast<int>(scene.moments.size()) && t + 0.5f * FRAME >= scene.moments[moment])
        {
            moment++;
            printf("  t %4.1f\n", t);
            for (size_t b = 0; b < skins.size(); b++)
            {
                if (skins[b].binds.empty())
                    continue;
                SkinPose now;
                const auto t0 = std::chrono::steady_clock::now();
                pose(skins[b], world, space, now);
                const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
                float worst, mean;
                int turned, torn;
                measure(b, now, worst, mean, turned, torn);
                printf("    %-20s stretch worst %6.2f%% mean %5.2f%%  turned over %d  torn %d of %zu  (%.2f ms)\n",
                       made.specs[b]->name.c_str(), 100.0f * worst, 100.0f * mean, turned, torn,
                       skins[b].drawing.triangles.size(), ms);
            }
        }
        if (f == frames)
            break;
        world.step(FRAME);
    }
    return true;
}
