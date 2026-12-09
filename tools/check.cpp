#include "check.hpp"
#include "mobius/scene/scene.hpp"
#include "png_file.hpp"
#include "mobius/core/thread_pool.hpp"
#include <glm/geometric.hpp>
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
// (low blue to high warm), the distances as lines, the shapes' outlines
// (their corners joined) warm and the walls grey.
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
    std::vector<std::vector<std::vector<SpacePoint>>> outlines;
    for (size_t k = 0; k < world.shapes().size(); k++)
    {
        outlines.push_back(world.shapeCorners(static_cast<int>(k)));
        for (const auto &loop : outlines.back())
            for (const SpacePoint &c : loop)
            {
                lo = glm::min(lo, space.position(c));
                hi = glm::max(hi, space.position(c));
            }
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
    // The walls (grey) and the shapes' outlines (warm).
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
    // The solids' cross-sections (green): on each triangle the edge where
    // the solid's distance at its corners changes sign, between where it
    // crosses the triangle's sides.
    const auto *surface = dynamic_cast<const SurfaceParticleSpace *>(&space);
    for (const ParticleWorld::Solid &solid : world.solids)
        for (size_t t = 0; surface && t < surface->mesh().size(); t++)
        {
            const MeshCell &c = surface->mesh()[t];
            glm::vec3 at[3], way;
            float d[3];
            for (int k = 0; k < 3; k++)
            {
                at[k] = space.position({static_cast<int>(t), c.corner[k]});
                d[k] = solid.distance(at[k], way);
            }
            glm::vec3 cuts[2];
            int n = 0;
            for (int k = 0; k < 3; k++)
            {
                const int j = (k + 1) % 3;
                if ((d[k] < 0.0f) != (d[j] < 0.0f) && n < 2)
                    cuts[n++] = at[k] + (at[j] - at[k]) * (d[k] / (d[k] - d[j]));
            }
            if (n == 2)
                line(cuts[0], cuts[1], 120, 230, 120);
        }
    for (size_t k = 0; k < outlines.size(); k++)
        if (!world.shapes()[k].gone)
            for (const auto &loop : outlines[k])
                for (size_t i = 0; i < loop.size(); i++)
                    line(space.position(loop[i]), space.position(loop[(i + 1) % loop.size()]), 240, 170, 80);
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
bool runCheck(const std::string &scenePath, const std::string &surfacesDir, const std::string &pngPath)
{
    Scene scene;
    if (!scene.load(scenePath, surfacesDir))
        return false;
    ThreadPool pool;
    ParticleWorld world(*scene.space);
    world.pool = &pool;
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
            for (size_t k = 0; k < world.solids.size(); k++)
            {
                const glm::vec3 m = world.solids[k].where();
                printf("    %-20s middle (%7.1f %7.1f %7.1f)  solid\n", scene.solidNames[k].c_str(), m.x, m.y, m.z);
            }
            for (size_t b = 0; b < bodies.size(); b++)
            {
                if (bodies[b].shape >= 0)
                {
                    // A shape: its middle, the speed of it and its turn
                    // (rad/s).
                    const ParticleWorld::Shape &s = world.shapes()[bodies[b].shape];
                    const glm::vec3 middle = scene.space->position(s.at);
                    printf("    %-20s middle (%7.1f %7.1f %7.1f)  speed %5.1f  spin %5.2f\n", scene.bodies[b].name.c_str(),
                           middle.x, middle.y, middle.z, s.velocity.length(), s.spin);
                    continue;
                }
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
    const bool ok = savePng(pngPath, TILE * columns, TILE, rgba);
    printf("%s %s\n", ok ? "Saved" : "Could not save", pngPath.c_str());
    return ok;
}
