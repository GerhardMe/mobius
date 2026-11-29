#include "mobius/gpu/body_mesh.hpp"
#include <algorithm>
#include <cmath>

namespace mobius
{

namespace
{
glm::vec3 normalizedOrZero(glm::vec3 v)
{
    const float l = glm::length(v);
    return l > 0.0f ? v / l : glm::vec3(0.0f);
}

// What the GPU's draw program does, on the CPU (gl_device.cpp's DRAW_MAIN:
// raised, fan, ribbon, drawDisc, stressed, packColour).
struct Mesher
{
    const ParticleSpace &space;
    const BodyDrawer::Look &look;
    std::vector<BodyVertex> &out;

    float ahead(glm::vec3 p) const { return -glm::dot(p - look.cam.eye, look.cam.back); }
    glm::vec3 raised(glm::vec3 p, float units) const
    {
        const glm::vec3 towards = look.cam.eye - p;
        const float distance = glm::length(towards);
        return distance > 0.0f ? p + towards * (std::min(units + look.lift * distance, 0.5f * distance) / distance) : p;
    }
    void put(glm::vec3 p, Rgba c) { out.push_back({p.x, p.y, p.z, c}); }
    // A disc of radius r round `at`: its rim's corners walked out along the
    // surface, a fan of triangles from its middle.
    void fan(SpacePoint at, float r, int corners, float units, Rgba colour)
    {
        const glm::vec3 middle = raised(space.position(at), units);
        auto rim = [&](int k) {
            const float angle = static_cast<float>(k) * 6.28318530718f / static_cast<float>(corners);
            return raised(space.position(space.move(at, Vec2{std::cos(angle), std::sin(angle)} * r)), units);
        };
        const glm::vec3 first = rim(0);
        glm::vec3 last = first;
        for (int k = 1; k <= corners; k++)
        {
            const glm::vec3 next = k == corners ? first : rim(k);
            put(middle, colour);
            put(last, colour);
            put(next, colour);
            last = next;
        }
    }
    // The surface's outward normal at a point (its chart's x crossed with y).
    glm::vec3 normalAt(SpacePoint at, glm::vec3 p) const
    {
        const glm::vec3 x = space.position({at.cell, at.p + Vec2{1.0f, 0.0f}}) - p;
        const glm::vec3 y = space.position({at.cell, at.p + Vec2{0.0f, 1.0f}}) - p;
        return normalizedOrZero(glm::cross(x, y));
    }
    // A join a..b as a ribbon in the surface, in two pieces, its middle
    // walked out halfway along the way between.
    void ribbon(SpacePoint a, SpacePoint b, float r, Rgba colour)
    {
        const SpacePoint along[3] = {a, space.move(a, space.between(a, b) * 0.5f), b};
        glm::vec3 p[3];
        for (int m = 0; m < 3; m++)
            p[m] = space.position(along[m]);
        if (ahead(p[0]) <= look.cam.nearZ || ahead(p[2]) <= look.cam.nearZ)
            return;
        const float units = (look.bodyLift + look.layerStep) * r;
        glm::vec3 left[3], right[3];
        for (int m = 0; m < 3; m++)
        {
            const glm::vec3 way = p[std::min(m + 1, 2)] - p[std::max(m - 1, 0)];
            const glm::vec3 across = normalizedOrZero(glm::cross(normalAt(along[m], p[m]), way));
            const float half = 0.5f * std::max(look.joinShare * r, look.linePixels * static_cast<float>(look.sampling) *
                                                                       std::max(ahead(p[m]), look.cam.nearZ) / look.cam.focal);
            left[m] = raised(p[m] + across * half, units);
            right[m] = raised(p[m] - across * half, units);
        }
        for (int m = 0; m < 2; m++)
        {
            put(left[m], colour);
            put(right[m], colour);
            put(right[m + 1], colour);
            put(left[m], colour);
            put(right[m + 1], colour);
            put(left[m + 1], colour);
        }
    }
};

Rgba scaled(Rgba c, float by)
{
    auto channel = [&](uint8_t v) { return static_cast<uint8_t>(std::min(255.0f, v * by + 0.5f)); };
    return {channel(c.r), channel(c.g), channel(c.b), 255};
}

// c gone towards blood with share past calm (the GPU's stressed).
Rgba stressed(Rgba c, Rgba blood, float calm, float share)
{
    const float w = std::clamp((share - calm) / (1.0f - calm), 0.0f, 1.0f);
    auto mix = [&](uint8_t a, uint8_t b) { return static_cast<uint8_t>(a + (b - a) * w + 0.5f); };
    return {mix(c.r, blood.r), mix(c.g, blood.g), mix(c.b, blood.b), 255};
}
} // namespace

// ---------------------------------------------------------------------------
// meshBodies — see the header.
// ---------------------------------------------------------------------------
void meshBodies(const ParticleWorld &world, const ParticleSpace &space, const BodyDrawer::Look &look,
                std::vector<BodyVertex> &out)
{
    out.clear();
    const std::vector<ParticleWorld::Particle> &points = world.particles();
    Mesher mesher{space, look, out};
    auto colourOf = [&](const std::vector<Rgba> &colours, int body) {
        return body >= 0 && body < static_cast<int>(colours.size()) ? colours[body] : Rgba{255, 255, 255, 255};
    };
    std::vector<float> nodeShare(points.size(), 0.0f);
    world.forEachAngleStrain([&](int j, float share) { nodeShare[j] = std::max(nodeShare[j], share); });
    std::vector<glm::vec3> at(points.size());
    for (size_t i = 0; i < points.size(); i++)
        at[i] = space.position(points[i].at);
    const float pixel = static_cast<float>(look.sampling) / look.cam.focal; // units a pixel at distance 1

    // The selected bodies' outlines, their triangles filled over them.
    for (size_t i = 0; i < points.size(); i++)
    {
        const Rgba rim = colourOf(look.outlineColour, points[i].body);
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || rim.a == 0 || distance <= look.cam.nearZ)
            continue;
        const float r = points[i].radius;
        mesher.fan(points[i].at, r + std::max(look.outlineShare * r, look.outlinePixels * pixel * distance),
                   look.dotCorners, (look.bodyLift - look.layerStep) * r, {rim.r, rim.g, rim.b, 255});
    }
    for (size_t t = 0; t + 2 < look.filled.size(); t += 3)
    {
        const Rgba c = scaled(colourOf(look.nodeColour, points[look.filled[t]].body), look.haloShade);
        for (int k = 0; k < 3; k++)
        {
            const int i = look.filled[t + k];
            mesher.put(points[i].gone ? glm::vec3(0.0f)
                                      : mesher.raised(at[i], (look.bodyLift - 0.5f * look.layerStep) * points[i].radius),
                       c);
        }
    }
    // Every halo, every join, every core.
    for (size_t i = 0; i < points.size(); i++)
    {
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || distance <= look.cam.nearZ)
            continue;
        mesher.fan(points[i].at, std::max(points[i].radius, 0.5f * look.dotPixels * pixel * distance), look.dotCorners,
                   look.bodyLift * points[i].radius, scaled(colourOf(look.nodeColour, points[i].body), look.haloShade));
    }
    world.forEachDistanceStrain([&](int a, int b, float share) {
        if (points[a].gone)
            return;
        mesher.ribbon(points[a].at, points[b].at, 0.5f * (points[a].radius + points[b].radius),
                      stressed(colourOf(look.lineColour, points[a].body), look.blood, look.calm, share));
    });
    for (size_t i = 0; i < points.size(); i++)
    {
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || distance <= look.cam.nearZ)
            continue;
        const float r = points[i].radius;
        mesher.fan(points[i].at, std::max(look.coreShare * r, 0.5f * look.dotPixels * pixel * distance), look.coreCorners,
                   (look.bodyLift + 2.0f * look.layerStep) * r,
                   stressed(colourOf(look.nodeColour, points[i].body), look.blood, look.calm, nodeShare[i]));
    }
}

} // namespace mobius
