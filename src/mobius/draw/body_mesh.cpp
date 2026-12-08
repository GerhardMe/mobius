#include "mobius/draw/body_mesh.hpp"
#include "mobius/shapes/triangulate.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace mobius
{

namespace
{
glm::vec3 normalizedOrZero(glm::vec3 v)
{
    const float l = glm::length(v);
    return l > 0.0f ? v / l : glm::vec3(0.0f);
}

// The triangles' maker: points raised towards the camera, discs as fans,
// joins as ribbons, all walked out along the surface.
struct Mesher
{
    const ParticleSpace &space;
    const BodyLook &look;
    std::vector<BodyVertex> &out;

    float ahead(glm::vec3 p) const { return -glm::dot(p - look.cam.eye, look.cam.back); }
    glm::vec3 raised(glm::vec3 p, float units, float hairs = 1.0f) const
    {
        const glm::vec3 towards = look.cam.eye - p;
        const float distance = glm::length(towards);
        return distance > 0.0f ? p + towards * (std::min(units + hairs * look.lift * distance, 0.5f * distance) / distance)
                               : p;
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
    // A band along a path of points on the surface (closed: back to its
    // first), half wide either side across the surface, raised.
    void band(const std::vector<SpacePoint> &path, bool closed, float half, float units, Rgba colour)
    {
        const size_t n = path.size();
        if (n < 2)
            return;
        std::vector<glm::vec3> p(n), left(n), right(n);
        for (size_t m = 0; m < n; m++)
            p[m] = space.position(path[m]);
        for (size_t m = 0; m < n; m++)
        {
            const size_t before = closed ? (m + n - 1) % n : (m > 0 ? m - 1 : 0);
            const size_t after = closed ? (m + 1) % n : std::min(m + 1, n - 1);
            const glm::vec3 across = normalizedOrZero(glm::cross(normalAt(path[m], p[m]), p[after] - p[before]));
            left[m] = raised(p[m] + across * half, units);
            right[m] = raised(p[m] - across * half, units);
        }
        for (size_t m = 0; m + 1 < n + (closed ? 1 : 0); m++)
        {
            const size_t k = (m + 1) % n;
            if (ahead(p[m]) <= look.cam.nearZ || ahead(p[k]) <= look.cam.nearZ)
                continue;
            put(left[m], colour);
            put(right[m], colour);
            put(right[k], colour);
            put(left[m], colour);
            put(right[k], colour);
            put(left[k], colour);
        }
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

// c gone towards blood with share past calm.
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
void meshBodies(const ParticleWorld &world, const ParticleSpace &space, const BodyLook &look,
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
    // Every halo, every join, every core (of the bodies drawn as their
    // network: node and line colours not of alpha 0).
    for (size_t i = 0; i < points.size(); i++)
    {
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || distance <= look.cam.nearZ || colourOf(look.nodeColour, points[i].body).a == 0)
            continue;
        mesher.fan(points[i].at, std::max(points[i].radius, 0.5f * look.dotPixels * pixel * distance), look.dotCorners,
                   look.bodyLift * points[i].radius, scaled(colourOf(look.nodeColour, points[i].body), look.haloShade));
    }
    world.forEachDistanceStrain([&](int a, int b, float share) {
        if (points[a].gone || colourOf(look.lineColour, points[a].body).a == 0)
            return;
        mesher.ribbon(points[a].at, points[b].at, 0.5f * (points[a].radius + points[b].radius),
                      stressed(colourOf(look.lineColour, points[a].body), look.blood, look.calm, share));
    });
    for (size_t i = 0; i < points.size(); i++)
    {
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || distance <= look.cam.nearZ || colourOf(look.nodeColour, points[i].body).a == 0)
            continue;
        const float r = points[i].radius;
        mesher.fan(points[i].at, std::max(look.coreShare * r, 0.5f * look.dotPixels * pixel * distance), look.coreCorners,
                   (look.bodyLift + 2.0f * look.layerStep) * r,
                   stressed(colourOf(look.nodeColour, points[i].body), look.blood, look.calm, nodeShare[i]));
    }

    // The shapes (ParticleWorld::Shape) where their pose puts them: their
    // outline's inside cut into pieces no wider than a cell (so they bend
    // with the surface), and their outline split as finely, every point
    // walked from the middle as the shape places its corners; round
    // corners of their radius, and a band of it along their sides: the
    // shape as it meets things. Drawn as their network (their body's node
    // colour not of alpha 0): the whole in the halos' shade, the outline
    // in the line colour, under it a wider rim if selected; else solid,
    // as shape samples after the skins.
    struct Placed
    {
        int shape;
        std::vector<SpacePoint> points;
        std::vector<std::array<int, 3>> triangles;
        std::vector<std::vector<SpacePoint>> loops, corners;
    };
    std::vector<Placed> shapes;
    for (size_t k = 0; k < world.shapes().size(); k++)
    {
        const ParticleWorld::Shape &s = world.shapes()[k];
        if (s.gone || mesher.ahead(space.position(s.at)) <= look.cam.nearZ)
            continue;
        const Triangulation cut = triangulate(s.loops, space.cellSize());
        Placed placed;
        placed.shape = static_cast<int>(k);
        for (const Vec2 p : cut.points)
            placed.points.push_back(world.placeShapePoint(s, p).at);
        placed.triangles = cut.triangles;
        for (const std::vector<int> &loop : cut.loops)
        {
            placed.loops.emplace_back();
            for (int i : loop)
                placed.loops.back().push_back(placed.points[i]);
        }
        placed.corners = world.shapeCorners(static_cast<int>(k));
        shapes.push_back(std::move(placed));
    }
    auto drawShape = [&](const Placed &placed, float units, float grow, Rgba colour) {
        const float r = world.shapes()[placed.shape].radius + grow;
        for (const std::array<int, 3> &t : placed.triangles)
        {
            glm::vec3 p[3];
            bool seen = true;
            for (int m = 0; m < 3; m++)
            {
                p[m] = space.position(placed.points[t[m]]);
                seen = seen && mesher.ahead(p[m]) > look.cam.nearZ;
            }
            if (seen)
                for (int m = 0; m < 3; m++)
                    mesher.put(mesher.raised(p[m], units), colour);
        }
        for (const std::vector<SpacePoint> &loop : placed.loops)
            mesher.band(loop, true, r, units, colour);
        for (const std::vector<SpacePoint> &loop : placed.corners)
            for (const SpacePoint &c : loop)
                if (mesher.ahead(space.position(c)) > look.cam.nearZ)
                    mesher.fan(c, r, look.dotCorners, units, colour);
    };
    for (const Placed &placed : shapes)
    {
        const ParticleWorld::Shape &s = world.shapes()[placed.shape];
        const Rgba node = colourOf(look.nodeColour, s.body);
        if (node.a == 0)
            continue;
        const float r = s.radius, distance = mesher.ahead(space.position(s.at));
        const Rgba rim = colourOf(look.outlineColour, s.body);
        if (rim.a != 0)
            drawShape(placed, (look.bodyLift - look.layerStep) * r,
                      std::max(look.outlineShare * r, look.outlinePixels * pixel * distance), {rim.r, rim.g, rim.b, 255});
        drawShape(placed, look.bodyLift * r, 0.0f, scaled(node, look.haloShade));
        const Rgba line = colourOf(look.lineColour, s.body);
        if (line.a != 0)
            for (const std::vector<SpacePoint> &loop : placed.loops)
                mesher.band(loop, true, 0.5f * std::max(look.joinShare * r, look.linePixels * pixel * distance),
                            (look.bodyLift + look.layerStep) * r, {line.r, line.g, line.b, 255});
    }
    // The shapes drawn solid: as shape samples, lit as the surface under
    // their middle, after the skins.
    auto solidShapes = [&]() {
        for (const Placed &placed : shapes)
        {
            const ParticleWorld::Shape &s = world.shapes()[placed.shape];
            const Rgba node = colourOf(look.nodeColour, s.body);
            if (node.a != 0)
                continue;
            const glm::vec3 middle = space.position(s.at);
            const glm::vec3 normal = mesher.normalAt(s.at, middle);
            const float light = look.ambient + (1.0f - look.ambient) *
                                                   std::fabs(glm::dot(normal, normalizedOrZero(look.cam.eye - middle)));
            drawShape(placed, look.solidLift, 0.0f,
                      {node.r, node.g, static_cast<uint8_t>(std::clamp(light, 0.0f, 1.0f) * 255.0f + 0.5f), 128});
        }
    };

    // The skins and the discs of the bodies drawn solid, as shape samples
    // (BodyLook::skins), then the shapes drawn solid, last.
    if (!look.skins)
    {
        solidShapes();
        return;
    }
    const SkinSheet &sheet = *look.skins;
    std::vector<char> whole(sheet.triangles.size());
    std::vector<uint8_t> touches(points.size(), 0); // 1: a whole triangle, 2: a torn one
    for (size_t k = 0; k < sheet.triangles.size(); k++)
    {
        const SkinSheet::Triangle &t = sheet.triangles[k];
        const ParticleWorld::Particle &a = points[t.particle[0]], &b = points[t.particle[1]], &c = points[t.particle[2]];
        const glm::vec3 pa = at[t.particle[0]], pb = at[t.particle[1]], pc = at[t.particle[2]];
        whole[k] = !a.gone && a.body == b.body && a.body == c.body &&
                   glm::length(pb - pa) <= SkinSheet::TEAR * t.rest[0] &&
                   glm::length(pc - pb) <= SkinSheet::TEAR * t.rest[1] &&
                   glm::length(pa - pc) <= SkinSheet::TEAR * t.rest[2];
        for (int i : t.particle)
            touches[i] |= whole[k] ? 1 : 2;
    }
    auto sampleAt = [&](uint32_t shape, SpacePoint where, glm::vec3 p) {
        const glm::vec3 normal = mesher.normalAt(where, space.position(where));
        const float light = look.ambient + (1.0f - look.ambient) *
                                               std::fabs(glm::dot(normal, normalizedOrZero(look.cam.eye - p)));
        return Rgba{static_cast<uint8_t>(shape & 255), static_cast<uint8_t>((shape >> 8) & 255),
                    static_cast<uint8_t>(std::clamp(light, 0.0f, 1.0f) * 255.0f + 0.5f), 128};
    };
    // A chain's corner (SkinSheet::chains): on the curve through its
    // chain's particles, laid in the plane of its segment's first
    // particle's chart (Skin's posePoint, the others' 3D offsets laid in).
    auto word = [&](int32_t at) { return sheet.chains[at]; };
    auto real = [&](int32_t at) {
        float f;
        std::memcpy(&f, &sheet.chains[at], 4);
        return f;
    };
    auto chainPoint = [&](int32_t corner) {
        const int32_t chain = word(corner), k = word(corner + 1);
        const float u = real(corner + 2), lx = real(corner + 3), ly = real(corner + 4);
        const int32_t list = word(chain), n = word(chain + 1), parent = word(chain + 2);
        float hand = real(chain + 3);
        auto id = [&](int j) { return word(list + j); };
        const SpacePoint origin = points[id(k)].at;
        const glm::vec3 o = at[id(k)];
        const glm::vec3 ax = space.position({origin.cell, origin.p + Vec2{1.0f, 0.0f}}) - o;
        const glm::vec3 ay = space.position({origin.cell, origin.p + Vec2{0.0f, 1.0f}}) - o;
        auto local = [&](glm::vec3 q) { return Vec2{glm::dot(q - o, ax), glm::dot(q - o, ay)}; };
        auto dir = [&](int j) { return (local(at[id(j + 1)]) - local(at[id(j)])).normalized(); };
        const Vec2 here = dir(k);
        const Vec2 b = k + 1 == n - 1 ? here * real(chain + 10) : local(at[id(k + 1)]);
        Vec2 ta = here;
        if (k > 0)
        {
            const Vec2 mid = dir(k - 1) + here;
            ta = mid.lengthSq() > 1e-8f ? mid.normalized() : here;
        }
        else if (parent >= 0)
        {
            const SkinSheet::Triangle &t = sheet.triangles[parent];
            const Vec2 qa = local(at[t.particle[0]]);
            const Vec2 cb = local(at[t.particle[1]]) - qa, cc = local(at[t.particle[2]]) - qa;
            const Vec2 rb = {real(chain + 6), real(chain + 7)}, rc = {real(chain + 8), real(chain + 9)};
            const Vec2 rest = {real(chain + 4), real(chain + 5)};
            const float det = rb.x * rc.y - rb.y * rc.x;
            if (std::fabs(det) > 1e-12f)
            {
                const float x = (rest.x * rc.y - rest.y * rc.x) / det, y = (rb.x * rest.y - rb.y * rest.x) / det;
                const Vec2 now = cb * x + cc * y;
                if (now.lengthSq() > 1e-12f)
                    ta = now.normalized();
                hand = (cb.x * cc.y - cb.y * cc.x) * det < 0.0f ? -1.0f : 1.0f;
            }
        }
        Vec2 tb = here;
        if (k + 1 < n - 1)
        {
            const Vec2 mid = here + dir(k + 1);
            tb = mid.lengthSq() > 1e-8f ? mid.normalized() : dir(k + 1);
        }
        Vec2 d1;
        float curvature;
        const Vec2 on = skinCurve({0.0f, 0.0f}, b, ta, tb, u, d1, curvature);
        const Vec2 along = d1.normalized(), left = Vec2{-along.y, along.x} * hand;
        float across = ly;
        const float inward = across * curvature * hand;
        if (inward > Skin::FOLD_START)
            across *= (Skin::FOLD_START + Skin::FOLD_EASE * std::tanh((inward - Skin::FOLD_START) / Skin::FOLD_EASE)) /
                      inward;
        const Vec2 v = on + along * lx + left * across;
        return o + ax * v.x + ay * v.y;
    };
    for (size_t k = 0; k < sheet.shapes.size(); k++)
    {
        const SkinSheet::Corner *corner = &sheet.corners[3 * k];
        bool drawn = true;
        glm::vec3 p[3];
        int body = -1;
        for (int m = 0; m < 3 && drawn; m++)
        {
            const SkinSheet::Corner &c = corner[m];
            const glm::vec3 pa = at[c.particle[0]];
            const bool chained = c.triangle < 0;
            p[m] = chained ? chainPoint(-1 - c.triangle)
                           : pa + (at[c.particle[1]] - pa) * c.weight[0] + (at[c.particle[2]] - pa) * c.weight[1];
            const int b = points[c.particle[0]].body;
            drawn = (chained ? !points[c.particle[0]].gone : whole[c.triangle]) && (m == 0 || b == body) &&
                    mesher.ahead(p[m]) > look.cam.nearZ;
            body = b;
        }
        if (!drawn)
        {
            for (int m = 0; m < 3; m++)
                mesher.put(glm::vec3(0.0f), {0, 0, 0, 0});
            continue;
        }
        // Lit as the surface under its first corner, raised as a halo.
        const ParticleWorld::Particle &anchor = points[corner[0].particle[0]];
        // (Its shape's number and its layer: a hair nearer for each.)
        const uint32_t word = static_cast<uint32_t>(sheet.shapes[k]);
        const Rgba sample = sampleAt(word & 0xffff, anchor.at, p[0]);
        const float lift = look.solidLift * (1.0f + BodyLook::LAYER_LIFT * static_cast<float>(word >> 16));
        for (int m = 0; m < 3; m++)
            mesher.put(mesher.raised(p[m], lift), sample);
    }
    // A disc (its halo's size) for each particle of a body drawn solid that
    // touches a torn triangle or no whole one.
    for (size_t i = 0; i < points.size(); i++)
    {
        const Rgba node = colourOf(look.nodeColour, points[i].body);
        const float distance = mesher.ahead(at[i]);
        if (points[i].gone || node.a != 0 || (touches[i] & 1 && !(touches[i] & 2)) || distance <= look.cam.nearZ)
        {
            for (int v = 0; v < 3 * look.dotCorners; v++)
                mesher.put(glm::vec3(0.0f), {0, 0, 0, 0});
            continue;
        }
        const uint32_t shape = node.r | static_cast<uint32_t>(node.g) << 8;
        mesher.fan(points[i].at, std::max(look.discShare * points[i].radius, 0.5f * look.dotPixels * pixel * distance),
                   look.dotCorners, look.solidLift, sampleAt(shape, points[i].at, at[i]));
    }
    solidShapes();
}

} // namespace mobius
