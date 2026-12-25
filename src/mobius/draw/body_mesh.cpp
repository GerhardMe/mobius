#include "mobius/draw/body_mesh.hpp"
#include "mobius/shapes/triangulate.hpp"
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
    // surface, a fan of triangles from its middle; each corner's colour
    // colourAt(its place, its point), or one colour.
    template <typename F>
    void fanBy(SpacePoint at, float r, int corners, float units, F colourAt)
    {
        const glm::vec3 centre = space.position(at);
        const glm::vec3 middle = raised(centre, units);
        const Rgba middleColour = colourAt(at, centre);
        auto rim = [&](int k, Rgba &c) {
            const float angle = static_cast<float>(k) * 6.28318530718f / static_cast<float>(corners);
            const SpacePoint q = space.move(at, Vec2{std::cos(angle), std::sin(angle)} * r);
            const glm::vec3 p = space.position(q);
            c = colourAt(q, p);
            return raised(p, units);
        };
        Rgba firstColour, lastColour;
        const glm::vec3 first = rim(0, firstColour);
        glm::vec3 last = first;
        lastColour = firstColour;
        for (int k = 1; k <= corners; k++)
        {
            Rgba nextColour = firstColour;
            const glm::vec3 next = k == corners ? first : rim(k, nextColour);
            put(middle, middleColour);
            put(last, lastColour);
            put(next, nextColour);
            last = next;
            lastColour = nextColour;
        }
    }
    void fan(SpacePoint at, float r, int corners, float units, Rgba colour)
    {
        fanBy(at, r, corners, units, [&](SpacePoint, glm::vec3) { return colour; });
    }
    // The surface's normal at a point (its chart's x crossed with y), on the
    // side of `like` (a path's normal so far: across a one-sided surface's
    // seam the next chart's faces the other way, and a band's sides would
    // swap there, twisted into a bow tie).
    glm::vec3 normalAt(SpacePoint at, glm::vec3 p, glm::vec3 like) const
    {
        const glm::vec3 n = normalAt(at, p);
        return glm::dot(n, like) < 0.0f ? n * -1.0f : n;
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
        glm::vec3 up(0.0f);
        for (size_t m = 0; m < n; m++)
            p[m] = space.position(path[m]);
        for (size_t m = 0; m < n; m++)
        {
            const size_t before = closed ? (m + n - 1) % n : (m > 0 ? m - 1 : 0);
            const size_t after = closed ? (m + 1) % n : std::min(m + 1, n - 1);
            up = m == 0 ? normalAt(path[m], p[m]) : normalAt(path[m], p[m], up);
            const glm::vec3 across = normalizedOrZero(glm::cross(up, p[after] - p[before]));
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
    // A band from a to b in the surface, ra wide either side at a and rb at
    // b, in two pieces (its middle walked out halfway along the way
    // between), raised.
    template <typename F>
    void taper(SpacePoint a, SpacePoint b, float ra, float rb, float units, F colourAt)
    {
        const SpacePoint along[3] = {a, space.move(a, space.between(a, b) * 0.5f), b};
        const float half[3] = {ra, 0.5f * (ra + rb), rb};
        glm::vec3 p[3];
        for (int m = 0; m < 3; m++)
            p[m] = space.position(along[m]);
        if (ahead(p[0]) <= look.cam.nearZ || ahead(p[2]) <= look.cam.nearZ)
            return;
        glm::vec3 left[3], right[3], up(0.0f);
        Rgba c[3];
        for (int m = 0; m < 3; m++)
        {
            up = m == 0 ? normalAt(along[m], p[m]) : normalAt(along[m], p[m], up);
            const glm::vec3 across = normalizedOrZero(glm::cross(up, p[std::min(m + 1, 2)] - p[std::max(m - 1, 0)]));
            left[m] = raised(p[m] + across * half[m], units);
            right[m] = raised(p[m] - across * half[m], units);
            c[m] = colourAt(along[m], p[m]);
        }
        for (int m = 0; m < 2; m++)
        {
            put(left[m], c[m]);
            put(right[m], c[m]);
            put(right[m + 1], c[m + 1]);
            put(left[m], c[m]);
            put(right[m + 1], c[m + 1]);
            put(left[m + 1], c[m + 1]);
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
        glm::vec3 left[3], right[3], up(0.0f);
        for (int m = 0; m < 3; m++)
        {
            const glm::vec3 way = p[std::min(m + 1, 2)] - p[std::max(m - 1, 0)];
            up = m == 0 ? normalAt(along[m], p[m]) : normalAt(along[m], p[m], up);
            const glm::vec3 across = normalizedOrZero(glm::cross(up, way));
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

    // The shapes (ParticleWorld::Shape) where their pose puts them, as
    // their network (their body's node colour not of alpha 0): their
    // drawing, each piece filled see-through (its colour, pieceColours, in
    // the halos' shade, DEBUG_FILL opaque: what lies under it shows, a head
    // under its eyes) and outlined in its colour (the selected: in their
    // outline colour, wider), every point walked from the middle as the
    // shape places its corners.
    for (size_t k = 0; k < world.shapes().size(); k++)
    {
        const ParticleWorld::Shape &s = world.shapes()[k];
        const Rgba node = colourOf(look.nodeColour, s.body);
        const float distance = mesher.ahead(space.position(s.at));
        if (s.gone || distance <= look.cam.nearZ || node.a == 0)
            continue;
        const std::vector<Rgba> *colours =
            s.body >= 0 && s.body < static_cast<int>(look.pieceColours.size()) ? &look.pieceColours[s.body] : nullptr;
        const Rgba rim = colourOf(look.outlineColour, s.body);
        for (size_t piece = 0; piece < s.drawing.size(); piece++)
        {
            const ParticleWorld::Shape::Piece &drawn = s.drawing[piece];
            const Rgba c = colours && piece < colours->size() ? (*colours)[piece] : node;
            const float units = look.bodyLift * s.radius * (1.0f + BodyLook::LAYER_LIFT * static_cast<float>(piece));
            std::vector<SpacePoint> at(drawn.points.size());
            std::vector<glm::vec3> placed(drawn.points.size());
            std::vector<char> seen(drawn.points.size());
            for (size_t m = 0; m < drawn.points.size(); m++)
            {
                at[m] = world.placeShapePoint(s, drawn.points[m]).at;
                placed[m] = space.position(at[m]);
                seen[m] = mesher.ahead(placed[m]) > look.cam.nearZ;
                placed[m] = mesher.raised(placed[m], units);
            }
            Rgba fill = scaled(c, look.haloShade);
            fill.a = static_cast<uint8_t>(BodyLook::DEBUG_FILL * 255.0f + 0.5f);
            for (const std::array<int, 3> &t : drawn.triangles)
                if (seen[t[0]] && seen[t[1]] && seen[t[2]])
                    for (int m = 0; m < 3; m++)
                        mesher.put(placed[t[m]], fill);
            const float half = 0.5f * look.linePixels * pixel * distance * (rim.a != 0 ? 2.0f : 1.0f);
            for (const std::vector<int> &loop : drawn.loops)
            {
                std::vector<SpacePoint> path;
                for (int m : loop)
                    path.push_back(at[m]);
                mesher.band(path, true, half, units + look.layerStep * s.radius,
                            rim.a != 0 ? Rgba{rim.r, rim.g, rim.b, 255} : Rgba{c.r, c.g, c.b, 255});
            }
        }
    }

    // The bodies drawn solid (their node colour of alpha 0), as shape
    // samples (see BodyLook), each corner lit as the surface under it (its
    // smooth normal, as the host lights the surface: no facets, nothing
    // jumping as a body crosses between triangles): a
    // body of particles as a disc of each particle's radius and a band along
    // each distance between two of them, as wide as they are at each end
    // (a lattice filled, a limb tapering, a circle a disc, what broke off
    // its own); a shape as its drawing, piece by piece, each a layer nearer
    // than the one before (a head's eyes over it).
    auto sampleAt = [&](uint32_t shape, SpacePoint where, glm::vec3 p) {
        const glm::vec3 normal = space.smoothNormal(where);
        const float light = look.ambient + (1.0f - look.ambient) *
                                               std::fabs(glm::dot(normal, normalizedOrZero(look.cam.eye - p)));
        return Rgba{static_cast<uint8_t>(shape & 255), static_cast<uint8_t>((shape >> 8) & 255),
                    static_cast<uint8_t>(std::clamp(light, 0.0f, 1.0f) * 255.0f + 0.5f), 128};
    };
    auto scaleOf = [&](int body) {
        return body >= 0 && body < static_cast<int>(look.solidScale.size()) ? look.solidScale[body] : 1.0f;
    };
    auto solidNumber = [&](int body, int &shape) {
        const Rgba node = colourOf(look.nodeColour, body);
        shape = node.r | node.g << 8;
        return node.a == 0 && !(body >= 0 && body < static_cast<int>(look.hidden.size()) && look.hidden[body]);
    };
    for (size_t i = 0; i < points.size(); i++)
    {
        int shape;
        if (points[i].gone || !solidNumber(points[i].body, shape) || mesher.ahead(at[i]) <= look.cam.nearZ)
            continue;
        mesher.fanBy(points[i].at, points[i].radius * scaleOf(points[i].body), look.dotCorners, look.solidLift,
                     [&](SpacePoint q, glm::vec3 p) { return sampleAt(shape, q, p); });
    }
    world.forEachDistance([&](int a, int b) {
        int shape;
        if (points[a].gone || points[a].body != points[b].body || !solidNumber(points[a].body, shape))
            return;
        const float scale = scaleOf(points[a].body);
        mesher.taper(points[a].at, points[b].at, points[a].radius * scale, points[b].radius * scale, look.solidLift,
                     [&](SpacePoint q, glm::vec3 p) { return sampleAt(shape, q, p); });
    });
    for (size_t k = 0; k < world.shapes().size(); k++)
    {
        const ParticleWorld::Shape &s = world.shapes()[k];
        int number;
        if (s.gone || !solidNumber(s.body, number) || mesher.ahead(space.position(s.at)) <= look.cam.nearZ)
            continue;
        const std::vector<int> *numbers =
            s.body >= 0 && s.body < static_cast<int>(look.pieceShapes.size()) ? &look.pieceShapes[s.body] : nullptr;
        for (size_t piece = 0; piece < s.drawing.size(); piece++)
        {
            const ParticleWorld::Shape::Piece &drawn = s.drawing[piece];
            const uint32_t shape = numbers && piece < numbers->size() ? static_cast<uint32_t>((*numbers)[piece])
                                                                       : static_cast<uint32_t>(number);
            const float lift = look.solidLift * (1.0f + BodyLook::LAYER_LIFT * static_cast<float>(piece));
            std::vector<glm::vec3> placed(drawn.points.size());
            std::vector<Rgba> lit(drawn.points.size());
            std::vector<char> seen(drawn.points.size());
            for (size_t m = 0; m < drawn.points.size(); m++)
            {
                const SpacePoint q = world.placeShapePoint(s, drawn.points[m]).at;
                placed[m] = space.position(q);
                lit[m] = sampleAt(shape, q, placed[m]);
                seen[m] = mesher.ahead(placed[m]) > look.cam.nearZ;
                placed[m] = mesher.raised(placed[m], lift);
            }
            for (const std::array<int, 3> &t : drawn.triangles)
                if (seen[t[0]] && seen[t[1]] && seen[t[2]])
                    for (int m = 0; m < 3; m++)
                        mesher.put(placed[t[m]], lit[t[m]]);
        }
    }
}

} // namespace mobius
