#include "mobius/scene/scene.hpp"
#include "mobius/core/json.hpp"
#include "mobius/shapes/laid_cache.hpp"
#include "mobius/shapes/triangulate.hpp"
#include "mobius/surface/surface_ray.hpp"
#include <glm/geometric.hpp>
#include <cmath>
#include <filesystem>
#include <cstdio>
#include <limits>
#include <map>
#include <set>

namespace mobius
{
static glm::vec3 vec3(const std::vector<float> &v, glm::vec3 def)
{
    return v.size() >= 3 ? glm::vec3(v[0], v[1], v[2]) : def;
}

// ---------------------------------------------------------------------------
// load — see the header.
// ---------------------------------------------------------------------------
bool Scene::load(const std::string &path, const std::string &surfacesDir)
{
    std::string text;
    if (!json::readFile(path, text))
    {
        fprintf(stderr, "Cannot read the scene %s\n", path.c_str());
        return false;
    }
    return loadText(text, path, surfacesDir);
}

bool Scene::loadText(const std::string &text, const std::string &path, const std::string &surfacesFolder)
{
    surfacesDir = surfacesFolder;
    surfaceFile = json::getString(text, "surface");
    scale = json::getFloat(text, "scale", 1.0f);
    duration = json::getFloat(text, "duration", duration);
    const std::vector<float> map = json::getNumbers(text, "map");
    if (map.size() >= 2)
        mapSize = {map[0], map[1]};
    const std::vector<float> m = json::getNumbers(text, "moments");
    if (!m.empty())
        moments = m;
    std::vector<std::string> bodyTexts; // per body (the laying's hash: frozen shapes')
    for (const std::string &b : json::getObjectArray(text, "bodies"))
    {
        BodySpec spec;
        spec.name = json::getString(b, "name", "body");
        spec.shape = json::getString(b, "shape", "lattice");
        spec.columns = static_cast<int>(json::getFloat(b, "columns", 7.0f));
        spec.rows = static_cast<int>(json::getFloat(b, "rows", 7.0f));
        spec.count = static_cast<int>(json::getFloat(b, "count", 12.0f));
        spec.spacing = json::getFloat(b, "spacing", 4.0f);
        spec.radius = json::getFloat(b, "radius", 8.0f);
        spec.speed = json::getFloat(b, "speed", 0.0f);
        spec.at = vec3(json::getNumbers(b, "at"), spec.at);
        spec.towards = vec3(json::getNumbers(b, "towards"), spec.towards);
        const std::vector<float> place = json::getNumbers(b, "place");
        spec.placed = place.size() >= 2;
        if (spec.placed)
            spec.place = {place[0], place[1]};
        spec.rotation = json::getFloat(b, "rotation", 0.0f);
        spec.file = json::getString(b, "file");
        // ("simple": 1, older files': rigid, unbreakable, fitted.)
        const bool simple = isOutline(spec.shape) && json::getFloat(b, "simple", 0.0f) > 0.5f;
        spec.size = json::getFloat(b, "size", SIMPLE_SIZE);
        spec.height = json::getFloat(b, "height", 0.0f);
        spec.centred = json::getFloat(b, "centred", 0.0f) > 0.5f;
        spec.frozen = json::getFloat(b, "frozen", 0.0f) > 0.5f;
        spec.scale = json::getFloat(b, "scale", 1.0f);
        spec.tolerance = json::getFloat(b, "tolerance", spec.tolerance);
        spec.mass = json::getFloat(b, "mass", 0.0f);
        const std::string stiff = json::getString(b, "material", "rigid");
        if (stiff == "brittle") // rigid and brittle, as before strengths
        {
            stiffness("rigid", spec.material);
            strength("brittle", spec.material);
        }
        else
        {
            stiffness(stiff, spec.material);
            strength(json::getString(b, "strength", "strong"), spec.material);
        }
        structure(json::getString(b, "structure", "triangle"), spec.material);
        spec.material.distanceCompliance = json::getFloat(b, "distanceCompliance", spec.material.distanceCompliance);
        spec.material.angleCompliance = json::getFloat(b, "angleCompliance", spec.material.angleCompliance);
        spec.material.breakStretch = json::getFloat(b, "breakStretch", spec.material.breakStretch);
        spec.material.breakBend =
            json::getFloat(b, "breakBend", spec.material.breakBend * 180.0f / static_cast<float>(M_PI)) *
            static_cast<float>(M_PI) / 180.0f;
        spec.material.breakEnergy = json::getFloat(b, "breakEnergy", spec.material.breakEnergy);
        spec.material.drag = json::getFloat(b, "drag", 0.0f);
        spec.material.mass = json::getFloat(b, "particleMass", 1.0f);
        spec.material.radius = json::getFloat(b, "particleRadius", 0.5f * spec.spacing);
        if (simple)
            spec.material = simpleMaterial();
        bodies.push_back(spec);
        bodyTexts.push_back(b);
    }
    solidsText.clear();
    solids.clear();
    solidNames.clear();
    for (const std::string &o : json::getObjectArray(text, "solids"))
    {
        solidsText += (solidsText.empty() ? "" : ",\n    ") + o;
        const std::string shape = json::getString(o, "shape", "sphere");
        ParticleWorld::Solid solid;
        if (shape == "box" || shape == "diamond")
        {
            solid.form = shape == "box" ? ParticleWorld::Solid::Form::Box : ParticleWorld::Solid::Form::Diamond;
            solid.half = 0.5f * vec3(json::getNumbers(o, "size"), glm::vec3(20.0f));
            solid.radius = json::getFloat(o, "radius", 0.0f);
        }
        else
        {
            if (shape == "capsule")
                solid.half.x = 0.5f * json::getFloat(o, "length", 40.0f);
            else if (shape != "sphere")
            {
                fprintf(stderr, "A solid is a \"sphere\", a \"box\", a \"diamond\" or a \"capsule\", not \"%s\"\n", shape.c_str());
                return false;
            }
            solid.radius = json::getFloat(o, "radius", 10.0f);
        }
        solid.middle = vec3(json::getNumbers(o, "at"), solid.middle);
        const glm::vec3 turn = vec3(json::getNumbers(o, "turn"), glm::vec3(0.0f));
        if (glm::length(turn) > 0.0f)
            solid.turn = glm::angleAxis(glm::length(turn), glm::normalize(turn));
        solid.velocity = vec3(json::getNumbers(o, "velocity"), solid.velocity);
        solid.spin = vec3(json::getNumbers(o, "spin"), solid.spin);
        solid.swing = vec3(json::getNumbers(o, "swing"), solid.swing);
        solid.period = json::getFloat(o, "period", 0.0f);
        solids.push_back(solid);
        solidNames.push_back(json::getString(o, "name", "solid"));
    }
    if (surfaceFile.empty() || !surface.load(surfacesDir + "/" + surfaceFile, scale))
    {
        fprintf(stderr, "Cannot load the surface %s\n", surfaceFile.c_str());
        return false;
    }
    walls.set(std::vector<std::vector<SurfaceWalls::Wall>>(surface.triangles.size()));
    space = std::make_unique<SurfaceParticleSpace>(surface, walls);
    objectsDir = (std::filesystem::path(surfacesDir).parent_path() / "objects").string();
    for (BodySpec &spec : bodies)
    {
        if (!spec.file.empty() && !loadDrawing(spec))
            return false;
        if (!spec.placed)
        {
            spec.start = nearest(spec.at);
            spec.way = chartWay(spec.start.cell, spec.towards);
            const Surface::Chart &chart = surface.charts[spec.start.cell];
            // The chart point back to corner weights (corner 0 at the origin, 1 along +x).
            const float w2 = spec.start.p.y / chart.corner[2].y;
            const float w1 = (spec.start.p.x - chart.corner[2].x * w2) / chart.corner[1].x;
            spec.place3 = {spec.start.cell, 1.0f - w1 - w2, w1, w2};
            continue;
        }
        Surface::Place at;
        if (!placeOf(spec.place, "Body " + spec.name, at))
            return false;
        glm::vec3 x, y;
        surface.frame(at, x, y);
        spec.start = {at.triangle, surface.chartPoint(at)};
        spec.way = chartWay(at.triangle, x * std::cos(spec.rotation) + y * std::sin(spec.rotation));
        spec.place3 = at;
    }
    std::vector<std::string> inputs = {surfacesDir + "/" + surfaceFile};
    objectsText.clear();
    for (const std::string &o : json::getObjectArray(text, "objects"))
    {
        objectsText += (objectsText.empty() ? "" : ",\n    ") + o;
        const std::string file = json::getString(o, "file");
        const std::vector<float> place = json::getNumbers(o, "place");
        Surface::Place at;
        if (file.empty() || place.size() < 2)
        {
            fprintf(stderr, "An object needs a \"file\" and a \"place\"\n");
            return false;
        }
        if (!placeOf({place[0], place[1]}, "Object " + file, at) ||
            !laid.add(objectsDir + "/" + file, file, at, json::getFloat(o, "rotation", 0.0f),
                      json::getFloat(o, "scale", 1.0f)))
            return false;
        inputs.push_back(objectsDir + "/" + file);
    }
    // Frozen shape bodies: laid as the objects are, their drawings. What is
    // laid, as text, for the laid cache's hash.
    std::string layingText = surfaceFile;
    char number[32];
    for (const float v : std::vector<float>{scale, mapSize.x, mapSize.y})
    {
        snprintf(number, sizeof number, " %.9g", static_cast<double>(v));
        layingText += number;
    }
    layingText += "\n" + objectsText;
    laidBodies.clear();
    for (size_t k = 0; k < bodies.size();)
        if (bodies[k].frozen && bodies[k].shapeBody())
        {
            laid.add(bodies[k].drawing(), bodies[k].file.empty() ? bodies[k].shape : bodies[k].file, bodies[k].place3);
            layingText += "\n" + bodyTexts[k];
            bodyTexts.erase(bodyTexts.begin() + static_cast<long>(k));
            if (!bodies[k].file.empty())
                inputs.push_back(objectsDir + "/" + bodies[k].file);
            laidBodies.push_back(bodies[k]);
            bodies.erase(bodies.begin() + static_cast<long>(k));
        }
        else
            k++;
    if (!laid.objects.empty())
        laid.lay(surface, walls, laidCachePath(path), layingHash(layingText, inputs));
    loadedWalls.assign(surface.triangles.size(), {});
    for (size_t t = 0; t + 1 < walls.start.size(); t++)
        loadedWalls[t].assign(walls.walls.begin() + walls.start[t], walls.walls.begin() + walls.start[t + 1]);
    // A saved map's frozen shapes: frozen again, not bodies.
    for (size_t k = 0; k < bodies.size();)
        if (bodies[k].frozen)
        {
            freeze(std::make_shared<const BodySpec>(bodies[k]));
            bodies.erase(bodies.begin() + static_cast<long>(k));
        }
        else
            k++;
    return true;
}

bool Scene::loadNew(const std::string &surfaceFile, const std::string &path, const std::string &surfacesDir)
{
    const float fit = fitScale(surfacesDir + "/" + surfaceFile);
    char text[512];
    snprintf(text, sizeof text, "{ \"surface\": \"%s\", \"scale\": %.9g }", surfaceFile.c_str(), fit);
    return fit > 0.0f && loadText(text, path, surfacesDir);
}

float Scene::fitScale(const std::string &surfacePath)
{
    Surface probe;
    if (!probe.load(surfacePath, 1.0f) || probe.positions.empty())
        return 0.0f;
    glm::vec3 lo = probe.positions[0], hi = lo;
    for (const glm::vec3 &p : probe.positions)
    {
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
    }
    const float across = std::max({hi.x - lo.x, hi.y - lo.y, hi.z - lo.z});
    return across > 0.0f ? MAP_SIZE / across : 0.0f;
}

Surface::Place Scene::placeAt(SpacePoint p) const
{
    const Surface::Chart &chart = surface.charts[p.cell];
    // The chart point back to corner weights (corner 0 at the origin, 1 along +x).
    const float w2 = p.p.y / chart.corner[2].y;
    const float w1 = (p.p.x - chart.corner[2].x * w2) / chart.corner[1].x;
    return {p.cell, 1.0f - w1 - w2, w1, w2};
}

bool Scene::loadDrawing(BodySpec &spec) const
{
    if (!spec.svg.load(objectsDir + "/" + spec.file, spec.rotation, spec.scale))
        return false;
    if (!spec.centred)
        return true;
    // The middle to the origin: the drawing's middle (as drawn), turned and
    // scaled.
    SvgShape plain;
    if (!plain.load(objectsDir + "/" + spec.file, 0.0f, 1.0f))
        return false;
    Vec2 lo = {1e30f, 1e30f}, hi = {-1e30f, -1e30f};
    for (const SvgShape::Outline &o : plain.outlines)
        for (Vec2 q : o.points)
        {
            lo = {std::min(lo.x, q.x), std::min(lo.y, q.y)};
            hi = {std::max(hi.x, q.x), std::max(hi.y, q.y)};
        }
    const Vec2 mid = (lo + hi) * (0.5f * spec.scale);
    const Vec2 shift = {std::cos(spec.rotation) * mid.x - std::sin(spec.rotation) * mid.y,
                        std::sin(spec.rotation) * mid.x + std::cos(spec.rotation) * mid.y};
    for (SvgShape::Outline &o : spec.svg.outlines)
        for (Vec2 &q : o.points)
            q = q - shift;
    return true;
}

namespace
{
// A chart vector in the terms of a frame's axes laid in the chart (and back).
Vec2 toFrame(Vec2 v, Vec2 x, Vec2 y)
{
    const float det = x.x * y.y - x.y * y.x;
    return std::fabs(det) < 1e-12f ? Vec2{0.0f, 0.0f}
                                   : Vec2{(v.x * y.y - v.y * y.x) / det, (x.x * v.y - x.y * v.x) / det};
}
} // namespace

std::vector<Vec2> Scene::restOf(const ParticleWorld &world, const ParticleBody &body, const BodySpec &spec) const
{
    glm::vec3 fx, fy;
    surface.frame(spec.place3, fx, fy);
    const Vec2 x = surface.chartDirection(spec.place3.triangle, fx), y = surface.chartDirection(spec.place3.triangle, fy);
    const SpacePoint start = {spec.place3.triangle, surface.chartPoint(spec.place3)};
    std::vector<Vec2> out;
    if (body.shape >= 0) // a shape keeps its own pose
        return out;
    for (int i : body.particles)
        out.push_back(toFrame(space->between(start, world.particles()[i].at), x, y));
    return out;
}

bool Scene::placedSpec(const ParticleWorld &world, const ParticleBody &body, const BodySpec &spec,
                       const std::vector<Vec2> &rest, BodySpec &out) const
{
    if (body.shape >= 0)
    {
        // A shape: its drawing's start walked from its middle, its turn
        // its axis's in the surface's frame there.
        const ParticleWorld::Shape &shape = world.shapes()[body.shape];
        const SpacePoint start = world.placeShapePoint(shape, shape.origin).at;
        const Surface::Place place = placeAt(shape.at);
        glm::vec3 fx, fy;
        surface.frame(place, fx, fy);
        const Vec2 x = surface.chartDirection(shape.at.cell, fx), y = surface.chartDirection(shape.at.cell, fy);
        out = spec;
        out.speed = 0.0f;
        out.rotation = std::atan2(shape.axis.dot(y), shape.axis.dot(x));
        out.place3 = placeAt(start);
        out.start = start;
        glm::vec3 sx, sy;
        surface.frame(out.place3, sx, sy);
        out.way = chartWay(start.cell, sx * std::cos(out.rotation) + sy * std::sin(out.rotation));
        out.placed = true;
        return out.file.empty() || loadDrawing(out);
    }
    if (body.particles.empty() || rest.size() != body.particles.size())
        return false;
    glm::vec3 middle(0.0f);
    for (int i : body.particles)
        middle += space->position(world.particles()[i].at);
    middle /= static_cast<float>(body.particles.size());
    const SpacePoint at = nearest(middle);
    const Surface::Place place = placeAt(at);
    glm::vec3 fx, fy;
    surface.frame(place, fx, fy);
    const Vec2 x = surface.chartDirection(at.cell, fx), y = surface.chartDirection(at.cell, fy);
    std::vector<Vec2> now;
    Vec2 restMiddle = {0.0f, 0.0f}, nowMiddle = {0.0f, 0.0f};
    for (size_t k = 0; k < body.particles.size(); k++)
    {
        now.push_back(toFrame(space->between(at, world.particles()[body.particles[k]].at), x, y));
        restMiddle = restMiddle + rest[k];
        nowMiddle = nowMiddle + now[k];
    }
    restMiddle = restMiddle * (1.0f / rest.size());
    nowMiddle = nowMiddle * (1.0f / rest.size());
    float across = 0.0f, along = 0.0f;
    for (size_t k = 0; k < rest.size(); k++)
    {
        const Vec2 r = rest[k] - restMiddle, n = now[k] - nowMiddle;
        across += r.x * n.y - r.y * n.x;
        along += r.dot(n);
    }
    const float turn = std::atan2(across, along), c = std::cos(turn), s = std::sin(turn);
    const Vec2 startOffset = nowMiddle - Vec2{c * restMiddle.x - s * restMiddle.y, s * restMiddle.x + c * restMiddle.y};
    const SpacePoint start = space->move(at, x * startOffset.x + y * startOffset.y);
    out = spec;
    out.speed = 0.0f;
    out.rotation = spec.rotation + turn;
    out.place3 = placeAt(start);
    out.start = start;
    glm::vec3 sx, sy;
    surface.frame(out.place3, sx, sy);
    out.way = chartWay(start.cell, sx * std::cos(out.rotation) + sy * std::sin(out.rotation));
    out.placed = true;
    return out.file.empty() || loadDrawing(out);
}

void Scene::freeze(std::shared_ptr<const BodySpec> spec)
{
    ParticleWorld scratch(*space);
    const ParticleBody body = add(scratch, *spec);
    freeze(scratch, body, std::move(spec));
}

// ---------------------------------------------------------------------------
// save — see the header. Bodies as "at" (their start's 3D point) and
// "towards" (the way they are laid along there), with their turn and every
// number of their material spelt out, so the file needs no names.
// ---------------------------------------------------------------------------
std::string Scene::save(const ParticleWorld &world, const Made &made, int &broken) const
{
    broken = 0;
    std::string out = "{\n";
    char line[512];
    auto add = [&](const char *format, auto... values) {
        snprintf(line, sizeof line, format, values...);
        out += line;
    };
    add("  \"surface\": \"%s\",\n  \"scale\": %.9g,\n", surfaceFile.c_str(), scale);
    if (mapSize.x > 0.0f)
        add("  \"map\": [%.9g, %.9g],\n", mapSize.x, mapSize.y);
    add("  \"duration\": %.9g,\n  \"moments\": [", duration);
    for (size_t k = 0; k < moments.size(); k++)
        add("%s%.9g", k ? ", " : "", moments[k]);
    out += "],\n";
    if (!objectsText.empty())
        out += "  \"objects\": [\n    " + objectsText + "\n  ],\n";
    if (!solidsText.empty())
        out += "  \"solids\": [\n    " + solidsText + "\n  ],\n";
    out += "  \"bodies\": [";
    bool first = true;
    auto body = [&](const BodySpec &spec, bool frozenShape) {
        const ParticleMaterial &m = spec.material;
        const glm::vec3 at = space->position(spec.start), towards = surface.chartDirection3D(spec.start.cell, spec.way);
        out += first ? "\n" : ",\n";
        first = false;
        add("    { \"name\": \"%s\", ", spec.name.c_str());
        if (!spec.file.empty())
            add("\"file\": \"%s\", \"scale\": %.9g, \"centred\": %d, ", spec.file.c_str(), spec.scale,
                spec.centred ? 1 : 0);
        else
            add("\"shape\": \"%s\", \"columns\": %d, \"rows\": %d, \"count\": %d, \"radius\": %.9g, "
                "\"size\": %.9g, ",
                spec.shape.c_str(), spec.columns, spec.rows, spec.count, spec.radius, spec.size);
        if (spec.height > 0.0f)
            add("\"height\": %.9g, ", spec.height);
        if (frozenShape)
            out += "\"frozen\": 1, ";
        add("\"spacing\": %.9g,\n      \"at\": [%.9g, %.9g, %.9g], \"towards\": [%.9g, %.9g, %.9g], "
            "\"rotation\": %.9g,\n",
            spec.spacing, at.x, at.y, at.z, towards.x, towards.y, towards.z, spec.rotation);
        if (spec.shapeBody())
            add("\"tolerance\": %.9g, \"mass\": %.9g, ", spec.tolerance, spec.mass);
        const char *structures[] = {"triangle", "square", "irregular", "fitted", "shape"};
        add("      \"distanceCompliance\": %.9g, \"angleCompliance\": %.9g, \"breakStretch\": %.9g, "
            "\"breakBend\": %.9g, \"breakEnergy\": %.9g, \"structure\": \"%s\", \"particleMass\": %.9g, "
            "\"particleRadius\": %.9g, \"drag\": %.9g }",
            m.distanceCompliance, m.angleCompliance, m.breakStretch, m.breakBend * 180.0f / static_cast<float>(M_PI),
            m.breakEnergy, structures[static_cast<int>(m.structure)], m.mass, m.radius, m.drag);
    };
    for (const Frozen &f : frozen)
        body(*f.spec, true);
    for (const BodySpec &spec : laidBodies)
        body(spec, true);
    for (size_t k = 0; k < made.bodies.size(); k++)
    {
        const ParticleBody &b = made.bodies[k];
        bool whole = !b.particles.empty(), gone = true;
        for (int i : b.particles)
        {
            whole = whole && world.particles()[i].body == b.body && !world.particles()[i].gone;
            gone = gone && world.particles()[i].gone;
        }
        if (gone)
            continue; // deleted (or frozen)
        BodySpec placed;
        if (!whole || !placedSpec(world, b, *made.specs[k], made.rest[k], placed))
        {
            broken++;
            continue;
        }
        body(placed, false);
    }
    out += "\n  ]\n}\n";
    return out;
}

bool Scene::placeOf(Vec2 point, const std::string &what, Surface::Place &out) const
{
    const Vec2 uv = mapSize.x > 0.0f && mapSize.y > 0.0f ? Vec2{point.x / mapSize.x, 1.0f - point.y / mapSize.y}
                                                         : Vec2{-1.0f, -1.0f};
    if (surface.locate(uv, out))
        return true;
    fprintf(stderr, "%s at (%.1f, %.1f) is not on the surface (%s)\n", what.c_str(), point.x, point.y,
            mapSize.x > 0.0f ? "its UV lies outside the mesh's UV islands" : "the scene has no map size");
    return false;
}

// ---------------------------------------------------------------------------
// nearest — see the header: each triangle's nearest point to at (the
// point laid onto its plane, then onto the triangle if outside: its
// nearest side's nearest point), the nearest of all.
// ---------------------------------------------------------------------------
SpacePoint Scene::nearest(glm::vec3 at) const
{
    float best = std::numeric_limits<float>::max();
    SpacePoint out{0, {0.0f, 0.0f}};
    for (size_t t = 0; t < surface.triangles.size(); t++)
    {
        const std::array<int, 3> &v = surface.triangles[t];
        const glm::vec3 a = surface.positions[v[0]], b = surface.positions[v[1]], c = surface.positions[v[2]];
        // Weights of the nearest point (Ericson, Real-Time Collision Detection 5.1.5).
        const glm::vec3 ab = b - a, ac = c - a, ap = at - a;
        float w1, w2;
        const float d1 = glm::dot(ab, ap), d2 = glm::dot(ac, ap);
        const glm::vec3 bp = at - b, cp = at - c;
        const float d3 = glm::dot(ab, bp), d4 = glm::dot(ac, bp), d5 = glm::dot(ab, cp), d6 = glm::dot(ac, cp);
        const float vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
        if (d1 <= 0 && d2 <= 0) { w1 = 0; w2 = 0; }
        else if (d3 >= 0 && d4 <= d3) { w1 = 1; w2 = 0; }
        else if (d6 >= 0 && d5 <= d6) { w1 = 0; w2 = 1; }
        else if (vc <= 0 && d1 >= 0 && d3 <= 0) { w1 = d1 / (d1 - d3); w2 = 0; }
        else if (vb <= 0 && d2 >= 0 && d6 <= 0) { w1 = 0; w2 = d2 / (d2 - d6); }
        else if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        {
            w2 = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            w1 = 1.0f - w2;
        }
        else
        {
            const float denom = 1.0f / (va + vb + vc);
            w1 = vb * denom;
            w2 = vc * denom;
        }
        const glm::vec3 p = a + ab * w1 + ac * w2;
        const float d = glm::length(p - at);
        if (d < best)
        {
            best = d;
            const Surface::Chart &chart = surface.charts[t];
            out = {static_cast<int>(t), chart.corner[1] * w1 + chart.corner[2] * w2};
        }
    }
    return out;
}

Vec2 Scene::chartWay(int triangle, glm::vec3 way) const { return surface.chartDirection(triangle, way).normalized(); }

// ---------------------------------------------------------------------------
// add — see the header.
// ---------------------------------------------------------------------------
ParticleBody Scene::add(ParticleWorld &world, const BodySpec &spec, std::shared_ptr<const JointedBody> *jointed) const
{
    const SpacePoint at = spec.start;
    const Vec2 along = spec.way;
    ParticleBody body;
    if (!spec.file.empty() || spec.outlined())
    {
        // The drawing (or simple shape) filled in its own terms (its turn
        // undone, so its lattice turns with it), then turned into the chart
        // there through the surface's frame (the map's way round, mirrored
        // where the frame is) and its turn.
        const int tri = spec.place3.triangle;
        glm::vec3 x, y;
        surface.frame(spec.place3, x, y);
        const float c = std::cos(spec.rotation), s = std::sin(spec.rotation);
        const Vec2 alongX = surface.chartDirection(tri, x * c + y * s), alongY = surface.chartDirection(tri, y * c - x * s);
        auto unturned = [&](Vec2 p) { return Vec2{c * p.x + s * p.y, c * p.y - s * p.x}; };
        if (!spec.outlined() && spec.svg.jointed())
        {
            SvgShape drawing = spec.svg;
            for (SvgShape::Outline &o : drawing.outlines)
                for (Vec2 &p : o.points)
                    p = unturned(p);
            for (SvgShape::Part &part : drawing.parts)
                for (Vec2 &p : part.spine)
                    p = unturned(p);
            for (SvgShape::Anchor &a : drawing.anchors)
                a.at = unturned(a.at);
            auto made = std::make_shared<JointedBody>(addJointedBody(
                world, {tri, surface.chartPoint(spec.place3)}, drawing, spec.spacing, spec.material, alongX, alongY));
            body = made->rigid;
            ParticleBody limbs; // set moving, all of it
            for (const JointedBody::Limb &limb : made->limbs)
                limbs.particles.insert(limbs.particles.end(), limb.particles.begin(), limb.particles.end());
            setParticleBodyVelocity(world, limbs, at, along * spec.speed);
            if (body.shape >= 0)
                setShapeVelocity(world, body.shape, {tri, surface.chartPoint(spec.place3)}, along * spec.speed, alongX,
                                 alongY);
            if (jointed)
                *jointed = made;
            world.setBreaking(body.body, spec.material.breakStretch, spec.material.breakBend, spec.material.breakEnergy);
            return body;
        }
        std::vector<std::vector<Vec2>> loops = spec.outlined() ? spec.outlines() : spec.svg.loops();
        std::vector<int> loopPiece; // a drawing's: each loop's element (its shape's drawing)
        if (!spec.outlined())
            for (const SvgShape::Outline &o : spec.svg.outlines)
                if (o.closed)
                    loopPiece.push_back(o.element);
        for (std::vector<Vec2> &loop : loops)
            for (Vec2 &p : loop)
                p = unturned(p);
        if (spec.shapeBody())
        {
            // A shape body (see the header): never breaking.
            const SpacePoint from = {tri, surface.chartPoint(spec.place3)};
            const float mass =
                spec.mass > 0.0f ? spec.mass : shapeMass(shapeArea(loops).area, spec.spacing, spec.material.mass);
            if (spec.outlined() && spec.shape == "circle" && spec.height <= 0.0f)
            {
                body = addParticleCircle(world, from, 0.5f * spec.size, mass, spec.material);
                setParticleBodyVelocity(world, body, at, along * spec.speed);
                return body;
            }
            body = addShapeBody(world, from, loops, spec.tolerance, mass, spec.material, alongX, alongY, loopPiece);
            if (body.shape >= 0)
                setShapeVelocity(world, body.shape, from, along * spec.speed, alongX, alongY);
            return body;
        }
        body = addParticleFill(world, {tri, surface.chartPoint(spec.place3)}, loops, spec.spacing, spec.material,
                               alongX, alongY);
    }
    else if (spec.shape == "ball")
        body = addParticleBall(world, at, spec.radius, 8, spec.material);
    else if (spec.shape == "chain")
        body = addParticleChain(world, at, along, spec.count, spec.spacing, spec.material);
    else
        body = addParticleLattice(world, at, along, spec.columns, spec.rows, spec.spacing, spec.material);
    setParticleBodyVelocity(world, body, at, along * spec.speed);
    world.setBreaking(body.body, spec.material.breakStretch, spec.material.breakBend, spec.material.breakEnergy);
    return body;
}

Scene::Made Scene::populate(ParticleWorld &world) const
{
    Made out;
    for (const BodySpec &spec : bodies)
        addTo(world, std::make_shared<const BodySpec>(spec), out);
    world.solids = solids;
    return out;
}

void Scene::addTo(ParticleWorld &world, std::shared_ptr<const BodySpec> spec, Made &made) const
{
    std::shared_ptr<const JointedBody> jointed;
    made.bodies.push_back(add(world, *spec, &jointed));
    made.rest.push_back(restOf(world, made.bodies.back(), *spec));
    made.specs.push_back(std::move(spec));
    made.jointed.push_back(std::move(jointed));
}

// The parts of a material by name (see the header).
bool Scene::stiffness(const std::string &name, ParticleMaterial &out)
{
    if (name == "rigid")
        out.distanceCompliance = out.angleCompliance = 0.0f;
    else if (name == "soft") // between rigid (the surface's floor, 2e-5) and softer
    {
        out.distanceCompliance = 6e-5f;
        out.angleCompliance = 6e-3f;
    }
    else if (name == "softer")
    {
        out.distanceCompliance = 2e-4f;
        out.angleCompliance = 2e-2f;
    }
    else
        return false;
    return true;
}

bool Scene::strength(const std::string &name, ParticleMaterial &out)
{
    if (name == "brittle")
        out.breakStretch = BRITTLE_STRETCH, out.breakBend = BRITTLE_BEND, out.breakEnergy = BRITTLE_ENERGY;
    else if (name == "strong")
        out.breakStretch = STRONG_STRETCH, out.breakBend = STRONG_BEND, out.breakEnergy = STRONG_ENERGY;
    else if (name == "tough")
        out.breakStretch = TOUGH_STRETCH, out.breakBend = TOUGH_BEND, out.breakEnergy = TOUGH_ENERGY;
    else if (name == "unbreakable")
        out.breakStretch = out.breakBend = out.breakEnergy = 0.0f;
    else
        return false;
    return true;
}

bool Scene::structure(const std::string &name, ParticleMaterial &out)
{
    if (name == "fitted")
        out.structure = Structure::Fitted;
    else if (name == "triangle")
        out.structure = Structure::Triangle;
    else if (name == "square")
        out.structure = Structure::Square;
    else if (name == "irregular")
        out.structure = Structure::Irregular;
    else if (name == "shape")
        out.structure = Structure::Shape;
    else
        return false;
    return true;
}

// ---------------------------------------------------------------------------
// freeze — the body's triangles' edges that only one of them has, chained
// into loops (its outline, as its particles lie now; a shape's: its
// corners), laid as walls (freezeOutline).
// ---------------------------------------------------------------------------
void Scene::freeze(const ParticleWorld &world, const ParticleBody &body, std::shared_ptr<const BodySpec> spec)
{
    const std::vector<ParticleWorld::Particle> &points = world.particles();
    Frozen f;
    f.spec = std::move(spec);
    if (body.shape >= 0)
    {
        // A shape: as drawn (its drawing's pieces: a shrine's every part,
        // at its true size), its walls along each piece's outline; one
        // without a drawing, its outline where its corners lie (set in by
        // its radius: the shape as it meets things). Each point placed as
        // the shape places its corners.
        const ParticleWorld::Shape &shape = world.shapes()[body.shape];
        if (!shape.drawing.empty())
        {
            for (const ParticleWorld::Shape::Piece &piece : shape.drawing)
            {
                std::vector<SpacePoint> placed;
                for (const Vec2 p : piece.points)
                    placed.push_back(world.placeShapePoint(shape, p).at);
                for (const std::array<int, 3> &t : piece.triangles)
                {
                    f.triangles.push_back({placed[t[0]], placed[t[1]], placed[t[2]]});
                    f.elements.push_back(piece.piece);
                }
                for (const std::vector<int> &loop : piece.loops)
                {
                    f.outline.emplace_back();
                    for (int k : loop)
                        f.outline.back().push_back(placed[k]);
                }
            }
            freezeOutline(std::move(f));
            return;
        }
        f.outline = world.shapeCorners(body.shape);
        const Triangulation cut = triangulate(shape.loops);
        std::vector<SpacePoint> placed;
        for (const Vec2 p : cut.points)
            placed.push_back(world.placeShapePoint(shape, p).at);
        for (const std::array<int, 3> &t : cut.triangles)
            f.triangles.push_back({placed[t[0]], placed[t[1]], placed[t[2]]});
        freezeOutline(std::move(f));
        return;
    }
    std::map<std::pair<int, int>, int> edgeCount;
    for (const std::array<int, 3> &t : body.triangles)
    {
        f.triangles.push_back({points[t[0]].at, points[t[1]].at, points[t[2]].at});
        for (int e = 0; e < 3; e++)
            edgeCount[{std::min(t[e], t[(e + 1) % 3]), std::max(t[e], t[(e + 1) % 3])}]++;
    }
    std::map<int, std::vector<int>> next; // along the outline: each end's other ends
    for (const auto &[edge, count] : edgeCount)
        if (count == 1)
        {
            next[edge.first].push_back(edge.second);
            next[edge.second].push_back(edge.first);
        }
    std::set<std::pair<int, int>> used;
    for (const auto &[first, ends] : next)
        for (int second : ends)
        {
            if (used.count({std::min(first, second), std::max(first, second)}))
                continue;
            std::vector<SpacePoint> loop = {points[first].at};
            int previous = first, at = second;
            used.insert({std::min(first, second), std::max(first, second)});
            while (at != first)
            {
                loop.push_back(points[at].at);
                int step = -1;
                for (int n : next[at])
                    if (n != previous && !used.count({std::min(at, n), std::max(at, n)}))
                    {
                        step = n;
                        break;
                    }
                if (step < 0)
                    break;
                used.insert({std::min(at, step), std::max(at, step)});
                previous = at;
                at = step;
            }
            f.outline.push_back(loop);
        }
    freezeOutline(std::move(f));
}

// ---------------------------------------------------------------------------
// freezeOutline — a frozen body's outline walked along the surface, edge by
// edge, a wall in each triangle it crosses (its ends as the triangle's
// corner weights); the walls filed again with the loaded ones and every
// frozen body's.
// ---------------------------------------------------------------------------
void Scene::freezeOutline(Frozen f)
{
    // A chart point of triangle t as its corner weights (corners 1, 2).
    auto weights = [&](int t, Vec2 p) {
        const Vec2 a = surface.charts[t].corner[1], b = surface.charts[t].corner[2];
        const float det = a.x * b.y - a.y * b.x;
        return std::fabs(det) < 1e-12f ? Vec2{0.0f, 0.0f}
                                       : Vec2{(p.x * b.y - p.y * b.x) / det, (a.x * p.y - a.y * p.x) / det};
    };
    for (const std::vector<SpacePoint> &loop : f.outline)
        for (size_t k = 0; k < loop.size(); k++)
        {
            const SpacePoint a = loop[k], b = loop[(k + 1) % loop.size()];
            const Vec2 way = space->between(a, b);
            float length = way.length();
            if (length < 1e-6f)
                continue;
            int tri = a.cell;
            Vec2 point = a.p, dir = way * (1.0f / length);
            walkSurfaceRay(surface, tri, point, dir, length, [&](int t, Vec2 from, Vec2 along, float, float reach) {
                if (reach > 0.0f)
                    f.walls.push_back({t, {weights(t, from), weights(t, from + along * reach)}});
                return false;
            });
        }
    frozen.push_back(std::move(f));
    fileWalls();
}

void Scene::unfreeze(size_t index)
{
    if (index >= frozen.size())
        return;
    frozen.erase(frozen.begin() + static_cast<long>(index));
    fileWalls();
}

// The loaded walls and every frozen body's, filed by triangle.
void Scene::fileWalls()
{
    std::vector<std::vector<SurfaceWalls::Wall>> byTriangle = loadedWalls;
    for (const Frozen &f : frozen)
        for (const auto &[t, wall] : f.walls)
            byTriangle[t].push_back(wall);
    walls.set(byTriangle);
}

SvgShape Scene::BodySpec::drawing() const
{
    if (!outlined())
        return svg;
    SvgShape out;
    out.parts.push_back({});
    for (const std::vector<Vec2> &loop : outlines())
    {
        SvgShape::Outline o;
        o.points = loop;
        o.closed = true;
        out.outlines.push_back(o);
    }
    return out;
}

std::vector<std::vector<Vec2>> Scene::BodySpec::outlines() const
{
    std::vector<std::vector<Vec2>> out;
    if (!outlined())
    {
        for (const SvgShape::Outline &o : svg.outlines)
            out.push_back(o.points);
        return out;
    }
    const float c = std::cos(rotation), s = std::sin(rotation), half = 0.5f * size;
    const float halfH = height > 0.0f ? 0.5f * height : half;
    std::vector<Vec2> loop;
    auto turned = [&](std::initializer_list<Vec2> corners) {
        for (Vec2 q : corners)
            loop.push_back({c * q.x - s * q.y, s * q.x + c * q.y});
    };
    const float r3 = std::sqrt(3.0f);
    if (shape == "square")
        turned({{-half, -halfH}, {half, -halfH}, {half, halfH}, {-half, halfH}});
    else if (shape == "rectangle")
        turned({{-half, -0.5f * half}, {half, -0.5f * half}, {half, 0.5f * half}, {-half, 0.5f * half}});
    else if (shape == "triangle" && height > 0.0f) // its box's middle at the start, point at −y
        turned({{-half, halfH}, {0.0f, -halfH}, {half, halfH}});
    else if (shape == "triangle") // equilateral, side size, its middle at the start
        turned({{-half, half / r3}, {0.0f, -2.0f * half / r3}, {half, half / r3}});
    else
        for (int k = 0; k < CIRCLE_CORNERS; k++)
        {
            const float a = 2.0f * static_cast<float>(M_PI) * static_cast<float>(k) / CIRCLE_CORNERS;
            const Vec2 q = {half * std::cos(a), halfH * std::sin(a)};
            loop.push_back(height > 0.0f ? Vec2{c * q.x - s * q.y, s * q.x + c * q.y} : q); // a circle needs no turn
        }
    out.push_back(loop);
    return out;
}

bool Scene::respec(const BodySpec &from, const Surface::Place &at, BodySpec &out) const
{
    out = from;
    out.speed = 0.0f;
    glm::vec3 x, y;
    surface.frame(at, x, y);
    out.start = {at.triangle, surface.chartPoint(at)};
    out.way = chartWay(at.triangle, x * std::cos(out.rotation) + y * std::sin(out.rotation));
    out.place3 = at;
    out.placed = true;
    if (out.shape == "chain" && out.file.empty()) // its middle here, as dropSpec's
        out.start = space->move(out.start, out.way * (-0.5f * out.spacing * static_cast<float>(out.count - 1)),
                                &out.way);
    return true;
}

// Rigid, never breaking, fitted: a static shape's (and older files' simple ones).
ParticleMaterial Scene::simpleMaterial()
{
    ParticleMaterial m = dropMaterial("rigid", "strong", "triangle");
    m.breakStretch = m.breakBend = 0.0f;
    m.structure = Structure::Fitted;
    return m;
}

ParticleMaterial Scene::dropMaterial(const std::string &stiffnessName, const std::string &strengthName,
                                     const std::string &structureName)
{
    ParticleMaterial m;
    stiffness(stiffnessName, m);
    strength(strengthName, m);
    structure(structureName, m);
    m.drag = 0.0f;
    m.mass = 1.0f;
    m.radius = 2.0f; // half the spacing (4)
    return m;
}

// As load places a body at a map point: the surface's frame there turned
// by rotation gives the way it is laid out along; it starts still.
bool Scene::dropSpec(const std::string &shape, const Surface::Place &at, float rotation, float size, float height,
                     const ParticleMaterial &material, BodySpec &out) const
{
    out = BodySpec{};
    out.name = out.shape = shape;
    out.rotation = rotation;
    out.size = size;
    out.height = height;
    out.material = material;
    out.count = std::max(2, static_cast<int>(std::lround(2.0f * size / out.spacing)) + 1);
    glm::vec3 x, y;
    surface.frame(at, x, y);
    out.start = {at.triangle, surface.chartPoint(at)};
    out.way = chartWay(at.triangle, x * std::cos(rotation) + y * std::sin(rotation));
    out.place3 = at;
    out.placed = true;
    if (shape == "chain") // laid from its first particle: its middle here
        out.start = space->move(out.start, out.way * (-0.5f * out.spacing * static_cast<float>(out.count - 1)),
                                &out.way);
    return true;
}

} // namespace mobius
