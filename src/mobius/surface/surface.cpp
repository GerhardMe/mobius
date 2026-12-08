#include "mobius/surface/surface.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <map>
#include <tuple>
#include <glm/geometric.hpp>
#include "geometrycentral/surface/meshio.h"
#include "geometrycentral/surface/parameterize.h"
#include "geometrycentral/surface/trace_geodesic.h"
#include "geometrycentral/surface/vector_heat_method.h"

using namespace geometrycentral;
using namespace geometrycentral::surface;

namespace mobius
{
struct Surface::Mesh
{
    std::unique_ptr<ManifoldSurfaceMesh> mesh;
    std::unique_ptr<VertexPositionGeometry> geometry;
    std::unique_ptr<CornerData<Vector2>> uvs;
    std::unique_ptr<VectorHeatMethodSolver> solver; // aim's log maps; made when first needed
};

Surface::Surface() = default;
Surface::~Surface() = default;
Surface::Surface(Surface &&) noexcept = default;
Surface &Surface::operator=(Surface &&) noexcept = default;

// ---------------------------------------------------------------------------
// measureCurvature — totalCurvature (see the header): 2π for every vertex
// (π on an open edge), less every triangle's corner angles (in doubles).
// ---------------------------------------------------------------------------
void Surface::measureCurvature(ManifoldSurfaceMesh &m)
{
    totalCurvature = 0.0;
    for (Vertex v : m.vertices())
        totalCurvature += v.isBoundary() ? M_PI : 2.0 * M_PI;
    for (const std::array<int, 3> &t : triangles)
        for (int c = 0; c < 3; c++)
        {
            const glm::vec3 &o = positions[t[c]], &a = positions[t[(c + 1) % 3]], &b = positions[t[(c + 2) % 3]];
            const double u[3] = {a.x - o.x, a.y - o.y, a.z - o.z};
            const double w[3] = {b.x - o.x, b.y - o.y, b.z - o.z};
            const double cross[3] = {u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]};
            const double sine = std::sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]);
            totalCurvature -= std::atan2(sine, u[0] * w[0] + u[1] * w[1] + u[2] * w[2]);
        }
}

// ---------------------------------------------------------------------------
// load — see the header. geometry-central reads the file and builds its
// manifold mesh, throwing where it cannot (a missing file, an edge in more
// than two triangles, a vertex with more than one fan); the plain arrays are
// then copied out of it. A file without UVs leaves every corner's at zero.
// ---------------------------------------------------------------------------
bool Surface::load(const std::string &path, float scale)
{
    mesh.reset();
    this->scale = scale;
    positions.clear();
    triangles.clear();
    uvs.clear();
    seams.clear();
    neighbours.clear();
    charts.clear();
    totalCurvature = 0.0;
    eulerCharacteristic = boundaryLoops = 0;

    auto read = std::make_unique<Mesh>();
    try
    {
        std::tie(read->mesh, read->geometry, read->uvs) = readParameterizedManifoldSurfaceMesh(path);
    }
    catch (const std::exception &e)
    {
        fprintf(stderr, "Surface: cannot use %s: %s\n", path.c_str(), e.what());
        return false;
    }
    ManifoldSurfaceMesh &m = *read->mesh;
    if (!m.isTriangular())
    {
        fprintf(stderr, "Surface: cannot use %s: not all of its faces are triangles\n", path.c_str());
        return false;
    }

    positions.reserve(m.nVertices());
    for (Vertex v : m.vertices())
    {
        const Vector3 p = read->geometry->vertexPositions[v];
        positions.push_back(glm::vec3(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)) *
                            scale);
    }
    bool hasUvs = false;
    triangles.reserve(m.nFaces());
    uvs.reserve(3 * m.nFaces());
    for (Face f : m.faces())
    {
        std::array<int, 3> t{};
        int k = 0;
        for (Halfedge h : f.adjacentHalfedges())
        {
            t[k++] = static_cast<int>(h.vertex().getIndex());
            const Vector2 uv = (*read->uvs)[h.corner()];
            uvs.push_back({static_cast<float>(uv.x), static_cast<float>(uv.y)});
            hasUvs = hasUvs || uv.x != 0.0 || uv.y != 0.0;
        }
        triangles.push_back(t);
    }
    eulerCharacteristic = m.eulerCharacteristic();
    boundaryLoops = static_cast<int>(m.nBoundaryLoops());
    const char *uvSource = hasUvs ? "UVs" : "no UVs";
    if (!hasUvs)
    {
        uvs.clear();
        // A disk-like mesh (one open edge loop, no holes or handles) is
        // flattened by geometry-central; its layout scaled into the unit
        // square, its shape kept.
        if (boundaryLoops == 1 && eulerCharacteristic == 1)
        {
            const VertexData<Vector2> flat = parameterizeDisk(m, *read->geometry);
            Vector2 lo = flat[m.vertex(0)], hi = lo;
            for (Vertex v : m.vertices())
            {
                lo = componentwiseMin(lo, flat[v]);
                hi = componentwiseMax(hi, flat[v]);
            }
            const double size = std::max({hi.x - lo.x, hi.y - lo.y, 1e-12});
            for (const std::array<int, 3> &t : triangles)
                for (int c = 0; c < 3; c++)
                {
                    const Vector2 p = (flat[m.vertex(t[c])] - lo) / size;
                    uvs.push_back({static_cast<float>(p.x), static_cast<float>(p.y)});
                }
            uvSource = "UVs by flattening";
        }
    }
    buildUvGrid();
    findSeams();
    findNeighbours();
    buildCharts();
    measureCurvature(m);
    printf("Surface: %s, %zu vertices, %zu triangles, Euler characteristic %d, %d boundary loop%s, %s\n",
           path.c_str(), positions.size(), triangles.size(), eulerCharacteristic, boundaryLoops,
           boundaryLoops == 1 ? "" : "s", uvSource);
    printf("Surface: total curvature %.4f, 2π × %d = %.4f\n", totalCurvature, eulerCharacteristic,
           2.0 * M_PI * eulerCharacteristic);
    mesh = std::move(read);
    return true;
}

// ---------------------------------------------------------------------------
// buildUvGrid — see the header: the layout's box, then each triangle listed
// in every cell its UV box reaches (counted, then filled).
// ---------------------------------------------------------------------------
void Surface::buildUvGrid()
{
    uvCellStart.clear();
    uvCellList.clear();
    if (uvs.empty())
        return;
    uvLo = uvHi = uvs[0];
    for (Vec2 uv : uvs)
    {
        uvLo = {std::min(uvLo.x, uv.x), std::min(uvLo.y, uv.y)};
        uvHi = {std::max(uvHi.x, uv.x), std::max(uvHi.y, uv.y)};
    }
    uvCellStart.assign(UV_GRID * UV_GRID + 1, 0);
    auto forCells = [&](size_t t, auto &&fn) {
        const Vec2 a = uvs[3 * t], b = uvs[3 * t + 1], c = uvs[3 * t + 2];
        const int x0 = uvCell({std::min({a.x, b.x, c.x}), 0.0f}, 0), x1 = uvCell({std::max({a.x, b.x, c.x}), 0.0f}, 0);
        const int y0 = uvCell({0.0f, std::min({a.y, b.y, c.y})}, 1), y1 = uvCell({0.0f, std::max({a.y, b.y, c.y})}, 1);
        for (int y = y0; y <= y1; y++)
            for (int x = x0; x <= x1; x++)
                fn(y * UV_GRID + x);
    };
    for (size_t t = 0; t < triangles.size(); t++)
        forCells(t, [&](int c) { uvCellStart[c + 1]++; });
    for (size_t c = 1; c < uvCellStart.size(); c++)
        uvCellStart[c] += uvCellStart[c - 1];
    uvCellList.assign(uvCellStart.back(), 0);
    std::vector<int> next(uvCellStart.begin(), uvCellStart.end() - 1);
    for (size_t t = 0; t < triangles.size(); t++)
        forCells(t, [&](int c) { uvCellList[next[c]++] = static_cast<int>(t); });
}

// The grid column (axis 0) or row (axis 1) of a UV point, held to the grid.
int Surface::uvCell(Vec2 uv, int axis) const
{
    const float lo = axis == 0 ? uvLo.x : uvLo.y, hi = axis == 0 ? uvHi.x : uvHi.y;
    const float at = axis == 0 ? uv.x : uv.y;
    const float f = hi > lo ? (at - lo) / (hi - lo) : 0.0f;
    return std::clamp(static_cast<int>(f * UV_GRID), 0, UV_GRID - 1);
}

// ---------------------------------------------------------------------------
// locate — see the header: of the triangles listed in uv's cell, the first
// whose UV triangle holds it (its corners' weights all at least a hair
// below zero, so a point on an edge two triangles share lands on one).
// ---------------------------------------------------------------------------
bool Surface::locate(Vec2 uv, Place &out) const
{
    if (uvs.empty() || uv.x < uvLo.x || uv.x > uvHi.x || uv.y < uvLo.y || uv.y > uvHi.y)
        return false;
    const int c = uvCell(uv, 1) * UV_GRID + uvCell(uv, 0);
    for (int n = uvCellStart[c]; n < uvCellStart[c + 1]; n++)
    {
        const int t = uvCellList[n];
        const Vec2 a = uvs[3 * t], b = uvs[3 * t + 1], p = uvs[3 * t + 2];
        const float area = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if (std::fabs(area) < 1e-12f)
            continue;
        const float w1 = ((uv.x - a.x) * (p.y - a.y) - (uv.y - a.y) * (p.x - a.x)) / area;
        const float w2 = ((b.x - a.x) * (uv.y - a.y) - (b.y - a.y) * (uv.x - a.x)) / area;
        const float w0 = 1.0f - w1 - w2;
        static constexpr float SLACK = -1e-6f;
        if (w0 >= SLACK && w1 >= SLACK && w2 >= SLACK)
        {
            out = {t, w0, w1, w2};
            return true;
        }
    }
    return false;
}

glm::vec3 Surface::position(const Place &place) const
{
    const std::array<int, 3> &t = triangles[place.triangle];
    return positions[t[0]] * place.w0 + positions[t[1]] * place.w1 + positions[t[2]] * place.w2;
}

// ---------------------------------------------------------------------------
// pick — see the header: Möller–Trumbore against each triangle, the nearest
// hit kept (Saddle's MapView::pick, the camera's ray through a pixel).
// ---------------------------------------------------------------------------
bool Surface::pick(glm::vec3 from, glm::vec3 direction, Place &at, float &along, float nearest) const
{
    float best = 1e30f;
    for (size_t n = 0; n < triangles.size(); n++)
    {
        const std::array<int, 3> &t = triangles[n];
        const glm::vec3 e1 = positions[t[1]] - positions[t[0]], e2 = positions[t[2]] - positions[t[0]];
        const glm::vec3 p = glm::cross(direction, e2);
        const float det = glm::dot(e1, p);
        if (std::fabs(det) < 1e-12f)
            continue;
        const float inv = 1.0f / det;
        const glm::vec3 s = from - positions[t[0]];
        const float u = glm::dot(s, p) * inv;
        if (u < 0.0f || u > 1.0f)
            continue;
        const glm::vec3 q = glm::cross(s, e1);
        const float v = glm::dot(direction, q) * inv;
        if (v < 0.0f || u + v > 1.0f)
            continue;
        const float d = glm::dot(e2, q) * inv;
        if (d > nearest && d < best)
        {
            best = d;
            at = {static_cast<int>(n), 1.0f - u - v, u, v};
        }
    }
    along = best;
    return best < 1e30f;
}

glm::vec3 Surface::normal(const Place &place) const
{
    const std::array<int, 3> &t = triangles[place.triangle];
    const glm::vec3 n = glm::cross(positions[t[1]] - positions[t[0]], positions[t[2]] - positions[t[0]]);
    const float length = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    return length > 0.0f ? n / length : glm::vec3(0.0f);
}

// ---------------------------------------------------------------------------
// direction — the triangle maps its UV triangle onto itself, an affine map:
// a UV direction d = s (uv1 − uv0) + r (uv2 − uv0) runs along s (p1 − p0) +
// r (p2 − p0) on it.
// ---------------------------------------------------------------------------
glm::vec3 Surface::direction(const Place &place, Vec2 uvDirection) const
{
    const int t = place.triangle;
    if (!hasUvs())
        return glm::vec3(0.0f); // (no layout: frame lays the world's axes instead)
    const Vec2 e1 = uvs[3 * t + 1] - uvs[3 * t], e2 = uvs[3 * t + 2] - uvs[3 * t];
    const float det = e1.x * e2.y - e1.y * e2.x;
    if (std::fabs(det) < 1e-12f)
        return glm::vec3(0.0f);
    const float s = (uvDirection.x * e2.y - uvDirection.y * e2.x) / det;
    const float r = (e1.x * uvDirection.y - e1.y * uvDirection.x) / det;
    const std::array<int, 3> &tri = triangles[place.triangle];
    const glm::vec3 d = (positions[tri[1]] - positions[tri[0]]) * s + (positions[tri[2]] - positions[tri[0]]) * r;
    const float length = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    return length > 0.0f ? d / length : glm::vec3(0.0f);
}

// ---------------------------------------------------------------------------
// frame — see the header: the UV layout's +u and −v carried onto the
// triangle (direction), the second made square to the first. Without a UV
// layout (a sphere, a torus made for a new map): the world's +x laid onto
// the triangle (its +z where the triangle faces nearly along x), y at
// right angles to it as a map's +y lies to its +x (x × the normal: on a
// floor facing +y, +z).
// ---------------------------------------------------------------------------
void Surface::frame(const Place &place, glm::vec3 &x, glm::vec3 &y) const
{
    if (!hasUvs())
    {
        const glm::vec3 n = normal(place);
        auto laid = [&](glm::vec3 axis) { return axis - n * glm::dot(axis, n); };
        x = laid({1.0f, 0.0f, 0.0f});
        if (glm::length(x) < 0.3f)
            x = laid({0.0f, 0.0f, 1.0f});
        x = glm::normalize(x);
        y = glm::normalize(glm::cross(x, n));
        return;
    }
    x = direction(place, {1.0f, 0.0f});
    const glm::vec3 down = direction(place, {0.0f, -1.0f});
    const glm::vec3 square = down - x * glm::dot(down, x);
    const float length = glm::length(square);
    y = length > 0.0f ? square / length : glm::cross(normal(place), x);
}

// ---------------------------------------------------------------------------
// walk — see the header. `along` is put in the triangle's corner weights
// (the shift d1 (p1 − p0) + d2 (p2 − p0) nearest it, the corners shifted by
// −d1 − d2, d1, d2), the form geometry-central's trace takes; it ends on a
// triangle, or on an edge or corner where it hit an open edge, then moved
// into a triangle there.
// ---------------------------------------------------------------------------
bool Surface::walk(const Place &from, glm::vec3 along, Place &out) const
{
    return trace(from, along, out, nullptr);
}

bool Surface::trace(const Place &from, glm::vec3 along, Place &out, glm::vec3 *arriving) const
{
    // No step (a corner at the object's own origin) stays put: the trace
    // cannot take a step of no length.
    if (glm::length(along) <= AIM_CLOSE)
    {
        out = from;
        if (arriving)
            *arriving = glm::vec3(0.0f);
        return true;
    }
    const std::array<int, 3> &t = triangles[from.triangle];
    const glm::vec3 e1 = positions[t[1]] - positions[t[0]], e2 = positions[t[2]] - positions[t[0]];
    const double a = glm::dot(e1, e1), b = glm::dot(e1, e2), c = glm::dot(e2, e2);
    const double r1 = glm::dot(e1, along), r2 = glm::dot(e2, along);
    const double det = a * c - b * b;
    if (std::fabs(det) < 1e-18)
    {
        out = from;
        if (arriving)
            *arriving = glm::vec3(0.0f);
        return false;
    }
    const double d1 = (r1 * c - r2 * b) / det, d2 = (a * r2 - b * r1) / det;
    const Face face = mesh->mesh->face(from.triangle);
    const TraceGeodesicResult result =
        traceGeodesic(*mesh->geometry, face, Vector3{from.w0, from.w1, from.w2}, Vector3{-d1 - d2, d1, d2});
    const SurfacePoint end = result.endPoint.inSomeFace();
    out = {static_cast<int>(end.face.getIndex()), static_cast<float>(end.faceCoords.x),
           static_cast<float>(end.faceCoords.y), static_cast<float>(end.faceCoords.z)};
    if (arriving)
    {
        // The trace's ending direction is in its end point's tangent space:
        // a face's (its tangent basis) where it ends inside one; where it
        // stopped on an open edge, the way it set off laid on the end's
        // triangle instead.
        glm::vec3 way(0.0f);
        if (result.endPoint.type == SurfacePointType::Face)
        {
            mesh->geometry->requireFaceTangentBasis();
            const Vector3 b0 = mesh->geometry->faceTangentBasis[end.face][0];
            const Vector3 b1 = mesh->geometry->faceTangentBasis[end.face][1];
            way = glm::vec3(b0.x, b0.y, b0.z) * static_cast<float>(result.endingDir.x) +
                  glm::vec3(b1.x, b1.y, b1.z) * static_cast<float>(result.endingDir.y);
        }
        else
        {
            const glm::vec3 n = normal(out);
            way = along - n * glm::dot(n, along);
        }
        const float length = glm::length(way);
        *arriving = length > 0.0f ? way / length : glm::vec3(0.0f);
    }
    return !result.hitBoundary;
}

// ---------------------------------------------------------------------------
// aim — see the header. A way is turned between level units along the
// triangle (3D) and geometry-central's tangent space at from (its face's
// tangent basis, mesh units). A guess is shot (traced with its path); each
// miss, the target less where the walk ended, laid along the triangle at
// from, is added to the way, which corrects it well while the surface bends
// little over the miss. The first guess is the straight line to the target
// laid along the triangle: on a surface curving gently against the way's
// length it lands in a few shots, and costs no log map. Only a target it
// misses (a long way round curvature) is aimed at again from the log map's
// guess, the log map made then (once per call, for all such targets).
// ---------------------------------------------------------------------------
void Surface::aim(const Place &from, const std::vector<Place> &targets, std::vector<glm::vec3> &ways,
                  std::vector<std::vector<Place>> *paths) const
{
    ways.assign(targets.size(), glm::vec3(0.0f));
    if (paths)
        paths->assign(targets.size(), {});
    VertexPositionGeometry &geometry = *mesh->geometry;
    geometry.requireFaceTangentBasis();
    const Face face = mesh->mesh->face(from.triangle);
    const SurfacePoint start(face, Vector3{from.w0, from.w1, from.w2});
    std::unique_ptr<VertexData<Vector2>> logMap; // made when a straight guess misses
    const Vector3 b0 = geometry.faceTangentBasis[face][0], b1 = geometry.faceTangentBasis[face][1];
    const glm::vec3 basis0(b0.x, b0.y, b0.z), basis1(b1.x, b1.y, b1.z);
    const glm::vec3 n = normal(from);
    auto toPlace = [](const SurfacePoint &p) {
        const SurfacePoint inFace = p.inSomeFace();
        return Place{static_cast<int>(inFace.face.getIndex()), static_cast<float>(inFace.faceCoords.x),
                     static_cast<float>(inFace.faceCoords.y), static_cast<float>(inFace.faceCoords.z)};
    };
    TraceOptions options;
    options.includePath = true;

    for (size_t k = 0; k < targets.size(); k++)
    {
        const Place &to = targets[k];
        const glm::vec3 goal = position(to);
        // A target on top of from (as walk's corner at the origin): no way,
        // nothing to trace.
        if (glm::length(goal - position(from)) <= AIM_CLOSE)
        {
            if (paths)
                (*paths)[k] = {from, to};
            continue;
        }
        // Shoots from a guess, re-aiming after each miss; true if it landed.
        TraceGeodesicResult result;
        auto shoot = [&](glm::vec3 &way) {
            for (int tries = 0; tries < AIM_TRIES; tries++)
            {
                const Vector2 v{glm::dot(way, basis0) / scale, glm::dot(way, basis1) / scale};
                result = traceGeodesic(geometry, start, v, options);
                const glm::vec3 miss = goal - position(toPlace(result.endPoint));
                if (glm::length(miss) <= AIM_CLOSE * std::max(1.0f, glm::length(way)))
                    return true;
                way += miss - n * glm::dot(n, miss);
            }
            return false;
        };
        const glm::vec3 straight = goal - position(from);
        glm::vec3 way = straight - n * glm::dot(n, straight);
        if (!shoot(way))
        {
            if (!logMap)
            {
                if (!mesh->solver)
                    mesh->solver = std::make_unique<VectorHeatMethodSolver>(geometry);
                logMap = std::make_unique<VertexData<Vector2>>(
                    mesh->solver->computeLogMap(start, LogMapStrategy::AffineLocal));
            }
            const Vector2 guess =
                SurfacePoint(mesh->mesh->face(to.triangle), Vector3{to.w0, to.w1, to.w2}).interpolate(*logMap);
            way = (basis0 * static_cast<float>(guess.x) + basis1 * static_cast<float>(guess.y)) * scale;
            shoot(way);
        }
        ways[k] = way;
        if (paths)
        {
            for (const SurfacePoint &p : result.pathPoints)
                (*paths)[k].push_back(toPlace(p));
            (*paths)[k].push_back(to);
        }
    }
}

// The signed area of a 2D triangle, twice over (positive counter-clockwise).
static double area2(const Vector2 &a, const Vector2 &b, const Vector2 &c)
{
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// ---------------------------------------------------------------------------
// simplePolygon — whether no two of a closed polygon's sides cross (sides
// meeting at a shared corner, or only touching, do not count: nor crossing
// by less than a hair, a millionth of its size, as a side's points along a
// straight line zigzag by in floats).
// ---------------------------------------------------------------------------
static bool simplePolygon(const std::vector<Vector2> &polygon)
{
    const size_t n = polygon.size();
    Vector2 lo = polygon[0], hi = polygon[0];
    for (const Vector2 &p : polygon)
    {
        lo = Vector2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
        hi = Vector2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
    }
    const double hair = 1e-6 * norm(hi - lo);
    for (size_t i = 0; i < n; i++)
    {
        const Vector2 &a = polygon[i], &b = polygon[(i + 1) % n];
        for (size_t j = i + 2; j < n; j++)
        {
            if (i == 0 && j == n - 1)
                continue; // the first side and the last share a corner
            const Vector2 &c = polygon[j], &d = polygon[(j + 1) % n];
            // Each end's distance off the other side's line, signed.
            const double ab = std::max(norm(b - a), 1e-30), cd = std::max(norm(d - c), 1e-30);
            const double d1 = area2(a, b, c) / ab, d2 = area2(a, b, d) / ab, d3 = area2(c, d, a) / cd,
                         d4 = area2(c, d, b) / cd;
            if (((d1 > hair && d2 < -hair) || (d1 < -hair && d2 > hair)) &&
                ((d3 > hair && d4 < -hair) || (d3 < -hair && d4 > hair)))
                return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------------
// earClip — a simple polygon (either way round) cut into triangles, each
// counter-clockwise: an ear (a corner turning the polygon's way with no
// other corner inside its triangle) cut off at a time. Where no ear is left
// (the sides cross), what is left is fanned and whole set false, unless
// what is left is no area (corners in a line).
// ---------------------------------------------------------------------------
static std::vector<std::array<Vector2, 3>> earClip(std::vector<Vector2> polygon, bool &whole)
{
    whole = true;
    std::vector<std::array<Vector2, 3>> out;
    double area = 0.0;
    for (size_t i = 0; i < polygon.size(); i++)
        area += cross(polygon[i], polygon[(i + 1) % polygon.size()]);
    if (area < 0.0)
        std::reverse(polygon.begin(), polygon.end());
    const double total = std::fabs(area);
    while (polygon.size() > 3)
    {
        const size_t n = polygon.size();
        bool cut = false;
        for (size_t i = 0; i < n && !cut; i++)
        {
            const Vector2 &a = polygon[(i + n - 1) % n], &b = polygon[i], &c = polygon[(i + 1) % n];
            if (area2(a, b, c) <= 0.0)
                continue;
            bool empty = true;
            for (size_t j = 0; j < n && empty; j++)
            {
                if (j == i || j == (i + n - 1) % n || j == (i + 1) % n)
                    continue;
                const Vector2 &p = polygon[j];
                empty = !(area2(a, b, p) > 0.0 && area2(b, c, p) > 0.0 && area2(c, a, p) > 0.0);
            }
            if (!empty)
                continue;
            out.push_back({a, b, c});
            polygon.erase(polygon.begin() + static_cast<long>(i));
            cut = true;
        }
        if (!cut) // not simple (sides crossing): fan what is left
        {
            double left = 0.0;
            for (size_t i = 0; i < polygon.size(); i++)
                left += cross(polygon[i], polygon[(i + 1) % polygon.size()]);
            if (std::fabs(left) > 1e-6 * total)
                whole = false;
            for (size_t i = 1; i + 1 < polygon.size(); i++)
                if (area2(polygon[0], polygon[i], polygon[i + 1]) > 0.0)
                    out.push_back({polygon[0], polygon[i], polygon[i + 1]});
            return out;
        }
    }
    if (polygon.size() == 3 && area2(polygon[0], polygon[1], polygon[2]) > 0.0)
        out.push_back({polygon[0], polygon[1], polygon[2]});
    return out;
}

// ---------------------------------------------------------------------------
// clipToTriangle — a convex polygon clipped to a counter-clockwise triangle
// (Sutherland–Hodgman: cut by each of its sides in turn).
// ---------------------------------------------------------------------------
static std::vector<Vector2> clipToTriangle(std::vector<Vector2> polygon, const std::array<Vector2, 3> &clip)
{
    for (int s = 0; s < 3 && !polygon.empty(); s++)
    {
        const Vector2 &a = clip[s], &b = clip[(s + 1) % 3];
        std::vector<Vector2> kept;
        for (size_t i = 0; i < polygon.size(); i++)
        {
            const Vector2 &p = polygon[i], &q = polygon[(i + 1) % polygon.size()];
            const double dp = area2(a, b, p), dq = area2(a, b, q);
            if (dp >= 0.0)
                kept.push_back(p);
            if ((dp >= 0.0) != (dq >= 0.0))
                kept.push_back(p + (q - p) * (dp / (dp - dq)));
        }
        polygon = kept;
    }
    return polygon;
}

void Surface::fillRegion(const Place &centre, const std::vector<Place> &boundary,
                         std::vector<std::array<Place, 3>> &out, float area) const
{
    if (boundary.size() < 3)
        return;
    ManifoldSurfaceMesh &m = *mesh->mesh;
    // The chart: the log map round centre (geometry-central's vector heat
    // method), or the triangles round it unfolded flat into its own (each
    // neighbour laid beside one already laid, across their shared side:
    // Surface::charts' turns and shifts), out past the boundary, each
    // vertex where the first triangle to reach it lays it; the centre at
    // the origin. See the header for which.
    const glm::vec3 middle = position(centre);
    float far = 0.0f;
    for (const Place &p : boundary)
        far = std::max(far, glm::length(position(p) - middle));
    auto unfolded = [&]
    {
        std::vector<Vector2> vertexAt(positions.size(), Vector2{1e30, 1e30});
        struct Laid
        {
            int triangle;
            double c, s, x, y; // its chart into the centre's: turn, then shift
        };
        const Chart &own = charts[centre.triangle];
        const Vec2 origin = own.corner[1] * centre.w1 + own.corner[2] * centre.w2;
        std::vector<Laid> queue = {{centre.triangle, 1.0, 0.0, -origin.x, -origin.y}};
        std::vector<uint8_t> laid(triangles.size(), 0);
        laid[centre.triangle] = 1;
        const double limit = 2.0 * far + 50.0;
        for (size_t head = 0; head < queue.size(); head++)
        {
            const Laid u = queue[head];
            const Chart &chart = charts[u.triangle];
            auto place = [&](Vec2 q) { return Vector2{u.c * q.x - u.s * q.y + u.x, u.s * q.x + u.c * q.y + u.y}; };
            bool near = false;
            for (int k = 0; k < 3; k++)
            {
                const Vector2 at = place(chart.corner[k]);
                Vector2 &v = vertexAt[triangles[u.triangle][k]];
                if (v.x > 1e29)
                    v = at;
                near = near || norm(at) <= limit;
            }
            if (!near)
                continue;
            for (int k = 0; k < 3; k++)
            {
                const int n = neighbours[u.triangle][k];
                if (n < 0 || chart.twin[k] < 0 || laid[n])
                    continue;
                laid[n] = 1;
                // n's chart into this one: the side's turn undone, its
                // shift taken off first; then on into the centre's.
                const double c = chart.turnCos[k], sn = chart.turnSin[k];
                const double bx = -(c * chart.shift[k].x + sn * chart.shift[k].y);
                const double by = -(-sn * chart.shift[k].x + c * chart.shift[k].y);
                const Vector2 back = place(Vec2{static_cast<float>(bx), static_cast<float>(by)});
                queue.push_back({n, u.c * c + u.s * sn, u.s * c - u.c * sn, back.x, back.y});
            }
        }
        return vertexAt;
    };
    std::vector<Vector2> vertexAt(positions.size(), Vector2{1e30, 1e30});
    {
        if (!mesh->solver)
            mesh->solver = std::make_unique<VectorHeatMethodSolver>(*mesh->geometry);
        const VertexData<Vector2> logMap = mesh->solver->computeLogMap(
            SurfacePoint(m.face(centre.triangle), Vector3{centre.w0, centre.w1, centre.w2}), LogMapStrategy::AffineLocal);
        for (size_t v = 0; v < positions.size(); v++)
            vertexAt[v] = logMap[m.vertex(v)];
    }
    // The region filled through a chart (each vertex's place in it); false
    // where the boundary crosses itself there (the chart folded it), so the
    // fill is not the region's.
    auto fillWith = [&](const std::vector<Vector2> &at, std::vector<std::array<Place, 3>> &into)
    {
        auto chartOf = [&](int v) { return at[v]; };
        auto inChart = [&](const Place &p) {
            const std::array<int, 3> &t = triangles[p.triangle];
            return chartOf(t[0]) * p.w0 + chartOf(t[1]) * p.w1 + chartOf(t[2]) * p.w2;
        };

        // The boundary in the chart, points closer than a hair to the last left out.
        std::vector<Vector2> polygon;
        double reach = 0.0;
        for (const Place &p : boundary)
        {
            const Vector2 q = inChart(p);
            if (polygon.empty() || norm(q - polygon.back()) > 1e-9)
                polygon.push_back(q);
            reach = std::max(reach, norm(q));
        }
        if (polygon.size() > 1 && norm(polygon.front() - polygon.back()) <= 1e-9)
            polygon.pop_back();
        // Points on the point before (within a ten-thousandth of the
        // polygon's size: a side's end and the next side's start, the same
        // corner, come back apart by that) or on a straight run (within a
        // hundred-thousandth of the line between their neighbours: a side's
        // points where it crosses the mesh, in a line on flat ground) left
        // out: both give ear clipping corners of no area, in floats either
        // way round, and it found no ear in a simple wall or a ball.
        {
            Vector2 lo = polygon[0], hi = polygon[0];
            for (const Vector2 &p : polygon)
            {
                lo = Vector2{std::min(lo.x, p.x), std::min(lo.y, p.y)};
                hi = Vector2{std::max(hi.x, p.x), std::max(hi.y, p.y)};
            }
            const double same = 1e-4 * norm(hi - lo), hair = 1e-5 * norm(hi - lo);
            for (bool dropped = true; dropped && polygon.size() > 3;)
            {
                dropped = false;
                for (size_t i = 0; i < polygon.size() && polygon.size() > 3; i++)
                {
                    const size_t n = polygon.size();
                    const Vector2 &a = polygon[(i + n - 1) % n], &b = polygon[i], &c = polygon[(i + 1) % n];
                    if (norm(b - a) <= same || norm(c - b) <= same ||
                        (std::fabs(area2(a, b, c)) <= hair * std::max(norm(c - a), 1e-30) && dot(b - a, c - b) >= 0.0))
                    {
                        polygon.erase(polygon.begin() + static_cast<long>(i));
                        dropped = true;
                    }
                }
            }
        }
        if (polygon.size() < 3)
            return false;
        bool whole = true;
        const std::vector<std::array<Vector2, 3>> pieces = earClip(polygon, whole);
        whole = whole && simplePolygon(polygon);
        double longest = 0.0;
        mesh->geometry->requireEdgeLengths();
        for (geometrycentral::surface::Edge e : m.edges())
            longest = std::max(longest, mesh->geometry->edgeLengths[e]);
        reach += 2.0 * longest;
        // The way round the triangles go in the chart: the centre's own
        // triangle's (the mesh may be wound either way); one going the other
        // way is folded over there.
        const std::array<int, 3> &own = triangles[centre.triangle];
        const bool flipped =
            area2(chartOf(own[0]), chartOf(own[1]), chartOf(own[2])) < 0.0;
        // A triangle's area in the chart over its own (Surface::charts'),
        // the centre's triangle's the measure (the log map is in the mesh's
        // units, the charts in level units).
        auto stretch = [&](size_t f) {
            const std::array<int, 3> &t = triangles[f];
            const Chart &c = charts[f];
            const double own = std::fabs(c.corner[1].x * c.corner[2].y - c.corner[1].y * c.corner[2].x);
            return own > 0.0 ? std::fabs(area2(chartOf(t[0]), chartOf(t[1]), chartOf(t[2]))) / own : 0.0;
        };
        const double ownStretch = stretch(centre.triangle);

        // The triangles to clip: from those the boundary crosses, spreading to
        // neighbours (corners all within reach, not folded over in the chart)
        // only from a triangle the region covers some of: the region's inside
        // is reached so, but not a far part of the surface the chart lays over
        // it, round a horn or an ear, which only uncovered triangles lead to.
        auto inChartOf = [&](size_t f) {
            std::array<int, 3> t = triangles[f];
            if (flipped)
                std::swap(t[1], t[2]);
            return std::make_pair(t, std::array<Vector2, 3>{chartOf(t[0]), chartOf(t[1]), chartOf(t[2])});
        };
        // Within reach, not folded over, and not squashed or swollen to a
        // quarter or four times its size against the centre's triangle: the
        // log map lays far triangles squashed to slivers over the region
        // (filled, they put slivers 25 units past a ruin's wall in wormhole).
        auto usable = [&](size_t f) {
            const std::array<Vector2, 3> clip = inChartOf(f).second;
            const double s = stretch(f);
            return norm(clip[0]) <= reach && norm(clip[1]) <= reach && norm(clip[2]) <= reach &&
                   area2(clip[0], clip[1], clip[2]) > 1e-18 && s > 0.25 * ownStretch && s < 4.0 * ownStretch;
        };
        std::vector<uint8_t> seen(triangles.size(), 0);
        std::vector<size_t> region;
        std::vector<uint8_t> seed;
        for (const Place &p : boundary)
            if (!seen[p.triangle] && usable(p.triangle))
            {
                seen[p.triangle] = 1;
                region.push_back(p.triangle);
                seed.push_back(1);
            }

        for (size_t k = 0; k < region.size(); k++)
        {
            const size_t f = region[k];
            const auto [t, clip] = inChartOf(f);
            const double whole = area2(clip[0], clip[1], clip[2]);
            double covered = 0.0;
            for (const std::array<Vector2, 3> &piece : pieces)
            {
                const std::vector<Vector2> part = clipToTriangle({piece[0], piece[1], piece[2]}, clip);
                if (part.size() < 3)
                    continue;
                double partArea = 0.0;
                for (size_t i = 1; i + 1 < part.size(); i++)
                    partArea += area2(part[0], part[i], part[i + 1]);
                // No area (a far triangle the chart lays over the region
                // only along a line or at a point): left out, or its
                // slivers lie far off on the surface (25 units past a
                // ruin's wall in wormhole).
                if (partArea <= 1e-9 * whole)
                    continue;
                covered += partArea;
                // Each point back onto the triangle, by its weights in the chart
                // (put back in the triangle's own order where it was flipped).
                std::vector<Place> onSurface;
                for (const Vector2 &q : part)
                {
                    const float w1 = static_cast<float>(area2(clip[2], clip[0], q) / whole);
                    const float w2 = static_cast<float>(area2(clip[0], clip[1], q) / whole);
                    const float w0 = 1.0f - w1 - w2;
                    onSurface.push_back(flipped ? Place{static_cast<int>(f), w0, w2, w1}
                                                : Place{static_cast<int>(f), w0, w1, w2});
                }
                for (size_t i = 1; i + 1 < onSurface.size(); i++)
                    into.push_back({onSurface[0], onSurface[i], onSurface[i + 1]});
            }
            if (!seed[k] && covered <= 1e-9 * whole)
                continue; // not in the region: spread no further from here
            for (int n : neighbours[f])
                if (n >= 0 && !seen[n])
                {
                    seen[n] = 1;
                    if (usable(n))
                    {
                        region.push_back(n);
                        seed.push_back(0);
                    }
                }
        }
        return whole;
    };
    // Its area on the surface (3D).
    auto areaOf = [&](const std::vector<std::array<Place, 3>> &pieces)
    {
        double sum = 0.0;
        for (const std::array<Place, 3> &t : pieces)
            sum += 0.5 * glm::length(glm::cross(position(t[1]) - position(t[0]), position(t[2]) - position(t[0])));
        return sum;
    };
    // The log map's fill, or where its boundary crossed itself there or its
    // area is off, the unfolded one's: the one whose boundary did not cross
    // itself, else the one nearer the area. (The log map is approximate on
    // a coarse mesh: a ruin's wall 21 × 2.8 on the hump's flat sheet, cells
    // ~7 across, folded over in it, its fill a spike past the wall; its
    // area happened to be right.)
    std::vector<std::array<Place, 3>> fill;
    const bool logWhole = fillWith(vertexAt, fill);
    const double logArea = areaOf(fill);
    if (!logWhole || (area > 0.0f && std::fabs(logArea - area) > 0.1 * area))
    {
        std::vector<std::array<Place, 3>> flatFill;
        const bool flatWhole = fillWith(unfolded(), flatFill);
        const bool nearer = area > 0.0f && std::fabs(areaOf(flatFill) - area) < std::fabs(logArea - area);
        if (flatWhole != logWhole ? flatWhole : nearer)
            fill.swap(flatFill);
    }
    out.insert(out.end(), fill.begin(), fill.end());
}

// ---------------------------------------------------------------------------
// findSeams — see the header: each triangle side (a, b) met again the other
// way round (b, a) by its neighbour, a seam where either end's UV differs
// between the two.
// ---------------------------------------------------------------------------
void Surface::findSeams()
{
    seams.clear();
    if (uvs.empty())
        return;
    std::map<std::pair<int, int>, int> sides; // (a, b) → 3 × triangle + corner of a
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
            sides[{triangles[t][k], triangles[t][(k + 1) % 3]}] = static_cast<int>(3 * t) + k;
    auto differ = [](Vec2 p, Vec2 q) { return std::fabs(p.x - q.x) > 1e-6f || std::fabs(p.y - q.y) > 1e-6f; };
    for (const auto &[side, corner] : sides)
    {
        const auto [a, b] = side;
        if (a > b)
            continue; // each edge once, from its (a < b) side
        const auto twin = sides.find({b, a});
        if (twin == sides.end())
            continue; // an open edge
        const int t = corner / 3, k = corner % 3, u = twin->second / 3, j = twin->second % 3;
        // Here a is corner k, b is k + 1; there b is corner j, a is j + 1.
        if (differ(uvs[3 * t + k], uvs[3 * u + (j + 1) % 3]) || differ(uvs[3 * t + (k + 1) % 3], uvs[3 * u + j]))
            seams.push_back({a, b});
    }
}

// ---------------------------------------------------------------------------
// findNeighbours — see the header: each triangle side (a, b) met again the
// other way round (b, a) by the neighbour across it.
// ---------------------------------------------------------------------------
void Surface::findNeighbours()
{
    neighbours.assign(triangles.size(), {-1, -1, -1});
    std::map<std::pair<int, int>, int> sides; // (a, b) → triangle
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
            sides[{triangles[t][k], triangles[t][(k + 1) % 3]}] = static_cast<int>(t);
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
        {
            const auto twin = sides.find({triangles[t][(k + 1) % 3], triangles[t][k]});
            if (twin != sides.end())
                neighbours[t][k] = twin->second;
        }
}

// ---------------------------------------------------------------------------
// standAt — see the header: the heading from the place's frame; hand from
// whether the frame's x to y turns counter-clockwise about the normal.
// ---------------------------------------------------------------------------
Surface::Walker Surface::standAt(const Place &place, float angle) const
{
    glm::vec3 x, y;
    frame(place, x, y);
    Walker walker;
    walker.place = place;
    walker.heading = x * std::cos(angle) + y * std::sin(angle);
    walker.hand = glm::dot(glm::cross(x, y), normal(place)) >= 0.0f ? 1.0f : -1.0f;
    return walker;
}

// ---------------------------------------------------------------------------
// step — see the header. Its right is the heading turned a quarter about
// the normal, the walker's way round (hand). The heading's angle to the
// step's way (about the start's normal) is kept against the way it
// arrives (about the end's); then the turn, and the heading laid back
// along its triangle (against rounding).
// ---------------------------------------------------------------------------
void Surface::step(Walker &walker, float forward, float right, float turn) const
{
    glm::vec3 n = normal(walker.place);
    glm::vec3 side = glm::cross(n, walker.heading) * walker.hand;
    const glm::vec3 along = walker.heading * forward + side * right;
    if (glm::length(along) > AIM_CLOSE)
    {
        const glm::vec3 way = glm::normalize(along);
        const float c = glm::dot(walker.heading, way), s = glm::dot(glm::cross(way, walker.heading), n);
        Place out;
        glm::vec3 arriving;
        trace(walker.place, along, out, &arriving);
        if (glm::length(arriving) > 0.0f)
        {
            n = normal(out);
            walker.heading = arriving * c + glm::cross(n, arriving) * s;
        }
        walker.place = out;
        n = normal(walker.place);
        side = glm::cross(n, walker.heading) * walker.hand;
    }
    walker.heading = walker.heading * std::cos(turn) + side * std::sin(turn);
    walker.heading -= n * glm::dot(n, walker.heading);
    const float length = glm::length(walker.heading);
    if (length > 0.0f)
        walker.heading /= length;
}

// ---------------------------------------------------------------------------
// placeIn — see the header: the point's position solved for the triangle's
// weights (nearest, along the triangle's plane), kept if none is below a
// hair under zero.
// ---------------------------------------------------------------------------
bool Surface::placeIn(const Place &place, int triangle, Place &out) const
{
    if (place.triangle == triangle)
    {
        out = place;
        return true;
    }
    const std::array<int, 3> &t = triangles[triangle];
    const glm::vec3 e1 = positions[t[1]] - positions[t[0]], e2 = positions[t[2]] - positions[t[0]];
    const glm::vec3 d = position(place) - positions[t[0]];
    const double a = glm::dot(e1, e1), b = glm::dot(e1, e2), c = glm::dot(e2, e2);
    const double r1 = glm::dot(e1, d), r2 = glm::dot(e2, d);
    const double det = a * c - b * b;
    if (std::fabs(det) < 1e-18)
        return false;
    const float w1 = static_cast<float>((r1 * c - r2 * b) / det), w2 = static_cast<float>((a * r2 - b * r1) / det);
    const float w0 = 1.0f - w1 - w2;
    static constexpr float SLACK = -1e-4f;
    if (w0 < SLACK || w1 < SLACK || w2 < SLACK)
        return false;
    out = {triangle, w0, w1, w2};
    return true;
}

// ---------------------------------------------------------------------------
// buildCharts — see the header. A triangle's chart: x along its corner 0 to
// 1, y the outward normal crossed with x. Across side k (corners k, k + 1)
// the neighbour has the same two corners the other way round, at its side
// twin; the turn and shift put this chart's ends of that side onto the
// neighbour's (a turn, not a mirror: both charts go round their outward
// normals the same way).
// ---------------------------------------------------------------------------
void Surface::buildCharts()
{
    charts.assign(triangles.size(), {});
    for (size_t t = 0; t < triangles.size(); t++)
    {
        const std::array<int, 3> &v = triangles[t];
        const glm::vec3 e1 = positions[v[1]] - positions[v[0]], e2 = positions[v[2]] - positions[v[0]];
        const float l1 = glm::length(e1);
        const glm::vec3 x = l1 > 0.0f ? e1 / l1 : glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 y = glm::cross(normal({static_cast<int>(t), 1.0f, 0.0f, 0.0f}), x);
        charts[t].corner = {Vec2{0.0f, 0.0f}, Vec2{l1, 0.0f}, Vec2{glm::dot(e2, x), glm::dot(e2, y)}};
    }
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
        {
            Chart &c = charts[t];
            c.turnCos[k] = 1.0f;
            c.turnSin[k] = 0.0f;
            c.shift[k] = {0.0f, 0.0f};
            c.twin[k] = -1;
            const int n = neighbours[t][k];
            if (n < 0)
                continue;
            const int a = triangles[t][k], b = triangles[t][(k + 1) % 3];
            int j = 0;
            while (j < 3 && !(triangles[n][j] == b && triangles[n][(j + 1) % 3] == a))
                j++;
            if (j == 3)
                continue;
            c.twin[k] = j;
            const Vec2 a0 = c.corner[k], a1 = c.corner[(k + 1) % 3];
            const Vec2 b0 = charts[n].corner[(j + 1) % 3], b1 = charts[n].corner[j]; // the same two corners there
            const float turn = std::atan2(b1.y - b0.y, b1.x - b0.x) - std::atan2(a1.y - a0.y, a1.x - a0.x);
            c.turnCos[k] = std::cos(turn);
            c.turnSin[k] = std::sin(turn);
            c.shift[k] = b0 - Vec2{c.turnCos[k] * a0.x - c.turnSin[k] * a0.y, c.turnSin[k] * a0.x + c.turnCos[k] * a0.y};
        }
}

Vec2 Surface::chartPoint(const Place &place) const
{
    const Chart &c = charts[place.triangle];
    return c.corner[1] * place.w1 + c.corner[2] * place.w2;
}

glm::vec3 Surface::chartPosition(int triangle, Vec2 point) const
{
    const Chart &c = charts[triangle];
    const Vec2 a = c.corner[1], b = c.corner[2];
    const float det = a.x * b.y - a.y * b.x;
    if (std::fabs(det) < 1e-12f)
        return positions[triangles[triangle][0]];
    const float w1 = (point.x * b.y - point.y * b.x) / det, w2 = (a.x * point.y - a.y * point.x) / det;
    return position({triangle, 1.0f - w1 - w2, w1, w2});
}

Vec2 Surface::chartDirection(int triangle, glm::vec3 direction) const
{
    const std::array<int, 3> &v = triangles[triangle];
    const glm::vec3 x = glm::normalize(positions[v[1]] - positions[v[0]]);
    const glm::vec3 y = glm::cross(normal({triangle, 1.0f, 0.0f, 0.0f}), x);
    return {glm::dot(direction, x), glm::dot(direction, y)};
}

glm::vec3 Surface::chartDirection3D(int triangle, Vec2 direction) const
{
    const std::array<int, 3> &v = triangles[triangle];
    const glm::vec3 x = glm::normalize(positions[v[1]] - positions[v[0]]);
    const glm::vec3 y = glm::cross(normal({triangle, 1.0f, 0.0f, 0.0f}), x);
    return x * direction.x + y * direction.y;
}

} // namespace mobius
