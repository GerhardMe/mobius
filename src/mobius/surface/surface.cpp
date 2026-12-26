#include "mobius/surface/surface.hpp"
#include "mobius/surface/surface_ray.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <map>
#include <tuple>
#include <fstream>
#include <set>
#include <sstream>
#include <glm/geometric.hpp>

namespace mobius
{
namespace
{
// A 2D vector in doubles, for the fill's chart (fillRegion's polygons).
struct Vector2
{
    double x, y;
};
Vector2 operator+(Vector2 a, Vector2 b) { return {a.x + b.x, a.y + b.y}; }
Vector2 operator-(Vector2 a, Vector2 b) { return {a.x - b.x, a.y - b.y}; }
Vector2 operator*(Vector2 a, double k) { return {a.x * k, a.y * k}; }
double dot(Vector2 a, Vector2 b) { return a.x * b.x + a.y * b.y; }
double cross(Vector2 a, Vector2 b) { return a.x * b.y - a.y * b.x; }
double norm(Vector2 a) { return std::sqrt(dot(a, a)); }
} // namespace

Surface::Surface() = default;
Surface::~Surface() = default;
Surface::Surface(Surface &&) noexcept = default;
Surface &Surface::operator=(Surface &&) noexcept = default;

// ---------------------------------------------------------------------------
// measureCurvature — totalCurvature (see the header): 2π for every vertex
// (π on an open edge), less every triangle's corner angles (in doubles).
// ---------------------------------------------------------------------------
void Surface::measureCurvature(const std::vector<uint8_t> &onEdge)
{
    totalCurvature = 0.0;
    for (size_t v = 0; v < positions.size(); v++)
        totalCurvature += onEdge[v] ? M_PI : 2.0 * M_PI;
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
// load — see the header. The OBJ read line by line: "v x y z", "vt u v",
// "f" with three corners (each "v", "v/t", "v/t/n" or "v//n", indices from
// 1, or negative: from the end). Then checked: every side in at most two
// triangles, and the triangles round each vertex one fan (joined side to
// side, round or from open edge to open edge); counted: V − E + F (V the
// vertices the triangles use), the loops of open edges. A file without UVs
// (or all of them zero) has none.
// ---------------------------------------------------------------------------
bool Surface::load(const std::string &path, float scale)
{
    loadedOk = false;
    this->scale = scale;
    positions.clear();
    triangles.clear();
    uvs.clear();
    seams.clear();
    neighbours.clear();
    charts.clear();
    totalCurvature = 0.0;
    eulerCharacteristic = boundaryLoops = 0;
    auto refuse = [&](const std::string &why) {
        fprintf(stderr, "Surface: cannot use %s: %s\n", path.c_str(), why.c_str());
        positions.clear();
        triangles.clear();
        uvs.clear();
        return false;
    };

    std::ifstream in(path);
    if (!in)
        return refuse("cannot open it");
    std::vector<Vec2> texture;
    std::vector<std::array<int, 3>> cornerUv; // per triangle, its corners' vt (−1: none)
    std::string line;
    int lineNumber = 0;
    while (std::getline(in, line))
    {
        lineNumber++;
        std::istringstream words(line);
        std::string kind;
        words >> kind;
        if (kind == "v")
        {
            double x = 0.0, y = 0.0, z = 0.0;
            words >> x >> y >> z;
            positions.push_back(glm::vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)) * scale);
        }
        else if (kind == "vt")
        {
            double u = 0.0, v = 0.0;
            words >> u >> v;
            texture.push_back({static_cast<float>(u), static_cast<float>(v)});
        }
        else if (kind == "f")
        {
            std::array<int, 3> t{}, uv{-1, -1, -1};
            std::string corner;
            int k = 0;
            while (words >> corner)
            {
                if (k == 3)
                    return refuse("not all of its faces are triangles (line " + std::to_string(lineNumber) + ")");
                const size_t slash = corner.find('/');
                auto index = [](const std::string &text, int count) {
                    const int i = std::stoi(text);
                    return i < 0 ? count + i : i - 1;
                };
                t[k] = index(corner.substr(0, slash), static_cast<int>(positions.size()));
                if (slash != std::string::npos)
                {
                    const size_t next = corner.find('/', slash + 1);
                    const std::string vt = corner.substr(slash + 1, next == std::string::npos ? std::string::npos : next - slash - 1);
                    if (!vt.empty())
                        uv[k] = index(vt, static_cast<int>(texture.size()));
                }
                k++;
            }
            if (k != 3)
                return refuse("not all of its faces are triangles (line " + std::to_string(lineNumber) + ")");
            for (int c : t)
                if (c < 0 || c >= static_cast<int>(positions.size()))
                    return refuse("a face names a vertex it does not have (line " + std::to_string(lineNumber) + ")");
            triangles.push_back(t);
            cornerUv.push_back(uv);
        }
    }
    if (triangles.empty())
        return refuse("it has no triangles");

    // Its UVs: every corner's, unless any is missing or all are zero.
    bool hasUvs = true, anyNonZero = false;
    for (const std::array<int, 3> &uv : cornerUv)
        for (int c : uv)
        {
            hasUvs = hasUvs && c >= 0 && c < static_cast<int>(texture.size());
            anyNonZero = anyNonZero || (hasUvs && (texture[c].x != 0.0f || texture[c].y != 0.0f));
        }
    if (hasUvs && anyNonZero)
        for (const std::array<int, 3> &uv : cornerUv)
            for (int c : uv)
                uvs.push_back(texture[c]);

    // Manifold: each side (either way round) in one or two triangles; the
    // triangles round each vertex one fan.
    std::map<std::pair<int, int>, int> sideCount;
    for (const std::array<int, 3> &t : triangles)
    {
        if (t[0] == t[1] || t[1] == t[2] || t[2] == t[0])
            return refuse("a triangle uses one vertex twice");
        for (int k = 0; k < 3; k++)
            if (++sideCount[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}] > 2)
                return refuse("an edge is in more than two triangles");
    }
    std::vector<std::vector<int>> around(positions.size());
    for (size_t f = 0; f < triangles.size(); f++)
        for (int v : triangles[f])
            around[v].push_back(static_cast<int>(f));
    std::vector<uint8_t> used(positions.size(), 0), onEdge(positions.size(), 0);
    for (size_t v = 0; v < positions.size(); v++)
    {
        if (around[v].empty())
            continue;
        used[v] = 1;
        // The triangles round v joined across the sides they share at v:
        // one group (walked from the first) if v is a fan.
        std::vector<char> reached(around[v].size(), 0);
        std::vector<size_t> stack = {0};
        reached[0] = 1;
        size_t count = 1;
        while (!stack.empty())
        {
            const std::array<int, 3> &a = triangles[around[v][stack.back()]];
            stack.pop_back();
            for (size_t j = 0; j < around[v].size(); j++)
            {
                if (reached[j])
                    continue;
                const std::array<int, 3> &b = triangles[around[v][j]];
                int shared = 0; // vertices besides v the two share
                for (int x : a)
                    for (int y : b)
                        shared += x == y && x != static_cast<int>(v);
                if (shared > 0)
                {
                    reached[j] = 1;
                    count++;
                    stack.push_back(j);
                }
            }
        }
        if (count != around[v].size())
            return refuse("its triangles round vertex " + std::to_string(v) + " are not one fan");
    }
    // V − E + F, and the open edges' loops (each open edge's ends joined:
    // a loop per group).
    int vertices = 0;
    for (uint8_t u : used)
        vertices += u;
    std::map<int, std::vector<int>> openNext;
    for (const auto &[side, count] : sideCount)
        if (count == 1)
        {
            onEdge[side.first] = onEdge[side.second] = 1;
            openNext[side.first].push_back(side.second);
            openNext[side.second].push_back(side.first);
        }
    eulerCharacteristic = vertices - static_cast<int>(sideCount.size()) + static_cast<int>(triangles.size());
    std::set<int> visited;
    for (const auto &[start, next] : openNext)
    {
        if (visited.count(start))
            continue;
        boundaryLoops++;
        std::vector<int> stack = {start};
        visited.insert(start);
        while (!stack.empty())
        {
            const int u = stack.back();
            stack.pop_back();
            for (int w : openNext[u])
                if (visited.insert(w).second)
                    stack.push_back(w);
        }
    }
    const char *uvSource = uvs.empty() ? "no UVs" : "UVs";
    buildUvGrid();
    findSeams();
    findNeighbours();
    buildCharts();
    measureCurvature(onEdge);
    printf("Surface: %s, %zu vertices, %zu triangles, Euler characteristic %d, %d boundary loop%s, %s\n",
           path.c_str(), positions.size(), triangles.size(), eulerCharacteristic, boundaryLoops,
           boundaryLoops == 1 ? "" : "s", uvSource);
    printf("Surface: total curvature %.4f, 2π × %d = %.4f\n", totalCurvature, eulerCharacteristic,
           2.0 * M_PI * eulerCharacteristic);
    loadedOk = true;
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
// walk, trace — see the header: `along` laid into the triangle's chart, and
// walked (walkSurfaceRay) its length, or to an open edge.
// ---------------------------------------------------------------------------
bool Surface::walk(const Place &from, glm::vec3 along, Place &out) const
{
    return trace(from, along, out, nullptr);
}

bool Surface::trace(const Place &from, glm::vec3 along, Place &out, glm::vec3 *arriving,
                    std::vector<Place> *path) const
{
    // No step (a corner at the object's own origin) stays put.
    const float length = glm::length(along);
    if (path)
        path->push_back(from);
    if (length <= AIM_CLOSE)
    {
        out = from;
        if (arriving)
            *arriving = glm::vec3(0.0f);
        if (path)
            path->push_back(from);
        return true;
    }
    int triangle = from.triangle;
    Vec2 point = chartPoint(from), way = chartDirection(triangle, along);
    const float l = way.length();
    if (l <= 0.0f)
    {
        out = from;
        if (arriving)
            *arriving = glm::vec3(0.0f);
        return false;
    }
    way = way * (1.0f / l);
    const float gone = walkSurfaceRay(*this, triangle, point, way, length,
                                      [&](int t, Vec2 at, Vec2, float sofar, float) {
                                          if (path && sofar > 0.0f)
                                              path->push_back(placeAt(t, at));
                                          return false;
                                      });
    out = placeAt(triangle, point);
    if (path)
        path->push_back(out);
    if (arriving)
        *arriving = glm::normalize(chartDirection3D(triangle, way));
    return gone >= length * (1.0f - 1e-5f);
}

// The place a point of a triangle's chart is (its corners' weights).
Surface::Place Surface::placeAt(int triangle, Vec2 point) const
{
    const Chart &c = charts[triangle];
    const Vec2 a = c.corner[1], b = c.corner[2];
    const float det = a.x * b.y - a.y * b.x;
    if (std::fabs(det) < 1e-12f)
        return {triangle, 1.0f, 0.0f, 0.0f};
    const float w1 = (point.x * b.y - point.y * b.x) / det, w2 = (a.x * point.y - a.y * point.x) / det;
    return {triangle, 1.0f - w1 - w2, w1, w2};
}

// ---------------------------------------------------------------------------
// aim — see the header. A guess is shot (walked with its path); each miss,
// the target less where the walk ended, laid along the triangle at from, is
// added to the way, which corrects it well while the surface bends little
// over the miss. The first guess is the straight line to the target laid
// along the triangle: on a surface curving gently against the way's length
// it lands in a few shots. Only a target it misses (a long way round
// curvature) is aimed at again from the triangles round from unfolded flat
// (unfold: the way to the target in that flat chart), made then (once per
// call, for all such targets).
// ---------------------------------------------------------------------------
void Surface::aim(const Place &from, const std::vector<Place> &targets, std::vector<glm::vec3> &ways,
                  std::vector<std::vector<Place>> *paths) const
{
    ways.assign(targets.size(), glm::vec3(0.0f));
    if (paths)
        paths->assign(targets.size(), {});
    const glm::vec3 n = normal(from);
    std::vector<Vec2> flat; // unfolded round from: made when a straight guess misses
    float far = 0.0f;
    for (const Place &to : targets)
        far = std::max(far, glm::length(position(to) - position(from)));

    for (size_t k = 0; k < targets.size(); k++)
    {
        const Place &to = targets[k];
        const glm::vec3 goal = position(to);
        // A target on top of from (as walk's corner at the origin): no way,
        // nothing to walk.
        if (glm::length(goal - position(from)) <= AIM_CLOSE)
        {
            if (paths)
                (*paths)[k] = {from, to};
            continue;
        }
        // Shoots from a guess, re-aiming after each miss; true if it landed.
        std::vector<Place> path;
        auto shoot = [&](glm::vec3 &way) {
            for (int tries = 0; tries < AIM_TRIES; tries++)
            {
                Place end;
                path.clear();
                trace(from, way, end, nullptr, &path);
                const glm::vec3 miss = goal - position(end);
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
            if (flat.empty())
                flat = unfold(from, 2.0f * far + 50.0f);
            const std::array<int, 3> &t = triangles[to.triangle];
            const Vec2 guess = flat[t[0]] * to.w0 + flat[t[1]] * to.w1 + flat[t[2]] * to.w2;
            if (guess.x < 1e29f)
            {
                way = chartDirection3D(from.triangle, guess);
                shoot(way);
            }
        }
        ways[k] = way;
        if (paths)
        {
            (*paths)[k] = path;
            (*paths)[k].push_back(to);
        }
    }
}

// ---------------------------------------------------------------------------
// unfold — see the header: from centre's triangle, each neighbour laid
// beside one already laid across their shared side (Surface::charts' turns
// and shifts), breadth first, out to reach; each vertex where the first
// triangle to reach it lays it, in centre's chart with centre at the
// origin; vertices not reached far off (1e30).
// ---------------------------------------------------------------------------
std::vector<Vec2> Surface::unfold(const Place &centre, float reach) const
{
    std::vector<Vec2> vertexAt(positions.size(), Vec2{1e30f, 1e30f});
    struct Laid
    {
        int triangle;
        Turn turn; // its chart into the centre's: turned, then moved by shift
        Vec2 shift;
    };
    const Chart &own = charts[centre.triangle];
    const Vec2 origin = own.corner[1] * centre.w1 + own.corner[2] * centre.w2;
    std::vector<Laid> queue = {{centre.triangle, Turn{}, origin * -1.0f}};
    std::vector<uint8_t> laid(triangles.size(), 0);
    laid[centre.triangle] = 1;
    for (size_t head = 0; head < queue.size(); head++)
    {
        const Laid u = queue[head];
        const Chart &chart = charts[u.triangle];
        auto place = [&](Vec2 q) { return u.turn.apply(q) + u.shift; };
        bool near = false;
        for (int k = 0; k < 3; k++)
        {
            const Vec2 at = place(chart.corner[k]);
            Vec2 &v = vertexAt[triangles[u.triangle][k]];
            if (v.x > 1e29f)
                v = at;
            near = near || at.length() <= reach;
        }
        if (!near)
            continue;
        for (int k = 0; k < 3; k++)
        {
            const int n = neighbours[u.triangle][k];
            if (n < 0 || chart.twin[k] < 0 || laid[n])
                continue;
            laid[n] = 1;
            // n's chart into this one: the side's shift taken off, its turn
            // (and mirror) undone; then on into the centre's.
            const Turn back = chart.turn(k).inverse();
            queue.push_back({n, u.turn.after(back), place(back.apply(chart.shift[k] * -1.0f))});
        }
    }
    return vertexAt;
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
                         std::vector<std::array<Place, 3>> &out) const
{
    if (boundary.size() < 3)
        return;
    // The chart: the triangles round centre unfolded flat into its own
    // (unfold), out past the boundary, and past the corners of the triangles
    // it touches: a shape far smaller than they are, laid across a side of
    // one, else lay in a triangle whose corners the chart did not reach.
    const glm::vec3 middle = position(centre);
    float far = 0.0f;
    for (const Place &p : boundary)
        far = std::max(far, glm::length(position(p) - middle));
    std::vector<Vector2> vertexAt;
    for (const Vec2 q : unfold(centre, 2.0f * far + 50.0f + 2.0f * longestSide))
        vertexAt.push_back(Vector2{q.x, q.y});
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
        reach += 2.0 * longestSide;
        // The way round the triangles go in the chart: the centre's own
        // triangle's (the mesh may be wound either way); one going the other
        // way is folded over there.
        const std::array<int, 3> &own = triangles[centre.triangle];
        const bool flipped =
            area2(chartOf(own[0]), chartOf(own[1]), chartOf(own[2])) < 0.0;
        // A triangle's area in the chart over its own (Surface::charts'),
        // the centre's triangle's the measure.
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
        // quarter or four times its size against the centre's triangle (a
        // far part of the surface laid over the region as slivers).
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
    std::vector<std::array<Place, 3>> fill;
    fillWith(vertexAt, fill);
    out.insert(out.end(), fill.begin(), fill.end());
}

// ---------------------------------------------------------------------------
// findSeams — see the header: each edge's two triangles (sideTwins), a seam
// where either end's UV differs between the two.
// ---------------------------------------------------------------------------
void Surface::findSeams()
{
    seams.clear();
    if (uvs.empty())
        return;
    auto differ = [](Vec2 p, Vec2 q) { return std::fabs(p.x - q.x) > 1e-6f || std::fabs(p.y - q.y) > 1e-6f; };
    auto uvOf = [&](int t, int vertex) {
        for (int c = 0; c < 3; c++)
            if (triangles[t][c] == vertex)
                return uvs[3 * t + c];
        return Vec2{0.0f, 0.0f};
    };
    for (const auto &[edge, pair] : sideTwins())
    {
        if (pair[1] < 0)
            continue; // an open edge
        const int t = pair[0] / 3, u = pair[1] / 3;
        if (differ(uvOf(t, edge.first), uvOf(u, edge.first)) || differ(uvOf(t, edge.second), uvOf(u, edge.second)))
            seams.push_back({edge.first, edge.second});
    }
}

// ---------------------------------------------------------------------------
// sideTwins — each edge (its vertices, lower first) and the two triangle
// sides on it (3 × triangle + side; the second −1 on an open edge).
// ---------------------------------------------------------------------------
std::map<std::pair<int, int>, std::array<int, 2>> Surface::sideTwins() const
{
    std::map<std::pair<int, int>, std::array<int, 2>> out;
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
        {
            const int a = triangles[t][k], b = triangles[t][(k + 1) % 3];
            const auto key = std::make_pair(std::min(a, b), std::max(a, b));
            auto found = out.find(key);
            if (found == out.end())
                out[key] = {static_cast<int>(3 * t) + k, -1};
            else
                found->second[1] = static_cast<int>(3 * t) + k;
        }
    return out;
}

// ---------------------------------------------------------------------------
// findNeighbours — see the header: each edge's two triangles each other's
// neighbour across it.
// ---------------------------------------------------------------------------
void Surface::findNeighbours()
{
    neighbours.assign(triangles.size(), {-1, -1, -1});
    for (const auto &[edge, pair] : sideTwins())
        if (pair[1] >= 0)
        {
            neighbours[pair[0] / 3][pair[0] % 3] = pair[1] / 3;
            neighbours[pair[1] / 3][pair[1] % 3] = pair[0] / 3;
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
// the neighbour has the same two corners at its side twin: the other way
// round where both triangles are wound alike (a turn: both charts go round
// their normals the same way), the same way round where they are not (a
// mirror, then a turn: across a one-sided surface's seam); the turn and
// shift put this chart's ends of that side onto the neighbour's, so the
// neighbour lies on the side's other side.
// ---------------------------------------------------------------------------
void Surface::buildCharts()
{
    charts.assign(triangles.size(), {});
    longestSide = 0.0f;
    for (size_t t = 0; t < triangles.size(); t++)
    {
        const std::array<int, 3> &v = triangles[t];
        const glm::vec3 e1 = positions[v[1]] - positions[v[0]], e2 = positions[v[2]] - positions[v[0]];
        const float l1 = glm::length(e1);
        const glm::vec3 x = l1 > 0.0f ? e1 / l1 : glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 y = glm::cross(normal({static_cast<int>(t), 1.0f, 0.0f, 0.0f}), x);
        charts[t].corner = {Vec2{0.0f, 0.0f}, Vec2{l1, 0.0f}, Vec2{glm::dot(e2, x), glm::dot(e2, y)}};
        longestSide = std::max({longestSide, l1, glm::length(e2), glm::length(e2 - e1)});
    }
    for (size_t t = 0; t < triangles.size(); t++)
        for (int k = 0; k < 3; k++)
        {
            Chart &c = charts[t];
            c.turnCos[k] = 1.0f;
            c.turnSin[k] = 0.0f;
            c.shift[k] = {0.0f, 0.0f};
            c.twin[k] = -1;
            c.mirror[k] = false;
            const int n = neighbours[t][k];
            if (n < 0)
                continue;
            const int a = triangles[t][k], b = triangles[t][(k + 1) % 3];
            int j = 0;
            bool mirror = false;
            for (; j < 3; j++)
            {
                const int p = triangles[n][j], q = triangles[n][(j + 1) % 3];
                if (p == b && q == a)
                    break;
                if (p == a && q == b)
                {
                    mirror = true;
                    break;
                }
            }
            if (j == 3)
                continue;
            c.twin[k] = j;
            c.mirror[k] = mirror;
            // This chart's ends of the side, mirrored first if so, and the
            // same two corners in the neighbour's chart.
            Vec2 a0 = c.corner[k], a1 = c.corner[(k + 1) % 3];
            if (mirror)
            {
                a0.y = -a0.y;
                a1.y = -a1.y;
            }
            const Vec2 b0 = charts[n].corner[mirror ? j : (j + 1) % 3], b1 = charts[n].corner[mirror ? (j + 1) % 3 : j];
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
