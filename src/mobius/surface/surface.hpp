#pragma once
#include <array>
#include <memory>
#include <string>
#include <vector>
#include <glm/vec3.hpp>
#include "mobius/core/vec2.hpp"

namespace geometrycentral::surface
{
class ManifoldSurfaceMesh;
}

namespace mobius
{
// ---------------------------------------------------------------------------
// Surface — the curved surface a level lies on (docs/CURVED_SPACE.md): a
// triangle mesh loaded from a file (OBJ, PLY or STL, read by
// geometry-central), each triangle flat, all the curvature at its vertices.
// It must be manifold (each edge in at most two triangles, one fan of them
// round each vertex) and all triangles: load refuses one that is not,
// saying why. Its vertex positions are scaled to level units; its UVs, one
// per triangle corner (the file's, or for a disk-like mesh without them
// its own flattening, parameterizeDisk), place the level's objects: a 2D
// point of the UV layout lands on the triangle holding it (locate). A
// level without a surface is flat, as levels always were.
//
// For now it only places the map's objects' anchors. geometry-central's mesh
// and geometry stay behind the pointer (surface.cpp), so its headers (and
// Eigen's) are compiled only there.
// ---------------------------------------------------------------------------
class Surface
{
public:
    Surface();
    ~Surface();
    Surface(Surface &&) noexcept;
    Surface &operator=(Surface &&) noexcept;

    // path: the mesh file; scale: level units per mesh unit. False, the
    // surface left empty and the reason on stderr, if the file cannot be
    // read or is not a manifold triangle mesh.
    bool load(const std::string &path, float scale);
    bool loaded() const { return mesh != nullptr; }

    // The mesh as plain arrays: the vertices' positions (level units), the
    // triangles (three vertex indices each, in the file's winding), and per
    // triangle corner its UV (triangle t's at 3t, 3t + 1, 3t + 2; empty where
    // the file has none).
    std::vector<glm::vec3> positions;
    std::vector<std::array<int, 3>> triangles;
    std::vector<Vec2> uvs;
    // A point on the surface: a triangle and where in it (its corners'
    // weights, summing to 1).
    struct Place
    {
        int triangle = -1;
        float w0 = 0.0f, w1 = 0.0f, w2 = 0.0f;
    };
    bool hasUvs() const { return !uvs.empty(); }
    // Each triangle's neighbours across its sides (side k from corner k to
    // k + 1; −1 across an open edge).
    std::vector<std::array<int, 3>> neighbours;
    // Each triangle laid flat in its own 2D coordinates (its chart: corner 0
    // at the origin, corner 1 along +x, corner 2 on the side its outward
    // normal turns +x to, true lengths), and how a point or direction there
    // goes into the neighbour across each side, the two laid flat side by
    // side: turned by (turnCos, turnSin), then moved by shift; twin, that
    // side's number in the neighbour. What the ray walker steps by.
    struct Chart
    {
        std::array<Vec2, 3> corner;
        std::array<float, 3> turnCos, turnSin;
        std::array<Vec2, 3> shift;
        std::array<int, 3> twin;
    };
    std::vector<Chart> charts;
    // A place's point in its triangle's chart, and back to level units in
    // 3D; a direction along a triangle (3D) in its chart, and back.
    Vec2 chartPoint(const Place &place) const;
    glm::vec3 chartPosition(int triangle, Vec2 point) const;
    Vec2 chartDirection(int triangle, glm::vec3 direction) const;
    glm::vec3 chartDirection3D(int triangle, Vec2 direction) const;
    // The UV layout's seams: edges (vertex pairs) where it is cut, its two
    // triangles giving a corner of it different UVs (the layout's islands
    // meet there on the surface, glued, apart in the layout).
    std::vector<std::array<int, 2>> seams;
    // The place a UV point lands on; false where it lands on none (it falls
    // between the UV layout's islands, or the surface has no UVs).
    bool locate(Vec2 uv, Place &out) const;
    // A place's position (level units), its triangle's outward normal, and
    // the way a direction in the UV layout runs on the surface there (along
    // the triangle, a unit vector; zero where the triangle's UVs are
    // degenerate).
    glm::vec3 position(const Place &place) const;
    glm::vec3 normal(const Place &place) const;
    glm::vec3 direction(const Place &place, Vec2 uvDirection) const;
    // The same point as a place on another triangle (its weights there),
    // where it lies on that triangle (on its edge too, within a hair, as a
    // point where two triangles meet does): false where it does not.
    bool placeIn(const Place &place, int triangle, Place &out) const;
    // Where a ray first meets the surface: from `from` along `direction`
    // (any length: the hit is from + along × direction), the nearest
    // triangle it crosses (either side facing) beyond `nearest` along it,
    // the place there and how far along (in direction's lengths: with a
    // camera's ray one unit ahead per unit of depth, the depth). False if
    // it meets none. Every triangle is tried (50k: about a millisecond
    // natively), as a view picks the point under a pointer once a frame.
    bool pick(glm::vec3 from, glm::vec3 direction, Place &at, float &along, float nearest = 0.0f) const;
    // A frame of unit vectors along the triangle at a place, for laying
    // things on it at true size: x the way the UV layout's +u runs there, y
    // at right angles to it, on the side −v runs (a map's +y, which runs
    // down the layout); without a layout, the world's +x laid onto the
    // triangle (frame in surface.cpp).
    void frame(const Place &place, glm::vec3 &x, glm::vec3 &y) const;
    // Walks from a place along the surface: a geodesic, straight on each
    // triangle and on across its edges as if the next lay flat beside it,
    // setting off `along` (a vector along the triangle there, level units:
    // its way and its length). The place it ends at; false where it ran
    // into an open edge first (out: where it stopped).
    bool walk(const Place &from, glm::vec3 along, Place &out) const;
    // Something standing on the surface and facing a way (the creature's
    // flag): its place, its heading (a unit vector along the triangle
    // there), and which way a map's turning goes round the surface's
    // outward normal (+1: from x towards y is counter-clockwise about it),
    // fixed where it stands first, so a turn cannot change direction at a
    // seam of the UV layout.
    struct Walker
    {
        Place place;
        glm::vec3 heading = glm::vec3(1.0f, 0.0f, 0.0f);
        float hand = 1.0f;
    };
    // A walker at a place, facing angle (radians, in the place's frame:
    // from the map's +x towards +y, as an object's rotation).
    Walker standAt(const Place &place, float angle) const;
    // Moves a walker by a step of its own: forward along its heading,
    // right square to it (towards where a turn of +90° faces), then turns
    // it by turn (radians, as angle). The step is a geodesic (as walk), and
    // the heading is carried along it, keeping its angle to the way the
    // step goes (as a geodesic carries a direction); so a loop walked
    // round curvature brings it back turned, though it never turned.
    void step(Walker &walker, float forward, float right, float turn) const;

    // From a place, the way to set off along the surface to reach each of
    // targets: per target a vector along the triangle at from (level
    // units: way and length) whose walk ends on it, and (paths, if given)
    // the points that walk passes (from, its crossings of the triangles'
    // edges, the target): the geodesic between them. Found by the log map
    // at from (geometry-central's vector heat method, its affine local
    // form: factorized once per surface, then a quick solve per log map;
    // less exact near from than the adaptive form, which refactorizes every
    // time, but the shooting makes up for it), each way then shot again
    // from where its walk missed, up to
    // AIM_TRIES times, until it lands within AIM_CLOSE of its length.
    void aim(const Place &from, const std::vector<Place> &targets, std::vector<glm::vec3> &ways,
             std::vector<std::vector<Place>> *paths) const;
    // The region a closed boundary (places in order round it, each side a
    // walk across the triangles, as aim's paths) encloses, as triangles on
    // the surface (each corner a place on the triangle it lies on, so it
    // takes that triangle's position and shading), appended to out. Worked out in the log
    // map's chart round centre (each vertex near it given its flat 2D
    // coordinates, linear across each triangle, so the boundary is a
    // polygon there): the polygon cut into triangles (ear clipping), each
    // clipped against the surface's triangles in the chart and the pieces
    // carried back onto them. Only the surface's triangles joined to the
    // boundary's through the region are used (spreading out from those it
    // crosses, to neighbours within reach of centre, the boundary's
    // farthest point and two edges more, and only from a triangle the
    // region covers some of), so a far part of the surface the chart
    // happens to lay over the region (round a horn or an ear) is left out;
    // centre should lie on the boundary or in it, so the chart need reach
    // only across it.
    // area: the region's area as drawn (0: unknown). Where the log map's
    // fill is off it by more than a tenth (on the surface, in 3D), or the
    // boundary crosses itself in it (folded over: on a coarse mesh even on
    // flat ground, a thin wall), it is filled again through the triangles
    // round centre unfolded flat (each laid beside its neighbour across
    // their shared side), and the one whose boundary does not cross itself
    // kept, else the one nearer the area: the log map
    // (geometry-central's vector heat method) folded loops up on the hump
    // map's ring of long thin triangles (a ruin's wall of area 314 laid out
    // as 3.8, its fill spilling far past it), where unfolding is exact; on
    // the cow's curves unfolding along different paths disagrees and
    // underfills, where the log map is right.
    void fillRegion(const Place &centre, const std::vector<Place> &boundary,
                    std::vector<std::array<Place, 3>> &out, float area = 0.0f) const;

    // V − E + F (2 for a closed surface like a sphere, 0 for one like a
    // torus), and how many loops of open edges it has (0: closed).
    int eulerCharacteristic = 0;
    int boundaryLoops = 0;
    // The curvature, added up: each vertex's angle defect (2π less its
    // triangles' angles there; π less them on an open edge, where it is how
    // far the edge turns), summed. It is 2π × eulerCharacteristic for any
    // mesh (Gauss–Bonnet), printed at load as a check that it was read right.
    double totalCurvature = 0.0;

private:
    struct Mesh; // geometry-central's mesh, its geometry and UVs
    std::unique_ptr<Mesh> mesh;
    float scale = 1.0f; // level units per mesh unit (geometry-central's lengths are the mesh's)
    static constexpr int AIM_TRIES = 6;
    static constexpr float AIM_CLOSE = 1e-4f;
    void measureCurvature(geometrycentral::surface::ManifoldSurfaceMesh &m);
    // The triangles by where their UVs lie: a grid of UV_GRID² cells over
    // the layout's box, each listing the triangles whose UV box reaches it
    // (cell c's from uvCellStart[c] to uvCellStart[c + 1] in uvCellList).
    static constexpr int UV_GRID = 128;
    Vec2 uvLo = {0.0f, 0.0f}, uvHi = {0.0f, 0.0f};
    std::vector<int> uvCellStart, uvCellList;
    void buildUvGrid();
    void findSeams();
    void findNeighbours();
    void buildCharts();
    // walk's trace; arriving, if given: the way it arrives at out (a unit
    // vector along out's triangle).
    bool trace(const Place &from, glm::vec3 along, Place &out, glm::vec3 *arriving) const;
    int uvCell(Vec2 uv, int axis) const;
};

} // namespace mobius
