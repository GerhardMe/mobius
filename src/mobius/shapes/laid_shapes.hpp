#pragma once
#include "mobius/shapes/svg_shape.hpp"
#include "mobius/surface/surface.hpp"
#include "mobius/surface/walls.hpp"
#include <array>
#include <string>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// LaidShapes — objects drawn as SVG laid on a surface as walls: what stands
// still (a ruin, a shrine, a triangle). From Displaced's svg_loader.cpp
// (the surface section of loadLevelFromMap).
//
// Each object stands at a place (its anchor: the SVG's origin) turned by
// its rotation there. Its outlines' corners are walked to from the anchor
// along their offsets turned into the anchor's frame (Surface::frame: x the
// map's +x, y its +y; Surface::walk); each side is the geodesic from its
// corner to the next (Surface::aim's paths); each closed loop is filled
// (Surface::fillRegion, its drawn area given), unless hollow (its solid
// outside it: round a wormhole's throat a loop encloses no one side). The
// sides are cut into walls by triangle (SurfaceWalls: what the particles
// bounce off), the fills into pieces by triangle (what the view paints).
// ---------------------------------------------------------------------------
struct LaidShapes
{
    struct Object
    {
        std::string file;
        Surface::Place place;
        SvgShape shape;
        // Per outline its corners on the surface (outline k's from
        // cornerStart[k] to cornerStart[k + 1]), and per corner the path
        // to the next corner of its outline (empty after an open one's
        // last).
        std::vector<size_t> cornerStart;
        std::vector<Surface::Place> corners;
        // Where the corners stand when the caller places them (every
        // outline's points in order, e.g. each located through the UV layout
        // where it lies on the map): used for corners instead of walking to
        // them from the anchor, which bends round any curvature between
        // (behind a wormhole's throat, a whole sector of a big object). Empty:
        // walked.
        std::vector<Surface::Place> given;
        std::vector<std::vector<Surface::Place>> sides;
        // Per outline its fill: triangles, each corner a place on the
        // triangle it lies on (none for an open or hollow one).
        std::vector<std::vector<std::array<Surface::Place, 3>>> fills;
        // The checks: how far off its true distance from the anchor (its
        // offset's length) the farthest-off corner lies along the surface,
        // and per closed outline its fill's area on the surface over its
        // drawn area (0 where not filled: hollow).
        float worstCorner = 0.0f;
        std::vector<float> fillRatio;
    };
    // A piece of a fill on one triangle: its corners as the triangle's
    // weights of corners 1 and 2, and the outline it fills (its number in
    // colours).
    struct Piece
    {
        Vec2 a, b, c;
        int shape;
    };

    std::vector<Object> objects;
    // Triangle t's pieces: pieces[pieceStart[t]] to pieces[pieceStart[t + 1]]
    // (pieceStart empty: none laid).
    std::vector<int> pieceStart;
    std::vector<Piece> pieces;
    // Each outline's colour, numbered from 1 in the objects' and their
    // outlines' order (0: none); walls carry the same numbers.
    std::vector<SvgShape::Colour> colours;

    // Adds an object (its SVG loaded, turned and scaled) at a place.
    bool add(const std::string &path, const std::string &file, const Surface::Place &place, float rotation,
             float scale);
    // Adds a drawing already loaded (turned and scaled as wanted: a frozen
    // shape body's, Scene), named `file`, at a place.
    void add(const SvgShape &shape, const std::string &file, const Surface::Place &place);
    // Lays every object on surface and files the walls into walls (with
    // walls already there kept); prints what each came to. cachePath, if
    // not empty: what laying works out is read from that file where it was
    // written from the same inputs (hash: layingHash's), else laid and the
    // file written (laid_cache.hpp).
    void lay(const Surface &surface, SurfaceWalls &walls, const std::string &cachePath = "", uint64_t hash = 0);
};

} // namespace mobius
