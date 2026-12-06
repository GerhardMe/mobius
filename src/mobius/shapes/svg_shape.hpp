#pragma once
#include "mobius/core/vec2.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// SvgShape — an object drawn as SVG (an objects folder beside the surfaces'), its shapes as
// outlines: polygons, polylines, lines, rects, circles and ellipses (64
// corners), paths of straight lines (M, L, H, V, Z; curves are not read),
// inside groups too. Each outline: its corners (turned by rotation and
// scaled round the drawing's origin, which is the object's anchor), closed
// or not, its colour (the stroke, else the fill, from a group where the
// shape has none) and whether it is hollow (data-hollow: its solid is
// outside it, as a cave's outline). From Displaced's svg_loader.cpp
// (loadSvgObject), without what only the game uses: textures, bumps, fog,
// lights.
//
// A jointed body's (docs/DESIGN.md, "Jointed bodies"), as Displaced reads its creature:
// its parts (<g data-part="name">: each outline the part of the nearest
// such group round it; part 0 what lies in none), a part's backbone
// (data-spine="x,y x,y ...", root first: a soft part, a limb) and how the
// limb behaves (data-limb-*: Limb); named points (an element with
// data-anchor="name": its corners' middle, not an outline).
//
// How it is numbered (docs/DESIGN.md, "Jointed bodies: what is numbered"),
// from the file alone, kept so from now on (load's rotation and scale move
// the points, never the numbers): parts[0] is "no part", then each
// data-part group numbered from 1 in document order, depth first; an
// outline is its nearest enclosing group's (Outline::part). outlines in
// document order, an element's subpaths in path order; Outline::element
// counts the shape elements (path, rect, circle, ellipse, polygon,
// polyline, line; not anchors) in document order, one that gives no
// outline still counted.
// An outline's points are the file's, in its order, turned and scaled: a
// point within 1e-4 of the one before dropped, a closed outline's last
// dropped where it is on its first, never resampled (a circle or ellipse
// 64, a rect 4). anchors in document order (an anchor element with no
// points left out); names are not checked to be unique: anchor(name).
// ---------------------------------------------------------------------------
struct SvgShape
{
    // A limb's physics (Displaced's LimbParams, data-limb-*): how far each
    // joint bends either way from the spine's shape (bend, radians), its
    // joints' springs (Hz, root to tip: data-limb-stiffness, one value or
    // two) and their damping ratio, its drag (1/s) and its density (mass
    // per unit area of its segments' capsules).
    struct Limb
    {
        float bend = 1.1f, rootHertz = 2.0f, tipHertz = 2.0f, springDamping = 0.3f, drag = 3.0f, density = 0.3f;
    };
    struct Part
    {
        std::string name;
        std::vector<Vec2> spine; // empty: rigid
        Limb limb;
    };
    struct Anchor
    {
        std::string name;
        Vec2 at;
    };
    std::vector<Part> parts; // [0]: what lies in no part
    std::vector<Anchor> anchors;
    struct Colour
    {
        uint8_t r = 255, g = 255, b = 255;
    };
    struct Outline
    {
        std::vector<Vec2> points;
        bool closed = false;
        bool hollow = false;
        Colour colour;
        int part = 0;
        // The element it came from (in drawing order: a path's loops share
        // one, its holes cut by the even-odd rule) and its data-texture
        // (inherited; a game's, as Displaced's skins: "" where none).
        int element = 0;
        std::string texture;
        // Twice its area, signed: positive where its corners run from +x
        // towards +y (0 for an open one).
        float area2() const;
    };
    std::vector<Outline> outlines;

    // Loads path; false (and why, on stderr) where it cannot be read.
    bool load(const std::string &path, float rotation, float scale);
    // The closed outlines' corners (what a lattice fills).
    std::vector<std::vector<Vec2>> loops() const;
    // Whether any part has a spine (a jointed body: JointedBody).
    bool jointed() const;
    // The first anchor of that name (its index in anchors, and in a jointed
    // body's: JointedBody::anchors); -1 where there is none. Names are not
    // checked to be unique.
    int anchor(const std::string &name) const;
};

} // namespace mobius
