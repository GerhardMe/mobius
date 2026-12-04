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
// lights, a creature's parts.
// ---------------------------------------------------------------------------
struct SvgShape
{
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
        // Twice its area, signed: positive where its corners run from +x
        // towards +y (0 for an open one).
        float area2() const;
    };
    std::vector<Outline> outlines;

    // Loads path; false (and why, on stderr) where it cannot be read.
    bool load(const std::string &path, float rotation, float scale);
    // The closed outlines' corners (what a lattice fills).
    std::vector<std::vector<Vec2>> loops() const;
};

} // namespace mobius
