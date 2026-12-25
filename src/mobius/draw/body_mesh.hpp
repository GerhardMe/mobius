#pragma once
#include "mobius/particles/particle_world.hpp"
#include <cstdint>
#include <glm/geometric.hpp>
#include <glm/vec3.hpp>
#include <vector>

namespace mobius
{
// A colour: r, g, b, a bytes.
struct Rgba
{
    uint8_t r, g, b, a;
};

// ---------------------------------------------------------------------------
// Camera3D — a perspective camera: where it is (eye) and its axes (right,
// up, and back, the way it looks away from), all unit length and at right
// angles; focal, how many pixels one unit of sideways offset at one unit
// of distance moves on screen; centre, the screen point straight ahead
// (image pixels, y down). Points closer than nearZ in front are cut off.
// ---------------------------------------------------------------------------
struct Camera3D
{
    glm::vec3 eye = glm::vec3(0.0f), right = glm::vec3(1.0f, 0.0f, 0.0f);
    glm::vec3 up = glm::vec3(0.0f, 1.0f, 0.0f), back = glm::vec3(0.0f, 0.0f, 1.0f);
    float focal = 1.0f;
    float centreX = 0.0f, centreY = 0.0f;
    float nearZ = 0.01f;

    // A point in the camera's space: x right, y up, z its distance ahead.
    glm::vec3 toView(glm::vec3 p) const
    {
        const glm::vec3 d = p - eye;
        return {glm::dot(d, right), glm::dot(d, up), -glm::dot(d, back)};
    }
};

// ---------------------------------------------------------------------------
// BodyLook — how meshBodies draws the bodies where their particles are, for
// a host's map view (Saddle's MapView, its Structure view): each particle a
// halo (over a wider disc and its triangles filled if its body is selected:
// its outline), each distance a ribbon in its body's line colour going to
// blood as it nears breaking, each particle's core in its body's colour
// going to blood with its worst angle, all lying in the surface. The look
// as Saddle's MapView draws (drawRibbon, drawDisc, stressed, lit).
// ---------------------------------------------------------------------------
struct BodyLook
{
    static constexpr float LAYER_LIFT = 0.3f;
    Camera3D cam;
    int sampling = 1;
    float lift = 0.0f, linePixels = 1.0f, dotPixels = 3.0f;
    Rgba blood{};
    float calm = 0.1f; // the share of the way to breaking that shows no stress (MapView: CALM)
    // A particle: a halo (its radius, haloShade as bright, dotCorners
    // round) and a core (coreShare of it, coreCorners round); a join
    // joinShare of the radius wide; raised bodyLift of the radius, the
    // layers layerStep of it apart (MapView: HALO_SHADE, BODY_LIFT).
    int dotCorners = 24, coreCorners = 16;
    float bodyLift = 0.5f, layerStep = 0.15f, haloShade = 0.4f, coreShare = 0.4f, joinShare = 0.22f;
    // Per body id: its joins' colour, its nodes' colour and its
    // outline's (alpha 0: none; selected: a disc outlineShare of the
    // radius wider, at least outlinePixels, under each halo).
    std::vector<Rgba> lineColour, nodeColour, outlineColour;
    float outlineShare = 0.3f, outlinePixels = 2.0f;
    // The selected bodies' triangles (particles, three a triangle),
    // filled in their halos' colour over the outline, so it shows only
    // round the edge, not in the gaps between halos.
    std::vector<int> filled;
    // Bodies drawn solid (their node colour of alpha 0: no halos, no
    // cores, no joins; its red and green then its shape's number, red low,
    // green high): each triangle written as a shape sample, its colour's
    // bytes its shape's number, its light (blue: ambient, and the rest by
    // how squarely the surface there faces the eye, either side) and 128
    // (alpha: a shape, as the laid shapes' samples are marked), for a host
    // that resolves shapes into fills and outlines after drawing them with
    // the surface (the demo's resolve pass). A body of particles: a disc of
    // each one's radius, a band along each distance as wide as its ends (a
    // lattice filled, a limb tapering, a circle one disc; where it broke,
    // what broke off apart); a shape: its drawing (Shape::drawing), each
    // piece the shape number pieceShapes gives it (per body id, per piece;
    // none: the node colour's), each a layer nearer than the one before
    // (LAYER_LIFT of solidLift more: a head's eyes over it). All raised
    // solidLift (units: one for all, not by each particle's radius as the
    // halos).
    std::vector<std::vector<int>> pieceShapes;
    // Drawn solid, a body's particles' radii scaled by this (per body id;
    // none: 1): a limb as wide as its drawing (its collision radius is
    // JointedBody::LIMB_THICKNESS of it).
    std::vector<float> solidScale;
    // Of the bodies drawn solid, those left out altogether (per body id, not
    // 0; none: all are drawn): what a host draws in another way, or knows to
    // be out of the picture, costs nothing.
    std::vector<char> hidden;
    // As their network (debug), a shape's pieces' colours (per body id, per
    // piece; none: the node colour), each filled DEBUG_FILL opaque.
    std::vector<std::vector<Rgba>> pieceColours;
    static constexpr float DEBUG_FILL = 0.45f;
    float solidLift = 1.0f;
    float ambient = 0.3f;
};

// A vertex of the bodies' triangles: a point and its colour's RGBA bytes
// (16 bytes).
struct BodyVertex
{
    float x, y, z;
    Rgba colour;
};

// ---------------------------------------------------------------------------
// meshBodies — the bodies' triangles, for a host's map view to draw from
// one vertex buffer (BodyLook: each selected body's outline and filled
// triangles, every halo, every join as a ribbon going to blood as it nears
// breaking, every core going to blood with its worst angle; the shapes in
// their halo shade with their outline, in pieces walked from their middle;
// discs' rims and ribbons' middles walked out along the surface, lifted
// towards the camera; the bodies drawn solid: their shape samples, last).
// Into out (cleared first).
// ---------------------------------------------------------------------------
void meshBodies(const ParticleWorld &world, const ParticleSpace &space, const BodyLook &look,
                std::vector<BodyVertex> &out);

} // namespace mobius
