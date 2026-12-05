#pragma once
#include "mobius/particles/skin.hpp"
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
// BodyDrawer — the bodies drawn where their particles are, on the GPU (the
// physics there: GpuPhysics), for a host's map view (Saddle's MapView, its Structure view): each particle
// a halo (over a wider disc and its triangles filled if its body is
// selected: its outline), each
// distance a ribbon in its body's line colour going to blood as it nears
// breaking, each particle's core in its body's colour going to blood with
// its worst angle, all lying in the surface; the triangles written into a vertex buffer
// (a vertex: x, y, z floats, then the colour's RGBA bytes) that the host
// draws, so nothing is read back for the picture. The look as Saddle's
// MapView draws on the CPU (drawRibbon, drawDisc, stressed, lit).
// ---------------------------------------------------------------------------
struct BodyDrawer
{
    static constexpr float LAYER_LIFT = 0.3f;
    struct Look
    {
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
        // Bodies drawn solid (docs/PLAN.md, 9b): their skins (SkinSheet;
        // none: null), each triangle of one written as a shape sample: its
        // colour's bytes its shape's number (red low, green high), its
        // light (blue: ambient, and the rest by how squarely the surface
        // there faces the eye, either side) and 128 (alpha: a shape, as the
        // laid shapes' samples are marked), raised as the halos are; for a
        // host that resolves shapes into fills and outlines (the demo's
        // resolve pass) after drawing them with the surface. A body drawn
        // solid is not drawn as its network: its node colour's alpha 0 (no
        // halos, no cores; its red and green then its shape's number) and
        // its line colour's (no joins). Where it has broken it is drawn as
        // its skin and discs: each of its particles that touches a torn
        // triangle of the skin's body, or no whole one (a crumb), a disc
        // (discShare of its radius: past 1/√3 of the spacing at a spacing
        // twice the radius, so a piece's discs close up; at least the
        // halo's size) in the same shape, so torn edges are round and what
        // broke off stays, as the network showed it.
        const SkinSheet *skins = nullptr;
        float discShare = 1.2f;
        // How far the shape samples are raised (units: one for all, not by
        // each particle's radius as the halos, so a skin's pieces keep
        // their layers' order however thick the limbs under them), each
        // layer of a skin LAYER_LIFT of it more (its limbs laid in their
        // own segments' planes part by a tenth of a unit on a curve).
        float solidLift = 1.0f;
        float ambient = 0.3f;
    };
    virtual ~BodyDrawer() = default;
    // The triangles written: their buffer (an OpenGL buffer name; 0 on
    // WebGPU: GpuPhysics::gpuDevice's buffer(BODY_VERTICES)) and how many
    // vertices, the shape samples last where look.skins is given: 3 a
    // triangle of the skins (look.skins->shapes.size() of them), then 3 ×
    // dotCorners a particle (its disc), those not drawn (torn, behind the
    // camera, no disc) empty: all at 0; false if it cannot (draw on the
    // CPU: meshBodies).
    virtual bool drawBodies(const Look &look, unsigned &buffer, int &vertices) = 0;
    // How many of those are shape samples (the last).
    static int solidVertices(const Look &look, size_t particles)
    {
        return look.skins ? static_cast<int>(3 * look.skins->shapes.size() + 3 * look.dotCorners * particles) : 0;
    }
};

} // namespace mobius
