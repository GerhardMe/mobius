#pragma once
#include "mobius/particles/jointed_body.hpp"
#include "mobius/particles/particle_shapes.hpp"
#include "mobius/particles/particle_space.hpp"
#include "mobius/shapes/laid_shapes.hpp"
#include "mobius/shapes/svg_shape.hpp"
#include "mobius/surface/surface.hpp"
#include "mobius/surface/walls.hpp"
#include <glm/vec3.hpp>
#include <memory>
#include <string>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// Scene — a surface and bodies on it, from a scene file (JSON):
//
//   {
//     "surface": "hump.obj", "scale": 1.0,
//     "duration": 8, "moments": [0, 1.5, 3, 4.5, 6, 8],
//     "bodies": [
//       { "name": "over the hump", "shape": "lattice", "columns": 7, "rows": 7,
//         "spacing": 4, "at": [311, 69, 375], "towards": [-1, 0, 0],
//         "speed": 30, "material": "rigid" },
//       { "name": "crate", "place": [330, 300], "rotation": 0.3, ... }
//     ]
//   }
//
// The surface: a mesh in the surfaces folder (scale: units per mesh unit). A
// body: a lattice (columns × rows, spacing apart), a ball (radius, ring
// particles round a centre) or a chain (count, spacing apart), made at the
// place on the surface nearest the 3D point `at`, laid out along `towards`
// (its rows, the chain) as the surface there sees that way, and set moving
// that way at `speed`. Or, on a surface with a UV layout and the scene a
// "map": [width, height] (Displaced's map size), made at "place": [x, y],
// a point of the map (its UV x / width, 1 − y / height, as Displaced lays
// a map's objects), laid out along "rotation" (radians, from the map's +x
// towards its +y there, as an object's rotation in Displaced). A body with
// "file" (an SVG in the objects folder beside the surfaces', "scale" its size) is that drawing
// filled with particles (addParticleFill), "spacing" apart, drawn as any
// body is (its particles and their joins); a drawing whose parts have
// spines a jointed body (JointedBody: its rigid parts so filled, its limbs
// as the drawing says).
//
// "objects": drawings laid on the surface as walls (LaidShapes), each
// { "file": "ruin.svg", "place": [x, y], "rotation": 0, "scale": 1 }.
//
// A body's material: its stiffness, "material": "rigid", "soft" or "softer"
// (or "distanceCompliance", "angleCompliance" given); its strength,
// "strength": "brittle", "strong" (the default), "tough" or "unbreakable" (or
// "breakStretch", a share of a distance, and "breakBend", degrees, given:
// where its joins break, ParticleWorld's breaking); its structure,
// "structure": "triangle" (the default), "square", "irregular" or "fitted" (a filled
// body's joins); "drag" (1/s, default 0) and "particleMass" (default 1).
// "material": "brittle" is rigid and brittle (as it was before strengths).
//
// A shape body (a pose: ParticleWorld::Shape): "structure": "shape" on a drawing ("file")
// or an outline shape ("shape": "triangle", "square", "rectangle",
// "circle"), as
//   { "name": "crate", "file": "crate.svg", "structure": "shape", "place": [x, y] }
//   { "name": "wedge", "shape": "triangle", "size": 60, "structure": "shape",
//     "at": [x, y, z], "towards": [1, 0, 0], "speed": 20 }
// is not filled: its outline's corners are its particles (a long outline
// simplified to within "tolerance", default 1 unit), its sides solid
// edges, held rigid (stiffness as "material" says; it never breaks:
// strength is ignored), its corners as round as "particleRadius" (default
// half the spacing); a circle (not an oval) one particle as large as it.
// It weighs "mass" (the whole), or what the same shape filled with
// particles "spacing" apart of "particleMass" would. With "frozen": 1 it is
// no body but walls in its drawing, laid as "objects" are (LaidShapes;
// laidBodies keeps it to be saved): the static scenery, from the same
// drawing.
// "solids": 3D things moving through the surface (ParticleWorld::Solid),
// in level units, each
//   { "name": "ball", "shape": "sphere", "radius": 20, "at": [x, y, z],
//     "velocity": [vx, vy, vz] }
//   { "name": "crate", "shape": "box", "size": [40, 20, 60], "radius": 1,
//     "at": [x, y, z], "turn": [ax, ay, az], "spin": [sx, sy, sz] }
//   { "name": "rod", "shape": "capsule", "length": 60, "radius": 6, ... }
//   { "name": "gem", "shape": "diamond", "size": [40, 80, 40], ... }
// (a box's size across each of its axes, tip to tip a diamond's, rounded
// by radius (default 0); a
// capsule's length between its ends' middles, along its own x; turn and
// spin a turn's axis times its angle (radians) or rate (rad/s); "swing":
// [x, y, z] and "period": s, back and forth that far either way); put in a
// world by populate, saved as written.
// duration and moments: how long the checks run it (s), and when they draw
// it.
// ---------------------------------------------------------------------------
struct Scene
{
    struct BodySpec
    {
        std::string name, shape = "lattice", file;
        int columns = 7, rows = 7, count = 12;
        float spacing = 4.0f, radius = 8.0f, speed = 0.0f, scale = 1.0f;
        glm::vec3 at = glm::vec3(0.0f), towards = glm::vec3(1.0f, 0.0f, 0.0f);
        bool placed = false; // at a point of the map (place, rotation), not at a 3D point
        Vec2 place = {0.0f, 0.0f};
        float rotation = 0.0f;
        ParticleMaterial material;
        // Where it starts on the surface and the way it is laid out and
        // set moving (unit length, in start's chart): found at load.
        SpacePoint start{0, {0.0f, 0.0f}};
        Vec2 way = {1.0f, 0.0f};
        Surface::Place place3; // start as a place (for an SVG body's frame)
        SvgShape svg;          // a file's drawing, turned by rotation and scaled
        // An outline shape ("shape": "square", "rectangle" (2:1), "circle",
        // "triangle"; "size" across, "height" along its other way if given:
        // a square drawn as a rectangle, a circle as an oval, a triangle
        // filling that box, point first; without, even-sided, a triangle
        // round its middle) is filled in its structure (an older file's
        // "simple": 1, made rigid, unbreakable and fitted).
        float size = SIMPLE_SIZE, height = 0.0f;
        // A shape body's (see above): its outline's tolerance, its mass (0:
        // as filled).
        float tolerance = 1.0f, mass = 0.0f;
        bool shapeBody() const { return material.structure == Structure::Shape && (!file.empty() || outlined()); }
        // Its drawing as one to lay (frozen): the file's, or the outline
        // shape's, turned by rotation.
        SvgShape drawing() const;
        // A drawing moved so its middle is at the start (a dropped one's:
        // "centred"); a body frozen into walls when loaded ("frozen": what a
        // saved map's frozen shapes are).
        bool centred = false, frozen = false;
        // Its outlines round its start, in its frame's terms (as a drawing's
        // points): a drawing's, or an outline shape's (a circle of
        // CIRCLE_CORNERS), turned by rotation.
        std::vector<std::vector<Vec2>> outlines() const;
        bool outlined() const { return isOutline(shape) && file.empty(); }
    };
    static bool isOutline(const std::string &shape)
    {
        return shape == "square" || shape == "rectangle" || shape == "circle" || shape == "triangle";
    }
    static constexpr float SIMPLE_SIZE = 24.0f;
    static constexpr int CIRCLE_CORNERS = 32;
    // The bodies made in a world: per body its particles and the spec it
    // was made from (to copy it, save it, colour it).
    struct Made
    {
        std::vector<ParticleBody> bodies;
        std::vector<std::shared_ptr<const BodySpec>> specs;
        // Per body, a jointed one's limbs and skin (its drawing has spines:
        // its ParticleBody the rigid parts'); null for any other.
        std::vector<std::shared_ptr<const JointedBody>> jointed;
        // Per body, each particle's place as made: its offset from the
        // body's start in the surface's frame there (restOf), to find where
        // the body has moved to (placedSpec).
        std::vector<std::vector<Vec2>> rest;
    };

    std::string surfaceFile;
    float scale = 1.0f;
    Vec2 mapSize = {0.0f, 0.0f}; // "map": 0 where the scene gives none
    float duration = 8.0f;
    std::vector<float> moments = {0.0f, 1.5f, 3.0f, 4.5f, 6.0f, 8.0f};
    std::vector<BodySpec> bodies;
    std::vector<ParticleWorld::Solid> solids;
    std::vector<std::string> solidNames;
    std::string solidsText; // the scene file's "solids", as written (saved as they were)

    Surface surface;
    SurfaceWalls walls;
    LaidShapes laid; // the objects, laid at load
    std::unique_ptr<SurfaceParticleSpace> space;
    std::string objectsDir; // the drawings' folder (beside the surfaces')
    std::string surfacesDir;
    std::string objectsText; // the scene file's "objects", as written (saved as they were)

    // Bodies frozen into walls where they lay (part of the map: kept
    // when the scene starts again): what each was, its triangles and its
    // outline (where its particles were, drawn solid), and its walls (the
    // outline walked along the surface, filed by triangle). The walls the
    // scene was loaded with, apart: the walls are those and the frozen ones'.
    struct Frozen
    {
        std::shared_ptr<const BodySpec> spec;
        std::vector<std::array<SpacePoint, 3>> triangles;
        std::vector<int> elements; // per triangle, a drawn shape's element (its colour; none: empty)
        std::vector<std::vector<SpacePoint>> outline;
        std::vector<std::pair<int, SurfaceWalls::Wall>> walls;
    };
    std::vector<Frozen> frozen;
    // Frozen shape bodies laid as walls (in laid, after the objects): kept
    // to be saved.
    std::vector<BodySpec> laidBodies;
    std::vector<std::vector<SurfaceWalls::Wall>> loadedWalls;
    // Freezes a body of world (made with spec) where it lies: its
    // outline (the edges of its triangles that only one has; a shape's
    // drawing's pieces' outlines, as drawn, or without one its corners) as walls; the caller removes the body. Unfreeze: a frozen one's walls taken away.
    void freeze(const ParticleWorld &world, const ParticleBody &body, std::shared_ptr<const BodySpec> spec);
    // The same for a spec alone (a saved map's frozen shape): made in a
    // world of its own, frozen there.
    void freeze(std::shared_ptr<const BodySpec> spec);
    void unfreeze(size_t index);
    void fileWalls();
    void freezeOutline(Frozen f);

    // Reads a scene file, loads its surface (from surfacesDir; drawings
    // from the objects folder beside it), finds where its bodies start and
    // lays its objects; false (and why, on stderr) if any fails (a place off
    // the surface's UV layout, a drawing that cannot be read).
    bool load(const std::string &path, const std::string &surfacesDir);
    // The same from a scene's text (path: for its laying cache).
    bool loadText(const std::string &text, const std::string &path, const std::string &surfacesDir);
    // A new map's scale for a surface: about MAP_SIZE across (the wormhole's
    // sheets are 800); 0 if it cannot be loaded.
    static constexpr float MAP_SIZE = 800.0f;
    static float fitScale(const std::string &surfacePath);
    // A new, empty map on surfaceFile (in surfacesDir), scaled by fitScale
    // (path: for its laying cache).
    bool loadNew(const std::string &surfaceFile, const std::string &path, const std::string &surfacesDir);

    // The scene as it stands, as a scene file: its surface, objects and
    // settings as loaded, its frozen shapes, and every body that is whole
    // where it is now (placedSpec; still); broken counts those left out (a
    // broken body is not one spec any more).
    std::string save(const ParticleWorld &world, const Made &made, int &broken) const;
    // Each particle of body's offset from spec's start in the surface's
    // frame there (a body just made).
    std::vector<Vec2> restOf(const ParticleWorld &world, const ParticleBody &body, const BodySpec &spec) const;
    // spec moved to where body is now: the nearest surface point to its
    // particles' middle, the turn that best lays its rest offsets onto where
    // its particles are (least squares), its start put where that places it.
    bool placedSpec(const ParticleWorld &world, const ParticleBody &body, const BodySpec &spec,
                    const std::vector<Vec2> &rest, BodySpec &out) const;
    // A drawing's spec's svg loaded: turned, scaled, centred if it is.
    bool loadDrawing(BodySpec &spec) const;
    // A chart point as a place (corner weights).
    Surface::Place placeAt(SpacePoint p) const;

    // The place on the surface nearest a 3D point, as a point in its
    // triangle's chart; and a 3D way there as the chart sees it (laid onto
    // the triangle's plane, unit length).
    SpacePoint nearest(glm::vec3 at) const;
    Vec2 chartWay(int triangle, glm::vec3 way) const;

    // Adds a body to world as spec says (made, set moving, breaking as its
    // strength says); its particles. A drawing with spines is a jointed body
    // (JointedBody, into jointed if given; its rigid parts' particles
    // returned, the limbs their own bodies, at rest). populate: all of them,
    // in order, and the solids.
    ParticleBody add(ParticleWorld &world, const BodySpec &spec, std::shared_ptr<const JointedBody> *jointed = nullptr) const;
    Made populate(ParticleWorld &world) const;
    // Adds a body as add does, kept in made with its spec.
    void addTo(ParticleWorld &world, std::shared_ptr<const BodySpec> spec, Made &made) const;

    // A material's parts by name, into out; false for another name.
    // Stiffness: "rigid" (stiff as the surface allows), "soft", "softer".
    // Strength (where its joins break: a distance's stretch, an angle's
    // bend): "brittle" (0.4%, 3°: it breaks where space bends and under
    // blows), "strong" (STRONG_*: held through the wormhole's throat and
    // over its hump), "tough" (TOUGH_*). Structure: "triangle", "square",
    // "irregular".
    static constexpr float BRITTLE_STRETCH = 0.004f, BRITTLE_BEND = 0.0524f; // 0.4% (squash 1.2%), 3°
    static constexpr float STRONG_STRETCH = 0.04f, STRONG_BEND = 0.2094f;   // 4%, 12°
    static constexpr float TOUGH_STRETCH = 0.1f, TOUGH_BEND = 0.5236f;      // 10%, 30°
    // What a break costs each (fracture energy, per join; a particle's mass
    // is 1, so 300 is what one at ~25 units/s has): a brittle 7 × 7 lattice
    // sent into the throat at 25 units/s cracks and is slowed through it at
    // 200, stopped and thrown back at 800.
    static constexpr float BRITTLE_ENERGY = 300.0f, STRONG_ENERGY = 1000.0f, TOUGH_ENERGY = 3000.0f;
    static bool stiffness(const std::string &name, ParticleMaterial &out);
    static bool strength(const std::string &name, ParticleMaterial &out);
    static bool structure(const std::string &name, ParticleMaterial &out);
    // A dropped body's material: those parts, as a scene's body (no drag,
    // mass 1, particles half the spacing across).
    static ParticleMaterial dropMaterial(const std::string &stiffnessName, const std::string &strengthName,
                                         const std::string &structureName);
    // A body to put on the map (the sandbox): `shape` an outline shape or
    // "chain" (its length size × 2), `size` across, spacing 4, its middle at
    // a place on the surface, laid out turned by rotation from the
    // surface's frame there, of the material given.
    bool dropSpec(const std::string &shape, const Surface::Place &at, float rotation, float size, float height,
                  const ParticleMaterial &material, BodySpec &out) const;
    // What a static shape is laid out in before it is frozen into walls
    // (and an older file's simple shape made of): rigid, unbreakable,
    // fitted.
    static ParticleMaterial simpleMaterial();
    // A copy of a spec made at another place (as dropSpec places one: the
    // surface's frame there turned by its rotation), still; false if it
    // cannot be (never, for now).
    bool respec(const BodySpec &from, const Surface::Place &at, BodySpec &out) const;

private:
    // A map point's place on the surface; false (saying so, for what) where
    // it is off the UV layout or the scene has no map size.
    bool placeOf(Vec2 point, const std::string &what, Surface::Place &out) const;
};

} // namespace mobius
