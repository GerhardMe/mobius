#pragma once
#include "mobius/particles/particle_shapes.hpp"
#include "mobius/particles/particle_space.hpp"
#include "mobius/particles/particle_world.hpp"
#include "mobius/shapes/triangulate.hpp"
#include <array>
#include <cstdint>
#include <glm/vec3.hpp>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// Skin — a body's drawing, moved where its particles are:
// its closed outlines (even-odd: holes kept) cut into triangles no side
// longer than the body's spacing (triangulate), so it bends as the body
// does, and each corner bound to the body's rest triangle it lies in (the
// nearest, for a corner outside them all: the outline lies beyond the
// outer particles), by its weights there. Each frame (pose) a corner is
// where those weights put it among its triangle's particles: on a surface,
// from the one weighed most, the way to the others weighed (in its chart),
// walked along the surface. A point (Bind) is bound and posed the same way
// (bindPoint, posePoint): a named point of the drawing, as an eye. Where
// the body breaks the skin tears: a triangle of it is kept only while the
// body's triangles its corners are bound to are whole (their three
// distances there) and in one piece (their particles of one body).
//
// Or bound to a chain (9c: a limb, Displaced's PlayerModel), a point of its
// part laid over one smooth curve through the chain's particles as
// Displaced lays a limb's skin: bound to its nearest spine segment (how far
// along it, clamped, so what lies before the root or past the tip hangs off
// the curve's ends) and its offset from the rest curve there (along it,
// across it to its left); posed on the curve through the particles now
// (cubic Hermite pieces, each joint's tangent halfway between its two
// segments', the root's the rest one turned as its parent triangle turned,
// or its first segment's; the last joint the one before and the last
// segment at its rest length, as Displaced's limbPose), and on the inside
// of a tight bend drawn in towards the curve (past FOLD_START of the way to
// the bend's centre, easing to at most FOLD_START + FOLD_EASE) so it never
// folds. On a surface the curve is laid in the chart of the segment's first
// particle (the others as the space sees them from it) and the point walked
// to from there.
// ---------------------------------------------------------------------------
struct Skin
{
    // A point's binding: three particles (world indices) and its weights
    // among them (summing to 1; some below 0 outside their triangle); or,
    // chain at least 0, the chain's segment, how far along it (u) and its
    // offset (local: along the rest curve, across it), its particle the
    // segment's two (weight 1 - u, u), its triangle -1.
    struct Bind
    {
        int triangle; // the body's (triangles)
        std::array<int, 3> particle;
        std::array<float, 3> weight;
        int chain = -1;
        int segment = 0;
        float u = 0.0f;
        Vec2 local = {0.0f, 0.0f};
    };
    Triangulation drawing; // the drawing's points, its triangles and outline loops
    std::vector<Bind> binds; // per point of the drawing
    // Per triangle of the drawing its piece: the element of the drawing it
    // came from (its loops cut apart from the others', even-odd among
    // themselves), numbered in drawing order from 0, so a host colours
    // each as drawn, the later over the earlier (a head's eyes on it).
    std::vector<int> piece;
    int pieces = 1;
    // Where the drawing's own points went: per loop given to makeSkin (a
    // jointed body's: per outline of its drawing, SvgShape::outlines, the
    // open ones too), per point of it, its point in drawing.points (and
    // binds); -1 throughout a loop left out (open; fewer than three
    // distinct points or no area, as triangulate leaves out; a part with
    // nothing to bind to). A point on the one before it (within a
    // millionth of the drawing's size) shares that one's. The points added
    // splitting sides have no entry. The indices change with the spacing
    // (the split points of one part and piece come before the next's): read
    // them here, never keep them from another build.
    std::vector<std::vector<int>> outlinePoint;

    // The body's triangles (world particle indices) and where their
    // corners are at rest, in the drawing's terms.
    std::vector<std::array<int, 3>> triangles;
    std::vector<std::array<Vec2, 3>> restTriangles;

    // A chain: its particles (world indices, root first, one per spine
    // point), its spine at rest (the drawing's terms), the triangle its root
    // turns with (in triangles; -1: none, its first segment's way), and its
    // hand where it has none (-1: the drawing mirrored in the space's charts,
    // as where it was laid with a mirrored frame).
    struct Chain
    {
        std::vector<int> particles;
        std::vector<Vec2> spine;
        int parent = -1;
        float hand = 1.0f;
    };
    std::vector<Chain> chains;
    static constexpr float FOLD_START = 0.5f, FOLD_EASE = 0.4f;

    // Where p (the drawing's terms) is bound: the body's triangle it lies
    // in, else the nearest; or along chain `chain`. A point of a game's own
    // (an edge's end) bound so is bound as a skin point there is (makeSkin:
    // a chain's part's points by bindToChain, the rest in triangles by the
    // same choice as bindPoint: on a side or corner several share, the
    // first in the body's order). A jointed body's: chain c its limb c
    // (JointedBody::limbs).
    Bind bindPoint(Vec2 p) const;
    Bind bindToChain(int chain, Vec2 p) const;
};

// The skin of a body: loops (the drawing's closed outlines, in the terms
// rest is in), body (its triangles, ParticleBody::triangles) and rest
// (each of body.particles' place in those terms: ParticleFill::rest or
// Scene::Made::rest); its triangles' sides at most `longest`. No loops: the
// outline of the body's own triangles (a lattice's). Empty (no binds)
// where the body has no triangles.
Skin makeSkin(const std::vector<std::vector<Vec2>> &loops, const ParticleBody &body, const std::vector<Vec2> &rest,
              float longest, const std::vector<int> &loopPiece = {});

// A skin over parts: each part's loops cut apart (even-odd within a part;
// parts overlapping, as SVG draws them), loopPart[k] loop k's part: -1
// bound in the body's triangles (body, rest as above; none: no such part),
// c at least 0 along chains[c]. loopPiece: each loop's piece (the element
// it came from: SvgShape::Outline::element; none: all one, cut by the
// even-odd rule), loops of one piece and part cut together.
Skin makeSkin(const std::vector<std::vector<Vec2>> &loops, const std::vector<int> &loopPart, const ParticleBody &body,
              const std::vector<Vec2> &rest, const std::vector<Skin::Chain> &chains, float longest,
              const std::vector<int> &loopPiece = {});

// The cubic Hermite piece from a to b leaving along unit ta, arriving along
// unit tb (each scaled by the chord) at u: the point, its first derivative
// and its signed curvature (+ turning left) (Displaced's LimbCurve::at): a
// chain's curve, a piece at a time.
Vec2 skinCurve(Vec2 a, Vec2 b, Vec2 ta, Vec2 tb, float u, Vec2 &d1, float &curvature);

// Where the skin is: per point of its drawing, its place on the space and
// in 3D; per triangle of it, whether it is kept (not torn).
struct SkinPose
{
    std::vector<SpacePoint> at;
    std::vector<glm::vec3> position;
    std::vector<char> kept;
};
void pose(const Skin &skin, const ParticleWorld &world, const ParticleSpace &space, SkinPose &out);
SpacePoint posePoint(const Skin &skin, const Skin::Bind &bind, const std::vector<ParticleWorld::Particle> &particles,
                     const ParticleSpace &space);

// How the skin lies at a posed point against its drawing: where the
// drawing's x axis points there (a unit vector in the chart of the posed
// point: on a surface, its tangent plane), and its hand (-1 where the
// drawing is mirrored in the chart: its y axis the x axis turned clockwise,
// not anticlockwise). apply(v): a vector v of the drawing (an edge's
// normal, a texture's axis) as it lies there, turned (and mirrored) with
// the skin, not stretched. Unmirrored, axis is (cos, sin) of the skin's
// turn there from rest.
struct SkinTurn
{
    Vec2 axis = {1.0f, 0.0f};
    float hand = 1.0f;
    Vec2 apply(Vec2 v) const { return {axis.x * v.x - axis.y * v.y * hand, axis.y * v.x + axis.x * v.y * hand}; }
};

// posePoint, and the skin's turn there (SkinTurn). Bound to a chain: the
// curve's tangent there against its rest tangent at the same place (u
// along the same segment), as Displaced's computeGeometry turns a limb
// point's normals; the fold guard, which moves a point across the curve,
// does not turn it. Bound in a triangle: the turn of that triangle of the
// body from rest (the rotation nearest the map taking its rest sides to
// its sides now: its stretch and shear left out). Either way measured in
// the chart the pose is laid in (the chain's segment's first particle's,
// the triangle's particle weighed most), then carried along the walk into
// the posed point's chart.
SpacePoint posePoint(const Skin &skin, const Skin::Bind &bind, const std::vector<ParticleWorld::Particle> &particles,
                     const ParticleSpace &space, SkinTurn &turn);

// ---------------------------------------------------------------------------
// SkinSheet — skins to draw solid (BodyDrawer::Look::skins),
// laid out as the GPU reads them: per triangle of a skin its three
// corners (each bound as Skin::Bind, to a triangle of its body) and its
// shape's number; the bodies' triangles the corners are bound to, each with
// its sides' rest lengths. Drawn, a corner is where its weights put it
// among its triangle's particles in 3D (the surface's chord: a spacing's
// worth of curve, under the lift); a skin's triangle is drawn while the
// body's triangles its corners are bound to are whole: their particles of
// one body, none gone, no side over TEAR times its rest (a crack opening;
// Skin's pose, which asks the world's distances, tears where any has
// broken). A corner bound to a chain (its triangle -1 - its record's place
// in `chains`): drawn on the chain's curve as Skin poses it, laid in the
// plane of the segment's first particle's triangle (the others' 3D offsets
// laid into it) rather than walked; whole while its particles are there.
// ---------------------------------------------------------------------------
struct SkinSheet
{
    struct Corner
    {
        int32_t particle[3]; // a chain's corner: its segment's two (and the second again)
        float weight[2]; // of particles 1 and 2 (0's: the rest)
        int32_t triangle; // in triangles; below 0: a chain's corner (see above)
    };
    struct Triangle
    {
        int32_t particle[3];
        float rest[3]; // its sides' lengths: 0 to 1, 1 to 2, 2 to 0
    };
    static_assert(sizeof(Corner) == 24 && sizeof(Triangle) == 24, "six 4-byte words each, as the GPU reads them");
    static constexpr float TEAR = 1.5f;
    std::vector<Corner> corners; // three a triangle of a skin
    // Per triangle of a skin (corners / 3): its shape's number (the low 16
    // bits) and its layer (the high: its piece, drawn a hair nearer the
    // eye for each, so the later of overlapping pieces shows).
    std::vector<int32_t> shapes;
    std::vector<Triangle> triangles;
    // The chains' words, as the GPU reads them (places in it counted from
    // its start). A chain: where its particles' list is, how many, its
    // parent triangle (in triangles; -1: none), its hand, its rest root
    // tangent (x, y), its parent's rest sides from its corner 0 to 1 and to
    // 2 (x, y each), its last segment's rest length, 0 (12 words); then its
    // particles. A chain's corner: its chain's place, its segment, u, its
    // offset along and across (Skin::Bind), 0 (6 words).
    std::vector<int32_t> chains;
    static constexpr int CHAIN_WORDS = 12, CHAIN_CORNER_WORDS = 6;
    // The skin words (its corners, its triangles, its shapes, its chains)
    // last sent into the FILLED buffer (after the selected bodies'
    // triangles' words), and the word offset they sit at (3*filledCount:
    // the selected bodies' triangles first), so the skin part is sent
    // only when the words change or the offset does.
    std::vector<int32_t> sent;
    int sentBase = -1;
    // A skin added, its pieces drawn as shape numbers shape, shape + 1, ...;
    // or each as pieceShape says (pieces of one colour one shape: no edge
    // drawn between them).
    void add(const Skin &skin, int shape);
    void add(const Skin &skin, const std::vector<int> &pieceShape);
    void clear()
    {
        corners.clear();
        shapes.clear();
        triangles.clear();
        chains.clear();
    }
};

} // namespace mobius
