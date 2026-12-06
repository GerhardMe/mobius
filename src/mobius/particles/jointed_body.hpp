#pragma once
#include "mobius/particles/particle_shapes.hpp"
#include "mobius/particles/skin.hpp"
#include "mobius/shapes/svg_shape.hpp"
#include <string>
#include <utility>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// JointedBody — a body of rigid parts and soft limbs from a drawing that
// says which is which (SvgShape's parts, spines, limbs and anchors:
// docs/DESIGN.md, "Jointed bodies"), as Displaced builds its creature from player.svg (its
// ParticlePhysics::build, addLimb, PlayerModel::load), without what is its
// game's (the head's core meeting the walls, walking, swimming, the hands).
//
// The rigid parts (every part without a spine, part 0 too): one body, a
// lattice filling all their outlines (any of them: overlapping parts, as a
// head and its eyes), its particles of category RIGID. A limb (a part with
// a spine): a body of its own (never meeting itself), a particle at each
// spine point, its radius its segment's (LIMB_THICKNESS of the nearest of
// the part's outline beside the segment, at least MIN_LIMB_RADIUS), its
// mass its segment's capsule's (the limb's density); distances between
// neighbours, the root held fast to the rigid part's three particles
// nearest it; at each joint an ideal angle (at the root between the rigid
// particle farthest from it, for leverage, and the first segment), its
// spring the limb's Hz (graded root to tip) on the turning inertia of the
// segments there (each about its middle, the two in series), damped at its
// ratio, bending at most `bend` either way. Its base (its segments from
// the root while each lies within BASE_GAP of the rigid outlines beyond
// its radius) does not meet the rigid part (its root, held fast to it,
// meets only the walls), nor does any other of its
// particles that lies on one of the rigid part's at rest; two limbs that
// lie on each other at rest (beyond their roots) never meet. One skin over it all (Skin:
// the rigid parts bound in the lattice, each limb's along its chain, its
// root turning with the lattice), and the anchors bound as points of it.
//
// How it is numbered (docs/DESIGN.md, "Jointed bodies: what is numbered"),
// from the drawing alone, kept so from now on: limbs[i] is the i-th part
// with a spine of at least two points, in part order (Limb::part:
// SvgShape::parts), and skin.chains[i] its chain; its particle k is spine
// point k (root first), its segment k from particle k to k + 1, its angle
// k the joint at particle k (0: the root's, against the rigid part).
// anchors[i] is SvgShape::anchors[i]. skin.outlinePoint[o][k]: outline o's
// point k (SvgShape::outlines) in the skin. Particle indices are the
// world's; only their order within a limb is promised; the rigid part's
// particles and triangles (and so the skin's other points, and their
// indices) change with the spacing, the placing and the engine. Where the
// rigid parts fill no lattice (none, or too small for the spacing: the one
// thing above the spacing can change) the body is empty: no limbs, an
// empty skin, no anchors.
// ---------------------------------------------------------------------------
struct JointedBody
{
    static constexpr uint32_t RIGID = 1u << 30; // the rigid parts' particles' category
    static constexpr float LIMB_THICKNESS = 0.75f, MIN_LIMB_RADIUS = 0.25f, BASE_GAP = 0.5f;

    ParticleFill rigid;
    struct Limb
    {
        int part = 0;
        int body = -1;
        std::vector<int> particles; // root first
        std::vector<int> angles;    // per joint, root first
        std::vector<float> radii;   // per segment
        int baseSegments = 0;
        float bend = 0.0f;
        // Per particle its segment's mass (the last: the last segment's);
        // per joint its spring as made (compliance, damping) and the
        // turning inertia it was tuned on; the limb's damping ratio. (For
        // a game loosening or stiffening joints: setAngleSpring.)
        std::vector<float> segmentMass, compliances, dampings, inertias;
        std::vector<float> shapes; // per joint, the angle it was made at
        float springDamping = 0.0f;
    };
    std::vector<Limb> limbs;
    Skin skin;
    std::vector<std::pair<std::string, Skin::Bind>> anchors;

    // Every body it is made of: the rigid part's, then each limb's.
    std::vector<int> bodies() const;
};

// A jointed body of the drawing, laid out round centre (each point p of
// the drawing at x p.x + y p.y in its chart, as addParticleFill), the rigid
// parts' lattice spacing apart of the material given (and its skin's
// triangles at most that).
JointedBody addJointedBody(ParticleWorld &world, SpacePoint centre, const SvgShape &shape, float spacing,
                           const ParticleMaterial &material, Vec2 x = {1.0f, 0.0f}, Vec2 y = {0.0f, 1.0f});

// A limb's muscles: each joint's rest the spine's shape plus its bend (root
// first), held a little inside its limit (Displaced's bendLimb); nothing
// fetched from the GPU (ParticleWorld::setAngles).
void bendLimb(ParticleWorld &world, const JointedBody &body, int limb, const std::vector<float> &bends);

// A limb's tip held: pulled towards target by a spring of `hertz` and
// damping ratio `damping` on its last segment's mass, its pull at most
// maxForce, pushing back on `reaction` (a particle; -1: none), as
// Displaced's holdLimbTip; spring: the hold's spring to change (-1: a new
// one). targetVelocity: how fast the target moves (units/s, in its chart:
// ParticleWorld::Spring), the damping then against the tip's velocity
// relative to it, so a tip held to a moving point (a hand to a walking
// head) keeps up instead of being dragged back; and the target moved on by
// it each substep. Displaced gives the head's velocity at the target, each
// substep. (A spring with a target velocity, or a reaction, is stepped on
// the CPU: ParticleWorld::gpuCanStep.) Its spring (ParticleWorld::spring:
// its target moved, removeSpring to let go).
int holdLimbTip(ParticleWorld &world, const JointedBody &body, int limb, SpacePoint target, float maxForce,
                float hertz, float damping, int reaction = -1, int spring = -1, Vec2 targetVelocity = {0.0f, 0.0f});

} // namespace mobius
