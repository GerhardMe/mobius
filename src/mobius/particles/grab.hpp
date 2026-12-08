#pragma once
#include "mobius/particles/particle_world.hpp"
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// Grab — a body held by a pointer (Saddle's, which held it with the mouse),
// pulled towards a point of the surface (the one under the cursor) by
// springs and dampers (ParticleWorld::Spring), their force capped, so it is
// dragged along the surface, bending to fit it, and stopped by the walls and
// the other bodies as anything else is. Two ways:
//
//   by a grip: the particle grabbed and those within GRIP of it (a hand's
//     hold: about seven, the particle and its ring of neighbours) pulled to
//     the target, the pull shared among them; the body swings round the
//     grip, and let go it keeps its speed (it can be thrown);
//   the whole body: every particle pulled to its own slot round the
//     target, laid out as it was round the point first grabbed (its offset
//     from there, in that point's chart), along the surface from the
//     target, turned as that chart's axis is carried along the target's
//     path (parallel transport): the body follows without turning, and let
//     go it stays where it was put (its velocity dropped).
//
// Each spring is scaled to the mass it pulls (a grip's: its share of the
// body's; the whole body: its own particle's), so any body follows alike:
// as a mass on a spring of STIFFNESS per unit mass (about 3 swings a
// second), damped to just not swing (DAMPING), accelerating at most
// MAX_ACCEL. A grab does not tear what it holds: each frame it feels the
// joins at its grip (ease) and pulls less when one is past EASE_ABOVE of the
// way to breaking, more again below EASE_BELOW, starting gentle (EASE_START
// of its cap). Pulled at its cap from one particle, a strong 7 × 7
// lattice's grip joins took the whole body's pull, ~8% stretch, and 85
// joins tore in half a second; a fixed lower cap was too weak for a big body
// or too strong at a corner (two or three joins).
//
// Paused, the world does not step, but the held body still follows: each
// frame stepAlone steps the world with every other particle held still
// (ParticleWorld::stepAlone), so the held body still meets the walls and
// the others, and time stands. Let go while paused, the body stays where
// it was put (its velocity dropped).
// ---------------------------------------------------------------------------
class Grab
{
public:
    static constexpr float STIFFNESS = 360.0f;  // per unit mass: (2π · 3 Hz)²
    static constexpr float DAMPING = 38.0f;     // per unit mass: 2 · 2π · 3 Hz
    static constexpr float MAX_ACCEL = 800.0f;  // units/s², per unit mass
    static constexpr float GRIP = 6.0f;         // units: one and a half spacings
    static constexpr float EASE_ABOVE = 0.6f, EASE_BELOW = 0.3f, EASE_START = 0.05f;

    bool holding() const { return !springs.empty(); }
    // The particle grabbed, the shape, and its body (-1: none).
    int particle() const { return held; }
    int shape() const { return heldShape; }
    int heldBody() const { return body; }
    // Holds particle (of world) towards target (the point under the
    // cursor); whole: the whole body, not turning (see above). together:
    // the bodies its body is part of (a jointed body's rigid part and limbs:
    // JointedBody::bodies), all of them its whole and moving while paused;
    // none: its body alone.
    void start(ParticleWorld &world, int particle, SpacePoint target, bool whole,
               const std::vector<int> &together = {});
    // Holds a shape (of world) at a point of it, anywhere on it (offset: in
    // its frame, as ParticleWorld::shapeAt gives it), towards target: one
    // spring at that point, scaled to its mass, so it swings round the
    // hold and can be thrown, its turn slowed as a grip of GRIP across
    // would slow it (one spring alone is a pin: let go of the pointer's
    // pull, the shape spun on round it); whole: steady (dragged without
    // turning, let go where it was put). A shape never breaks: no easing.
    // together: as start's (a jointed body's shape and limbs, moving while
    // paused).
    void startOnShape(ParticleWorld &world, int shape, Vec2 offset, SpacePoint target, bool whole,
                      const std::vector<int> &together = {});
    // Pulls towards a new point.
    void aim(ParticleWorld &world, SpacePoint target);
    // Once a frame: the pull eased to what the grip's joins bear (above).
    void ease(ParticleWorld &world);
    // Lets go (paused, or the whole body held: its velocity dropped, so it
    // stays).
    void release(ParticleWorld &world, bool paused);
    // Forgets the grab without touching the world (it was replaced, or the
    // body removed: its springs went with it).
    void forget();
    // One frame of dt with only the held body moving (see above).
    void stepAlone(ParticleWorld &world, float dt);

private:
    std::vector<int> springs;
    int held = -1, heldShape = -1, body = -1;
    std::vector<int> bodies; // body and those it moves with
    bool whole = false;
    float pull = 1.0f;            // the share of the cap pulled with now (ease)
    std::vector<float> fullForce; // each spring's cap at full pull
    // The whole body: its particles, their offsets from the point first
    // grabbed (in its chart), the target now and that chart's x axis
    // carried to it (in its chart).
    std::vector<int> members;
    std::vector<Vec2> offsets;
    SpacePoint anchor;
    Vec2 axis = {1.0f, 0.0f};
    std::vector<char> gripped; // ease's: per particle, whether a spring holds it

    void placeSlots(ParticleWorld &world);
    void setPull(ParticleWorld &world, float share);
};

} // namespace mobius
