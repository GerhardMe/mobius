#include "mobius/particles/grab.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace mobius
{
namespace
{
// A spring pulling a particle of `mass` towards target, at the strength
// Grab's constants give that mass (no reaction: the pointer is not pushed).
ParticleWorld::Spring springFor(int particle, SpacePoint target, float mass)
{
    ParticleWorld::Spring s;
    s.particle = particle;
    s.target = target;
    s.stiffness = Grab::STIFFNESS * mass;
    s.damping = Grab::DAMPING * mass;
    s.maxForce = Grab::MAX_ACCEL * mass;
    return s;
}
} // namespace

// ---------------------------------------------------------------------------
// start — one particle: the springs of its grip scaled to the body's mass
// (its particles' masses; a fixed particle counts none), shared. The whole
// body: a spring a particle, each its own mass, its offset from target
// taken now. The particles only read (as the world gives them: nothing
// fetched).
// ---------------------------------------------------------------------------
void Grab::start(ParticleWorld &world, int particle, SpacePoint target, bool wholeBody, const std::vector<int> &together)
{
    release(world, false);
    const std::vector<ParticleWorld::Particle> &points = std::as_const(world).particles();
    if (particle < 0 || particle >= static_cast<int>(points.size()) || points[particle].gone)
        return;
    held = particle;
    body = points[particle].body;
    bodies = together;
    if (std::find(bodies.begin(), bodies.end(), body) == bodies.end())
        bodies.push_back(body);
    auto ours = [&](int b) { return std::find(bodies.begin(), bodies.end(), b) != bodies.end(); };
    whole = wholeBody;
    if (!whole)
    {
        // The grip: the particles of the body within GRIP of the one
        // grabbed, the body's mass shared among them.
        float mass = 0.0f;
        std::vector<int> grip;
        for (size_t i = 0; i < points.size(); i++)
            if (points[i].body == body && points[i].inverseMass > 0.0f)
            {
                mass += 1.0f / points[i].inverseMass;
                if (world.space.between(points[particle].at, points[i].at).length() <= GRIP)
                    grip.push_back(static_cast<int>(i));
            }
        if (grip.empty())
        {
            forget();
            return;
        }
        for (int i : grip)
            springs.push_back(world.addSpring(springFor(i, target, mass / static_cast<float>(grip.size()))));
        fullForce.clear();
        for (int s : springs)
            fullForce.push_back(world.spring(s).maxForce);
        setPull(world, EASE_START);
        return;
    }
    anchor = target;
    axis = {1.0f, 0.0f};
    for (size_t i = 0; i < points.size(); i++)
        if (ours(points[i].body) && points[i].inverseMass > 0.0f)
        {
            members.push_back(static_cast<int>(i));
            offsets.push_back(world.space.between(target, points[i].at));
            springs.push_back(world.addSpring(springFor(static_cast<int>(i), points[i].at,
                                                        1.0f / points[i].inverseMass)));
        }
    if (springs.empty())
    {
        forget();
        return;
    }
    placeSlots(world);
}

// ---------------------------------------------------------------------------
// startOnShape — see the header.
// ---------------------------------------------------------------------------
void Grab::startOnShape(ParticleWorld &world, int shape, Vec2 offset, SpacePoint target, bool wholeBody,
                        const std::vector<int> &together)
{
    release(world, false);
    const std::vector<ParticleWorld::Shape> &shapes = std::as_const(world).shapes();
    if (shape < 0 || shape >= static_cast<int>(shapes.size()) || shapes[shape].gone || shapes[shape].inverseMass <= 0.0f)
        return;
    heldShape = shape;
    body = shapes[shape].body;
    bodies = together.empty() ? std::vector<int>{body} : together;
    whole = wholeBody;
    const float mass = 1.0f / shapes[shape].inverseMass;
    ParticleWorld::Spring s = springFor(-1, target, mass);
    s.shape = shape;
    s.offset = offset;
    s.steady = whole;
    // Its turn about the hold slowed as a grip's would be: DAMPING per unit
    // mass over a hold GRIP across (a disc's polar moment, r² / 2).
    s.turnDamping = DAMPING * mass * 0.5f * GRIP * GRIP;
    springs.push_back(world.addSpring(s));
}

// The whole body's slots: each offset turned by the carried axis, walked
// out from the anchor along the surface.
void Grab::placeSlots(ParticleWorld &world)
{
    for (size_t k = 0; k < members.size(); k++)
    {
        const Vec2 o = offsets[k];
        const Vec2 turned = {axis.x * o.x - axis.y * o.y, axis.y * o.x + axis.x * o.y};
        world.spring(springs[k]).target = world.space.move(anchor, turned);
    }
}

// ---------------------------------------------------------------------------
// aim — a grip: its springs' target moved. The whole body: the anchor
// walked from where it was towards the new point along the surface, the
// axis carried with it (move's carry), so the body keeps its heading along
// the path; then its slots placed round it.
// ---------------------------------------------------------------------------
void Grab::aim(ParticleWorld &world, SpacePoint target)
{
    if (springs.empty())
        return;
    if (!whole || heldShape >= 0)
    {
        for (int s : springs)
            world.spring(s).target = target;
        return;
    }
    Vec2 carried = axis;
    anchor = world.space.move(anchor, world.space.between(anchor, target), &carried);
    const float length = carried.length();
    if (length > 1e-6f)
        axis = carried * (1.0f / length);
    placeSlots(world);
}

// ---------------------------------------------------------------------------
// ease — the joins touching the grip: the one nearest breaking (its share
// of the way); the pull cut back by a third above EASE_ABOVE, let up by a
// tenth below EASE_BELOW (to full).
// ---------------------------------------------------------------------------
void Grab::ease(ParticleWorld &world)
{
    if (springs.empty() || whole || heldShape >= 0)
        return;
    gripped.assign(std::as_const(world).particles().size(), 0);
    for (int s : springs)
        if (world.spring(s).particle >= 0)
            gripped[world.spring(s).particle] = 1;
    float worst = 0.0f;
    world.forEachDistanceStrain([&](int a, int b, float share) {
        if (gripped[a] || gripped[b])
            worst = std::max(worst, share);
    });
    world.forEachAngleStrain([&](int j, float share) {
        if (gripped[j])
            worst = std::max(worst, share);
    });
    if (worst > EASE_ABOVE)
        setPull(world, pull * 0.67f);
    else if (worst < EASE_BELOW)
        setPull(world, std::min(1.0f, pull * 1.1f));
}

// The springs' caps set to `share` of their full pull.
void Grab::setPull(ParticleWorld &world, float share)
{
    pull = share;
    for (size_t k = 0; k < springs.size() && k < fullForce.size(); k++)
        world.spring(springs[k]).maxForce = fullForce[k] * pull;
}

// ---------------------------------------------------------------------------
// release, forget, stepAlone — see the header. A body let go stopped
// through ParticleWorld::stopBody.
// ---------------------------------------------------------------------------
void Grab::release(ParticleWorld &world, bool paused)
{
    if (springs.empty())
        return;
    for (int s : springs)
        world.removeSpring(s);
    if (paused || whole)
        for (int b : bodies)
            world.stopBody(b);
    forget();
}

void Grab::forget()
{
    springs.clear();
    members.clear();
    offsets.clear();
    fullForce.clear();
    held = heldShape = body = -1;
    bodies.clear();
    whole = false;
    pull = 1.0f;
}

void Grab::stepAlone(ParticleWorld &world, float dt)
{
    if (!springs.empty())
        world.stepAlone(bodies, dt);
}

} // namespace mobius
