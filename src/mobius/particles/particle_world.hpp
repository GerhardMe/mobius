#pragma once
#include "mobius/particles/particle_space.hpp"
#include "mobius/core/thread_pool.hpp"
#include <glm/gtc/quaternion.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// ParticleWorld — the particle engine (docs/CURVED_SPACE.md, stage E): the
// world's bodies as particles held in shape by constraints, in a
// ParticleSpace (flat or a map's surface).
//
// XPBD (extended position-based dynamics) in small steps: each frame is cut
// into steps of at most MAX_STEP, each into `substeps` substeps; in each, every
// particle is slowed by its drag and moved by its velocity (a step along the
// space, its velocity carried into the chart it reaches), then every
// constraint pulls its particles back towards where it wants them, once, and
// the contacts push them apart and off the walls; each such correction also
// changes the particle's velocity by itself over the substep's time. (That
// is PBD's velocity, what the particle moved over the substep, without
// taking it as a difference of two positions: with 32 substeps a particle
// moves a few hundredths of a unit in one, and positions some hundreds of
// units out are only good to about 1e-4 in floats, so the water's drag, a
// change of 1e-5 a substep, was lost in the rounding.) A constraint's stiffness is a
// compliance (how far a unit force stretches it, units² per force unit per
// second²: 0 rigid), so it acts the same whatever the step.
//
// Constraints:
//   distance  two particles kept rest apart (along the space)
//   angle     at particle j, the angle from its neighbour i to its neighbour
//             k (signed, counter-clockwise, in j's chart) kept at rest: what
//             keeps a shape's corners and a chain's bends (a muscle is a
//             changed rest angle, setAngle)
//   pin       a particle held to a point of the space
//   shape joint  a particle held to a point of a shape (a limb's root to
//             a head): the pull moves the particle and moves and turns the
//             shape by where the point lies
//   shape angle  an angle at particle j from a point of a shape to its
//             neighbour k (a limb's root joint, the shape its leverage),
//             the shape turned and moved back as the particles are
// Constraints can be removed (a grip let go), their slots reused.
//
// Rigid on a surface is nearly rigid: a distance's or an angle's compliance
// is at least SURFACE_DISTANCE_COMPLIANCE or SURFACE_ANGLE_COMPLIANCE there
// (in the flat level 0 stays 0). Where curvature leaves no shape that keeps
// them all, rigid ones fought each other every substep, and as each
// correction also changes velocity, a rigid lattice pushed onto the hump
// or into a throat came away faster than it went in (27 to 37 units/s).
// The floor is what the substep resolves: a join of compliance α vibrates
// at about 1/√α rad/s, and the solver follows it only well under a radian
// a substep (1/1,920 s). At 1e-6 (half a radian) a rigid lattice straight
// over the hump's peak still left with 32% more energy than it came with;
// 1e-5 +6%, 2e-5 +3% (the floor now), 2e-4 none.
//
// Springs: a particle pulled towards a moving point of the space by a
// spring and a damper, with at most a given force (a held arm's tip, a
// grip on a wall). Unlike the constraints they act as forces, before the
// particles move, so the force can be capped.
// Each is measured where its particles are (ParticleSpace::between), and
// moves them along the space, so on a curved surface a shape that cannot
// keep all its distances and angles bends.
//
// Contacts: a particle against a wall (a segment, ParticleSpace::wallsNear)
// it overlaps by its radius, pushed out, its slide along the wall slowed by
// friction and its bounce off it set by restitution; two particles
// overlapping, pushed apart as their masses share it: of different bodies,
// or of one body if no distance joins them (so a squashed soft shape cannot
// fold through itself; neighbours a distance joins are kept apart by it),
// unless the body meets nothing of itself (a limb, as Box2D's). Which meet
// at all is filtered as Box2D filters shapes: each particle has a category
// (bits) and a mask of the categories it meets; two meet if each one's
// mask holds the other's category, and a particle meets the walls if its
// mask holds WALLS.
//
// Shapes (addShape): rigid bodies that are not particles (docs/DESIGN.md, Shapes):
// a pose (a middle on the surface and the way its drawing's x axis lies
// there), a velocity and a spin, the drawing's mass and turning inertia,
// and its outline's corners as offsets from the middle in its own frame.
// Each corner is placed by walking the surface from the middle along its
// offset, turned as the pose is (placeShapePoint), so on flat ground a
// shape is exactly rigid and on a curve it lies along the surface as it
// goes, nothing holding its corners to each other (corners held by
// distances fought the curve: their measure on the mesh drifted and
// jumped, and they gained energy). The middle moves as a particle does,
// the axis carried with it, so a shape slid round a hump comes back turned
// by the curvature it went round. Its outline (round corners of `radius`
// and the straight sides between them) meets the walls, the walls'
// corners, particles and other shapes; a push at a point of it moves and
// turns the whole by where it lands (XPBD for rigid bodies, Müller et al.
// 2020: its weight there 1/M + (r × n)² / I, r the point's offset from the
// middle in the middle's chart), as contacts push particles: the push
// moves it, the speed still closing is taken off, and against the walls
// the slide is slowed by friction and the bounce set by restitution.
// ---------------------------------------------------------------------------
class ParticleWorld
{
public:
    // A world can be copied (not assigned) as it stands between two steps:
    // a snapshot to read or draw while the world itself steps on another
    // thread.
    explicit ParticleWorld(const ParticleSpace &space)
        : space(space)
    {
    }

    // A particle: where it is, its velocity (units/s, in its own chart),
    // 1 / its mass (0: fixed), its radius, its drag (1/s: how quickly the
    // water slows it), its body, and what it meets (see above). hand: −1
    // while its chart sees things mirrored against the one it was made in
    // (it has crossed a one-sided surface's seam an odd number of times):
    // an angle measured at it is read the other way round.
    struct Particle
    {
        SpacePoint at;
        Vec2 velocity = {0.0f, 0.0f};
        float inverseMass = 1.0f;
        float radius = 1.0f;
        float drag = 0.0f;
        int body = -1;
        uint32_t category = 1, mask = ~0u;
        uint32_t gone = 0; // its body removed (removeBody)
        float hand = 1.0f;
    };
    static constexpr uint32_t WALLS = 1u << 31; // in a mask: meets the walls

    // A new body (a group of particles held together; selfContact false:
    // its particles never meet each other); its id.
    int addBody(bool selfContact = true)
    {
        selfContacts.push_back(selfContact);
        breaking.emplace_back();
        parents.push_back(-1);
        return bodies++;
    }
    // The body a piece broke off from first (itself if none): a broken
    // body's pieces share it.
    int rootOf(int body) const
    {
        while (body >= 0 && body < static_cast<int>(parents.size()) && parents[body] >= 0)
            body = parents[body];
        return body;
    }
    // Breaking, per body: a distance stretched past `stretch` of its rest
    // length or squashed past COMPRESSION times that, or an angle bent past
    // `bend` (radians) from its rest, as the solver measures it, breaks (0:
    // never; brittle things bear more squashing than stretching: concrete
    // ten times, so three is mild): removed after the
    // substep it broke in, a distance with the angles resting on it (an
    // angle needs both its arms). A body that has fallen apart becomes a
    // body per piece (joined by distances): the largest keeps its id, the
    // others take new ones (with its self contact and breaking), and the
    // angles left across two pieces are removed. The pieces fly on as they
    // were moving.
    static constexpr float COMPRESSION = 3.0f;
    // energy: what a break costs (Griffith's fracture energy, per join): taken
    // from the motion of the particles it held (each slowed by the same
    // share; stopped if they have less), so a body cracking against bent
    // space or a blow spends its speed on the cracking.
    void setBreaking(int body, float stretch, float bend, float energy = 0.0f)
    {
        breaking[body] = {stretch, bend, energy};
    }
    // Constraints broken so far.
    int brokenCount() const { return broken; }
    // Whether a distance joins particles a and b.
    bool linked(int a, int b) const
    {
        return std::find(joined[a].begin(), joined[a].end(), b) != joined[a].end();
    }
    // A particle at `at` (mass 0: fixed in place); its index.
    int addParticle(SpacePoint at, float radius, float mass, int body, float drag);
    // Constraints, their rest taken from where the particles are now (a
    // distance, an angle); compliance as above. Their index for setAngle.
    int addDistance(int a, int b, float compliance);
    // An angle may also have damping (XPBD's: a share of its error's rate
    // of change is taken off, as damping, units of compliance⁻¹ × time: see
    // solveAngle) and a limit: how far it may turn either way from where it
    // was made (its shape) whatever its rest says (0: none; a hard stop).
    int addAngle(int i, int j, int k, float compliance, float damping = 0.0f, float limit = 0.0f);
    int addPin(int a, SpacePoint target, float compliance);
    // A particle held at the point of a shape where it lies now (rest 0;
    // see above), and an angle at particle j from the point of a shape at
    // offset (its frame) to particle k, its rest, damping and limit as an
    // angle's. Neither breaks.
    int addShapeJoint(int particle, int shape, float compliance);
    int addShapeAngle(int shape, Vec2 offset, int j, int k, float compliance, float damping = 0.0f,
                      float limit = 0.0f);
    // A shape (see above): its middle (`at`, its drawing's middle of mass)
    // and its drawing's x axis there (a unit vector in at's chart; its y
    // axis the x turned a quarter counter-clockwise, or clockwise where
    // `hand` is −1: a drawing laid mirrored), its velocity (units/s, at's
    // chart) and spin (rad/s, counter-clockwise in the chart), 1 / its mass
    // and 1 / its turning inertia about its middle (0: fixed), its corners'
    // radius, its drag (1/s), its body and what it meets (as a particle's:
    // category and mask). Its outline: closed loops of corners, each an
    // offset from the middle in its own frame (x along the axis, y across).
    struct Shape
    {
        SpacePoint at;
        Vec2 axis = {1.0f, 0.0f};
        float hand = 1.0f;
        Vec2 velocity = {0.0f, 0.0f};
        float spin = 0.0f;
        float inverseMass = 1.0f, inverseInertia = 1.0f;
        float radius = 1.0f;
        float drag = 0.0f;
        int body = -1;
        uint32_t category = 1, mask = ~0u;
        uint32_t gone = 0; // its body removed (removeBody)
        std::vector<std::vector<Vec2>> loops;
        // Where the drawing's own origin lies, in the same frame (to say
        // where a moved shape's drawing starts: Scene::placedSpec).
        Vec2 origin = {0.0f, 0.0f};
        // Its drawing, for a host to draw it by (the physics does not read
        // it): its pieces in the order drawn (a drawing's elements: a head,
        // then its eyes), each its number (the host's to colour) and its
        // area cut into triangles (in the same frame, each side at most a
        // cell, so it bends with the surface), and its outlines.
        struct Piece
        {
            int piece = 0;
            std::vector<Vec2> points;
            std::vector<std::array<int, 3>> triangles;
            std::vector<std::vector<int>> loops; // its outlines (points' indices)
        };
        std::vector<Piece> drawing;
    };
    // Its index.
    int addShape(const Shape &shape);
    const std::vector<Shape> &shapes() const { return shapeBodies; }
    std::vector<Shape> &shapes() { return shapeBodies; }
    // A point of a shape: an offset in its frame placed as its corners are
    // (from the middle), its arm (the offset in the middle's chart) and the
    // turn (cos, sin) from the middle's chart into the chart of the point
    // reached; near, if given, where it lay a moment ago (found from there,
    // not walked to: a corner placed again each substep).
    struct ShapePoint
    {
        SpacePoint at;
        Vec2 arm;
        Turn turn;
    };
    ShapePoint placeShapePoint(const Shape &shape, Vec2 offset, const SpacePoint *near = nullptr) const;
    // Its corners where they lie now, loop by loop.
    std::vector<std::vector<SpacePoint>> shapeCorners(int shape) const;
    // The shape at a point of the surface (inside its outline, or within
    // its radius of it; the first such), and where on it: the point's
    // offset in its frame (from its middle, measured along the surface);
    // -1 if none.
    int shapeAt(SpacePoint p, Vec2 &offset) const;
    // Removes a body: its constraints and the springs on it gone, its
    // particles and shapes held still, meeting nothing and marked gone (they
    // keep their places in particles() and shapes(): indices stay as they
    // are; not drawn).
    void removeBody(int body);
    // Removes a constraint: its slot is taken by the next one added (a
    // distance's particles meet again).
    void removeConstraint(int constraint);
    // The force a distance pulled or pushed with in the last substep
    // (mass × units / s²): what a grip holding a body bears.
    float constraintForce(int constraint) const
    {
        return constraints[constraint].force;
    }
    // Makes two bodies' particles not meet (a body an arm grips and the
    // arm, as Box2D's filter joints), or meet again.
    void setApart(int bodyA, int bodyB, bool apart);

    // Whether a body's particles meet each other (addBody's), changed; and
    // two particles that never do, of one body or two (a chain's near
    // neighbours, what overlaps where it is drawn).
    void setSelfContact(int body, bool meets) { selfContacts[body] = meets; }
    void setPassing(int a, int b)
    {
        passing[a].push_back(b);
        passing[b].push_back(a);
    }

    // A cord: a chain of particles (each joined to the next) whose links meet
    // the walls too, not only its particles: a wall's corner between two
    // neighbours pushes the link off as a wall does a particle, on the side
    // it lies on, so a limb hauled round a corner slides over it rather than
    // hanging on it by one stretched link; and no link is left lying across
    // a wall it did not lie across before (collideCords, keepCords). Its
    // links' lengths are those it lies at when next stepped.
    void addCord(const std::vector<int> &chain) { cords.push_back({chain, {}, {}, {}, false, false}); }

    // A spring (see above): its particle (-1: none), the point it pulls
    // towards and that point's velocity (units/s, in the particle's
    // chart; the point is moved along by it each substep), its stiffness
    // (force per unit), damping (force per unit/s of the particle's
    // velocity relative to the point's) and the most force it pulls with;
    // and the particle that takes the opposite force (-1: none: the point
    // is fixed to the walls), so a spring between two things (an arm's tip
    // and the head it is held to) moves them both and not their middle.
    // Or, in place of a particle, a point of a shape (shape, its offset in
    // the shape's frame): the pull there moves and turns the shape by where
    // it lands (a shape held anywhere on it swings round the hold), its
    // spin slowed by turnDamping (torque per rad/s: a hold of some size, not
    // a pin, which would let it spin on for ever); steady: its spin held at
    // none (a shape held whole: dragged without turning).
    // The opposite force may go to a shape too (reactionShape: its velocity
    // alone, not its spin): a body whose own limb pulls does not tow itself
    // by what the limb holds against it.
    struct Spring
    {
        int particle = -1, reaction = -1, reactionShape = -1;
        SpacePoint target;
        Vec2 targetVelocity = {0.0f, 0.0f};
        float stiffness = 0.0f, damping = 0.0f, maxForce = 0.0f;
        int shape = -1;
        Vec2 offset = {0.0f, 0.0f};
        float turnDamping = 0.0f;
        bool steady = false;
    };
    int addSpring(const Spring &s);
    void removeSpring(int s) { springs[s].particle = springs[s].shape = -1; }
    Spring &spring(int s) { return springs[s]; }
    // A changed rest angle for an angle constraint (radians), its shape
    // (the angle it was made at), and its stiffness, damping and limit
    // changed (a held arm's looser shoulder).
    void setAngle(int constraint, float rest)
    {
        Constraint &c = constraints[constraint];
        const int body = points[c.b].body;
        if (sleeping(body))
        {
            if (std::fabs(rest - c.rest) < WAKE_ANGLE)
                return; // (left as it is, so that a slow change adds up)
            stillFor[body] = 0.0f;
        }
        c.rest = rest;
    }
    // Rest angles for several angle constraints (constraint, radians) at
    // once, as setAngle: what a body's muscles set each frame (bendLimb).
    void setAngles(const std::vector<std::pair<int, float>> &rests);
    float restAngle(int constraint) const
    {
        return constraints[constraint].rest;
    }
    float shapeAngle(int constraint) const
    {
        return constraints[constraint].shape;
    }
    void setAngleSpring(int constraint, float compliance, float damping, float limit)
    {
        Constraint &c = constraints[constraint];
        c.compliance = space.flat ? compliance : std::max(compliance, angleFloor);
        c.damping = damping;
        c.limit = limit;
    }
    // An angle constraint's angle now (as last solved: unwrapped).
    float angleNow(int constraint) const
    {
        return constraints[constraint].last;
    }

    // Advances the world by dt seconds.
    void step(float dt);

    // What the last step's contacts of shapes came to, once for each two that
    // touched, for a host to hear or feel them by: a shape and another (b), or
    // a particle (which), or a wall (neither); where they last did; the
    // impulses between them (mass × units / s), summed; the energy those took
    // (mass × units² / s²: what they closed with less what they part with);
    // and each impulse times how fast they slid on each other then, summed (so
    // over the step's time how hard they press times how fast they slide, the
    // most that rubbing can take). Empty after a step of no time.
    struct Contact
    {
        int a, b = -1, particle = -1;
        SpacePoint at;
        float impulse = 0.0f, taken = 0.0f, rubbed = 0.0f;
    };
    const std::vector<Contact> &contacts() const { return contactsTold; }

    // Particles' velocity and inverse mass set outright, each to its own
    // (Motion).
    struct Motion
    {
        int particle;
        Vec2 velocity;
        float inverseMass;
    };
    void setMotion(const std::vector<Motion> &motions);
    // A body stopped: its particles' velocities zeroed. A held body let go
    // where it was put.
    void stopBody(int body);
    // One step of dt with only `body` moving: every other particle held
    // still for it (its mass taken away, as a fixed particle's, and its
    // velocity kept aside and put back after; the solids too), so the body
    // still meets the walls, the solids and the others while time stands
    // for them (a body dragged while the world is paused).
    void stepAlone(int body, float dt) { stepAlone(std::vector<int>{body}, dt); }
    // The same with several bodies moving (a jointed body's parts).
    void stepAlone(const std::vector<int> &bodies, float dt);

    const std::vector<Particle> &particles() const { return points; }
    std::vector<Particle> &particles() { return points; }
    const ParticleSpace &space;

    // The contacts' friction (0: walls slick; 1: a sliding particle stopped
    // by as much as it is pushed out) and the walls' restitution (0: no
    // bounce, 1: all of it).
    float friction = 0.4f;
    float restitution = 0.3f;

    // How far each constraint is from what it wants now (a distance's
    // stretch over its rest length, an angle's error in radians, a pin's
    // distance), largest of each kind: for the checks.
    struct Strain
    {
        float distance = 0.0f, angle = 0.0f, pin = 0.0f;
    };
    Strain strain() const;

    // Moving obstacles: capsules (a .. b, radius) that push particles but
    // are not pushed back, moving at velocityA, velocityB (units/s, at their
    // ends): where they are at the end of the next step, within it taken
    // back along their velocity by the time still to come, so they sweep
    // through its substeps (put a frame's motion into one substep and the
    // particles they meet would fly off at a frame's travel over a
    // substep's time). In the flat level only (cell 0): for the checks
    // (--physics-check pushes bodies with a capsule).
    struct Obstacle
    {
        Vec2 a, b;
        float radius;
        Vec2 velocityA, velocityB;
    };
    std::vector<Obstacle> obstacles;

    // Solids: 3D things moving through the surface (docs/DESIGN.md,
    // Solids), met where they cut it. Each is a box rounded by `radius` (a
    // sphere: half all 0; a capsule: one of them its half length), or a
    // diamond (an octahedron, its tips `half` out along its axes), its
    // middle and turn in 3D (level units), moved by the world each substep
    // at its velocity (units/s) and spin (rad/s about its middle, a turn's
    // axis times its rate), and never pushed back: frozen in its motion.
    // What the surface meets is its cross-section, which changes as it
    // goes through (a sphere sinking through: a disc growing, then
    // shrinking). A particle or a shape's corner meets it as it meets the
    // walls (WALLS in its mask): pushed out of the cross-section along the
    // surface, as fast at least as its edge moves there, its slide along
    // it slowed by friction. A host moves one by setting its middle, turn,
    // velocity and spin at any time.
    struct Solid
    {
        enum class Form : int32_t
        {
            Box,
            Diamond
        };
        Form form = Form::Box;
        glm::vec3 middle = glm::vec3(0.0f);
        glm::quat turn = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        glm::vec3 half = glm::vec3(0.0f);
        float radius = 1.0f;
        glm::vec3 velocity = glm::vec3(0.0f), spin = glm::vec3(0.0f);
        // A swing besides: back and forth along `swing`, at most that far
        // either way of its middle, once each `period` seconds (0: none),
        // by its own clock (seconds; through the middle at 0). Where it
        // lies now: its middle and the swing's offset (where()), worked out
        // from the clock each time, not added up (a bob's many small steps
        // added to its middle drifted 0.4 units in 30 s).
        glm::vec3 swing = glm::vec3(0.0f);
        float period = 0.0f;
        double time = 0.0;
        glm::vec3 where() const;
        // How far a 3D point lies outside it (inside: below 0), and the
        // way that grows fastest there (a unit vector).
        float distance(glm::vec3 at, glm::vec3 &way) const;
        // Its velocity at a 3D point (moving, swinging and turning).
        glm::vec3 velocityAt(glm::vec3 at) const;
        // The farthest any point of it lies from its middle.
        float extent() const;
    };
    std::vector<Solid> solids;

    // Calls f(a, b) for each distance constraint's particles (to draw them).
    template <typename F>
    void forEachDistance(F f) const
    {
        for (const Constraint &c : constraints)
            if (c.kind == Kind::Distance)
                f(c.a, c.b);
    }
    // How near each distance is to breaking, f(a, b, share): its stretch over
    // its body's limit, or its squash over COMPRESSION times it (1: it breaks;
    // 0 where its body does not break). And each angle's, at its middle
    // particle, f(j, share): its bend (as last solved) over the limit.
    template <typename F>
    void forEachDistanceStrain(F f) const
    {
        for (const Constraint &c : constraints)
            if (c.kind == Kind::Distance)
                f(c.a, c.b, distanceShare(c, towards(points[c.a].at, points[c.b].at).length()));
    }
    template <typename F>
    void forEachAngleStrain(F f) const
    {
        for (const Constraint &c : constraints)
            if (c.kind == Kind::Angle)
            {
                const float bend = breakingOf(points[c.b].body).bend;
                f(c.b, bend > 0.0f ? std::fabs(c.last - c.rest) / bend : 0.0f);
            }
    }

    // Threads to solve the constraints with (null: this thread alone):
    // the constraints fall into islands that share no particle (the
    // creature, each ball, each body), each solved in its own order, the
    // islands at once; the result the same as one after the other.
    ThreadPool *pool = nullptr;

    // The constraints as held.
    enum class Kind : int32_t
    {
        None, // removed
        Distance,
        Angle,
        Pin,
        ShapeJoint, // a: the particle; c: the shape
        ShapeAngle  // a: k, b: j; c: the shape (its point: offset)
    };
    struct Constraint
    {
        Kind kind;
        int a, b, c;         // distance: a, b; angle: i (a), j (b), k (c); pin: a; shape kinds: see Kind
        float rest;          // distance or angle
        float compliance;
        SpacePoint target;   // pin; a shape kind's point where it lay last
        // An angle's last measure, unwrapped: the angle followed through
        // ±π (squashed past a half turn it still reads as far off, and is
        // pushed back, rather than wrapping round to a shape turned inside
        // out that it would then hold).
        float last = 0.0f;
        float damping = 0.0f; // angle: XPBD damping
        float shape = 0.0f;   // angle: as made, the middle of its limit
        float limit = 0.0f;   // angle: how far it may turn from shape (0: none)
        uint32_t broken = 0;  // past its body's breaking this substep: removed after it
        float force = 0.0f;   // distance: its force in the last substep
        // Not judged for breaking this step (markStacked): its body's joins
        // read far from their rests on average.
        uint32_t stacked = 0;
        // How its other particles' charts lie in the one it measures from
        // (distance: b's in a's; angle: i's and k's in j's), kept between
        // substeps (see ChartLink).
        ChartLink link[2] = {};
        Vec2 offset = {0.0f, 0.0f}; // a shape kind's point, in the shape's frame
    };
    // A body's breaking (setBreaking).
    struct Breaking
    {
        float stretch = 0.0f, bend = 0.0f, energy = 0.0f;
    };

    // The constraints, to read (a host drawing them).
    const std::vector<Constraint> &constraintList() const { return constraints; }
    int bodyCount() const { return bodies; }
    // Lets a body sleep (off unless asked for): once all of it has been
    // slower than SLEEP_SPEED (its shapes, at their farthest corner, than
    // SHAPE_SLEEP_SPEED: a thing adrift goes on drifting while the eye can
    // tell) for SLEEP_TIME seconds, and nothing awake is joined to it or
    // near enough to touch it within the step, it is stopped and left out of
    // the step (findSleepers). It wakes as something comes near, as a host
    // gives it a velocity, a pull or a rest angle WAKE_ANGLE from the one it
    // fell asleep with, or puts a shape of it elsewhere (a shape: any
    // velocity at all, so what a current adds in one step is not lost).
    void setMaySleep(int body, bool may);
    bool sleeping(int body) const { return body >= 0 && body < static_cast<int>(asleep.size()) && asleep[body]; }
    static constexpr float SLEEP_SPEED = 0.15f, SHAPE_SLEEP_SPEED = 0.02f, SLEEP_TIME = 0.5f, WAKE_ANGLE = 2e-3f;
    // The most an angle constraint turns its joint in one solving (radians).
    static constexpr float TURN_MOST = 0.5f;
    // The breaking of every body (setBreaking), by id.
    const std::vector<Breaking> &breakings() const { return breaking; }

    static constexpr float MAX_STEP = 1.0f / 60.0f;
    static constexpr float SURFACE_DISTANCE_COMPLIANCE = 2e-5f;
    static constexpr float SURFACE_ANGLE_COMPLIANCE = 2e-3f;
    // The floors this world keeps on a surface (set before adding
    // constraints): the above, or 0 on a surface that is flat throughout
    // (a flat map made a mesh), where nothing fights a rigid shape, as in
    // the flat level.
    float distanceFloor = SURFACE_DISTANCE_COMPLIANCE;
    float angleFloor = SURFACE_ANGLE_COMPLIANCE;
    // Substeps per step: more keep stiff shapes stiffer (each constraint is
    // solved once a substep): at 32 a rigid lattice thrown at a wall at
    // 150 units/s stretches 0.1% at worst (18% at 8).
    int substeps = 32;
    static constexpr float MAX_FRAME = 0.1f; // longer frames are cut short
    // The fastest a correction may make a particle (units/s; one already
    // faster is not sped up further by one). Each correction is taken as
    // speed (Δ / substep time), so a join corrected by units at once, not
    // the hundredths a substep's motion makes (a body laid on itself: a
    // creature placed past the open edge, its particles stopped there at
    // one point), gave thousands of units/s, which fed the next substep's
    // errors: Displaced saw 1.6 million. Nothing in the scenes comes near
    // (the fastest a correction leaves a particle: 297 in bench/big.json,
    // under 90 in the others).
    static constexpr float CORRECTION_SPEED = 500.0f;
    // The most the margin (see gatherNearby) may be, in the widest
    // particle's radii: one particle flung fast made the grid's cubes as
    // wide as the world, and every particle a candidate against every other.
    static constexpr float MARGIN_RADII = 16.0f;

private:
    // A wall a particle touched this substep: its normal (from the wall to
    // the particle, in the particle's chart, and that chart's cell) and its
    // velocity into the wall before the substep, for its bounce.
    struct Touch
    {
        int particle;
        int cell;
        Vec2 normal;
        float speedBefore;
    };

    // Found once a step, reused by its substeps: per particle, the walls
    // within its reach and how far it may move in the step (in its chart
    // then, and that chart's cell: asked again should it cross into another
    // cell), and the pairs of particles that may touch within the step.
    struct Nearby
    {
        int cell = -1;
        std::vector<NearWall> walls;
    };
    std::vector<Nearby> nearby;
    // spare: so much farther apart than touching were the two when found, on
    // the straight way between them in 3D (less than 0: they may touch as they
    // are). As long as they have not come away from where they were then
    // (foundAt) by as much, the two together, they need no measuring
    // (collideParticles).
    struct Pair
    {
        int i, j;
        float spare;
    };
    std::vector<Pair> pairs;
    std::vector<glm::vec3> foundAt;
    std::vector<float> strayed; // how far each is from there now
    float margin = 0.0f; // how far the walls and pairs reach beyond touching
    // Found with them, for the shapes: per shape its corners placed (again
    // whenever it has moved since: placed), per corner the walls within its
    // reach (as a particle's), per side the walls' corners near it (from
    // its first corner, in that corner's chart and cell); the shapes and
    // particles, and the shapes, that may touch within the step.
    struct ShapeNear
    {
        std::vector<ShapePoint> corners; // loop after loop
        std::vector<int> loopStart;      // and one past the last
        bool placed = false;
        float reach = 0.0f;              // its farthest corner's arm and its radius
        std::vector<Nearby> walls;       // per corner
        std::vector<int> sideCell;       // per side
        std::vector<std::vector<Vec2>> sideCorners;
        std::vector<Vec2> pressed;       // the ways the walls last pushed it, in the middle's chart
        int pressedCell = -1;            // (which chart)
        Nearby whole;                    // the walls near all of it, in its middle's chart
        // Where it was, and how turned, when its walls were gathered.
        SpacePoint gatheredAt;
        Vec2 gatheredAxis = {1.0f, 0.0f};
        // How it lay at the end of the last substep (cell -1: not yet), and
        // its corners then (keepShapes).
        SpacePoint wasAt{-1, {0.0f, 0.0f}};
        Vec2 wasAxis = {1.0f, 0.0f};
        float wasHand = 1.0f;
        std::vector<SpacePoint> wasCorners;
        // Asleep: how it lay when the last step left it (moved by the host
        // since, it wakes).
        bool slept = false;
        SpacePoint sleptAt;
        Vec2 sleptAxis = {1.0f, 0.0f};
        // How far its corners have gone since the step began, in their own
        // charts, at the most (added up move by move: movedOn), and how often
        // one of them came into another chart.
        float travelled = 0.0f;
        int hops = 0;
        void movedOn(const SpacePoint &from, const SpacePoint &to, float &farthest);
    };
    // A shape's part of the above, but for its reach: its corners placed, and
    // the walls near them (left as they are while it sleeps).
    void gatherShape(int shape);
    // The same again once it has gone further than the margin since.
    void regatherShape(int shape);
    // Whether a point (an offset from a shape's middle, in the middle's
    // chart) is inside an outline of its corners as they are placed; and the
    // walls near the whole of it, in its middle's chart.
    bool insideShape(const ShapeNear &near, Vec2 offset) const;
    const std::vector<NearWall> &wallsRound(int shape);
    // The walls' corners inside a shape pushed out of it; and, at the end of
    // a substep, a shape left newly across a wall put back as it lay.
    void pushCornersOut(int shape);
    bool shapeCrossed(int shape);
    void keepShapes();
    // Whether a wall pushed the shape the other way when they last met.
    bool shapePressed(int shape, Vec2 way) const;
    // Whether the way between two points of a chart crosses a wall of it.
    static bool crossesWall(Vec2 from, Vec2 to, const NearWall &wall);
    // Whether a shape its body's sleep left out of the last step is as that
    // left it (not touched by the host since).
    bool undisturbed(int shape) const;
    std::vector<ShapeNear> shapeNear;
    std::vector<std::pair<int, int>> shapeParticles, shapePairs;
    // How far from touching those were when last measured in this step, so
    // that what cannot have come that far since is not measured again
    // (collideShapeParticle, collideShapeShape): one for each of
    // shapeParticles and shapePairs. Between two charts a point is carried by
    // a fixed turn and shift, so as long as nobody changes charts (hops) a
    // distance falls by no more than the two have moved. Forgotten as a step
    // begins, and when a body breaks (forgetApart).
    struct ParticleApart
    {
        float by = 0.0f; // so much farther than touching; 0: not known
        float travelled = 0.0f;
        int hops = 0;        // (its shape's, then)
        SpacePoint at, next; // where the particle was, and the next along its cord
    };
    struct ShapesApart
    {
        int hops = -1;            // the two's together, then; -1: nothing known
        std::vector<float> until; // per corner, the first's then the second's: clear until the two have travelled so far
        float least = 0.0f;       // the least of those
    };
    std::vector<ParticleApart> particlesApart;
    std::vector<ShapesApart> shapesApart;
    void forgetApart();
    // What the sums of many small moves and turns may be off by (units).
    static constexpr float ROUNDING = 0.02f;
    // What rounding may make of a distance in 3D, far from the space's middle (units).
    static constexpr float SURE = 0.1f;
    // Two particles in two cells this many of their reaches apart in 3D are
    // passed over (see collideParticles).
    static constexpr float SLACK = 1.05f;
    std::vector<NearWall> wallScratch;
    std::vector<Shape> shapeBodies;

    // Whether two particles meet (filters, and their bodies' self contact);
    // joined pairs never do.
    bool meet(int i, int j) const;
    std::vector<Particle> points;
    std::vector<Constraint> constraints;
    std::vector<int> freeConstraints; // removed constraints' slots
    // The constraints by island (indices in order, the largest island
    // first), found again when constraints are added or removed.
    std::vector<std::vector<int>> islands;
    bool islandsStale = true;
    void findIslands();
    void solve(Constraint &c, float h);
    void solveAll(float h);
    std::vector<Spring> springs;
    std::vector<Motion> held, letGo; // stepAlone's: the others held, then given back
    // A substep's motion of h seconds: each particle's velocity slowed by
    // its drag, then the particle moved along the space by it (the velocity
    // carried into the chart reached); fixed ones stopped.
    void moveParticles(std::vector<Particle> &moved, float h) const;
    std::vector<std::pair<int, int>> apart; // bodies that do not meet (lower id first)
    // Per particle, the particles a distance joins it to (they do not meet
    // in contacts).
    std::vector<std::vector<int>> joined;
    std::vector<std::vector<int>> passing; // per particle, those it never meets (setPassing)
    std::vector<char> selfContacts; // per body
    // Per body its breaking (setBreaking); whether any constraint broke
    // this substep (set by the solver's threads); how many have.
    std::vector<Breaking> breaking;
    std::vector<int> parents; // per body, the one it broke off from (-1: none)
    // (Copied with the world: an atomic alone cannot be.)
    struct Raised : std::atomic<bool>
    {
        using std::atomic<bool>::operator=;
        Raised() : std::atomic<bool>(false) {}
        Raised(const Raised &other) : std::atomic<bool>(other.load()) {}
    };
    Raised anyBroken;
    int broken = 0;
    const Breaking &breakingOf(int body) const
    {
        static const Breaking never;
        return body >= 0 && body < static_cast<int>(breaking.size()) ? breaking[body] : never;
    }
    // The constraints marked broken removed, each break's cost taken from
    // its particles' motion, the bodies hit split.
    void breakApart();
    // removeConstraint's work.
    void drop(int constraint);
    // A distance's share of the way to breaking at a length.
    float distanceShare(const Constraint &c, float length) const
    {
        const float stretch = breakingOf(points[c.a].body).stretch;
        if (stretch <= 0.0f || c.rest <= 0.0f)
            return 0.0f;
        const float strain = (length - c.rest) / c.rest;
        return strain > 0.0f ? strain / stretch : -strain / (COMPRESSION * stretch);
    }
    void split(const std::vector<int> &hit);
    std::vector<Touch> touches;
    int bodies = 0;
    float substepTime = 1.0f; // this substep's length (s), for shift

    void substep(float h, float ahead);
    // Which bodies sleep through this step (setMaySleep), found once what
    // is near what is known; then the pairs of sleepers dropped and the
    // awake constraints listed (only while something sleeps). h: the step.
    std::vector<uint8_t> maySleep, asleep; // per body
    std::vector<float> stillFor;           // per body: how long it has been still (s)
    std::vector<int> awakeConstraints;
    bool anyAsleep = false;
    void findSleepers(float h);
    // Shapes newly asleep stopped, those newly awake given their walls.
    void wakeShapes();
    // Each constraint's stacked word, once a step (markStacked): 1 while
    // its body's joins read far from their rests on average, 0 at ease.
    // The solver judges no breaking while the word is set: what a body
    // stacked at one point opens out through is not the body's shape, and
    // was broken by it. The measures are the solver's own (this only
    // reads the word).
    void markStacked();
    // The space's move and between, inline where it is flat.
    SpacePoint go(SpacePoint from, Vec2 v, Vec2 *carry, bool *mirrored = nullptr) const
    {
        return space.flat ? SpacePoint{from.cell, from.p + v} : space.move(from, v, carry, mirrored);
    }
    Vec2 towards(SpacePoint a, SpacePoint b) const { return space.flat ? b.p - a.p : space.between(a, b); }
    // The same, and the turn from a's chart into b's (none in one cell):
    // ParticleSpace::between's.
    Vec2 towards(SpacePoint a, SpacePoint b, Turn &turn) const
    {
        if (space.flat || a.cell == b.cell)
        {
            turn = {};
            return space.flat ? b.p - a.p : space.between(a, b);
        }
        return space.between(a, b, turn);
    }
    // The same, through a join's link (brought up to date first: see
    // ChartLink).
    Vec2 towards(SpacePoint a, SpacePoint b, Turn &turn, ChartLink &link) const
    {
        if (space.flat || a.cell == b.cell)
        {
            turn = {};
            return b.p - a.p;
        }
        if (link.from != a.cell || link.to != b.cell)
            space.link(link, a.cell, b.cell);
        return space.between(a, b, turn, link);
    }
    // v turned by turn, or back (the inverse), unless same.
    static Vec2 turnBy(Vec2 v, const Turn &turn, bool same) { return same ? v : turn.apply(v); }
    static Vec2 turnBack(Vec2 v, const Turn &turn, bool same) { return same ? v : turn.undo(v); }
    // Moves particle p by v (its chart) without changing its velocity (but
    // turning it into the chart it reaches): a contact's push out of a wall
    // or another particle. Taken as speed (shift), a push from an overlap
    // came out as overlap / substep time (1/1,920 s): two particles freed
    // where they were squashed together, or one squeezed between a wall and
    // a body, flew off at thousands of units/s. A contact's speed is its
    // own pass: the speed at which two particles still close taken off
    // (collideParticles), a wall's bounce (bounce).
    void place(Particle &p, Vec2 v) const;
    // Moves particle p by v (its chart), a correction: its velocity changed
    // by v over the substep's time (to at most CORRECTION_SPEED, or its
    // speed before if that was more), and carried along.
    void shift(Particle &p, Vec2 v) const;
    // The way two particles (i < j) that lie at one point are pushed apart,
    // in i's chart (a unit vector): the way between their spots on a
    // sunflower (spot k at √k, turned k golden angles), so a stack opens
    // out round its point, the same way every run.
    static Vec2 apartWay(int i, int j);
    // v, a vector in from's chart, as seen in to's (the turn between the
    // two charts, from the way each sees the other); v itself in one cell.
    Vec2 turnInto(const Particle &from, const Particle &to, Vec2 v) const;
    // A constraint put in a free slot or at the end; its index.
    int keep(const Constraint &c);
    void pullSprings(float h);
    void solveDistance(Constraint &c, float h);
    void solveAngle(Constraint &c, float h);
    void solvePin(const Constraint &c, float h);
    void solveShapeJoint(Constraint &c, float h);
    void solveShapeAngle(Constraint &c, float h);
    // The step's walls and pairs (see Nearby), for a step of h seconds.
    void gatherNearby(float h);
    // Per body, whether its joins are not being judged (markStacked): its
    // distances read far from their rests on average.
    std::vector<float> stackedBody;
    void collideWalls(int index);
    // Per particle, where it stood once the walls had last had it (cell -1:
    // not yet): the side of them it is kept on (collideWalls).
    std::vector<SpacePoint> stood;
    bool stoodAt(int index, Vec2 &from);
    void keepSide(int index);
    // The cords (addCord): their particles in order, where each was at the
    // end of the last substep (no link newly across a wall), the links'
    // lengths as made, which particles keepCords put back this substep,
    // whether any wall is near it this step (else the walls are passed
    // over), and whether a link of it was past GAPING or under CLOSED at the
    // end of the last substep's walls (tightenCords).
    struct Cord
    {
        std::vector<int> chain;
        std::vector<SpacePoint> was;
        std::vector<float> rest;
        std::vector<char> back;
        bool near = false, taut = false;
    };
    std::vector<Cord> cords;
    // Per particle (gatherCords): whether it is of a cord, the next one of it
    // and the one before (-1: none); how far its link on to the next is
    // stretched (1: at rest); and, a cord's first particle only, the most
    // stretched of its links.
    std::vector<uint8_t> corded;
    std::vector<int> cordNext, cordLast;
    std::vector<float> gape, worst;
    // Past GAPING a link is tightened again (tightenCords), guarded against
    // what could be driven in between its ends (collideLinkParticle), and
    // slides along walls and bends as far as it must (hauledTaut); under
    // CLOSED it is held open (two particles on one spot made a kink the limb
    // crossed itself in). Past CAUGHT the shape the cord's root is joined to
    // is held back by it (solveShapeJoint): a head thousands of times a
    // limb's weight drew one caught fast out like gum.
    static constexpr float GAPING = 1.15f, CLOSED = 0.7f, CAUGHT = 1.6f;
    // Whether a link at this particle is past GAPING.
    bool hauledTaut(int particle) const
    {
        return corded[particle] && (gape[particle] > GAPING || (cordLast[particle] >= 0 && gape[cordLast[particle]] > GAPING));
    }
    // A cord's particle pressed against a wall this substep (collideWalls,
    // pushOffCorners): the way out of it, in its chart then; and whether one
    // is so pressed that a push along n (its chart) would drive it into the
    // wall (the cosine between past PINNED): it does not give, what pushes it
    // does (a heavy head or ball squeezed it through, or its links apart).
    struct Pressed
    {
        int particle, cell;
        Vec2 out;
    };
    std::vector<Pressed> pressed;
    static constexpr float PINNED = 0.5f;
    bool pinned(int particle, Vec2 n) const;
    bool rootwards = false; // (tightenCords' way this substep)
    void gatherCords();
    void tightenCords();
    void collideCords();
    void pushOffCorners(const Cord &cord, size_t from, size_t to);
    void collideLinkParticle(int link, int particle);
    void keepCords();
    const std::vector<NearWall> &wallsBy(int index);
    bool acrossWall(int index, Vec2 a, Vec2 b, Vec2 wasA, Vec2 wasB);
    void collideParticles();
    // The walls' corners within reach of p (in its chart), into out (the
    // ends of the walls wallsNear gives that lie within reach).
    void cornersNear(SpacePoint p, float reach, std::vector<Vec2> &out);
    // The shapes' motion over a substep of h seconds (as moveParticles').
    void moveShapes(float h);
    // A shape's middle moved by v (its chart), its axis and velocity
    // carried into the chart reached.
    void carryAlong(Shape &s, Vec2 v) const;
    // A shape's corners placed again if it has moved (ShapeNear::placed).
    ShapeNear &placedShape(int shape);
    // A contact's hold on a shape: the point's arm (in the middle's chart)
    // and the turn from the middle's chart into the chart the contact is
    // measured in; its weight along n there (1/M + (r × n)² / I), its
    // velocity there, a push of Δλ along n (the point moves its weight × Δλ:
    // the middle moved, its axis turned) and an impulse along n.
    struct Hold
    {
        int shape;
        Vec2 arm;
        Turn turn;
    };
    float weightAt(const Hold &h, Vec2 n) const;
    Vec2 velocityAt(const Hold &h) const;
    void pushAt(const Hold &h, Vec2 n, float lambda);
    void impulseAt(const Hold &h, Vec2 n, float impulse);
    // A contact told of (contacts): pushed apart at that point by an impulse,
    // that closed at such a speed, part at such and slide at such.
    void tell(int a, int b, int particle, SpacePoint at, float impulse, float closing, float parting, float slide);
    std::vector<Contact> contactsTold;
    // A shape's point placed for a shape kind (from where it lay last),
    // and a correction there: the point moved by its weight × lambda along
    // n (its chart), the shape's velocity and spin changed by it over the
    // substep's time (as shift's for a particle).
    ShapePoint constraintPoint(Constraint &c) const;
    void shiftAt(const Hold &h, Vec2 n, float lambda);
    // The shapes' contacts: each corner against the walls, each side
    // against the walls' corners, the particles and the other shapes
    // against their outlines.
    void collideShapes();
    void collideShapeWalls(int shape);
    void collideShapeParticle(int shape, int particle, ParticleApart &apart);
    bool collideShapeLink(int shape, int a, int b, const std::vector<Vec2> &to, const std::vector<Turn> &turns);
    void collideShapeShape(int a, int b, ShapesApart &apart);
    // Whether a shape meets a particle, or another shape (the filters as
    // meet's).
    bool meetsShape(int shape, const Particle &p) const;
    bool shapesMeet(int a, int b) const;
    // Particles pushed off the obstacles, as they are `ahead` seconds
    // before the end of the step.
    void collideObstacles(float ahead);
    // The solids (see above): moved over a substep of h seconds; the
    // particles and shapes that may meet each within the step (found with
    // the pairs: their 3D distances within its extent and their reaches);
    // each particle, and each shape's corners and sides, pushed out.
    void moveSolids(float h);
    std::vector<std::pair<int, int>> solidParticles, solidShapes;
    void gatherSolids(float stepTime);
    void collideSolids();
    void collideSolidShape(int solid, int shape);
    // The push a point within reach of a solid's cross-section needs
    // (none: false): its way out (a unit vector in at's chart), how far,
    // and how fast the cross-section's edge moves out along that way.
    bool solidPush(const Solid &solid, SpacePoint at, glm::vec3 position, float reach, Vec2 &out, float &push,
                   float &edgeSpeed) const;
    void bounce();
};

} // namespace mobius
