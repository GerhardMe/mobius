#pragma once
#include "mobius/particles/particle_space.hpp"
#include "mobius/core/thread_pool.hpp"
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <type_traits>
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
// mask holds WALLS. A body's edges (addEdge: a side solid along its
// length) meet the particles of other bodies and the walls' corners.
// ---------------------------------------------------------------------------
class ParticleWorld
{
public:
    explicit ParticleWorld(const ParticleSpace &space)
        : space(space), longJoin(KEPT_JOIN_CELLS * space.cellSize())
    {
    }

    // A particle: where it is, its velocity (units/s, in its own chart),
    // 1 / its mass (0: fixed), its radius, its drag (1/s: how quickly the
    // water slows it), its body, and what it meets (see above).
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
    };
    static constexpr uint32_t WALLS = 1u << 31; // in a mask: meets the walls

    // A new body (a group of particles held together; selfContact false:
    // its particles never meet each other); its id.
    int addBody(bool selfContact = true)
    {
        selfContacts.push_back(selfContact);
        breaking.emplace_back();
        constraintsChanged = true;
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
        constraintsChanged = true;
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
    // An edge: a side of a body made solid along its length, between two of
    // its particles (a capsule: as thick as each end's radius at that end,
    // and between them in step), so a long side needs no particles along
    // it (a shape's corners, plan step 10). What holds its ends apart is
    // the body's joins, as ever; the edge only meets things: a particle of
    // another body against it (pushed apart from its nearest point, the
    // push shared between the particle and the edge's two ends by where
    // along the edge it falls, so the body turns as it should), and the
    // walls' corners (a pillar between its ends). Measured in the chart of
    // what it is tested against (a particle's: its ends as the space sees
    // them from there; a corner's: an end's), a straight segment there.
    // Its index. A world with edges steps on the CPU (the GPU's physics
    // has none yet: plan, 10d).
    struct Edge
    {
        int a, b;
    };
    int addEdge(int a, int b);
    const std::vector<Edge> &edgeList() const { return edges; }
    // Removes a body: its constraints and the springs on it gone, its
    // particles held still, meeting nothing and marked gone (they keep
    // their places in particles(): indices stay as they are; not drawn).
    void removeBody(int body);
    // Removes a constraint: its slot is taken by the next one added (a
    // distance's particles meet again).
    void removeConstraint(int constraint);
    // The force a distance pulled or pushed with in the last substep
    // (mass × units / s²): what a grip holding a body bears.
    float constraintForce(int constraint) const
    {
        read();
        return constraints[constraint].force;
    }
    // Makes two bodies' particles not meet (a body an arm grips and the
    // arm, as Box2D's filter joints), or meet again.
    void setApart(int bodyA, int bodyB, bool apart);

    // A spring (see above): its particle (-1: none), the point it pulls
    // towards and that point's velocity (units/s, in the particle's
    // chart; the point is moved along by it each substep), its stiffness
    // (force per unit), damping (force per unit/s of the particle's
    // velocity relative to the point's) and the most force it pulls with;
    // and the particle that takes the opposite force (-1: none: the point
    // is fixed to the walls), so a spring between two things (an arm's tip
    // and the head it is held to) moves them both and not their middle.
    struct Spring
    {
        int particle = -1, reaction = -1;
        SpacePoint target;
        Vec2 targetVelocity = {0.0f, 0.0f};
        float stiffness = 0.0f, damping = 0.0f, maxForce = 0.0f;
    };
    int addSpring(const Spring &s);
    void removeSpring(int s) { springs[s].particle = -1; }
    Spring &spring(int s) { return springs[s]; }
    // A changed rest angle for an angle constraint (radians), its shape
    // (the angle it was made at), and its stiffness, damping and limit
    // changed (a held arm's looser shoulder).
    void setAngle(int constraint, float rest)
    {
        pull();
        constraints[constraint].rest = rest;
        constraintsChanged = true;
    }
    // Rest angles for several angle constraints (constraint, radians) at
    // once, as setAngle, but nothing fetched from the GPU (patched there, as
    // setMotion): what a body's muscles set each frame (bendLimb).
    void setAngles(const std::vector<std::pair<int, float>> &rests);
    float restAngle(int constraint) const
    {
        read();
        return constraints[constraint].rest;
    }
    float shapeAngle(int constraint) const
    {
        read();
        return constraints[constraint].shape;
    }
    void setAngleSpring(int constraint, float compliance, float damping, float limit)
    {
        pull();
        Constraint &c = constraints[constraint];
        c.compliance = space.flat ? compliance : std::max(compliance, angleFloor);
        c.damping = damping;
        c.limit = limit;
        constraintsChanged = true;
    }
    // An angle constraint's angle now (as last solved: unwrapped).
    float angleNow(int constraint) const
    {
        read();
        return constraints[constraint].last;
    }

    // Advances the world by dt seconds.
    void step(float dt);

    // Particles' velocity and inverse mass set outright, each to its own
    // (Motion), without fetching the GPU's world: patched there if it is
    // newer (the rest of each particle, its place above all, left as the
    // GPU has it), else changed here. What a frame may do with the physics
    // on the GPU without waiting for it.
    struct Motion
    {
        int particle;
        Vec2 velocity;
        float inverseMass;
    };
    void setMotion(const std::vector<Motion> &motions);
    // A body stopped: its particles' velocities zeroed (setMotion: nothing
    // fetched). A held body let go where it was put.
    void stopBody(int body);
    // One step of dt with only `body` moving: every other particle held
    // still for it (its mass taken away, as a fixed particle's, and its
    // velocity kept aside and put back after), so the body still meets the
    // walls and the others while time stands for them (a body dragged while
    // the world is paused). Nothing fetched (setMotion): on the GPU, the
    // others' velocities put back are those read (with lateReads, the step
    // before's copy: the same while the world is not stepped otherwise).
    void stepAlone(int body, float dt) { stepAlone(std::vector<int>{body}, dt); }
    // The same with several bodies moving (a jointed body's parts).
    void stepAlone(const std::vector<int> &bodies, float dt);

    const std::vector<Particle> &particles() const
    {
        read();
        return points;
    }
    std::vector<Particle> &particles()
    {
        pull();
        pointsChanged = true; // it may be changed: given to the GPU again
        return points;
    }
    // The particles as kept here, not fetched from the GPU: their bodies,
    // radii and masses are this world's own (the GPU never changes them),
    // their places and speeds as of the last fetch. For the GPU's
    // bookkeeping after a break (GpuPhysics::giveBodies), which must not
    // wait: particles() const fetched the world in the middle of a frame,
    // and stepped differently after (drift.json's breaks).
    const std::vector<Particle> &particlesKept() const { return points; }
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

    // Calls f(a, b) for each distance constraint's particles (to draw them).
    template <typename F>
    void forEachDistance(F f) const
    {
        read();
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
        read();
        for (const Constraint &c : constraints)
            if (c.kind == Kind::Distance)
                f(c.a, c.b, distanceShare(c, towards(points[c.a].at, points[c.b].at).length()));
    }
    template <typename F>
    void forEachAngleStrain(F f) const
    {
        read();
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

    // The constraints as held (public for the GPU's solver, which holds
    // them as they are: 4-byte numbers, see the asserts below).
    enum class Kind : int32_t
    {
        None, // removed
        Distance,
        Angle,
        Pin
    };
    struct Constraint
    {
        Kind kind;
        int a, b, c;         // distance: a, b; angle: i (a), j (b), k (c); pin: a
        float rest;          // distance or angle
        float compliance;
        SpacePoint target;   // pin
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
        // read far from their rests on average. The GPU's joins read the
        // same word (Mark).
        uint32_t stacked = 0;
        // How its other particles' charts lie in the one it measures from
        // (distance: b's in a's; angle: i's and k's in j's), kept between
        // substeps (see ChartLink).
        ChartLink link[2] = {};
    };
    // A body's breaking (setBreaking).
    struct Breaking
    {
        float stretch = 0.0f, bend = 0.0f, energy = 0.0f;
    };

    // The physics on the GPU (gpu/gpu_physics.hpp; plan, step 6), if set:
    // the world's particles and constraints held there, every substep of a
    // step done there (motion, constraints, walls, contacts, bounce), and
    // nothing read back unless asked: the world fetches them (pull) when
    // anything here reads or changes them (particles(), strain(), adding,
    // removing, ...), and gives them again (upload) before the next step if
    // it changed them (Thunderbolt to an eGPU: the data stay there). A
    // break is done there in the substep it happens (the constraint off,
    // the angles resting on a distance with it, its cost taken from its
    // particles' motion); after each frame only which constraints broke is
    // read, a frame late (nothing waits), and the bookkeeping done here
    // (the bodies split) is given back as patches (settle). Springs of a
    // grab's kind step there (setSprings); obstacles and other springs make
    // a step fall back to the CPU. A particle's velocity and mass can be
    // set there without fetching (setMotion: a grab let go, stepAlone).
    struct Gpu
    {
        virtual ~Gpu() = default;
        // The world's particles; with constraints, its constraints too and
        // what goes with them (the bodies' breaking, who meets whom).
        virtual void upload(const ParticleWorld &world, bool constraints) = 0;
        // One step: its walls and pairs gathered, then `substeps` substeps
        // of h seconds.
        virtual void step(float h, int substeps, float friction, float restitution) = 0;
        // The constraints that broke on their own (indices), read a frame
        // late so nothing waits: those of the frames stepped before the
        // last. False if more broke than are kept (fetch them: download
        // marks them, broken 1; 2: an angle gone with its arm).
        virtual bool broken(std::vector<int> &list) = 0;
        // The bookkeeping of breaks given back: the constraints removed
        // (dropped), the particles given other bodies (particle, body), and
        // the constraints' arrangement made again from these (their kinds
        // and particles; the rest of them is newer on the GPU, kept).
        virtual void settle(const ParticleWorld &world, const std::vector<Constraint> &constraints,
                            const std::vector<int> &dropped, const std::vector<std::pair<int, int>> &bodies) = 0;
        // Breaks not read yet forgotten (the world fetched everything:
        // they are marked in the constraints).
        virtual void forget() = 0;
        // The springs to pull with in the steps to come (those with a
        // particle; each on a particle of its own, no reaction, its target
        // still: the grab's; others step on the CPU).
        virtual void setSprings(const std::vector<Spring> &springs) = 0;
        // Particles' velocities and inverse masses written (setMotion),
        // after what was sent before and before the steps to come.
        virtual void setMotion(const std::vector<Motion> &motions) = 0;
        // Angle constraints' rest angles written (setAngles), as setMotion.
        virtual void setRests(const std::vector<std::pair<int, float>> &rests) = 0;
        // A copy of the particles and the angles' last turn made after the
        // step just dispatched (snap), and the last copy read into these
        // (seen: the window draws, then steps, so it was made a frame
        // before and is done): SEEN_NONE if there is none, or it is of
        // other particles; SEEN_LAST if the last made was read; SEEN_OLDER
        // if not without waiting (GpuPhysics::waitForBreaks off), an older
        // one read or none new (these left as they were): ask again.
        enum Seen
        {
            SEEN_NONE,
            SEEN_LAST,
            SEEN_OLDER
        };
        virtual void snap() = 0;
        virtual Seen seen(std::vector<Particle> &points, std::vector<Constraint> &constraints) = 0;
        virtual void download(std::vector<Particle> &points, std::vector<Constraint> &constraints) = 0;
    };
    Gpu *gpu = nullptr;
    // The GPU to step on from now (nullptr: the CPU), while running: what
    // the GPU holds fetched first (it is newer: this waits for it), given
    // to the new one at its first step.
    void setGpu(Gpu *to);
    // With the GPU: what only reads (particles() const, strain(), the
    // strains, the angles) given as it was a step before, not fetched
    // (waiting for the GPU to finish, then handing everything back): the
    // window's way, drawn a frame late. Anything that changes the world
    // still fetches it first. Off (the checks): read as it is now.
    bool lateReads = false;
    // Whether the GPU's copy is the world as it is (nothing changed here
    // since given, and stepped there: what it draws is right).
    bool gpuCurrent() const { return gpu && !pointsChanged && !constraintsChanged && gpuCanStep(); }
    // What the GPU's physics reads (see Gpu).
    const std::vector<Constraint> &constraintList() const
    {
        pull();
        return constraints;
    }
    bool selfContact(int body) const { return body < 0 || body >= bodies || selfContacts[body] != 0; }
    const std::vector<std::pair<int, int>> &apartBodies() const { return apart; }
    const std::vector<int> &joinedTo(int particle) const { return joined[particle]; }
    int bodyCount() const { return bodies; }
    // A substep's motion of h seconds, on the CPU: each particle's velocity
    // slowed by its drag, then the particle moved along the space by it
    // (the velocity carried into the chart reached); fixed ones stopped.
    void moveParticles(std::vector<Particle> &moved, float h) const;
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
    // Joins longer than this (level units) keep their chart link and carry
    // it as their particles move (solveDistance): a join as long as this
    // against the cells spans enough of them that the search between its
    // ends has room to take another path, which jolts the measure by up to
    // a unit each time an end crosses a cell (10a, 10b). Short joins are
    // measured as before, the shortest way searched each time the cells
    // change, so nothing that never jolts changes. From the space's cells
    // (ParticleSpace::cellSize); 0 where there are none (the flat level).
    float longJoin;
    // What makes a join long, in cells (see longJoin): three — a shape's
    // joins are four and more across (a triangle of side 60 over the
    // hump's seven-unit cells), and the lattices' four-unit joins are
    // under two, where the search has no room to take another path (the
    // ordinary scenes' timelines stay the same line for line).
    static constexpr float KEPT_JOIN_CELLS = 3.0f;
    // The most a kept join's measure may sit over the searched way before
    // its link is searched afresh (solveDistance): past this the path the
    // link holds has gone the long way round (a cone point passed between
    // the particles), not the surface's doing (the strain of a shape over
    // the hump wanders by more, and the search's own answers differ by
    // hairs between near-equal paths: both well under this). A measure
    // under the searched way is left: the straight line to the unfolded
    // other end cutting short across the link's strip (left open, 10b).
    static constexpr float KEPT_OVER = 0.002f;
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
    std::vector<std::pair<int, int>> pairs;
    float margin = 0.0f; // how far the walls and pairs reach beyond touching
    // Found with them, for the edges: the particles that may touch each
    // edge within the step (edge, particle; in edge order, then particle),
    // and per edge the walls' corners near it, per end (in that end's
    // chart, and that chart's cell: asked again should it cross into
    // another; reach: how far from the end they were asked for).
    std::vector<std::pair<int, int>> edgePairs;
    struct EdgeCorners
    {
        int cell[2] = {-1, -1};
        float reach = 0.0f;
        std::vector<Vec2> corners[2];
    };
    std::vector<EdgeCorners> edgeCorners;
    std::vector<NearWall> wallScratch;
    std::vector<Edge> edges;

    // Whether two particles meet (filters, and their bodies' self contact);
    // joined pairs never do.
    bool meet(int i, int j) const;
    std::vector<Particle> points;
    std::vector<Constraint> constraints;
    std::vector<int> freeConstraints; // removed constraints' slots
    bool constraintsChanged = true; // since the GPU was last given them
    bool pointsChanged = true;      // likewise
    bool onGpu = false;             // the GPU's are newer than these
    // The GPU's particles and constraints fetched, if newer (see Gpu).
    void pull() const;
    // For reading only: pull, or with lateReads the last copy seen (once a
    // step; pulled if there is none).
    void read() const;
    mutable bool looked = false;
    // Whether the GPU can step the world: no obstacles, no edges (plan,
    // 10d), springs only of the grab's kind (see Gpu::setSprings).
    bool gpuCanStep() const;
    void stepOnGpu(float h, int steps);
    // The constraints by island (indices in order, the largest island
    // first), found again when constraints are added or removed.
    std::vector<std::vector<int>> islands;
    bool islandsStale = true;
    void findIslands();
    void solve(Constraint &c, float h);
    void solveAll(float h);
    std::vector<Spring> springs;
    std::vector<Motion> held, letGo; // stepAlone's: the others held, then given back
    std::vector<std::pair<int, int>> apart; // bodies that do not meet (lower id first)
    // Per particle, the particles a distance joins it to (they do not meet
    // in contacts).
    std::vector<std::vector<int>> joined;
    std::vector<char> selfContacts; // per body
    // Per body its breaking (setBreaking); whether any constraint broke
    // this substep (set by the solver's threads); how many have.
    std::vector<Breaking> breaking;
    std::vector<int> parents; // per body, the one it broke off from (-1: none)
    std::atomic<bool> anyBroken{false};
    int broken = 0;
    const Breaking &breakingOf(int body) const
    {
        static const Breaking never;
        return body >= 0 && body < static_cast<int>(breaking.size()) ? breaking[body] : never;
    }
    // The constraints marked broken removed (those marked 2, angles gone
    // with an arm on the GPU, only cleared: their arm takes them), each
    // break's cost taken from its particles' motion unless it was (on the
    // GPU), the bodies hit split. What it removed and moved is kept in
    // dropped and rebodied (for the GPU: settle).
    void breakApart(bool costTaken = false);
    // removeConstraint without fetching (the GPU's bookkeeping), noted in
    // dropped.
    void drop(int constraint);
    std::vector<int> dropped, brokenList;
    std::vector<std::pair<int, int>> rebodied; // particle, its new body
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
    // Each constraint's stacked word, once a step (markStacked): 1 while
    // its body's joins read far from their rests on average, 0 at ease.
    // The solver judges no breaking while the word is set: what a body
    // stacked at one point opens out through is not the body's shape, and
    // was broken by it. The measures are the solver's own (this only
    // reads the word); the GPU's joins read the same word (Mark).
    void markStacked();
    // The space's move and between, inline where it is flat.
    SpacePoint go(SpacePoint from, Vec2 v, Vec2 *carry) const
    {
        return space.flat ? SpacePoint{from.cell, from.p + v} : space.move(from, v, carry);
    }
    Vec2 towards(SpacePoint a, SpacePoint b) const { return space.flat ? b.p - a.p : space.between(a, b); }
    // The same, and the turn from a's chart into b's (cos, sin; none in one
    // cell): ParticleSpace::between's.
    Vec2 towards(SpacePoint a, SpacePoint b, Vec2 &turn) const
    {
        if (space.flat || a.cell == b.cell)
        {
            turn = {1.0f, 0.0f};
            return space.flat ? b.p - a.p : space.between(a, b);
        }
        return space.between(a, b, turn);
    }
    // The same, through a join's link (brought up to date first: see
    // ChartLink).
    Vec2 towards(SpacePoint a, SpacePoint b, Vec2 &turn, ChartLink &link) const
    {
        if (space.flat || a.cell == b.cell)
        {
            turn = {1.0f, 0.0f};
            return b.p - a.p;
        }
        if (link.from != a.cell || link.to != b.cell)
            space.link(link, a.cell, b.cell);
        return space.between(a, b, turn, link);
    }
    // The same, for a join that keeps its link: the link carried over to
    // the cells it now measures between when it can be (its measure then
    // does not jump as an end crosses a cell; see carryLink), searched
    // afresh when it cannot. Only a long join (longJoin) calls this way;
    // the rest measure as the one above, so nothing that never jolts
    // changes.
    Vec2 towards(SpacePoint a, SpacePoint b, Vec2 &turn, ChartLink &link, bool keep) const
    {
        if (space.flat || a.cell == b.cell)
        {
            turn = {1.0f, 0.0f};
            return b.p - a.p;
        }
        if (link.from != a.cell || link.to != b.cell)
        {
            const ChartLink was = link;
            if (!keep || !space.carryLink(link, a.cell, b.cell))
            {
                link = was;
                space.link(link, a.cell, b.cell);
            }
        }
        return space.between(a, b, turn, link);
    }
    // v turned by turn (cos, sin), or back (the inverse), unless same.
    static Vec2 turnBy(Vec2 v, Vec2 turn, bool same) { return same ? v : Vec2{turn.x * v.x - turn.y * v.y, turn.y * v.x + turn.x * v.y}; }
    static Vec2 turnBack(Vec2 v, Vec2 turn, bool same) { return same ? v : Vec2{turn.x * v.x + turn.y * v.y, -turn.y * v.x + turn.x * v.y}; }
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
    // The step's walls and pairs (see Nearby), for a step of h seconds.
    void gatherNearby(float h);
    // Per body, whether its joins are not being judged (markStacked): its
    // distances read far from their rests on average.
    std::vector<float> stackedBody;
    void collideWalls(int index);
    void collideParticles();
    // The edges' contacts (see Edge): the step's particles against them,
    // then each against the walls' corners near it.
    void collideEdges();
    void collideEdgeCorners(int edge);
    // The walls' corners within reach of p (in its chart), into out (the
    // ends of the walls wallsNear gives that lie within reach).
    void cornersNear(SpacePoint p, float reach, std::vector<Vec2> &out);
    // Whether particle k meets edge e (of another body; the filters as
    // meet's, against the edge's first end).
    bool meetsEdge(int k, const Edge &e) const;
    // Particles pushed off the obstacles, as they are `ahead` seconds
    // before the end of the step.
    void collideObstacles(float ahead);
    void bounce();

    // The particles and constraints are held as the GPU will hold them
    // (plan, step 6): plain records of 4-byte numbers (no bool, no 1-byte
    // enum), so a buffer is a copy of the array, read by the same offsets.
    static_assert(sizeof(Particle) == 48 && alignof(Particle) == 4 && std::is_trivially_copyable_v<Particle>,
                  "Particle: 4-byte numbers, as the GPU reads them");
    static_assert(sizeof(Constraint) == 120 && alignof(Constraint) == 4 && std::is_trivially_copyable_v<Constraint>,
                  "Constraint: 4-byte numbers, as the GPU reads them");
    static_assert(sizeof(Edge) == 8 && alignof(Edge) == 4 && std::is_trivially_copyable_v<Edge>,
                  "Edge: 4-byte numbers, as the GPU will read them");
};

} // namespace mobius
