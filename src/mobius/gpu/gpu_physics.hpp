#pragma once
#include "mobius/particles/particle_world.hpp"
#include "mobius/gpu/body_drawer.hpp"
#include "mobius/gpu/gpu_device.hpp"
#include <array>
#include <memory>
#include <utility>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// GpuPhysics — the world's physics on the GPU (docs/DESIGN.md), for
// ParticleWorld::gpu. Everything stays there: the mesh (SurfaceParticle-
// Space's cells, MeshCell) and the walls go up once, the particles and
// constraints when the CPU changed them, and nothing comes back but a few
// counters a frame (how many constraints broke) and what the world asks
// for (download): on an eGPU behind Thunderbolt the copies, not the work,
// would cost the time.
//
// A step: its pairs and walls gathered (ParticleWorld::gatherNearby: the
// fastest particle's speed for the margin, the particles counted into the
// grid's buckets, the counts summed, the particles filed, then each
// particle's neighbours within reach, in index order, and the walls within
// its reach), then its substeps, each a few dispatches:
// - motion: a thread a particle (ParticleWorld::moveParticles).
// - joins: a workgroup a batch of bodies (islands: no constraint joins two,
//   so a workgroup needs no other's results), the batch's constraints by
//   colour (greedy: no two of a colour share a particle), a thread a
//   constraint, a barrier between colours.
//   (A dispatch a colour, as first tried, cost ~25 µs each: 28 a substep
//   left the GPU waiting.) A body of more particles than a workgroup holds
//   is cut into pieces, a workgroup each, and the constraints across the
//   cuts solved by a second dispatch (cut again if need be: phases).
// - walls: a thread a particle (ParticleWorld::collideWalls), each touch
//   kept for the bounce.
// - contacts: a thread a particle summing the pushes and the closing
//   speed's share from each neighbour as they stood (Jacobi, where the CPU
//   goes pair by pair), then each particle moved by its sum.
// - bounce: a thread a particle, its touches in order.
// The CPU's line for line otherwise (solveDistance, solveAngle, solvePin,
// shift, the links and their search; wallsNear; walls; bounce): near its
// results, not the same (another order, so another rounding). A constraint
// past breaking is marked and skipped from then on, the angles resting on
// a distance with it, its cost taken from its particles' motion there and
// then (ParticleWorld::breakApart's), and it is listed; after each frame
// the list is copied out behind a fence and read after the next frame
// (broken: nothing waits), the world's bookkeeping given back as patches
// (settle). On OpenGL 4.3 (init: a current context, GpuContext) or WebGPU
// (initWebGpu: webgpu_device.hpp): the same steps, the device's (GpuDevice)
// the calls and the shaders' language.
// ---------------------------------------------------------------------------
class GlDevice;
class GpuPhysics final : public ParticleWorld::Gpu, public BodyDrawer
{
public:
    GpuPhysics() = default;
    GpuPhysics(const GpuPhysics &) = delete;
    GpuPhysics &operator=(const GpuPhysics &) = delete;
    ~GpuPhysics() override;

    // On OpenGL: the shaders built, the mesh and walls uploaded; false, said
    // why, if not.
    bool init(const SurfaceParticleSpace &space);
    // On the device given (made by the caller: WebGpuDevice), the rest as init.
    bool start(std::unique_ptr<GpuDevice> device, const SurfaceParticleSpace &space);
    // The device (on WebGPU, where drawBodies leaves the bodies' triangles:
    // WebGpuDevice::buffer(BODY_VERTICES); on OpenGL drawBodies names it).
    GpuDevice *gpuDevice() const { return device.get(); }
    void upload(const ParticleWorld &world, bool constraints) override;
    void step(float h, int substeps, float friction, float restitution) override;
    bool broken(std::vector<int> &list) override;
    void settle(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &constraints,
                const std::vector<int> &dropped, const std::vector<std::pair<int, int>> &bodies) override;
    void forget() override;
    void setSprings(const std::vector<ParticleWorld::Spring> &springs) override;
    void setMotion(const std::vector<ParticleWorld::Motion> &motions) override;
    void setRests(const std::vector<std::pair<int, float>> &rests) override;
    void snap() override;
    bool drawBodies(const Look &look, unsigned &buffer, int &vertices) override;
    Seen seen(std::vector<ParticleWorld::Particle> &points,
              std::vector<ParticleWorld::Constraint> &constraints) override;
    void download(std::vector<ParticleWorld::Particle> &points,
                  std::vector<ParticleWorld::Constraint> &constraints) override;

    // What fell short so far (read with broken()): links the search did not
    // reach within UNFOLD_MOST triangles (3D offset taken), particles whose
    // walls were more than MOST_WALLS or whose search for them ran past
    // WALL_QUEUE triangles, neighbours past MOST_NEIGHBOURS, touches past
    // MOST_TOUCHES.
    unsigned lostLinks = 0, lostWalls = 0, lostNeighbours = 0, lostTouches = 0;
    // The colours and batches now; the GPU's own time (ms, a timer round
    // each step's dispatches, read when done: of timed steps) and steps so
    // far.
    int colourCount = 0, batchCount = 0;
    // The joins' dispatches (first batch, batches), all of batches in shared
    // memory; the batches past sharedBatches are solved where they are.
    std::vector<std::array<int, 2>> phases;
    int sharedBatches = 0;
    double gpuMs = 0.0;
    long steps = 0, timed = 0;

    // KEPT: the searches' answers kept on the GPU (as the CPU keeps them),
    // slots of a hash table (28 bytes each: 28 MB); MOST_REQUESTS: pairs
    // not kept yet asked for in a substep, at most (more: asked again).
    static constexpr int KEPT = 1 << 20, MOST_REQUESTS = 4096;
    static constexpr int UNFOLD_MOST = 512, MOST_WALLS = 16, WALL_QUEUE = 64, MOST_NEIGHBOURS = 32,
                         MOST_TOUCHES = 4;
    // Breaks listed in a frame, at most (more: the world fetches them all;
    // the 71 × 71 lattice's crash broke ~2,000 in one).
    static constexpr int MOST_BREAKS = 16384;
    // A batch: islands packed up to BATCH constraints and MOST_SHARED
    // particles, its particles held in the workgroup's shared memory while
    // it solves (a read there ~30 cycles; from the GPU's memory, waited
    // for, hundreds: one workgroup's colours one after the other were
    // 0.6 ms a substep so). An island of more particles is cut into pieces
    // (arrange); a batch alone, its particles where they are, only if MOST_PHASES of cutting it left
    // constraints over (see arrange).
    static constexpr int BATCH = 1024, MOST_SHARED = 256, MOST_PHASES = 6;
    // Threads a batch's workgroup solves with (a colour's constraints
    // shared among them).
    static constexpr int JOIN_THREADS = 128;

    // Each dispatch timed apart (waiting for each: slower), for the check.
    bool profile = false;
    // Whether broken() waits for the breaks copied out a frame before (on:
    // the checks, the same breaks read at the same step every run). Off (a
    // window, a page): if they are not back yet they are read a frame
    // later, nothing copied meanwhile (the GPU's list goes on filling), so
    // the CPU never waits for the GPU; when they are read then depends on
    // the GPU's speed, so runs may differ. Off, the snapshots do not wait
    // either: seen reads the newest copy back (none back: none new), and
    // snap never writes over a copy on its way nor over the newest back (in
    // the browser a mapping takes two or three frames: each copy made over
    // the last, none was ever read); a snapshot skipped so is made when a
    // slot is free, if nothing stepped since (seen), so a paused world's
    // copy catches up.
    bool waitForBreaks = true;
    static const char *programName(int program);

    enum Program
    {
        MOVE,
        JOINS,
        JOINS_BIG,
        MARK,
        MARK2,
        WALLS,
        CONTACTS,
        SETTLE,
        PREPARE,
        COUNT,
        SCAN,
        FILING,
        GATHER,
        SEARCH,
        PATCH,
        SPRINGS,
        LASTS,
        GATHER_WALLS,
        DRAW,
        PROGRAMS
    };
    double profileMs[PROGRAMS] = {};
    long profileCount[PROGRAMS] = {};

private:
    std::unique_ptr<GpuDevice> device;
    GlDevice *glDevice = nullptr; // the device, if OpenGL's (it draws)
    size_t particleCount = 0, constraintCount = 0, buckets = 0;
    float widest = 0.0f; // the largest radius
    float longJoin = 0.0f; // joins past it keep their chart link (ParticleWorld::longJoin)
    int bodyCount = 0, meetJoined = 0, meetList = 0, meetApart = 0, apartCount = 0;
    // The order buffer: the constraints by batch and colour, then each one's
    // particles' slots (in its batch's shared memory, or their indices),
    // then each batch's particles (start, count), then those particles.
    int slotsAt = 0, rangesAt = 0, listAt = 0, restsAt = 0;
    // Whether the flags and the frame's breaks were copied out (readback
    // slot 0; read after the next frame).
    bool flagsAsked = false;
    // The snapshots (snap, seen: readback slots 1 and 2): made in turn
    // (latest: the last made; made: how many since forget, so whether the
    // one before it is there), each with what it holds (particles,
    // constraints).
    size_t snapPoints[2] = {}, snapConstraints[2] = {};
    int latest = 0, made = 0;
    // Not waiting (waitForBreaks off): whether a copy was asked into each
    // slot since forget (it may be on its way), the count `made` it was,
    // and whether the last was skipped (no slot free: made when one is).
    bool snapAsked[2] = {}, owed = false;
    int snapAt[2] = {};
    int freeSnapSlot();
    // The surface's walls as given (re-given when its walls change: a shape
    // frozen), and the springs this frame.
    const SurfaceParticleSpace *space = nullptr;
    int wallsVersion = -1, springCount = 0;
    void giveWalls();
    void giveBodies(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &constraints);
    std::vector<int> meetGiven; // the meet list as given, without its self contacts
    // The skin words (a SkinSheet's corners, triangles, shapes, chains)
    // last sent into FILLED, at the word offset after the selected bodies'
    // triangles: the skin is sent again only when they or the offset
    // change, or the buffer grew (which loses them).
    std::vector<int32_t> sentSkin;
    int sentSkinBase = -1;
    size_t filledCapacity = 0;
    std::vector<uint32_t> noMarks; // the bodies' mark sums and counts at none (written each step)
    int meetSelf = 0, distanceCount = 0;
    // A removed constraint's mark on the GPU (broken: 1 its own break, 2
    // gone with its arm).
    static constexpr uint32_t GONE = 3;
    int wallCount = 0;
    // A buffer's contents replaced, grown to fit (bytes at least 4).
    void fill(GpuBuffer b, const void *data, size_t bytes);
    void reserve(GpuBuffer b, size_t bytes);
    GpuUniforms uniforms(float h, float stepTime, float friction, float restitution) const;
    void dispatch(Program p, size_t threads, size_t perGroup, const GpuUniforms &u);
    // give: the constraints themselves uploaded too (not when settling: the
    // GPU's are newer).
    void arrange(const ParticleWorld &world, const std::vector<ParticleWorld::Constraint> &constraints, bool give);
};

} // namespace mobius
