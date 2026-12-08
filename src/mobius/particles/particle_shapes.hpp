#pragma once
#include "mobius/particles/particle_world.hpp"
#include <array>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// Bodies built of particles (docs/CURVED_SPACE.md, stage E): each its own
// body in the world, its particles laid out from a point by steps along the
// space (so on a curved surface they lie on it), held by distances and
// ideal angles taken from that layout.
// ---------------------------------------------------------------------------

// How a filled body's particles are joined (addParticleFill): a
// triangular lattice (each particle to its six round it), a square grid with
// both diagonals of each square (eight), or irregular: the triangular
// lattice's points jittered and joined by their Delaunay triangulation (so
// cracks do not run along rows); or fitted to its outline: points along the
// outline (about a spacing apart: its corners exact, its sides straight)
// and the triangular lattice's inside, joined by Delaunay (a simple shape's).
// Or Shape: not filled, a rigid shape (addShapeBody).
enum class Structure
{
    Triangle,
    Square,
    Irregular,
    Fitted,
    Shape // not filled: a shape body (addShapeBody)
};

// How a body's particles are made and held: each particle's radius, mass
// and drag (1/s); the compliance of its distances and of its angles (0:
// rigid); how a filled body's are joined.
struct ParticleMaterial
{
    Structure structure = Structure::Triangle;
    float radius = 2.0f;
    float mass = 1.0f;
    float drag = 0.5f;
    float distanceCompliance = 0.0f;
    float angleCompliance = 0.0f;
    // Breaking (ParticleWorld::setBreaking): a distance's stretch (a share
    // of its rest length) and an angle's bend (radians) past which they
    // break; 0: never.
    float breakStretch = 0.0f, breakBend = 0.0f;
    float breakEnergy = 0.0f; // what a break costs (ParticleWorld::setBreaking)
};

// A body: its id, and its particles' indices in the world (none for a
// shape: its shape's index instead).
struct ParticleBody
{
    int body = -1;
    std::vector<int> particles;
    int shape = -1;
    // A filled body's triangles (particle indices in the world; between
    // joined particles), to draw it solid (a simple shape).
    std::vector<std::array<int, 3>> triangles;
};

// A triangular lattice of columns × rows particles spacing apart, its
// centre at `centre` and its rows along `along` (a unit vector in centre's
// chart): distances along its edges, and at each particle an ideal angle
// between each two of its neighbours that are next to each other round it
// (with less than a half turn between them: none across its open side on
// the lattice's rim).
ParticleBody addParticleLattice(ParticleWorld &world, SpacePoint centre, Vec2 along, int columns, int rows,
                                float spacing, const ParticleMaterial &material);

// A body filling closed outlines (loops of points round `centre`, in the
// drawing's own terms: holes too, by the even-odd rule; or, anyLoop, inside
// any of them: overlapping shapes, as a head and its eyes): particles about
// spacing apart in the material's structure (Structure), rows along the
// drawing's x, those inside the outlines kept (one at their middle if none
// is), held as addParticleLattice's (distances along its joins, angles
// round each particle); and its triangles (between joined particles), with
// each particle's offset from centre in its chart where it was made (rest).
// x, y: the drawing's axes in centre's chart (each point laid at
// x p.x + y p.y). body: the body to make it part of (-1: a new one).
struct ParticleFill : ParticleBody
{
    std::vector<Vec2> rest; // per particle
};
ParticleFill addParticleFill(ParticleWorld &world, SpacePoint centre, const std::vector<std::vector<Vec2>> &loops,
                             float spacing, const ParticleMaterial &material, Vec2 x = {1.0f, 0.0f},
                             Vec2 y = {0.0f, 1.0f}, bool anyLoop = false, int body = -1);

// A shape body (ParticleWorld::Shape: a pose, its corners walked from its
// middle; it never breaks): a drawing's outline. The closed outlines that
// lie inside no other (outer ones; what lies wholly inside, holes and
// marks drawn on it, is drawn, not met), as one outline round them where
// they overlap (unionLoops: a head and its eyes), each simplified to within
// `tolerance` (Douglas–Peucker: a circle's 64 corners a few), each corner
// round, of the material's radius, set in from the drawn corner by it (each
// side moved in by the radius, the corner where two meet), so the rounded
// sides lie on the drawing's. Its mass `mass` (the whole), its middle and
// turning inertia the drawing's (its area's, by the even-odd rule, holes
// taken out); laid as addParticleFill's (centre's chart, x, y the
// drawing's axes there). Its drawing (Shape::drawing): every loop as
// drawn, grouped by loopPiece (each loop's piece number; none: all piece
// 0), the pieces in order of their first loop. Its body's shape:
// ParticleBody::shape. A circle
// (one particle of the radius given and the mass) is addParticleCircle:
// uniform, nothing about it turns to show. The mass of a shape as a
// lattice of `spacing` with particles of `particleMass` would weigh:
// shapeMass.
ParticleBody addShapeBody(ParticleWorld &world, SpacePoint centre, const std::vector<std::vector<Vec2>> &loops,
                          float tolerance, float mass, const ParticleMaterial &material, Vec2 x = {1.0f, 0.0f},
                          Vec2 y = {0.0f, 1.0f}, const std::vector<int> &loopPiece = {}, int body = -1);
ParticleFill addParticleCircle(ParticleWorld &world, SpacePoint centre, float radius, float mass,
                               const ParticleMaterial &material, int body = -1);
// The area of the loops (even-odd), their middle and their turning inertia
// about it per unit mass (the polar moment over the area): what a shape's
// masses are fitted to.
struct ShapeArea
{
    float area = 0.0f;
    Vec2 middle = {0.0f, 0.0f};
    float inertia = 0.0f;
};
ShapeArea shapeArea(const std::vector<std::vector<Vec2>> &loops);
float shapeMass(float area, float spacing, float particleMass);
// Closed loops as the outline of what lies inside any of them (their
// union: overlapping shapes, as a head and its eyes, one outline round
// them all), each counter-clockwise; loops that meet none come back as
// they were (turned counter-clockwise).
std::vector<std::vector<Vec2>> unionLoops(const std::vector<std::vector<Vec2>> &loops);
// A closed loop simplified to within tolerance (Douglas–Peucker; at
// least three corners kept).
std::vector<Vec2> simplifyLoop(const std::vector<Vec2> &loop, float tolerance);

// A chain of count particles spacing apart, from `start` along `along`:
// distances between neighbours, and an ideal angle at each but its ends.
ParticleBody addParticleChain(ParticleWorld &world, SpacePoint start, Vec2 along, int count, float spacing,
                              const ParticleMaterial &material);

// A ball of the given radius: a centre particle and a ring of ringCount
// round it, the ring's particles reaching the ball's edge; distances from
// the centre and round the ring, ideal angles at the ring's particles.
ParticleBody addParticleBall(ParticleWorld &world, SpacePoint centre, float radius, int ringCount,
                             const ParticleMaterial &material);

// Gives every particle of a body the same velocity (each in its own
// chart: v given in from's chart, turned as the world sees its charts).
void setParticleBodyVelocity(ParticleWorld &world, const ParticleBody &body, SpacePoint from, Vec2 v);
// A shape's velocity set to v (given in centre's chart, where its drawing
// was laid: addShapeBody's centre, x and y), carried to its middle as its
// axis was.
void setShapeVelocity(ParticleWorld &world, int shape, SpacePoint centre, Vec2 v, Vec2 x = {1.0f, 0.0f},
                      Vec2 y = {0.0f, 1.0f});

} // namespace mobius
