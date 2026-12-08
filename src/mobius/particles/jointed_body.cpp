#include "mobius/particles/jointed_body.hpp"
#include "mobius/shapes/triangulate.hpp"
#include <algorithm>
#include <cmath>

namespace mobius
{
namespace
{
// Whether a point (the shape's frame) lies within reach of the outline of
// loops (its sides), or inside it.
bool nearOutline(Vec2 p, const std::vector<std::vector<Vec2>> &loops, float reach)
{
    bool inside = false;
    for (const std::vector<Vec2> &loop : loops)
        for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
        {
            const Vec2 a = loop[i], b = loop[j];
            if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
                inside = !inside;
            if (Vec2::distToSegment(p, a, b) < reach)
                return true;
        }
    return inside;
}
// A closed loop cut by a line: what of it lies where (p - at) · way <= 0
// (Sutherland–Hodgman against one side).
std::vector<Vec2> cutLoop(const std::vector<Vec2> &loop, Vec2 at, Vec2 way)
{
    std::vector<Vec2> out;
    for (size_t i = 0; i < loop.size(); i++)
    {
        const Vec2 a = loop[i], b = loop[(i + 1) % loop.size()];
        const float da = (a - at).dot(way), db = (b - at).dot(way);
        if (da <= 0.0f)
            out.push_back(a);
        if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f))
            out.push_back(a + (b - a) * (da / (da - db)));
    }
    return out;
}
} // namespace

std::vector<int> JointedBody::bodies() const
{
    std::vector<int> out{rigid.body};
    for (const Limb &l : limbs)
        out.push_back(l.body);
    return out;
}

// ---------------------------------------------------------------------------
// addJointedBody — see the header.
// ---------------------------------------------------------------------------
JointedBody addJointedBody(ParticleWorld &world, SpacePoint centre, const SvgShape &shape, float spacing,
                           const ParticleMaterial &material, Vec2 x, Vec2 y)
{
    JointedBody out;
    const ParticleSpace &space = world.space;
    auto laid = [&](Vec2 p) { return space.move(centre, x * p.x + y * p.y); };
    auto soft = [&](int part) { return shape.parts[part].spine.size() >= 2; };

    // The rigid parts: one shape round all their outlines, a piece of its
    // drawing per drawn element.
    std::vector<std::vector<Vec2>> rigidLoops;
    std::vector<int> rigidPieces;
    for (const SvgShape::Outline &o : shape.outlines)
        if (o.closed && !soft(o.part))
        {
            rigidLoops.push_back(o.points);
            rigidPieces.push_back(o.element);
        }
    const float mass = shapeMass(shapeArea(unionLoops(rigidLoops)).area, spacing, material.mass);
    out.rigid = addShapeBody(world, centre, rigidLoops, JointedBody::SIMPLIFY * spacing, mass, material, x, y,
                             rigidPieces);
    if (out.rigid.shape < 0)
        return out; // nothing to hang limbs on: empty (see the header)
    ParticleWorld::Shape &head = world.shapes()[out.rigid.shape];
    head.category = JointedBody::RIGID;
    const int shapeIndex = out.rigid.shape;
    const Vec2 middle = head.origin * -1.0f; // the shape's middle in the drawing
    const std::vector<std::vector<Vec2>> outline = head.loops;
    const float shapeRadius = head.radius;

    // The limbs.
    for (int part = 0; part < static_cast<int>(shape.parts.size()); part++)
    {
        if (!soft(part))
            continue;
        const SvgShape::Part &p = shape.parts[part];
        const std::vector<Vec2> &spine = p.spine;
        const size_t segments = spine.size() - 1;
        JointedBody::Limb limb;
        limb.part = part;
        limb.bend = p.limb.bend;
        // Each segment's radius: the nearest of the part's outline points
        // alongside it (whose nearest segment it is, falling within it).
        std::vector<float> nearest(segments, INFINITY);
        for (const SvgShape::Outline &o : shape.outlines)
            if (o.part == part)
                for (Vec2 q : o.points)
                {
                    size_t k = 0;
                    float best = INFINITY;
                    for (size_t s = 0; s < segments; s++)
                    {
                        const float d = Vec2::distToSegment(q, spine[s], spine[s + 1]);
                        if (d < best)
                        {
                            best = d;
                            k = s;
                        }
                    }
                    const Vec2 along = spine[k + 1] - spine[k];
                    const float u = (q - spine[k]).dot(along) / along.lengthSq();
                    if (u >= 0.0f && u <= 1.0f)
                        nearest[k] = std::min(nearest[k], best);
                }
        for (size_t k = 0; k < segments; k++)
            limb.radii.push_back(std::isinf(nearest[k]) ? JointedBody::MIN_LIMB_RADIUS
                                                        : std::max(JointedBody::MIN_LIMB_RADIUS,
                                                                   JointedBody::LIMB_THICKNESS * nearest[k]));
        // Its base: its segments from the root while each lies against the
        // rigid outlines.
        for (size_t k = 0; k < segments; k++)
        {
            float gap = INFINITY;
            for (const std::vector<Vec2> &loop : rigidLoops)
                for (Vec2 q : loop)
                    gap = std::min(gap, Vec2::distToSegment(q, spine[k], spine[k + 1]));
            if (gap - limb.radii[k] >= JointedBody::BASE_GAP)
                break;
            limb.baseSegments++;
        }

        limb.body = world.addBody(false);
        std::vector<float> segmentMass;
        for (size_t i = 0; i < spine.size(); i++)
        {
            const size_t k = std::min(i, segments - 1);
            const float r = limb.radii[k];
            const float length = i < segments ? (spine[i + 1] - spine[i]).length() : 0.0f;
            const float mass = p.limb.density * (2.0f * r * length + static_cast<float>(M_PI) * r * r);
            const int id = world.addParticle(laid(spine[i]), r, mass, limb.body, p.limb.drag);
            if (static_cast<int>(i) < limb.baseSegments)
                world.particles()[id].mask = ~JointedBody::RIGID;
            const float segmentLength = (spine[k + 1] - spine[k]).length();
            segmentMass.push_back(p.limb.density * (2.0f * r * segmentLength + static_cast<float>(M_PI) * r * r));
            limb.particles.push_back(id);
        }
        limb.segmentMass = segmentMass;
        limb.springDamping = p.limb.springDamping;
        // The root held at its point of the shape; the shape's corner
        // farthest from it for the root joint's leverage.
        const int root = limb.particles[0];
        world.addShapeJoint(root, shapeIndex, 0.0f);
        Vec2 far = {0.0f, 0.0f};
        for (const std::vector<Vec2> &loop : outline)
            for (const Vec2 c : loop)
                if ((c - (spine[0] - middle)).lengthSq() > (far - (spine[0] - middle)).lengthSq())
                    far = c;
        for (size_t i = 0; i + 1 < limb.particles.size(); i++)
            world.addDistance(limb.particles[i], limb.particles[i + 1], 0.0f);
        auto inertiaOf = [&](size_t k) {
            const float length = (spine[k + 1] - spine[k]).length(), r = limb.radii[k];
            return segmentMass[k] * (length * length / 12.0f + 0.5f * r * r);
        };
        for (size_t i = 0; i < segments; i++)
        {
            const float inertia = i == 0 ? inertiaOf(0) : 1.0f / (1.0f / inertiaOf(i - 1) + 1.0f / inertiaOf(i));
            const float t = segments > 1 ? static_cast<float>(i) / static_cast<float>(segments - 1) : 0.0f;
            const float omega =
                2.0f * static_cast<float>(M_PI) * (p.limb.rootHertz + (p.limb.tipHertz - p.limb.rootHertz) * t);
            const float stiffness = inertia * omega * omega;
            const float compliance = stiffness > 0.0f ? 1.0f / stiffness : 0.0f;
            const float damping = 2.0f * p.limb.springDamping * inertia * omega;
            limb.compliances.push_back(compliance);
            limb.dampings.push_back(damping);
            limb.inertias.push_back(inertia);
            limb.angles.push_back(
                i == 0 ? world.addShapeAngle(shapeIndex, far, limb.particles[0], limb.particles[1], compliance, damping,
                                             p.limb.bend)
                       : world.addAngle(limb.particles[i - 1], limb.particles[i], limb.particles[i + 1], compliance,
                                        damping, p.limb.bend));
            limb.shapes.push_back(world.shapeAngle(limb.angles.back()));
        }
        out.limbs.push_back(std::move(limb));
    }

    // What overlaps at rest does not meet (it would fly apart): a limb's
    // root (held to the shape: it meets only the walls), a limb's particle
    // lying on the shape (as its base), and two limbs that lie on each other
    // beyond their roots.
    const std::vector<ParticleWorld::Particle> &points = world.particles();
    auto overlap = [&](int a, int b) {
        const float reach = points[a].radius + points[b].radius;
        return space.between(points[a].at, points[b].at).lengthSq() < reach * reach;
    };
    for (const JointedBody::Limb &limb : out.limbs)
        world.particles()[limb.particles[0]].mask &= ParticleWorld::WALLS; // held to the shape
    for (const JointedBody::Limb &limb : out.limbs)
    {
        const std::vector<Vec2> &spine = shape.parts[limb.part].spine;
        for (size_t k = 0; k < limb.particles.size(); k++)
            if (nearOutline(spine[k] - middle, outline, points[limb.particles[k]].radius + shapeRadius))
                world.particles()[limb.particles[k]].mask &= ~JointedBody::RIGID;
    }
    for (size_t a = 0; a < out.limbs.size(); a++)
        for (size_t b = a + 1; b < out.limbs.size(); b++)
        {
            bool touching = false; // (beyond their roots: two may start at one point, as a forked tail's)
            const std::vector<int> &pa = out.limbs[a].particles, &pb = out.limbs[b].particles;
            for (size_t i = 0; i < pa.size(); i++)
                for (size_t j = 0; j < pb.size(); j++)
                    touching = touching || ((i > 0 || j > 0) && overlap(pa[i], pb[j]));
            if (touching)
                world.setApart(out.limbs[a].body, out.limbs[b].body, true);
        }

    // Each limb's base (its outline in front of its spine's root: the
    // drawing's, lying along the rigid part) drawn with the shape, in its
    // limb's element, so the limb grows out of it.
    for (const JointedBody::Limb &limb : out.limbs)
    {
        const std::vector<Vec2> &spine = shape.parts[limb.part].spine;
        const Vec2 way = (spine[1] - spine[0]).normalized();
        for (const SvgShape::Outline &o : shape.outlines)
        {
            if (o.part != limb.part || !o.closed)
                continue;
            std::vector<Vec2> base = cutLoop(o.points, spine[0], way);
            for (Vec2 &p : base)
                p = p - middle;
            const Triangulation cut = triangulate({base}, space.cellSize());
            if (!cut.triangles.empty())
                world.shapes()[shapeIndex].drawing.push_back({o.element, cut.points, cut.triangles, cut.loops});
        }
    }
    for (const SvgShape::Anchor &a : shape.anchors)
        out.anchors.push_back({a.name, a.at - middle});
    return out;
}

void bendLimb(ParticleWorld &world, const JointedBody &body, int limb, const std::vector<float> &bends)
{
    const JointedBody::Limb &l = body.limbs[limb];
    const float most = 0.95f * l.bend;
    std::vector<std::pair<int, float>> rests;
    for (size_t i = 0; i < bends.size() && i < l.angles.size(); i++)
        rests.push_back({l.angles[i], l.shapes[i] + std::clamp(bends[i], -most, most)});
    world.setAngles(rests);
}

// ---------------------------------------------------------------------------
// holdLimbTip — see the header.
// ---------------------------------------------------------------------------
int holdLimbTip(ParticleWorld &world, const JointedBody &body, int limb, SpacePoint target, float maxForce,
                float hertz, float damping, int reaction, int spring, Vec2 targetVelocity)
{
    const JointedBody::Limb &l = body.limbs[limb];
    const float mass = l.segmentMass.back(), omega = 2.0f * static_cast<float>(M_PI) * hertz;
    ParticleWorld::Spring s;
    s.particle = l.particles.back();
    s.reaction = reaction;
    s.target = target;
    s.targetVelocity = targetVelocity;
    s.stiffness = mass * omega * omega;
    s.damping = 2.0f * damping * mass * omega;
    s.maxForce = maxForce;
    if (spring >= 0)
    {
        world.spring(spring) = s;
        return spring;
    }
    return world.addSpring(s);
}
} // namespace mobius
