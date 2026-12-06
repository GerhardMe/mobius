#include "mobius/particles/jointed_body.hpp"
#include <algorithm>
#include <cmath>

namespace mobius
{
namespace
{
// A chart vector in the terms of a frame's axes laid in the chart.
Vec2 toFrame(Vec2 v, Vec2 x, Vec2 y)
{
    const float det = x.x * y.y - x.y * y.x;
    return std::fabs(det) < 1e-12f ? Vec2{0.0f, 0.0f}
                                   : Vec2{(v.x * y.y - v.y * y.x) / det, (x.x * v.y - x.y * v.x) / det};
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

    // The rigid parts: one lattice in all their outlines.
    std::vector<std::vector<Vec2>> rigidLoops;
    for (const SvgShape::Outline &o : shape.outlines)
        if (o.closed && !soft(o.part))
            rigidLoops.push_back(o.points);
    out.rigid = addParticleFill(world, centre, rigidLoops, spacing, material, x, y, true);
    std::vector<Vec2> rigidRest;
    for (size_t k = 0; k < out.rigid.particles.size(); k++)
    {
        world.particles()[out.rigid.particles[k]].category = JointedBody::RIGID;
        rigidRest.push_back(toFrame(out.rigid.rest[k], x, y));
    }
    if (out.rigid.particles.empty())
        return out; // nothing to hang limbs on or bind to: empty (see the header)

    // The limbs.
    for (int part = 0; part < static_cast<int>(shape.parts.size()); part++)
    {
        if (!soft(part) || out.rigid.particles.empty())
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
        // The root held fast to the rigid part's three nearest particles;
        // its farthest for the root joint's leverage.
        const int root = limb.particles[0];
        std::vector<std::pair<float, int>> byDistance;
        for (int h : out.rigid.particles)
            byDistance.push_back({space.between(world.particles()[root].at, world.particles()[h].at).lengthSq(), h});
        std::sort(byDistance.begin(), byDistance.end());
        for (size_t k = 0; k < byDistance.size() && k < 3; k++)
            world.addDistance(root, byDistance[k].second, 0.0f);
        const int far = byDistance.back().second;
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
            const int before = i == 0 ? far : limb.particles[i - 1];
            limb.angles.push_back(
                world.addAngle(before, limb.particles[i], limb.particles[i + 1], compliance, damping, p.limb.bend));
            limb.shapes.push_back(world.shapeAngle(limb.angles.back()));
        }
        out.limbs.push_back(std::move(limb));
    }

    // What overlaps at rest does not meet (it would fly apart): a limb's
    // root (held fast to the rigid part: it meets only the walls), a limb's
    // particle lying on the rigid part's (as its base), and two limbs that
    // lie on each other beyond their roots.
    const std::vector<ParticleWorld::Particle> &points = world.particles();
    auto overlap = [&](int a, int b) {
        const float reach = points[a].radius + points[b].radius;
        return space.between(points[a].at, points[b].at).lengthSq() < reach * reach;
    };
    for (const JointedBody::Limb &limb : out.limbs)
        world.particles()[limb.particles[0]].mask &= ParticleWorld::WALLS; // held fast to the rigid part
    for (const JointedBody::Limb &limb : out.limbs)
        for (int i : limb.particles)
            for (int r : out.rigid.particles)
                if (overlap(i, r))
                {
                    world.particles()[i].mask &= ~JointedBody::RIGID;
                    break;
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

    // One skin over it all: the rigid parts in the lattice, each limb along
    // its chain, its root turning with the lattice's triangle nearest it.
    std::vector<std::vector<Vec2>> loops;
    std::vector<int> loopPart, loopPiece;
    std::vector<Skin::Chain> chains;
    const float hand = x.x * y.y - x.y * y.x < 0.0f ? -1.0f : 1.0f;
    for (size_t l = 0; l < out.limbs.size(); l++)
    {
        Skin::Chain chain;
        chain.particles = out.limbs[l].particles;
        chain.spine = shape.parts[out.limbs[l].part].spine;
        chain.hand = hand;
        chains.push_back(chain);
    }
    std::vector<size_t> loopOutline;
    for (size_t k = 0; k < shape.outlines.size(); k++)
    {
        const SvgShape::Outline &o = shape.outlines[k];
        if (!o.closed)
            continue;
        loopOutline.push_back(k);
        int part = -1;
        for (size_t l = 0; l < out.limbs.size(); l++)
            if (out.limbs[l].part == o.part)
                part = static_cast<int>(l);
        loops.push_back(o.points);
        loopPart.push_back(part);
        loopPiece.push_back(o.element);
    }
    out.skin = makeSkin(loops, loopPart, out.rigid, rigidRest, chains, spacing, loopPiece);
    // Its map from the drawing's points per outline (open ones -1).
    std::vector<std::vector<int>> outlinePoint;
    for (const SvgShape::Outline &o : shape.outlines)
        outlinePoint.push_back(std::vector<int>(o.points.size(), -1));
    for (size_t l = 0; l < loopOutline.size() && l < out.skin.outlinePoint.size(); l++)
        outlinePoint[loopOutline[l]] = out.skin.outlinePoint[l];
    out.skin.outlinePoint = std::move(outlinePoint);
    for (Skin::Chain &chain : out.skin.chains)
    {
        float best = INFINITY;
        for (size_t k = 0; k < out.skin.restTriangles.size(); k++)
        {
            const std::array<Vec2, 3> &t = out.skin.restTriangles[k];
            const float d = ((t[0] + t[1] + t[2]) * (1.0f / 3.0f) - chain.spine[0]).length();
            if (d < best)
            {
                best = d;
                chain.parent = static_cast<int>(k);
            }
        }
    }
    for (const SvgShape::Anchor &a : shape.anchors)
        out.anchors.push_back({a.name, out.skin.bindPoint(a.at)});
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
