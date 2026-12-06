#include "mobius/particles/skin.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <unordered_map>

namespace mobius
{
namespace
{
// p's weights in triangle a, b, c (false where it has no area).
bool weights(Vec2 p, Vec2 a, Vec2 b, Vec2 c, std::array<float, 3> &w)
{
    const double abx = b.x - a.x, aby = b.y - a.y, acx = c.x - a.x, acy = c.y - a.y;
    const double det = abx * acy - aby * acx;
    if (std::fabs(det) < 1e-12)
        return false;
    const double px = p.x - a.x, py = p.y - a.y;
    const double wb = (px * acy - py * acx) / det, wc = (abx * py - aby * px) / det;
    w = {static_cast<float>(1.0 - wb - wc), static_cast<float>(wb), static_cast<float>(wc)};
    return true;
}

// A curve's unit tangents at its joints from its segments' directions
// (root first): root at the root, halfway between the two segments' at
// each joint between, the last segment's at the tip (Displaced's
// curveTangents).
std::vector<Vec2> curveTangents(const std::vector<Vec2> &dirs, Vec2 root)
{
    std::vector<Vec2> t{root};
    for (size_t k = 1; k < dirs.size(); k++)
    {
        const Vec2 mid = dirs[k - 1] + dirs[k];
        t.push_back(mid.lengthSq() > 1e-8f ? mid.normalized() : dirs[k]);
    }
    t.push_back(dirs.back());
    return t;
}


// Points bound in the skin's triangles (makeSkin): each to a triangle it is
// in, found among those filed in its square of a grid (squares as wide as
// the widest triangle), the first of them in the body's order where it is
// in more than one (on a side or corner they share: the one bindPoint
// takes), else (outside them all) the nearest of all (bindPoint).
void bindInTriangles(Skin &skin, const std::vector<size_t> &points)
{
    float widest = 0.0f;
    Vec2 lo = {INFINITY, INFINITY};
    for (const std::array<Vec2, 3> &t : skin.restTriangles)
        for (int k = 0; k < 3; k++)
        {
            widest = std::max(widest, (t[k] - t[(k + 1) % 3]).length());
            lo = {std::min(lo.x, t[k].x), std::min(lo.y, t[k].y)};
        }
    widest = std::max(widest, 1e-6f);
    std::unordered_map<long long, std::vector<int>> grid;
    auto square = [&](Vec2 p) {
        return (static_cast<long long>(std::floor((p.x - lo.x) / widest)) << 32) ^
               static_cast<long long>(static_cast<uint32_t>(std::floor((p.y - lo.y) / widest)));
    };
    for (size_t k = 0; k < skin.restTriangles.size(); k++)
    {
        const std::array<Vec2, 3> &t = skin.restTriangles[k];
        const Vec2 middle = (t[0] + t[1] + t[2]) * (1.0f / 3.0f);
        grid[square(middle)].push_back(static_cast<int>(k));
    }
    for (size_t i : points)
    {
        const Vec2 p = skin.drawing.points[i];
        Skin::Bind found{-1, {-1, -1, -1}, {0.0f, 0.0f, 0.0f}};
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            {
                const auto cell = grid.find(square(p + Vec2{dx * widest, dy * widest}));
                if (cell == grid.end())
                    continue;
                for (int k : cell->second)
                {
                    if (found.triangle >= 0 && k > found.triangle)
                        break; // (filed in the body's order)
                    const std::array<Vec2, 3> &t = skin.restTriangles[k];
                    std::array<float, 3> w;
                    if (weights(p, t[0], t[1], t[2], w) && w[0] >= 0.0f && w[1] >= 0.0f && w[2] >= 0.0f)
                    {
                        found = {k, skin.triangles[k], w};
                        break;
                    }
                }
            }
        skin.binds[i] = found.triangle >= 0 ? found : skin.bindPoint(p);
    }
}
} // namespace

// ---------------------------------------------------------------------------
// skinCurve — see the header.
// ---------------------------------------------------------------------------
Vec2 skinCurve(Vec2 a, Vec2 b, Vec2 ta, Vec2 tb, float u, Vec2 &d1, float &curvature)
{
    const float chord = (b - a).length();
    const Vec2 ma = ta * chord, mb = tb * chord;
    const float u2 = u * u, u3 = u2 * u;
    const Vec2 point = a * (2.0f * u3 - 3.0f * u2 + 1.0f) + ma * (u3 - 2.0f * u2 + u) + b * (-2.0f * u3 + 3.0f * u2) +
                       mb * (u3 - u2);
    d1 = a * (6.0f * u2 - 6.0f * u) + ma * (3.0f * u2 - 4.0f * u + 1.0f) + b * (-6.0f * u2 + 6.0f * u) +
         mb * (3.0f * u2 - 2.0f * u);
    const Vec2 d2 = a * (12.0f * u - 6.0f) + ma * (6.0f * u - 4.0f) + b * (-12.0f * u + 6.0f) + mb * (6.0f * u - 2.0f);
    const float speed = d1.length();
    curvature = speed > 1e-6f ? (d1.x * d2.y - d1.y * d2.x) / (speed * speed * speed) : 0.0f;
    return point;
}

// ---------------------------------------------------------------------------
// bindPoint — see the header: the triangle p is in (all weights at least
// 0), else the one nearest it (its distance from the triangle's sides).
// ---------------------------------------------------------------------------
Skin::Bind Skin::bindPoint(Vec2 p) const
{
    Bind best{-1, {-1, -1, -1}, {0.0f, 0.0f, 0.0f}};
    float bestDistance = INFINITY;
    for (size_t k = 0; k < triangles.size(); k++)
    {
        const std::array<int, 3> &t = triangles[k];
        const Vec2 a = restTriangles[k][0], b = restTriangles[k][1], c = restTriangles[k][2];
        std::array<float, 3> w;
        if (!weights(p, a, b, c, w))
            continue;
        float d = 0.0f;
        if (w[0] < 0.0f || w[1] < 0.0f || w[2] < 0.0f)
            d = std::min({Vec2::distToSegment(p, a, b), Vec2::distToSegment(p, b, c), Vec2::distToSegment(p, c, a)});
        if (d < bestDistance)
        {
            bestDistance = d;
            best = {static_cast<int>(k), t, w};
            if (d == 0.0f)
                break;
        }
    }
    return best;
}

// ---------------------------------------------------------------------------
// bindToChain — see the header (Displaced's PlayerModel::bind): the nearest
// spine segment, where p falls along it (clamped), its offset in the rest
// curve's frame there.
// ---------------------------------------------------------------------------
Skin::Bind Skin::bindToChain(int chain, Vec2 p) const
{
    const std::vector<Vec2> &spine = chains[chain].spine;
    Bind b{-1, {-1, -1, -1}, {0.0f, 0.0f, 0.0f}};
    b.chain = chain;
    float best = INFINITY;
    for (int k = 0; k + 1 < static_cast<int>(spine.size()); k++)
    {
        const float d = Vec2::distToSegment(p, spine[k], spine[k + 1]);
        if (d < best)
        {
            best = d;
            b.segment = k;
        }
    }
    const Vec2 a = spine[b.segment], ab = spine[b.segment + 1] - a;
    b.u = std::clamp((p - a).dot(ab) / ab.lengthSq(), 0.0f, 1.0f);
    std::vector<Vec2> dirs;
    for (size_t k = 0; k + 1 < spine.size(); k++)
        dirs.push_back((spine[k + 1] - spine[k]).normalized());
    const std::vector<Vec2> t = curveTangents(dirs, dirs.front());
    Vec2 d1;
    float curvature;
    const Vec2 on = skinCurve(a, spine[b.segment + 1], t[b.segment], t[b.segment + 1], b.u, d1, curvature);
    const Vec2 along = d1.normalized(), left = {-along.y, along.x};
    b.local = {(p - on).dot(along), (p - on).dot(left)};
    const std::vector<int> &ids = chains[chain].particles;
    b.particle = {ids[b.segment], ids[b.segment + 1], ids[b.segment + 1]};
    b.weight = {1.0f - b.u, b.u, 0.0f};
    return b;
}

// ---------------------------------------------------------------------------
// makeSkin — see the header.
// ---------------------------------------------------------------------------
Skin makeSkin(const std::vector<std::vector<Vec2>> &loops, const ParticleBody &body, const std::vector<Vec2> &rest,
              float longest, const std::vector<int> &loopPiece)
{
    if (body.triangles.empty() || rest.size() != body.particles.size())
        return Skin{};
    std::vector<std::vector<Vec2>> own = loops;
    if (own.empty())
    {
        std::unordered_map<int, Vec2> at;
        for (size_t k = 0; k < body.particles.size(); k++)
            at[body.particles[k]] = rest[k];
        // No drawing (a lattice, a ball): the outline of its own triangles,
        // their sides that only one of them has, chained.
        std::map<std::pair<int, int>, int> sides;
        for (const std::array<int, 3> &t : body.triangles)
            for (int k = 0; k < 3; k++)
                sides[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}]++;
        std::unordered_map<int, int> next;
        for (const std::array<int, 3> &t : body.triangles)
            for (int k = 0; k < 3; k++)
                if (sides[{std::min(t[k], t[(k + 1) % 3]), std::max(t[k], t[(k + 1) % 3])}] == 1)
                    next[t[k]] = t[(k + 1) % 3];
        while (!next.empty())
        {
            std::vector<Vec2> loop;
            int i = next.begin()->first;
            while (next.count(i))
            {
                loop.push_back(at[i]);
                const int j = next[i];
                next.erase(i);
                i = j;
            }
            own.push_back(loop);
        }
    }
    return makeSkin(own, std::vector<int>(own.size(), -1), body, rest, {}, longest,
                    loops.empty() ? std::vector<int>{} : loopPiece);
}

Skin makeSkin(const std::vector<std::vector<Vec2>> &loops, const std::vector<int> &loopPart, const ParticleBody &body,
              const std::vector<Vec2> &rest, const std::vector<Skin::Chain> &chains, float longest,
              const std::vector<int> &loopPiece)
{
    Skin skin;
    skin.chains = chains;
    if (!body.triangles.empty() && rest.size() == body.particles.size())
    {
        std::unordered_map<int, Vec2> at;
        for (size_t k = 0; k < body.particles.size(); k++)
            at[body.particles[k]] = rest[k];
        skin.triangles = body.triangles;
        for (const std::array<int, 3> &t : body.triangles)
            skin.restTriangles.push_back({at[t[0]], at[t[1]], at[t[2]]});
    }
    // Each part's each piece cut apart, its points and triangles after the
    // others'; the pieces numbered in their order.
    auto pieceOf = [&](size_t k) { return k < loopPiece.size() ? loopPiece[k] : 0; };
    std::vector<int> order;
    for (size_t k = 0; k < loops.size(); k++)
        order.push_back(pieceOf(k));
    std::sort(order.begin(), order.end());
    order.erase(std::unique(order.begin(), order.end()), order.end());
    skin.pieces = std::max<int>(1, static_cast<int>(order.size()));
    std::vector<std::pair<int, int>> groups; // (part, piece)
    for (size_t k = 0; k < loops.size(); k++)
        if (std::find(groups.begin(), groups.end(), std::make_pair(loopPart[k], pieceOf(k))) == groups.end())
            groups.push_back({loopPart[k], pieceOf(k)});
    std::vector<int> pointPart;
    for (const std::vector<Vec2> &loop : loops)
        skin.outlinePoint.push_back(std::vector<int>(loop.size(), -1));
    for (const auto &[part, piece] : groups)
    {
        if ((part < 0 && skin.triangles.empty()) || part >= static_cast<int>(chains.size()))
            continue;
        std::vector<std::vector<Vec2>> own;
        std::vector<size_t> ownLoop;
        for (size_t k = 0; k < loops.size(); k++)
            if (loopPart[k] == part && pieceOf(k) == piece)
            {
                own.push_back(loops[k]);
                ownLoop.push_back(k);
            }
        const Triangulation cut = triangulate(own, longest);
        const int first = static_cast<int>(skin.drawing.points.size());
        for (size_t j = 0; j < ownLoop.size(); j++)
            for (size_t i = 0; i < cut.given[j].size(); i++)
                if (cut.given[j][i] >= 0)
                    skin.outlinePoint[ownLoop[j]][i] = cut.given[j][i] + first;
        const int numbered = static_cast<int>(std::lower_bound(order.begin(), order.end(), piece) - order.begin());
        skin.drawing.points.insert(skin.drawing.points.end(), cut.points.begin(), cut.points.end());
        for (std::array<int, 3> t : cut.triangles)
        {
            skin.drawing.triangles.push_back({t[0] + first, t[1] + first, t[2] + first});
            skin.piece.push_back(numbered);
        }
        for (std::vector<int> loop : cut.loops)
        {
            for (int &i : loop)
                i += first;
            skin.drawing.loops.push_back(loop);
        }
        pointPart.resize(skin.drawing.points.size(), part);
    }
    skin.binds.resize(skin.drawing.points.size());
    std::vector<size_t> inTriangles;
    for (size_t i = 0; i < skin.drawing.points.size(); i++)
        if (pointPart[i] < 0)
            inTriangles.push_back(i);
        else
            skin.binds[i] = skin.bindToChain(pointPart[i], skin.drawing.points[i]);
    bindInTriangles(skin, inTriangles);
    return skin;
}

// ---------------------------------------------------------------------------
// SkinSheet::add — see the header.
// ---------------------------------------------------------------------------
void SkinSheet::add(const Skin &skin, int shape)
{
    std::vector<int> pieceShape;
    for (int p = 0; p < skin.pieces; p++)
        pieceShape.push_back(shape + p);
    add(skin, pieceShape);
}

void SkinSheet::add(const Skin &skin, const std::vector<int> &pieceShape)
{
    const int32_t first = static_cast<int32_t>(triangles.size());
    for (size_t k = 0; k < skin.triangles.size(); k++)
    {
        const std::array<Vec2, 3> &r = skin.restTriangles[k];
        triangles.push_back({{skin.triangles[k][0], skin.triangles[k][1], skin.triangles[k][2]},
                             {(r[1] - r[0]).length(), (r[2] - r[1]).length(), (r[0] - r[2]).length()}});
    }
    // The chains, then each corner bound to one (made once per point).
    auto word = [](float f) {
        int32_t w;
        std::memcpy(&w, &f, 4);
        return w;
    };
    std::vector<int32_t> chainAt;
    for (const Skin::Chain &c : skin.chains)
    {
        const int32_t at = static_cast<int32_t>(chains.size());
        chainAt.push_back(at);
        const Vec2 t0 = (c.spine[1] - c.spine[0]).normalized();
        Vec2 rb = {0.0f, 0.0f}, rc = {0.0f, 0.0f};
        if (c.parent >= 0)
        {
            const std::array<Vec2, 3> &r = skin.restTriangles[c.parent];
            rb = r[1] - r[0];
            rc = r[2] - r[0];
        }
        const size_t n = c.spine.size();
        chains.insert(chains.end(), {at + CHAIN_WORDS, static_cast<int32_t>(c.particles.size()),
                                     c.parent >= 0 ? first + c.parent : -1, word(c.hand), word(t0.x), word(t0.y),
                                     word(rb.x), word(rb.y), word(rc.x), word(rc.y),
                                     word((c.spine[n - 1] - c.spine[n - 2]).length()), 0});
        chains.insert(chains.end(), c.particles.begin(), c.particles.end());
    }
    std::vector<int32_t> cornerAt(skin.binds.size(), -1);
    for (size_t i = 0; i < skin.binds.size(); i++)
    {
        const Skin::Bind &b = skin.binds[i];
        if (b.chain < 0)
            continue;
        cornerAt[i] = static_cast<int32_t>(chains.size());
        chains.insert(chains.end(), {chainAt[b.chain], b.segment, word(b.u), word(b.local.x), word(b.local.y), 0});
    }
    for (size_t k = 0; k < skin.drawing.triangles.size(); k++)
    {
        for (int i : skin.drawing.triangles[k])
        {
            const Skin::Bind &b = skin.binds[i];
            corners.push_back({{b.particle[0], b.particle[1], b.particle[2]}, {b.weight[1], b.weight[2]},
                               b.chain >= 0 ? -1 - cornerAt[i] : first + b.triangle});
        }
        const int piece = k < skin.piece.size() ? skin.piece[k] : 0;
        const int shape = pieceShape.empty() ? 0 : pieceShape[std::min<size_t>(piece, pieceShape.size() - 1)];
        shapes.push_back((shape & 0xffff) | (piece << 16));
    }
}

namespace
{
// The rotation nearest the 2x2 map whose columns are mx, my (where the
// drawing's x and y axes go), the map mirrored first where hand is -1
// (SkinTurn): its unit axis; along x where the map has no turn to give.
Vec2 nearestTurn(Vec2 mx, Vec2 my, float hand)
{
    // m · diag(1, hand): columns mx, my × hand; its rotation part (polar
    // decomposition, 2D): the angle of (m00 + m11, m10 - m01).
    const Vec2 ny = my * hand;
    const Vec2 axis = {mx.x + ny.y, mx.y - ny.x};
    return axis.lengthSq() > 1e-20f ? axis.normalized() : Vec2{1.0f, 0.0f};
}

// The pose of a bound point (posePoint, see the header), and its turn
// where `turn` is given.
SpacePoint poseBound(const Skin &skin, const Skin::Bind &bind, const std::vector<ParticleWorld::Particle> &particles,
                     const ParticleSpace &space, SkinTurn *turn)
{
    if (bind.chain >= 0)
    {
        // The curve's piece over the segment, laid in its first particle's
        // chart: its joints (the tip the joint before and the last segment
        // at its rest length), their tangents from the segments round them.
        const Skin::Chain &chain = skin.chains[bind.chain];
        const std::vector<int> &ids = chain.particles;
        const int n = static_cast<int>(ids.size()), k = bind.segment;
        const SpacePoint origin = particles[ids[k]].at;
        auto local = [&](int j) { return j == k ? Vec2{0.0f, 0.0f} : space.between(origin, particles[ids[j]].at); };
        auto dir = [&](int j) { return (local(j + 1) - local(j)).normalized(); };
        const Vec2 here = dir(k);
        const Vec2 b = k + 1 == n - 1 ? here * (chain.spine[k + 1] - chain.spine[k]).length() : local(k + 1);
        float hand = chain.hand;
        Vec2 ta = here;
        if (k > 0)
        {
            const Vec2 mid = dir(k - 1) + here;
            ta = mid.lengthSq() > 1e-8f ? mid.normalized() : here;
        }
        else if (chain.parent >= 0)
        {
            // The rest root tangent turned (and mirrored) as the parent
            // triangle is: the map taking its rest sides to its sides now.
            const std::array<int, 3> &t = skin.triangles[chain.parent];
            const std::array<Vec2, 3> &r = skin.restTriangles[chain.parent];
            const Vec2 qa = space.between(origin, particles[t[0]].at);
            const Vec2 cb = space.between(origin, particles[t[1]].at) - qa, cc = space.between(origin, particles[t[2]].at) - qa;
            const Vec2 rb = r[1] - r[0], rc = r[2] - r[0];
            const float det = rb.x * rc.y - rb.y * rc.x;
            const Vec2 rest = (chain.spine[1] - chain.spine[0]).normalized();
            if (std::fabs(det) > 1e-12f)
            {
                // rest = rb * x + rc * y; now = cb * x + cc * y.
                const float x = (rest.x * rc.y - rest.y * rc.x) / det, y = (rb.x * rest.y - rb.y * rest.x) / det;
                const Vec2 now = cb * x + cc * y;
                if (now.lengthSq() > 1e-12f)
                    ta = now.normalized();
                hand = (cb.x * cc.y - cb.y * cc.x) * det < 0.0f ? -1.0f : 1.0f;
            }
        }
        Vec2 tb = here;
        if (k + 1 < n - 1)
        {
            const Vec2 mid = here + dir(k + 1);
            tb = mid.lengthSq() > 1e-8f ? mid.normalized() : dir(k + 1);
        }
        Vec2 d1;
        float curvature;
        const Vec2 on = skinCurve({0.0f, 0.0f}, b, ta, tb, bind.u, d1, curvature);
        const Vec2 along = d1.normalized(), left = Vec2{-along.y, along.x} * hand;
        // Across the curve, drawn in on the inside of a tight bend (in the
        // drawing's terms: curvature and offset both turn with the hand).
        float across = bind.local.y;
        const float inward = across * curvature * hand;
        if (inward > Skin::FOLD_START)
            across *= (Skin::FOLD_START + Skin::FOLD_EASE * std::tanh((inward - Skin::FOLD_START) / Skin::FOLD_EASE)) /
                      inward;
        const Vec2 way = on + along * bind.local.x + left * across;
        if (!turn)
            return way.lengthSq() > 0.0f ? space.move(origin, way) : origin;
        // The turn: the rest curve's tangent at the same place (rest in the
        // drawing's terms) taken to the tangent now; the drawing's axes go
        // where that map takes them (along the rest tangent: along; across
        // it: left).
        std::vector<Vec2> dirs;
        for (size_t j = 0; j + 1 < chain.spine.size(); j++)
            dirs.push_back((chain.spine[j + 1] - chain.spine[j]).normalized());
        const std::vector<Vec2> restT = curveTangents(dirs, dirs.front());
        Vec2 restD1;
        float restCurvature;
        skinCurve(chain.spine[k], chain.spine[k + 1], restT[k], restT[k + 1], bind.u, restD1, restCurvature);
        const Vec2 ra = restD1.normalized(), rl = {-ra.y, ra.x};
        turn->hand = hand;
        turn->axis = nearestTurn(along * ra.x + left * rl.x, along * ra.y + left * rl.y, hand);
        if (way.lengthSq() == 0.0f)
            return origin;
        return space.move(origin, way, &turn->axis);
    }
    // From the particle weighed most (the shortest walk: a corner on a
    // particle is that particle's place).
    int from = 0;
    for (int k = 1; k < 3; k++)
        if (bind.weight[k] > bind.weight[from])
            from = k;
    const SpacePoint a = particles[bind.particle[from]].at;
    Vec2 way = {0.0f, 0.0f};
    for (int k = 0; k < 3; k++)
        if (k != from && bind.weight[k] != 0.0f)
            way = way + space.between(a, particles[bind.particle[k]].at) * bind.weight[k];
    if (!turn)
        return way.lengthSq() > 0.0f ? space.move(a, way) : a;
    // The turn: the map taking the triangle's rest sides (from its corner
    // 0) to its sides now, in a's chart; mirrored where it turns over.
    *turn = SkinTurn{};
    if (bind.triangle >= 0)
    {
        const std::array<Vec2, 3> &r = skin.restTriangles[bind.triangle];
        const Vec2 rb = r[1] - r[0], rc = r[2] - r[0];
        auto corner = [&](int j) {
            return j == from ? Vec2{0.0f, 0.0f} : space.between(a, particles[bind.particle[j]].at);
        };
        const Vec2 q0 = corner(0), cb = corner(1) - q0, cc = corner(2) - q0;
        const float det = rb.x * rc.y - rb.y * rc.x;
        if (std::fabs(det) > 1e-12f)
        {
            // m = now · rest⁻¹: its columns, where the drawing's x and y go.
            const Vec2 mx = (cb * rc.y - cc * rb.y) * (1.0f / det), my = (cc * rb.x - cb * rc.x) * (1.0f / det);
            turn->hand = (cb.x * cc.y - cb.y * cc.x) * det < 0.0f ? -1.0f : 1.0f;
            turn->axis = nearestTurn(mx, my, turn->hand);
        }
    }
    if (way.lengthSq() == 0.0f)
        return a;
    return space.move(a, way, &turn->axis);
}
} // namespace

// ---------------------------------------------------------------------------
// posePoint, pose — see the header.
// ---------------------------------------------------------------------------
SpacePoint posePoint(const Skin &skin, const Skin::Bind &bind, const std::vector<ParticleWorld::Particle> &particles,
                     const ParticleSpace &space)
{
    return poseBound(skin, bind, particles, space, nullptr);
}

SpacePoint posePoint(const Skin &skin, const Skin::Bind &bind, const std::vector<ParticleWorld::Particle> &particles,
                     const ParticleSpace &space, SkinTurn &turn)
{
    return poseBound(skin, bind, particles, space, &turn);
}

void pose(const Skin &skin, const ParticleWorld &world, const ParticleSpace &space, SkinPose &out)
{
    const std::vector<ParticleWorld::Particle> &particles = world.particles();
    // The body's triangles still whole: their sides' distances there, their
    // corners of one body.
    std::unordered_map<int, int> slot; // a particle's place among the skin's (its index in `linked`)
    for (const std::array<int, 3> &t : skin.triangles)
        for (int i : t)
            slot.emplace(i, static_cast<int>(slot.size()));
    std::vector<std::vector<int>> linked(slot.size());
    world.forEachDistance([&](int a, int b) {
        const auto sa = slot.find(a), sb = slot.find(b);
        if (sa != slot.end() && sb != slot.end())
        {
            linked[sa->second].push_back(b);
            linked[sb->second].push_back(a);
        }
    });
    auto joined = [&](int a, int b) {
        const std::vector<int> &l = linked[slot[a]];
        return std::find(l.begin(), l.end(), b) != l.end();
    };
    std::vector<char> whole(skin.triangles.size());
    for (size_t k = 0; k < skin.triangles.size(); k++)
    {
        const std::array<int, 3> &t = skin.triangles[k];
        whole[k] = particles[t[0]].body == particles[t[1]].body && particles[t[0]].body == particles[t[2]].body &&
                   !particles[t[0]].gone && joined(t[0], t[1]) && joined(t[1], t[2]) && joined(t[2], t[0]);
    }
    out.kept.resize(skin.drawing.triangles.size());
    for (size_t k = 0; k < skin.drawing.triangles.size(); k++)
    {
        const std::array<int, 3> &t = skin.drawing.triangles[k];
        const Skin::Bind &a = skin.binds[t[0]], &b = skin.binds[t[1]], &c = skin.binds[t[2]];
        if (a.chain >= 0) // a chain's part (each its own): while its particles are there
        {
            out.kept[k] = !particles[a.particle[0]].gone && !particles[b.particle[0]].gone &&
                          !particles[c.particle[0]].gone;
            continue;
        }
        out.kept[k] = whole[a.triangle] && whole[b.triangle] && whole[c.triangle] &&
                      particles[a.particle[0]].body == particles[b.particle[0]].body &&
                      particles[a.particle[0]].body == particles[c.particle[0]].body;
    }
    out.at.resize(skin.binds.size());
    out.position.resize(skin.binds.size());
    for (size_t i = 0; i < skin.binds.size(); i++)
    {
        out.at[i] = posePoint(skin, skin.binds[i], particles, space);
        out.position[i] = space.position(out.at[i]);
    }
}

} // namespace mobius
