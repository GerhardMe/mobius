#include "mobius/shapes/svg_shape.hpp"
#include <pugixml.hpp>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <sstream>

namespace mobius
{
namespace
{
// "#rrggbb" or "#rgb"; anything else white.
SvgShape::Colour parseColour(const char *s)
{
    SvgShape::Colour c;
    unsigned int hex = 0;
    if (s[0] == '#' && std::strlen(s) == 7 && sscanf(s, "#%06x", &hex) == 1)
        c = {static_cast<uint8_t>(hex >> 16), static_cast<uint8_t>(hex >> 8), static_cast<uint8_t>(hex)};
    else if (s[0] == '#' && std::strlen(s) == 4 && sscanf(s, "#%03x", &hex) == 1)
        c = {static_cast<uint8_t>((hex >> 8 & 0xF) * 17), static_cast<uint8_t>((hex >> 4 & 0xF) * 17),
             static_cast<uint8_t>((hex & 0xF) * 17)};
    return c;
}

// An attribute as SVG's presentation attributes go: the element's own, else
// its nearest enclosing group's.
const char *inherited(pugi::xml_node node, const char *name)
{
    for (pugi::xml_node n = node; n; n = n.parent())
        if (pugi::xml_attribute a = n.attribute(name))
            return a.value();
    return "";
}

SvgShape::Colour shapeColour(pugi::xml_node node)
{
    const char *stroke = inherited(node, "stroke");
    if (stroke[0] && std::strcmp(stroke, "none") != 0)
        return parseColour(stroke);
    return parseColour(inherited(node, "fill"));
}

// "x1,y1 x2,y2 ..." or "x1 y1 x2 y2 ...".
std::vector<Vec2> parsePoints(const char *s)
{
    std::vector<Vec2> out;
    std::string text(s);
    for (char &c : text)
        if (c == ',')
            c = ' ';
    std::istringstream in(text);
    float x, y;
    while (in >> x >> y)
        out.push_back({x, y});
    return out;
}

// Path data: subpaths of straight lines (M, L, H, V, Z, absolute and
// relative, with implicit repeated coordinates); a curve ends the path,
// warned. A subpath ending where it started is closed.
std::vector<SvgShape::Outline> parsePath(const char *d)
{
    std::vector<SvgShape::Outline> result;
    SvgShape::Outline cur;
    Vec2 pos = {0, 0}, start = {0, 0};
    char cmd = 0;
    auto flush = [&]() {
        if (cur.points.size() >= 2)
            result.push_back(cur);
        cur = SvgShape::Outline{};
    };
    auto number = [](const char *&s, float &v) {
        while (*s && (std::isspace(static_cast<unsigned char>(*s)) || *s == ','))
            s++;
        char *end;
        v = std::strtof(s, &end);
        if (end == s)
            return false;
        s = end;
        return true;
    };
    const char *s = d;
    while (*s)
    {
        while (*s && (std::isspace(static_cast<unsigned char>(*s)) || *s == ','))
            s++;
        if (!*s)
            break;
        if (std::isalpha(static_cast<unsigned char>(*s)))
            cmd = *s++;
        const bool rel = std::islower(static_cast<unsigned char>(cmd));
        float x, y;
        switch (std::toupper(static_cast<unsigned char>(cmd)))
        {
        case 'M':
            if (!number(s, x) || !number(s, y))
                return result;
            flush();
            pos = rel ? pos + Vec2{x, y} : Vec2{x, y};
            start = pos;
            cur.points.push_back(pos);
            cmd = rel ? 'l' : 'L';
            break;
        case 'L':
            if (!number(s, x) || !number(s, y))
                return result;
            pos = rel ? pos + Vec2{x, y} : Vec2{x, y};
            cur.points.push_back(pos);
            break;
        case 'H':
            if (!number(s, x))
                return result;
            pos.x = rel ? pos.x + x : x;
            cur.points.push_back(pos);
            break;
        case 'V':
            if (!number(s, y))
                return result;
            pos.y = rel ? pos.y + y : y;
            cur.points.push_back(pos);
            break;
        case 'Z':
            cur.closed = true;
            flush();
            pos = start;
            cur.points.push_back(pos);
            cmd = 0;
            break;
        default:
            fprintf(stderr, "  path command '%c' not read\n", cmd);
            flush();
            return result;
        }
    }
    flush();
    for (SvgShape::Outline &o : result)
        if (!o.closed && o.points.size() >= 4 && (o.points.front() - o.points.back()).lengthSq() < 1e-6f)
            o.closed = true;
    return result;
}

// An element's outlines as drawn (not yet turned or scaled).
std::vector<SvgShape::Outline> elementOutlines(pugi::xml_node node, const std::string &tag)
{
    SvgShape::Outline o;
    if (tag == "polygon" || tag == "polyline")
    {
        o.points = parsePoints(node.attribute("points").value());
        o.closed = tag == "polygon";
        return {o};
    }
    if (tag == "line")
    {
        o.points = {{node.attribute("x1").as_float(), node.attribute("y1").as_float()},
                    {node.attribute("x2").as_float(), node.attribute("y2").as_float()}};
        return {o};
    }
    if (tag == "path")
        return parsePath(node.attribute("d").value());
    if (tag == "rect")
    {
        const float x = node.attribute("x").as_float(), y = node.attribute("y").as_float();
        const float w = node.attribute("width").as_float(), h = node.attribute("height").as_float();
        if (w <= 0.0f || h <= 0.0f)
            return {};
        o.points = {{x, y}, {x + w, y}, {x + w, y + h}, {x, y + h}};
        o.closed = true;
        return {o};
    }
    float rx, ry;
    if (tag == "circle")
        rx = ry = node.attribute("r").as_float();
    else if (tag == "ellipse")
    {
        rx = node.attribute("rx").as_float();
        ry = node.attribute("ry").as_float();
    }
    else
        return {};
    if (rx <= 0.0f || ry <= 0.0f)
        return {};
    const float cx = node.attribute("cx").as_float(), cy = node.attribute("cy").as_float();
    static constexpr int SEGMENTS = 64;
    for (int i = 0; i < SEGMENTS; i++)
    {
        const float angle = 2.0f * static_cast<float>(M_PI) * static_cast<float>(i) / SEGMENTS;
        o.points.push_back({cx + rx * std::cos(angle), cy + ry * std::sin(angle)});
    }
    o.closed = true;
    return {o};
}
} // namespace

float SvgShape::Outline::area2() const
{
    if (!closed)
        return 0.0f;
    float sum = 0.0f;
    for (size_t i = 0; i < points.size(); i++)
    {
        const Vec2 p = points[i], q = points[(i + 1) % points.size()];
        sum += p.x * q.y - q.x * p.y;
    }
    return sum;
}

// ---------------------------------------------------------------------------
// load — see the header. Repeated corners are dropped (and a closing one
// equal to the first); outlines of fewer than two corners are left out.
// ---------------------------------------------------------------------------
bool SvgShape::load(const std::string &path, float rotation, float scale)
{
    pugi::xml_document doc;
    const pugi::xml_parse_result result = doc.load_file(path.c_str());
    if (!result)
    {
        fprintf(stderr, "Cannot read the SVG %s: %s\n", path.c_str(), result.description());
        return false;
    }
    const float c = std::cos(rotation), s = std::sin(rotation);
    auto placed = [&](Vec2 p) { return Vec2{scale * (c * p.x - s * p.y), scale * (s * p.x + c * p.y)}; };
    outlines.clear();
    parts = {Part{}};
    anchors.clear();
    int elements = 0;
    std::function<void(pugi::xml_node, int)> walk = [&](pugi::xml_node node, int part) {
        for (pugi::xml_node child : node.children())
        {
            const std::string tag = child.name();
            if (tag == "g" || tag == "svg")
            {
                int inner = part;
                if (const char *name = child.attribute("data-part").value(); name[0])
                {
                    Part p;
                    p.name = name;
                    for (Vec2 q : parsePoints(child.attribute("data-spine").value()))
                        p.spine.push_back(placed(q));
                    p.limb.bend = child.attribute("data-limb-bend").as_float(p.limb.bend);
                    p.limb.springDamping = child.attribute("data-limb-spring-damping").as_float(p.limb.springDamping);
                    p.limb.drag = child.attribute("data-limb-drag").as_float(p.limb.drag);
                    p.limb.density = child.attribute("data-limb-density").as_float(p.limb.density);
                    if (const char *stiffness = child.attribute("data-limb-stiffness").value(); stiffness[0])
                        if (std::sscanf(stiffness, "%f %f", &p.limb.rootHertz, &p.limb.tipHertz) == 1)
                            p.limb.tipHertz = p.limb.rootHertz;
                    inner = static_cast<int>(parts.size());
                    parts.push_back(p);
                }
                walk(child, inner);
                continue;
            }
            if (const char *anchor = child.attribute("data-anchor").value(); anchor[0])
            {
                const std::vector<Outline> shapes = elementOutlines(child, tag);
                if (!shapes.empty() && !shapes[0].points.empty())
                {
                    Vec2 sum = {0.0f, 0.0f};
                    for (Vec2 p : shapes[0].points)
                        sum = sum + p;
                    anchors.push_back({anchor, placed(sum * (1.0f / static_cast<float>(shapes[0].points.size())))});
                }
                continue;
            }
            // Counted only where it is a shape (one that gives no outline,
            // a curve, a rect of no width, still counted): a title, a style
            // or a text an editor adds numbers nothing.
            if (tag != "path" && tag != "rect" && tag != "circle" && tag != "ellipse" && tag != "polygon" &&
                tag != "polyline" && tag != "line")
                continue;
            const int element = elements++;
            for (Outline &o : elementOutlines(child, tag))
            {
                std::vector<Vec2> points;
                for (Vec2 p : o.points)
                {
                    const Vec2 q = placed(p);
                    if (points.empty() || (q - points.back()).lengthSq() > 1e-8f)
                        points.push_back(q);
                }
                if (o.closed && points.size() > 1 && (points.front() - points.back()).lengthSq() <= 1e-8f)
                    points.pop_back();
                if (points.size() < 2)
                    continue;
                o.points = points;
                o.closed = o.closed && points.size() >= 3;
                o.colour = shapeColour(child);
                o.hollow = std::strcmp(inherited(child, "data-hollow"), "true") == 0;
                o.part = part;
                o.element = element;
                o.texture = inherited(child, "data-texture");
                outlines.push_back(o);
            }
        }
    };
    pugi::xml_node svg = doc.child("svg");
    walk(svg ? svg : doc.first_child(), 0);
    return true;
}

bool SvgShape::jointed() const
{
    for (const Part &p : parts)
        if (p.spine.size() >= 2)
            return true;
    return false;
}

int SvgShape::anchor(const std::string &name) const
{
    for (size_t k = 0; k < anchors.size(); k++)
        if (anchors[k].name == name)
            return static_cast<int>(k);
    return -1;
}

std::vector<std::vector<Vec2>> SvgShape::loops() const
{
    std::vector<std::vector<Vec2>> out;
    for (const Outline &o : outlines)
        if (o.closed)
            out.push_back(o.points);
    return out;
}

} // namespace mobius
