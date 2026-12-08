#include "mobius/shapes/laid_cache.hpp"
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace mobius
{
// Raised whenever the laying code (Surface's walk, aim and fillRegion,
// LaidShapes' use of them) changes what it makes, so older files are laid
// out anew.
static constexpr uint32_t LAYING_VERSION = 2;
static constexpr char MAGIC[8] = {'S', 'A', 'D', 'L', 'A', 'I', 'D', '1'};

// FNV-1a, 64 bits, carried on from h.
static uint64_t fnv(const void *data, size_t n, uint64_t h)
{
    const auto *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < n; i++)
        h = (h ^ bytes[i]) * 1099511628211ull;
    return h;
}

uint64_t layingHash(const std::string &layingText, const std::vector<std::string> &files)
{
    uint64_t h = 14695981039346656037ull;
    h = fnv(&LAYING_VERSION, sizeof(LAYING_VERSION), h);
    h = fnv(layingText.data(), layingText.size(), h);
    for (const std::string &path : files)
    {
        std::ifstream in(path, std::ios::binary);
        const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        const uint64_t size = bytes.size();
        h = fnv(&size, sizeof(size), h); // so a missing file and an empty one differ from a moved byte
        h = fnv(bytes.data(), bytes.size(), h);
    }
    return h;
}

std::string laidCachePath(const std::string &scenePath)
{
    return (std::filesystem::path(".cache") / std::filesystem::path(scenePath).filename()).string() + ".laid";
}

// ---------------------------------------------------------------------------
// The file: MAGIC, the hash, the object count; then per object its outline
// count and corner starts, its corners (count, places), its sides (count;
// each a count and places), its fills (count; each a count and three places
// a piece), its worst corner and its fill ratios (count, floats). A place:
// its triangle (int32), its three weights (floats). As the machine writes
// it: the file is a cache of this machine's, never shared.
// ---------------------------------------------------------------------------
namespace
{
struct Writer
{
    std::vector<uint8_t> bytes;
    template <typename T> void put(const T &v)
    {
        const auto *p = reinterpret_cast<const uint8_t *>(&v);
        bytes.insert(bytes.end(), p, p + sizeof(T));
    }
    void place(const Surface::Place &p)
    {
        put<int32_t>(p.triangle);
        put(p.w0);
        put(p.w1);
        put(p.w2);
    }
    void places(const std::vector<Surface::Place> &list)
    {
        put<uint32_t>(static_cast<uint32_t>(list.size()));
        for (const Surface::Place &p : list)
            place(p);
    }
};

struct Reader
{
    const std::vector<uint8_t> &bytes;
    size_t at = 0;
    bool ok = true;
    template <typename T> T get()
    {
        T v{};
        if (at + sizeof(T) > bytes.size())
        {
            ok = false;
            return v;
        }
        std::memcpy(&v, &bytes[at], sizeof(T));
        at += sizeof(T);
        return v;
    }
    Surface::Place place()
    {
        Surface::Place p;
        p.triangle = get<int32_t>();
        p.w0 = get<float>();
        p.w1 = get<float>();
        p.w2 = get<float>();
        return p;
    }
    // A count, refused (ok false) if more than could fit in what is left.
    uint32_t count(size_t eachAtLeast)
    {
        const uint32_t n = get<uint32_t>();
        if (static_cast<uint64_t>(n) * eachAtLeast > bytes.size() - std::min(at, bytes.size()))
            ok = false;
        return ok ? n : 0;
    }
    std::vector<Surface::Place> places()
    {
        std::vector<Surface::Place> out(count(16));
        for (Surface::Place &p : out)
            p = place();
        return out;
    }
};
} // namespace

bool writeLaidCache(const std::string &path, uint64_t hash, const std::vector<LaidShapes::Object> &objects)
{
    Writer w;
    w.bytes.insert(w.bytes.end(), MAGIC, MAGIC + sizeof(MAGIC));
    w.put(hash);
    w.put<uint32_t>(static_cast<uint32_t>(objects.size()));
    for (const LaidShapes::Object &o : objects)
    {
        w.put<uint32_t>(static_cast<uint32_t>(o.cornerStart.size()));
        for (size_t s : o.cornerStart)
            w.put<uint64_t>(s);
        w.places(o.corners);
        w.put<uint32_t>(static_cast<uint32_t>(o.sides.size()));
        for (const std::vector<Surface::Place> &side : o.sides)
            w.places(side);
        w.put<uint32_t>(static_cast<uint32_t>(o.fills.size()));
        for (const std::vector<std::array<Surface::Place, 3>> &fill : o.fills)
        {
            w.put<uint32_t>(static_cast<uint32_t>(fill.size()));
            for (const std::array<Surface::Place, 3> &piece : fill)
                for (const Surface::Place &p : piece)
                    w.place(p);
        }
        w.put(o.worstCorner);
        w.put<uint32_t>(static_cast<uint32_t>(o.fillRatio.size()));
        for (float r : o.fillRatio)
            w.put(r);
    }
    std::error_code error;
    std::filesystem::create_directories(std::filesystem::path(path).parent_path(), error);
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char *>(w.bytes.data()), static_cast<std::streamsize>(w.bytes.size()));
    return static_cast<bool>(out);
}

// ---------------------------------------------------------------------------
// readLaidCache — see the header. Read into copies first, so a file that
// turns out wrong partway leaves the objects as they were; each object's
// corners must match its drawing's, and its fills its outlines.
// ---------------------------------------------------------------------------
bool readLaidCache(const std::string &path, uint64_t hash, std::vector<LaidShapes::Object> &objects)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        return false;
    const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (bytes.size() < sizeof(MAGIC) || std::memcmp(bytes.data(), MAGIC, sizeof(MAGIC)) != 0)
        return false;
    Reader r{bytes, sizeof(MAGIC)};
    if (r.get<uint64_t>() != hash || r.get<uint32_t>() != objects.size() || !r.ok)
        return false;
    std::vector<LaidShapes::Object> read = objects;
    for (LaidShapes::Object &o : read)
    {
        o.cornerStart.assign(r.count(8), 0);
        for (size_t &s : o.cornerStart)
            s = r.get<uint64_t>();
        o.corners = r.places();
        o.sides.assign(r.count(4), {});
        for (std::vector<Surface::Place> &side : o.sides)
            side = r.places();
        o.fills.assign(r.count(4), {});
        for (std::vector<std::array<Surface::Place, 3>> &fill : o.fills)
        {
            fill.assign(r.count(48), {});
            for (std::array<Surface::Place, 3> &piece : fill)
                for (Surface::Place &p : piece)
                    p = r.place();
        }
        o.worstCorner = r.get<float>();
        o.fillRatio.assign(r.count(4), 0.0f);
        for (float &f : o.fillRatio)
            f = r.get<float>();
        size_t corners = 0;
        for (const SvgShape::Outline &outline : o.shape.outlines)
            corners += outline.points.size();
        if (!r.ok || o.corners.size() != corners || o.sides.size() != corners ||
            o.fills.size() != o.shape.outlines.size() || o.cornerStart.size() != o.shape.outlines.size() + 1)
            return false;
    }
    if (!r.ok || r.at != bytes.size())
        return false;
    objects = std::move(read);
    return true;
}

} // namespace mobius
