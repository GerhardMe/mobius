#pragma once
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// Minimal JSON helpers — string-search based, no external dependencies.
//
// Good enough for the small hand-written asset files (texture definitions,
// maps). Each lookup returns the FIRST occurrence of "key" in the given text,
// so for nested objects pass the object's own substring (see objectArray).
// ---------------------------------------------------------------------------
namespace json
{
    inline bool readFile(const std::string& path, std::string& out) {
        std::ifstream file(path);
        if (!file.is_open()) return false;
        std::stringstream buf;
        buf << file.rdbuf();
        out = buf.str();
        return true;
    }

    // Position just after the ':' following "key", or npos.
    inline size_t valuePos(const std::string& json, const std::string& key) {
        size_t pos = json.find("\"" + key + "\"");
        if (pos == std::string::npos) return pos;
        pos = json.find(':', pos);
        return pos == std::string::npos ? pos : pos + 1;
    }

    inline std::string getString(const std::string& json, const std::string& key,
                                 const std::string& def = "") {
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return def;
        pos = json.find('"', pos);
        if (pos == std::string::npos) return def;
        size_t end = json.find('"', pos + 1);
        if (end == std::string::npos) return def;
        return json.substr(pos + 1, end - pos - 1);
    }

    inline float getFloat(const std::string& json, const std::string& key, float def = 0.0f) {
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return def;
        try { return std::stof(json.substr(pos)); } catch (...) { return def; }
    }

    inline int getInt(const std::string& json, const std::string& key, int def = 0) {
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return def;
        try { return std::stoi(json.substr(pos)); } catch (...) { return def; }
    }

    // [a, b, c, ...] → its numbers (empty if none).
    inline std::vector<float> getNumbers(const std::string& json, const std::string& key) {
        std::vector<float> out;
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return out;
        pos = json.find('[', pos);
        if (pos == std::string::npos) return out;
        const size_t end = json.find(']', pos);
        if (end == std::string::npos) return out;
        std::stringstream in(json.substr(pos + 1, end - pos - 1));
        std::string item;
        while (std::getline(in, item, ','))
            try { out.push_back(std::stof(item)); } catch (...) {}
        return out;
    }

    // The object under "key" → its raw "{...}" substring ("" if none).
    inline std::string getObject(const std::string& json, const std::string& key) {
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return "";
        pos = json.find_first_not_of(" \t\r\n", pos);
        if (pos == std::string::npos || json[pos] != '{') return "";
        size_t end = pos + 1;
        for (int depth = 1; end < json.size() && depth > 0; end++) {
            if (json[end] == '{') depth++;
            else if (json[end] == '}') depth--;
        }
        return json.substr(pos, end - pos);
    }

    // Array of objects under "key" → one raw "{...}" substring per object.
    inline std::vector<std::string> getObjectArray(const std::string& json, const std::string& key) {
        std::vector<std::string> result;
        size_t pos = valuePos(json, key);
        if (pos == std::string::npos) return result;
        pos = json.find('[', pos);
        if (pos == std::string::npos) return result;

        // Find the matching ']'
        size_t end = pos + 1;
        for (int depth = 1; end < json.size() && depth > 0; end++) {
            if (json[end] == '[') depth++;
            else if (json[end] == ']') depth--;
        }

        size_t objStart = pos;
        while ((objStart = json.find('{', objStart)) != std::string::npos && objStart < end) {
            size_t objEnd = objStart + 1;
            for (int depth = 1; objEnd < json.size() && depth > 0; objEnd++) {
                if (json[objEnd] == '{') depth++;
                else if (json[objEnd] == '}') depth--;
            }
            result.push_back(json.substr(objStart, objEnd - objStart));
            objStart = objEnd;
        }
        return result;
    }
}

} // namespace mobius
