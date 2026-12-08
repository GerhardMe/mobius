#pragma once
#include "mobius/shapes/laid_shapes.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace mobius
{
// ---------------------------------------------------------------------------
// The laid-out objects kept in a file (from Displaced's laid_cache.*): what
// laying a scene's objects on its surface works out (per object its
// corners, sides and fills, places on the surface, and its check numbers)
// read back on the next load instead of worked out again (the wormhole
// scene: ~23 s laid, well under a second read). The file holds a hash of
// everything that went into it (layingHash): the scene's text of what is
// laid (its surface, scale and map, its objects, its frozen shape bodies:
// Scene::load), the files given (the mesh, each object's SVG), and
// LAYING_VERSION, raised whenever the laying
// code changes what it makes; a file whose hash differs is laid out anew
// and written over. Files go in .cache/ (kept out of git), named after the
// scene (laidCachePath).
// ---------------------------------------------------------------------------
// (Not the whole scene: its other bodies, not laid, can change and the
// file still serve. Text, not the points worked out from it: the web's
// maths library rounds a turned point differently, and the file is laid
// natively for the web.)
uint64_t layingHash(const std::string &layingText, const std::vector<std::string> &files);
std::string laidCachePath(const std::string &scenePath);

// Reads the laid-out results into objects (each already placed, its SVG
// loaded); false (and objects as they were) if the file is missing, its
// hash is not hash, or it does not fit them.
bool readLaidCache(const std::string &path, uint64_t hash, std::vector<LaidShapes::Object> &objects);
// Writes them; false if the file cannot be written.
bool writeLaidCache(const std::string &path, uint64_t hash, const std::vector<LaidShapes::Object> &objects);

} // namespace mobius
