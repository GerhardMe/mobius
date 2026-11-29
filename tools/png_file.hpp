#pragma once
#include <cstdint>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// savePng — w × h pixels (r, g, b, a bytes, row by row from the top) to a
// PNG file, for the checks that save what the game draws (--minimap-save).
// Written uncompressed (deflate's stored blocks), so it needs no library;
// the files are larger than they could be. False if the file cannot be
// written.
// ---------------------------------------------------------------------------
bool savePng(const std::string &path, int w, int h, const std::vector<uint8_t> &rgba);
