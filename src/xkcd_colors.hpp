#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>

namespace oscadeval {

// The xkcd colour survey's names -> 0xRRGGBB, lowercase keys, no "xkcd:"
// prefix. See xkcd_colors.cpp.
const std::unordered_map<std::string, uint32_t>& xkcdColorTable();

} // namespace oscadeval
