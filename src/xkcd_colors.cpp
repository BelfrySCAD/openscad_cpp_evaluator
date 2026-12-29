// CLEAN-ROOM: to be written from the behaviour specification.

#include "xkcd_colors.hpp"

namespace oscadeval {

const std::unordered_map<std::string, std::array<unsigned char, 3>>& xkcdColorTable() {
    static const std::unordered_map<std::string, std::array<unsigned char, 3>> table = {
    };
    return table;
}

} // namespace oscadeval
