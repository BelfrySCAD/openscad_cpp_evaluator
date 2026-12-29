#include "openscad_cpp_evaluator/css_colors.hpp"
#include "xkcd_colors.hpp"

#include <cctype>
#include <optional>
#include <unordered_map>

namespace oscadeval {

namespace {

} // namespace

// CLEAN-ROOM: to be written from the behaviour specification.
std::optional<std::array<double, 4>> parseColor(const std::string&) { return std::nullopt; }

std::array<double, 4> cssColor(const std::string& name, double alpha) {
    auto c = parseColor(name);
    if (!c) return {1.0, 1.0, 1.0, alpha};
    return {(*c)[0], (*c)[1], (*c)[2], alpha};
}

} // namespace oscadeval
