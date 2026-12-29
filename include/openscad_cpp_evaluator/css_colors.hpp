#pragma once

#include <array>
#include <optional>
#include <string>

namespace oscadeval {

// Red, green, blue and alpha, from 0 to 1, of a CSS name, "xkcd:" and a name
// of the xkcd survey, or "#rgb", "#rgba", "#rrggbb" or "#rrggbbaa". Case does
// not matter. nullopt if it is no colour.
std::optional<std::array<double, 4>> parseColor(const std::string& text);

// parseColor with the alpha replaced, and white for anything unparseable.
// For export options (SVG/PDF fill and stroke), which have no warning path.
std::array<double, 4> cssColor(const std::string& name, double alpha = 1.0);

} // namespace oscadeval
