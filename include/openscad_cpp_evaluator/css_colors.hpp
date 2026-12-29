#pragma once

#include <array>
#include <optional>
#include <string>

namespace oscadeval {

// CLEAN-ROOM: to be written from the behaviour specification.
std::optional<std::array<double, 4>> parseColor(const std::string& text);

// parseColor with the alpha replaced, and white for anything unparseable.
// For export options (SVG/PDF fill and stroke), which have no warning path.
std::array<double, 4> cssColor(const std::string& name, double alpha = 1.0);

} // namespace oscadeval
