#pragma once
// Limits on what an imported file can make the importers do. A file is
// untrusted input: DXF blocks, 3MF components, X3D/VRML DEF/USE and SVG
// <use> each let a small file name its contents again and again, and
// nesting drives the parsers' recursion.

#include <cstddef>
#include <stdexcept>
#include <string>

namespace oscadeval {

// Elements (segments, triangles, points) one import may produce once
// blocks, components and uses are expanded. Far beyond any real drawing or
// mesh; a file past it is a bomb, and would exhaust memory first.
inline constexpr size_t kMaxImportElements = 20'000'000;

// How deeply an X3D, VRML or SVG file may nest its elements: the parsers
// and walks recurse once per level. libxml2's default is 256.
inline constexpr int kMaxImportDepth = 256;

// `what` names the file as the importer's other errors do: "3MF file 'x'", "X3D".
[[noreturn]] inline void throwImportTooLarge(const std::string& what) {
    throw std::runtime_error(what + ": expands to more than " + std::to_string(kMaxImportElements) + " elements");
}

[[noreturn]] inline void throwImportTooDeep(const std::string& what) {
    throw std::runtime_error(what + ": nests more than " + std::to_string(kMaxImportDepth) + " levels deep");
}

} // namespace oscadeval
