#pragma once
// Numbers in imported text files, refused where OpenSCAD 2026.11-RC1
// refuses them (seen by running it).

#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <string>

namespace oscadeval {

// All of `s` must be a number, as strtod reads one ("inf" and "nan" too),
// and one a normal double can hold: 1e999 and 1e-400 are not. (Nor is a
// subnormal in hex, which OpenSCAD does read.)
inline bool parseNumber(const std::string& s, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    errno = 0;
    out = std::strtod(s.c_str(), &end);
    return end == s.c_str() + s.size() && errno != ERANGE && std::fpclassify(out) != FP_SUBNORMAL;
}

// Whether a DXF group code's value is a number. The others are not read.
inline bool isDxfNumber(long code) {
    return (code >= 10 && code <= 16) || (code >= 20 && code <= 26) || (code >= 40 && code <= 42) || code == 50 ||
           code == 51 || code == 70;
}

// The value of such a code; 70 holds an int, in plain digits.
inline bool parseDxfNumber(long code, const std::string& s, double& out) {
    return parseNumber(s, out) &&
           (code != 70 || (s.find_first_not_of("+-0123456789") == std::string::npos && out >= INT_MIN && out <= INT_MAX));
}

} // namespace oscadeval
