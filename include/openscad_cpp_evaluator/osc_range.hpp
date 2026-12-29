#pragma once

#include <cmath>
#include <compare>
#include <limits>

namespace oscadeval {

// `[start:step:end]` -- a plain 3-slot struct, not an expanded list. Mirrors
// the Python reference's OscRange object exactly: echoed as
// "[start : step : end]", only expanded to a list when iterated (for/list
// comprehension/intersection_for).
struct OscRange {
    double start = 0.0;
    double step = 1.0;
    double end = 0.0;

    // Has no elements: a direction that disagrees with the bounds, or a NaN
    // anywhere in it. A zero step counts as ascending, as in the reference
    // (RangeType::numValues): `[5:0:0]` has none, `[0:0:0]` one and
    // `[0:0:5]` too many, though a loop over any of them yields nothing
    // (rangeElementCount).
    bool isEmpty() const {
        if (std::isnan(start) || std::isnan(step) || std::isnan(end)) return true;
        if (step == 0.0) return start > end;
        return (end - start) / step < -1e-10;
    }

    // Two EMPTY ranges are equal whatever their bounds -- the reference
    // compares element counts first, so `[5:1:0] == [10:1:0]` is true, and
    // so is `[0:nan:inf] == [5:1:0]`. Only if both yield something does it
    // compare start, step and the number of elements (so `[0:1:2.5] == [0:2]`).
    //
    // This is not a NaN rule, though a NaN range is caught by it: checked
    // against the reference, `nan == nan` is false and `[nan] == [nan]` is
    // false, so nothing else treats NaN as equal to itself. Ranges are
    // special because emptiness is.
    //
    // It matters well beyond range comparison: BOSL2 defines
    // `is_nan(x) = (x != x)`, so a self-unequal range made typeof() answer
    // "nan" for one, where the reference says "invalid".
    //
    // An empty range is less than any other.
    friend std::partial_ordering operator<=>(const OscRange& a, const OscRange& b) {
        const bool ae = a.isEmpty(), be = b.isEmpty();
        if (ae || be) return be <=> ae;
        if (const auto c = a.start <=> b.start; c != 0) return c;
        if (const auto c = a.step <=> b.step; c != 0) return c;
        return a.steps() <=> b.steps();
    }
    friend bool operator==(const OscRange& a, const OscRange& b) { return (a <=> b) == 0; }

private:
    // How many steps a range that is not empty takes: without end if a step is 0.
    double steps() const {
        const double n = std::abs((end - start) / step);
        return std::isnan(n) ? std::numeric_limits<double>::infinity() : std::floor(n + 1e-10);
    }
};

} // namespace oscadeval
