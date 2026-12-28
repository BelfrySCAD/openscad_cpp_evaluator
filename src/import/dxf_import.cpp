#include "openscad_cpp_evaluator/dxf_svg_import.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"
#include "import_limits.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>

// DXF import, written from the DXF reference (group codes; the ENTITIES and
// BLOCKS sections; LINE, CIRCLE, ARC, ELLIPSE, LWPOLYLINE, POLYLINE/VERTEX,
// INSERT) and from black-box runs of OpenSCAD 2026.02.01, whose behaviour it
// reproduces:
//
// - Every entity becomes straight segments. An arc gets the circle's
//   fragment count scaled to its sweep; an ellipse counts by its major radius.
// - Every point is snapped to a 1/1024 grid, reusing an already-seen point
//   in a neighbouring cell, so near-coincident endpoints join.
// - Segments are chained end to end into paths (joinSegments has the rules),
//   and EVERY path is a polygon: an open chain is closed by a straight edge.
//   The polygons are filled even-odd (the caller's CrossSection does that).
//   A segment of no length counts as one: it decides what is a loose end.
// - origin= and scale= map file coordinates to (v - origin) * scale before
//   snapping, so arc fragment counts see the scaled radius.
// - A block's contents are built (and snapped) in the block's own frame and
//   only then moved by each INSERT (scale 41/42, then rotation 50, then the
//   insertion point); the block's base point is not used. layer= filters the
//   INSERT, not what the block holds.
// - An entity missing coordinates it needs is not drawn: OpenSCAD warns "Not
//   enough input values for <the NEXT entity's type>" and keeps collecting
//   into the same entity, so the next one's values complete it.
// - A malformed number warns and is skipped. LWPOLYLINE bulges are ignored.
//
// Deliberately not copied: OpenSCAD shifts an ELLIPSE's major-axis vector
// (11/21, which is relative to the centre) by origin=, and applies scale= to
// its minor axis twice, so a scaled or shifted ellipse comes out distorted.
// Here an ellipse moves and scales like everything else. Kept from before, as
// an extension: POLYLINE/VERTEX/SEQEND, which OpenSCAD reports as
// unsupported and draws nothing for.

namespace oscadeval {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGrid = 1024.0;  // OpenSCAD snaps DXF points to 1/1024

using Pt = std::array<double, 2>;

std::string trim(const std::string& s) {
    const size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    const size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// One entity's group values as read. xs/ys collect groups 10/11 and 20/21
// in file order, which is all any supported entity needs.
struct Entity {
    std::string type;
    std::string layer;
    std::string name;  // group 2: INSERT's block, BLOCK's own name, SECTION's
    std::vector<double> xs, ys;
    std::optional<double> g40, g41, g42, g50, g51;
    int flags = 0;  // group 70
};

// Snaps a point to the grid, reusing a point already seen in its cell or a
// neighbouring one.
class Grid {
public:
    Pt align(const Pt& p) {
        const long long kx = std::llround(p[0] * kGrid), ky = std::llround(p[1] * kGrid);
        if (auto it = cells_.find({kx, ky}); it != cells_.end()) return it->second;
        for (long long dx = -1; dx <= 1; ++dx)
            for (long long dy = -1; dy <= 1; ++dy)
                if (auto it = cells_.find({kx + dx, ky + dy}); it != cells_.end()) return it->second;
        const Pt snapped{kx / kGrid, ky / kGrid};
        cells_[{kx, ky}] = snapped;
        return snapped;
    }

private:
    std::map<std::pair<long long, long long>, Pt> cells_;
};

using Segments = std::vector<std::pair<Pt, Pt>>;

// Where an entity's coordinates land: (v - origin) * scale at top level,
// unchanged inside a block.
struct Frame {
    double ox = 0, oy = 0, s = 1;
    Pt pt(double x, double y) const { return {(x - ox) * s, (y - oy) * s}; }
};

class Builder {
public:
    Builder(const Discretizer& disc, const std::map<std::string, std::vector<Entity>>& blocks, const std::string& path)
        : disc_(disc), blocks_(blocks), path_(path) {}

    void entity(const Entity& e, const Frame& f, Segments& out, int depth = 0) {
        const auto add = [&](Pt a, Pt b) {
            if (!std::isfinite(a[0]) || !std::isfinite(a[1]) || !std::isfinite(b[0]) || !std::isfinite(b[1])) return;
            a = grid_.align(a);
            b = grid_.align(b);
            // Every segment, nested INSERTs' copies included, counts: each
            // level of blocks can multiply the drawing again.
            if (++emitted_ > kMaxImportElements) throwImportTooLarge("DXF file '" + path_ + "'");
            out.push_back({a, b});
        };
        // c + u*cos(t) + v*sin(t) for t from t0 over `sweep` radians, in as
        // many segments as a circle of radius r gets for that sweep.
        const auto curve = [&](Pt c, Pt u, Pt v, double r, double t0, double sweep) {
            if (!std::isfinite(t0) || !std::isfinite(sweep)) return;
            const int n = disc_.circular(r, sweep * 180.0 / kPi).value_or(3);
            if (static_cast<size_t>(n) > kMaxImportElements - emitted_) throwImportTooLarge("DXF file '" + path_ + "'");
            const auto at = [&](int i) {
                const double t = t0 + sweep * i / n;
                return Pt{c[0] + u[0] * std::cos(t) + v[0] * std::sin(t), c[1] + u[1] * std::cos(t) + v[1] * std::sin(t)};
            };
            for (int i = 0; i < n; ++i) add(at(i), at(i + 1));
        };

        if (e.type == "LINE") {
            add(f.pt(e.xs[0], e.ys[0]), f.pt(e.xs[1], e.ys[1]));
        } else if (e.type == "CIRCLE" || e.type == "ARC") {
            const double r = e.g40.value_or(0) * f.s;
            double a0 = 0, sweep = 2 * kPi;
            if (e.type == "ARC") {
                a0 = e.g50.value_or(0);
                double a1 = e.g51.value_or(0);
                // As `while (a1 < a0) a1 += 360`, which never ends for a huge
                // or infinite gap: the result is within one turn of a0.
                double d = a1 - a0;
                if (d < 0) {
                    d = std::fmod(d, 360.0);
                    if (d < 0) d += 360;
                }
                sweep = d * kPi / 180;
                a0 *= kPi / 180;
            }
            curve(f.pt(e.xs[0], e.ys[0]), {r, 0}, {0, r}, r, a0, sweep);
        } else if (e.type == "ELLIPSE") {
            const Pt major{e.xs[1] * f.s, e.ys[1] * f.s};
            const double ratio = e.g40.value_or(0);
            const double t0 = e.g41.value_or(0);
            double t1 = e.g42.value_or(0);  // unset 41/42 is an empty arc, as in OpenSCAD
            double d = t1 - t0;  // as `while (t1 < t0) t1 += 2 * kPi`
            if (d < 0) {
                d = std::fmod(d, 2 * kPi);
                if (d < 0) d += 2 * kPi;
            }
            curve(f.pt(e.xs[0], e.ys[0]), major, {-major[1] * ratio, major[0] * ratio}, std::hypot(major[0], major[1]),
                  t0, d);
        } else if (e.type == "LWPOLYLINE") {
            const size_t n = e.xs.size();
            for (size_t i = 0; i + 1 < n; ++i) add(f.pt(e.xs[i], e.ys[i]), f.pt(e.xs[i + 1], e.ys[i + 1]));
            if ((e.flags & 1) && n > 1) add(f.pt(e.xs[n - 1], e.ys[n - 1]), f.pt(e.xs[0], e.ys[0]));
        } else if (e.type == "INSERT") {
            // ponytail: a depth cap stands in for cycle detection; a block
            // that inserts itself just stops expanding.
            const auto it = blocks_.find(e.name);
            if (it == blocks_.end() || depth > 32) return;
            // Each expansion counts too: blocks inserting each other twice
            // make 2^32 calls within the depth cap even if nothing is drawn.
            if (++emitted_ > kMaxImportElements) throwImportTooLarge("DXF file '" + path_ + "'");
            Segments inner;
            for (const Entity& be : it->second) entity(be, Frame{}, inner, depth + 1);
            const double sx = e.g41.value_or(1), sy = e.g42.value_or(1);
            const double rot = e.g50.value_or(0) * kPi / 180, c = std::cos(rot), s = std::sin(rot);
            const auto place = [&](const Pt& p) {
                const double x = p[0] * sx, y = p[1] * sy;
                return f.pt(e.xs[0] + c * x - s * y, e.ys[0] + s * x + c * y);
            };
            for (const auto& [a, b] : inner) add(place(a), place(b));
        }
    }

private:
    const Discretizer& disc_;
    const std::map<std::string, std::vector<Entity>>& blocks_;
    const std::string& path_;
    size_t emitted_ = 0;
    Grid grid_;
};

// Whether an entity has the coordinates it needs to be drawn.
bool complete(const Entity& e) {
    if (e.type == "LINE" || e.type == "ELLIPSE") return e.xs.size() >= 2 && e.ys.size() >= 2;
    if (e.type == "CIRCLE" || e.type == "ARC" || e.type == "INSERT" || e.type == "VERTEX")
        return !e.xs.empty() && !e.ys.empty();
    if (e.type == "LWPOLYLINE") return e.xs.size() == e.ys.size();
    return true;
}

// The whole (trimmed) value must be a number, as strtod reads one.
bool parseNumber(const std::string& s, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    out = std::strtod(s.c_str(), &end);
    return *end == '\0';
}

// Whether an open path turns left at its leftmost point (the first, if
// several are equally far left): the point before it is then seen steeper
// than the point after it, straight up being steepest. The path is taken as
// closed, its last point standing for its first.
bool turnsLeft(const Contour2d& path) {
    const size_t n = path.size();
    size_t i = 0;
    for (size_t k = 1; k < n; ++k)
        if (path[k][0] < path[i][0]) i = k;
    const Pt& at = path[i];
    const auto slope = [&](const Pt& p) -> double {
        if (p[0] == at[0]) return p[1] >= at[1] ? INFINITY : -INFINITY;
        return (p[1] - at[1]) / (p[0] - at[0]);
    };
    return slope(path[i == 0 ? n - 2 : i - 1]) > slope(path[i == n - 1 ? 1 : i + 1]);
}

// Chains segments end to end. The rules were read off OpenSCAD 2026.11-RC1's
// output for small networks of LINEs, and agree with it on every one of
// 17,000 random networks (4 to 14 points, 4 to 30 segments):
//
// - A path takes the first unused segment in file order from its end point,
//   until none is left there, passing its own start and other points again.
// - A point only one unused segment ends at is a loose end. While there are
//   any, the first segment in the file with one starts a path there; taking
//   a path can leave new loose ends.
// - Then the first unused segment starts a path at its first point. Such a
//   path should end where it began; one that does not loses its last point
//   when it turns left (above), its first when it does not -- and always its
//   first when the file has a path from a loose end.
//
// Not reproduced: in RC1 a line inside a BLOCK's definition whose raw
// coordinates meet an open chain's end keeps that end from being loose.
std::vector<Contour2d> joinSegments(const Segments& segs) {
    // Each point's segments in file order (twice for one of no length), how
    // many of them are unused, and where to look for the first of those.
    struct Point {
        std::vector<size_t> segs;
        size_t unused = 0, next = 0;
    };
    std::map<Pt, Point> points;
    std::vector<std::array<Point*, 2>> ends;
    for (size_t i = 0; i < segs.size(); ++i) {
        ends.push_back({&points[segs[i].first], &points[segs[i].second]});
        for (Point* p : ends[i]) {
            p->segs.push_back(i);
            ++p->unused;
        }
    }
    std::vector<bool> used(segs.size(), false);
    const auto firstUnused = [&](Point& p) {
        while (p.next < p.segs.size() && used[p.segs[p.next]]) ++p.next;
        return p.next < p.segs.size() ? p.segs[p.next] : segs.size();
    };
    std::set<size_t> loose;  // segments that have, or had, a loose end
    const auto use = [&](size_t i) {
        used[i] = true;
        for (Point* p : ends[i]) --p->unused;
        for (Point* p : ends[i])
            if (p->unused == 1) loose.insert(firstUnused(*p));
    };
    for (auto& [at, p] : points)
        if (p.unused == 1) loose.insert(p.segs[0]);

    std::vector<Contour2d> paths;
    // The path from end `e` of segment `i`.
    const auto walk = [&](size_t i, int e) {
        const auto at = [&](size_t seg, int end) { return end ? segs[seg].second : segs[seg].first; };
        Contour2d path{at(i, e)};
        while (i < segs.size()) {
            use(i);
            path.push_back(at(i, 1 - e));
            Point& p = *ends[i][1 - e];
            i = firstUnused(p);
            if (i < segs.size()) e = ends[i][0] == &p ? 0 : 1;
        }
        return path;
    };
    // A path of fewer than three points encloses nothing.
    const auto keep = [&](Contour2d path) {
        if (path.size() > 2) paths.push_back(std::move(path));
    };
    bool anyLoose = false;
    while (!loose.empty()) {
        const size_t i = *loose.begin();
        loose.erase(loose.begin());
        if (used[i]) continue;
        anyLoose = true;
        keep(walk(i, ends[i][0]->unused == 1 ? 0 : 1));
    }
    for (size_t i = 0; i < segs.size(); ++i) {
        if (used[i]) continue;
        Contour2d path = walk(i, 0);
        if (path.back() == path.front() || (!anyLoose && turnsLeft(path))) path.pop_back();
        else path.erase(path.begin());
        keep(std::move(path));
    }
    return paths;
}

} // namespace

DxfImport loadDxf(const std::string& path, const DxfOptions& opts) {
    std::ifstream in(oscad::pathFromUtf8(path));
    if (!in) throw std::runtime_error("could not open '" + path + "'");

    static const std::set<std::string> kSupported = {"LINE",   "CIRCLE",    "ARC",      "ELLIPSE", "LWPOLYLINE",
                                                     "INSERT", "DIMENSION", "POLYLINE", "VERTEX",  "SEQEND"};
    static const std::set<std::string> kStructure = {"SECTION", "ENDSEC", "BLOCK", "ENDBLK"};

    DxfImport result;
    std::vector<Entity> top;
    std::map<std::string, std::vector<Entity>> blocks;
    // Iterated in hash order, which is the order OpenSCAD reports them in
    // (with the same standard library).
    std::unordered_map<std::string, int> unsupported;
    std::string section;
    std::optional<std::string> block;
    std::optional<Entity> polyline;  // POLYLINE..SEQEND, gathered as one LWPOLYLINE

    // Files a finished entity where it belongs. False, filing nothing, when
    // it is short of the coordinates it needs.
    const auto finish = [&](const Entity& e) {
        if (!complete(e)) return false;
        if (e.type == "SECTION") section = e.name;
        if (e.type == "BLOCK") block = e.name;
        if (kStructure.count(e.type)) return true;
        std::vector<Entity>* dest = nullptr;
        if (section == "ENTITIES") dest = &top;
        else if (section == "BLOCKS" && block) dest = &blocks[*block];
        if (!dest) return true;
        if (e.type == "POLYLINE") {
            polyline = Entity{"LWPOLYLINE", e.layer, "", {}, {}, {}, {}, {}, {}, {}, e.flags};
        } else if (e.type == "VERTEX") {
            if (polyline) {
                polyline->xs.push_back(e.xs[0]);
                polyline->ys.push_back(e.ys[0]);
            }
        } else if (e.type == "SEQEND") {
            if (polyline) dest->push_back(*polyline);
            polyline.reset();
        } else {
            dest->push_back(e);
        }
        return true;
    };

    Entity cur;
    std::string codeLine, valueLine;
    while (std::getline(in, codeLine) && std::getline(in, valueLine)) {
        const std::string codeStr = trim(codeLine), value = trim(valueLine);
        if (codeStr.empty()) continue;
        char* end = nullptr;
        const long code = std::strtol(codeStr.c_str(), &end, 10);
        if (*end != '\0') {
            // OpenSCAD's DxfData warns, then stops reading here, losing the
            // entity it was in: it keeps one only at the next group code 0.
            result.warnings.push_back("Illegal ID '" + codeStr + "' in `" + path + "'");
            cur = Entity{};
            break;
        }

        if (code == 0) {
            if (!finish(cur)) {
                result.warnings.push_back("Not enough input values for " + value + ". in '" + path + "'");
                continue;
            }
            if (value == "ENDSEC") section.clear();
            if (value == "ENDBLK") block.reset();
            if ((section == "ENTITIES" || (section == "BLOCKS" && block)) && !kSupported.count(value) &&
                !kStructure.count(value))
                ++unsupported[value];
            cur = Entity{};
            cur.type = value;
            continue;
        }

        const bool numeric = (code >= 10 && code <= 16) || (code >= 20 && code <= 26) || (code >= 40 && code <= 42) ||
                             code == 50 || code == 51 || code == 70;
        double v = 0;
        if (numeric && !parseNumber(value, v)) {
            result.warnings.push_back("Illegal value '" + value + "'in `" + path + "'");
            continue;
        }
        switch (code) {
            case 2: cur.name = value; break;
            case 8: cur.layer = value; break;
            case 10:
            case 11: cur.xs.push_back(v); break;
            case 20:
            case 21: cur.ys.push_back(v); break;
            case 40: cur.g40 = v; break;
            case 41: cur.g41 = v; break;
            case 42: cur.g42 = v; break;
            case 50: cur.g50 = v; break;
            case 51: cur.g51 = v; break;
            case 70: cur.flags = static_cast<int>(v); break;
            default: break;
        }
    }
    finish(cur);

    Builder builder(opts.disc, blocks, path);
    Segments segs;
    const Frame frame{opts.xorigin, opts.yorigin, opts.scale};
    for (const Entity& e : top)
        if (!opts.layer || e.layer == *opts.layer) builder.entity(e, frame, segs);
    result.contours = joinSegments(segs);

    if (!unsupported.empty()) {
        // Named relative to the working directory, as OpenSCAD names it here.
        std::error_code ec;
        const std::string shown = oscad::utf8GenericFromPath(
            std::filesystem::absolute(oscad::pathFromUtf8(path), ec)
                .lexically_proximate(std::filesystem::current_path(ec)));
        for (const auto& [type, count] : unsupported)
            result.warnings.push_back("Unsupported DXF Entity '" + type + "' (" + std::to_string(count) + ") in \"" +
                                      shown + "\".");
    }
    return result;
}

} // namespace oscadeval
