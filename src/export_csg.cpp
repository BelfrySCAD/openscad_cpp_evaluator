// The .csg writer: the generated tree back out as OpenSCAD source.
//
// Every other format writes `bodies`, which are meshes and outlines. This one
// writes the calls, so a cylinder is still a radius and a height, and FreeCAD
// can build a true cylinder from it and save STEP. The layout follows
// OpenSCAD's own .csg export call for call, because FreeCAD's importer is a
// parser for exactly that. The departures are for its sake too: a plain
// grouping is union(), which unlike group() is also a module here; a part that
// draws nothing is left out; and a polygon has one path.

#include "openscad_cpp_evaluator/export.hpp"

#include "builtins/builtins.hpp"
#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/mesh_check.hpp"

#include "openscad_cpp_parser/utf8_path.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <unordered_set>

namespace oscadeval {

namespace {

// The shortest text that reads back as the same number. Never "e+": FreeCAD's
// number pattern has no plus sign.
std::string num(double v) {
    if (v == 0.0) return "0";   // -0 too
    char buf[32];
    std::string s(buf, std::to_chars(buf, buf + sizeof buf, v).ptr);
    if (const size_t plus = s.find('+'); plus != std::string::npos) s.erase(plus, 1);
    return s;
}

template <typename Range>
std::string vec(const Range& items) {
    std::string out = "[";
    for (const auto& v : items) {
        if (out.size() > 1) out += ", ";
        out += num(static_cast<double>(v));
    }
    return out + "]";
}

const char* boolean(bool b) { return b ? "true" : "false"; }

double number(const CSGNode& n, const char* key) { return std::get<double>(n.params.at(key)); }
bool flag(const CSGNode& n, const char* key) { return std::get<bool>(n.params.at(key)); }
const ListItems& list(const CSGNode& n, const char* key) { return std::get<ListPtr>(n.params.at(key))->items; }
std::string text(const CSGNode& n, const char* key) { return std::get<SharedString>(n.params.at(key)); }

std::vector<double> numbers(const ListItems& items) {
    std::vector<double> out;
    for (const Value& v : items) out.push_back(std::get<double>(v));
    return out;
}

bool positive(double v) { return v > 0 && std::isfinite(v); }

std::string settings(double fn, double fa, double fs) {
    return "$fn = " + num(fn) + ", $fa = " + num(fa) + ", $fs = " + num(fs);
}

// The settings a primitive was drawn with (see writtenSettings()).
std::string settings(const CSGNode& n) {
    const std::vector<double> d = numbers(list(n, "$disc"));
    return settings(d[0], d[1], d[2]);
}

std::string extrudeSettings(const CSGNode& n) { return settings(number(n, "fn"), number(n, "fa"), number(n, "fs")); }

std::string matrix(const std::array<std::array<double, 4>, 3>& m) {
    return "multmatrix([" + vec(m[0]) + ", " + vec(m[1]) + ", " + vec(m[2]) + ", [0, 0, 0, 1]])";
}

// `faces` as OpenSCAD wants them: clockwise from outside, where the triangles
// here run counter-clockwise.
template <typename Verts, typename Tris>
std::string polyhedron(const Verts& verts, const Tris& tris, int convexity) {
    std::string out = "polyhedron(points = [";
    for (size_t i = 0; i + 2 < verts.size(); i += 3)
        out += (i ? ", [" : "[") + num(verts[i]) + ", " + num(verts[i + 1]) + ", " + num(verts[i + 2]) + "]";
    out += "], faces = [";
    for (size_t i = 0; i + 2 < tris.size(); i += 3)
        out += (i ? ", [" : "[") + std::to_string(tris[i]) + ", " + std::to_string(tris[i + 2]) + ", " +
               std::to_string(tris[i + 1]) + "]";
    return out + "], convexity = " + std::to_string(convexity) + ")";
}

// A polyhedron() node. One wound inside out was turned round when it was
// drawn, so it is written turned round.
std::string polyhedronNode(const CSGNode& n) {
    const std::vector<double> verts = numbers(list(n, "verts"));
    std::vector<uint64_t> tris;
    for (const Value& t : list(n, "tris")) tris.push_back(static_cast<uint64_t>(std::get<double>(t)));
    if (tris.empty()) return {};
    double volume = 0;
    const auto at = [&](uint64_t i) { return manifold::vec3(verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]); };
    for (size_t i = 0; i + 2 < tris.size(); i += 3)
        volume += manifold::la::dot(at(tris[i]), manifold::la::cross(at(tris[i + 1]), at(tris[i + 2])));
    if (volume < 0) {
        manifold::MeshGL64 mesh;
        mesh.numProp = 3;
        mesh.vertProperties = verts;
        mesh.triVerts = tris;
        if (checkMesh(mesh).manifold())
            for (size_t i = 0; i + 2 < tris.size(); i += 3) std::swap(tris[i + 1], tris[i + 2]);
    }
    return polyhedron(verts, tris, 1);
}

// A finished solid's surface. Vertices Manifold keeps apart only for their
// properties are one point here.
std::string finishedSolid(const manifold::Manifold& body) {
    const manifold::MeshGL64 mesh = body.GetMeshGL64();
    std::vector<uint64_t> to(mesh.NumVert());
    for (size_t i = 0; i < to.size(); ++i) to[i] = i;
    for (size_t i = 0; i < mesh.mergeFromVert.size(); ++i) to[mesh.mergeFromVert[i]] = mesh.mergeToVert[i];
    std::vector<double> verts;
    std::vector<uint64_t> index(to.size(), UINT64_MAX), tris;
    for (uint64_t t : mesh.triVerts) {
        uint64_t& i = index[to[t]];
        if (i == UINT64_MAX) {
            i = verts.size() / 3;
            for (size_t k = 0; k < 3; ++k) verts.push_back(mesh.vertProperties[to[t] * mesh.numProp + k]);
        }
        tris.push_back(i);
    }
    return polyhedron(verts, tris, 10);
}

std::string outline(const manifold::SimplePolygon& contour) {
    std::string points = "[";
    for (const manifold::vec2& p : contour) points += (points.size() > 1 ? ", [" : "[") + num(p.x) + ", " + num(p.y) + "]";
    return "polygon(points = " + points + "], paths = undef, convexity = 1)";
}

// The output so far, and what is still to come: a tree may be
// Evaluator::kMaxCsgTreeDepth deep, so the walk keeps its own stack.
struct Writer {
    // One thing still to write: a node, a call around `items` (`call();` when
    // there are none), or a block's closing brace.
    struct Task {
        const CSGNode* node = nullptr;
        std::string call = {};
        std::vector<Task> items = {};
        bool close = false;
        int depth = 0;
    };
    std::string out;
    std::vector<Task> todo;
    std::vector<std::string> finished;  // the kinds written as finished shapes
    std::unordered_set<const CSGNode*> blank;  // the nodes that draw nothing

    // Capped, or a deep chain of transforms would write mostly tabs.
    void indent(int depth) { out.append(static_cast<size_t>(std::min(depth, 64)), '\t'); }

    void block(const std::string& call, std::vector<Task> items, int depth) {
        const bool boolean = call == "union()" || call == "difference()" || call == "intersection()";
        if (boolean && items.size() == 1) {  // a wrapper that does nothing
            items[0].depth = depth;
            todo.push_back(std::move(items[0]));
            return;
        }
        indent(depth);
        out += call;
        if (items.empty()) {
            out += ";\n";
            return;
        }
        out += " {\n";
        todo.push_back({.close = true, .depth = depth});
        for (auto it = items.rbegin(); it != items.rend(); ++it) {
            it->depth = depth + 1;
            todo.push_back(std::move(*it));
        }
    }

    std::vector<Task> childrenOf(const CSGNode& n) const {
        std::vector<Task> items;
        for (const auto& c : n.children)
            if (!blank.count(c.get())) items.push_back({.node = c.get()});
        return items;
    }

    // A boolean's children, one item per statement, by the rules
    // generateCsg() reads the same params with. Empty when the boolean draws
    // nothing: an empty operand empties an intersection, and a difference it
    // is the first of; anywhere else it is no matter.
    std::vector<Task> operandsOf(const CSGNode& n) const {
        const auto set = [&n](const char* key, size_t i) {
            const auto it = n.params.find(key);
            if (it == n.params.end()) return false;
            const ListItems& items = std::get<ListPtr>(it->second)->items;
            return i < items.size() && std::get<bool>(items[i]);
        };
        std::vector<Task> items;
        size_t next = 0, statement = 0;
        for (double size : numbers(list(n, "group_sizes"))) {
            const size_t i = statement++, begin = next;
            next += static_cast<size_t>(size);
            if (size == 0 && !set("empty_is_a_group", i)) continue;
            if (set("background_stmt", i)) continue;
            Task t{.call = "union()"};
            for (size_t k = begin; k < next; ++k)
                if (!blank.count(n.children[k].get())) t.items.push_back({.node = n.children[k].get()});
            if (!t.items.empty()) {
                items.push_back(std::move(t));
            } else if (n.kind == "intersection" || n.kind == "intersection_for" ||
                       (n.kind == "difference" && items.empty())) {
                return {};
            }
        }
        return items;
    }

    // A 2D shape, one polygon() per path: FreeCAD reads the first path of a
    // polygon() and mislays the rest.
    static std::vector<Task> outlines(const manifold::CrossSection& section) {
        std::vector<Task> shapes;
        for (const manifold::CrossSection& part : section.Decompose()) {
            Task cut{.call = "difference()"};
            for (const manifold::SimplePolygon& contour : part.ToPolygons()) {
                double area = 0;
                for (size_t i = 0; i < contour.size(); ++i)
                    area += manifold::la::cross(contour[i], contour[(i + 1) % contour.size()]);
                // A hole runs clockwise; the outline goes first.
                cut.items.insert(area < 0 ? cut.items.end() : cut.items.begin(), Task{.call = outline(contour)});
            }
            if (cut.items.empty()) continue;
            shapes.push_back(cut.items.size() == 1 ? std::move(cut.items[0]) : std::move(cut));
        }
        return shapes;
    }

    // The finished bodies that stand in for a node.
    static std::vector<Task> finishedShapes(const CSGNode& n) {
        const auto own = n.params.find("color");
        std::vector<Task> shapes;
        for (const ColoredBody& b : n.bodies) {
            if (b.role == BodyRole::Background || b.role == BodyRole::HighlightGhost) continue;
            std::vector<Task> made;
            if (b.rawMesh) {
                made.push_back({.call = polyhedron(b.rawMesh->vertProperties, b.rawMesh->triVerts, 10)});
            } else if (b.section) {
                made = outlines(*b.section);
            } else if (b.body && !b.body->IsEmpty()) {
                made.push_back({.call = finishedSolid(*b.body)});
            }
            if (made.empty()) continue;
            // An enclosing color() is written already; this is one from inside.
            if (b.color && (own == n.params.end() || valueToColor(own->second) != b.color)) {
                shapes.push_back({.call = "color(" + vec(*b.color) + ")", .items = std::move(made)});
            } else {
                std::move(made.begin(), made.end(), std::back_inserter(shapes));
            }
        }
        return shapes;
    }

    // Whether a node draws nothing, given that its children are sorted already.
    bool drawsNothing(const CSGNode& n) const {
        const std::string& k = n.kind;
        if (!n.isBuiltin) return childrenOf(n).empty();
        if (k == "background") return true;   // scenery, never exported
        if (keepsBodiesForCsg(n))
            return std::none_of(n.bodies.begin(), n.bodies.end(), [](const ColoredBody& b) {
                return b.role != BodyRole::Background && b.role != BodyRole::HighlightGhost &&
                       (b.rawMesh || (b.section && !b.section->IsEmpty()) || (b.body && !b.body->IsEmpty()));
            });
        if (k == "polyhedron") return list(n, "tris").empty();
        if (k == "polygon") return list(n, "pts").empty();
        if (isLeaf(k)) return leaf(n).empty();
        if (k == "union" || k == "difference" || k == "intersection" || k == "intersection_for") return operandsOf(n).empty();
        if (isTransform(k) && flag(n, "remove")) return true;
        if (k == "offset" && !std::isfinite(number(n, "delta"))) return true;
        if (k == "linear_extrude" && !positive(number(n, "height"))) return true;
        if (k == "rotate_extrude" && number(n, "angle") == 0) return true;
        return childrenOf(n).empty();
    }

    static bool isLeaf(const std::string& k) {
        static const std::unordered_set<std::string> kLeaves = {"cube",   "sphere",  "cylinder",  "circle",
                                                                "square", "polygon", "polyhedron"};
        return kLeaves.count(k) > 0;
    }

    static manifold::SimplePolygon pointsOf(const CSGNode& polygon) {
        manifold::SimplePolygon points;
        for (const Value& v : list(polygon, "pts")) {
            const std::vector<double> p = numbers(std::get<ListPtr>(v)->items);
            points.push_back({p[0], p[1]});
        }
        return points;
    }

    // The call for a shape with no children; empty when it draws nothing.
    static std::string leaf(const CSGNode& n) {
        const std::string& k = n.kind;
        if (k == "cube") {
            const std::vector<double> size = numbers(list(n, "size"));
            if (!std::all_of(size.begin(), size.end(), positive)) return {};
            return "cube(size = " + vec(size) + ", center = " + boolean(flag(n, "center")) + ")";
        }
        if (k == "sphere") {
            if (!positive(number(n, "r"))) return {};
            const std::string style = text(n, "style");
            return "sphere(" + settings(n) + ", r = " + num(number(n, "r")) +
                   (style == "orig" ? "" : ", style = \"" + style + "\"") + ")";
        }
        if (k == "cylinder") {
            const double h = number(n, "h"), r1 = number(n, "r1"), r2 = number(n, "r2");
            if (!positive(h) || !(r1 >= 0) || !(r2 >= 0) || !positive(r1 + r2)) return {};
            return "cylinder(" + settings(n) + ", h = " + num(h) + ", r1 = " + num(r1) + ", r2 = " + num(r2) +
                   ", center = " + boolean(flag(n, "center")) + ")";
        }
        if (k == "circle") {
            if (!positive(number(n, "r"))) return {};
            return "circle(" + settings(n) + ", r = " + num(number(n, "r")) + ")";
        }
        if (k == "square") {
            const std::array<double, 2> size{number(n, "size_x"), number(n, "size_y")};
            if (!positive(size[0]) || !positive(size[1])) return {};
            return "square(size = " + vec(size) + ", center = " + boolean(flag(n, "center")) + ")";
        }
        if (k == "polygon") return outline(pointsOf(n));
        return polyhedronNode(n);
    }

    static bool isTransform(const std::string& k) {
        return k == "translate" || k == "rotate" || k == "scale" || k == "mirror" || k == "multmatrix";
    }

    void node(const CSGNode& n, int depth) {
        const std::string& k = n.kind;
        if (!n.isBuiltin) return block("union()", childrenOf(n), depth);
        if (keepsBodiesForCsg(n)) {
            const std::string name = k == "offset" ? "offset() in 3D" : k + "()";
            if (std::find(finished.begin(), finished.end(), name) == finished.end()) finished.push_back(name);
            return block("union()", finishedShapes(n), depth);
        }
        if (k == "polygon" && std::holds_alternative<ListPtr>(n.params.at("paths"))) return pathPolygon(n, depth);
        if (isLeaf(k)) return block(leaf(n), {}, depth);
        if (k == "union" || k == "difference") return block(k + "()", operandsOf(n), depth);
        if (k == "intersection" || k == "intersection_for") return intersection(operandsOf(n), depth);
        if (k == "hull") return block("hull()", childrenOf(n), depth);
        if (k == "minkowski") return block("minkowski(convexity = 0)", childrenOf(n), depth);
        if (isTransform(k)) {
            const std::vector<double> m = numbers(list(n, "m"));
            static const std::vector<double> kIdentity{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            if (m == kIdentity) return block("union()", childrenOf(n), depth);
            return block(matrix({{{m[0], m[1], m[2], m[3]}, {m[4], m[5], m[6], m[7]}, {m[8], m[9], m[10], m[11]}}}),
                         childrenOf(n), depth);
        }
        if (k == "resize") {
            double size[3];
            bool autoAxes[3];
            resizeArgs(valueToCallArgs(n.params.at("args")), size, autoAxes);
            return block("resize(newsize = " + vec(size) + ", auto = " + vec(autoAxes) + ", convexity = 0)",
                         childrenOf(n), depth);
        }
        if (k == "color") {
            const auto rgba = valueToColor(n.params.at("rgba"));
            return block(rgba ? "color(" + vec(*rgba) + ")" : "union()", childrenOf(n), depth);
        }
        if (k == "projection")
            return block(std::string("projection(cut = ") + boolean(flag(n, "cut")) + ", convexity = 0)", childrenOf(n), depth);
        if (k == "offset") {
            const double d = number(n, "delta");
            const std::string join = text(n, "join");
            return block("offset(" + (join == "round" ? "r = " + num(d)
                                                      : "delta = " + num(d) + ", chamfer = " + boolean(join == "square")) +
                             ", " + settings(n) + ")",
                         childrenOf(n), depth);
        }
        if (k == "linear_extrude") return linearExtrude(n, depth);
        if (k == "rotate_extrude") return rotateExtrude(n, depth);
        // render(), export_as(), profile_time(), the modifiers: only their
        // children are geometry.
        block("union()", childrenOf(n), depth);
    }

    // Two operands at a time, and a balanced tree of those for more: FreeCAD
    // (26.3) stops at an intersection() of three.
    void intersection(std::vector<Task> items, int depth) {
        while (items.size() > 2) {
            std::vector<Task> pairs;
            for (size_t i = 0; i + 1 < items.size(); i += 2) {
                Task pair{.call = "intersection()"};
                pair.items.push_back(std::move(items[i]));
                pair.items.push_back(std::move(items[i + 1]));
                pairs.push_back(std::move(pair));
            }
            if (items.size() % 2) pairs.push_back(std::move(items.back()));
            items = std::move(pairs);
        }
        block("intersection()", std::move(items), depth);
    }

    void linearExtrude(const CSGNode& n, int depth) {
        std::string call = "linear_extrude(height = " + num(number(n, "height"));
        if (flag(n, "center")) call += ", center = true";
        if (const double twist = number(n, "twist"); twist != 0) call += ", twist = " + num(twist);
        if (const double* s = std::get_if<double>(&n.params.at("slices"))) call += ", slices = " + num(*s);
        if (const double* s = std::get_if<double>(&n.params.at("segments"))) call += ", segments = " + num(*s);
        const std::array<double, 2> scale{number(n, "scale_x"), number(n, "scale_y")};
        if (scale[0] != 1 || scale[1] != 1) call += ", scale = " + vec(scale);
        call += ", " + extrudeSettings(n) + ")";
        // `v` as a shear over the straight extrusion, which is what it is:
        // FreeCAD and older OpenSCADs would ignore the argument.
        const double sx = number(n, "shear_x"), sy = number(n, "shear_y");
        if (sx == 0 && sy == 0) return block(call, childrenOf(n), depth);
        block(matrix({{{1, 0, sx, 0}, {0, 1, sy, 0}, {0, 0, 1, 0}}}), {{.call = call, .items = childrenOf(n)}}, depth);
    }

    void rotateExtrude(const CSGNode& n, int depth) {
        const double angle = number(n, "angle"), start = number(n, "start");
        const auto call = [&](double from) {
            return "rotate_extrude(angle = " + num(angle) + ", start = " + num(from) + ", convexity = 2, " +
                   extrudeSettings(n) + ")";
        };
        // `start` turns a part sweep, and programs that do not know it would
        // leave the sweep where it was. A full turn is the same shape anyway.
        if (angle >= 360 || start == 0) return block(call(start), childrenOf(n), depth);
        const double c = cosDeg(start), s = sinDeg(start);
        block(matrix({{{c, -s, 0, 0}, {s, c, 0, 0}, {0, 0, 1, 0}}}), {{.call = call(0), .items = childrenOf(n)}}, depth);
    }

    // One path is that outline. Several fill by the even-odd rule, as
    // generate2d() reads them.
    void pathPolygon(const CSGNode& n, int depth) {
        const manifold::SimplePolygon points = pointsOf(n);
        manifold::Polygons contours;
        for (const Value& path : std::get<ListPtr>(n.params.at("paths"))->items) {
            contours.emplace_back();
            for (double i : numbers(std::get<ListPtr>(path)->items)) contours.back().push_back(points[static_cast<size_t>(i)]);
        }
        if (contours.size() == 1) return block(outline(contours[0]), {}, depth);
        block("union()", outlines(manifold::CrossSection(contours, manifold::CrossSection::FillRule::EvenOdd)), depth);
    }

    void run(const std::vector<std::unique_ptr<CSGNode>>& tree) {
        // Every node before its children; backwards, so, each after them.
        std::vector<const CSGNode*> order;
        for (const auto& n : tree) order.push_back(n.get());
        for (size_t i = 0; i < order.size(); ++i)
            for (const auto& c : order[i]->children) order.push_back(c.get());
        for (auto it = order.rbegin(); it != order.rend(); ++it)
            if (drawsNothing(**it)) blank.insert(*it);

        for (auto it = tree.rbegin(); it != tree.rend(); ++it)
            if (!blank.count(it->get())) todo.push_back({.node = it->get()});
        while (!todo.empty()) {
            Task t = std::move(todo.back());
            todo.pop_back();
            if (t.close) {
                indent(t.depth);
                out += "}\n";
            } else if (t.node) {
                node(*t.node, t.depth);
            } else {
                block(t.call, std::move(t.items), t.depth);
            }
        }
    }
};

} // namespace

bool keepsBodiesForCsg(const CSGNode& n) {
    static const std::unordered_set<std::string> kKinds = {
        "alpha_wrap", "minkowski_difference", "simplify", "mesh_repair", "levelset",  // ours
        "roof",       "fill",                                                         // experimental in OpenSCAD
        "text",       "import",               "surface"};                             // need a font or a file
    if (!n.isBuiltin) return false;
    if (kKinds.count(n.kind)) return true;
    if (n.kind == "offset")  // a solid's: ours
        return std::any_of(n.bodies.begin(), n.bodies.end(), [](const ColoredBody& b) { return b.body.has_value(); });
    if (n.kind == "rotate_extrude" || n.kind == "linear_extrude") {
        // $fe is ours, and what it comes to depends on the outline.
        const bool curved = n.kind == "rotate_extrude" || number(n, "twist") != 0 || number(n, "scale_x") != number(n, "scale_y");
        return curved && number(n, "fe") > 0 && number(n, "fn") == 0;
    }
    return false;
}

void trimCsgTree(std::vector<std::unique_ptr<CSGNode>>& tree) {
    std::vector<CSGNode*> stack;
    for (const auto& n : tree) stack.push_back(n.get());
    while (!stack.empty()) {
        CSGNode& n = *stack.back();
        stack.pop_back();
        n.cachedKey.reset();
        if (keepsBodiesForCsg(n)) {
            // Its bodies say it all, but for the switches read above and its colour.
            std::erase_if(n.params, [](const auto& p) {
                return p.first != "color" && !std::holds_alternative<double>(p.second);
            });
            n.children = std::vector<std::unique_ptr<CSGNode>>();
            continue;
        }
        n.bodies = std::vector<ColoredBody>();
        // ponytail: a polyhedron's points stay a list of Values, most of what a
        // big mesh model keeps (235 MB for 88 MB of .csg); pack them if it matters.
        if (n.kind != "resize") n.params.erase("args");
        for (const auto& c : n.children) stack.push_back(c.get());
    }
}

std::vector<std::string> writeCsg(const std::string& path, const std::vector<std::unique_ptr<CSGNode>>& tree) {
    Writer w;
    w.run(tree);
    std::ofstream out(oscad::pathFromUtf8(path), std::ios::binary);
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out.write(w.out.data(), static_cast<std::streamsize>(w.out.size()));
    if (w.finished.empty()) return {};
    std::string kinds;
    for (const std::string& k : w.finished) kinds += (kinds.empty() ? "" : ", ") + k;
    return {"written as finished shapes, not editable steps: " + kinds + "."};
}

} // namespace oscadeval
