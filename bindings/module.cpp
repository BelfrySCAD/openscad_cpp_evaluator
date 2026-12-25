// nanobind Python extension for openscad_cpp_evaluator.
//
// Runs the canonical parse -> resolveUseScopes -> Evaluator::evaluate ->
// toRenderableBodies pipeline (mirroring tools/cli/cli_lib.cpp) and returns
// each body's mesh as raw numpy arrays plus the echo/warning output (handed to echo_fn during the run when one is given).
// The mesh boundary is arrays-only by design: the app's pip `manifold3d`
// module and this binding's own statically-linked Manifold are distinct C++
// types that must never exchange objects.
//
// GIL: released around the pure-C++ parse+evaluate; the echo/log callbacks
// invoked during that window only push_back into a std::vector (no Python),
// so they need no reacquire. numpy/dict building happens after, GIL held.

#include <chrono>
#include <stdexcept>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/vector.h>
#include <nanobind/stl/string.h>

#include "shared_string_caster.hpp"
#include "openscad_cpp_evaluator/colored_body.hpp"
#include "openscad_cpp_evaluator/csg_node.hpp"
#include "openscad_cpp_evaluator/eval_context.hpp"
#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/freetype_font_provider.hpp"
#include "openscad_cpp_evaluator/mesh_check.hpp"
#include "openscad_cpp_evaluator/offset3d.hpp"
#include "openscad_cpp_evaluator/manifold_cache.hpp"
#include "openscad_cpp_evaluator/coverage.hpp"
#include "openscad_cpp_evaluator/profile.hpp"
#include "openscad_cpp_evaluator/value.hpp"

#include "openscad_cpp_parser/api.hpp"

#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace nb = nanobind;

// Defined in ast_to_py.cpp -- snapshots the parser's AST into plain Python
// dicts. Declared here rather than in a header since these two entry points
// are the whole interface and only this file calls them.
namespace oscadbind {
nb::list parseAstFromFile(const std::string& path, bool includeComments);
nb::list parseAstFromString(const std::string& code, bool includeComments);
std::string formatSourceString(const std::string& code, int indentWidth, bool includeComments);
} // namespace oscadbind

namespace {

// Moves a std::vector's storage into a NumPy array that owns it via a
// capsule, so the data survives after this function returns without a copy.
template <typename T>
nb::object vecToNumpy(std::vector<T>&& src, std::vector<size_t> shape) {
    auto* heap = new std::vector<T>(std::move(src));
    nb::capsule owner(heap, [](void* p) noexcept { delete static_cast<std::vector<T>*>(p); });
    return nb::cast(nb::ndarray<nb::numpy, T>(heap->data(), shape.size(), shape.data(), owner));
}

// Python scalar/sequence -> oscadeval::Value, for viewport_params seeding
// ($t/$fn/$vpr/... -- numbers, bools, and numeric vectors). bool must be
// checked before int (Python bool is an int subclass). Anything else -> undef.
oscadeval::Value pyToValue(nb::handle v) {
    if (nb::isinstance<nb::bool_>(v)) return oscadeval::Value{nb::cast<bool>(v)};
    if (nb::isinstance<nb::int_>(v) || nb::isinstance<nb::float_>(v)) return oscadeval::Value{nb::cast<double>(v)};
    if (nb::isinstance<nb::str>(v)) return oscadeval::Value{nb::cast<std::string>(v)};
    if (nb::isinstance<nb::list>(v) || nb::isinstance<nb::tuple>(v)) {
        std::vector<oscadeval::Value> items;
        for (nb::handle item : nb::borrow<nb::sequence>(v)) items.push_back(pyToValue(item));
        return oscadeval::Value{oscadeval::ListPtr(
            oscadeval::makeList(std::move(items)))};
    }
    return oscadeval::Value{}; // monostate = undef
}

std::unordered_map<std::string, oscadeval::Value> toViewportParams(nb::dict d) {
    std::unordered_map<std::string, oscadeval::Value> out;
    for (auto [k, v] : d) out.emplace(nb::cast<std::string>(k), pyToValue(v));
    return out;
}

// A facade class handle (openscad_cpp_evaluator.<name>), imported lazily at
// first use and leaked deliberately -- never destroyed, so no nb::object
// destructor runs after Python finalization (the app exits via os._exit,
// which skips finalizers; a normal-shutdown consumer would otherwise crash).
nb::object facadeAttr(const char* name) {
    static nb::object* mod = new nb::object(nb::module_::import_("openscad_cpp_evaluator"));
    return mod->attr(name);
}

nb::object valueToPy(const oscadeval::Value& v); // recursive

nb::object valueToPy(const oscadeval::Value& v) {
    if (std::holds_alternative<std::monostate>(v)) return nb::none();
    if (const bool* b = std::get_if<bool>(&v)) return nb::cast(*b);
    if (const double* d = std::get_if<double>(&v)) return nb::cast(*d);
    if (const oscadeval::SharedString* s = std::get_if<oscadeval::SharedString>(&v)) return nb::cast(*s);
    if (const oscadeval::ListPtr* lp = std::get_if<oscadeval::ListPtr>(&v)) {
        nb::list out;
        const oscadeval::ValueDepthGuard level;
        if (*lp)
            for (const oscadeval::Value& item : (*lp)->items) out.append(valueToPy(item));
        return out;
    }
    if (const oscadeval::ObjectPtr* op = std::get_if<oscadeval::ObjectPtr>(&v)) {
        nb::dict data;
        const oscadeval::ValueDepthGuard level;
        if (*op)
            for (const auto& [k, val] : (*op)->items) data[nb::str(k.c_str())] = valueToPy(val);
        return facadeAttr("OscObject")(data);
    }
    // OscRange / FunctionLiteral: no direct Python analog -- wrap the
    // OpenSCAD text so the debugger displays it cleanly (unquoted).
    return facadeAttr("_ScadValue")(oscadeval::fmtValue(v));
}

nb::object posToPy(const oscad::Position* p) {
    if (!p) return nb::none();
    return facadeAttr("_Position")(p->line, p->column, p->origin, p->start_offset, p->end_offset);
}

// Mirrors the reference's ColoredBody.role string values exactly (minus
// "highlight_ghost" -- see BodyRole's own ponytail comment in
// colored_body.hpp for why that 5th, renderer-overlay-only state isn't
// modeled here yet).
const char* roleToString(oscadeval::BodyRole role) {
    switch (role) {
        case oscadeval::BodyRole::Highlight:  return "highlight";
        case oscadeval::BodyRole::Background: return "background";
        case oscadeval::BodyRole::ShowOnly:   return "show_only";
        case oscadeval::BodyRole::HighlightGhost: return "highlight_ghost";
        case oscadeval::BodyRole::Normal:
        default:                              return "normal";
    }
}

// One evaluated body's mesh + attributes, shaped to match what the renderer
// already reads off a manifold3d mesh (vert_properties (nVert, numProp),
// tri_verts (nTri, 3), run_original_id (nRun,), run_index (nRun+1,) -- the
// same flat 3*triangle units manifold3d's own run_index uses).
nb::dict bodyToDict(oscadeval::ColoredBody& cb) {
    // A display-only body's Manifold is empty by construction, so its
    // GetMeshGL() would hand back nothing -- take the raw triangle soup
    // that failed to build instead. Everything downstream reads plain
    // arrays, so the two cases are indistinguishable from here on.
    manifold::MeshGL mesh = cb.isDisplayOnly() ? *cb.rawMesh : cb.body->GetMeshGL();
    const size_t numProp = mesh.numProp;
    const size_t numVert = numProp ? mesh.vertProperties.size() / numProp : 0;
    const size_t numTri = mesh.triVerts.size() / 3;

    nb::dict d;
    d["vert_properties"] = vecToNumpy(std::move(mesh.vertProperties), {numVert, numProp});
    d["tri_verts"] = vecToNumpy(std::move(mesh.triVerts), {numTri, 3});
    d["run_original_id"] = vecToNumpy(std::move(mesh.runOriginalID), {mesh.runOriginalID.size()});
    d["run_index"] = vecToNumpy(std::move(mesh.runIndex), {mesh.runIndex.size()});
    d["num_prop"] = static_cast<int>(numProp);
    d["flat_preview"] = cb.flatPreview;
    d["role"] = roleToString(cb.role);
    if (cb.color)
        d["color"] = nb::make_tuple((*cb.color)[0], (*cb.color)[1], (*cb.color)[2], (*cb.color)[3]);
    else
        d["color"] = nb::none();
    // Per-triangle RGBA, set only for a real multi-color CSG merge (see
    // Evaluator::attachTriColors) -- None for the common single-material
    // case, matching the reference's ColoredBody.tri_colors exactly (an
    // (numTri, 4) float32 array or None). The renderer reads this to split
    // one merged body's triangles across separate opaque/translucent draw
    // buffers.
    // Size-checked, not trusted: a per-triangle array that disagrees with
    // the mesh it is meant to index makes the renderer raise IndexError and
    // draw nothing. Dropping it costs the per-triangle colours of one body
    // and keeps the model on screen. Everything that can invalidate it is
    // supposed to clear it (simplify(), minkowski_difference(), the retag
    // rebuild); this is the backstop for the one that gets missed.
    if (cb.triColors && cb.triColors->size() != numTri) cb.triColors.reset();
    if (cb.triColors) {
        const std::vector<std::array<float, 4>>& src = *cb.triColors;
        std::vector<float> flat;
        flat.reserve(src.size() * 4);
        for (const auto& rgba : src) flat.insert(flat.end(), rgba.begin(), rgba.end());
        d["tri_colors"] = vecToNumpy(std::move(flat), {src.size(), 4});
    } else {
        d["tri_colors"] = nb::none();
    }
    return d;
}

// originalID -> source span of the AST node that produced it, for WYSIWYG
// picking. Read out of ev.idToNode before the AST it points into is destroyed
// (the outlive contract) -- only plain ints/strings escape, never an ASTNode*.
struct IdSpan {
    uint32_t id;
    int start, end, line, column;
    std::string origin;
    // The whole call chain behind this body, innermost frame first. Empty
    // for geometry written at top level, where the span above is already
    // the user's own source. Library frames included on purpose -- a BOSL2
    // author stepping into `attachable` wants them; a front end picks the
    // level it can actually show. See Evaluator::idToCallChain.
    struct Frame {
        int start, end, line, column;
        std::string origin;
        bool is_module;
    };
    std::vector<Frame> chain;
};

void collectIdSpans(const oscadeval::Evaluator& ev, std::vector<IdSpan>& out) {
    out.reserve(ev.idToNode.size());
    for (const auto& [id, node] : ev.idToNode) {
        const oscad::Position& p = node->position();
        IdSpan s{id, p.start_offset, p.end_offset, p.line, p.column, p.origin};
        auto found = ev.idToCallChain.find(id);
        uint32_t idx = found == ev.idToCallChain.end()
                           ? oscadeval::Evaluator::kNoCallChain : found->second;
        while (idx != oscadeval::Evaluator::kNoCallChain && idx < ev.callChains_.size()) {
            const auto& e = ev.callChains_[idx];
            if (e.site) {
                s.chain.push_back({e.site->start_offset, e.site->end_offset,
                                    e.site->line, e.site->column, e.site->origin,
                                    e.isModule});
            }
            idx = e.parent;
        }
        out.push_back(std::move(s));
    }
}

nb::list bodiesToList(std::vector<oscadeval::ColoredBody>& bodies) {
    nb::list out;
    for (oscadeval::ColoredBody& cb : bodies) {
        // isDisplayOnly() bodies are ALWAYS IsEmpty() -- that's what made
        // an open polyhedron() silently vanish here rather than render.
        if (!cb.isDisplayOnly() && (!cb.body || cb.body->IsEmpty())) continue;
        out.append(bodyToDict(cb));
    }
    return out;
}

nb::dict idSpansToDict(const std::vector<IdSpan>& idSpans) {
    nb::dict d;
    for (const IdSpan& s : idSpans) {
        nb::list chain;
        for (const IdSpan::Frame& f : s.chain)
            chain.append(nb::make_tuple(f.start, f.end, f.line, f.column, f.origin, f.is_module));
        d[nb::cast(s.id)] = nb::make_tuple(s.start, s.end, s.line, s.column, s.origin, chain);
    }
    return d;
}

// CSGNode -> a facade `_CSGNode` (kind/params/is_builtin/children; `bodies`
// is always empty, see below), recursively, eagerly converting every field
// to plain Python data. No
// lifetime extension needed -- CSGParams (Value-only, see csg_node.hpp) and
// ColoredBody never hold AST pointers, so the result is fully self-contained
// once built, unlike CSGNode::node itself (deliberately not exposed: the AST
// it points into does not outlive this binding call, and the CSG-tree dump
// consumer only ever needs kind/params/children/bodies -- see
// format_csg_tree's own doc comment).
// A param list longer than format_csg_tree prints in full (its
// _summarize_param max_items) goes over as its length alone, an
// _ElidedList: the dump shows only "<list of N>". Converting them whole was
// most of the cost of this tree -- 915K Python objects for Dalek, a third of
// a cached render.
constexpr size_t kDumpListItems = 6;
nb::object paramToPy(const oscadeval::Value& v) {
    if (const oscadeval::ListPtr* lp = std::get_if<oscadeval::ListPtr>(&v)) {
        const size_t n = *lp ? (*lp)->items.size() : 0;
        if (n > kDumpListItems) return facadeAttr("_ElidedList")(n);
        nb::list out;
        const oscadeval::ValueDepthGuard level;
        for (size_t i = 0; i < n; ++i) out.append(paramToPy((*lp)->items[i]));
        return out;
    }
    return valueToPy(v);
}

nb::object csgNodeToPy(const oscadeval::CSGNode& root) {
    // Children first, with a heap stack: a tree may be kMaxCsgTreeDepth deep.
    struct Frame {
        const oscadeval::CSGNode* node;
        nb::list children;
        size_t next = 0;
    };
    std::vector<Frame> stack;
    stack.push_back({&root, nb::list()});
    while (true) {
        Frame& f = stack.back();
        if (f.next < f.node->children.size()) {
            const oscadeval::CSGNode* child = f.node->children[f.next++].get();
            stack.push_back({child, nb::list()});
            continue;
        }
        const oscadeval::CSGNode& node = *f.node;
        nb::dict params;
        for (const auto& [k, v] : node.params) params[nb::str(k.c_str())] = paramToPy(v);
        // Deliberately no bodies. This used to GetMeshGL() every body of every
        // node in the tree into numpy on every evaluate() -- and the only
        // consumer, format_csg_tree(), never read them. Since v1.17.0 an inner
        // node's bodies are released once its parent has consumed them (see
        // generateTreeImpl), so there is nothing here to convert anyway; and a
        // body the tree still holds may be a LAZY Manifold whose GetMeshGL()
        // would materialise the very transform that release exists to avoid.
        nb::list bodies;
        nb::object made = facadeAttr("_CSGNode")(node.kind, params, bodies, node.isBuiltin, f.children);
        stack.pop_back();
        if (stack.empty()) return made;
        stack.back().children.append(made);
    }
}

nb::list csgTreeToPy(const std::vector<std::unique_ptr<oscadeval::CSGNode>>& tree) {
    nb::list out;
    for (const std::unique_ptr<oscadeval::CSGNode>& node : tree) out.append(csgNodeToPy(*node));
    return out;
}

// Exposed so a front end that writes its own files -- BelfrySCAD's GUI has
// its own exporters -- can run the same check the CLI does rather than a
// second, drifting implementation.
// Exposed for the export path: strip zero-area faces and repair the
// T-joints their removal exposes. Returns (verts, tris, report).
// The mesh functions below index vertices by each triangle's entries with
// no checks of their own: an index past the vertices read out of bounds
// (audit F-bc15446abb). A mesh from a script is always whole; one from
// Python may not be, so it is checked here, once, as a ValueError.
template <class V, class T>
void checkMeshArrays(const std::vector<V>& verts, const std::vector<T>& tris) {
    if (verts.size() % 3 || tris.size() % 3) throw std::invalid_argument("verts and tris must each hold triples");
    const size_t n = verts.size() / 3;
    for (const T t : tris)
        if (t >= n) throw std::invalid_argument("a triangle refers to vertex " + std::to_string(t) + ", but there are only " + std::to_string(n));
}

nb::tuple stripSliversPy(const std::vector<float>& verts, const std::vector<uint32_t>& tris) {
    checkMeshArrays(verts, tris);
    manifold::MeshGL m;
    m.numProp = 3;
    m.vertProperties = verts;
    m.triVerts = tris;
    oscadeval::SliverStripReport r;
    manifold::MeshGL out = oscadeval::stripSlivers(m, r);
    nb::dict rep;
    rep["removed"] = r.removed;
    rep["restitched"] = r.restitched;
    rep["needles"] = r.needles;
    rep["left_behind"] = r.leftBehind;
    rep["passes"] = r.passes;
    return nb::make_tuple(out.vertProperties, out.triVerts, rep);
}

// offset() on one closed mesh, without a script round trip: what the 3D
// offset's test suites drive. Double precision both ways -- the float32
// MeshGL is ~0.008 of resolution at 1e5. mode is "r", "delta" or "chamfer".
nb::tuple offset3dPy(const std::vector<double>& verts, const std::vector<uint64_t>& tris, double d,
                     const std::string& mode, int segs) {
    checkMeshArrays(verts, tris);
    manifold::MeshGL64 m;
    m.numProp = 3;
    m.vertProperties = verts;
    m.triVerts = tris;
    const oscadeval::Offset3DMode md = mode == "r"         ? oscadeval::Offset3DMode::Round
                                       : mode == "chamfer" ? oscadeval::Offset3DMode::Chamfer
                                                           : oscadeval::Offset3DMode::Delta;
    manifold::MeshGL64 out;
    std::vector<double> ov;
    {
        nb::gil_scoped_release rel;
        out = oscadeval::offset3d(manifold::Manifold(m), d, md, segs).GetMeshGL64();
        ov.reserve(out.NumVert() * 3);
        for (size_t i = 0; i < out.NumVert(); ++i)
            for (size_t k = 0; k < 3; ++k) ov.push_back(out.vertProperties[i * out.numProp + k]);
    }
    return nb::make_tuple(ov, out.triVerts);
}

nb::dict checkMeshPy(const std::vector<float>& verts, const std::vector<uint32_t>& tris) {
    checkMeshArrays(verts, tris);
    manifold::MeshGL m;
    m.numProp = 3;
    m.vertProperties = verts;
    m.triVerts = tris;
    const oscadeval::MeshDiagnosis d = oscadeval::checkMesh(m);
    nb::dict out;
    out["boundary_edges"] = d.boundaryEdges;
    out["non_manifold_edges"] = d.nonManifoldEdges;
    out["pinched_vertices"] = d.pinchedVertices;
    out["inconsistent_edges"] = d.inconsistentEdges;
    out["degenerate_faces"] = d.degenerateFaces;
    out["duplicate_faces"] = d.duplicateFaces;
    out["unwelded_vertices"] = d.unweldedVertices;
    out["watertight"] = d.watertight();
    out["manifold"] = d.manifold();
    out["orientable"] = d.orientable();
    out["ok"] = d.ok();
    out["summary"] = d.summary();
    return out;
}

nb::object profileResultToPy(const std::optional<oscadeval::ProfileResult>& pr) {
    if (!pr) return nb::none();
    nb::list sites;
    for (const oscadeval::CallSiteProfile& s : pr->callSites) {
        sites.append(facadeAttr("CallSiteProfile")(s.kind, s.name, s.callerName, s.callOrigin, s.callLine, s.callColumn,
                                                     s.declOrigin, s.declLine, s.callCount, s.selfTime, s.cumulativeTime));
    }
    // The calling-context tree, as plain dicts. Parent/child INDICES, not
    // nested objects: the C++ side is already a flat vector keyed that way,
    // and a self-referential nesting would have to be rebuilt here for no
    // gain -- a consumer walks it by index just as C++ does.
    nb::list paths;
    for (const oscadeval::ProfilePathNode& n : pr->paths) {
        nb::dict d;
        d["parent"] = n.parent;
        nb::list kids;
        for (int c : n.children) kids.append(c);
        d["children"] = kids;
        d["kind"] = n.kind;
        d["name"] = n.name;
        d["call_origin"] = n.callOrigin;
        d["call_line"] = n.callLine;
        d["call_column"] = n.callColumn;
        d["decl_origin"] = n.declOrigin;
        d["decl_line"] = n.declLine;
        d["call_count"] = n.callCount;
        d["self_time"] = n.selfTime;
        d["cumulative_time"] = n.cumulativeTime;
        paths.append(d);
    }
    return facadeAttr("ProfileResult")(sites, pr->resolveTime, pr->generateTime, pr->totalTime, pr->unattributedTime,
                                        paths);
}

// ctx.dyn / ctx.dynExplicit -> (dict[str, Any], set[str]) -- every currently-
// visible $-prefixed dynamic variable, and the subset the script itself
// assigned (vs. merely seeded by viewportParams). ctx is caller-owned in this
// port (see evaluate()'s own doc comment in evaluator.hpp), so this is a
// direct readback, not a separate tracking mechanism.
std::pair<nb::dict, nb::object> dynStateToPy(const oscadeval::EvalContext& ctx) {
    nb::dict dyn;
    for (const auto& [name, v] : ctx.dyn.items()) dyn[nb::str(name.c_str())] = valueToPy(v);
    nb::set explicitNames;
    for (const auto& [name, isExplicit] : ctx.dynExplicit.items())
        if (isExplicit) explicitNames.add(nb::str(name.c_str()));
    return {dyn, explicitNames};
}

// (list[body-dict], list[echo-str], dict[int, span], list[_CSGNode],
// ProfileResult|None, dict[str, Any], set[str]). Raises the C++ error
// message as a Python exception on ParseError/EvalError (nanobind maps
// std::exception -> RuntimeError, whose str() is the already-formatted
// "ERROR:..."/caret diagnostic; the facade re-raises as EvalError).
// The evaluated bodies, kept on the C++ side.
//
// bodyToDict flattens every Manifold into numpy arrays for the renderer,
// which is all the renderer needs -- but export has to do real CSG (the
// union, the per-colour claim, decompose), and rebuilding Manifolds from
// those arrays to do it costs ~146ms on a 224k-triangle model and throws
// away Manifold's own provenance. Handing back an opaque handle instead
// means geometry never round-trips through Python at all.
struct Geometry {
    std::vector<oscadeval::ColoredBody> bodies;
    // What .csg is written from, trimmed to that. Its nodes' AST pointers
    // dangle by now; the writer never follows them.
    std::vector<std::unique_ptr<oscadeval::CSGNode>> csgTree;
    Geometry() = default;
    Geometry(Geometry&&) = default;   // move-only, said aloud: nanobind asks the type
};

// exportModel, with the path/format/warnings marshalling. Releases the GIL:
// a large export is seconds of Manifold work with no Python involved.
// The PDF option set is big enough (paper size, orientation, four
// ruler switches, fill/stroke, four metadata fields) that a dict keyed the
// way OpenSCAD names its own `-O export-pdf/...` settings is kinder than
// fourteen keyword arguments. Unknown keys raise rather than being ignored
// -- a silently dropped "paper-size" would print the wrong page size with
// nothing to explain it.
void applyPdfOptions(const nb::dict& d, oscadeval::ExportPdfOptions& pdf) {
    for (auto item : d) {
        const std::string key = nb::cast<std::string>(item.first);
        const nb::handle v = item.second;
        if (key == "paper-size") {
            const std::string name = nb::cast<std::string>(v);
            if (!oscadeval::paperFromName(name, pdf.paper))
                throw std::runtime_error("unknown paper-size '" + name +
                                          "' (a6, a5, a4, a3, letter, legal, tabloid)");
        } else if (key == "orientation") {
            const std::string name = nb::cast<std::string>(v);
            if (!oscadeval::orientationFromName(name, pdf.orientation))
                throw std::runtime_error("unknown orientation '" + name + "' (portrait, landscape, auto)");
        } else if (key == "show-scale") pdf.showScale = nb::cast<bool>(v);
        else if (key == "show-scale-message") pdf.showScaleMsg = nb::cast<bool>(v);
        else if (key == "show-grid") pdf.showGrid = nb::cast<bool>(v);
        else if (key == "grid-size") pdf.gridSize = nb::cast<double>(v);
        else if (key == "show-filename") pdf.showFilename = nb::cast<bool>(v);
        else if (key == "design-filename") pdf.designFilename = nb::cast<std::string>(v);
        else if (key == "fill") pdf.fill = nb::cast<bool>(v);
        else if (key == "fill-color") pdf.fillColor = nb::cast<std::string>(v);
        else if (key == "stroke") pdf.stroke = nb::cast<bool>(v);
        else if (key == "stroke-color") pdf.strokeColor = nb::cast<std::string>(v);
        else if (key == "stroke-width") pdf.strokeWidth = nb::cast<double>(v);
        else if (key == "add-meta-data") pdf.addMetaData = nb::cast<bool>(v);
        else if (key == "title") pdf.metaTitle = nb::cast<std::string>(v);
        else if (key == "author") pdf.metaAuthor = nb::cast<std::string>(v);
        else if (key == "subject") pdf.metaSubject = nb::cast<std::string>(v);
        else if (key == "keywords") pdf.metaKeywords = nb::cast<std::string>(v);
        else throw std::runtime_error("unknown pdf option '" + key + "'");
    }
}

nb::list exportModelPy(const std::string& path, const Geometry& geom, const std::string& format, bool asciiStl,
                        bool stripSlivers, bool splitComponents, bool splitColors, bool svgFill,
                        const std::string& svgFillColor,
                        bool svgStroke, const std::string& svgStrokeColor, double svgStrokeWidth,
                        nb::object pdfOptions, nb::object povCamera) {
    oscadeval::ExportPdfOptions pdf;
    if (!pdfOptions.is_none()) applyPdfOptions(nb::cast<nb::dict>(pdfOptions), pdf);
    oscadeval::ExportPovOptions pov;
    if (!povCamera.is_none()) {
        const std::vector<double> c = nb::cast<std::vector<double>>(povCamera);
        if (c.size() != 8) {
            throw std::runtime_error("pov_camera takes 8 numbers: $vpt x, y, z, $vpr x, y, z, distance, fov");
        }
        oscadeval::ExportPovCamera cam;
        for (int k = 0; k < 3; ++k) {
            cam.vpt[k] = c[k];
            cam.vpr[k] = c[3 + k];
        }
        cam.distance = c[6];
        cam.fov = c[7];
        pov.camera = cam;
    }
    std::vector<std::string> warnings;
    {
        nb::gil_scoped_release rel;
        oscadeval::ExportOptions opts;
        opts.pdf = pdf;
        opts.pov = pov;
        opts.format = format;
        opts.asciiStl = asciiStl;
        opts.stripSlivers = stripSlivers;
        opts.splitComponents = splitComponents;
        opts.splitColors = splitColors;
        opts.svg.fill = svgFill;
        opts.svg.fillColor = svgFillColor;
        opts.svg.stroke = svgStroke;
        opts.svg.strokeColor = svgStrokeColor;
        opts.svg.strokeWidth = svgStrokeWidth;
        opts.csgTree = &geom.csgTree;
        warnings = oscadeval::exportModel(path, geom.bodies, opts);
    }
    nb::list out;
    for (const std::string& w : warnings) out.append(w);
    return out;
}

nb::dict coverageSummaryToPy(const oscadeval::CoverageFileSummary& f) {
    nb::dict d;
    d["origin"] = f.origin;
    d["statements"] = f.statements;
    d["statements_hit"] = f.statements_hit;
    d["branches"] = f.branches;
    d["branches_hit"] = f.branches_hit;
    d["bodies"] = f.bodies;
    d["bodies_hit"] = f.bodies_hit;
    d["spans"] = f.spans;
    d["spans_hit"] = f.spans_hit;
    d["percent"] = f.percent();
    d["statement_percent"] = f.statement_percent();
    d["branch_percent"] = f.branch_percent();
    d["body_percent"] = f.body_percent();
    return d;
}

nb::object coverageResultToPy(const std::optional<oscadeval::CoverageResult>& cr) {
    if (!cr) return nb::none();
    nb::list files;
    for (const oscadeval::CoverageFileSummary& f : cr->files) files.append(coverageSummaryToPy(f));
    nb::list out;
    for (const oscadeval::CoverageSpan& s : cr->spans) {
        nb::dict d;
        d["origin"] = s.origin;
        d["line"] = s.line;
        d["column"] = s.column;
        d["start"] = s.start_offset;
        d["end"] = s.end_offset;
        d["kind"] = oscadeval::coverageKindName(s.kind);
        d["arm"] = s.arm;
        d["hits"] = s.hits;
        out.append(d);
    }
    nb::dict result;
    result["spans"] = out;
    result["files"] = files;
    result["total"] = coverageSummaryToPy(cr->total);
    return result;
}

// A render's Cancel: .request() from any thread makes the evaluate() it was
// passed to throw EvalError("Render cancelled") at its next check -- see
// Evaluator::setCancelFlag. One per render; it is never cleared.
class CancelSignal {
public:
    void request() { flag_->store(true, std::memory_order_relaxed); }
    const std::shared_ptr<std::atomic<bool>>& flag() const { return flag_; }

private:
    std::shared_ptr<std::atomic<bool>> flag_ = std::make_shared<std::atomic<bool>>(false);
};

nb::object evaluate(const std::string& path, nb::dict viewportParams,
                     std::shared_ptr<oscadeval::ManifoldCache> manifoldCache, bool profile,
                     bool generate, bool strictCommas, bool coverage, bool keepMinuendColor,
                     double flatPreviewHeight, CancelSignal* cancelSignal, nb::object echoFn) {
    std::unordered_map<std::string, oscadeval::Value> vp = toViewportParams(viewportParams);

    std::vector<oscadeval::ColoredBody> bodies;
    // What export gets. The same list as `bodies` unless the caller asked
    // for a thinner preview slab: a 2D-only script exports its slab, and
    // that must stay the reference's 1 unit whatever the viewer shows.
    std::vector<oscadeval::ColoredBody> exportBodies;
    std::vector<std::string> echoes;
    std::vector<IdSpan> idSpans;
    std::vector<std::unique_ptr<oscadeval::CSGNode>> csgTree;
    std::optional<oscadeval::ProfileResult> profileResult;
    std::optional<oscadeval::CoverageResult> coverageResult;
    nb::dict dyn;
    nb::object dynExplicit;
    {
        nb::gil_scoped_release rel;
        // With echo_fn, messages reach it DURING the run, so a host shows
        // output as it comes and can stop a render by raising from it (the
        // exception unwinds evaluate() like any other). Not one call per
        // message: each would take the GIL, and with the host's UI thread
        // busy that handoff cost 5.8 s for a 60,000-warning flood (42 ms
        // batched). So messages are buffered and handed over at most every
        // 50 ms -- from the next message, or from the evaluator's next
        // checkpoint (every statement, loop pass, 1024 VM instructions or
        // top-level geometry node), so a burst followed by slow work still
        // arrives within 50 ms. Without echo_fn, everything is returned at
        // the end. Not time_point::min(): `now - min` overflows.
        auto lastFlush = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        auto flush = [&echoes, &echoFn, &lastFlush]() {
            if (echoes.empty() || echoFn.is_none()) return;
            const auto now = std::chrono::steady_clock::now();
            if (now - lastFlush < std::chrono::milliseconds(50)) return;
            lastFlush = now;
            std::vector<std::string> batch;
            batch.swap(echoes);
            nb::gil_scoped_acquire g;
            for (const std::string& s : batch) echoFn(s);
        };
        auto logFn = [&echoes, &flush](const std::string& m) {
            echoes.push_back(m);
            flush();
        };
        try {
            // Constructed on the parsing thread, which is the one whose
            // thread-local mode StrictCommaScope sets -- a flag flipped from
            // Python before the call would sit on the wrong thread the
            // moment a host evaluates off the main one.
            std::optional<oscad::StrictCommaScope> strict;
            if (strictCommas) strict.emplace();
            oscad::ParsedProgram program = oscad::getProgramFromFile(path);
            oscadeval::ResolvedUseScopes used = oscadeval::resolveUseScopes(program.nodes, path, logFn);
            oscadeval::Evaluator ev(logFn, nullptr, manifoldCache, oscadeval::DebugHooks{}, profile, coverage);
            ev.keepMinuendColor = keepMinuendColor;
            if (cancelSignal) ev.setCancelFlag(cancelSignal->flag());
            if (!echoFn.is_none()) ev.setCheckpointHook(flush);
            ev.setUsedFileGlobals(used.usedFileGlobals);
            oscadeval::EvalContext ctx = oscadeval::EvalContext::makeRoot(used.rootScope.get());
            std::vector<oscadeval::ColoredBody> raw = ev.evaluate(used.processedNodes, ctx, vp, generate);
            bodies = oscadeval::toRenderableBodies(raw, flatPreviewHeight);
            exportBodies = flatPreviewHeight == oscadeval::kTopLevel2dHeight
                               ? bodies : oscadeval::toRenderableBodies(raw);
            collectIdSpans(ev, idSpans);
            // Only moved out when it will actually be converted below --
            // csgTreeToPy() walks the whole tree building Python objects,
            // which a resolve-only caller has no use for.
            if (generate) csgTree = std::move(ev.csgTree);
            profileResult = std::move(ev.profileResult);
            coverageResult = std::move(ev.coverageResult);
            {
                nb::gil_scoped_acquire g; // building Python objects needs the GIL back
                std::tie(dyn, dynExplicit) = dynStateToPy(ctx);
            }
        } catch (nb::python_error&) {
            throw; // raised by echo_fn: the caller gets its own exception back
        } catch (const std::exception& e) {
            // `echoes` is a local, so letting this unwind past here loses
            // every echo and warning the script produced BEFORE it failed --
            // which is exactly the output you want when something fails. The
            // batching that makes them cheap (no GIL round-trip per line) is
            // also what made them disposable.
            //
            // Carry them out on the exception itself: args = (message,
            // [echo, ...]). The facade replays them through echo_fn and then
            // re-raises. Anything that only looks at str(e) is unaffected,
            // since args[0] is still the formatted diagnostic.
            nb::gil_scoped_acquire g;
            nb::list partial;
            if (!echoFn.is_none()) {
                for (const std::string& s : echoes) echoFn(s);
                echoes.clear();
            }
            for (const std::string& s : echoes) partial.append(s);
            nb::object args = nb::make_tuple(nb::str(e.what()), partial);
            PyErr_SetObject(PyExc_RuntimeError, args.ptr());
            throw nb::python_error();
        }
    }

    nb::list echoList;
    if (!echoFn.is_none()) {
        for (const std::string& s : echoes) echoFn(s);
        echoes.clear();
    }
    for (const std::string& s : echoes) echoList.append(s);
    auto geom = std::make_shared<Geometry>();
    geom->bodies = std::move(exportBodies);
    nb::list pyTree = csgTreeToPy(csgTree);
    oscadeval::trimCsgTree(csgTree);
    geom->csgTree = std::move(csgTree);
    return nb::make_tuple(bodiesToList(bodies), echoList, idSpansToDict(idSpans), pyTree,
                           profileResultToPy(profileResult), dyn, dynExplicit, geom, coverageResultToPy(coverageResult));
}

// ------------------------------------------------------------------------
// Debugger: DebugHooks trampolines calling back into Python, plus Value ->
// Python conversion for locals inspection.
// ------------------------------------------------------------------------

// One debug frame -> {"local_scope", "outer_scope", "dyn_names"}, the shape
// the debugger pane's _filtered_vars consumes.
nb::dict frameToDict(const oscadeval::DebugFrame& f) {
    nb::dict local, outer;
    for (const auto& [k, v] : f.localScope) local[nb::str(k.c_str())] = valueToPy(v);
    for (const auto& [k, v] : f.outerScope) outer[nb::str(k.c_str())] = valueToPy(v);
    nb::set dyn;
    for (const std::string& n : f.dynNames) dyn.add(nb::str(n.c_str()));
    nb::dict d;
    d["local_scope"] = local;
    d["outer_scope"] = outer;
    d["dyn_names"] = dyn;
    return d;
}

// call_stack entries: (kind, name, call_pos, decl_pos) -- the tuple shape the
// debugger pane's _populate_stack reads (entry[0] kind, [1] name, [2] call
// pos, [3] decl pos, each pos exposing .origin/.line).
nb::list callStackToPy(const std::vector<oscadeval::CallStackFrame>& cs) {
    nb::list out;
    for (const oscadeval::CallStackFrame& f : cs) {
        const char* kind = (f.kind == oscadeval::CallStackFrame::Kind::Module) ? "module" : "function";
        out.append(nb::make_tuple(kind, f.name, posToPy(f.callPosition), posToPy(f.declPosition)));
    }
    return out;
}

// Called from within a debug_hook/error_break callback (never after it
// returns) to best-effort generate a live render of whatever's been
// resolved so far -- see Evaluator::generatePartialTree()'s own doc
// comment for why this is safe to call mid-resolve.
using GeneratePartialFn = std::function<std::vector<oscadeval::ColoredBody>()>;

// Wraps a GeneratePartialFn as a Python callable returning a plain list of
// body-dicts (bodiesToList's own shape) -- the facade's _generate_partial_render
// converts these to ColoredBody and catches whatever exception a GenerateFn
// raises, the same try/except shape it already had calling generate_tree()
// directly. No error handling needed here: a C++ exception crossing into
// Python via this cpp_function is nanobind's normal std::exception ->
// RuntimeError mapping, which that Python try/except already catches.
nb::object generatePartialTrampoline(const GeneratePartialFn& generatePartial) {
    return nb::cpp_function([&generatePartial]() -> nb::list {
        std::vector<oscadeval::ColoredBody> bodies = generatePartial();
        return bodiesToList(bodies);
    });
}

// Trampoline: C++ debug hook -> the Python DebugSession hook. Runs with the
// (origin, line) targets children()/children(N) might forward control to
// from the just-checked debug-hook node, for the "step to child" command.
// See Evaluator::lastChildrenPositions()'s own doc comment: valid only
// synchronously within the current hook call, same as get_frames.
using GetChildrenPositionsFn = std::function<const std::optional<std::vector<std::pair<std::string, int>>>&()>;

// Trampoline: lets the Python hook tell the Evaluator which stops it can
// skip calling the hook for -- see Evaluator::setFastContinueBreakpoints's
// own doc comment (evaluator.hpp) for the exact contract.
// `breakpoints=None` means "call the hook at every stop", same as if this
// were never called at all. A callable
// (not a return-tuple field) so DebugSession's own hook() can call it
// exactly where it already computes should_pause, without needing to
// widen hook()'s existing (cmd, mods) return-tuple contract -- mirrors
// generate_partial/get_children_positions's own "extra kwarg the Python
// side may or may not call" shape. `hookSkippable` and `stepDepth` mirror
// setFastContinueBreakpoints's own last two parameters exactly.
using SetFastContinueFn =
    std::function<void(std::optional<std::unordered_map<std::string, std::set<int>>>, bool, std::optional<int>)>;

// Wraps a SetFastContinueFn as a Python callable taking either a
// dict[str, set[int]]/dict[str, list[int]] (origin -> breakpoint lines) or
// None, plus a hook_skippable bool (default False). Mirrors
// generatePartialTrampoline's own shape.
nb::object setFastContinueTrampoline(const SetFastContinueFn& setFastContinue) {
    return nb::cpp_function(
        [&setFastContinue](nb::object breakpoints, bool hookSkippable, nb::object stepDepthObj) {
            const std::optional<int> stepDepth =
                stepDepthObj.is_none() ? std::nullopt : std::optional<int>(nb::cast<int>(stepDepthObj));
            if (breakpoints.is_none()) {
                setFastContinue(std::nullopt, hookSkippable, stepDepth);
                return;
            }
            std::unordered_map<std::string, std::set<int>> bp;
            for (auto [k, v] : nb::cast<nb::dict>(breakpoints)) {
                std::set<int> lines;
                for (nb::handle line : v) lines.insert(nb::cast<int>(line));
                bp.emplace(nb::cast<std::string>(k), std::move(lines));
            }
            setFastContinue(std::move(bp), hookSkippable, stepDepth);
        },
        // Without .none(), nanobind rejects a Python `None` argument for an
        // `nb::object`-typed parameter registered this ad-hoc way (unlike a
        // `.def()`-declared function parameter, which accepts None by
        // default) -- confirmed via a real call: "incompatible function
        // arguments ... Invoked with types: NoneType" the first time this
        // was called with breakpoints=None (DebugSession's own
        // _apply_fast_continue calls it with None whenever fast-continue
        // mode isn't safe right now -- see debugger.py).
        nb::arg("breakpoints").none(), nb::arg("hook_skippable") = false, nb::arg("step_depth").none() = nb::none());
}

// Python-visible handle onto a lock-free, GIL-free interrupt flag -- see
// Evaluator::setFastContinueInterruptFlag's own doc comment (evaluator.hpp)
// for why this exists at all: debug_evaluate() runs as one single blocking
// call with the GIL released for its whole duration, so there is no live,
// Python-callable Evaluator handle DebugSession.pause()/set_breakpoints()
// (running on the MAIN/GUI thread) could otherwise invoke directly to
// interrupt hook-skippable mode. A caller creates ONE of these before
// calling debug_evaluate() (passing it as fast_continue_signal), keeps it
// around for the whole debug session, and calls .request() from the main
// thread any time a hook-skippable checkDebug() call needs to stop
// skipping and actually consult Python again -- Pause, or a breakpoint
// being toggled in an editor tab while a render is mid-flight. Nothing
// else needs to read it back on the Python side; C++ test-and-clears it
// (see checkDebug's own doc comment, debug_profile.cpp) the moment it acts
// on it, so there's no separate "acknowledge" step.
class FastContinueSignal {
public:
    void request() { flag_->store(true, std::memory_order_release); }
    const std::shared_ptr<std::atomic<bool>>& flag() const { return flag_; }

private:
    std::shared_ptr<std::atomic<bool>> flag_ = std::make_shared<std::atomic<bool>>(false);
};

// GIL held (reacquired by the caller). `getFrame`/`callStack`/`generatePartial`/
// `getChildrenPositions` are valid only for this synchronous call, so their
// closures are only ever invoked from within the Python hook, before it returns.
oscadeval::DebugAction callPyDebugHook(nb::handle hook, int line, int depth, bool forced, bool exprLevel,
                                        const std::string& origin,
                                        const std::vector<oscadeval::CallStackFrame>& callStack,
                                        const oscadeval::DebugFramesFn& getFrame,
                                        const GeneratePartialFn& generatePartial,
                                        const GetChildrenPositionsFn& getChildrenPositions,
                                        const SetFastContinueFn& setFastContinue) {
    auto getFramesPy = nb::cpp_function([&callStack, &getFrame]() -> nb::object {
        std::vector<oscadeval::DebugFrame> frames = getFrame();
        nb::list allFrameLocals;
        for (const oscadeval::DebugFrame& f : frames) allFrameLocals.append(frameToDict(f));
        // last_locals: the innermost frame's editable (let-bound) names.
        nb::dict lastLocals;
        if (!frames.empty()) {
            const oscadeval::DebugFrame& f0 = frames.front();
            std::set<std::string> editable(f0.dynNames.begin(), f0.dynNames.end());
            for (const auto& [k, v] : f0.localScope)
                if (editable.count(k)) lastLocals[nb::str(k.c_str())] = valueToPy(v);
        }
        return nb::make_tuple(nb::make_tuple(lastLocals, allFrameLocals), callStackToPy(callStack));
    });
    nb::object generatePartialPy = generatePartialTrampoline(generatePartial);
    auto getChildrenPositionsPy = nb::cpp_function([&getChildrenPositions]() -> nb::object {
        const std::optional<std::vector<std::pair<std::string, int>>>& positions = getChildrenPositions();
        if (!positions) return nb::none();
        nb::list out;
        for (const auto& [origin, line] : *positions) out.append(nb::make_tuple(origin, line));
        return out;
    });
    nb::object setFastContinuePy = setFastContinueTrampoline(setFastContinue);

    // expr_depth stays hardcoded at 0 -- this port deliberately doesn't
    // track the reference's _expr_depth counter (no consumer reads it);
    // expr_level, which consumers do read, is the real threaded value.
    nb::object ret = hook(line, depth, nb::arg("forced") = forced, nb::arg("expr_level") = exprLevel,
                          nb::arg("expr_depth") = 0, nb::arg("origin") = origin, nb::arg("get_frames") = getFramesPy,
                          nb::arg("generate_partial") = generatePartialPy,
                          nb::arg("get_children_positions") = getChildrenPositionsPy,
                          nb::arg("set_fast_continue") = setFastContinuePy);
    nb::tuple t = nb::cast<nb::tuple>(ret);
    oscadeval::DebugAction action;
    action.stop = (nb::cast<std::string>(t[0]) == "stop");
    nb::dict mods = nb::cast<nb::dict>(t[1]);
    for (auto [k, v] : mods) action.mods[nb::cast<std::string>(k)] = pyToValue(v);
    return action;
}

// Trampoline: C++ errorBreak -> the Python DebugSession error hook.
void callPyErrorBreak(nb::handle errorBreak, int line, const std::string& header, const std::string& origin,
                       const std::vector<oscadeval::CallStackFrame>& callStack,
                       const oscadeval::DebugFramesFn& getFrame, const GeneratePartialFn& generatePartial) {
    std::vector<oscadeval::DebugFrame> frames = getFrame();
    nb::list allFrameLocals;
    for (const oscadeval::DebugFrame& f : frames) allFrameLocals.append(frameToDict(f));
    nb::object generatePartialPy = generatePartialTrampoline(generatePartial);
    errorBreak(line, header, allFrameLocals, callStackToPy(callStack), nb::arg("origin") = origin,
               nb::arg("generate_partial") = generatePartialPy);
}

// Trampoline: C++ returnHook -> the Python DebugSession return hook. Only
// fires for user function/function-literal calls (never modules, never
// builtins -- see DebugHooks::returnHook's own doc comment).
void callPyReturnHook(nb::handle returnHook, const std::string& name, const oscadeval::Value& result, int depth) {
    returnHook(name, valueToPy(result), depth);
}

// evaluate() with the debugger wired in. echo is delivered live via echoFn
// (not batched), so a paused session can still print. Returns (bodies, [],
// id_to_node, dyn, dyn_explicit). The GIL is released around the C++
// evaluate and reacquired inside every callback trampoline; the actual pause
// blocks on the Python side (threading.Event) so the GUI thread keeps running.
nb::object debugEvaluate(const std::string& path, nb::dict viewportParams, nb::callable debugHook,
                          nb::callable errorBreak, nb::callable echoFn,
                          std::shared_ptr<oscadeval::ManifoldCache> manifoldCache, nb::object returnHook,
                          FastContinueSignal* fastContinueSignal, double flatPreviewHeight) {
    std::unordered_map<std::string, oscadeval::Value> vp = toViewportParams(viewportParams);

    std::vector<oscadeval::ColoredBody> bodies;
    std::vector<IdSpan> idSpans;
    std::exception_ptr err;
    nb::dict dyn;
    nb::object dynExplicit;
    {
        nb::gil_scoped_release rel;
        auto echoCpp = [&echoFn](const std::string& m) {
            nb::gil_scoped_acquire g;
            echoFn(m);
        };
        // Set right after `ev` is constructed below, before evaluate() runs
        // -- every hook fires only from within that call, by which point
        // this is always valid. Needed because `hooks` (captured by the
        // lambdas below) must be fully built and passed into Evaluator's
        // constructor before `ev` exists, so the lambdas can't capture `ev`
        // itself; they capture this pointer's address instead, which DOES
        // already exist (see generatePartial's own doc comment on why
        // GeneratePartialFn needs a live Evaluator& at all).
        oscadeval::Evaluator* evPtr = nullptr;
        GeneratePartialFn generatePartial = [&evPtr]() -> std::vector<oscadeval::ColoredBody> {
            return evPtr->generatePartialTree();
        };
        GetChildrenPositionsFn getChildrenPositions =
            [&evPtr]() -> const std::optional<std::vector<std::pair<std::string, int>>>& {
            return evPtr->lastChildrenPositions();
        };
        SetFastContinueFn setFastContinue =
            [&evPtr](std::optional<std::unordered_map<std::string, std::set<int>>> breakpoints, bool hookSkippable,
                     std::optional<int> stepDepth) {
            evPtr->setFastContinueBreakpoints(std::move(breakpoints), hookSkippable, stepDepth);
        };
        oscadeval::DebugHooks hooks;
        hooks.debugHook = [&](int line, int depth, bool forced, bool exprLevel, const std::string& origin,
                              const std::vector<oscadeval::CallStackFrame>& cs,
                              const oscadeval::DebugFramesFn& gf) -> oscadeval::DebugAction {
            nb::gil_scoped_acquire g;
            return callPyDebugHook(debugHook, line, depth, forced, exprLevel, origin, cs, gf, generatePartial,
                                    getChildrenPositions, setFastContinue);
        };
        hooks.errorBreak = [&](int line, const std::string& header, const std::string& origin,
                               const std::vector<oscadeval::CallStackFrame>& cs, const oscadeval::DebugFramesFn& gf) {
            nb::gil_scoped_acquire g;
            callPyErrorBreak(errorBreak, line, header, origin, cs, gf, generatePartial);
        };
        if (!returnHook.is_none()) {
            hooks.returnHook = [&](const std::string& name, const oscadeval::Value& result, int depth) {
                nb::gil_scoped_acquire g;
                callPyReturnHook(returnHook, name, result, depth);
            };
        }
        try {
            oscad::ParsedProgram program = oscad::getProgramFromFile(path);
            oscadeval::ResolvedUseScopes used = oscadeval::resolveUseScopes(program.nodes, path, echoCpp);
            oscadeval::Evaluator ev(echoCpp, nullptr, manifoldCache, hooks, false);
            evPtr = &ev;
            if (fastContinueSignal) ev.setFastContinueInterruptFlag(fastContinueSignal->flag());
            ev.setUsedFileGlobals(used.usedFileGlobals);
            oscadeval::EvalContext ctx = oscadeval::EvalContext::makeRoot(used.rootScope.get());
            bodies = oscadeval::toRenderableBodies(ev.evaluate(used.processedNodes, ctx, vp), flatPreviewHeight);
            collectIdSpans(ev, idSpans);
            {
                nb::gil_scoped_acquire g;
                std::tie(dyn, dynExplicit) = dynStateToPy(ctx);
            }
        } catch (...) {
            err = std::current_exception();
        }
    }
    if (err) std::rethrow_exception(err); // re-raised with the GIL held -> Python exception

    return nb::make_tuple(bodiesToList(bodies), nb::list(), idSpansToDict(idSpans), dyn, dynExplicit);
}

// Top-level declaration names + source spans, for the editor's completion and
// go-to-definition. Walks the use-resolved node list (so `use <file>`-injected
// declarations show up too, matching build_scopes' root-scope contents), one
// tuple per Assignment/FunctionDeclaration/ModuleDeclaration:
// (namespace, name, start_offset, end_offset, line, column, origin).
nb::list parseDecls(const std::string& path) {
    struct Decl {
        const char* ns;
        std::string name;
        int start, end, line, column;
        std::string origin;
    };
    std::vector<Decl> decls;
    {
        nb::gil_scoped_release rel;
        oscad::ParsedProgram program = oscad::getProgramFromFile(path);
        oscadeval::ResolvedUseScopes used = oscadeval::resolveUseScopes(program.nodes, path, [](const std::string&) {});
        for (const oscad::ASTNode* n : used.processedNodes) {
            const oscad::Position& p = n->position();
            const char* ns = nullptr;
            const std::string* name = nullptr;
            switch (n->kind()) {
            case oscad::NodeKind::Assignment:
                ns = "variable";
                name = &static_cast<const oscad::Assignment&>(*n).name->name;
                break;
            case oscad::NodeKind::FunctionDeclaration:
                ns = "function";
                name = &static_cast<const oscad::FunctionDeclaration&>(*n).name->name;
                break;
            case oscad::NodeKind::ModuleDeclaration:
                ns = "module";
                name = &static_cast<const oscad::ModuleDeclaration&>(*n).name->name;
                break;
            default:
                continue;
            }
            decls.push_back({ns, *name, p.start_offset, p.end_offset, p.line, p.column, p.origin});
        }
    }
    nb::list out;
    for (const Decl& d : decls)
        out.append(nb::make_tuple(d.ns, d.name, d.start, d.end, d.line, d.column, d.origin));
    return out;
}

} // namespace

NB_MODULE(_openscad_cpp_evaluator, m) {
    m.doc() = "C++ OpenSCAD evaluator (nanobind binding)";

    // Opt-in, shared across evaluate() calls -- see manifold_cache.hpp.
    // Only the constructor, clear() and size() are ever called from Python (get/put
    // are internal to generateTree()'s own C++ implementation).
    nb::class_<oscadeval::ManifoldCache>(m, "ManifoldCache")
        .def(nb::init<unsigned>(), nb::arg("keep_renders") = 0)
        .def("clear", &oscadeval::ManifoldCache::clear)
        .def("size", &oscadeval::ManifoldCache::size);

    // See FastContinueSignal's own doc comment, above -- only a
    // constructor and request() are ever called from Python.
    nb::class_<CancelSignal>(m, "CancelSignal")
        .def(nb::init<>())
        .def("request", &CancelSignal::request);

    nb::class_<FastContinueSignal>(m, "FastContinueSignal")
        .def(nb::init<>())
        .def("request", &FastContinueSignal::request);

    nb::class_<Geometry>(m, "Geometry",
                          "Opaque handle to the evaluated bodies, kept on the C++ side so export never has to "
                          "rebuild Manifolds from the renderer's flattened arrays. Hand it to export_model().")
        .def("__len__", [](const Geometry& g) { return g.bodies.size(); })
        .def("is_empty", [](const Geometry& g) { return g.bodies.empty(); });

    m.def("export_model", &exportModelPy, nb::arg("path"), nb::arg("geometry"), nb::arg("format") = std::string(),
          nb::arg("ascii_stl") = false, nb::arg("strip_slivers") = true,
          nb::arg("split_components") = false, nb::arg("split_colors") = true,
          nb::arg("svg_fill") = false,
          nb::arg("svg_fill_color") = std::string("white"), nb::arg("svg_stroke") = true,
          nb::arg("svg_stroke_color") = std::string("black"), nb::arg("svg_stroke_width") = 0.35,
          nb::arg("pdf_options") = nb::none(), nb::arg("pov_camera") = nb::none(),
          "Write `geometry` to `path`, format taken from the extension unless `format` says otherwise. "
          "Returns the warnings to surface (open shells, mesh problems, slivers removed) rather than "
          "logging them. Raises RuntimeError when there is no geometry, the format is unknown, or the "
          "file cannot be opened.\n\n"
          "`split_components` gives every disconnected piece its own object in the multi-object formats "
          "(3MF, AMF, OBJ, PLY, VRML, X3D). Off by default, matching OpenSCAD, which writes one object "
          "per colour however many pieces it is in.\n\n"
          "`split_colors` (on by default) writes one object per colour -- what a MULTI-MATERIAL print "
          "wants, each colour being something the slicer assigns to a filament. Turn it off for a "
          "single-material print: everything welds into one solid, with no seams between colour "
          "regions and no per-triangle colour it has no use for.\n\n"
          "The svg_* arguments are OpenSCAD's -O export-svg/... set and apply to .svg only. "
          "svg_stroke/svg_stroke_width also pad the page, so they are not purely cosmetic. An .svg "
          "export needs an all-2D model and raises otherwise, as OpenSCAD does.\n\n"
          "pdf_options is a dict keyed as OpenSCAD names its -O export-pdf/... settings "
          "(paper-size, orientation, show-scale, show-scale-message, show-grid, grid-size, "
          "show-filename, design-filename, fill, fill-color, stroke, stroke-color, stroke-width, "
          "add-meta-data, title, author, subject, keywords). An unknown key raises rather than "
          "being ignored. .pdf is 2D-only too, and centres the drawing on a fixed paper size.\n\n"
          "pov_camera is .pov's camera as 8 numbers -- $vpt x, y, z, $vpr x, y, z, distance, fov -- "
          "so a POV-Ray render frames what the viewport showed. None frames the model from its "
          "bounding box, as OpenSCAD does without a camera.");

    m.def("list_fonts", []() {
        nb::list out;
        oscadeval::FreetypeFontProvider provider;
        for (const oscadeval::FontFace& f : provider.listFonts()) {
            nb::dict d;
            d["family"] = f.family;
            d["style"] = f.style;
            // The exact string to put in font=. Style included only when
            // it is not the plain face: "Liberation Sans" is what you
            // write for Regular, and printing the longer form for it would
            // teach the wrong habit.
            const bool plain = f.style.empty() || f.style == "Regular";
            d["spec"] = plain ? f.family : f.family + ":style=" + f.style;
            d["path"] = f.path;
            out.append(d);
        }
        return out;
    },
          "Every font text()/textmetrics()/fontmetrics() can resolve: family, style, the exact "
          "`font=` spec that selects it, and the file it comes from (\"<bundled>\" for the "
          "faces shipped with this package). Read from the same FreeType index those functions "
          "match against, NOT from the windowing toolkit -- a system font database names faces "
          "differently, which is the whole reason a list is worth showing. Scans the system font "
          "directories, so it costs real time on a machine with many fonts.");

    m.def("export_extensions", []() { return oscadeval::exportExtensions(); },
          "The file extensions export_model understands, dot-prefixed. Read from the C++ writer table "
          "rather than restated here, so the Python side cannot drift from what can actually be written.");

    m.def("evaluate", &evaluate, nb::arg("path"), nb::arg("viewport_params"), nb::arg("manifold_cache") = nullptr,
          nb::arg("profile") = false, nb::arg("generate") = true, nb::arg("strict_commas") = false,
          nb::arg("coverage") = false, nb::arg("keep_minuend_color") = false,
          nb::arg("flat_preview_height") = oscadeval::kTopLevel2dHeight, nb::arg("cancel_signal") = nullptr,
          nb::arg("echo_fn") = nb::none(),
          "Evaluate a .scad file; return (bodies, echoes, id_to_node, csg_tree, profile_result, dyn, dyn_explicit, "
          "geometry, coverage_result).\n"
          "coverage=True records which statements, branch arms and bodies ran: coverage_result is a dict "
          "{spans, files, total}: spans is a list of dicts (origin, line, column, start, end, kind, arm, hits), "
          "one per coverable node of every file the run touched; files is one summary per origin, sorted "
          "(statements/statements_hit, branches/branches_hit, bodies/bodies_hit, spans/spans_hit and the four "
          "percent fields); total is the same over every file. None when off.\n"
          "generate=False stops after the resolve pass: the script runs and reports everything "
          "it normally would, but no Manifold geometry is built, and neither bodies nor csg_tree "
          "are populated.\n\n"
          "strict_commas=True makes a trailing comma in a call argument list or a let/for "
          "assignment list a syntax error, as OpenSCAD 2021.01 did. List literals and parameter "
          "declarations keep theirs, which 2021.01 accepted too.\n\n"
          "cancel_signal: a CancelSignal whose request(), from any thread, stops this call with "
          "EvalError('Render cancelled') -- even for a script that prints nothing.");
    m.def("parse_decls", &parseDecls, nb::arg("path"),
          "Parse a .scad file; return top-level declaration (namespace, name, start, end, line, column, origin) tuples.");
    m.def("strip_slivers", &stripSliversPy, nb::arg("verts"), nb::arg("tris"),
          "Remove zero-area faces and repair the T-joints their removal "
          "exposes. Returns (verts, tris, report).");
    m.def("offset3d", &offset3dPy, nb::arg("verts"), nb::arg("tris"), nb::arg("d"), nb::arg("mode"),
          nb::arg("segs"),
          "3D offset of one closed mesh: returns (verts, tris) as flat lists.");
    m.def("check_mesh", &checkMeshPy, nb::arg("verts"), nb::arg("tris"),
          "Diagnose a triangle mesh against the manifoldness conditions. "
          "verts is a flat [x,y,z,...] list, tris a flat index list. Returns "
          "counts per condition plus watertight/manifold/orientable/ok and a "
          "one-line summary.");
    m.def("parse_ast", &oscadbind::parseAstFromFile, nb::arg("path"), nb::arg("include_comments") = false,
          "Parse a .scad file; return the AST as a list of plain nested dicts "
          "(kind, position, plus that kind's own fields). A snapshot, not a view -- "
          "safe to keep, share across threads, and outlive the parse.");
    m.def("parse_ast_string", &oscadbind::parseAstFromString, nb::arg("code"), nb::arg("include_comments") = false,
          "As parse_ast(), but parses a source string instead of a file.");
    m.def("format_source", &oscadbind::formatSourceString, nb::arg("code"),
          nb::arg("indent") = 4, nb::arg("include_comments") = true,
          "Reformat OpenSCAD source: parse it and print the AST back out. "
          "Wraps over-long argument lists and vectors, puts a modifier's "
          "children on their own indented line, and preserves comments. "
          "Idempotent -- formatting formatted source returns it unchanged. "
          "Raises ParseError if the source does not parse.");
    m.def("debug_evaluate", &debugEvaluate, nb::arg("path"), nb::arg("viewport_params"), nb::arg("debug_hook"),
          nb::arg("error_break"), nb::arg("echo_fn"), nb::arg("manifold_cache") = nullptr,
          nb::arg("return_hook") = nb::none(), nb::arg("fast_continue_signal") = nullptr,
          nb::arg("flat_preview_height") = oscadeval::kTopLevel2dHeight,
          "Evaluate with the debugger wired in; returns (bodies, [], id_to_node, dyn, dyn_explicit). Callbacks fire under the GIL.");
}
