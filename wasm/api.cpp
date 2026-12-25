// The JavaScript binding: bindings/module.cpp's surface, over embind.
//
// The low-level functions here are registered with a leading underscore and
// wrapped by wasm/api.js, which gives them the Python facade's shape:
// camelCase names for functions, classes and options, and every DATA shape
// (body dicts, the AST, coverage, profile, check_mesh, list_fonts) keyed
// exactly as Python's, so a consumer can read either binding's docs.
//
// Errors: nothing here lets a C++ exception reach JavaScript (it would arrive
// as an opaque WebAssembly.Exception). Each entry point catches and throws a
// JS EvalError/ParseError instead. A JS callback that throws (echo_fn, a
// debug hook) is caught on the JS side of the call, carried through the C++
// frames as JsCallbackError -- so destructors run -- and rethrown untouched.
//
// Threads: there are none. A CancelSignal or FastContinueSignal request()
// only lands when made from inside a callback this binding calls; a host
// stopping a render from outside terminates the Worker running it.

#include "openscad_cpp_evaluator/colored_body.hpp"
#include "openscad_cpp_evaluator/coverage.hpp"
#include "openscad_cpp_evaluator/csg_node.hpp"
#include "openscad_cpp_evaluator/eval_context.hpp"
#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/freetype_font_provider.hpp"
#include "openscad_cpp_evaluator/manifold_cache.hpp"
#include "openscad_cpp_evaluator/mesh_check.hpp"
#include "openscad_cpp_evaluator/offset3d.hpp"
#include "openscad_cpp_evaluator/profile.hpp"
#include "openscad_cpp_evaluator/value.hpp"
#include "openscad_cpp_parser/api.hpp"

#include <nanobind/nanobind.h> // wasm/nb_shim: ast_to_py.cpp's return types

#include <emscripten/bind.h>
#include <emscripten/val.h>

#include <atomic>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace oscadbind { // bindings/ast_to_py.cpp, built against the shim
nanobind::list parseAstFromFile(const std::string& path, bool includeComments);
nanobind::list parseAstFromString(const std::string& code, bool includeComments);
std::string formatSourceString(const std::string& code, int indentWidth, bool includeComments);
} // namespace oscadbind

using emscripten::val;
namespace oe = oscadeval;

namespace {

// ---- errors and JS callbacks ----------------------------------------------

struct JsCallbackError {};
val pendingJsError = val::undefined();

// Calls a JS function; a throw comes back as JsCallbackError, the JS value
// parked in pendingJsError until the entry point rethrows it.
template <typename... Args>
val callJs(const val& fn, Args&&... args) {
    val r = val::module_property("_guard")(fn, std::forward<Args>(args)...);
    if (!r["ok"].as<bool>()) {
        pendingJsError = r["e"];
        throw JsCallbackError{};
    }
    return r["v"];
}

// Runs `body`, turning every failure into a JS exception. ParseError for a
// syntax error, EvalError for anything else -- the classes Python raises.
// The JS error to throw once the C++ exception is fully handled -- throwing
// from inside a catch block would leak the C++ exception object.
val takePendingJsError() {
    val e = pendingJsError;
    pendingJsError = val::undefined();
    return e;
}

val jsError(const char* cls, const std::string& msg, val partialEchoes = val::undefined()) {
    val e = val::module_property(cls).new_(msg);
    if (!partialEchoes.isUndefined()) e.set("echoes", partialEchoes);
    return e;
}

// Runs `body`, turning every failure into a JS exception. ParseError for a
// syntax error, `errorClass` for anything else -- the classes Python raises.
template <typename F>
auto guarded(const char* errorClass, F&& body) -> decltype(body()) {
    val err = val::undefined();
    try {
        return body();
    } catch (const JsCallbackError&) {
        err = takePendingJsError();
    } catch (const oscad::ParseError& e) {
        err = jsError("ParseError", e.what());
    } catch (const std::exception& e) {
        err = jsError(errorClass, e.what());
    }
    err.throw_();
}

// ---- values ----------------------------------------------------------------

template <typename T>
val typedArray(const std::vector<T>& v) {
    return val(emscripten::typed_memory_view(v.size(), v.data())).call<val>("slice");
}

template <typename T>
std::vector<T> vecFromJs(const val& a) {
    return emscripten::convertJSArrayToNumberVector<T>(a);
}

val valueToJs(const oe::Value& v) {
    if (std::holds_alternative<std::monostate>(v)) return val::null();
    if (const bool* b = std::get_if<bool>(&v)) return val(*b);
    if (const double* d = std::get_if<double>(&v)) return val(*d);
    if (const oe::SharedString* s = std::get_if<oe::SharedString>(&v)) return val(std::string(*s));
    if (const oe::ListPtr* lp = std::get_if<oe::ListPtr>(&v)) {
        val out = val::array();
        if (*lp)
            for (const oe::Value& item : (*lp)->items) out.call<void>("push", valueToJs(item));
        return out;
    }
    if (const oe::ObjectPtr* op = std::get_if<oe::ObjectPtr>(&v)) {
        val out = val::module_property("OscObject").new_();
        if (*op)
            for (const auto& [k, item] : (*op)->items) out.call<void>("set", std::string(k), valueToJs(item));
        return out;
    }
    // Ranges and function literals: their OpenSCAD text, as Python's _ScadValue.
    return val::module_property("ScadValue").new_(oe::fmtValue(v));
}

oe::Value jsToValue(const val& v) {
    const std::string t = v.typeOf().as<std::string>();
    if (t == "boolean") return oe::Value{v.as<bool>()};
    if (t == "number") return oe::Value{v.as<double>()};
    if (t == "string") return oe::Value{v.as<std::string>()};
    if (val::global("Array").call<bool>("isArray", v) || val::global("ArrayBuffer").call<bool>("isView", v)) {
        std::vector<oe::Value> items;
        const int n = v["length"].as<int>();
        for (int i = 0; i < n; ++i) items.push_back(jsToValue(v[i]));
        return oe::Value{oe::ListPtr(oe::makeList(std::move(items)))};
    }
    return oe::Value{};
}

std::unordered_map<std::string, oe::Value> toViewportParams(const val& obj) {
    std::unordered_map<std::string, oe::Value> out;
    if (obj.isUndefined() || obj.isNull()) return out;
    val keys = val::global("Object").call<val>("keys", obj);
    for (int i = 0, n = keys["length"].as<int>(); i < n; ++i) {
        const std::string k = keys[i].as<std::string>();
        out.emplace(k, jsToValue(obj[k]));
    }
    return out;
}

val position(int line, int column, const std::string& origin, int start, int end) {
    val p = val::object();
    p.set("line", line);
    p.set("column", column);
    p.set("origin", origin);
    p.set("start_offset", start);
    p.set("end_offset", end);
    return p;
}

val posToJs(const oscad::Position* p) {
    return p ? position(p->line, p->column, p->origin, p->start_offset, p->end_offset) : val::null();
}

const char* roleName(oe::BodyRole r) {
    switch (r) {
    case oe::BodyRole::Highlight: return "highlight";
    case oe::BodyRole::Background: return "background";
    case oe::BodyRole::ShowOnly: return "show_only";
    case oe::BodyRole::HighlightGhost: return "highlight_ghost";
    default: return "normal";
    }
}

// ---- bodies ----------------------------------------------------------------

// module.cpp's bodyToDict, flat typed arrays in place of shaped numpy ones.
val bodyToJs(oe::ColoredBody& cb) {
    const manifold::MeshGL mesh = cb.isDisplayOnly() ? *cb.rawMesh : cb.body->GetMeshGL();
    const size_t numTri = mesh.triVerts.size() / 3;
    val d = val::object();
    d.set("vert_properties", typedArray(mesh.vertProperties));
    d.set("tri_verts", typedArray(mesh.triVerts));
    d.set("run_original_id", typedArray(mesh.runOriginalID));
    d.set("run_index", typedArray(mesh.runIndex));
    d.set("num_prop", int(mesh.numProp));
    d.set("flat_preview", cb.flatPreview);
    d.set("role", std::string(roleName(cb.role)));
    if (cb.color) {
        val c = val::array();
        for (float x : *cb.color) c.call<void>("push", x);
        d.set("color", c);
    } else {
        d.set("color", val::null());
    }
    if (cb.triColors && cb.triColors->size() != numTri) cb.triColors.reset(); // see module.cpp
    if (cb.triColors) {
        std::vector<float> flat;
        flat.reserve(numTri * 4);
        for (const auto& rgba : *cb.triColors) flat.insert(flat.end(), rgba.begin(), rgba.end());
        d.set("tri_colors", typedArray(flat));
    } else {
        d.set("tri_colors", val::null());
    }
    return d;
}

val bodiesToJs(std::vector<oe::ColoredBody>& bodies) {
    val out = val::array();
    for (oe::ColoredBody& cb : bodies) {
        if (!cb.isDisplayOnly() && (!cb.body || cb.body->IsEmpty())) continue;
        out.call<void>("push", bodyToJs(cb));
    }
    return out;
}

// originalID -> {name, position, call_sites, call_site}: Python's id_to_node.
val idToNode(const oe::Evaluator& ev) {
    val out = val::global("Map").new_();
    for (const auto& [id, node] : ev.idToNode) {
        const oscad::Position& p = node->position();
        val chain = val::array();
        auto found = ev.idToCallChain.find(id);
        uint32_t idx = found == ev.idToCallChain.end() ? oe::Evaluator::kNoCallChain : found->second;
        while (idx != oe::Evaluator::kNoCallChain && idx < ev.callChains_.size()) {
            const auto& e = ev.callChains_[idx];
            if (e.site) {
                val f = posToJs(e.site);
                f.set("is_module", e.isModule);
                chain.call<void>("push", f);
            }
            idx = e.parent;
        }
        val n = val::object();
        n.set("name", val::null());
        n.set("position", position(p.line, p.column, p.origin, p.start_offset, p.end_offset));
        n.set("call_sites", chain);
        n.set("call_site", chain["length"].as<int>() ? chain[0] : val::null());
        out.call<void>("set", id, n);
    }
    return out;
}

val csgNodeToJs(const oe::CSGNode& node) {
    val params = val::object();
    for (const auto& [k, v] : node.params) params.set(std::string(k), valueToJs(v));
    val children = val::array();
    for (const auto& c : node.children) children.call<void>("push", csgNodeToJs(*c));
    val n = val::object();
    n.set("kind", node.kind);
    n.set("params", params);
    n.set("bodies", val::array()); // always empty, as in Python since v1.17.0
    n.set("is_builtin", node.isBuiltin);
    n.set("children", children);
    return n;
}

val profileToJs(const std::optional<oe::ProfileResult>& pr) {
    if (!pr) return val::null();
    val sites = val::array();
    for (const oe::CallSiteProfile& s : pr->callSites) {
        val d = val::object();
        d.set("kind", s.kind);
        d.set("name", s.name);
        d.set("caller_name", s.callerName);
        d.set("call_origin", s.callOrigin);
        d.set("call_line", s.callLine);
        d.set("call_column", s.callColumn);
        d.set("decl_origin", s.declOrigin);
        d.set("decl_line", s.declLine);
        d.set("call_count", s.callCount);
        d.set("self_time", s.selfTime);
        d.set("cumulative_time", s.cumulativeTime);
        sites.call<void>("push", d);
    }
    val paths = val::array();
    for (const oe::ProfilePathNode& n : pr->paths) {
        val kids = val::array();
        for (int c : n.children) kids.call<void>("push", c);
        val d = val::object();
        d.set("parent", n.parent);
        d.set("children", kids);
        d.set("kind", n.kind);
        d.set("name", n.name);
        d.set("call_origin", n.callOrigin);
        d.set("call_line", n.callLine);
        d.set("call_column", n.callColumn);
        d.set("decl_origin", n.declOrigin);
        d.set("decl_line", n.declLine);
        d.set("call_count", n.callCount);
        d.set("self_time", n.selfTime);
        d.set("cumulative_time", n.cumulativeTime);
        paths.call<void>("push", d);
    }
    val r = val::object();
    r.set("call_sites", sites);
    r.set("resolve_time", pr->resolveTime);
    r.set("generate_time", pr->generateTime);
    r.set("total_time", pr->totalTime);
    r.set("unattributed_time", pr->unattributedTime);
    r.set("paths", paths);
    return r;
}

val coverageFileToJs(const oe::CoverageFileSummary& f) {
    val d = val::object();
    d.set("origin", f.origin);
    d.set("statements", f.statements);
    d.set("statements_hit", f.statements_hit);
    d.set("branches", f.branches);
    d.set("branches_hit", f.branches_hit);
    d.set("bodies", f.bodies);
    d.set("bodies_hit", f.bodies_hit);
    d.set("spans", f.spans);
    d.set("spans_hit", f.spans_hit);
    d.set("percent", f.percent());
    d.set("statement_percent", f.statement_percent());
    d.set("branch_percent", f.branch_percent());
    d.set("body_percent", f.body_percent());
    return d;
}

val coverageToJs(const std::optional<oe::CoverageResult>& cr) {
    if (!cr) return val::null();
    val files = val::array();
    for (const auto& f : cr->files) files.call<void>("push", coverageFileToJs(f));
    val spans = val::array();
    for (const oe::CoverageSpan& s : cr->spans) {
        val d = val::object();
        d.set("origin", s.origin);
        d.set("line", s.line);
        d.set("column", s.column);
        d.set("start", s.start_offset);
        d.set("end", s.end_offset);
        d.set("kind", std::string(oe::coverageKindName(s.kind)));
        d.set("arm", s.arm);
        d.set("hits", s.hits);
        spans.call<void>("push", d);
    }
    val r = val::object();
    r.set("spans", spans);
    r.set("files", files);
    r.set("total", coverageFileToJs(cr->total));
    return r;
}

void setDynState(val& out, const oe::EvalContext& ctx) {
    val dyn = val::object();
    for (const auto& [name, v] : ctx.dyn.items()) dyn.set(std::string(name), valueToJs(v));
    val explicitNames = val::global("Set").new_();
    for (const auto& [name, isExplicit] : ctx.dynExplicit.items())
        if (isExplicit) explicitNames.call<void>("add", std::string(name));
    out.set("dyn", dyn);
    out.set("dyn_explicit", explicitNames);
}

// ---- handles ---------------------------------------------------------------

class CancelSignal {
public:
    void request() { flag_->store(true); }
    std::shared_ptr<std::atomic<bool>> flag_ = std::make_shared<std::atomic<bool>>(false);
};

class FastContinueSignal {
public:
    void request() { flag_->store(true); }
    std::shared_ptr<std::atomic<bool>> flag_ = std::make_shared<std::atomic<bool>>(false);
};

// The evaluated bodies, kept on the C++ side for export (see module.cpp).
struct Geometry {
    std::vector<oe::ColoredBody> bodies;
    std::vector<std::unique_ptr<oe::CSGNode>> csgTree;   // what .csg is written from
    size_t size() const { return bodies.size(); }
    bool isEmpty() const { return bodies.empty(); }
};

// ---- evaluate --------------------------------------------------------------

// opts: {viewportParams, manifoldCache, profile, generate, strictCommas,
// coverage, keepMinuendColor, flatPreviewHeight, cancelSignal, echoFn}.
// Returns {bodies, echoes, id_to_node, csg_tree, profile_result, dyn,
// dyn_explicit, geometry, coverage_result}. echoFn gets each message as it
// happens; without one they come back in `echoes`.
val evaluate(const std::string& path, val opts) {
    auto opt = [&opts](const char* k) { return opts[k]; };
    auto flag = [&opt](const char* k, bool dflt) {
        val v = opt(k);
        return v.isUndefined() || v.isNull() ? dflt : v.as<bool>();
    };
    const auto vp = toViewportParams(opt("viewportParams"));
    std::shared_ptr<oe::ManifoldCache> cache;
    if (!opt("manifoldCache").isUndefined() && !opt("manifoldCache").isNull())
        cache = opt("manifoldCache").as<std::shared_ptr<oe::ManifoldCache>>();
    CancelSignal* cancel = nullptr;
    if (!opt("cancelSignal").isUndefined() && !opt("cancelSignal").isNull())
        cancel = opt("cancelSignal").as<CancelSignal*>(emscripten::allow_raw_pointers());
    const double flatHeight =
        opt("flatPreviewHeight").isUndefined() ? oe::kTopLevel2dHeight : opt("flatPreviewHeight").as<double>();
    const val echoFn = opt("echoFn");
    const bool live = !echoFn.isUndefined() && !echoFn.isNull();
    const bool generate = flag("generate", true);

    val echoes = val::array();
    val err = val::undefined();
    auto logFn = [&](const std::string& m) {
        if (live) callJs(echoFn, m);
        else echoes.call<void>("push", m);
    };
    try {
        std::optional<oscad::StrictCommaScope> strict;
        if (flag("strictCommas", false)) strict.emplace();
        oscad::ParsedProgram program = oscad::getProgramFromFile(path);
        oe::ResolvedUseScopes used = oe::resolveUseScopes(program.nodes, path, logFn);
        oe::Evaluator ev(logFn, nullptr, cache, oe::DebugHooks{}, flag("profile", false), flag("coverage", false));
        ev.keepMinuendColor = flag("keepMinuendColor", false);
        if (cancel) ev.setCancelFlag(cancel->flag_);
        ev.setUsedFileGlobals(used.usedFileGlobals);
        oe::EvalContext ctx = oe::EvalContext::makeRoot(used.rootScope.get());
        std::vector<oe::ColoredBody> raw = ev.evaluate(used.processedNodes, ctx, vp, generate);
        std::vector<oe::ColoredBody> bodies = oe::toRenderableBodies(raw, flatHeight);
        auto geom = std::make_shared<Geometry>();
        geom->bodies = flatHeight == oe::kTopLevel2dHeight ? bodies : oe::toRenderableBodies(raw);

        val out = val::object();
        out.set("bodies", bodiesToJs(bodies));
        out.set("echoes", echoes);
        out.set("id_to_node", idToNode(ev));
        val tree = val::array();
        if (generate)
            for (const auto& n : ev.csgTree) tree.call<void>("push", csgNodeToJs(*n));
        oe::trimCsgTree(ev.csgTree);
        geom->csgTree = std::move(ev.csgTree);
        out.set("csg_tree", tree);
        out.set("profile_result", profileToJs(ev.profileResult));
        setDynState(out, ctx);
        out.set("geometry", geom);
        out.set("coverage_result", coverageToJs(ev.coverageResult));
        return out;
    } catch (const JsCallbackError&) {
        err = takePendingJsError(); // the caller gets its own exception back, as in Python
    } catch (const std::exception& e) {
        // What the script printed before failing rides on the error, as
        // Python's args[1] does.
        err = jsError("EvalError", e.what(), echoes);
    }
    err.throw_();
}

// ---- debugger --------------------------------------------------------------

// Everything a debug hook may call back into, valid only during that hook
// call: Python passes these as keyword callables; api.js turns this object's
// methods into the same named functions.
struct DebugStop {
    const std::vector<oe::CallStackFrame>* callStack = nullptr;
    const oe::DebugFramesFn* getFrame = nullptr;
    oe::Evaluator* ev = nullptr;

    static val frameToJs(const oe::DebugFrame& f) {
        val local = val::object(), outer = val::object(), dyn = val::global("Set").new_();
        for (const auto& [k, v] : f.localScope) local.set(std::string(k), valueToJs(v));
        for (const auto& [k, v] : f.outerScope) outer.set(std::string(k), valueToJs(v));
        for (const std::string& n : f.dynNames) dyn.call<void>("add", n);
        val d = val::object();
        d.set("local_scope", local);
        d.set("outer_scope", outer);
        d.set("dyn_names", dyn);
        return d;
    }

    static val callStackToJs(const std::vector<oe::CallStackFrame>& cs) {
        val out = val::array();
        for (const oe::CallStackFrame& f : cs) {
            val e = val::array();
            e.call<void>("push", std::string(f.kind == oe::CallStackFrame::Kind::Module ? "module" : "function"));
            e.call<void>("push", f.name);
            e.call<void>("push", posToJs(f.callPosition));
            e.call<void>("push", posToJs(f.declPosition));
            out.call<void>("push", e);
        }
        return out;
    }

    val allFrames() const {
        val out = val::array();
        for (const oe::DebugFrame& f : (*getFrame)()) out.call<void>("push", frameToJs(f));
        return out;
    }

    // [[last_locals, all_frame_locals], call_stack], as Python's get_frames().
    val getFrames() const {
        std::vector<oe::DebugFrame> frames = (*getFrame)();
        val all = val::array();
        for (const oe::DebugFrame& f : frames) all.call<void>("push", frameToJs(f));
        val last = val::object();
        if (!frames.empty()) {
            const oe::DebugFrame& f0 = frames.front();
            std::set<std::string> editable(f0.dynNames.begin(), f0.dynNames.end());
            for (const auto& [k, v] : f0.localScope)
                if (editable.count(std::string(k))) last.set(std::string(k), valueToJs(v));
        }
        val pair = val::array();
        pair.call<void>("push", last);
        pair.call<void>("push", all);
        val out = val::array();
        out.call<void>("push", pair);
        out.call<void>("push", callStackToJs(*callStack));
        return out;
    }

    val generatePartial() const {
        return guarded("EvalError", [&] {
            std::vector<oe::ColoredBody> bodies = ev->generatePartialTree();
            return bodiesToJs(bodies);
        });
    }

    val getChildrenPositions() const {
        const auto& positions = ev->lastChildrenPositions();
        if (!positions) return val::null();
        val out = val::array();
        for (const auto& [origin, line] : *positions) {
            val e = val::array();
            e.call<void>("push", origin);
            e.call<void>("push", line);
            out.call<void>("push", e);
        }
        return out;
    }

    // breakpoints: null, or {origin: [line, ...]} (arrays or Sets).
    void setFastContinue(val breakpoints, bool hookSkippable, val stepDepth) const {
        const std::optional<int> depth =
            stepDepth.isUndefined() || stepDepth.isNull() ? std::nullopt : std::optional<int>(stepDepth.as<int>());
        if (breakpoints.isUndefined() || breakpoints.isNull()) {
            ev->setFastContinueBreakpoints(std::nullopt, hookSkippable, depth);
            return;
        }
        std::unordered_map<std::string, std::set<int>> bp;
        val keys = val::global("Object").call<val>("keys", breakpoints);
        for (int i = 0, n = keys["length"].as<int>(); i < n; ++i) {
            const std::string k = keys[i].as<std::string>();
            val lines = val::global("Array").call<val>("from", breakpoints[k]);
            std::set<int> s;
            for (int j = 0, m = lines["length"].as<int>(); j < m; ++j) s.insert(lines[j].as<int>());
            bp.emplace(k, std::move(s));
        }
        ev->setFastContinueBreakpoints(std::move(bp), hookSkippable, depth);
    }
};

// opts: {viewportParams, debugHook, errorBreak, echoFn, manifoldCache,
// returnHook, fastContinueSignal, flatPreviewHeight}. Returns {bodies,
// echoes: [], id_to_node, dyn, dyn_explicit}. Hooks run synchronously; to
// pause, a hook blocks (Atomics.wait in a Worker) until the host answers.
val debugEvaluate(const std::string& path, val opts) {
    const auto vp = toViewportParams(opts["viewportParams"]);
    const val debugHook = opts["debugHook"], errorBreak = opts["errorBreak"], echoFn = opts["echoFn"],
              returnHook = opts["returnHook"];
    std::shared_ptr<oe::ManifoldCache> cache;
    if (!opts["manifoldCache"].isUndefined() && !opts["manifoldCache"].isNull())
        cache = opts["manifoldCache"].as<std::shared_ptr<oe::ManifoldCache>>();
    FastContinueSignal* fc = nullptr;
    if (!opts["fastContinueSignal"].isUndefined() && !opts["fastContinueSignal"].isNull())
        fc = opts["fastContinueSignal"].as<FastContinueSignal*>(emscripten::allow_raw_pointers());
    const double flatHeight =
        opts["flatPreviewHeight"].isUndefined() ? oe::kTopLevel2dHeight : opts["flatPreviewHeight"].as<double>();
    auto present = [](const val& v) { return !v.isUndefined() && !v.isNull(); };

    return guarded("EvalError", [&] {
        auto echo = [&](const std::string& m) {
            if (present(echoFn)) callJs(echoFn, m);
        };
        oe::Evaluator* evPtr = nullptr;
        oe::DebugHooks hooks;
        hooks.debugHook = [&](int line, int depth, bool forced, bool exprLevel, const std::string& origin,
                              const std::vector<oe::CallStackFrame>& cs,
                              const oe::DebugFramesFn& gf) -> oe::DebugAction {
            DebugStop stop{&cs, &gf, evPtr};
            val r = callJs(val::module_property("_callDebugHook"), debugHook, val(&stop, emscripten::allow_raw_pointers()),
                           line, depth, forced, exprLevel, origin);
            oe::DebugAction action;
            action.stop = r[0].as<std::string>() == "stop";
            val mods = r[1];
            if (present(mods)) {
                val keys = val::global("Object").call<val>("keys", mods);
                for (int i = 0, n = keys["length"].as<int>(); i < n; ++i) {
                    const std::string k = keys[i].as<std::string>();
                    action.mods[k] = jsToValue(mods[k]);
                }
            }
            return action;
        };
        hooks.errorBreak = [&](int line, const std::string& header, const std::string& origin,
                               const std::vector<oe::CallStackFrame>& cs, const oe::DebugFramesFn& gf) {
            if (!present(errorBreak)) return;
            DebugStop stop{&cs, &gf, evPtr};
            callJs(val::module_property("_callErrorBreak"), errorBreak, val(&stop, emscripten::allow_raw_pointers()),
                   line, header, origin);
        };
        if (present(returnHook)) {
            hooks.returnHook = [&](const std::string& name, const oe::Value& result, int depth) {
                callJs(returnHook, name, valueToJs(result), depth);
            };
        }
        oscad::ParsedProgram program = oscad::getProgramFromFile(path);
        oe::ResolvedUseScopes used = oe::resolveUseScopes(program.nodes, path, echo);
        oe::Evaluator ev(echo, nullptr, cache, hooks, false);
        evPtr = &ev;
        if (fc) ev.setFastContinueInterruptFlag(fc->flag_);
        ev.setUsedFileGlobals(used.usedFileGlobals);
        oe::EvalContext ctx = oe::EvalContext::makeRoot(used.rootScope.get());
        std::vector<oe::ColoredBody> bodies = oe::toRenderableBodies(ev.evaluate(used.processedNodes, ctx, vp), flatHeight);
        val out = val::object();
        out.set("bodies", bodiesToJs(bodies));
        out.set("echoes", val::array());
        out.set("id_to_node", idToNode(ev));
        setDynState(out, ctx);
        return out;
    });
}

// ---- the rest of module.cpp's functions ------------------------------------

void applyPdfOptions(const val& d, oe::ExportPdfOptions& pdf) {
    val keys = val::global("Object").call<val>("keys", d);
    for (int i = 0, n = keys["length"].as<int>(); i < n; ++i) {
        const std::string key = keys[i].as<std::string>();
        const val v = d[key];
        if (key == "paper-size") {
            const std::string name = v.as<std::string>();
            if (!oe::paperFromName(name, pdf.paper))
                throw std::runtime_error("unknown paper-size '" + name + "' (a6, a5, a4, a3, letter, legal, tabloid)");
        } else if (key == "orientation") {
            const std::string name = v.as<std::string>();
            if (!oe::orientationFromName(name, pdf.orientation))
                throw std::runtime_error("unknown orientation '" + name + "' (portrait, landscape, auto)");
        } else if (key == "show-scale") pdf.showScale = v.as<bool>();
        else if (key == "show-scale-message") pdf.showScaleMsg = v.as<bool>();
        else if (key == "show-grid") pdf.showGrid = v.as<bool>();
        else if (key == "grid-size") pdf.gridSize = v.as<double>();
        else if (key == "show-filename") pdf.showFilename = v.as<bool>();
        else if (key == "design-filename") pdf.designFilename = v.as<std::string>();
        else if (key == "fill") pdf.fill = v.as<bool>();
        else if (key == "fill-color") pdf.fillColor = v.as<std::string>();
        else if (key == "stroke") pdf.stroke = v.as<bool>();
        else if (key == "stroke-color") pdf.strokeColor = v.as<std::string>();
        else if (key == "stroke-width") pdf.strokeWidth = v.as<double>();
        else if (key == "add-meta-data") pdf.addMetaData = v.as<bool>();
        else if (key == "title") pdf.metaTitle = v.as<std::string>();
        else if (key == "author") pdf.metaAuthor = v.as<std::string>();
        else if (key == "subject") pdf.metaSubject = v.as<std::string>();
        else if (key == "keywords") pdf.metaKeywords = v.as<std::string>();
        else throw std::runtime_error("unknown pdf option '" + key + "'");
    }
}

// opts: {format, asciiStl, stripSlivers, splitComponents, splitColors,
// svgFill, svgFillColor, svgStroke, svgStrokeColor, svgStrokeWidth,
// pdfOptions, povCamera}, defaults as Python's export_model.
val exportModel(const std::string& path, const Geometry& geom, val opts) {
    return guarded("EvalError", [&] {
        auto get = [&opts](const char* k) { return opts[k]; };
        auto has = [&get](const char* k) { return !get(k).isUndefined() && !get(k).isNull(); };
        oe::ExportOptions o;
        if (has("format")) o.format = get("format").as<std::string>();
        o.asciiStl = has("asciiStl") && get("asciiStl").as<bool>();
        o.stripSlivers = !has("stripSlivers") || get("stripSlivers").as<bool>();
        o.splitComponents = has("splitComponents") && get("splitComponents").as<bool>();
        o.splitColors = !has("splitColors") || get("splitColors").as<bool>();
        o.svg.fill = has("svgFill") && get("svgFill").as<bool>();
        o.svg.fillColor = has("svgFillColor") ? get("svgFillColor").as<std::string>() : "white";
        o.svg.stroke = !has("svgStroke") || get("svgStroke").as<bool>();
        o.svg.strokeColor = has("svgStrokeColor") ? get("svgStrokeColor").as<std::string>() : "black";
        o.svg.strokeWidth = has("svgStrokeWidth") ? get("svgStrokeWidth").as<double>() : 0.35;
        if (has("pdfOptions")) applyPdfOptions(get("pdfOptions"), o.pdf);
        if (has("povCamera")) {
            const std::vector<double> c = vecFromJs<double>(get("povCamera"));
            if (c.size() != 8)
                throw std::runtime_error("pov_camera takes 8 numbers: $vpt x, y, z, $vpr x, y, z, distance, fov");
            oe::ExportPovCamera cam;
            for (int k = 0; k < 3; ++k) {
                cam.vpt[k] = c[k];
                cam.vpr[k] = c[3 + k];
            }
            cam.distance = c[6];
            cam.fov = c[7];
            o.pov.camera = cam;
        }
        o.csgTree = &geom.csgTree;
        val out = val::array();
        for (const std::string& w : oe::exportModel(path, geom.bodies, o)) out.call<void>("push", w);
        return out;
    });
}

val listFonts() {
    return guarded("EvalError", [] {
        val out = val::array();
        oe::FreetypeFontProvider provider;
        for (const oe::FontFace& f : provider.listFonts()) {
            const bool plain = f.style.empty() || f.style == "Regular";
            val d = val::object();
            d.set("family", f.family);
            d.set("style", f.style);
            d.set("spec", plain ? f.family : f.family + ":style=" + f.style);
            d.set("path", f.path);
            out.call<void>("push", d);
        }
        return out;
    });
}

val exportExtensions() {
    val out = val::array();
    for (const std::string& e : oe::exportExtensions()) out.call<void>("push", e);
    return out;
}

manifold::MeshGL meshFromJs(const val& verts, const val& tris) {
    manifold::MeshGL m;
    m.numProp = 3;
    m.vertProperties = vecFromJs<float>(verts);
    m.triVerts = vecFromJs<uint32_t>(tris);
    return m;
}

val checkMesh(val verts, val tris) {
    return guarded("EvalError", [&] {
        const oe::MeshDiagnosis d = oe::checkMesh(meshFromJs(verts, tris));
        val out = val::object();
        out.set("boundary_edges", d.boundaryEdges);
        out.set("non_manifold_edges", d.nonManifoldEdges);
        out.set("pinched_vertices", d.pinchedVertices);
        out.set("inconsistent_edges", d.inconsistentEdges);
        out.set("degenerate_faces", d.degenerateFaces);
        out.set("duplicate_faces", d.duplicateFaces);
        out.set("unwelded_vertices", d.unweldedVertices);
        out.set("watertight", d.watertight());
        out.set("manifold", d.manifold());
        out.set("orientable", d.orientable());
        out.set("ok", d.ok());
        out.set("summary", d.summary());
        return out;
    });
}

// [verts, tris, report], as Python's tuple.
val stripSlivers(val verts, val tris) {
    return guarded("EvalError", [&] {
        oe::SliverStripReport r;
        const manifold::MeshGL m = oe::stripSlivers(meshFromJs(verts, tris), r);
        val rep = val::object();
        rep.set("removed", r.removed);
        rep.set("restitched", r.restitched);
        rep.set("needles", r.needles);
        rep.set("left_behind", r.leftBehind);
        rep.set("passes", r.passes);
        val out = val::array();
        out.call<void>("push", typedArray(m.vertProperties));
        out.call<void>("push", typedArray(m.triVerts));
        out.call<void>("push", rep);
        return out;
    });
}

// offset() on one closed mesh, in double precision: [verts, tris] as flat
// arrays. mode "r", "delta" or "chamfer". Python's _offset3d test hook.
val offset3d(val verts, val tris, double d, const std::string& mode, int segs) {
    return guarded("EvalError", [&] {
        manifold::MeshGL64 m;
        m.numProp = 3;
        m.vertProperties = vecFromJs<double>(verts);
        for (double t : vecFromJs<double>(tris)) m.triVerts.push_back(uint64_t(t));
        const oe::Offset3DMode md = mode == "r"         ? oe::Offset3DMode::Round
                                    : mode == "chamfer" ? oe::Offset3DMode::Chamfer
                                                        : oe::Offset3DMode::Delta;
        const manifold::MeshGL64 o = oe::offset3d(manifold::Manifold(m), d, md, segs).GetMeshGL64();
        std::vector<double> ov;
        for (size_t i = 0; i < o.NumVert(); ++i)
            for (size_t k = 0; k < 3; ++k) ov.push_back(o.vertProperties[i * o.numProp + k]);
        std::vector<double> ot(o.triVerts.begin(), o.triVerts.end()); // no BigInt in the result
        val out = val::array();
        out.call<void>("push", typedArray(ov));
        out.call<void>("push", typedArray(ot));
        return out;
    });
}

// [namespace, name, start, end, line, column, origin] per top-level declaration.
val parseDecls(const std::string& path) {
    return guarded("ParseError", [&] {
        oscad::ParsedProgram program = oscad::getProgramFromFile(path);
        oe::ResolvedUseScopes used = oe::resolveUseScopes(program.nodes, path, [](const std::string&) {});
        val out = val::array();
        for (const oscad::ASTNode* n : used.processedNodes) {
            const char* ns = nullptr;
            std::string name;
            switch (n->kind()) {
            case oscad::NodeKind::Assignment:
                ns = "variable";
                name = static_cast<const oscad::Assignment&>(*n).name->name;
                break;
            case oscad::NodeKind::FunctionDeclaration:
                ns = "function";
                name = static_cast<const oscad::FunctionDeclaration&>(*n).name->name;
                break;
            case oscad::NodeKind::ModuleDeclaration:
                ns = "module";
                name = static_cast<const oscad::ModuleDeclaration&>(*n).name->name;
                break;
            default:
                continue;
            }
            const oscad::Position& p = n->position();
            val d = val::array();
            d.call<void>("push", std::string(ns));
            d.call<void>("push", name);
            d.call<void>("push", p.start_offset);
            d.call<void>("push", p.end_offset);
            d.call<void>("push", p.line);
            d.call<void>("push", p.column);
            d.call<void>("push", p.origin);
            out.call<void>("push", d);
        }
        return out;
    });
}

val parseAst(const std::string& path, bool includeComments) {
    return guarded("ParseError", [&] { return oscadbind::parseAstFromFile(path, includeComments).v; });
}

val parseAstString(const std::string& code, bool includeComments) {
    return guarded("ParseError", [&] { return oscadbind::parseAstFromString(code, includeComments).v; });
}

std::string formatSource(const std::string& code, int indent, bool includeComments) {
    return guarded("ParseError", [&] { return oscadbind::formatSourceString(code, indent, includeComments); });
}

} // namespace

EMSCRIPTEN_BINDINGS(openscad_cpp_evaluator) {
    using namespace emscripten;
    class_<oe::ManifoldCache>("ManifoldCache")
        .smart_ptr_constructor("ManifoldCache", &std::make_shared<oe::ManifoldCache, unsigned>)
        // keepRenders defaults to 0 (unbounded), as Python's keep_renders=0.
        .constructor(optional_override([] { return std::make_shared<oe::ManifoldCache>(0u); }))
        .function("clear", &oe::ManifoldCache::clear)
        .function("size", &oe::ManifoldCache::size);
    class_<CancelSignal>("CancelSignal").constructor<>().function("request", &CancelSignal::request);
    class_<FastContinueSignal>("FastContinueSignal").constructor<>().function("request", &FastContinueSignal::request);
    class_<Geometry>("Geometry")
        .smart_ptr<std::shared_ptr<Geometry>>("Geometry")
        .function("size", &Geometry::size)
        .function("isEmpty", &Geometry::isEmpty);
    class_<DebugStop>("DebugStop")
        .function("getFrames", &DebugStop::getFrames)
        .function("allFrames", &DebugStop::allFrames)
        .function("callStack", optional_override([](const DebugStop& s) { return DebugStop::callStackToJs(*s.callStack); }))
        .function("generatePartial", &DebugStop::generatePartial)
        .function("getChildrenPositions", &DebugStop::getChildrenPositions)
        .function("setFastContinue", &DebugStop::setFastContinue);

    function("_evaluate", &evaluate);
    function("_debugEvaluate", &debugEvaluate);
    function("_exportModel", &exportModel);
    function("listFonts", &listFonts);
    function("exportExtensions", &exportExtensions);
    function("_checkMesh", &checkMesh);
    function("_stripSlivers", &stripSlivers);
    function("_offset3dImpl", &offset3d);
    function("_parseDecls", &parseDecls);
    function("_parseAst", &parseAst);
    function("_parseAstString", &parseAstString);
    function("_formatSource", &formatSource);
}
