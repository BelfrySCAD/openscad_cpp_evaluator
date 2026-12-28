#pragma once

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/dispatch.hpp"

#include <optional>

// Internal (not part of the public include/ API): prototypes for every
// builtin's resolve/generate function pair, collected here so
// registry.cpp doesn't need one #include per builtin file.
namespace oscadeval {

// Resolves a file argument (a string, or coerced via fmtValue) to an
// absolute path, relative to the *source .scad file's own directory* (not
// the process CWD) when given as a relative path. Shared by every
// file-reading builtin: import()/surface()/DXF/SVG. Defined in import.cpp.
std::string resolveFilePath(Evaluator& ev, const Value& fileArg, const oscad::ASTNode& node);

CSGParams resolveCube(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateCube(Evaluator& ev, const CSGParams& params,
                                       const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

CSGParams resolveSphere(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateSphere(Evaluator& ev, const CSGParams& params,
                                         const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

CSGParams resolveCylinder(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateCylinder(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);

CSGParams resolvePolyhedron(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generatePolyhedron(Evaluator& ev, const CSGParams& params,
                                             const std::vector<std::unique_ptr<CSGNode>>& children,
                                             const oscad::ASTNode& node);

// circle/square/polygon share one resolve/generate pair.
CSGParams resolve2d(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generate2d(Evaluator& ev, const CSGParams& params,
                                     const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// Shared return shape for computeTransformParams/computeColorParams,
// below -- the "resolve args, build params, compute a possibly-$-scoped
// child ctx" half of resolveTransform/resolveColor, split out so
// Op::PushBuiltinWrap's own runtime handler (bytecode_vm.cpp) can call it
// directly instead of going through the full resolve function (whose
// OTHER half, `ev.evalChildren(...)`, is exactly the native reentry this
// split exists to avoid). `ctx` is the input ctx unchanged unless this
// builtin's own resolution opened a new one (mirrors ResolvedCallArgs's
// own `ctx` field, call_args.hpp).
struct BuiltinWrapParams {
    CSGParams params;
    EvalContext ctx;
};

// translate/rotate/scale/mirror/multmatrix/resize share one resolve/
// generate pair (2D/3D dispatch happens per-body at generate time).
BuiltinWrapParams computeTransformParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
// resize()'s requested size and auto-scaled axes, from its stored "args".
void resizeArgs(const CallArgs& args, double ns[3], bool autoAxes[3]);
CSGParams resolveTransform(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateTransform(Evaluator& ev, const CSGParams& params,
                                            const std::vector<std::unique_ptr<CSGNode>>& children,
                                            const oscad::ASTNode& node);

BuiltinWrapParams computeColorParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveColor(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateColor(Evaluator& ev, const CSGParams& params,
                                        const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// union/difference/intersection share one resolve/generate pair.
CSGParams resolveCsg(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateCsg(Evaluator& ev, const CSGParams& params,
                                      const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// Shared by hull/minkowski/projection/linear_extrude/rotate_extrude/roof
// (topology.cpp, extrude.cpp, roof.cpp) -- defined in booleans.cpp since
// they're the same shape as union/difference/intersection's own role
// splitting/2D-merge logic.
struct RoleSplit {
    std::vector<ColoredBody> background;
    std::vector<ColoredBody> foreground; // role != Background && role != ShowOnly, and not display-only
    std::vector<ColoredBody> highlight;  // the subset of `foreground` that's role == Highlight
    std::vector<ColoredBody> showOnly;
    // Bodies with no Manifold to operate on (an open polyhedron -- see
    // ColoredBody::rawMesh). Split out for the same reason showOnly is:
    // they must survive a CSG/hull/minkowski step untouched rather than be
    // merged into it, since there is nothing to merge. Kept separate from
    // `background` because they render as ordinary geometry, not as a
    // translucent ghost.
    std::vector<ColoredBody> displayOnly;
};
RoleSplit splitByRole(const std::vector<ColoredBody>& bodies);

// polyhedron(obj) / polygon(obj): a render()-expression result -- or any
// object() carrying the same keys -- may stand in for the two separate list
// arguments, so the round trip is `polyhedron(render() { ... })` rather than
// `polyhedron(obj.vertices, obj.faces)`. Returns nullptr when `v` is not an
// object or has no such key.
inline const Value* objectFieldOrNull(const Value& v, const std::string& key) {
    const ObjectPtr* o = std::get_if<ObjectPtr>(&v);
    if (!o || !*o) return nullptr;
    return (*o)->find(key);
}
inline bool isObject(const Value& v) {
    const ObjectPtr* o = std::get_if<ObjectPtr>(&v);
    return o && *o;
}

// manifold::ToString(Manifold::Error) only exists under MANIFOLD_DEBUG --
// not enabled in this build -- so this mirrors it. Shared by import.cpp and
// primitives_3d.cpp, both of which report why a mesh wouldn't build.
std::string manifoldErrorName(manifold::Manifold::Error e);
std::optional<manifold::CrossSection> toCrossSection(const std::vector<ColoredBody>& bodies);
manifold::CrossSection closeHairlines(const manifold::CrossSection& cs);

// Merges a statement's bodies into one (3D union, else 2D union, else an
// empty Manifold) -- defined in control.cpp (intersection_for's own
// per-iteration combine step), reused by projection.cpp. Mirrors _combine.
ColoredBody combineBodies(const std::vector<ColoredBody>& bodies);

// The 3 tag modifiers -- registered in generateDispatch() only (the
// compiled modifier wrap never consults resolveDispatch).
std::vector<ColoredBody> generateHighlight(Evaluator& ev, const CSGParams& params,
                                            const std::vector<std::unique_ptr<CSGNode>>& children,
                                            const oscad::ASTNode& node);
std::vector<ColoredBody> generateBackground(Evaluator& ev, const CSGParams& params,
                                             const std::vector<std::unique_ptr<CSGNode>>& children,
                                             const oscad::ASTNode& node);
std::vector<ColoredBody> generateShowOnly(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);

// children() -- registered in resolveDispatch()/generateDispatch() under
// "children" like any other builtin, but callBuiltinModule specially splices
// its resolved subtree (see csg_resolve.cpp) rather than wrapping it in its
// own CSGNode, so generateChildren is never actually reached -- kept
// registered anyway so a lookup for "children" is never a dispatch miss.
CSGParams resolveChildren(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateChildren(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);

// render() -- a display hint; resolve just evaluates children for the tree-
// building side effect. No generate function is registered (falls to
// generateTree()'s default child-concatenation, exactly reproducing
// passthrough).
CSGParams resolveRender(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveProfileTime(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
// profile_time()'s message pieces: "12.40 ms" (or "4.7 µs" under 1 ms), and the label it names --
// the label as written (a non-string formatted like echo() would), or
// "line N" (with the file when there is one) when none was given.
std::string fmtMs(double ms);
std::string profileLabel(const Value& label, const oscad::Position& pos);

// breakpoint() -- no-op as of Phase 4 (no debugger until Phase 9); still
// evaluates/validates its optional `condition` argument for parity.
CSGParams resolveBreakpoint(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);

std::vector<ColoredBody> generateIntersectionFor(Evaluator& ev, const CSGParams& params,
                                                  const std::vector<std::unique_ptr<CSGNode>>& children,
                                                  const oscad::ASTNode& node);

// import() as a geometry statement (module context) -- STL/OBJ/OFF/3MF only
// as of Phase 5; DXF/SVG land alongside their expression-context (Region)
// counterparts in a later phase. See import_builtin.hpp for import() used
// as an expression instead.
CSGParams resolveImport(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateImport(Evaluator& ev, const CSGParams& params,
                                         const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// hull()/minkowski() -- topology.cpp. Both splice their children
// transparently like union/difference/intersection (resolve just evaluates
// them for the tree-building side effect); the real work happens in
// generate against the flattened+role-split child bodies.
CSGParams resolveHull(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateHull(Evaluator& ev, const CSGParams& params,
                                       const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// dxf_dim()/dxf_cross() -- read a dimension or a cross's centre out of a
// DXF file. Functions, not modules; dispatched from evalBuiltinFunction.
Value builtinDxfDim(Evaluator& ev, const CallArgs& args, const oscad::ASTNode& node);
Value builtinDxfCross(Evaluator& ev, const CallArgs& args, const oscad::ASTNode& node);

CSGParams resolveLevelSet(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateLevelSet(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);

CSGParams resolveMeshRepair(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateMeshRepair(Evaluator& ev, const CSGParams& params,
                                            const std::vector<std::unique_ptr<CSGNode>>& children,
                                            const oscad::ASTNode& node);
// alpha_wrap(alpha, offset) -- shrink-wrap the children (alpha_wrap.cpp).
CSGParams resolveAlphaWrap(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateAlphaWrap(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);
// export_as(name) -- names its children's object in an export (export_as.cpp).
CSGParams resolveExportAs(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateExportAs(Evaluator& ev, const CSGParams& params,
                                          const std::vector<std::unique_ptr<CSGNode>>& children,
                                          const oscad::ASTNode& node);
CSGParams resolveSimplify(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateSimplify(Evaluator& ev, const CSGParams& params,
                                           const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode& node);

CSGParams resolveMinkowskiDifference(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateMinkowskiDifference(Evaluator& ev, const CSGParams& params,
                                                      const std::vector<std::unique_ptr<CSGNode>>& children,
                                                      const oscad::ASTNode& node);

CSGParams resolveFill(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateFill(Evaluator& ev, const CSGParams& params,
                                       const std::vector<std::unique_ptr<CSGNode>>& children,
                                       const oscad::ASTNode& node);
CSGParams resolveMinkowski(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateMinkowski(Evaluator& ev, const CSGParams& params,
                                            const std::vector<std::unique_ptr<CSGNode>>& children,
                                            const oscad::ASTNode& node);

// linear_extrude()/rotate_extrude()/projection() -- extrude.cpp.
// computeXParams: the pure "resolve args, build params" half, split out
// like computeTransformParams/computeColorParams so Op::PushBuiltinWrap's
// own runtime handler can call it directly (bytecode_vm.cpp) instead of
// through the whole resolve function, whose OTHER half (evalChildren) is
// exactly the native reentry that split exists to avoid.
BuiltinWrapParams computeLinearExtrudeParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveLinearExtrude(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateLinearExtrude(Evaluator& ev, const CSGParams& params,
                                                const std::vector<std::unique_ptr<CSGNode>>& children,
                                                const oscad::ASTNode& node);

BuiltinWrapParams computeRotateExtrudeParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveRotateExtrude(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateRotateExtrude(Evaluator& ev, const CSGParams& params,
                                                const std::vector<std::unique_ptr<CSGNode>>& children,
                                                const oscad::ASTNode& node);

BuiltinWrapParams computeProjectionParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveProjection(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateProjection(Evaluator& ev, const CSGParams& params,
                                             const std::vector<std::unique_ptr<CSGNode>>& children,
                                             const oscad::ASTNode& node);

BuiltinWrapParams computeOffsetParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
CSGParams resolveOffset(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateOffset(Evaluator& ev, const CSGParams& params,
                                         const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// roof() -- roof.cpp. method="voronoi" (the default) is the Voronoi-diagram
// roof, method="straight" the straight-skeleton one.
// computeRoofParams: the params half, from already-resolved arguments;
// it warns ($fs/$fa clamping, unknown method), before the children run.
CSGParams computeRoofParams(Evaluator& ev, const CallArgs& args, EvalContext& effCtx, const oscad::Position* where);
CSGParams resolveRoof(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateRoof(Evaluator& ev, const CSGParams& params,
                                       const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// surface() -- surface.cpp.
CSGParams resolveSurface(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);
std::vector<ColoredBody> generateSurface(Evaluator& ev, const CSGParams& params,
                                          const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

// text() -- text.cpp.
// Whether a statement that produced no geometry still counts as a boolean
// operand (and so empties an intersection) -- see resolveCsg.
bool emptyStatementIsAnOperand(const oscad::ASTNode& stmt);
// The same, for a statement just evaluated: `ifTaken` is ev.lastIfTaken.
bool emptyStatementIsAnOperand(const oscad::ASTNode& stmt, bool ifTaken);

// OpenSCAD's sin_degrees/cos_degrees/tan_degrees/atan2_degrees: exact at
// multiples of 30 and 45 degrees.
double sinDeg(double x);
double cosDeg(double x);
double tanDeg(double x);
double atan2Deg(double y, double x);

// A radius/diameter argument pair: a numeric `d` beats `r`, numbers only.
// A closed solid wound inside out (negative volume) is turned right side out,
// as OpenSCAD 2026.11's Manifold backend does (upstream #7209) and its CGAL
// backend always has: booleans with an inside-out body are wrong. Warns, so
// the bad winding is still reported. `what` prefixes the warning
// ("polyhedron", "import"). Call only on a body whose Status() is NoError.
void flipIfInsideOut(Evaluator& ev, manifold::Manifold& body, manifold::MeshGL64& mesh, const char* what,
                     const oscad::Position* where);

std::optional<double> lookupRadius(Evaluator& ev, const CallArgs& args, std::optional<int> rPos,
                                   std::optional<int> dPos, const std::string& rName, const std::string& dName,
                                   const oscad::Position* where);

// "ERROR: <text>" at `where`, for input a primitive repairs and carries on with.
void emitInputError(Evaluator& ev, const std::string& text, const oscad::Position* where);

// Reads polygon() paths or polyhedron() faces (`listName`): each entry a
// list of point indices. Entries that are not lists and indices that are not
// numbers are reported as ERRORs and skipped; out-of-range indices are
// WARNINGs and skipped. Every surviving entry is returned, however short.
std::vector<std::vector<size_t>> readIndexLists(Evaluator& ev, const ValueList& lists, const std::string& listName,
                                                size_t pointCount, const oscad::Position* where);

CSGParams resolveText(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx);

// One parameter of text()/textmetrics()/fontmetrics(): undef when it is not
// given, or when it is not a `number` (else a string), which warns, naming
// `caller`. Upstream reads them in the order size, em, text, spacing, font,
// direction, language, script, halign, valign, and so warns in it.
Value textArg(Evaluator& ev, const CallArgs& args, std::optional<int> pos, const char* name, bool number,
              const char* caller, const oscad::Position* where);

// `spacing`, 1 by default.
double textSpacingArg(Evaluator& ev, const CallArgs& args, std::optional<int> pos, const char* caller,
                      const oscad::Position* where);

// The font size text()/textmetrics()/fontmetrics() draw at: `size`
// (default 10), or `em` * 72/100 when `em` is given -- upstream's
// correction for the 100/72 factor that makes `size` the cap height
// rather than the em square (openscad #4304). `size` given alongside
// `em` is ignored, with upstream's warning naming `caller`.
double textSizeArg(Evaluator& ev, const CallArgs& args, std::optional<int> sizePos, std::optional<int> emPos,
                   const char* caller, const oscad::Position* where);
std::vector<ColoredBody> generateText(Evaluator& ev, const CSGParams& params,
                                       const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode& node);

} // namespace oscadeval
