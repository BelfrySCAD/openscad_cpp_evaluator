#include "builtins.hpp"

#include "openscad_cpp_evaluator/always.hpp"

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include <functional>

namespace oscadeval {

// children()/children(N) -- see Evaluator::builtinChildren for the actual
// deferred-evaluation logic; this just resolves the call's own arguments
// and hands off. Mirrors _resolve_children_call.
CSGParams resolveChildren(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    ev.builtinChildren(args, effCtx, &node.position());
    return CSGParams{};
}

// Never actually reached (callBuiltinModule always splices "children"
// via spliceModuleChildren) but kept registered so a lookup for "children"
// is never a dispatch miss.
std::vector<ColoredBody> generateChildren(Evaluator&, const CSGParams&, const std::vector<std::unique_ptr<CSGNode>>& children,
                                           const oscad::ASTNode&) {
    return flattenCsgTree(children);
}

// render() -- a display hint; only its children matter. No generate
// function is registered for "render" (falls to generateTree()'s default
// child-concatenation, exactly reproducing passthrough). Mirrors
// _resolve_render.
CSGParams resolveRender(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    (void)args;
    // The child block is its own scope -- see Evaluator::blockScope.
    EvalContext blockCtx = ev.blockScope(effCtx);
    ev.evalChildren(node.children, blockCtx);
    return CSGParams{};
}

// breakpoint([condition]) -- unconditionally forces a debug pause (bypassing
// whatever step/breakpoint-line filtering the injected debugHook itself
// applies) unless `condition` is given and falsy. No generate function
// registered either (breakpoint() has no children to concatenate in
// practice; falls to the default). Mirrors
// _resolve_breakpoint/_builtin_breakpoint.
CSGParams resolveBreakpoint(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    const Value condition = getArg(args, 0, "condition", Value{});
    if (!std::holds_alternative<std::monostate>(condition) && !truthy(condition)) return CSGParams{};
    ev.checkDebug(node, effCtx, /*forced=*/true);
    return CSGParams{};
}

// Merges a single statement's (possibly multiple) bodies into one, for
// intersection_for's per-iteration combine step before intersecting across
// iterations. Mirrors _combine: 3D bodies union together (a lone body
// passes through unchanged, no-op union); otherwise 2D sections union;
// otherwise an empty Manifold placeholder.
ColoredBody combineBodies(const std::vector<ColoredBody>& bodies) {
    std::vector<const ColoredBody*> bodies3d;
    for (const ColoredBody& b : bodies) {
        if (b.body) bodies3d.push_back(&b);
    }
    if (!bodies3d.empty()) {
        if (bodies3d.size() == 1) return *bodies3d.front();
        manifold::Manifold merged = *bodies3d.front()->body;
        for (size_t i = 1; i < bodies3d.size(); ++i) merged = merged + *bodies3d[i]->body;
        ColoredBody cb;
        cb.body = std::move(merged);
        cb.color = bodies3d.front()->color;
        cb.knownEmpty = unionEmptyOf(bodies3d, [](const ColoredBody* b) -> const ColoredBody& { return *b; });
        return cb;
    }
    std::vector<const ColoredBody*> sections;
    // Every body has one of the two, and no caller passes none at all.
    for (const ColoredBody& b : bodies)
        if (OSCAD_ALWAYS(b.section)) sections.push_back(&b);
    if (OSCAD_NEVER(sections.empty())) {
        ColoredBody cb;
        cb.body = manifold::Manifold();
        return cb;
    }
    manifold::CrossSection cs = *sections.front()->section;
    for (size_t i = 1; i < sections.size(); ++i) cs = cs + *sections[i]->section;
    ColoredBody cb;
    cb.section = std::move(cs);
    cb.color = bodies.front().color;
    return cb;
}


std::vector<ColoredBody> generateIntersectionFor(Evaluator& ev, const CSGParams& params,
                                                  const std::vector<std::unique_ptr<CSGNode>>& children,
                                                  const oscad::ASTNode& node) {
    // The same operand rules as intersection() itself -- empty statements,
    // `%` scenery, `#` ghosts, 2D vs 3D -- over the flat statement list.
    CSGParams p = params;
    p["op"] = Value{std::string("intersection")};
    return generateCsg(ev, p, children, node);
}

} // namespace oscadeval
