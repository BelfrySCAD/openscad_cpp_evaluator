#include "builtins.hpp"

#include <cstdio>

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/css_colors.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

namespace oscadeval {

// CLEAN-ROOM: to be written from the behaviour specification.
BuiltinWrapParams computeColorParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    std::optional<std::array<double, 4>> rgba;
    (void)args;

    // No colour: the child context inherits the outer one (childCtx's
    // nullopt), and generateColor passes the children through untouched.
    EvalContext childCtx = effCtx.childCtx(nullptr, rgba);
    CSGParams params;
    params["rgba"] = colorToValue(rgba);
    return BuiltinWrapParams{std::move(params), std::move(childCtx)};
}

CSGParams resolveColor(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    BuiltinWrapParams result = computeColorParams(ev, node, ctx);
    // Evaluated for the side effect of building the children's own CSGNodes
    // under the color-tagged context -- the returned bodies themselves are
    // unused here; generate reads them back via each child's own .bodies
    // and stamps `rgba` onto all of them. Mirrors _resolve_color.
    // The child block is its own scope -- see Evaluator::blockScope.
    EvalContext blockCtx = ev.blockScope(result.ctx);
    ev.evalChildren(node.children, blockCtx);
    return std::move(result.params);
}

namespace {
std::shared_ptr<const std::vector<ColoredBody>> recolorParts(const std::vector<ColoredBody>& parts,
                                                              const std::optional<std::array<float, 4>>& rgba) {
    std::vector<ColoredBody> out;
    for (ColoredBody part : parts) {
        part.color = rgba;
        out.push_back(std::move(part));
    }
    return std::make_shared<const std::vector<ColoredBody>>(std::move(out));
}
} // namespace

std::vector<ColoredBody> generateColor(Evaluator& ev, const CSGParams& params,
                                        const std::vector<std::unique_ptr<CSGNode>>& children, const oscad::ASTNode&) {
    const auto rgba = valueToColor(params.at("rgba"));
    // An unreadable colour sets none: the children keep their own.
    if (!rgba) return flattenCsgTree(children);
    std::vector<ColoredBody> result;
    for (ColoredBody b : flattenCsgTree(children)) {
        b.color = rgba;
        if (!ev.measuring()) ev.recordRunColors(b, rgba);
        // color() over a union() colours every part it was merged from
        // (see ColoredBody::mergedFrom) -- the parts' runs are the body's
        // runs, so recording once above already covers them.
        if (b.mergedFrom) b.mergedFrom = recolorParts(*b.mergedFrom, rgba);
        result.push_back(std::move(b));
    }
    return result;
}

} // namespace oscadeval
