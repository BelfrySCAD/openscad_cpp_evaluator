#include "builtins.hpp"

#include <algorithm>
#include <charconv>

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/css_colors.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

namespace oscadeval {

BuiltinWrapParams computeColorParams(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    const auto checkRange = [&](const char* what, double v) {
        if (!(v < 0.0 || v > 1.0)) return;
        char shown[64];
        const auto end = std::to_chars(shown, shown + sizeof shown, static_cast<float>(v), std::chars_format::fixed, 1);
        ev.warn(std::string("color() expects ") + what + " between 0.0 and 1.0. Value of " +
                    std::string(shown, end.ptr) + " is out of range",
                &node.position());
    };

    std::optional<std::array<double, 4>> rgba;
    const Value c = getArg(args, 0, "c");
    if (const SharedString* name = std::get_if<SharedString>(&c)) {
        rgba = parseColor(*name);
        if (!rgba) ev.warn("Unable to parse color \"" + std::string(*name) + "\"", &node.position());
    } else if (const ListPtr* list = std::get_if<ListPtr>(&c)) {
        rgba = {1.0, 1.0, 1.0, 1.0};
        for (size_t i = 0; *list && i < std::min<size_t>(4, (*list)->items.size()); ++i) {
            const double* number = std::get_if<double>(&(*list)->items[i]);
            (*rgba)[i] = number ? *number : 0.0;
            checkRange("numbers", (*rgba)[i]);
        }
    }
    const Value alpha = getArg(args, 1, "alpha");
    if (const double* a = std::get_if<double>(&alpha)) {
        if (rgba) (*rgba)[3] = *a;
        checkRange("alpha", *a);
    }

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
