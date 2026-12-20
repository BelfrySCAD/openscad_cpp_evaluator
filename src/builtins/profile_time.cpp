#include "builtins.hpp"

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include <cstdio>

namespace oscadeval {

// Microseconds below a millisecond, where "0.00 ms" would hide the answer.
std::string fmtMs(double ms) {
    char buf[32];
    if (ms < 1.0) std::snprintf(buf, sizeof buf, "%.1f \u00b5s", ms * 1000.0);
    else std::snprintf(buf, sizeof buf, "%.2f ms", ms);
    return buf;
}

std::string profileLabel(const Value& label, const oscad::Position& pos) {
    if (const SharedString* s = std::get_if<SharedString>(&label)) return *s;
    if (!std::holds_alternative<std::monostate>(label)) return fmtValue(label);
    std::string where = "line " + std::to_string(pos.line);
    const std::string& origin = pos.origin;
    if (!origin.empty()) where += " of " + origin.substr(origin.find_last_of("/\\") + 1);
    return where;
}

// profile_time([label]) { ... } -- resolves its children like render() does.
// The script-time clock is NOT here but around this call in
// Evaluator::callBuiltinModule, so it covers argument evaluation and every
// child alike; the geometry time is taken in generateTreeImpl. The label
// goes into params (it is constant, so it costs the cache nothing).
CSGParams resolveProfileTime(Evaluator& ev, const oscad::ModularCall& node, EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(ev, node, ctx);
    CSGParams params;
    params["label"] = getArg(args, 0, "label");
    EvalContext blockCtx = ev.blockScope(effCtx);
    ev.evalChildren(node.children, blockCtx);
    return params;
}

void Evaluator::reportProfile(const CSGNode& node, double geometryMs, bool cached) {
    if (!echoFn_ || node.node == nullptr) return;
    auto it = node.params.find("label");
    const std::string label = profileLabel(it == node.params.end() ? Value{} : it->second, node.node->position());
    const double scriptMs = node.profileScriptMs < 0 ? 0.0 : node.profileScriptMs;
    std::string msg = "PROFILE: " + label + ": ";
    if (geometryMs < 0) {
        msg += "script " + fmtMs(scriptMs) + " (no geometry built)";
    } else if (cached) {
        msg += fmtMs(scriptMs) + " (script " + fmtMs(scriptMs) + ", geometry cached)";
    } else {
        msg += fmtMs(scriptMs + geometryMs) + " (script " + fmtMs(scriptMs) + ", geometry " + fmtMs(geometryMs) + ")";
    }
    echoFn_(msg);
}

void Evaluator::reportCachedProfiles(const CSGNode& node) {
    // Pre-order, source order, with a heap stack: a tree may be
    // kMaxCsgTreeDepth deep.
    std::vector<const CSGNode*> stack;
    for (auto it = node.children.rbegin(); it != node.children.rend(); ++it) stack.push_back(it->get());
    while (!stack.empty()) {
        const CSGNode& c = *stack.back();
        stack.pop_back();
        if (c.isBuiltin && c.kind == "profile_time") reportProfile(c, 0.0, true);
        for (auto it = c.children.rbegin(); it != c.children.rend(); ++it) stack.push_back(it->get());
    }
}

} // namespace oscadeval
