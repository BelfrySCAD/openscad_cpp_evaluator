#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/bytecode_vm.hpp"
#include "openscad_cpp_evaluator/format_closure.hpp"
#include "openscad_cpp_evaluator/reassign.hpp"

#include "openscad_cpp_evaluator/call_args.hpp"

#include <functional>

namespace oscadeval {

// A braced block is its own scope in OpenSCAD: assignments (and `$`-var
// assignments) inside it are visible to the rest of the block and to
// anything it calls, but must NOT survive the closing brace.
//
//     a = 1;
//     if (true) { a = 2; }
//     echo(a);            // 1 in OpenSCAD -- was 2 here
//
// Evaluating a block against the enclosing ctx let those writes escape,
// which silently changed geometry (BOSL2's half_of() reassigns `v` inside
// an `else if`, clobbering the outer `v` for everything after it) and also
// produced a bogus "assigned on line N but was overwritten" warning for
// what is really a shadow, not an overwrite. Verified against OpenSCAD
// 2026.02.01 for values, `$`-vars, nesting, and the same-scope warning
// that must still fire.
//
// This is exactly the child context a let-BLOCK gets (evalLetBlock, and
// Op::OpenLetScope on the compiled path): let_/dyn open a non-isolated
// child so the block reads everything outside and writes only inside,
// while dynPositions opens an ISOLATED one so shadowing an outer name is
// not mistaken for reassigning it -- two assignments to the same name
// within the one block still warn, because they share this fresh level.
EvalContext Evaluator::blockScope(const EvalContext& ctx) const {
    return ctx.childCtx(nullptr, std::nullopt, ctx.childrenNodes, ctx.childrenCallerCtx);
}

void Evaluator::evalAssignment(const oscad::Assignment& node, EvalContext& ctx) {
    const std::string& name = node.name->name;
    if (!name.empty() && name[0] == '$') {
        ctx.dyn->set(name, evalExprMaybeCompiled(*node.expr, ctx));
        ctx.dynExplicit->set(name, true);
        return;
    }

    const oscad::Position* pos = &node.position();
    if (const oscad::Position* const* firstPosEntry = ctx.dynPositions->find(name)) {
        const oscad::Position* firstPos = *firstPosEntry;
        const int firstLine = firstPos ? firstPos->line : 0;
        warn(name + " was assigned on line " + std::to_string(firstLine) + " but was overwritten", pos);
    }
    ctx.let_->set(name, evalExprMaybeCompiled(*node.expr, ctx));
    ctx.dynPositions->set(name, pos);
}

void Evaluator::emitEcho(const std::vector<std::pair<std::optional<std::string>, Value>>& pairs) {
    std::string msg = "ECHO: ";
    for (size_t i = 0; i < pairs.size(); ++i) {
        if (i) msg += ", ";
        const auto& [name, val] = pairs[i];
        msg += name ? (*name + " = " + fmtValue(val)) : fmtValue(val);
    }
    if (echoFn_) echoFn_(msg);
}

namespace {
const std::vector<std::string> kAssertParams{"condition", "message"};
}

AssertLayout assertLayout(const std::vector<std::unique_ptr<oscad::Argument>>& arguments) {
    // A named argument wins (the last of a name, as OpenSCAD); positional
    // 0/1 fill whichever is left. A repeated name, or one a positional
    // argument already filled, warns too (warnUnexpectedArgs says which).
    AssertLayout layout;
    bool positionalSeen = false;
    for (size_t i = 0; i < arguments.size(); ++i) {
        if (arguments[i]->kind() != oscad::NodeKind::NamedArgument) {
            positionalSeen = true;
            continue;
        }
        const std::string& name = static_cast<const oscad::NamedArgument&>(*arguments[i]).name->name;
        int& slot = name == "condition" ? layout.cond : layout.msg;
        if (name == "condition" || name == "message") {
            if (slot >= 0 || positionalSeen) layout.warns = true;
            slot = static_cast<int>(i);
        } else if (!isConfigVariable(name)) {
            layout.warns = true;
        }
    }
    int positional = 0;
    for (size_t i = 0; i < arguments.size(); ++i) {
        if (arguments[i]->kind() == oscad::NodeKind::NamedArgument) continue;
        if (positional == 0 && layout.cond < 0) layout.cond = static_cast<int>(i);
        else if (positional == 1 && layout.msg < 0) layout.msg = static_cast<int>(i);
        if (++positional > static_cast<int>(kAssertParams.size())) layout.warns = true;
    }
    return layout;
}

void Evaluator::warnAssertArgs(const std::vector<std::unique_ptr<oscad::Argument>>& arguments,
                               const AssertLayout& layout) {
    if (layout.warns) warnUnexpectedArgs(*this, kAssertParams, arguments);
}

void Evaluator::failAssert(const std::vector<std::unique_ptr<oscad::Argument>>& arguments,
                           const AssertLayout& layout, const Value* message, const oscad::ASTNode& node) {
    warnAssertArgs(arguments, layout);
    std::string err = "Assertion";
    if (layout.cond >= 0) err += " '" + formatExpression(*argExpr(*arguments[static_cast<size_t>(layout.cond)])) + "'";
    err += " failed";
    if (message) err += ": " + fmtValue(*message);
    error(err, node, "assert");
}


// A statement list inside a module body or a block, with its reassignments
// merged (mergeReassignments, reassign.hpp). The top level of each file is
// merged once before scopes are built (eval_use.cpp); these lists live in
// shared, immutable ASTs, so they are merged here, as they are run, and
// cached. The compiler merges the lists it compiles inline itself
// (compileStatementList), so both paths agree.
const std::vector<const oscad::ASTNode*>& Evaluator::mergedStatementList(
    const std::vector<const oscad::ASTNode*>& children) {
    if (children.size() < 2) return children;
    const auto key = std::make_pair(children.front(), children.size());
    auto it = mergedListCache_.find(key);
    if (it == mergedListCache_.end()) {
        std::vector<Reassignment> found;
        it = mergedListCache_.emplace(key, mergeReassignments(children, &found)).first;
        for (const Reassignment& r : found) warnReassignment(r);
    }
    return it->second ? *it->second : children;
}

void Evaluator::warnReassignment(const Reassignment& r) {
    // A body is one file, so parser.y's rule reduces to: always warn (its
    // same-line exemption is for one file included twice, which only the
    // top level can see). Once per assignment however often its list is
    // run or recompiled.
    const std::string tag = r.here->origin + ":" + std::to_string(r.here->start_offset) + ":" + r.name;
    if (!warnedReassignments_.insert(tag).second) return;
    warn(r.name + " was assigned on line " + std::to_string(r.first->line) + " but was overwritten", r.here);
}

void Evaluator::evalChildren(const std::vector<const oscad::ASTNode*>& childrenIn, EvalContext& ctx) {
    // Before mergedStatementList: `children` points into a per-pass cache.
    AdHocPass adHocPass(*this);
    const std::vector<const oscad::ASTNode*>& children = mergedStatementList(childrenIn);
    lastCtx_ = &ctx;
    if (children.empty()) return;
    runCompiledModuleBody(*this, *lookupOrCompileChildrenListChunk(children), ctx);
}

void Evaluator::evalChildren(const std::vector<std::unique_ptr<oscad::ASTNode>>& children, EvalContext& ctx) {
    std::vector<const oscad::ASTNode*> raw;
    raw.reserve(children.size());
    for (const auto& child : children) raw.push_back(child.get());
    evalChildren(raw, ctx);
}

} // namespace oscadeval
