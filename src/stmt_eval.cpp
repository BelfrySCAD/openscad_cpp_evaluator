#include "openscad_cpp_evaluator/evaluator.hpp"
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

void Evaluator::doEcho(const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx) {
    std::vector<std::pair<std::optional<std::string>, Value>> pairs;
    pairs.reserve(arguments.size());
    for (const auto& argPtr : arguments) {
        const oscad::Argument& arg = *argPtr;
        Value val = evalExprMaybeCompiled(*argExpr(arg), ctx);
        std::optional<std::string> name;
        if (arg.kind() == oscad::NodeKind::NamedArgument) name = static_cast<const oscad::NamedArgument&>(arg).name->name;
        pairs.emplace_back(std::move(name), std::move(val));
    }
    emitEcho(pairs);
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

// DELIBERATE DIVERGENCE FROM OPENSCAD: a passing assert() evaluates its
// condition and nothing else, the way `||` skips its right operand.
// OpenSCAD's Assert::performAssert evaluates every argument first, so there
// a passing `assert(true, echo("e") "m")` echoes, `assert(true, nosuch)`
// warns, and a message calling a user function runs it; here none of them
// does. BOSL2 validates nearly every call with `assert(cond, str(...))`,
// and building those never-shown messages was ~4% of its evaluation time.
// A failing (or condition-less) assert evaluates every other argument, in
// source order, after the condition, so its output is unchanged; the
// unexpected-argument warnings depend only on the call's shape and still
// print on every call. The compiled form (Op::AssertPass/AssertFail) does
// the same.
void Evaluator::evalAssert(const std::vector<std::unique_ptr<oscad::Argument>>& arguments, const oscad::ASTNode& node,
                           EvalContext& ctx, bool maybeCompiled) {
    const AssertLayout layout = assertLayout(arguments);
    auto eval = [&](size_t i) {
        const oscad::Expression& e = *argExpr(*arguments[i]);
        return maybeCompiled ? evalExprMaybeCompiled(e, ctx) : evalExpr(e, ctx);
    };
    if (layout.cond >= 0 && truthy(eval(static_cast<size_t>(layout.cond)))) {
        warnAssertArgs(arguments, layout);
        return;
    }
    Value message;
    for (size_t i = 0; i < arguments.size(); ++i) {
        if (static_cast<int>(i) == layout.cond) continue;
        Value v = eval(i);
        if (static_cast<int>(i) == layout.msg) message = std::move(v);
    }
    failAssert(arguments, layout, layout.msg >= 0 ? &message : nullptr, node);
}

void Evaluator::evalAssertStatement(const oscad::ModularAssert& node, EvalContext& ctx) {
    evalAssert(node.arguments, node, ctx, /*maybeCompiled=*/true);
    // Assertion passed -- propagate any chained child geometry (e.g.
    // `assert(...) translate(...) children();`).
    if (!node.children.empty()) evalChildren(node.children, ctx);
}

void Evaluator::evalFor(const oscad::ModularFor& node, EvalContext& ctx) {
    std::vector<const oscad::ASTNode*> bodyNodes;
    bodyNodes.reserve(node.body.size());
    for (const auto& b : node.body) bodyNodes.push_back(b.get());

    // Nested nary loop over each assignment's own value list (cartesian
    // product, last variable varying fastest) -- each level derives a
    // fresh child scope (childrenNodes/childrenCallerCtx always taken from
    // the *original* ctx, not the current recursion level, matching
    // _eval_for's `_nested` closure exactly) and binds just that one
    // variable, so inner levels/the body see all outer bindings already in
    // `let_`.
    //
    // Each dimension's own RHS is evaluated HERE, against `parentCtx` (not
    // upfront against the original `ctx`), and re-evaluated on every entry
    // into this recursion level -- i.e. once per combination of whatever
    // dimensions 0..depth-1 are currently bound to. This is required for
    // real OpenSCAD's own documented/verified behavior: a later `for`
    // clause's range CAN depend on an earlier one (`for (i=[0:2], j=[0:i])`
    // is a standard triangular-loop idiom; `pt = f(p)` inside `for (p=...,
    // pt=f(p))` needs the same). Evaluating all dimensions upfront in one
    // flat pass (the previous shape here) evaluated every RHS against the
    // ORIGINAL ctx before ANY variable was bound, so a later dimension's
    // own reference to an earlier one always failed with "unknown
    // variable" -- confirmed wrong against real OpenSCAD.app directly
    // (verified both `for(i=[0:2],j=[0:i])` and a dependent list-comp
    // case), not just an internal inconsistency.
    std::function<void(size_t, EvalContext&)> recurse = [&](size_t depth, EvalContext& parentCtx) {
        if (depth == node.assignments.size()) {
            if (depth == 0) return; // for() with no loop variables iterates zero times in OpenSCAD, not once.
            // Per-full-iteration "entering the body" marker, separate from
            // (and before) the body's own per-statement checks in
            // evalChildren -- mirrors _eval_for's
            // `_check_debug(node.body[0], parent_ctx, expr_level=True)`.
            if (!bodyNodes.empty()) checkDebug(*bodyNodes.front(), parentCtx, /*forced=*/false, /*exprLevel=*/true);
            evalChildren(bodyNodes, parentCtx);
            return;
        }
        const auto& assign = node.assignments[depth];
        Value values = evalExprMaybeCompiled(*assign->expr, parentCtx);
        const oscad::Position* pos = &assign->position();
        IterableValues iter = expandIterable(values, [&](size_t count) {
            warn("Bad range parameter in for statement: too many elements (" + std::to_string(count) + ")", pos);
        });
        for (const Value& val : iter) {
            EvalContext childCtx = parentCtx.childCtx(nullptr, std::nullopt, ctx.childrenNodes, ctx.childrenCallerCtx);
            childCtx.let_->set(assign->name->name, val);
            // One statement-level stop per (bound-so-far) combination, on
            // the loop-variable assignment itself -- so a breakpoint set
            // directly on an `i=[0:2],`/`j=[0:1]` line fires. Mirrors
            // _eval_for's `_check_debug(assign_node, child)`.
            checkDebug(*assign, childCtx);
            recurse(depth + 1, childCtx);
        }
    };
    recurse(0, ctx);
}

void Evaluator::evalLetBlock(const oscad::ModularLet& node, EvalContext& ctx) {
    EvalContext childCtx = ctx.childCtx(nullptr, std::nullopt, ctx.childrenNodes, ctx.childrenCallerCtx);
    // Each RHS is evaluated against the GROWING childCtx, so a later
    // binding sees an earlier one -- `let(a=1, b=a+1) ...` binds b to 2.
    // The statement form behaves exactly like the expression form here.
    //
    // This used to evaluate every RHS against the original `ctx` instead,
    // described in a comment as a deliberate port of the reference's
    // _eval_let_block. That reference was this project's own earlier
    // implementation, which had the same bug; real OpenSCAD 2026.02.01
    // echoes 2, and BOSL2 depends on it heavily -- isosurface.scad chains
    // five bindings where each uses the previous, and rounding.scad's
    // join_prism examples do the same.
    for (size_t i = 0; i < node.assignments.size(); ++i) {
        const auto& assign = node.assignments[i];
        checkDebug(*assign, childCtx);
        Value v = evalExprMaybeCompiled(*assign->expr, childCtx);
        const std::string& name = assign->name->name;
        if (repeatsEarlierLetName(node.assignments, i)) {
            warnDuplicateLet(name, v, &node.position());
        } else if (!name.empty() && name[0] == '$') {
            childCtx.dyn->set(name, v);
            childCtx.dynExplicit->set(name, true);
        } else {
            childCtx.let_->set(name, v);
        }
    }
    evalChildren(node.children, childCtx);
}

void Evaluator::evalStatement(const oscad::ASTNode& node, EvalContext& ctx) {
    switch (node.kind()) {
        case oscad::NodeKind::Assignment:
            evalAssignment(static_cast<const oscad::Assignment&>(node), ctx);
            return;
        case oscad::NodeKind::ModularCall:
            evalModularCall(static_cast<const oscad::ModularCall&>(node), ctx);
            return;
        case oscad::NodeKind::ModularModifierHighlight: {
            auto& n = static_cast<const oscad::ModularModifierHighlight&>(node);
            evalModifier(*n.child, n, "highlight", ctx);
            return;
        }
        case oscad::NodeKind::ModularModifierBackground: {
            auto& n = static_cast<const oscad::ModularModifierBackground&>(node);
            evalModifier(*n.child, n, "background", ctx);
            return;
        }
        case oscad::NodeKind::ModularModifierShowOnly: {
            auto& n = static_cast<const oscad::ModularModifierShowOnly&>(node);
            evalModifier(*n.child, n, "show_only", ctx);
            return;
        }
        case oscad::NodeKind::ModularModifierDisable:
            // `*` -- never evaluates its child at all, matching the
            // reference exactly (not just "produces no geometry", the
            // child's own side effects -- echo(), assignments -- also
            // never run).
            return;
        case oscad::NodeKind::ModularIntersectionFor:
            evalIntersectionForNode(static_cast<const oscad::ModularIntersectionFor&>(node), ctx);
            return;
        // Both if-forms fire a branch-entry marker after the condition and
        // before the branch's own per-statement checks, on the branch's
        // first statement (or the if node itself for an empty branch) --
        // mirrors _eval_statement_impl's
        // `_check_debug(branch[0] if branch else node, ctx, expr_level=True)`.
        case oscad::NodeKind::ModularIf: {
            auto& n = static_cast<const oscad::ModularIf&>(node);
            const bool taken = truthy(evalExprMaybeCompiled(*n.condition, ctx));
            if (taken) {
                checkDebug(n.trueBranch.empty() ? node : *n.trueBranch.front(), ctx, /*forced=*/false,
                            /*exprLevel=*/true);
                EvalContext branchCtx = blockScope(ctx);
                evalChildren(n.trueBranch, branchCtx);
            }
            lastIfTaken = taken;
            return;
        }
        case oscad::NodeKind::ModularIfElse: {
            auto& n = static_cast<const oscad::ModularIfElse&>(node);
            const auto& branch = truthy(evalExprMaybeCompiled(*n.condition, ctx)) ? n.trueBranch : n.falseBranch;
            checkDebug(branch.empty() ? node : *branch.front(), ctx, /*forced=*/false, /*exprLevel=*/true);
            EvalContext branchCtx = blockScope(ctx);
            evalChildren(branch, branchCtx);
            return;
        }
        case oscad::NodeKind::ModularFor:
            evalFor(static_cast<const oscad::ModularFor&>(node), ctx);
            return;
        case oscad::NodeKind::ModularLet:
            evalLetBlock(static_cast<const oscad::ModularLet&>(node), ctx);
            return;
        case oscad::NodeKind::ModularEcho: {
            // `echo("x") cube();` echoes AND renders the cube, the way the
            // reference does and the way ModularAssert already did here.
            // Dropping the children silently lost geometry: BOSL2's
            // debug_region() draws its whole region through
            // `for(...) echo(...) linear_extrude(...) region(...)`.
            const auto& e = static_cast<const oscad::ModularEcho&>(node);
            doEcho(e.arguments, ctx);
            if (!e.children.empty()) evalChildren(e.children, ctx);
            return;
        }
        case oscad::NodeKind::ModularAssert:
            evalAssertStatement(static_cast<const oscad::ModularAssert&>(node), ctx);
            return;
        default:
            // ModuleDeclaration/FunctionDeclaration/UseStatement/
            // IncludeStatement: pure declarations, no-ops at statement-eval
            // time (already hoisted into scope by buildScopes()).
            return;
    }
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
    // Whole-LIST compile first (see tryRunCompiledChildren's own doc
    // comment, evaluator.hpp) -- tries the FULL `children` as one chunk
    // before falling back to assignments-then-others below. This is what
    // lets a resolvable module call anywhere in ANY children list --
    // not just a module/top-level body, but a for-loop's/let-block's own
    // body, or a builtin's own children (translate()/union()/etc., whose
    // own resolve function calls this SAME evalChildren internally) --
    // get real Op::CallModule bytecode instead of always falling through
    // to the native per-statement loop below. Unconditionally correct
    // either way since nothing about these statements' observable
    // behavior differs based on which path ran them (same reasoning as
    // tryRunCompiledAssignmentBlock's own doc comment, just for the WHOLE
    // list instead of its own leading assignment run).
    lastCtx_ = &ctx;
    if (tryRunCompiledChildren(children, ctx)) return;

    // OpenSCAD executes all assignments in a scope before anything else,
    // each group preserving source order -- mirrors evaluate()/
    // _eval_children's `assignments + others` partition.
    std::vector<const oscad::ASTNode*> assignments;
    std::vector<const oscad::ASTNode*> others;
    for (const oscad::ASTNode* child : children) {
        (child->kind() == oscad::NodeKind::Assignment ? assignments : others).push_back(child);
    }

    auto runAll = [&](const std::vector<const oscad::ASTNode*>& nodes) {
        for (const oscad::ASTNode* child : nodes) {
            const oscad::Scope* childScope = ctx.scopeOf(*child) ? ctx.scopeOf(*child) : ctx.scope;
            EvalContext childCtx = ctx.withScope(childScope);
            // Safe despite childCtx's own scope ending at this iteration's
            // close: lastCtx_ is only ever read (by error()) synchronously
            // while some evalStatement() call is still active on the C++
            // call stack -- by then either this exact childCtx or a
            // still-live ancestor's is what lastCtx_ points to, and the
            // next loop iteration (or the next nested evalChildren call)
            // always overwrites it before any subsequent read could see a
            // dangling value.
            lastCtx_ = &childCtx;
            // The port's statement-level debug checkpoint: every real
            // statement flows through here (module/function bodies,
            // for-loop bodies, if/else branches, let-block bodies, the
            // top-level script). Declarations are pure no-ops at
            // statement-eval time (already hoisted into scope), so there's
            // nothing useful to pause on. ModularLet is excluded for a
            // different reason: the reference's _eval_statement_impl
            // explicitly skips it too (`t is not ModularLet` in its own
            // guard) because evalLetBlock pauses on each of the let's
            // ASSIGNMENTS instead -- checking here as well would produce
            // one extra stop the reference never fires.
            const oscad::NodeKind k = child->kind();
            // Coverage counts every statement executed, exactly once per
            // execution, here in the one loop that runs interpreted
            // statements; the compiled paths emit Op::Cover per statement
            // (compileOneStatement, tryCompileAssignmentBlock) so the two
            // agree. Not in checkDebug: the debugger checkpoints an if-arm's
            // first statement twice and the `if` itself never.
            if (k != oscad::NodeKind::ModuleDeclaration && k != oscad::NodeKind::FunctionDeclaration) {
                coverHit(*child);
            }
            if (k != oscad::NodeKind::ModuleDeclaration && k != oscad::NodeKind::FunctionDeclaration &&
                k != oscad::NodeKind::ModularLet) {
                checkDebug(*child, childCtx);
            }
            evalStatement(*child, childCtx);
        }
    };
    // Whole-batch compile first (see tryRunCompiledAssignmentBlock's own
    // doc comment, evaluator.hpp) -- falls back to the ordinary per-
    // statement loop whenever compiling/running the batch that way isn't
    // possible or eligible, unconditionally correct either way since
    // nothing about these assignments' observable behavior differs based
    // on which path ran them.
    lastCtx_ = &ctx;
    if (!tryRunCompiledAssignmentBlock(assignments, ctx)) runAll(assignments);
    runAll(others);
}

void Evaluator::evalChildren(const std::vector<std::unique_ptr<oscad::ASTNode>>& children, EvalContext& ctx) {
    std::vector<const oscad::ASTNode*> raw;
    raw.reserve(children.size());
    for (const auto& child : children) raw.push_back(child.get());
    evalChildren(raw, ctx);
}

} // namespace oscadeval
