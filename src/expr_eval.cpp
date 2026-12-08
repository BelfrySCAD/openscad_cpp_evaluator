#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/utf8.hpp"

#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/function_builtins.hpp"
#include "builtins/builtins.hpp"
#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/freetype_font_provider.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace oscadeval {

namespace {

bool isNumber(const Value& v) { return std::holds_alternative<double>(v); }

// Converts a Value to the truncated-to-int64 form real OpenSCAD's own
// Value::toInt64() uses for bitwise operations (Value.cc, PR #4833:
// `trunc(toDouble())` cast to int64_t). Only ever called after an isNumber()
// guard -- bool/string/etc. never reach here, matching real OpenSCAD's own
// `type() == Type::NUMBER` gate (bool is a distinct type, never coerced).
std::int64_t toBitwiseInt64(const Value& v) { return static_cast<std::int64_t>(std::trunc(std::get<double>(v))); }

// Ordering for oscComparable()-gated pairs only (same-type number/number,
// string/string, vector/vector, or bool/bool) -- mirrors Python's native
// `<` for these specific paired types, including NaN behavior (`nan < x`
// and `x < nan` are both false). Returns nullopt if a list/list comparison
// hits a pair of nested elements that themselves aren't oscComparable --
// mirrors Python's TypeError-caught-to-undef path one level down (no
// "undefined operation" warning at that depth; only the top-level gate in
// evalExpr's Greater/LessThan cases warns).
std::optional<bool> valueLess(const Value& a, const Value& b) {
    if (const bool* ba = std::get_if<bool>(&a)) return static_cast<int>(*ba) < static_cast<int>(std::get<bool>(b));
    if (const double* da = std::get_if<double>(&a)) return *da < std::get<double>(b);
    if (const SharedString* sa = std::get_if<SharedString>(&a)) return *sa < std::get<SharedString>(b);

    const ListPtr& la = std::get<ListPtr>(a);
    const ListPtr& lb = std::get<ListPtr>(b);
    static const ListItems kEmpty;
    const auto& ia = la ? la->items : kEmpty;
    const auto& ib = lb ? lb->items : kEmpty;
    const size_t n = std::min(ia.size(), ib.size());
    for (size_t i = 0; i < n; ++i) {
        if (oscEqual(ia[i], ib[i])) continue;
        if (!oscComparable(ia[i], ib[i])) return std::nullopt;
        return valueLess(ia[i], ib[i]);
    }
    return ia.size() < ib.size();
}

bool isListCompClauseKind(oscad::NodeKind kind) {
    using oscad::NodeKind;
    switch (kind) {
        case NodeKind::ListCompIf:
        case NodeKind::ListCompIfElse:
        case NodeKind::ListCompFor:
        case NodeKind::ListCompCFor:
        case NodeKind::ListCompLet:
        case NodeKind::ListCompEach:
            return true;
        default:
            return false;
    }
}

void appendAll(std::vector<Value>& out, std::vector<Value> more) {
    out.insert(out.end(), std::make_move_iterator(more.begin()), std::make_move_iterator(more.end()));
}

} // namespace

Evaluator::Evaluator(EchoFn echoFn, std::shared_ptr<FontProvider> fontProvider, std::shared_ptr<ManifoldCache> manifoldCache,
                     DebugHooks debugHooks, bool profiling, bool coverage)
    : echoFn_(std::move(echoFn)), fontProvider_(std::move(fontProvider)), manifoldCache_(std::move(manifoldCache)),
      debugHooks_(std::move(debugHooks)), profiling_(profiling), coverage_(coverage) {}

FontProvider& Evaluator::fontProvider() {
    if (!fontProvider_) fontProvider_ = std::make_shared<FreetypeFontProvider>();
    return *fontProvider_;
}

void Evaluator::warn(const std::string& message, const oscad::Position* position) {
    if (!echoFn_) return;
    // During generate the call stack has already unwound, so fall back to
    // the entry position resolve captured onto the CSGNode being generated
    // (see CSGNode::warnEntry). Passed as a synthetic single-frame stack so
    // formatWarning needs no second code path -- the frame carries no name,
    // which traceLines renders as a bare "called by ''" line, so it is
    // deliberately NOT included there; only the headline's "from" clause
    // uses it.
    if (callStack_.empty() && generateWarnEntry != nullptr) {
        std::string out = formatWarning(message, position, {});
        const bool sameSpot = position != nullptr && generateWarnEntry->origin == position->origin &&
                               generateWarnEntry->line == position->line;
        if (!sameSpot) {
            out += ", from " + generateWarnEntry->origin + ", line " + std::to_string(generateWarnEntry->line);
        }
        emitWarning(out);
        return;
    }
    emitWarning(formatWarning(message, position, callStack_));
}

void Evaluator::warnUndefinedEscapes(const oscad::StringLiteral& lit, int count) {
    if (!undefinedEscapesWarned_.insert(&lit).second) return;
    for (int k = 0; k < count; ++k) warn("Undefined escape sequence", &lit.position());
}

void Evaluator::emitWarning(const std::string& formatted) {
    if (warnCapture != nullptr) warnCapture->push_back(formatted);
    if (echoFn_) echoFn_(formatted);
}

const oscad::Identifier* Evaluator::undefProbeTarget(const oscad::PrimaryCall& call) {
    if (call.left->kind() != oscad::NodeKind::Identifier) return nullptr;
    if (static_cast<const oscad::Identifier&>(*call.left).name != "is_undef") return nullptr;
    if (call.arguments.size() != 1) return nullptr;
    if (call.arguments[0]->kind() != oscad::NodeKind::PositionalArgument) return nullptr;
    const auto& arg = static_cast<const oscad::PositionalArgument&>(*call.arguments[0]);
    if (arg.expr->kind() != oscad::NodeKind::Identifier) return nullptr;
    return static_cast<const oscad::Identifier*>(arg.expr.get());
}

Value Evaluator::evalIdentifier(const std::string& name, const oscad::Position* position, EvalContext& ctx,
                                 bool warnIfUndef) {
    if (const Value* v = ctx.let_->find(name)) return *v;

    if (!name.empty() && name[0] == '$') {
        // $-prefixed names are dynamic variables: a completely separate
        // namespace from lexically-scoped identifiers, never requiring a
        // scope declaration (unlike a bare identifier). Found via
        // BelfrySCAD/BOSL2's constants.scad `get_slop()`
        // (`is_undef($slop) ? 0 : $slop` with $slop never assigned
        // anywhere) producing a spurious "Ignoring unknown variable
        // '$slop'" warning here but not through the bytecode VM's
        // Op::LoadDyn (bytecode_vm.cpp), which already does exactly
        // this -- find in ctx.dyn, undef if absent, no scope-lookup
        // fallback, no warning, ever. Verified against real OpenSCAD.app:
        // no warning for a never-set $-variable. Must return here
        // unconditionally rather than falling through to the
        // scope->lookupVariable() check below, which can never resolve a
        // $-name anyway (dynamic variables aren't scope-declarable) and
        // exists only for plain identifiers.
        const Value* v = ctx.dyn->find(name);
        if (v) return *v;
        // Warns like any other unknown name. This used to return silently
        // for EVERY $-read, on the strength of BOSL2's get_slop() --
        // `is_undef($slop) ? 0 : $slop` with $slop never assigned -- being
        // silent in the reference. It is, but for two narrower reasons: the
        // probe does not warn about its own argument (undefProbeTarget), and
        // the else branch never runs when is_undef() is true. A plain
        // `echo($nope)` DOES warn there, in every context checked --
        // assignment, function body, module body, comparison. Real BOSL2
        // (gears, threading, rounded_prism, diff/attach, path_sweep) emits
        // none of these, because it guards its own $-reads.
        if (warnIfUndef) warn("Ignoring unknown variable \"" + name + "\"", position);
        return Value{};
    }

    if (name == "PI") return Value{std::numbers::pi};

    const oscad::ASTNode* decl = ctx.scope->lookupVariable(name);
    if (decl == nullptr) {
        if (warnIfUndef) warn("Ignoring unknown variable \"" + name + "\"", position);
        return Value{};
    }
    if (decl->kind() == oscad::NodeKind::ParameterDeclaration) return Value{};
    // A file-level global (its declaring scope has no parent) is read back
    // from its file's once-evaluated values, never re-evaluated -- see
    // fileGlobal. Anything else (a module body's own variable reached from
    // a function declared inside it) keeps the on-demand evaluation.
    const oscad::Scope* declScope = ctx.scopeOf(*decl);
    if (declScope && declScope->parent() == nullptr && rootCtx_) {
        if (std::optional<const Value*> v = fileGlobal(*declScope, name)) {
            if (*v) return **v;
            if (warnIfUndef) warn("Ignoring unknown variable \"" + name + "\"", position);
            return Value{};
        }
    }
    return evalExprMaybeCompiled(*static_cast<const oscad::Assignment*>(decl)->expr, ctx);
}

std::optional<const Value*> Evaluator::fileGlobal(const oscad::Scope& fileRoot, const std::string& name) {
    if (&fileRoot == rootCtx_->scope) return rootCtx_->let_->find(name);
    auto it = usedFileCtx_.find(&fileRoot);
    if (it == usedFileCtx_.end()) {
        const UsedFileGlobals* globals = nullptr;
        for (const UsedFileGlobals& g : usedFileGlobals_) {
            if (g.root == &fileRoot) { globals = &g; break; }
        }
        if (!globals) return std::nullopt;
        // Reference, not iterator: a global's initializer can call a function
        // from ANOTHER used file, whose first read inserts here too, and a
        // rehash invalidates iterators but never element references.
        EvalContext& fctx = usedFileCtx_.emplace(&fileRoot, rootCtx_->callCtx(&fileRoot)).first->second;
        // Source order, once; a read of a later global from an earlier one's
        // initializer finds nothing yet and is undef, as in OpenSCAD.
        for (const oscad::ASTNode* a : globals->assignments) {
            coverHit(*a); // a used file's globals never pass through evalChildren
            evalAssignment(static_cast<const oscad::Assignment&>(*a), fctx);
        }
        return fctx.let_->find(name);
    }
    return it->second.let_->find(name);
}

// -- List comprehensions ----------------------------------------------

// Debug checkpoints below mirror the reference's _eval_list_comp AND its
// near-duplicate twin _eval_list_comp_body (both dispatch over the same
// ListComp* kinds with identical _check_debug placement; this port folds
// them into this one function plus evalListCompBody's ListComprehension
// early-out, so one set of calls covers both).
void Evaluator::evalListElement(const oscad::ASTNode& elem, EvalContext& ctx, std::vector<Value>& out) {
    switch (elem.kind()) {
        case oscad::NodeKind::ListCompFor: {
            auto& n = static_cast<const oscad::ListCompFor&>(elem);
            const bool isNestedLc = (n.body->kind() == oscad::NodeKind::ListComprehension);

            // Each dimension's own RHS is evaluated against `parentCtx`
            // (not upfront against the original `ctx`), re-evaluated on
            // every entry into this recursion level -- see evalFor's own
            // doc comment (stmt_eval.cpp) for the full "verified against
            // real OpenSCAD.app" rationale; this is the identical bug in
            // the list-comprehension sibling of that same construct (e.g.
            // `[for (p=[1:N], pt=f(p)) pt]` needs `p` visible in `pt`'s own
            // range expression).
            std::function<void(size_t, EvalContext&)> recurse = [&](size_t depth, EvalContext& parentCtx) {
                if (depth == n.assignments.size()) {
                    if (isNestedLc) {
                        out.push_back(evalListLiteral(static_cast<const oscad::ListComprehension&>(*n.body), parentCtx));
                    } else {
                        appendAll(out, evalListCompBody(*n.body, parentCtx));
                    }
                    return;
                }
                const auto& assign = n.assignments[depth];
                Value values = evalExpr(*assign->expr, parentCtx);
                const oscad::Position* pos = &assign->position();
                IterableValues iter = expandIterable(values, [&](size_t count) {
                    warn("Bad range parameter in for statement: too many elements (" + std::to_string(count) + ")", pos);
                });
                for (const Value& val : iter) {
                    EvalContext childCtx = parentCtx.letChildCtx();
                    childCtx.let_->set(assign->name->name, val);
                    // Per-binding stop, same shape as evalFor's -- but with
                    // NO separate body-entry marker at depth == pairs.size()
                    // (_eval_listcomp_for has none; the body's own element
                    // check below supplies the expr-level stop instead).
                    checkDebug(*assign, childCtx);
                    recurse(depth + 1, childCtx);
                }
            };
            recurse(0, ctx);
            return;
        }
        case oscad::NodeKind::ListCompCFor: {
            // Stop order per _eval_listcomp_cfor, exactly:
            //   init(s) -> [cond(true) -> body -> incr(s)]* -> cond(false)
            // The condition is checked (expr-level) on EVERY pass including
            // the final false one that ends the loop; body entry uses the
            // whole ListCompCFor node, not the body expression.
            auto& n = static_cast<const oscad::ListCompCFor&>(elem);
            EvalContext loopCtx = ctx.letChildCtx();
            for (const auto& assign : n.inits) {
                checkDebug(*assign, loopCtx);
                loopCtx.let_->set(assign->name->name, evalExpr(*assign->expr, loopCtx));
            }

            const bool isNestedLc = (n.body->kind() == oscad::NodeKind::ListComprehension);
            constexpr int kMaxCForIterations = 1'000'000;
            int iterations = 0;
            while (true) {
                checkDebug(*n.condition, loopCtx, /*forced=*/false, /*exprLevel=*/true);
                if (!truthy(evalExpr(*n.condition, loopCtx))) break;
                ++iterations;
                if (iterations > kMaxCForIterations) {
                    error("C-style for loop exceeded maximum iteration count", n);
                }
                checkDebug(n, loopCtx);
                if (isNestedLc) {
                    out.push_back(evalListLiteral(static_cast<const oscad::ListComprehension&>(*n.body), loopCtx));
                } else {
                    appendAll(out, evalListCompBody(*n.body, loopCtx));
                }
                for (const auto& assign : n.incrs) {
                    checkDebug(*assign, loopCtx);
                    loopCtx.let_->set(assign->name->name, evalExpr(*assign->expr, loopCtx));
                }
            }
            return;
        }
        case oscad::NodeKind::ListCompIf: {
            auto& n = static_cast<const oscad::ListCompIf&>(elem);
            checkDebug(n, ctx);
            if (truthy(evalExpr(*n.condition, ctx))) {
                coverHit(*n.trueExpr);
                checkDebug(*n.trueExpr, ctx, /*forced=*/false, /*exprLevel=*/true);
                appendAll(out, evalListCompBody(*n.trueExpr, ctx));
            }
            return;
        }
        case oscad::NodeKind::ListCompIfElse: {
            auto& n = static_cast<const oscad::ListCompIfElse&>(elem);
            checkDebug(n, ctx);
            const oscad::ASTNode& branch = truthy(evalExpr(*n.condition, ctx)) ? *n.trueExpr : *n.falseExpr;
            coverHit(branch);
            checkDebug(branch, ctx, /*forced=*/false, /*exprLevel=*/true);
            appendAll(out, evalListCompBody(branch, ctx));
            return;
        }
        case oscad::NodeKind::ListCompLet: {
            auto& n = static_cast<const oscad::ListCompLet&>(elem);
            EvalContext letCtx = ctx.letChildCtx();
            // Per-assignment stops only -- no expr-level body marker here,
            // unlike the if/if-else/each clauses (matches the reference).
            for (size_t i = 0; i < n.assignments.size(); ++i) {
                const auto& assign = n.assignments[i];
                checkDebug(*assign, letCtx);
                Value v = evalExpr(*assign->expr, letCtx);
                if (repeatsEarlierLetName(n.assignments, i))
                    warnDuplicateLet(assign->name->name, v, &n.position());
                else
                    bindLetName(letCtx, assign->name->name, v);
            }
            appendAll(out, evalListCompBody(*n.body, letCtx));
            return;
        }
        case oscad::NodeKind::ListCompEach: {
            auto& n = static_cast<const oscad::ListCompEach&>(elem);
            checkDebug(n, ctx, /*forced=*/false, /*exprLevel=*/true);
            const oscad::ASTNode& inner = *n.body;
            if (isListCompClauseKind(inner.kind())) {
                for (const Value& item : evalListCompBody(inner, ctx)) appendEachInto(out, item);
            } else {
                appendEachInto(out, evalExpr(static_cast<const oscad::Expression&>(inner), ctx));
            }
            return;
        }
        default:
            checkDebug(elem, ctx, /*forced=*/false, /*exprLevel=*/true);
            out.push_back(evalExpr(static_cast<const oscad::Expression&>(elem), ctx));
            return;
    }
}

std::vector<Value> Evaluator::evalListCompBody(const oscad::ASTNode& body, EvalContext& ctx) {
    if (body.kind() == oscad::NodeKind::ListComprehension) {
        return {evalListLiteral(static_cast<const oscad::ListComprehension&>(body), ctx)};
    }
    std::vector<Value> out;
    evalListElement(body, ctx, out);
    return out;
}

Value Evaluator::evalListLiteral(const oscad::ListComprehension& node, EvalContext& ctx) {
    ListBuilder list;
    list.rest.reserve(node.elements.size());
    size_t first = 0;
    // `[each acc, ...]`: start from acc itself (see ListBuilder), so the
    // accumulator idiom appends in place rather than copying acc.
    if (!node.elements.empty() && node.elements[0]->kind() == oscad::NodeKind::ListCompEach) {
        auto& n = static_cast<const oscad::ListCompEach&>(*node.elements[0]);
        if (!isListCompClauseKind(n.body->kind())) {
            checkDebug(n, ctx, /*forced=*/false, /*exprLevel=*/true);
            list.appendEach(evalExpr(static_cast<const oscad::Expression&>(*n.body), ctx));
            first = 1;
        }
    }
    // `[..., each acc]`: likewise end AS acc, prepending what came before.
    size_t end = node.elements.size();
    const oscad::ListCompEach* lastEach = nullptr;
    if (end > first && node.elements[end - 1]->kind() == oscad::NodeKind::ListCompEach) {
        auto& n = static_cast<const oscad::ListCompEach&>(*node.elements[end - 1]);
        if (!isListCompClauseKind(n.body->kind())) {
            lastEach = &n;
            --end;
        }
    }
    for (size_t i = first; i < end; ++i) evalListElement(*node.elements[i], ctx, list.rest);
    if (lastEach) {
        checkDebug(*lastEach, ctx, /*forced=*/false, /*exprLevel=*/true);
        list.appendEach(evalExpr(static_cast<const oscad::Expression&>(*lastEach->body), ctx));
    }
    return Value{list.finish()};
}

Value Evaluator::evalRangeLiteral(const oscad::RangeLiteral& node, EvalContext& ctx) {
    return applyRange(evalExpr(*node.start, ctx), evalExpr(*node.end, ctx), evalExpr(*node.step, ctx),
                      node.implicitStep, &node.position());
}

// Shared with the bytecode VM's RANGE opcode -- see applyBinaryOp's own
// comment on why these are factored out as plain Value x Value x Value ->
// Value functions.
Value Evaluator::applyRange(const Value& startV, const Value& endV, const Value& stepV, bool implicitStep,
                            const oscad::Position* pos) {
    // Bounds and step must be numbers, as OpenSCAD requires (it warns since
    // 2026-02-17, just after 2026.02.01, which returns undef silently): [0:"a"] and [undef:1] are undef, so a loop over one
    // runs zero times. They were coerced -- undef to 0, "a" to 0 -- so
    // [for (i=[0:"a"]) i] was [0].
    const double* startD = std::get_if<double>(&startV);
    const double* endD = std::get_if<double>(&endV);
    if (!startD || !endD) {
        warn("Unable to convert [" + fmtValue(startV) + ":...:" + fmtValue(endV) + "] to a range", pos);
        return Value{};
    }
    const double* stepD = std::get_if<double>(&stepV);
    if (!implicitStep && !stepD) {
        warn("Unable to convert [...:" + fmtValue(stepV) + ":...] to a step value", pos);
        return Value{};
    }
    double start = *startD;
    double end = *endD;
    double step = stepD ? *stepD : 1.0;
    // A range whose begin is already past its end iterates zero times, which
    // is almost always a typo -- [5:0] where [5:-1:0] was meant. Reported
    // here, at construction, because that is where the reference reports it:
    // `r = [5:0];` warns even if nothing ever iterates r.
    //
    // ponytail: only an IMPLICIT step is checked -- a deliberate divergence
    // from the reference, which warns for [5:1:0] and [0:-1:5] as well.
    // Writing the step out is taken as a statement of intent; the warning is
    // for the author who wrote [5:0] meaning [5:-1:0] and got a silent empty
    // loop. An implicit step is always exactly 1, so the reference's other
    // wording ("begin is smaller than the end, but step is negative") cannot
    // arise here and no longer exists in this port -- if it is ever needed
    // again, this gate has been widened back to explicit steps.
    //
    // The epsilon matches the one the iteration path used before this check
    // moved here, so a range built from float arithmetic that lands a hair
    // past its end is still treated as empty-but-fine rather than a typo.
    if (implicitStep && (start - end) > 1e-10) {
        warn("begin is greater than the end, but step is positive", pos);
    }
    return Value{OscRange{start, step, end}};
}

// -- let()/echo()/assert() expression forms ------------------------------

// Writes one let()-clause binding into the right place ($-prefixed ->
// dyn/dynExplicit, everything else -> let_). Mirrors _bind_let_name, minus
// the copy-on-first-$-write tracking: this port's letChildCtx() always
// copies dyn/dynExplicit eagerly (see its own doc comment), so there's
// nothing to defer here. A member (not a TU-local free function) so
// user_calls.cpp's tail-call trampoline can share it instead of
// duplicating this logic.
void Evaluator::bindLetName(EvalContext& ctx, const std::string& name, const Value& v) {
    if (!name.empty() && name[0] == '$') {
        ctx.dyn->set(name, v);
        ctx.dynExplicit->set(name, true);
    } else {
        ctx.let_->set(name, v);
    }
}

Value Evaluator::evalLetExpr(const oscad::LetOp& node, EvalContext& ctx) {
    EvalContext childCtx = ctx.letChildCtx();
    for (size_t i = 0; i < node.assignments.size(); ++i) {
        const auto& assign = node.assignments[i];
        // Sequential: each RHS is evaluated against childCtx, so it sees
        // earlier bindings from the same let() -- `let(a=1, b=a+1) b` -> 2.
        // Unlike the *statement* form (evalLetBlock), which does not --
        // see that method's own doc comment for why this isn't a copy/paste
        // mistake in one direction or the other.
        // Checked against childCtx (not ctx) -- _expr_let does the same,
        // the mirror image of _eval_let_block's `_check_debug(assign, ctx)`.
        checkDebug(*assign, childCtx);
        Value v = evalExpr(*assign->expr, childCtx);
        if (repeatsEarlierLetName(node.assignments, i))
            warnDuplicateLet(assign->name->name, v, &node.position());
        else
            bindLetName(childCtx, assign->name->name, v);
    }
    return evalExpr(*node.body, childCtx);
}

void Evaluator::warnDuplicateLet(const std::string& name, const Value& v, const oscad::Position* position) {
    warn("Ignoring duplicate variable assignment \"" + name + "\" = " + fmtValue(v), position);
}

Value Evaluator::evalEchoExpr(const oscad::EchoOp& node, EvalContext& ctx) {
    checkDebug(node, ctx); // _expr_echo
    doEcho(node.arguments, ctx);
    return evalExpr(*node.body, ctx);
}

// `x = profile_time("label") expr;` -- times evaluating `expr` and prints
// it. The label is evaluated before the clock starts, so it isn't counted.
Value Evaluator::evalProfileTimeExpr(const oscad::ProfileTimeOp& node, EvalContext& ctx) {
    checkDebug(node, ctx);
    const Value label = getArg(resolveArgs(*this, node.arguments, ctx), 0, "label");
    const auto start = std::chrono::steady_clock::now();
    Value result = evalExpr(*node.body, ctx);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    emitProfileTime(label, node.position(), ms);
    return result;
}

void Evaluator::emitProfileTime(const Value& label, const oscad::Position& pos, double ms) {
    if (echoFn_) echoFn_("PROFILE: " + profileLabel(label, pos) + ": " + fmtMs(ms));
}

Value Evaluator::evalAssertExpr(const oscad::AssertOp& node, EvalContext& ctx) {
    checkDebug(node, ctx); // _expr_assert, before the condition is evaluated
    evalAssert(node.arguments, node, ctx, /*maybeCompiled=*/false);
    return evalExpr(*node.body, ctx);
}

// -- Indexing / member access ---------------------------------------------

namespace {
std::optional<int> swizzleIndex(const std::string& member) {
    if (member == "x") return 0;
    if (member == "y") return 1;
    if (member == "z") return 2;
    if (member == "w") return 3;
    return std::nullopt;
}
} // namespace

Value Evaluator::evalExpr(const oscad::Expression& node, EvalContext& ctx) {
    using oscad::NodeKind;
    switch (node.kind()) {
        case NodeKind::NumberLiteral:
            return Value{static_cast<const oscad::NumberLiteral&>(node).val};
        case NodeKind::BooleanLiteral:
            return Value{static_cast<const oscad::BooleanLiteral&>(node).val};
        case NodeKind::StringLiteral: {
            const auto& lit = static_cast<const oscad::StringLiteral&>(node);
            int undefinedEscapes = 0;
            Value v{unescapeStringLiteral(lit.val, &undefinedEscapes)};
            if (undefinedEscapes) warnUndefinedEscapes(lit, undefinedEscapes);
            return v;
        }
        case NodeKind::UndefinedLiteral:
            return Value{};
        case NodeKind::CommentedExpr:
            return evalExpr(*static_cast<const oscad::CommentedExpr&>(node).expr, ctx);
        case NodeKind::Identifier: {
            auto& n = static_cast<const oscad::Identifier&>(node);
            return evalIdentifier(n.name, &n.position(), ctx, true);
        }
        case NodeKind::RangeLiteral:
            return evalRangeLiteral(static_cast<const oscad::RangeLiteral&>(node), ctx);
        case NodeKind::ListComprehension:
            return evalListLiteral(static_cast<const oscad::ListComprehension&>(node), ctx);
        case NodeKind::FunctionLiteral:
            // A function-literal *value* captures ctx.let_ (extending that
            // trail level's lifetime for as long as this Closure is
            // reachable -- see Closure's own doc comment, value.hpp) so a
            // closure that escapes this call (returned, stored, passed on)
            // can still resolve variables from its defining scope after
            // this call has returned. `dyn`/scope are NOT captured: $-vars
            // are dynamically scoped (see the caller's own ctx.dyn at call
            // time, matching real OpenSCAD), and the lexical scope is
            // static AST data already reachable via the node itself.
            return Value{std::make_shared<const Closure>(
                Closure{static_cast<const oscad::FunctionLiteral*>(&node), ctx.let_, ctx.scopeOf(node)})};
        case NodeKind::FunctionReference: {
            const auto& ref = static_cast<const oscad::FunctionReference&>(node);
            const oscad::Scope* scope = ctx.scopeOf(node) ? ctx.scopeOf(node) : ctx.scope;
            if (ClosurePtr fn = functionReference(ref.name, scope)) return Value{std::move(fn)};
            warn("Ignoring unknown function '" + ref.name + "'", &node.position());
            return Value{};
        }
        case NodeKind::ModuleReference: {
            const auto& ref = static_cast<const oscad::ModuleReference&>(node);
            const oscad::Scope* scope = ctx.scopeOf(node) ? ctx.scopeOf(node) : ctx.scope;
            if (ClosurePtr m = moduleReference(ref.name, scope)) return Value{std::move(m)};
            warn("Ignoring unknown module '" + ref.name + "'", &node.position());
            return Value{};
        }
        case NodeKind::ModuleLiteral: {
            // Captures ctx.let_ as a function literal does (see above).
            const auto& lit = static_cast<const oscad::ModuleLiteral&>(node);
            Closure c{nullptr, ctx.let_, ctx.scopeOf(node)};
            c.moduleDecl = lit.decl.get();
            c.moduleLiteral = &lit;
            return Value{std::make_shared<const Closure>(std::move(c))};
        }
        case NodeKind::PrimaryCall:
            return evalFunctionCall(static_cast<const oscad::PrimaryCall&>(node), ctx);
        case NodeKind::LetOp:
            return evalLetExpr(static_cast<const oscad::LetOp&>(node), ctx);
        case NodeKind::EchoOp:
            return evalEchoExpr(static_cast<const oscad::EchoOp&>(node), ctx);
        case NodeKind::AssertOp:
            return evalAssertExpr(static_cast<const oscad::AssertOp&>(node), ctx);
        case NodeKind::ProfileTimeOp:
            return evalProfileTimeExpr(static_cast<const oscad::ProfileTimeOp&>(node), ctx);

        case NodeKind::PrimaryIndex: {
            auto& n = static_cast<const oscad::PrimaryIndex&>(node);
            return applyIndexAccess(evalExpr(*n.left, ctx), evalExpr(*n.index, ctx));
        }
        case NodeKind::PrimaryMember: {
            auto& n = static_cast<const oscad::PrimaryMember&>(node);
            return applyMemberAccess(evalExpr(*n.left, ctx), n.member->name);
        }

        case NodeKind::AdditionOp: {
            auto& n = static_cast<const oscad::AdditionOp&>(node);
            return applyBinaryOp(NodeKind::AdditionOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::SubtractionOp: {
            auto& n = static_cast<const oscad::SubtractionOp&>(node);
            return applyBinaryOp(NodeKind::SubtractionOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::MultiplicationOp: {
            auto& n = static_cast<const oscad::MultiplicationOp&>(node);
            return applyBinaryOp(NodeKind::MultiplicationOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::DivisionOp: {
            auto& n = static_cast<const oscad::DivisionOp&>(node);
            return applyBinaryOp(NodeKind::DivisionOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::ModuloOp: {
            auto& n = static_cast<const oscad::ModuloOp&>(node);
            return applyBinaryOp(NodeKind::ModuloOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::ExponentOp: {
            auto& n = static_cast<const oscad::ExponentOp&>(node);
            return applyBinaryOp(NodeKind::ExponentOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::UnaryMinusOp: {
            auto& n = static_cast<const oscad::UnaryMinusOp&>(node);
            return applyUnaryOp(NodeKind::UnaryMinusOp, evalExpr(*n.expr, ctx), n.position());
        }

        case NodeKind::LogicalAndOp: {
            // Must short-circuit: the reference's `bool(eval(left)) and
            // bool(eval(right))` relies on Python's own `and` not evaluating
            // `right` when `left` is falsy -- and BOSL2-style code depends on
            // it directly (`is_undef(x) || (assert(is_num(x)) ...)` throws if
            // the assert always runs). Evaluating both sides unconditionally
            // (the previous behavior here) broke exactly that idiom.
            auto& n = static_cast<const oscad::LogicalAndOp&>(node);
            if (!truthy(evalExpr(*n.left, ctx))) return Value{false};
            coverHit(*n.right); // the short-circuited arm, for coverage only
            return Value{truthy(evalExpr(*n.right, ctx))};
        }
        case NodeKind::LogicalOrOp: {
            auto& n = static_cast<const oscad::LogicalOrOp&>(node);
            if (truthy(evalExpr(*n.left, ctx))) return Value{true};
            coverHit(*n.right);
            return Value{truthy(evalExpr(*n.right, ctx))};
        }
        case NodeKind::LogicalNotOp: {
            auto& n = static_cast<const oscad::LogicalNotOp&>(node);
            return applyUnaryOp(NodeKind::LogicalNotOp, evalExpr(*n.expr, ctx), n.position());
        }

        case NodeKind::EqualityOp: {
            auto& n = static_cast<const oscad::EqualityOp&>(node);
            return applyBinaryOp(NodeKind::EqualityOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::InequalityOp: {
            auto& n = static_cast<const oscad::InequalityOp&>(node);
            return applyBinaryOp(NodeKind::InequalityOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::GreaterThanOp: {
            auto& n = static_cast<const oscad::GreaterThanOp&>(node);
            return applyBinaryOp(NodeKind::GreaterThanOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::GreaterThanOrEqualOp: {
            auto& n = static_cast<const oscad::GreaterThanOrEqualOp&>(node);
            return applyBinaryOp(NodeKind::GreaterThanOrEqualOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx),
                                  n.position());
        }
        case NodeKind::LessThanOp: {
            auto& n = static_cast<const oscad::LessThanOp&>(node);
            return applyBinaryOp(NodeKind::LessThanOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::LessThanOrEqualOp: {
            auto& n = static_cast<const oscad::LessThanOrEqualOp&>(node);
            return applyBinaryOp(NodeKind::LessThanOrEqualOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx),
                                  n.position());
        }

        case NodeKind::TernaryOp: {
            // Mirrors _expr_ternary: a statement-level stop on the whole
            // ternary before the condition runs, then an expr-level one on
            // whichever branch was chosen, before evaluating it.
            auto& n = static_cast<const oscad::TernaryOp&>(node);
            checkDebug(n, ctx);
            const oscad::Expression& branch = truthy(evalExpr(*n.condition, ctx)) ? *n.trueExpr : *n.falseExpr;
            coverHit(branch);
            checkDebug(branch, ctx, /*forced=*/false, /*exprLevel=*/true);
            return evalExpr(branch, ctx);
        }

        case NodeKind::BitwiseOrOp: {
            auto& n = static_cast<const oscad::BitwiseOrOp&>(node);
            return applyBinaryOp(NodeKind::BitwiseOrOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::BitwiseAndOp: {
            auto& n = static_cast<const oscad::BitwiseAndOp&>(node);
            return applyBinaryOp(NodeKind::BitwiseAndOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx), n.position());
        }
        case NodeKind::BitwiseNotOp: {
            auto& n = static_cast<const oscad::BitwiseNotOp&>(node);
            return applyUnaryOp(NodeKind::BitwiseNotOp, evalExpr(*n.expr, ctx), n.position());
        }
        case NodeKind::BitwiseShiftLeftOp: {
            auto& n = static_cast<const oscad::BitwiseShiftLeftOp&>(node);
            return applyBinaryOp(NodeKind::BitwiseShiftLeftOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx),
                                  n.position());
        }
        case NodeKind::BitwiseShiftRightOp: {
            auto& n = static_cast<const oscad::BitwiseShiftRightOp&>(node);
            return applyBinaryOp(NodeKind::BitwiseShiftRightOp, evalExpr(*n.left, ctx), evalExpr(*n.right, ctx),
                                  n.position());
        }

        case NodeKind::RenderExpression:
            return evalRenderExpr(static_cast<const oscad::RenderExpression&>(node), ctx);

        default:
            throw std::logic_error(std::string("Evaluator::evalExpr: NodeKind '") + oscad::nodeKindName(node.kind()) +
                                    "' not yet implemented (later phase)");
    }
}

// -- Shared binary/unary/index/member primitives --------------------------
// Moved out of evalExpr's switch verbatim (see this method's own call sites
// above): also called by the bytecode VM's generic BINARY_OP/UNARY_OP/INDEX/
// MEMBER opcodes (bytecode_vm.cpp) so neither copy can drift from the other.

Value Evaluator::applyBinaryOp(oscad::NodeKind kind, const Value& a, const Value& b, const oscad::Position& pos) {
    using oscad::NodeKind;
    const auto warnIfUndef = [&](Value result, const Value& lhs, const char* op, const Value& rhs,
                                  const oscad::Position& p) -> Value {
        if (std::holds_alternative<std::monostate>(result)) {
            warn("undefined operation (" + oscTypeName(lhs) + " " + op + " " + oscTypeName(rhs) + ")", &p);
        }
        return result;
    };
    switch (kind) {
        // Arithmetic warns exactly when the top-level result is undef, and
        // never otherwise -- verified case-by-case against OpenSCAD
        // 2026.02.01 over every ordered pair of {undef, number, bool,
        // string, vector, range, function} (392 combinations, zero
        // exceptions). Note "top-level": an element-wise op that leaves an
        // undef *inside* a list (`[1,"a"] * 2` -> `[2, undef]`) is silent in
        // the reference too, which is why these warn on the returned Value
        // rather than inside the recursive helpers.
        case NodeKind::AdditionOp: {
            if (isNumber(a) && isNumber(b)) return Value{std::get<double>(a) + std::get<double>(b)};
            return warnIfUndef(vecAdd(a, b), a, "+", b, pos);
        }
        case NodeKind::SubtractionOp: {
            if (isNumber(a) && isNumber(b)) return Value{std::get<double>(a) - std::get<double>(b)};
            return warnIfUndef(vecSub(a, b), a, "-", b, pos);
        }
        case NodeKind::MultiplicationOp: {
            if (isNumber(a) && isNumber(b)) return Value{std::get<double>(a) * std::get<double>(b)};
            const bool aList = std::holds_alternative<ListPtr>(a);
            const bool bList = std::holds_alternative<ListPtr>(b);
            if (aList && bList) {
                // matmul() reports which of the reference's own eight
                // vector/matrix diagnostics applies; only fall back to the
                // generic message if it somehow returned undef without one.
                std::string error;
                Value r = matmul(a, b, &error);
                if (!std::holds_alternative<std::monostate>(r)) return r;
                warn(!error.empty() ? error : "undefined operation (" + oscTypeName(a) + " * " + oscTypeName(b) + ")",
                      &pos);
                return r;
            }
            if (aList && isNumber(b)) return scale(std::get<double>(b), a);
            if (bList && isNumber(a)) return scale(std::get<double>(a), b);
            // remaining combos (bool, string*number, ...) never succeed in the reference either
            return warnIfUndef(Value{}, a, "*", b, pos);
        }
        case NodeKind::DivisionOp: {
            // Plain IEEE division, no zero special-case: the reference hands
            // both operands straight to C++ `/`, so 5/0 is inf and 0/0 nan.
            if (isNumber(a) && isNumber(b)) return Value{std::get<double>(a) / std::get<double>(b)};
            if (std::holds_alternative<ListPtr>(a) && isNumber(b)) return divScale(a, std::get<double>(b));
            if (isNumber(a) && std::holds_alternative<ListPtr>(b)) return divInto(std::get<double>(a), b);
            return warnIfUndef(Value{}, a, "/", b, pos);
        }
        case NodeKind::ModuloOp: {
            // fmod, NOT a floored/Python modulo: the reference is C's fmod,
            // so the result takes the LEFT operand's sign (-7 % 3 == -1, not
            // 2) and `x % 0` is nan rather than undef. Verified against
            // OpenSCAD 2026.02.01.
            if (!isNumber(a) || !isNumber(b)) return warnIfUndef(Value{}, a, "%", b, pos);
            return Value{std::fmod(std::get<double>(a), std::get<double>(b))};
        }
        case NodeKind::ExponentOp: {
            // Plain pow(), again with no zero special-case: 0^-1 is inf.
            if (!isNumber(a) || !isNumber(b)) return warnIfUndef(Value{}, a, "^", b, pos);
            return Value{std::pow(std::get<double>(a), std::get<double>(b))};
        }
        case NodeKind::EqualityOp:
            return Value{oscEqual(a, b)};
        case NodeKind::InequalityOp:
            return Value{!oscEqual(a, b)};
        case NodeKind::GreaterThanOp: {
            if (!oscComparable(a, b)) {
                warn("undefined operation (" + oscTypeName(a) + " > " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            auto gt = valueLess(b, a);
            return gt ? Value{*gt} : Value{};
        }
        case NodeKind::GreaterThanOrEqualOp: {
            if (!oscComparable(a, b)) {
                warn("undefined operation (" + oscTypeName(a) + " >= " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            auto gt = valueLess(b, a);
            return gt ? Value{*gt || oscEqual(a, b)} : Value{};
        }
        case NodeKind::LessThanOp: {
            if (!oscComparable(a, b)) {
                warn("undefined operation (" + oscTypeName(a) + " < " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            auto lt = valueLess(a, b);
            return lt ? Value{*lt} : Value{};
        }
        case NodeKind::LessThanOrEqualOp: {
            if (!oscComparable(a, b)) {
                warn("undefined operation (" + oscTypeName(a) + " <= " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            auto lt = valueLess(a, b);
            return lt ? Value{*lt || oscEqual(a, b)} : Value{};
        }
        // Real OpenSCAD added these in PR #4833 (merged 2025-03-14, "Bitwise
        // operators. Fixes #3345."): both operands truncate-to-int64 (real
        // OpenSCAD's own Value::toInteger()/toInt64(), Value.cc), operate in
        // int64_t two's-complement arithmetic, then cast back to double --
        // matching real OpenSCAD's own storage (no separate integer type;
        // "operates on ... values stored as ordinary OpenSCAD numbers," per
        // the PR description). `bool` is a distinct type from number here
        // exactly as everywhere else in this file, never coerced -- a
        // `bool`/`string`/etc. operand is an "undefined operation" warning,
        // per real OpenSCAD's own `type() == Type::NUMBER` gate.
        case NodeKind::BitwiseOrOp: {
            if (!isNumber(a) || !isNumber(b)) {
                warn("undefined operation (" + oscTypeName(a) + " | " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            return Value{static_cast<double>(toBitwiseInt64(a) | toBitwiseInt64(b))};
        }
        case NodeKind::BitwiseAndOp: {
            if (!isNumber(a) || !isNumber(b)) {
                warn("undefined operation (" + oscTypeName(a) + " & " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            return Value{static_cast<double>(toBitwiseInt64(a) & toBitwiseInt64(b))};
        }
        case NodeKind::BitwiseShiftLeftOp: {
            if (!isNumber(a) || !isNumber(b)) {
                warn("undefined operation (" + oscTypeName(a) + " << " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            const std::int64_t rhs = toBitwiseInt64(b);
            if (rhs < 0) {
                warn("negative shift", &pos);
                return Value{};
            }
            if (rhs >= 64) {
                warn("shift too large", &pos);
                return Value{};
            }
            return Value{static_cast<double>(toBitwiseInt64(a) << rhs)};
        }
        case NodeKind::BitwiseShiftRightOp: {
            if (!isNumber(a) || !isNumber(b)) {
                warn("undefined operation (" + oscTypeName(a) + " >> " + oscTypeName(b) + ")", &pos);
                return Value{};
            }
            const std::int64_t rhs = toBitwiseInt64(b);
            if (rhs < 0) {
                warn("negative shift", &pos);
                return Value{};
            }
            if (rhs >= 64) {
                warn("shift too large", &pos);
                return Value{};
            }
            // Arithmetic (sign-propagating) right shift for a negative lhs
            // is well-defined by the C++20 standard for signed integer
            // types -- the same underlying operation real OpenSCAD's own
            // C++ compiles `int64_t >> rhs` to, so no separate sign-fixup
            // is needed here to match it.
            return Value{static_cast<double>(toBitwiseInt64(a) >> rhs)};
        }
        default:
            throw std::logic_error(std::string("Evaluator::applyBinaryOp: NodeKind '") + oscad::nodeKindName(kind) +
                                    "' is not a binary operator");
    }
}

Value Evaluator::applyUnaryOp(oscad::NodeKind kind, const Value& v, const oscad::Position& pos) {
    using oscad::NodeKind;
    switch (kind) {
        case NodeKind::UnaryMinusOp:
            if (std::holds_alternative<ListPtr>(v)) return scale(-1.0, v);
            if (isNumber(v)) return Value{-std::get<double>(v)};
            warn("undefined operation (-" + oscTypeName(v) + ")", &pos);
            return Value{};
        case NodeKind::LogicalNotOp:
            return Value{!truthy(v)};
        case NodeKind::BitwiseNotOp:
            if (!isNumber(v)) {
                warn("undefined operation (~" + oscTypeName(v) + ")", &pos);
                return Value{};
            }
            return Value{static_cast<double>(~toBitwiseInt64(v))};
        default:
            throw std::logic_error(std::string("Evaluator::applyUnaryOp: NodeKind '") + oscad::nodeKindName(kind) +
                                    "' is not a unary operator");
    }
}

Value Evaluator::applyIndexAccess(const Value& obj, const Value& idx) {
    if (const ListPtr* l = std::get_if<ListPtr>(&obj)) {
        if (const double* d = std::get_if<double>(&idx)) {
            const int i = static_cast<int>(*d);
            if (i < 0 || !*l || static_cast<size_t>(i) >= (*l)->items.size()) return Value{};
            return (*l)->items[static_cast<size_t>(i)];
        }
        return Value{};
    }
    if (const SharedString* s = std::get_if<SharedString>(&obj)) {
        if (const double* d = std::get_if<double>(&idx)) {
            const int i = static_cast<int>(*d);
            if (i < 0) return Value{};
            // The i-th CHARACTER. Taking byte i split a multi-byte one and
            // handed back half of it, which then failed to decode at the
            // boundary -- an error, not merely a wrong answer.
            std::string ch = utf8CharAt(*s, static_cast<size_t>(i));
            if (ch.empty()) return Value{};
            return Value{std::move(ch)};
        }
        return Value{};
    }
    if (const OscRange* r = std::get_if<OscRange>(&obj)) {
        if (const double* d = std::get_if<double>(&idx)) {
            const int i = static_cast<int>(*d);
            if (i == 0) return Value{r->start};
            if (i == 1) return Value{r->step};
            if (i == 2) return Value{r->end};
        }
        return Value{};
    }
    if (const ObjectPtr* o = std::get_if<ObjectPtr>(&obj)) {
        if (const SharedString* key = std::get_if<SharedString>(&idx); key && *o) {
            if (const Value* v = (*o)->find(*key)) return *v;
        }
        return Value{};
    }
    return Value{};
}

Value Evaluator::applyMemberAccess(const Value& obj, const std::string& member) {
    if (const ListPtr* l = std::get_if<ListPtr>(&obj); l && *l) {
        std::optional<int> idx = swizzleIndex(member);
        if (idx && static_cast<size_t>(*idx) < (*l)->items.size()) return (*l)->items[static_cast<size_t>(*idx)];
        return Value{};
    }
    if (const ObjectPtr* o = std::get_if<ObjectPtr>(&obj); o && *o) {
        if (const Value* v = (*o)->find(member)) return *v;
        return Value{};
    }
    return Value{};
}

} // namespace oscadeval
