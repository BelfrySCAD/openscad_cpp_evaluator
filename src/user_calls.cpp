#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/bytecode_compiler.hpp"
#include "openscad_cpp_evaluator/bytecode_vm.hpp"
#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/function_builtins.hpp"
#include "openscad_cpp_evaluator/import_builtin.hpp"

#include <cstdlib>

namespace oscadeval {

const CompiledChunk* Evaluator::lookupOrCompileChunk(const oscad::FunctionDeclaration& decl) {
    auto it = chunkCache_.find(&decl);
    if (it == chunkCache_.end()) {
        it = chunkCache_.emplace(&decl, tryCompileFunction(decl, scopeTable_, coverage_)).first;
        if (it->second) warnUndefinedEscapes(*it->second);
        if (it->second) flattenNestedLiterals(*it->second);
    }
    if (!it->second) return nullptr;
    // Compilation itself is cached forever above (never depends on
    // debugger state); ELIGIBILITY to actually use that compiled chunk
    // right now is re-checked every call instead -- see chunkEligibleNow's
    // own doc comment for why that's still cheap (no debugger: one bool
    // check; fast-continue mode: a handful of integer comparisons against
    // whatever breakpoints happen to be set right now).
    return chunkEligibleNow(*it->second) ? &*it->second : nullptr;
}

const CompiledChunk* Evaluator::lookupCompiledLiteralChunk(const oscad::FunctionLiteral& node) const {
    auto it = literalChunkCache_.find(&node);
    if (it == literalChunkCache_.end()) return nullptr;
    return chunkEligibleNow(it->second) ? &it->second : nullptr;
}

const CompiledChunk* Evaluator::lookupOrCompileModuleChunk(const oscad::ModuleDeclaration& decl) {
    auto it = moduleChunkCache_.find(&decl);
    if (it == moduleChunkCache_.end()) {
        it = moduleChunkCache_.emplace(&decl, tryCompileModuleBody(decl, scopeTable_, coverage_)).first;
        if (it->second) warnUndefinedEscapes(*it->second);
        if (it->second) flattenNestedLiterals(*it->second);
    }
    if (!it->second) return nullptr;
    return chunkEligibleNow(*it->second) ? &*it->second : nullptr;
}

void Evaluator::flattenNestedLiterals(CompiledChunk& chunk) {
    for (auto& [litNode, litChunk] : chunk.nestedLiterals) {
        flattenNestedLiterals(litChunk);
        literalChunkCache_.emplace(litNode, std::move(litChunk));
    }
    chunk.nestedLiterals.clear();
}

Value Evaluator::evalExprMaybeCompiled(const oscad::Expression& node, EvalContext& ctx) {
    if (!useBytecodeVm() || !inResolvePass_) return evalExpr(node, ctx);
    auto it = stmtExprChunkCache_.find(&node);
    if (it == stmtExprChunkCache_.end()) {
        it = stmtExprChunkCache_.emplace(&node, tryCompileStatementExpr(node, scopeOfNode(node), scopeTable_, coverage_)).first;
        if (it->second) warnUndefinedEscapes(*it->second);
        // A zero-capture closure literal (e.g. `x = function(y) y + 1;`)
        // still reaches chunk.nestedLiterals even though it never touches
        // closureSites (see tryCompileStatementExpr's own doc comment: only
        // a CAPTURES-HAVING closure is refused) -- flatten it into
        // literalChunkCache_ exactly like lookupOrCompileChunk does, so a
        // later call to that closure value can run compiled too.
        if (it->second) flattenNestedLiterals(*it->second);
    }
    if (!it->second || !chunkEligibleNow(*it->second)) return evalExpr(node, ctx);
    return runCompiledExprChunk(*this, *it->second, ctx);
}

bool Evaluator::tryRunCompiledAssignmentBlock(const std::vector<const oscad::ASTNode*>& assignments,
                                               EvalContext& ctx) {
    if (assignments.empty() || !useBytecodeVm() || !inResolvePass_) return false;
    auto* first = static_cast<const oscad::Assignment*>(assignments.front());
    auto it = assignBlockChunkCache_.find(first);
    if (it == assignBlockChunkCache_.end()) {
        std::vector<const oscad::Assignment*> assigns;
        assigns.reserve(assignments.size());
        for (const oscad::ASTNode* n : assignments) assigns.push_back(static_cast<const oscad::Assignment*>(n));
        it = assignBlockChunkCache_.emplace(first, tryCompileAssignmentBlock(assigns, scopeTable_, scopeOfNode(*first), coverage_)).first;
        if (it->second) warnUndefinedEscapes(*it->second);
        if (it->second) flattenNestedLiterals(*it->second);
    }
    if (!it->second || !chunkEligibleNow(*it->second)) return false;
    runCompiledAssignmentBlock(*this, *it->second, ctx);
    return true;
}

bool Evaluator::tryRunCompiledChildren(const std::vector<const oscad::ASTNode*>& children, EvalContext& ctx) {
    if (children.empty() || !useBytecodeVm() || !inResolvePass_) return false;
    const CompiledChunk* chunk = lookupOrCompileChildrenListChunk(children);
    if (!chunk) return false;
    runCompiledModuleBody(*this, *chunk, ctx);
    return true;
}

// The cache-lookup half of tryRunCompiledChildren, shared with
// Op::CallChildren's own runtime handler (bytecode_vm.cpp) -- both need
// exactly this "list -> eligible chunk or nullptr" step, differing only
// in how they then RUN the chunk (native runCompiledModuleBody reentry
// here, a direct vmCallStack_ push there). Caller is responsible for the
// useBytecodeVm()/inResolvePass_ gate (see childrenListChunkCache_'s own
// doc comment for why the pass gate is load-bearing, not defensive).
const CompiledChunk* Evaluator::lookupOrCompileChildrenListChunk(const std::vector<const oscad::ASTNode*>& children) {
    const oscad::ASTNode* first = children.front();
    const auto key = std::make_pair(first, children.size());
    auto it = childrenListChunkCache_.find(key);
    if (it == childrenListChunkCache_.end()) {
        it = childrenListChunkCache_.emplace(key, tryCompileChildrenList(children, scopeTable_, scopeOfNode(*first), coverage_)).first;
        if (it->second) warnUndefinedEscapes(*it->second);
        if (it->second) flattenNestedLiterals(*it->second);
    }
    if (!it->second || !chunkEligibleNow(*it->second)) return nullptr;
    return &*it->second;
}

const Value* Evaluator::findUpvalue(const oscad::ASTNode* targetDecl, int slot) const {
    // Walks upvalueParent links, NOT a blind scan of callStack_ -- see
    // that field's own doc comment for the real bug this distinction
    // fixes (a closure passed through an unrelated, isolating
    // intermediary function must NOT see the enclosing call's locals,
    // even though that call is still technically active on the stack).
    if (callStack_.empty()) return nullptr;
    int idx = static_cast<int>(callStack_.size()) - 1;
    while (idx >= 0) {
        const CallStackFrame& frame = callStack_[static_cast<size_t>(idx)];
        if (frame.declNode == targetDecl && frame.vmFrame) {
            const auto* vmFrame = static_cast<const VmFrame*>(frame.vmFrame);
            if (static_cast<size_t>(slot) < vmFrame->slots.size()) return &vmFrame->slots[static_cast<size_t>(slot)];
            return nullptr;
        }
        idx = frame.upvalueParent;
    }
    return nullptr;
}

namespace {
std::optional<bool> g_bytecodeVmOverride;
}

bool Evaluator::bytecodeVmEnabled() {
    if (g_bytecodeVmOverride.has_value()) return *g_bytecodeVmOverride;
    static const bool enabled = [] {
        const char* v = std::getenv("OSCAD_BYTECODE_VM");
        return v == nullptr || std::string(v) != "0";
    }();
    return enabled;
}

void Evaluator::setBytecodeVmEnabledForTesting(std::optional<bool> enabled) { g_bytecodeVmOverride = enabled; }

std::unique_ptr<VmFrame> Evaluator::acquireVmFrame() {
    if (!vmFramePool_.empty()) {
        auto frame = std::move(vmFramePool_.back());
        vmFramePool_.pop_back();
        return frame;
    }
    return std::make_unique<VmFrame>();
}

void Evaluator::releaseVmFrame(std::unique_ptr<VmFrame> frame) {
    frame->stack.clear();
    frame->slots.clear();
    frame->bound.clear();
    // A REUSED (pooled) frame does NOT get VmFrame's own default member
    // initializers re-applied -- those only fire for a genuinely fresh
    // std::make_unique<VmFrame>() (acquireVmFrame's own empty-pool
    // fallback). Only pushBracketedModuleFrame ever sets ownsModuleSplice
    // true (and moduleRandsBefore/moduleSpliceCallNode alongside it); no
    // OTHER push site (pushBareFrame, pushBracketedCallFrame,
    // runCompiledFunction(FromBound), a parameter default's own frame)
    // ever resets it back to false. Without this, a frame released here
    // after owning a module's own splice, then reacquired later for an
    // ordinary FUNCTION call, keeps ownsModuleSplice=true -- if THAT
    // function call is later torn down by an exception (teardownVmCall
    // StackDownTo), its own `if (frame->ownsModuleSplice) treeStack_.
    // pop_back();` fires for a frame that never pushed a treeStack_ entry
    // of its own, silently popping one too many and corrupting treeStack_
    // for everything after. Caught for real via a heap-buffer-overflow
    // (ASan) inside teardownVmCallStackDownTo's own treeStack_.pop_back(),
    // triggered by BOSL2's poly_roots() -- a non-tail self-recursive
    // function, reusing a frame previously released by an earlier,
    // unrelated MODULE call -- throwing partway through.
    frame->ownsModuleSplice = false;
    frame->moduleRandsBefore = 0;
    frame->moduleSpliceCallNode = nullptr;
    vmFramePool_.push_back(std::move(frame));
}

BoundArgs Evaluator::bindArgs(const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params,
                               const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx) {
    BoundArgs result;
    result.reserve(arguments.size());
    size_t positionalIdx = 0;
    const size_t nparams = params.size();
    bool warnedExtra = false;
    ArgWarningTracker tracker;
    for (const auto& argPtr : arguments) {
        if (argPtr->kind() == oscad::NodeKind::NamedArgument) {
            auto& a = static_cast<const oscad::NamedArgument&>(*argPtr);
            const std::string& name = a.name->name;
            warnNamedArg(*this, tracker.named(name, declaresParam(params, name)), name, &argPtr->position());
            result.set(name, evalExprMaybeCompiled(*a.expr, ctx));
        } else {
            auto& a = static_cast<const oscad::PositionalArgument&>(*argPtr);
            // OpenSCAD's rule (Parameters::parse): a positional argument takes
            // the next parameter not ALREADY bound, so `f(a=1, b=2, 3)` binds c,
            // not a (BelfrySCAD #1128).
            while (positionalIdx < nparams && result.find(params[positionalIdx]->name->name)) ++positionalIdx;
            if (positionalIdx < nparams) {
                tracker.positional(params[positionalIdx]->name->name);
                result.set(params[positionalIdx]->name->name, evalExprMaybeCompiled(*a.expr, ctx));
            } else if (!warnedExtra) {
                // Once per call, like the reference's warned_for_extra_arguments.
                warnTooManyPositionalArgs(*this, &argPtr->position());
                warnedExtra = true;
            }
            ++positionalIdx;
        }
    }
    return result;
}

BoundArgs Evaluator::bindValueArgs(const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params,
                                    std::vector<std::pair<std::optional<std::string>, Value>> args,
                                    const oscad::Position* pos) {
    // bindArgs, line for line, over values instead of argument expressions.
    BoundArgs result;
    result.reserve(args.size());
    size_t positionalIdx = 0;
    const size_t nparams = params.size();
    bool warnedExtra = false;
    ArgWarningTracker tracker;
    for (auto& [name, value] : args) {
        if (name) {
            warnNamedArg(*this, tracker.named(*name, declaresParam(params, *name)), *name, pos);
            result.set(*name, std::move(value));
        } else {
            while (positionalIdx < nparams && result.find(params[positionalIdx]->name->name)) ++positionalIdx;
            if (positionalIdx < nparams) {
                tracker.positional(params[positionalIdx]->name->name);
                result.set(params[positionalIdx]->name->name, std::move(value));
            } else if (!warnedExtra) {
                warnTooManyPositionalArgs(*this, pos);
                warnedExtra = true;
            }
            ++positionalIdx;
        }
    }
    return result;
}

EvalContext Evaluator::callCtxFor(const oscad::ASTNode& decl, EvalContext& ctx, const oscad::Scope* scope,
                                   std::shared_ptr<const ChildrenNodeList> childrenNodes,
                                   const EvalContext* childrenCallerCtx, bool* usedChildCtx,
                                   const std::shared_ptr<TrailView<Value>>& capturedLet) {
    // A closure's own captured environment (capturedLet, non-null for
    // every interpreter-evaluated FunctionLiteral -- see expr_eval.cpp's
    // own FunctionLiteral case) is always the correct root for this call,
    // full stop -- checked BEFORE the live-call-stack walk below.
    // callCtxFromCapturedLet roots the new scope at `capturedLet` itself,
    // never at `ctx.let_`, so it's already correct regardless of whether
    // `ctx` (the CALLER's own context) happens to be ancestor-linked back
    // to the closure's declaring call or not. That distinction matters in
    // exactly the case the live-frame walk below gets wrong: a closure
    // declared inside function A, passed as a Value into a plain function
    // B, and invoked from inside B's body. B's own ctx is isolated from
    // A's (an ordinary call boundary, see EvalContext::callCtx's own
    // isolate=true), so even though A's own frame may still be technically
    // live on callStack_ (matching the containment check below) and this
    // WOULD take the childCtx() branch, `ctx.childCtx()` continues B's own
    // (isolated) ancestry, not A's -- silently losing every variable the
    // closure captured from A. Skipping straight to capturedLet avoids
    // this regardless of which frames happen to still be live.
    if (capturedLet) {
        if (usedChildCtx) *usedChildCtx = false;
        return ctx.callCtxFromCapturedLet(capturedLet, scope, std::nullopt, std::move(childrenNodes), childrenCallerCtx);
    }
    // Was a full callStack_ scan (every frame, checking THAT frame's own
    // declPosition for span containment) -- see activeDeclRefcount_'s own
    // doc comment (evaluator.hpp) for why iterating its DISTINCT keys
    // instead is exactly equivalent, not an approximation: containment for
    // a given declaration depends only on that declaration's own
    // (compile-time-fixed) position, never on which of its possibly-many
    // active occurrences on callStack_ is checked, so deduplicating by
    // declaration identity changes nothing observable -- only how many
    // checks a deeply/self-recursive call chain (the overwhelmingly common
    // shape once Stage 1/2 made deep recursion possible at all) needs to
    // do: a small, roughly-constant number of DISTINCT active
    // declarations, not one check per active call.
    const oscad::Position& declPos = decl.position();
    for (const auto& [activeDecl, count] : activeDeclRefcount_) {
        const oscad::Position* outer = &activeDecl->position();
        // Integer span test first: it rejects almost every candidate, and the
        // origin compare it used to follow is a string compare per active
        // declaration per call.
        const bool sameSpan = (outer->start_offset == declPos.start_offset && outer->end_offset == declPos.end_offset);
        if (sameSpan || outer->start_offset > declPos.start_offset || declPos.end_offset > outer->end_offset) continue;
        if (outer->origin != declPos.origin) continue;
        {
            if (usedChildCtx) *usedChildCtx = true;
            return ctx.childCtx(scope, std::nullopt, std::move(childrenNodes), childrenCallerCtx);
        }
    }
    if (usedChildCtx) *usedChildCtx = false;
    return ctx.callCtx(scope, std::nullopt, std::move(childrenNodes), childrenCallerCtx);
}

std::optional<EvalContext> Evaluator::isolatedCallCtxFor(const oscad::ASTNode& declNode, EvalContext& ctx,
                                                          const std::shared_ptr<TrailView<Value>>& capturedLet) {
    // `declNode.scope()`, not `ctx.scope` -- matches every other call-
    // resolution function's own `fnScope = decl.scope() ? decl.scope() :
    // ctx.scope` pattern (evalUserFunction/evalUserFunctionFromBound/
    // evalFunctionLiteral/evalFunctionLiteralFromBound). Mismatching here
    // was invisible until a captures-having FunctionLiteral's own body
    // could ever actually be trampolined into (Op::MakeClosure's own
    // registration -- bytecode_compiler.cpp's FunctionLiteral case): a
    // self-referential closure's free-variable resolution can fall through
    // to evalIdentifier's ctx.scope->lookupVariable() fallback (see its own
    // doc comment, expr_eval.cpp), which needs the CALLEE's own lexical
    // scope to walk outward from -- the caller's scope at the call site
    // has no relation to it at all.
    bool usedChildCtx = false;
    const oscad::Scope* declScope = ctx.scopeOf(declNode) ? ctx.scopeOf(declNode) : ctx.scope;
    EvalContext result = callCtxFor(declNode, ctx, declScope, nullptr, nullptr, &usedChildCtx, capturedLet);
    if (usedChildCtx) return std::nullopt;
    return result;
}

void Evaluator::applyDefaults(const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params,
                               const BoundArgs& bound, EvalContext& childCtx) {
    std::optional<EvalContext> defaultCtx;
    for (const auto& param : params) {
        const std::string& pname = param->name->name;
        // `bound` (bindArgs' own return value), not childCtx.let_/dyn, is
        // the source of truth for "did the caller actually supply this
        // name" -- see this function's own header doc comment for why
        // checking dyn/let_ directly is wrong either way.
        if (bound.count(pname)) continue;
        const bool isDyn = !pname.empty() && pname[0] == '$';
        if (!param->defaultValue) {
            if (isDyn) {
                childCtx.dyn->set(pname, Value{});
            } else {
                childCtx.let_->set(pname, Value{});
            }
            continue;
        }
        if (!defaultCtx) {
            EvalContext dc;
            dc.scope = childCtx.scope;
            dc.dyn = childCtx.dyn; // shared -- a default expression can't mutate $-vars
            dc.let_ = childCtx.let_->openChild(/*isolate=*/true); // empty: no caller locals, no sibling params
            dc.dynPositions = childCtx.dynPositions;
            dc.dynExplicit = childCtx.dynExplicit;
            dc.color = childCtx.color;
            dc.childrenNodes = childCtx.childrenNodes;
            dc.childrenCallerCtx = childCtx.childrenCallerCtx;
            defaultCtx = std::move(dc);
        }
        Value v = evalExprMaybeCompiled(*param->defaultValue, *defaultCtx);
        if (isDyn) {
            childCtx.dyn->set(pname, std::move(v));
        } else {
            childCtx.let_->set(pname, std::move(v));
        }
    }
}

void Evaluator::bindCallArgsInto(const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params,
                                  BoundArgs bound, EvalContext& childCtx) {
    for (auto& [k, v] : bound) {
        if (!k.empty() && k[0] == '$') {
            childCtx.dyn->set(k, std::move(v));
        } else {
            childCtx.let_->set(k, std::move(v));
        }
    }
    applyDefaults(params, bound, childCtx);
}

EvalContext Evaluator::buildModuleChildCtx(const oscad::ModuleDeclaration& decl, const oscad::ModularCall& call,
                                            EvalContext& ctx, BoundArgs bound,
                                            const std::shared_ptr<TrailView<Value>>& capturedLet) {
    return buildModuleChildCtx(decl, call.children, ctx, std::move(bound), capturedLet);
}

EvalContext Evaluator::buildModuleChildCtx(const oscad::ModuleDeclaration& decl,
                                            const std::vector<std::unique_ptr<oscad::ASTNode>>& children,
                                            EvalContext& ctx, BoundArgs bound,
                                            const std::shared_ptr<TrailView<Value>>& capturedLet) {
    const oscad::Scope* childScope = ctx.scopeOf(decl) ? ctx.scopeOf(decl) : ctx.scope;

    // Expanded, so a children(..., separate=true) in this block becomes one
    // real statement per child it selects -- which is what makes $children
    // below count them and children(i) index them.
    auto childrenNodes = std::make_shared<ChildrenNodeList>(expandChildStatements(children, ctx));

    EvalContext childCtx = callCtxFor(decl, ctx, childScope, childrenNodes, &ctx, nullptr, capturedLet);
    // callCtx reset this to false; carry the CALLER's value across so
    // enterUserCall can tell a forwarded child from a recursive call.
    childCtx.viaChildren = ctx.viaChildren;

    // $children counts module-instantiation child *statements* passed in
    // `{}`, not the number of geometries they produce -- e.g. children()
    // counts as one child even if it forwards zero bodies.
    int childrenCount = 0;
    for (const oscad::ASTNode* c : *childrenNodes) {
        if (c->kind() != oscad::NodeKind::Assignment && c->kind() != oscad::NodeKind::ModuleDeclaration &&
            c->kind() != oscad::NodeKind::FunctionDeclaration) {
            ++childrenCount;
        }
    }
    childCtx.dyn->set("$children", Value{static_cast<double>(childrenCount)});

    for (auto& [k, v] : bound) {
        if (!k.empty() && k[0] == '$') {
            childCtx.dyn->set(k, std::move(v));
        } else {
            childCtx.let_->set(k, std::move(v));
        }
    }
    applyDefaults(decl.parameters, bound, childCtx);

    // OpenSCAD's $parent_modules is the user modules on the stack INCLUDING
    // this one -- 1 in a module called from top level.
    // moduleCallDepth_ (maintained incrementally by enterUserCall/
    // exitUserCall*) counts the Module frames already on callStack_, and
    // this call's own frame isn't pushed yet, hence + 1. This read one lower
    // than OpenSCAD, so BOSL2's `$parent_modules > 0` guards in
    // no_children()/req_children() never fired for a top-level call.
    childCtx.dyn->set("$parent_modules", Value{static_cast<double>(moduleCallDepth_ + 1)});
    return childCtx;
}

void Evaluator::runModuleBodyNative(const oscad::ModuleDeclaration& decl, EvalContext& childCtx,
                                     const oscad::Position* callPos, const std::string* name) {
    const std::string& frameName = name ? *name : decl.name->name;
    // Guards against a genuinely (non-tail) recursive user module the same
    // way evalUserFunctionCore's own guard does for functions (evaluator.hpp)
    // -- each logical module call HERE is a real, unavoidable C++ recursive
    // call (evalModularCall -> evalUserModule -> evalChildren ->
    // evalStatement -> evalModularCall -> ...), so a deep enough one
    // silently overflows the native stack with no exception to catch.
    // Confirmed present for a plain, closure-free `module recur(n) { if
    // (n>0) recur(n-1); else cube(1); }` -- segfaults around depth 5000 on
    // an ordinary desktop build. Recursive tree/pattern-generator modules
    // are a real, common pattern (not just an adversarial script), so this
    // is reachable in practice. Shares kMaxUserCallDepth AND callStack_
    // itself with the function-side guard: a function recursing into a
    // module recursing into a function is the same hazard regardless of
    // which kind of frame is on top. This guard -- unlike the compiled
    // path's own (see pushBracketedModuleFrame, bytecode_vm.cpp,
    // skipDepthGuard) -- stays exactly as-is: this IS still a genuine
    // native recursive call, so native stack margin still matters here.
    // Uses enterUserCall/exitUserCall* (not a hand-rolled profileEnter/
    // callStack_.push_back) so this bracket is identical in shape to the
    // compiled path's own (evalUserModule, below) -- one shared mechanism,
    // not two that could drift.
    UserCallHandle h = enterUserCall(frameName, decl, /*bodyExpr=*/nullptr, childCtx, callPos,
                                       /*upvalueParent=*/-1, /*skipDepthGuard=*/false, CallStackFrame::Kind::Module);
    try {
        evalChildren(decl.children, childCtx);
    } catch (...) {
        exitUserCallException(h);
        throw;
    }
    exitUserCallSuccess(frameName, h, Value{}, /*fireReturnHook=*/false);
}

void Evaluator::evalUserModule(const oscad::ModuleDeclaration& decl, const oscad::ModularCall& call, EvalContext& ctx,
                               const std::shared_ptr<TrailView<Value>>& capturedLet) {
    auto bound = bindArgs(decl.parameters, call.arguments, ctx);
    EvalContext childCtx = buildModuleChildCtx(decl, call, ctx, std::move(bound), capturedLet);
    runUserModuleBody(decl, childCtx, &call.position(), decl.name->name.empty() ? &call.name->name : nullptr);
}

void Evaluator::runUserModuleBody(const oscad::ModuleDeclaration& decl, EvalContext& childCtx,
                                  const oscad::Position* callPos, const std::string* name) {
    const std::string& frameName = name ? *name : decl.name->name;
    const CompiledChunk* chunk = useBytecodeVm() ? lookupOrCompileModuleChunk(decl) : nullptr;
    if (!chunk) {
        runModuleBodyNative(decl, childCtx, callPos, name);
        return;
    }
    // Unlike runModuleBodyNative, this bracket wraps runCompiledModuleBody
    // instead of evalChildren -- but it's still REQUIRED here, even though
    // runCompiledModuleBody's own frame is bare (see its own doc comment):
    // this call site IS the "outer caller" that bare frame assumes already
    // did the bracketing (mirrors evalUserFunctionCore's own unconditional
    // enterUserCall wrapping BOTH its compiled and native branches
    // uniformly). Skipping it here was a real bug caught by
    // UserModule.NestedModuleSeesReassignedParameterViaClosure hanging --
    // without `decl`'s own CallStackFrame on callStack_, callCtxFor's own
    // span-containment closure search (used by a module declared INSIDE
    // this one's body) can never find it, silently misclassifying every
    // such lookup.
    UserCallHandle h = enterUserCall(frameName, decl, /*bodyExpr=*/nullptr, childCtx, callPos,
                                       /*upvalueParent=*/-1, /*skipDepthGuard=*/false, CallStackFrame::Kind::Module);
    try {
        runCompiledModuleBody(*this, *chunk, childCtx);
    } catch (...) {
        exitUserCallException(h);
        throw;
    }
    exitUserCallSuccess(frameName, h, Value{}, /*fireReturnHook=*/false);
}

// -- Tail-call optimization (interpreter path) -----------------------------
//
// See these functions' own declarations in evaluator.hpp for the full
// design rationale (mirrors upstream real OpenSCAD's own
// FunctionCall::evaluate()/simplify_function_body trampoline, with the
// isolated-hop-only restriction this port's stack-scanning closure lookup
// requires).

std::optional<Evaluator::TailStep> Evaluator::tryTailStepFor(
    const std::string& calleeName, const oscad::ASTNode& declNode,
    const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params, const oscad::Expression& body,
    bool hasCompiledChunk, const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx,
    const oscad::Position& callPos, const std::shared_ptr<TrailView<Value>>& capturedLet) {
    if (hasCompiledChunk) return std::nullopt;
    const oscad::Scope* fnScope = ctx.scopeOf(declNode) ? ctx.scopeOf(declNode) : ctx.scope;
    bool usedChildCtx = false;
    EvalContext childCtx = callCtxFor(declNode, ctx, fnScope, nullptr, nullptr, &usedChildCtx, capturedLet);
    if (usedChildCtx) return std::nullopt;
    bindCallArgsInto(params, bindArgs(params, arguments, ctx), childCtx);
    TailStep step;
    step.nextExpr = &body;
    step.ctx = std::move(childCtx);
    step.isNewLogicalCall = true;
    step.calleeName = calleeName;
    step.calleeDecl = &declNode;
    step.callPos = &callPos;
    return step;
}

std::variant<Value, Evaluator::TailStep, Evaluator::NotTailStep> Evaluator::simplifyTailStep(
    const oscad::Expression& node, EvalContext& ctx) {
    switch (node.kind()) {
        // Each of these 5 cases duplicates its evalExpr counterpart's own
        // debug checkpoints too -- a tail-position ternary/let/echo/assert/
        // call would otherwise silently lose the stops the reference (which
        // has no TCO at all) fires on every hop.
        case oscad::NodeKind::TernaryOp: {
            auto& n = static_cast<const oscad::TernaryOp&>(node);
            checkDebug(n, ctx);
            const oscad::Expression* branch = truthy(evalExpr(*n.condition, ctx)) ? n.trueExpr.get() : n.falseExpr.get();
            coverHit(*branch); // the tail trampoline bypasses evalExpr's own TernaryOp case
            checkDebug(*branch, ctx, /*forced=*/false, /*exprLevel=*/true);
            TailStep step;
            step.nextExpr = branch;
            step.ctx = ctx;
            return step;
        }
        case oscad::NodeKind::LetOp: {
            auto& n = static_cast<const oscad::LetOp&>(node);
            EvalContext childCtx = ctx.letChildCtx();
            for (size_t i = 0; i < n.assignments.size(); ++i) {
                const auto& assign = n.assignments[i];
                checkDebug(*assign, childCtx);
                Value v = evalExpr(*assign->expr, childCtx);
                if (repeatsEarlierLetName(n.assignments, i))
                    warnDuplicateLet(assign->name->name, v, &n.position());
                else
                    bindLetName(childCtx, assign->name->name, v);
            }
            TailStep step;
            step.nextExpr = n.body.get();
            step.ctx = std::move(childCtx);
            return step;
        }
        case oscad::NodeKind::EchoOp: {
            auto& n = static_cast<const oscad::EchoOp&>(node);
            checkDebug(n, ctx);
            doEcho(n.arguments, ctx);
            TailStep step;
            step.nextExpr = n.body.get();
            step.ctx = ctx;
            return step;
        }
        case oscad::NodeKind::AssertOp: {
            // Mirrors evalAssertExpr.
            auto& n = static_cast<const oscad::AssertOp&>(node);
            checkDebug(n, ctx);
            evalAssert(n.arguments, n, ctx, /*maybeCompiled=*/false);
            TailStep step;
            step.nextExpr = n.body.get();
            step.ctx = ctx;
            return step;
        }
        case oscad::NodeKind::PrimaryCall: {
            auto& n = static_cast<const oscad::PrimaryCall&>(node);
            const oscad::Identifier* leftId = (n.left->kind() == oscad::NodeKind::Identifier)
                                                   ? static_cast<const oscad::Identifier*>(n.left.get())
                                                   : nullptr;

            // import/builtins: nothing evaluated yet (name-only checks),
            // safe to delegate to the existing evalFunctionCall wholesale
            // -- neither ever trampolines, matching upstream's own
            // BuiltinFunction early-return via a genuine call.
            if (leftId && (leftId->name == "import" || isBuiltinFunctionName(leftId->name))) {
                return Value{evalFunctionCall(n, ctx)};
            }

            if (leftId) {
                const oscad::ASTNode* declNode = ctx.scope->lookupFunction(leftId->name);
                if (declNode && declNode->kind() == oscad::NodeKind::FunctionDeclaration) {
                    const auto& decl = static_cast<const oscad::FunctionDeclaration&>(*declNode);
                    // Expression-level: a call sitting inside a larger
                    // statement is not its own statement, and pausing here
                    // as well as at the statement makes a breakpoint on
                    // that line fire twice per execution.
                    checkDebug(n, ctx, /*forced=*/false, /*exprLevel=*/false, /*callSite=*/true); // call-site stop, per hop
                    const bool hasChunk = useBytecodeVm() && lookupOrCompileChunk(decl) != nullptr;
                    std::optional<TailStep> step = tryTailStepFor(leftId->name, decl, decl.parameters, *decl.expr,
                                                                   hasChunk, n.arguments, ctx, n.position());
                    if (step) return std::move(*step);
                    // Not eligible (closure-nested or compiled) -- a real
                    // call, same as evalFunctionCall would have made for
                    // this same resolved decl. n.left is never
                    // re-evaluated here (a plain Identifier lookup has no
                    // side effects to duplicate).
                    return Value{evalUserFunction(leftId->name, decl, n.arguments, ctx, &n)};
                }
            }

            // Function-literal *value* callee -- resolve n.left/leftId
            // exactly once (matching evalFunctionCall's own
            // warnIfUndef=false probe), then either trampoline or call it
            // directly. Never re-evaluate n.left below this point -- it
            // may itself be an arbitrary (side-effecting) expression.
            Value funcVal = leftId ? evalIdentifier(leftId->name, &leftId->position(), ctx, false) : evalExpr(*n.left, ctx);
            if (const auto* ref = std::get_if<ClosurePtr>(&funcVal); ref && *ref && !(*ref)->node)
                return Value{evalFunctionLiteral(**ref, n.arguments, ctx, &n)}; // a function_ref(): no tail step
            if (const auto* closurePtr = std::get_if<ClosurePtr>(&funcVal); closurePtr && *closurePtr) {
                const Closure& closure = **closurePtr;
                const oscad::FunctionLiteral& funcNode = *closure.node;
                checkDebug(n, ctx, /*forced=*/false, /*exprLevel=*/false, /*callSite=*/true); // call-site stop, function-literal callee
                const bool hasChunk = useBytecodeVm() && lookupCompiledLiteralChunk(funcNode) != nullptr;
                std::optional<TailStep> step =
                    tryTailStepFor("<function literal>", funcNode, funcNode.parameters, *funcNode.body, hasChunk,
                                   n.arguments, ctx, n.position(), capturedLetTrail(closure));
                if (step) return std::move(*step);
                return Value{evalFunctionLiteral(closure, n.arguments, ctx, &n)};
            }

            if (leftId) warn("Ignoring unknown function '" + leftId->name + "'", &n.position());
            return Value{};
        }
        default:
            return NotTailStep{};
    }
}

Value Evaluator::evalFunctionBodyTrampoline(const oscad::Expression& bodyExpr, EvalContext& ctx) {
    const oscad::Expression* expr = &bodyExpr;
    // Every EvalContext this trampoline ever derives must stay alive for
    // its whole run, not just the currently-active one. scope_trail.hpp's
    // levels are normally kept reachable by the C++ call stack itself
    // (each nested call's own local EvalContext coexists with its
    // ancestors' until it returns) -- exactly what this trampoline
    // deliberately avoids growing. $-vars (dyn/dynExplicit) stay
    // dynamically scoped THROUGH even an isolated call (see callCtx()'s
    // own doc comment: dyn's isolate=false, unlike let_'s isolate=true),
    // so a later iteration may still need to walk back through a much
    // earlier one's dyn level to resolve a name. Reusing a single ctx
    // variable via plain assignment would drop the old value's shared_ptr
    // refcount to zero and pop that level (TrailView's custom deleter ->
    // ScopeTrailStorage::popLevel(), scope_trail.hpp) -- permanently
    // erasing its parent-chain link (and any bindings made at it) even
    // though a much later step still needs to see through it. Caught by
    // BytecodeCompiler.VmOffAndVmOnAgreeOnClosureCases turning up "undef"
    // for a name that should still resolve -- not a hypothetical.
    //
    // Trades the native C++ *stack* growth this trampoline exists to
    // avoid for heap growth instead: O(iteration count) EvalContext
    // objects (a handful of shared_ptrs each), bounded by available RAM
    // rather than a ~few-MB thread stack -- not literally O(1) memory,
    // but converts a hard crash into a working (if not minimal-memory)
    // computation. A future pass could shrink this further (only
    // dyn/dynExplicit genuinely need cross-call-boundary lifetime;
    // let_/dynPositions reset at every isolated call and could be
    // dropped there) if memory ever measurably matters more than this
    // simpler all-or-nothing approach.
    std::vector<EvalContext> chain{ctx};
    // Tears `chain` down back-to-front on EVERY exit path -- normal return
    // OR exception unwind (recordTailCallHop's own recursion-guard error,
    // below, is the exact case that matters: an infinite tail-recursive
    // function with no base case throws out of this loop entirely,
    // bypassing any teardown code placed after it). Relying on `chain`
    // simply falling out of scope instead is NOT equivalent: std::vector<T>'s
    // own element-destruction order is unspecified by the standard --
    // libc++ destroys back-to-front (matching ScopeTrailStorage::popLevel's
    // own "scan from the back" doc comment, which assumes the level being
    // popped is usually the most recently pushed one -- O(1) per pop that
    // way), but libstdc++ destroys front-to-back, the adversarial order for
    // that same scan -- each pop then walks almost the entire remaining
    // vector, turning an intended O(N) teardown into a real, measured
    // O(N^2) (see issue #50: an N-scaling experiment plus a minimal repro
    // proving libc++/libstdc++ disagree on std::vector<T>::clear()'s
    // destruction order for identical source). Popping back-to-front
    // explicitly, via a destructor that always runs before `chain`'s own,
    // is correct AND O(N) on every standard library and every exit path,
    // not just the ones that happen to agree with libc++ and return
    // normally.
    struct ChainTeardown {
        std::vector<EvalContext>& chain;
        ~ChainTeardown() {
            while (!chain.empty()) chain.pop_back();
        }
    } teardown{chain};
    unsigned recursionGuard = 0;
    while (true) {
        auto result = simplifyTailStep(*expr, ctx);
        if (Value* v = std::get_if<Value>(&result)) return std::move(*v);
        if (std::holds_alternative<NotTailStep>(result)) return evalExpr(*expr, ctx);

        TailStep& step = std::get<TailStep>(result);
        expr = step.nextExpr;
        chain.push_back(std::move(step.ctx));
        ctx = chain.back();
        if (step.isNewLogicalCall) {
            recordTailCallHop(step.calleeName, *step.calleeDecl, step.callPos, recursionGuard);
        }
    }
}

void Evaluator::recordTailCallHop(const std::string& calleeName, const oscad::ASTNode& calleeDecl,
                                   const oscad::Position* callPos, unsigned& recursionGuard) {
    static constexpr unsigned kTcoIterationCap = 1000000;
    if (++recursionGuard > kTcoIterationCap) {
        error("Recursion detected calling function '" + calleeName + "'", calleeDecl);
    }
    CallStackFrame& frame = callStack_.back();
    // A tail hop swaps which declaration occupies THIS stack slot without
    // a matching enter/exit pair of its own -- activeDeclRefcount_ (see
    // its own doc comment, evaluator.hpp) has to be updated symmetrically
    // here too, or it would count the OLD declaration as active forever
    // and never see the NEW one at all.
    noteActiveDeclExit(frame.declNode);
    noteActiveDeclEnter(&calleeDecl);
    // Body coverage: this declaration was entered, exactly as in
    // enterUserCall. A hop is the ONLY way into a tail-called body, so
    // without this a function reached only in tail position reports its
    // body as never run while its own branch arms report hits -- which
    // reads as "the condition was not covered but the branches were".
    // BOSL2's _str_split_recurse is the shape that shows it: recursion
    // through a ternary arm is a tail call every time.
    coverHit(calleeDecl);
    frame.name = calleeName;
    frame.declNode = &calleeDecl;
    frame.declPosition = &calleeDecl.position();
    frame.callPosition = callPos;
    frame.upvalueParent = -1;
    profileRecordTailHop("function", calleeName, callPos, &calleeDecl.position());
}

// See these three methods' own doc comment (evaluator.hpp) for the split
// rationale. Body is a direct, behavior-preserving lift of what
// evalUserFunctionCore used to inline -- see this file's own git history
// for the pre-split version if a byte-for-byte diff is ever needed.
Evaluator::UserCallHandle Evaluator::enterUserCall(const std::string& name, const oscad::ASTNode& declNode,
                                                    const oscad::Expression* bodyExpr, EvalContext& childCtx,
                                                    const oscad::Position* callPos, int upvalueParent,
                                                    bool skipDepthGuard, CallStackFrame::Kind kind) {
    const bool isModule = kind == CallStackFrame::Kind::Module;
    // Fixed count, not nativeStackMarginLow() -- see kMaxDriveVmNativeDepth's
    // own doc comment (evaluator.hpp, bytecode_vm.cpp's identical guard)
    // for the full reasoning: the margin-based check was needed only for
    // a native-reentry pattern (BOSL2's attachable() chain) Op::
    // PushBuiltinWrap has since eliminated the native reentry for
    // entirely; for what's left, the margin check is the proven-UNSAFE
    // mechanism on Windows (confirmed via real CI), this fixed count the
    // proven-safe one.
    //
    // Checked against nativeUserCallDepth_, NOT callStack_.size() -- see
    // that field's own doc comment (evaluator.hpp) for why: callStack_
    // also grows from cheap, zero-native-cost skipDepthGuard=true pushes,
    // which must not count toward this native-stack-safety ceiling.
    if (!skipDepthGuard && nativeUserCallDepth_ >= kMaxUserCallDepth) {
        error("Recursion too deep while calling " + std::string(isModule ? "module" : "function") + " '" + name + "'",
              declNode);
    }
    if (isModule && moduleCallDepth_ >= kMaxModuleCallDepth) {
        error("Recursion detected calling module '" + name + "'", declNode);
    }
    UserCallHandle h;
    h.kind = kind;
    h.declNode = &declNode;
    coverHit(declNode); // Body coverage: this declaration was entered
    if (!skipDepthGuard) {
        ++nativeUserCallDepth_;
        h.countedTowardNativeDepth = true;
    }
    // Consumed, not just read: the body's own statements run in this same
    // ctx, and a plain call among them is not itself a forwarded child.
    const bool viaChildren = childCtx.viaChildren;
    childCtx.viaChildren = false;
    h.prof = profileEnter(isModule ? (viaChildren ? "child" : "module") : "function", name, callPos,
                          &declNode.position());
    callStack_.push_back(CallStackFrame{kind, name, callPos, &declNode.position(), &declNode, nullptr, upvalueParent});
    callStack_.back().bodyCtx = &childCtx; // per-frame locals for the debugger
    if (isModule) ++moduleCallDepth_;
    noteActiveDeclEnter(&declNode);
    if (bodyExpr) checkDebug(*bodyExpr, childCtx);
    lastCtx_ = &childCtx;
    return h;
}

void Evaluator::noteActiveDeclExit(const oscad::ASTNode* declNode) {
    for (auto it = activeDeclRefcount_.begin(); it != activeDeclRefcount_.end(); ++it) {
        if (it->first != declNode) continue;
        if (--it->second <= 0) {
            *it = activeDeclRefcount_.back(); // order is not meaningful
            activeDeclRefcount_.pop_back();
        }
        return;
    }
    // not found: defensive; should always be present
}

void Evaluator::exitUserCallSuccess(const std::string& name, const UserCallHandle& handle, const Value& result,
                                     bool fireReturnHook) {
    if (fireReturnHook && debugHooks_.returnHook) debugHooks_.returnHook(name, result, static_cast<int>(callStack_.size()));
    callStack_.pop_back();
    if (handle.kind == CallStackFrame::Kind::Module) --moduleCallDepth_;
    if (handle.countedTowardNativeDepth) --nativeUserCallDepth_;
    noteActiveDeclExit(handle.declNode);
    if (handle.prof) profileExit(*handle.prof);
}

void Evaluator::exitUserCallException(const UserCallHandle& handle) {
    callStack_.pop_back();
    if (handle.kind == CallStackFrame::Kind::Module) --moduleCallDepth_;
    if (handle.countedTowardNativeDepth) --nativeUserCallDepth_;
    noteActiveDeclExit(handle.declNode);
    if (handle.prof) profileExit(*handle.prof);
}

Value Evaluator::evalUserFunction(const std::string& name, const oscad::FunctionDeclaration& decl,
                                   const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx,
                                   const oscad::ASTNode* callNode) {
    const oscad::Scope* fnScope = ctx.scopeOf(decl) ? ctx.scopeOf(decl) : ctx.scope;
    const int callerFrameIdx = callStack_.empty() ? -1 : static_cast<int>(callStack_.size()) - 1;
    bool usedChildCtx = false;
    EvalContext childCtx = callCtxFor(decl, ctx, fnScope, nullptr, nullptr, &usedChildCtx);
    const int upvalueParent = usedChildCtx ? callerFrameIdx : -1;

    // The compiled path (Phase 1) replaces bindArgs+the bound-loop+
    // applyDefaults with slot-based binding entirely (runCompiledFunction
    // does its own, see bytecode_vm.cpp) -- nullptr (VM off, or this
    // declaration doesn't compile -- see tryCompileFunction) falls back to
    // the unchanged interpreter path below.
    const CompiledChunk* chunk = useBytecodeVm() ? lookupOrCompileChunk(decl) : nullptr;
    if (!chunk) {
        bindCallArgsInto(decl.parameters, bindArgs(decl.parameters, arguments, ctx), childCtx);
    }

    const oscad::Position* callPos = callNode ? &callNode->position() : nullptr;
    return evalUserFunctionCore(name, decl, *decl.expr, childCtx, callPos, upvalueParent, [&]() -> Value {
        return chunk ? runCompiledFunction(*this, *chunk, arguments, ctx, childCtx)
                      : evalFunctionBodyTrampoline(*decl.expr, childCtx);
    });
}

Value Evaluator::evalUserFunctionFromBound(const std::string& name, const oscad::FunctionDeclaration& decl,
                                            BoundArgs bound, EvalContext& ctx, const oscad::Position* callPos) {
    const oscad::Scope* fnScope = ctx.scopeOf(decl) ? ctx.scopeOf(decl) : ctx.scope;
    const int callerFrameIdx = callStack_.empty() ? -1 : static_cast<int>(callStack_.size()) - 1;
    bool usedChildCtx = false;
    EvalContext childCtx = callCtxFor(decl, ctx, fnScope, nullptr, nullptr, &usedChildCtx);
    const int upvalueParent = usedChildCtx ? callerFrameIdx : -1;
    const CompiledChunk* chunk = useBytecodeVm() ? lookupOrCompileChunk(decl) : nullptr;
    if (!chunk) {
        bindCallArgsInto(decl.parameters, std::move(bound), childCtx);
        return evalUserFunctionCore(name, decl, *decl.expr, childCtx, callPos, upvalueParent,
                                     [&]() -> Value { return evalFunctionBodyTrampoline(*decl.expr, childCtx); });
    }
    return evalUserFunctionCore(name, decl, *decl.expr, childCtx, callPos, upvalueParent, [&]() -> Value {
        return runCompiledFunctionFromBound(*this, *chunk, bound, childCtx);
    });
}

// Arguments evaluated in call order, names kept: binding a call made with
// them (render_module(), a function_ref()) depends on both.
static std::vector<std::pair<std::optional<std::string>, Value>>
evalArgPairs(Evaluator& ev, const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx) {
    std::vector<std::pair<std::optional<std::string>, Value>> pairs;
    pairs.reserve(arguments.size());
    for (const auto& argPtr : arguments) {
        std::optional<std::string> argName;
        if (argPtr->kind() == oscad::NodeKind::NamedArgument)
            argName = static_cast<const oscad::NamedArgument&>(*argPtr).name->name;
        pairs.emplace_back(std::move(argName), ev.evalExpr(*argExpr(*argPtr), ctx));
    }
    return pairs;
}

ClosurePtr functionReference(const std::string& name, const oscad::Scope* scope) {
    Closure ref{nullptr, nullptr, scope};
    const oscad::ASTNode* decl = scope ? scope->lookupFunction(name) : nullptr;
    if (decl && decl->kind() == oscad::NodeKind::FunctionDeclaration)
        ref.decl = static_cast<const oscad::FunctionDeclaration*>(decl);
    else if (isBuiltinFunctionName(name))
        ref.builtin = name;
    else
        return nullptr;
    return std::make_shared<const Closure>(std::move(ref));
}

ClosurePtr moduleReference(const std::string& name, const oscad::Scope* scope) {
    Closure ref{nullptr, nullptr, scope};
    const oscad::ASTNode* decl = scope ? scope->lookupModule(name) : nullptr;
    if (decl && decl->kind() == oscad::NodeKind::ModuleDeclaration)
        ref.moduleDecl = static_cast<const oscad::ModuleDeclaration*>(decl);
    else if (name != "children" && resolveDispatch().count(name))
        ref.builtinModule = name;
    else
        return nullptr;
    return std::make_shared<const Closure>(std::move(ref));
}

Value Evaluator::evalModuleRef(const std::vector<std::pair<std::optional<std::string>, Value>>& args,
                                EvalContext& ctx, const oscad::ASTNode& node, const oscad::Scope* lookupScope) {
    const SharedString* name =
        args.size() == 1 && !args[0].first ? std::get_if<SharedString>(&args[0].second) : nullptr;
    if (!name) {
        warn("module_ref() takes one argument, a module's name as a string", &node.position());
        return Value{};
    }
    if (!lookupScope) lookupScope = ctx.scope;
    if (ClosurePtr ref = moduleReference(name->str(), lookupScope)) return Value{std::move(ref)};
    warn("module_ref(): no module named '" + name->str() + "'", &node.position());
    return Value{};
}

Value Evaluator::evalFunctionRef(const std::vector<std::pair<std::optional<std::string>, Value>>& args,
                                  EvalContext& ctx, const oscad::ASTNode& node, const oscad::Scope* lookupScope) {
    const SharedString* name =
        args.size() == 1 && !args[0].first ? std::get_if<SharedString>(&args[0].second) : nullptr;
    if (!name) {
        warn("function_ref() takes one argument, a function's name as a string", &node.position());
        return Value{};
    }
    if (!lookupScope) lookupScope = ctx.scope;
    if (ClosurePtr ref = functionReference(name->str(), lookupScope)) return Value{std::move(ref)};
    warn("function_ref(): no function named '" + name->str() + "'", &node.position());
    return Value{};
}

Value Evaluator::callFunctionRef(const Closure& ref, std::vector<std::pair<std::optional<std::string>, Value>> args,
                                  EvalContext& ctx, const oscad::ASTNode& callNode) {
    const oscad::Position* pos = &callNode.position();
    if (ref.isModule()) {
        warn("A module cannot be called as a function; call it as a statement", pos);
        return Value{};
    }
    if (ref.decl) {
        BoundArgs bound = bindValueArgs(ref.decl->parameters, std::move(args), pos);
        return evalUserFunctionFromBound(ref.decl->name->name, *ref.decl, std::move(bound), ctx, pos);
    }
    if (ref.builtin == "object") return mergeObjectArgs(*this, args, pos);
    if (ref.builtin == "render_module") return evalRenderModule(std::move(args), ctx, callNode, ref.scope);
    if (ref.builtin == "function_ref") return evalFunctionRef(args, ctx, callNode, ref.scope);
    if (ref.builtin == "module_ref") return evalModuleRef(args, ctx, callNode, ref.scope);
    CallArgs callArgs;
    int nextPos = 0;
    for (auto& [argName, v] : args) {
        if (argName) callArgs.setNamed(*argName, std::move(v));
        else callArgs.setPositional(nextPos++, std::move(v));
    }
    if (ref.builtin == "fragments") return builtinFragments(*this, callArgs, ctx, callNode);
    return evalBuiltinFunction(*this, ref.builtin, callArgs, callNode);
}

Value Evaluator::evalFunctionLiteral(const Closure& closure,
                                      const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx,
                                      const oscad::ASTNode* callNode) {
    if (!closure.node) return callFunctionRef(closure, evalArgPairs(*this, arguments, ctx), ctx, *callNode);
    const oscad::FunctionLiteral& funcNode = *closure.node;
    const oscad::Scope* fnScope = ctx.scopeOf(funcNode) ? ctx.scopeOf(funcNode) : ctx.scope;
    const int callerFrameIdx = callStack_.empty() ? -1 : static_cast<int>(callStack_.size()) - 1;
    bool usedChildCtx = false;
    EvalContext childCtx =
        callCtxFor(funcNode, ctx, fnScope, nullptr, nullptr, &usedChildCtx, capturedLetTrail(closure));
    const int upvalueParent = usedChildCtx ? callerFrameIdx : -1;

    // A literal only ever has a compiled chunk if some OTHER declaration's
    // own compile discovered and compiled it as a nested FunctionLiteral
    // (see CompiledChunk::nestedLiterals / Evaluator::flattenNestedLiterals)
    // -- a bare top-level literal (never reached by any compiled container)
    // has no cache entry and always falls to the interpreter below,
    // unconditionally correct either way.
    const CompiledChunk* chunk = useBytecodeVm() ? lookupCompiledLiteralChunk(funcNode) : nullptr;
    if (!chunk) {
        bindCallArgsInto(funcNode.parameters, bindArgs(funcNode.parameters, arguments, ctx), childCtx);
    }

    const oscad::Position* callPos = callNode ? &callNode->position() : nullptr;
    // "<function literal>" -- the reference's call-stack entry uses the
    // call site's own callee-expression name when statically known (e.g.
    // `g(3)` for `g = function(x) ...`), which isn't threaded through here
    // (this evaluator doesn't track the binding name a literal happened to
    // be assigned to). Only affects TRACE-line text for an error raised
    // from inside a function-literal call; low value to thread through
    // further given no test depends on it.
    return evalUserFunctionCore("<function literal>", funcNode, *funcNode.body, childCtx, callPos, upvalueParent,
                                 [&]() -> Value {
                                     return chunk ? runCompiledFunction(*this, *chunk, arguments, ctx, childCtx)
                                                  : evalFunctionBodyTrampoline(*funcNode.body, childCtx);
                                 });
}

Value Evaluator::evalFunctionLiteralFromBound(const Closure& closure, BoundArgs bound,
                                               EvalContext& ctx, const oscad::Position* callPos) {
    const oscad::FunctionLiteral& funcNode = *closure.node;
    const oscad::Scope* fnScope = ctx.scopeOf(funcNode) ? ctx.scopeOf(funcNode) : ctx.scope;
    const int callerFrameIdx = callStack_.empty() ? -1 : static_cast<int>(callStack_.size()) - 1;
    bool usedChildCtx = false;
    EvalContext childCtx =
        callCtxFor(funcNode, ctx, fnScope, nullptr, nullptr, &usedChildCtx, capturedLetTrail(closure));
    const int upvalueParent = usedChildCtx ? callerFrameIdx : -1;
    const CompiledChunk* chunk = useBytecodeVm() ? lookupCompiledLiteralChunk(funcNode) : nullptr;
    if (!chunk) {
        bindCallArgsInto(funcNode.parameters, std::move(bound), childCtx);
        return evalUserFunctionCore(
            "<function literal>", funcNode, *funcNode.body, childCtx, callPos, upvalueParent,
            [&]() -> Value { return evalFunctionBodyTrampoline(*funcNode.body, childCtx); });
    }
    return evalUserFunctionCore("<function literal>", funcNode, *funcNode.body, childCtx, callPos, upvalueParent,
                                 [&]() -> Value { return runCompiledFunctionFromBound(*this, *chunk, bound, childCtx); });
}

Value Evaluator::evalFunctionCall(const oscad::PrimaryCall& node, EvalContext& ctx) {
    const oscad::Identifier* leftId =
        (node.left->kind() == oscad::NodeKind::Identifier) ? static_cast<const oscad::Identifier*>(node.left.get()) : nullptr;

    if (leftId) {
        if (leftId->name == "import") {
            CallArgs args = resolveArgs(*this, node.arguments, ctx);
            return importAsValue(*this, args, node, ctx);
        }
        // A user-defined function SHADOWS a same-named builtin, so the
        // user lookup runs FIRST. Verified against OpenSCAD 2026.02.01:
        // `function norm(x) = 999; echo(norm([3,4]));` echoes 999 there,
        // and 5 here until this was fixed.
        //
        // The comment this replaces asserted the opposite order matched
        // "the reference's _eval_function_call precedence exactly" -- but
        // _eval_function_call / _BUILTIN_FN_NAMES are the old PYTHON
        // evaluator, not OpenSCAD, and that prototype had it backwards.
        // The C++ port inherited the mistake. Modules were always right
        // (a user `module sphere()` does override the builtin); only
        // functions resolved the wrong way round.
        //
        // bytecode_compiler.cpp's Op::CallFn site resolution has the same
        // ordering and is fixed with it -- the VM is the default engine,
        // so fixing only this one would leave the bug in place.
        const oscad::ASTNode* decl = ctx.scope->lookupFunction(leftId->name);
        if (decl && decl->kind() == oscad::NodeKind::FunctionDeclaration) {
            // Call-site stop, in the CALLER's context, before descending
            // into the callee (whose own body-entry stop comes later, from
            // evalUserFunctionCore). Builtins deliberately get none --
            // only the user-function and function-literal branches stop.
            checkDebug(node, ctx, /*forced=*/false, /*exprLevel=*/false, /*callSite=*/true);
            return evalUserFunction(leftId->name, static_cast<const oscad::FunctionDeclaration&>(*decl), node.arguments,
                                     ctx, &node);
        }
        if (isBuiltinFunctionName(leftId->name)) {
            // is_undef(name) is a probe: asking whether a name is defined
            // must not itself warn that it isn't. The $-branch of
            // evalIdentifier is already silent for any name, but a PLAIN
            // identifier warned -- so `is_undef(some_flag)` was noisy here
            // and silent in the reference. Verified against OpenSCAD:
            // no warning for either spelling inside is_undef().
            if (const oscad::Identifier* probe = undefProbeTarget(node)) {
                return Value{std::holds_alternative<std::monostate>(
                    evalIdentifier(probe->name, &probe->position(), ctx, /*warnIfUndef=*/false))};
            }
            // object() needs the raw argument list, not a pre-resolved
            // CallArgs, to merge positional/named arguments in their exact
            // call-site interleaved order (see builtinObject's own
            // comment) -- called directly, before resolveArgs, so
            // arguments aren't evaluated twice.
            if (leftId->name == "object") return builtinObject(*this, node.arguments, ctx, node);
            if (leftId->name == "render_module") return evalRenderModule(evalArgPairs(*this, node.arguments, ctx), ctx, node);
            if (leftId->name == "function_ref") return evalFunctionRef(evalArgPairs(*this, node.arguments, ctx), ctx, node);
            if (leftId->name == "module_ref") return evalModuleRef(evalArgPairs(*this, node.arguments, ctx), ctx, node);
            CallArgs args = resolveArgs(*this, node.arguments, ctx);
            if (leftId->name == "fragments") return builtinFragments(*this, args, ctx, node);
            return evalBuiltinFunction(*this, leftId->name, args, node);
        }
    }

    // Not a builtin or user function -- check whether the callee expression
    // evaluates to a function-literal *value* (e.g. `g = function(x) x*2;
    // g(3)`). warnIfUndef=false: probing here shouldn't itself warn
    // "unknown variable" if `left` isn't bound to anything -- a genuinely
    // unknown callee gets exactly one warning below, not two.
    Value funcVal = leftId ? evalIdentifier(leftId->name, &leftId->position(), ctx, false) : evalExpr(*node.left, ctx);
    if (const auto* closurePtr = std::get_if<ClosurePtr>(&funcVal); closurePtr && *closurePtr) {
        checkDebug(node, ctx, /*forced=*/false, /*exprLevel=*/false, /*callSite=*/true); // same call-site stop, function-literal callee
        return evalFunctionLiteral(**closurePtr, node.arguments, ctx, &node);
    }

    if (leftId) {
        warn("Ignoring unknown function '" + leftId->name + "'", &node.position());
    }
    return Value{};
}

Value Evaluator::parentModuleName(int idx) const {
    std::vector<std::string> modules;
    for (const CallStackFrame& f : callStack_) {
        if (f.kind == CallStackFrame::Kind::Module) modules.push_back(f.name);
    }
    const int revIdx = static_cast<int>(modules.size()) - 1 - idx;
    if (revIdx < 0 || static_cast<size_t>(revIdx) >= modules.size()) return Value{};
    return Value{modules[static_cast<size_t>(revIdx)]};
}

std::optional<Evaluator::ChildrenForward> Evaluator::prepareChildrenForward(const CallArgs& args, EvalContext& ctx) {
    Value idxArg = getArg(args, 0, "index", Value{});
    // children(undef) is a bad index, not children(): OpenSCAD tells the two
    // apart by whether an index was passed at all.
    const bool hasIndex = args.findPositional(0) || args.findNamed("index");
    // Positional slot 1 is accepted as well as the name: adding "separate"
    // to the builtin's parameter list already suppresses the "Too many
    // unnamed arguments" warning for children(0, true), so reading it
    // named-only would silently ignore an argument the author wrote.
    const bool separate = truthy(getArg(args, 1, "separate", Value{false}));
    // A module called with no children still checks an index it is given:
    // children(0) there warns "out of bounds (0 children)", as OpenSCAD does.
    if (!ctx.childrenNodes || (ctx.childrenNodes->empty() && !hasIndex)) return std::nullopt;
    const EvalContext* callerCtx = ctx.childrenCallerCtx;
    if (!callerCtx) return std::nullopt;

    // A children() forwarding chain's own dyn/let_/etc. must alias the
    // *caller's* (not this ctx's) -- see EvalContext::withScope's rationale.
    EvalContext evalCtx = callerCtx->childCtx(nullptr, std::nullopt, callerCtx->childrenNodes, callerCtx->childrenCallerCtx);
    // Everything evaluated from this context is a forwarded child, so a
    // module call reached through it profiles as "child" not "module".
    // Set here rather than at the returns: there are two of them (bare
    // children() and indexed children(i)).
    evalCtx.viaChildren = true;
    // `ctx` here is the post-resolveCallArgs effCtx, deliberately: a
    // `children($fn=12)`-style named-$ override lives only at effCtx's own
    // trail level, and TrailView::items() is ancestry-visible, so reading
    // from effCtx forwards both the call's own overrides AND everything
    // the wrapper module's body set (`$fn = 100; children();`).
    //
    // EXCLUDING "$children"/"$parent_modules" is required, not incidental:
    // both are set on `ctx` by buildModuleChildCtx for the WRAPPER module's
    // own invocation (e.g. a `left(x) { ... }` positioning helper's own
    // child count/nesting depth), completely unrelated to the forwarded
    // TARGET's real values -- which `evalCtx` already correctly inherited
    // above, from `callerCtx` (the actual forwarding target), a few lines
    // up. Before this exclusion, a bare `children()` forwarded through ANY
    // intermediate wrapper module silently replaced the target's own real
    // `$children` with the wrapper's own (e.g. `left(x) { if ($children >
    // N) children(N); }`, an extremely common BOSL/BOSL2-style guarded-
    // forwarding idiom, would read the WRAPPER's own 1-child count instead
    // of the real caller's, corrupting every such conditional -- silently
    // dropping geometry with no warning of any kind, since the guard just
    // evaluates false instead of erroring. Found via a real user script
    // (snappy-reprap's x_axis_assembly_1, GDMUtils.scad's left()/right()/
    // up() positioning helpers) that render a large fraction of the model
    // through exactly this pattern -- confirmed present since at least
    // v0.13.4 (this port's very first PyPI release), unrelated to any
    // 2026-08-01 VM work.
    for (const auto& [k, v] : ctx.dyn->items()) {
        if (!k.empty() && k[0] == '$' && k != "$children" && k != "$parent_modules") evalCtx.dyn->set(k, v);
    }
    for (const auto& [k, v] : ctx.let_->items()) {
        if (!k.empty() && k[0] == '$') evalCtx.let_->set(k, v);
    }

    if (!hasIndex) {
        std::vector<size_t> allIndices;
        size_t geoIdx = 0;
        for (const oscad::ASTNode* c : *ctx.childrenNodes) {
            if (c->kind() != oscad::NodeKind::Assignment && c->kind() != oscad::NodeKind::ModuleDeclaration &&
                c->kind() != oscad::NodeKind::FunctionDeclaration) {
                allIndices.push_back(geoIdx++);
            }
        }
        return ChildrenForward{std::move(evalCtx), *ctx.childrenNodes, separate, std::move(allIndices)};
    }

    // children(N) indexes child *statements*, not output bodies -- a
    // filtered statement may produce 0 bodies, which would shift every
    // subsequent body-index lookup, so the Nth statement is evaluated
    // directly instead.
    std::vector<const oscad::ASTNode*> geoNodes;
    std::vector<const oscad::ASTNode*> assignments;
    for (const oscad::ASTNode* c : *ctx.childrenNodes) {
        if (c->kind() == oscad::NodeKind::Assignment) {
            assignments.push_back(c);
        } else if (c->kind() != oscad::NodeKind::ModuleDeclaration &&
                   c->kind() != oscad::NodeKind::FunctionDeclaration) {
            geoNodes.push_back(c);
        }
    }

    // The argument is a number, a VECTOR of numbers, or a RANGE --
    // children([3:1:5]) is children(3); children(4); children(5), and
    // children([3:-1:1]) is 3, 2, 1 in that order. Only a plain number was
    // handled before, and toDoubleLenient collapses a list or a range to 0,
    // so every vector/range form silently rendered child 0 instead.
    //
    // Ranges go through expandIterable, the same path a for-loop uses, so
    // step direction, fractional steps and naturally-empty ranges all
    // behave identically in both places rather than growing a second
    // interpretation here.
    std::vector<Value> indexValues;
    if (std::holds_alternative<double>(idxArg)) {
        indexValues.push_back(idxArg);
    } else if (std::holds_alternative<ListPtr>(idxArg) || std::holds_alternative<OscRange>(idxArg)) {
        bool tooMany = false;
        const IterableValues iter = expandIterable(idxArg, [&](size_t count) {
            warn("Bad range parameter for children: too many elements (" + std::to_string(count) + ")",
                 currentWarnEntry());
            tooMany = true;
        });
        if (tooMany) return std::nullopt;
        for (const Value& v : iter) indexValues.push_back(v);
    } else {
        // No full stop here, unlike the per-element message below: both
        // are OpenSCAD's own wording.
        warn("Bad parameter type (" + fmtValue(idxArg) +
                 ") for children, only accept: empty, number, vector, range",
             currentWarnEntry());
        return std::nullopt;
    }

    // Order is preserved and duplicates are kept: children([2,2,2]) really
    // does evaluate child 2 three times, and the order shows through in the
    // CSG tree even though a union usually hides it.
    std::vector<const oscad::ASTNode*> picked;
    std::vector<size_t> pickedIndices;
    picked.reserve(indexValues.size());
    for (const Value& v : indexValues) {
        if (!std::holds_alternative<double>(v)) {
            // Skipped like an out-of-range index, and printed unquoted, as
            // OpenSCAD prints it: children(["x", 0]) is child 0.
            const SharedString* s = std::get_if<SharedString>(&v);
            warn("Bad parameter type (" + (s ? s->str() : fmtValue(v)) +
                     ") for children, only accept: empty, number, vector, range.",
                 currentWarnEntry());
            continue;
        }
        // Truncates, matching the reference: children([1.7]) is child 1.
        const long long idx = static_cast<long long>(std::get<double>(v));
        if (idx < 0 || static_cast<size_t>(idx) >= geoNodes.size()) {
            // An out-of-range index is skipped, not fatal -- children([0,99])
            // still draws child 0. Warned about either way; this used to
            // return silently.
            warn("Children index (" + fmtValue(v) + ") out of bounds (" +
                     std::to_string(geoNodes.size()) + " children)",
                 currentWarnEntry());
            continue;
        }
        picked.push_back(geoNodes[static_cast<size_t>(idx)]);
        pickedIndices.push_back(static_cast<size_t>(idx));
    }
    if (picked.empty()) return std::nullopt;
    // The picked statement runs in its block's scope, so the block's
    // assignments must be in it: `m() { n = 2; for (i=[0:n]) ...; }` with
    // `children(0)` in m() read n as unknown (#815, BOSL2's attachable()).
    // evalChildren runs them into evalCtx's let_, which the picked
    // statements' scopes share (withScope).
    // ponytail: a children(i, separate=true) expansion prepares twice, so a
    // side effect in one of these assignments (echo, rands) runs twice there.
    if (!assignments.empty()) evalChildren(assignments, evalCtx);
    return ChildrenForward{std::move(evalCtx), std::move(picked), separate, std::move(pickedIndices)};
}

// Syntactic only -- whether the flag is actually TRUE still needs the
// argument evaluated, but gating on its presence first means an ordinary
// children() call never has its arguments resolved twice.
bool Evaluator::isSeparatingChildrenCall(const oscad::ASTNode& stmt) {
    if (stmt.kind() != oscad::NodeKind::ModularCall) return false;
    const auto& call = static_cast<const oscad::ModularCall&>(stmt);
    if (!call.name || call.name->name != "children") return false;
    size_t positional = 0;
    for (const auto& arg : call.arguments) {
        if (arg->kind() == oscad::NodeKind::NamedArgument) {
            if (static_cast<const oscad::NamedArgument&>(*arg).name->name == "separate") return true;
        } else if (++positional == 2) {
            return true;  // children(index, separate) positionally
        }
    }
    return false;
}

std::optional<std::vector<const oscad::ASTNode*>> Evaluator::expandSeparatingChildren(const oscad::ModularCall& call,
                                                                                       EvalContext& ctx) {
    auto [args, effCtx] = resolveCallArgs(*this, call, ctx);
    std::optional<ChildrenForward> fwd = prepareChildrenForward(args, effCtx);
    if (!fwd) return std::vector<const oscad::ASTNode*>{};  // selects nothing -> no statements at all
    if (!fwd->separate) {
        // ponytail: `separate` written but falsey -- tell the caller to run
        // the original statement, which resolves its arguments a second
        // time. Only observable if an argument expression has side effects
        // (echo/rands inside `children(0, someFalseFlag)`); building a
        // faithful single-statement equivalent instead would cost a
        // synthetic vector-literal node for a shape nobody writes.
        return std::nullopt;
    }
    std::vector<const oscad::ASTNode*> out;
    out.reserve(fwd->pickedIndices.size());
    for (size_t idx : fwd->pickedIndices) out.push_back(makeChildrenIndexCall(call, idx));
    return out;
}

const oscad::ASTNode* Evaluator::makeChildrenIndexCall(const oscad::ModularCall& origin, size_t index) {
    std::vector<std::unique_ptr<oscad::Argument>> args;
    args.push_back(std::make_unique<oscad::PositionalArgument>(
        origin.position(), std::make_unique<oscad::NumberLiteral>(origin.position(), static_cast<double>(index))));
    auto call = std::make_unique<oscad::ModularCall>(
        origin.position(), std::make_unique<oscad::Identifier>(origin.position(), "children"), std::move(args),
        std::vector<std::unique_ptr<oscad::ASTNode>>{});
    // Position copied from the call the author actually wrote, so a warning
    // or a click-to-source lands on that line rather than nowhere.
    //
    // No scope is set: every consumer falls back to the evaluating
    // context's own scope for a node without one (see evalChildren's runAll
    // in stmt_eval.cpp), which is exactly where this call should resolve.
    const oscad::ASTNode* raw = call.get();
    syntheticNodes_.push_back(std::move(call));
    return raw;
}

std::vector<const oscad::ASTNode*> Evaluator::expandChildStatements(
    const std::vector<std::unique_ptr<oscad::ASTNode>>& block, EvalContext& ctx) {
    std::vector<const oscad::ASTNode*> out;
    out.reserve(block.size());
    for (const auto& stmtPtr : block) {
        const oscad::ASTNode* stmt = stmtPtr.get();
        if (!isSeparatingChildrenCall(*stmt)) {
            out.push_back(stmt);
            continue;
        }
        std::optional<std::vector<const oscad::ASTNode*>> expanded =
            expandSeparatingChildren(static_cast<const oscad::ModularCall&>(*stmt), ctx);
        if (!expanded) {
            out.push_back(stmt);
            continue;
        }
        for (const oscad::ASTNode* n : *expanded) out.push_back(n);
    }
    return out;
}

void Evaluator::builtinChildren(const CallArgs& args, EvalContext& ctx) {
    std::optional<ChildrenForward> fwd = prepareChildrenForward(args, ctx);
    if (!fwd) return;
    evalChildren(fwd->nodes, fwd->evalCtx);
}

} // namespace oscadeval
