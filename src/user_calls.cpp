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
        auto chunk = tryCompileFunction(decl, scopeTable_, coverage_);
        if (!chunk) cannotCompile(decl);
        it = chunkCache_.emplace(&decl, std::move(chunk)).first;
        flattenNestedLiterals(*it->second);
    }
    return &*it->second;
}

// Registered when the chunk containing the literal compiled, which it did
// before the literal could be evaluated.
const CompiledChunk* Evaluator::lookupCompiledLiteralChunk(const oscad::FunctionLiteral& node) {
    auto it = literalChunkCache_.find(&node);
    if (it == literalChunkCache_.end()) cannotCompile(node);
    return &it->second;
}

void Evaluator::cannotCompile(const oscad::ASTNode& node) {
    error("internal error: this code could not be compiled", node);
}

const CompiledChunk* Evaluator::lookupOrCompileModuleChunk(const oscad::ModuleDeclaration& decl) {
    auto it = moduleChunkCache_.find(&decl);
    if (it == moduleChunkCache_.end()) {
        auto chunk = tryCompileModuleBody(decl, scopeTable_, coverage_);
        if (!chunk) cannotCompile(decl);
        it = moduleChunkCache_.emplace(&decl, std::move(chunk)).first;
        flattenNestedLiterals(*it->second);
    }
    return &*it->second;
}

void Evaluator::flattenNestedLiterals(CompiledChunk& chunk) {
    for (auto& [litNode, litChunk] : chunk.nestedLiterals) {
        flattenNestedLiterals(litChunk);
        literalChunkCache_.emplace(litNode, std::move(litChunk));
    }
    chunk.nestedLiterals.clear();
}

Value Evaluator::evalExprMaybeCompiled(const oscad::Expression& node, EvalContext& ctx) {
    AdHocPass adHocPass(*this);
    auto it = stmtExprChunkCache_.find(&node);
    if (it == stmtExprChunkCache_.end()) {
        it = stmtExprChunkCache_.emplace(&node, tryCompileStatementExpr(node, scopeOfNode(node), scopeTable_, coverage_)).first;
        if (!it->second) cannotCompile(node);
        // Register the literals it contains, as lookupOrCompileChunk does,
        // so a later call to such a closure value finds its chunk.
        flattenNestedLiterals(*it->second);
    }
    return runCompiledExprChunk(*this, *it->second, ctx);
}

// A statement list's chunk, shared by evalChildren and Op::CallChildren's
// runtime handler (bytecode_vm.cpp). Caller is responsible for the
// inResolvePass_ gate (see childrenListChunkCache_'s own doc comment for
// why the pass gate is load-bearing, not defensive).
const CompiledChunk* Evaluator::lookupOrCompileChildrenListChunk(const std::vector<const oscad::ASTNode*>& children) {
    const oscad::ASTNode* first = children.front();
    auto it = childrenListChunkCache_.find(children);
    if (it == childrenListChunkCache_.end()) {
        it = childrenListChunkCache_.emplace(children, tryCompileChildrenList(children, scopeTable_, scopeOfNode(*first), coverage_)).first;
        if (!it->second) cannotCompile(*first);
        flattenNestedLiterals(*it->second);
    }
    return &*it->second;
}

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
    // path). Only pushBracketedModuleFrame ever sets ownsModuleSplice
    // true (and moduleRandsBefore/moduleSpliceCallNode alongside it); no
    // OTHER push site (pushBareFrame, pushBracketedCallFrame,
    // runCompiledFunctionFromBound, a parameter default's own frame)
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
    // Every argument is evaluated before any is complained about, one with
    // no parameter to go to included. None is the surplus positional one.
    std::vector<std::pair<NamedArgWarning, const oscad::Argument*>> unexpected;
    for (const auto& argPtr : arguments) {
        if (argPtr->kind() == oscad::NodeKind::NamedArgument) {
            auto& a = static_cast<const oscad::NamedArgument&>(*argPtr);
            const std::string& name = a.name->name;
            const NamedArgWarning w = tracker.named(name, declaresParam(params, name));
            if (w != NamedArgWarning::None) unexpected.emplace_back(w, argPtr.get());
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
            } else {
                evalExprMaybeCompiled(*a.expr, ctx);
                // Once per call, like the reference's warned_for_extra_arguments.
                if (!warnedExtra) unexpected.emplace_back(NamedArgWarning::None, argPtr.get());
                warnedExtra = true;
            }
            ++positionalIdx;
        }
    }
    for (const auto& [w, arg] : unexpected) {
        if (w == NamedArgWarning::None) warnTooManyPositionalArgs(*this, &arg->position());
        else warnNamedArg(*this, w, static_cast<const oscad::NamedArgument&>(*arg).name->name, &arg->position());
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
    // A closure's own captured environment (capturedLet, set by
    // Op::MakeClosure, bytecode_vm.cpp) is always the correct root for this call,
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
    // Declared at a file's top level: nothing can lexically contain it.
    const oscad::Scope* declaredIn = ctx.scopeOf(decl);
    const bool topLevel = declaredIn && !declaredIn->parent();
    const oscad::Position& declPos = decl.position();
    if (!topLevel) for (const auto& [activeDecl, count] : activeDeclRefcount_) {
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
    // ctx.scope` pattern (evalUserFunctionFromBound/
    // evalFunctionLiteralFromBound). Mismatching here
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
                               const BoundArgs& bound, EvalContext& childCtx, const EvalContext& callerCtx) {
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
            // The caller's $-vars, not this call's: OpenSCAD evaluates a default
            // before the call's own frame exists, so `module q($x=1, y=$x+1)`
            // called as q() reads $x from the caller (undef at top level).
            dc.dyn = callerCtx.dyn;
            dc.let_ = childCtx.let_->openChild(/*isolate=*/true); // empty: no caller locals, no sibling params
            dc.dynPositions = callerCtx.dynPositions;
            dc.dynExplicit = callerCtx.dynExplicit;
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
    applyDefaults(decl.parameters, bound, childCtx, ctx);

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

void Evaluator::runUserModuleBody(const oscad::ModuleDeclaration& decl, EvalContext& childCtx,
                                  const oscad::Position* callPos, const std::string* name) {
    const std::string& frameName = name ? *name : decl.name->name;
    const CompiledChunk* chunk = lookupOrCompileModuleChunk(decl);
    // This bracket is REQUIRED even though runCompiledModuleBody's own
    // frame is bare (see its own doc comment): this call site IS the
    // "outer caller" that bare frame assumes already did the bracketing.
    // Skipping it here was a real bug caught by
    // UserModule.NestedModuleSeesReassignedParameterViaClosure hanging --
    // without `decl`'s own CallStackFrame on callStack_, callCtxFor's own
    // span-containment closure search (used by a module declared INSIDE
    // this one's body) can never find it, silently misclassifying every
    // such lookup.
    UserCallHandle h = enterUserCall(frameName, decl, childCtx, callPos,
                                       /*skipDepthGuard=*/false, CallStackFrame::Kind::Module);
    try {
        runCompiledModuleBody(*this, *chunk, childCtx);
    } catch (...) {
        exitUserCallException(h);
        throw;
    }
    exitUserCallSuccess(frameName, h, Value{}, /*fireReturnHook=*/false);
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
    profileRecordTailHop("function", calleeName, callPos, &calleeDecl.position());
}

// See these three methods' own doc comment (evaluator.hpp) for the split
// rationale. Body is a direct, behavior-preserving lift of what
// evalUserFunctionCore used to inline -- see this file's own git history
// for the pre-split version if a byte-for-byte diff is ever needed.
Evaluator::UserCallHandle Evaluator::enterUserCall(const std::string& name, const oscad::ASTNode& declNode,
                                                    EvalContext& childCtx, const oscad::Position* callPos,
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
        error("Recursion detected calling " + std::string(isModule ? "module" : "function") + " '" + name + "'",
              declNode);
    }
    if (isModule && moduleCallDepth_ >= kMaxModuleCallDepth) {
        error("Recursion detected calling module '" + name + "'", declNode);
    }
    UserCallHandle h;
    h.kind = kind;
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
    callStack_.push_back(CallStackFrame{kind, name, callPos, &declNode.position(), &declNode});
    callStack_.back().bodyCtx = &childCtx; // per-frame locals for the debugger
    if (isModule) ++moduleCallDepth_;
    noteActiveDeclEnter(&declNode);
    h.prevCtx = lastCtx_;
    lastCtx_ = &childCtx;
    return h;
}

void Evaluator::noteActiveDeclExit(const oscad::ASTNode* declNode) {
    for (auto it = activeDeclRefcount_.rbegin(); it != activeDeclRefcount_.rend(); ++it) {
        if (it->first != declNode) continue;
        if (--it->second <= 0) activeDeclRefcount_.erase(std::next(it).base());
        return;
    }
    // not found: defensive; should always be present
}

void Evaluator::exitUserCallSuccess(const std::string& name, const UserCallHandle& handle, const Value& result,
                                     bool fireReturnHook) {
    if (fireReturnHook && debugHooks_.returnHook) debugHooks_.returnHook(name, result, static_cast<int>(callStack_.size()));
    // The frame's declaration, not the one this call entered with: a tail
    // hop (recordTailCallHop) may have swapped it since.
    noteActiveDeclExit(callStack_.back().declNode);
    callStack_.pop_back();
    if (handle.kind == CallStackFrame::Kind::Module) --moduleCallDepth_;
    if (handle.countedTowardNativeDepth) --nativeUserCallDepth_;
    if (handle.prof) profileExit(*handle.prof);
    lastCtx_ = handle.prevCtx;
}

void Evaluator::exitUserCallException(const UserCallHandle& handle) {
    // The frame's declaration, not the one this call entered with: a tail
    // hop (recordTailCallHop) may have swapped it since.
    noteActiveDeclExit(callStack_.back().declNode);
    callStack_.pop_back();
    if (handle.kind == CallStackFrame::Kind::Module) --moduleCallDepth_;
    if (handle.countedTowardNativeDepth) --nativeUserCallDepth_;
    if (handle.prof) profileExit(*handle.prof);
    lastCtx_ = handle.prevCtx;
}

Value Evaluator::evalUserFunctionFromBound(const std::string& name, const oscad::FunctionDeclaration& decl,
                                            BoundArgs bound, EvalContext& ctx, const oscad::Position* callPos,
                                            const std::shared_ptr<TrailView<Value>>& capturedLet) {
    const oscad::Scope* fnScope = ctx.scopeOf(decl) ? ctx.scopeOf(decl) : ctx.scope;
    EvalContext childCtx = callCtxFor(decl, ctx, fnScope, nullptr, nullptr, nullptr, capturedLet);
    const CompiledChunk* chunk = lookupOrCompileChunk(decl);
    return evalUserFunctionCore(name, decl, childCtx, callPos, [&]() -> Value {
        return runCompiledFunctionFromBound(*this, *chunk, bound, childCtx, ctx);
    });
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

ClosurePtr Evaluator::bindReference(ClosurePtr ref, const EvalContext& ctx) {
    const oscad::ASTNode* decl = ref->decl ? static_cast<const oscad::ASTNode*>(ref->decl) : ref->moduleDecl;
    const oscad::Scope* declaredIn = decl ? ctx.scopeOf(*decl) : nullptr;
    if (!declaredIn || !declaredIn->parent()) return ref;
    Closure bound = *ref;
    bound.capturedLet = ctx.let_->openChild(/*isolate=*/false);
    return std::make_shared<const Closure>(std::move(bound));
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
    if (ClosurePtr ref = moduleReference(name->str(), lookupScope)) return Value{bindReference(std::move(ref), ctx)};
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
    if (ClosurePtr ref = functionReference(name->str(), lookupScope)) return Value{bindReference(std::move(ref), ctx)};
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
        return evalUserFunctionFromBound(ref.decl->name->name, *ref.decl, std::move(bound), ctx, pos, capturedLetTrail(ref));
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

Value Evaluator::evalFunctionLiteralFromBound(const Closure& closure, BoundArgs bound,
                                               EvalContext& ctx, const oscad::Position* callPos) {
    const oscad::FunctionLiteral& funcNode = *closure.node;
    const oscad::Scope* fnScope = ctx.scopeOf(funcNode) ? ctx.scopeOf(funcNode) : ctx.scope;
    EvalContext childCtx = callCtxFor(funcNode, ctx, fnScope, nullptr, nullptr, nullptr, capturedLetTrail(closure));
    const CompiledChunk* chunk = lookupCompiledLiteralChunk(funcNode);
    return evalUserFunctionCore("<function literal>", funcNode, childCtx, callPos,
                                 [&]() -> Value { return runCompiledFunctionFromBound(*this, *chunk, bound, childCtx, ctx); });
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

std::optional<Evaluator::ChildrenForward> Evaluator::prepareChildrenForward(const CallArgs& args, EvalContext& ctx,
                                                                                  const oscad::Position* where) {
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
    const auto& srcDyn = ctx.dyn->trail();
    const auto& dstDyn = evalCtx.dyn->trail();
    if (srcDyn->storage() == dstDyn->storage()) {
        // As the loop below, by interned id, skipping every entry evalCtx
        // already sees (most of them: it descends from the caller's dyn).
        dstDyn->storage()->copyVisible(
            srcDyn->level(), dstDyn->level(),
            [](const std::string& k) { return !k.empty() && k[0] == '$' && k != "$children" && k != "$parent_modules"; },
            [](const DynEntry& src, const DynEntry* dst) {
                return DynEntry{src.value, dst ? dst->explicitlySet : false};
            });
    } else {
        for (const auto& [k, v] : ctx.dyn->items()) {
            if (!k.empty() && k[0] == '$' && k != "$children" && k != "$parent_modules") evalCtx.dyn->set(k, v);
        }
    }
    for (const auto& [k, v] : ctx.let_->dollarItems()) evalCtx.let_->set(k, v);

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
                 where);
            tooMany = true;
        });
        if (tooMany) return std::nullopt;
        for (const Value& v : iter) indexValues.push_back(v);
    } else {
        // No full stop here, unlike the per-element message below: both
        // are OpenSCAD's own wording.
        warn("Bad parameter type (" + fmtValue(idxArg) +
                 ") for children, only accept: empty, number, vector, range",
             where);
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
                 where);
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
                 where);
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
    if (!call.name || call.receiver || call.name->name != "children") return false;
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
    std::optional<ChildrenForward> fwd = prepareChildrenForward(args, effCtx, &call.position());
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
    // context's own scope for a node without one, which is exactly where
    // this call should resolve.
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

void Evaluator::builtinChildren(const CallArgs& args, EvalContext& ctx, const oscad::Position* where) {
    std::optional<ChildrenForward> fwd = prepareChildrenForward(args, ctx, where);
    if (!fwd) return;
    evalChildren(fwd->nodes, fwd->evalCtx);
}

} // namespace oscadeval
