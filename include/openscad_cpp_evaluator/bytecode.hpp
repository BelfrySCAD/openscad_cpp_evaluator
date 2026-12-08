#pragma once

#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/function_builtins.hpp"
#include "openscad_cpp_evaluator/reassign.hpp"
#include "openscad_cpp_evaluator/value.hpp"

#include "openscad_cpp_parser/ast/ast_node.hpp"

#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace oscad {
class FunctionDeclaration;
class FunctionLiteral;
class ModuleDeclaration;
class ModularCall;
class ModularAssert;
class ModularEcho;
class Expression;
} // namespace oscad

namespace oscadeval {

// Phase 1 bytecode: a stack-based instruction set for the "pure computation"
// subset of FunctionDeclaration bodies -- literals, identifiers, arithmetic/
// logical/bitwise/comparison operators, ternary, indexing/member access, and
// let(). See bytecode_compiler.cpp's own header comment for the exact
// compilability rule and why calls/closures/list-comprehensions/echo/assert
// are excluded from THIS phase (a real correctness hazard with the existing
// bindArgs/ctx.let_-based call machinery, not an arbitrary cut).
//
// UNARY_OP/BINARY_OP/INDEX/MEMBER dispatch to Evaluator::applyUnaryOp/
// applyBinaryOp/applyIndexAccess/applyMemberAccess (expr_eval.cpp) -- the
// exact same functions evalExpr's own AST-walking switch calls -- so neither
// path can drift from the other; see this project's CLAUDE.md for the
// "grep for ponytail:" convention this deliberately does NOT need, since
// there is no divergence here to flag.
enum class Op {
    PushConst,      // a = constant pool index
    PushBool,       // a = 0/1
    UnknownRef,     // a = names index, b = 1 for a module: warns and pushes undef
    LoadLocal,      // a = slot index
    StoreLocal,     // a = slot index (pops)
    LoadDyn,        // a = name pool index ($-prefixed)
    StoreDyn,       // a = name pool index (pops; also marks dynExplicit)
    WarnDuplicateLet, // a = name pool index (pops; warns, binds nothing -- see Evaluator::warnDuplicateLet)
    LoadFree,       // a = name pool index -- Evaluator::evalIdentifier fallback (warnIfUndef=true)
    // Same as LoadFree, but Evaluator::evalIdentifier's warnIfUndef=false --
    // only ever emitted for a PrimaryCall's own callee probe (bytecode_
    // compiler.cpp's PrimaryCall case), mirroring evalFunctionCall's own
    // `evalIdentifier(leftId->name, ..., /*warnIfUndef=*/false)` fallback
    // exactly: probing whether a bare identifier resolves to a callable
    // Closure value shouldn't itself warn "unknown variable" when it
    // doesn't -- Op::CallDynamic's own runtime handler already warns
    // "unknown function" once the probe comes back non-Closure, so using
    // plain LoadFree here doubled that up into two warnings for one
    // genuinely-unknown callee.
    LoadFreeNoWarn, // a = name pool index
    // a = slot index, b = name pool index (pops). Only emitted for a
    // compiled ASSIGNMENT BLOCK (Evaluator::tryCompileAssignmentBlock,
    // user_calls.cpp -- a run of sibling `name = expr;` statements sharing
    // one scope, exactly what Evaluator::evalChildren already isolates as
    // its own `assignments` sub-list before any non-assignment statement
    // runs). Stores into BOTH the slot (so a LATER sibling assignment in
    // the SAME batch can read this one back via a fast LoadLocal, mirroring
    // how LetOp's own bindings already work) AND ctx.let_ (so code OUTSIDE
    // this compiled batch -- a later non-assignment statement, a nested
    // block, a module call -- still sees it the ordinary way, since this
    // batch's own slots are invisible once it returns). Plain StoreLocal
    // alone would lose that outer visibility entirely; plain "store to
    // let_ only" would lose the fast intra-batch slot reads a batch of
    // assignments exists to buy back in the first place.
    StoreLocalAndLet,
    Range,          // pops step, pops end, pops start (pushed in that order); pushes applyRange(start, end, step)
    Index,          // pops idx, pops obj, pushes applyIndexAccess(obj, idx)
    Member,         // a = name pool index (member name); pops obj, pushes applyMemberAccess(obj, name)
    UnaryOp,        // a = (int)oscad::NodeKind; pops 1, pushes applyUnaryOp
    BinaryOp,       // a = (int)oscad::NodeKind; pops 2, pushes applyBinaryOp
    Jump,           // a = target pc
    JumpIfFalse,    // pops; if !truthy(v), pc = a
    JumpIfTrue,     // pops; if truthy(v), pc = a
    OpenLocalScope, // a = slotStart, b = slotCount -- resets slots[a, a+b) to undef
    BuildList,      // a = element count; pops that many values (in reverse push order), pushes a fresh ValueList
    CallFn,         // a = index into CompiledChunk::callSites, b = argument count (pops that many, in push order)

    // -- List-comprehension clause support (Phase 3) ---------------------
    // A single accumulator (a native vector<Value>, not a stack Value) is
    // open for the whole duration of one `[...]` literal that contains any
    // real comprehension clause -- every clause's own contribution (however
    // deeply chained/nested) targets whichever accumulator is topmost,
    // mirroring the interpreter's own single `out` reference threaded
    // through evalListElement/evalListCompBody's recursion. See
    // bytecode_compiler.cpp's compileListElement for the exact mirroring.
    AccumOpen,       // pushes a new empty accumulator
    AccumAppendOne,  // pops one Value (from the value stack), push_back onto the topmost accumulator
    AccumAppendEach, // pops one Value (from the value stack), "each"-flattens it into the topmost accumulator
                     // (see appendEachInto, value.hpp)
    AccumClose,      // pops the topmost accumulator, pushes it as a fresh ValueList (onto the value stack)
    // `each` wrapping a real clause (as opposed to a plain expression, see
    // AccumAppendEach): pops the topmost accumulator's own RAW items
    // (without ever wrapping them in a ValueList) and each-flattens EVERY
    // one of them, individually, into the accumulator that's now on top --
    // mirrors `for (const Value& item : evalListCompBody(inner, ctx))
    // appendEachInto(out, item)` exactly (a per-item flatten, not "flatten
    // the whole inner result as one unit", which AccumClose+AccumAppendEach
    // would do instead and get wrong for a clause whose own items are
    // themselves lists).
    AccumMergeEach,

    // ListCompFor's per-assignment iteration. `a` = an iterList id (see
    // CompiledChunk::numIterLists), unique per assignment across the whole
    // chunk. Each dimension's own IterMaterialize is emitted INSIDE the
    // enclosing dimension's own loop body (compileListElement's own
    // emitDim recursion), so it re-executes once per outer-dimension
    // binding -- required for a later dimension's own RHS to see an
    // earlier one's current value (e.g. `[for (p=[1:N], pt=f(p)) pt]`),
    // matching evalFor's own doc comment (stmt_eval.cpp) and real
    // OpenSCAD.app's verified behavior.
    IterMaterialize, // pops one Value (the assignment's RHS), expandIterable()s it into iterLists[a], resets its index
    // Resets iterLists[a]'s index to 0 WITHOUT re-materializing. UNREACHABLE
    // as of the materialize-inside-the-nesting fix above: re-materializing
    // on every dimension re-entry already resets the index as a side
    // effect (see IterMaterialize's own doc comment), so there's no longer
    // a "reset without re-materializing" case left to reach for either
    // ListCompFor (compileListElement) or ModularFor (compileForLoop).
    // Left defined rather than removed in the same change -- a distinct,
    // lower-risk cleanup (same convention as LoadUpvalue's own doc
    // comment, above).
    IterReset,
    IterNext,        // a = loop-variable slot, b = iterList id, c = jump target for exhaustion: if iterLists[b] has a
                     // next value (at its current index), write it to slots[a], advance the index, fall through;
                     // else jump to c (index is left as-is; the next IterMaterialize for this id will restart it)

    // ListCompCFor's runaway-loop guard, mirroring evalListElement's own
    // 1,000,000-iteration safety limit exactly (see its own doc comment
    // there for why the limit exists at all). a = a slot reserved purely
    // as this loop's own iteration counter (never a real local, never
    // resolvable by name), b = the limit. `node` (not `pos`) is used here
    // since Evaluator::error() needs a real ASTNode for its TRACE walk,
    // not just a Position.
    CheckIterLimit,

    // -- Closures/upvalues (Phase 2) --------------------------------------
    // a = index into CompiledChunk::upvalues. At runtime, searches the live
    // call stack (Evaluator::findUpvalue) for a still-active call of the
    // upvalue's own target declaration and reads that call's own slot --
    // undef if that call already returned. Never needs a STORE counterpart:
    // a captured variable is always a parameter/let-binding of some
    // ENCLOSING, already-executing call, and nothing this phase compiles
    // ever writes back into an enclosing call's own slot (let/ListCompLet
    // assignments always target a freshly-opened scope of their OWN, never
    // a parent's).
    //
    // NOTE: as of Op::MakeClosure (below), no CompiledChunk that's ever
    // actually registered (chunkCache_/literalChunkCache_) has a non-empty
    // `upvalues` list any more -- a FunctionLiteral with any real capture
    // need (direct or transitively bubbled up from a nested literal, see
    // bytecode_compiler.cpp's FunctionLiteral case) is now handled via
    // Op::MakeClosure instead, and always runs interpreted when invoked
    // (Evaluator::lookupCompiledLiteralChunk finds no entry for it). This
    // opcode and Evaluator::findUpvalue/CallStackFrame::upvalueParent are
    // therefore unreachable dead code today, left in place rather than
    // removed in the same change that made them unreachable -- deleting
    // them is a distinct, lower-risk cleanup, not bundled in here.
    LoadUpvalue,

    // Escaping-closure support. a = index into CompiledChunk::closureSites.
    // Builds a FRESH captured environment every time this instruction
    // actually runs (never a compile-time constant -- a loop creating one
    // closure per iteration must capture THAT iteration's own values, not
    // share one snapshot) by reading each of the site's own captures
    // straight out of the CURRENTLY EXECUTING frame's own `slots` (see
    // ClosureSite's own doc comment for why every capture, however deeply
    // the literal was originally nested, always resolves against the one
    // chunk actually running Op::MakeClosure), and constructs
    // Closure{node, capturedTrail} -- reusing Closure::capturedLet (value.hpp)
    // and callCtxFor's existing capturedLet-rooting (user_calls.cpp)
    // UNCHANGED: invoking this closure later works through the exact same
    // machinery any interpreter-created escaping closure always has, no new
    // invocation-side code needed at all (its own body may itself run
    // compiled too now, see Evaluator::lookupCompiledLiteralChunk). Replaces
    // Op::PushConst's frozen `Closure{&n, nullptr}` specifically for a
    // literal whose (transitively merged) capture set is non-empty; a
    // literal that closes over nothing at all -- even transitively -- still
    // takes the cheaper PushConst path, unchanged.
    MakeClosure,

    // A module literal's value (`module(s) { ... }`): a Closure over the
    // literal's declaration whose captured trail is a child of the defining
    // ctx.let_ (module bodies keep their variables there) carrying every
    // local the compiler could see at that point -- the frame's own slots and
    // each enclosing level's, which no EvalContext can see. `a` indexes
    // CompiledChunk::moduleClosureSites. Its body is compiled separately, as
    // any module's is, when it is called.
    MakeModuleClosure,

    // Letrec support for TWO OR MORE sibling `let`-bound closures that
    // reference each other by name (fnliterals.scad-style mutual
    // recursion, e.g. isEven/isOdd each calling the other) -- see the
    // LetOp compile case's own doc comment (bytecode_compiler.cpp) for why
    // a forward reference (an EARLIER closure referencing a LATER sibling
    // that doesn't exist yet at the point the earlier one is constructed)
    // can't be resolved by Op::MakeClosure itself the way a self-reference
    // is: there's nothing to read OR self-patch into, since the later
    // sibling hasn't even been created yet. a = consumer's own local slot
    // (already holds a MakeClosure-created closure, via a preceding
    // Op::StoreLocal), b = name pool index (the captured name, inside the
    // consumer's own capturedTrail, that's finally ready), c = the local
    // slot the just-constructed sibling was JUST stored into (also via a
    // preceding Op::StoreLocal) -- patches slots[a]'s own capturedTrail
    // with slots[c], keyed by name b.
    PatchClosureCapture,

    // A call whose callee isn't statically resolvable to a builtin or a
    // named FunctionDeclaration (see CallFn) -- the callee expression is
    // compiled to push its own Value first, THEN each argument (so at
    // runtime: pop args, pop callee, in that order). a = index into
    // CompiledChunk::callSites (its `calleeName` is only ever used for the
    // "unknown function" warning here, empty unless the callee was a
    // plain identifier -- matches evalFunctionCall's own behavior), b =
    // argument count. If the popped callee doesn't hold a FunctionLiteral
    // pointer, warns (if calleeName is non-empty) and pushes undef,
    // exactly like the interpreter's own fallback.
    CallDynamic,

    // -- Tail-call optimization (Phase B) ---------------------------------
    // Same operands/semantics as CallFn/CallDynamic, emitted instead of
    // them ONLY for a PrimaryCall the compiler determined is in tail
    // position (bytecode_compiler.cpp's `tail` param threaded through
    // compileExpr) AND resolves to a non-builtin callee. Whether a given
    // hop is actually eligible to trampoline (isolated, i.e. not
    // closure-nested inside the currently-executing call -- see
    // Evaluator::isolatedCallCtxFor's own doc comment) is a RUNTIME fact
    // the compiler can't know, so runChunk's handler for these two
    // opcodes checks it dynamically: eligible -> fills the caller-supplied
    // TailCallRequest and returns immediately (short-circuiting runChunk's
    // own pc loop); not eligible -> falls back to doing exactly what
    // CallFn/CallDynamic already do (a real recursive call), no different
    // from today.
    CallFnTail,
    CallDynamicTail,

    // -- echo()/assert() expression forms, import()/object() calls -------
    // a = index into CompiledChunk::echoSites, b = argument count (pops
    // that many, in push order, same convention as CallFn). Formats+emits
    // via Evaluator::emitEcho, then falls straight through to whatever
    // follows in the instruction stream (the body -- no jump needed,
    // exactly like LetOp's own straight-line "assignments then body"
    // shape; echo() always evaluates every argument unconditionally, so
    // there's no branch to emit here).
    Echo,
    // `profile_time(args) body`: ProfileTimeStart pops its b evaluated
    // arguments, keeps the label (argument a, the named one, unless it is
    // undef, then argument c, the first positional; -1 for none) and
    // pushes it with the clock's start time; ProfileTimeEnd, after the
    // body, pops body/start/label, prints the PROFILE line and pushes the
    // body's value back.
    ProfileTimeStart,
    ProfileTimeEnd,

    // -- Module-body compilation (Stage 2) --------------------------------
    // A call to a user module resolved to a specific ModuleDeclaration AT
    // COMPILE TIME (see CompiledChunk::ModuleCallSite) -- the module-side
    // analog of Op::CallFn. a = index into CompiledChunk::moduleCallSites.
    // Arguments are NOT pre-pushed onto the operand stack the way CallFn's
    // are (bindArgs runs directly against site.callNode->arguments at
    // runtime instead) -- module-call argument evaluation was never the
    // recursion-safety target here, so there's no need to teach the
    // compiler a separate "push each arg" step just for this. Produces no
    // stack Value at all: its effect is entirely the side effect of
    // splicing (or wrapping into a synthetic "union") whatever CSGNodes
    // the callee's body produces into the CURRENT treeStack_ frame -- see
    // Evaluator::spliceModuleChildren's own doc comment (bytecode_vm.cpp)
    // for why this is always the splice branch, never the "wrap as a
    // builtin-tagged CSGNode" one evalModularCall's own general form also
    // has (Op::CallModule only ever targets a resolved USER module, for
    // which splice is unconditional).
    CallModule,

    // A module call naming no module or builtin at compile time: it may be a
    // call through a module value (`m();`, m a variable holding one, #1190).
    // `a` indexes nativeStatements. When m holds a user module or literal --
    // and no module of that name turned up at run time -- the call runs as
    // Op::CallModule's does, so recursion through a module value is as deep
    // as through a named one. Anything else (a builtin module value, an
    // unknown name) is Op::NativeStatement exactly.
    CallModuleValue,

    // -- Builtin-wrap compilation (closes the "NativeStatement gap" for ----
    // -- translate/rotate/scale/mirror/multmatrix/resize/color/#/%/!, ------
    // -- hull/minkowski/render/linear_extrude/rotate_extrude/projection/ ---
    // -- offset/roof) --------------------------------------------------------
    // A builtin-with-children statement that isn't a "call" the way
    // Op::CallModule's target is (no callStack_/profiling participation,
    // no named scope with upvalue semantics -- see CompiledChunk::
    // BuiltinWrapSite's own doc comment for the full "why this doesn't
    // need vmCallStack_/pushBracketedModuleFrame-style bracketing"
    // reasoning) -- so unlike Op::CallModule, its children compile INLINE
    // into the SAME instruction stream (via compileStatementList, exactly
    // like Op::OpenLetScope's own body does for ModularLet) rather than
    // becoming a separate chunk. Exists because falling through to
    // Op::NativeStatement here was a REAL, proven Windows/MSVC crash risk
    // for a recursive translate()/multmatrix()-wrapped module chain (see
    // this project's own session notes: BOSL2's attachable() machinery
    // needs native reentry depth ~55, past the empirically-proven-unsafe
    // Windows ceiling for that reentry mechanism -- no depth-guard tuning
    // could satisfy both "the real script works" and "Windows doesn't
    // crash", only eliminating the native reentry itself could).
    //
    // a = index into CompiledChunk::builtinWrapSites. Runtime handler:
    // captures ev.randsCallCount() BEFORE any argument resolution
    // (mirrors Evaluator::buildTreeNode's own ordering exactly -- doing
    // this AFTER would silently drop uncacheable/ManifoldCache taint
    // tracking for a rands() call embedded in the wrapper's own
    // arguments), computes this site's own params for every kind except
    // Modifier (empty, no ctx push) via that kind's own native
    // compute function (computeTransformParams/computeColorParams/etc.,
    // builtins.hpp) -- always a possibly-$-scoped child EvalContext,
    // pushed onto f.ctxChain unconditionally for every non-Modifier kind
    // -- pushes a fresh ev.treeStack_
    // frame, and stashes {params, randsBefore, siteIdx} onto
    // VmFrame::builtinWrapStack (a real per-frame LIFO
    // stack, not a single slot: Push/PopBuiltinWrap pairs can nest or
    // sequence within one frame's own instruction stream, e.g.
    // `translate(a) translate(b) recur();`). The compiler always emits a
    // plain Op::CheckDebugStatement immediately before this (see
    // emitBuiltinWrap, bytecode_compiler.cpp), mirroring ModularEcho/
    // ModularAssert's own pattern -- NOT skipped the way Op::CallModule's
    // own call site skips one: this is a genuine statement doing real
    // work here, unlike a module call (which transfers control to a
    // declaration whose OWN body statements each get their own check
    // instead).
    PushBuiltinWrap,

    // Closes the matching Op::PushBuiltinWrap bracket: pops
    // VmFrame::builtinWrapStack's own top entry FIRST (before anything
    // that can itself throw, e.g. Evaluator::setTreeDepthOrThrow below --
    // so the exception-teardown path's own pending count is already
    // correct if THIS throws); pops
    // the ctx Push made (every kind except Modifier); pops ev.treeStack_
    // to retrieve the children this bracket's own body produced, and
    // builds the tagged CSGNode exactly like Evaluator::buildTreeNode's
    // own post-resolveBody() half does
    // (kind/node/isBuiltin=true/children/params/uncacheable/
    // setTreeDepthOrThrow), pushing it onto the new top of treeStack_. a
    // = index into CompiledChunk::builtinWrapSites (same site Push used).
    //
    // teardownVmCallStackDownTo's own exception path (bytecode_vm.cpp)
    // pops frame->builtinWrapStack.size() additional treeStack_ entries
    // per torn-down frame, on top of its existing ownsModuleSplice-gated
    // pop -- required because an exception can leave N of these brackets
    // open in one frame, unlike the "at most one Op::CallModule splice
    // per frame" shape that gated pop was originally sized for. See
    // releaseVmFrame's own doc comment (user_calls.cpp) for a real,
    // previously-ASan-caught bug from exactly this class of mismatched-
    // bookkeeping-vs-treeStack_-depth mistake (a 1-bit version of the
    // same seam, now a counter).
    PopBuiltinWrap,

    // -- CSG-wrap compilation (closes the LAST native-reentry source in ----
    // -- the original NativeStatement gap: union()/difference()/           -
    // -- intersection()/intersection_for) -----------------------------------
    // union()/difference()/intersection() weren't covered by the original
    // Op::PushBuiltinWrap (see that op's own doc comment) because they need
    // bespoke bookkeeping PushBuiltinWrap's single all-children bracket
    // doesn't do: Evaluator's own resolveCsg (booleans.cpp) evaluates each
    // TOP-LEVEL child statement of the block SEPARATELY and records how
    // many CSGNodes it individually contributed ("group_sizes") -- e.g.
    // `difference(){ A; B; C; }` = A - (B u C), preserving A's own group
    // even when A itself expands to more than one body (an attachable()-
    // style call returning parent+children as one operand). A flat
    // all-children bracket the way Transform/Color/Modifier use would lose
    // that grouping entirely. This op pair (PushCsgWrap/PopCsgWrap) plus
    // Op::CsgGroupStart/CsgGroupEnd (below) replicate resolveCsg's exact
    // two-pass shape (all assignments first, THEN one evalChildren-per-
    // geometry-statement) as inline compiled bytecode instead, exactly as
    // PushBuiltinWrap already did for translate/rotate/scale/mirror/
    // multmatrix/resize/color/#/%/! -- same rationale (a recursive
    // union()/difference()/intersection()-wrapped module chain was still a
    // real Windows native-reentry depth risk, just never independently
    // fixed when PushBuiltinWrap's own set was).
    //
    // a = index into CompiledChunk::csgWrapSites. Runtime handler: captures
    // ev.randsCallCount() BEFORE argument resolution (same rands-in-args
    // taint reasoning as PushBuiltinWrap); for a `hasArgs` site (union/
    // difference/intersection) resolves the (rare, $-only) arguments via
    // resolveCallArgs exactly like resolveCsg itself does (discarding the
    // positional/named result -- these take no real parameters -- keeping
    // only the possibly-$-scoped child ctx) and pushes that ctx onto
    // f.ctxChain unconditionally (mirrors Transform/Color's own
    // unconditional push -- a bare `union() {...}` with no `$fn=...`
    // override still pushes a ctx that's merely a copy, cheap and uniform
    // rather than a special-cased branch); intersection_for (`hasArgs`
    // false -- it isn't a call, has no `.arguments`) skips both entirely,
    // matching resolveIntersectionFor's own use of its caller's ctx
    // unchanged (its per-ITERATION child ctxs are a completely separate
    // concern, handled by the compiled cartesian loop's own Op::
    // ForIterNext, not by this bracket). Either way: pushes a fresh
    // ev.treeStack_ frame (every child statement's/iteration's own
    // CSGNode(s) land flat in this ONE frame -- mirrors Evaluator::
    // buildTreeNode/evalModularCall's own single treeStack_.emplace_back()
    // around the whole call, not one per group), and stashes {op,
    // randsBefore, siteIdx, empty groupSizes} onto VmFrame::csgWrapStack (a
    // real per-frame LIFO, same reasoning as builtinWrapStack: nested/
    // sequenced CSG wraps within one frame's own instruction stream, e.g.
    // `union() { difference() {...} }`). The compiler always emits a plain
    // Op::CheckDebugStatement immediately before this (see emitCsgWrap/
    // compileIntersectionForLoop, bytecode_compiler.cpp), mirroring
    // emitBuiltinWrap's own pattern -- this is a genuine statement doing
    // real work here, not a call transferring control to a declaration.
    PushCsgWrap,

    // Opens one "group" within an already-open Op::PushCsgWrap bracket --
    // emitted immediately before each top-level GEOMETRY child statement's
    // own inline-compiled bytecode (compileStatementList of exactly that
    // one statement). Records ev.treeStack_.back().size() into
    // csgWrapStack.back().groupStartSize -- always operates on the
    // TOPMOST (innermost still-open) csgWrapStack entry, matching
    // PopBuiltinWrap's own back()-is-always-mine LIFO discipline, so no
    // operand is needed. Assignments among the block's children are
    // compiled separately, BEFORE any CsgGroupStart/End pair at all (see
    // emitCsgWrap) -- mirrors resolveCsg's own two-pass split exactly
    // (Evaluator::evalChildren(assignNodes, effCtx) always runs to
    // completion before the per-geoNode loop starts).
    CsgGroupStart,

    // Closes the matching Op::CsgGroupStart: computes
    // ev.treeStack_.back().size() - csgWrapStack.back().groupStartSize
    // (how many CSGNodes THIS one top-level statement just contributed,
    // however many that turned out to be -- 0 for a statement whose own
    // evaluation spliced nothing, e.g. a no-op unknown-module warning; >1
    // for an attachable()-style multi-body operand) and appends it, as a
    // Value, onto csgWrapStack.back().groupSizes -- exactly one entry per
    // top-level geometry statement, in source order, mirroring resolveCsg's
    // own `groupSizes.push_back(Value{...})` loop. Bit 4 of `a`: the statement is an `if` (no else), an operand
    // exactly when it took its branch, read from ev.lastIfTaken.
    CsgGroupEnd,

    // Sets ev.lastIfTaken = (a != 0) as an `if` (no else) finishes. See
    // Evaluator::lastIfTaken.
    SetLastIfTaken,

    // One `children(..., separate=true)` statement inside a CSG bracket.
    // `a` interns the ModularCall in nativeStatements.
    //
    // A statement of its own, rather than a CsgGroupStart/End pair around
    // compiled code, because how many groups it contributes is only known
    // at RUNTIME -- `children([2:$children-1], separate=true)` reads
    // $children, and the compiler emits its group boundaries long before
    // any of that exists. So this op expands the call (the same
    // Evaluator::expandSeparatingChildren the interpreter uses, so the two
    // engines cannot drift) and records one group per expanded statement.
    //
    // Not an interpreter bail: the forwarded statements go through
    // evalChildren, which self-gates and retries its own compiled chunks.
    CsgGroupChildren,

    // Closes the matching Op::PushCsgWrap bracket: pops
    // VmFrame::csgWrapStack's own top entry FIRST (before anything that can
    // itself throw, e.g. setTreeDepthOrThrow below -- same "exception-
    // teardown's own pending count must already be right" reasoning as
    // PopBuiltinWrap), pops the ctx Push pushed (only when `hasArgs`),
    // pops ev.treeStack_ to retrieve every group's own CSGNode(s) (flat,
    // exactly like resolveCsg's own `children` result -- group boundaries
    // live only in group_sizes, never in the CSGNode list's own shape), and
    // builds the tagged CSGNode exactly like Evaluator::buildTreeNode's own
    // post-resolveBody() half does, with params = {"group_sizes":
    // ValueList(pending.groupSizes)} plus, only when `includeOpParam`,
    // "op": site.op -- byte-for-byte what native resolveCsg returns for
    // union/difference/intersection (generateCsg needs "op" to
    // disambiguate the ONE function it shares across all 3) and what
    // native resolveIntersectionFor returns (no "op" key at all --
    // generateIntersectionFor is its own dedicated, separately-registered
    // function, never needs one) -- pushing the result onto the new top of
    // treeStack_. a = index into CompiledChunk::csgWrapSites (same site
    // Push used).
    //
    // teardownVmCallStackDownTo's own exception path (bytecode_vm.cpp) pops
    // frame->csgWrapStack.size() additional treeStack_ entries per
    // torn-down frame, alongside its existing builtinWrapStack/
    // ownsModuleSplice accounting -- same reasoning as PopBuiltinWrap's own
    // doc comment: an exception can leave N of these brackets open in one
    // frame.
    PopCsgWrap,

    // A `children()` / `children(N)` statement -- the runtime-varying
    // sibling of Op::CallModule/Op::PushBuiltinWrap, closing the LAST
    // dominant native-reentry source (BOSL2's attachable() calls
    // children() at nearly every wrapper level; measured 85 of 93 native
    // reentries in a real script). Unlike PushBuiltinWrap's constructs,
    // the forwarded children aren't known at compile time (they're the
    // CALLER's own call-site statements, carried on ctx.childrenNodes/
    // childrenCallerCtx -- see Evaluator::buildModuleChildCtx), so they
    // can't compile inline; instead the handler resolves the list at
    // RUNTIME, looks up/compiles its chunk (the same
    // childrenListChunkCache_ tryRunCompiledChildren uses, via
    // lookupOrCompileChildrenListChunk -- gated on useBytecodeVm() &&
    // inResolvePass_, the cache is pass-scoped), and pushes it onto
    // vmCallStack_ directly, mirroring Op::CallModule's own zero-native-
    // call push -- but with a THIRD frame shape: splice-owning like a
    // module frame (ownsModuleSplice=true, mirroring evalModularCall's
    // own unconditional splice branch for "children"), yet bracketless
    // like a bare frame (children() never gets a callStack_/profiling
    // entry natively either -- only enterUserCall pushes those, and
    // resolveChildren/builtinChildren never call it). driveVm's existing
    // completion branch and teardownVmCallStackDownTo both already
    // handle that combination (their bracket and splice concerns are
    // independent).
    //
    // Handler ordering is load-bearing: checkDebug fires in-handler
    // against the scope-wrapped ctx (byte-for-byte what Op::
    // NativeStatement does -- NOT via an emitted Op::CheckDebugStatement,
    // whose handler passes the un-wrapped ctx); randsBefore is captured
    // BEFORE argument resolution (rands-in-args taint, same lesson
    // PushBuiltinWrap already encodes); and treeStack_ is pushed LAST,
    // immediately before the frame push / native fallback (an early-out
    // or a throw during arg resolution then has nothing to clean up --
    // the native path's own catch{pop;throw} has no equivalent here, so
    // the reorder IS the exception-safety mechanism). The not-eligible
    // fallback reuses the ALREADY-resolved args (never evalStatement,
    // which would re-resolve them: double rands(), double side effects)
    // by inlining evalModularCall's own children branch around a native
    // evalChildren call. a = index into CompiledChunk::nativeStatements
    // (the ModularCall node -- arguments, error position, splice node;
    // no separate site table needed).
    CallChildren,

    // A single "native passthrough" statement -- every builtin module call
    // not covered by Op::PushBuiltinWrap/Op::PushCsgWrap (see those ops'
    // own doc comments for exactly which builtins ARE covered -- cube/
    // sphere/import/text/surface/etc., the true LEAVES that never take a
    // `children` block at all, so wrapping a recursive call inside one
    // isn't even syntactically possible), the `*` modifier's own no-op
    // case, or a user-module call that didn't resolve at compile time
    // (shadowed, forward-declared, or otherwise not statically known) --
    // anything compileStatementList doesn't give its own real bytecode.
    // (Assignment/ModularEcho/ModularAssert/ModularLet used to fall here
    // too; they now have their own real bytecode -- Op::StoreModuleVar/
    // Op::Echo/Op::AssertPass+AssertFail/Op::OpenLetScope+StoreLetVar -- purely
    // a throughput change, since none of these were ever the recursion-
    // depth risk this compiler targets. `#`/`%`/`!` modifiers and
    // translate/rotate/scale/mirror/multmatrix/resize/color used to fall
    // here too, for the SAME throughput reasoning -- WRONG in that one
    // specific case: a recursive module call wrapped in one of these is
    // exactly the pattern that made this op's own native reentry a
    // genuine Windows crash risk in practice, not just a missed
    // optimization. See Op::PushBuiltinWrap's own doc comment for the
    // real story and the fix. children() fell here too, and was the LAST
    // and largest such reentry source once PushBuiltinWrap's own set was
    // covered -- it now has Op::CallChildren, above. union()/difference()/
    // intersection() fell here too, and were the last remaining REAL
    // native-reentry risk among ModularCall-shaped statements (bespoke
    // group_sizes bookkeeping meant they couldn't just reuse
    // PushBuiltinWrap's own bracket) -- they now have Op::PushCsgWrap,
    // above. hull()/minkowski()/render()/linear_extrude()/rotate_extrude()/
    // projection()/offset()/roof() fell here too, closing out every
    // remaining non-leaf builtin whose OWN children can wrap a recursive
    // call in an idiomatic script (a rounded-hull chain, a recursive
    // extrude, etc.) -- they now share Op::PushBuiltinWrap's own bracket
    // via 6 new Kind values (Passthrough/LinearExtrude/RotateExtrude/
    // Projection/Offset/Roof), reusing the exact same mechanism rather
    // than inventing another. intersection_for -- NOT a ModularCall at
    // all, its own NodeKind -- fell here too and was the true LAST
    // native-reentry gap; it now shares Op::PushCsgWrap's own bracket
    // (CsgWrapSite::hasArgs/includeOpParam both false for it) wrapped
    // around a compiled cartesian-product loop reusing Op::ForIterNext/
    // ForIterEnd/NativeIterMaterialize verbatim (see
    // compileIntersectionForLoop, bytecode_compiler.cpp) -- one Op::
    // CsgGroupStart/CsgGroupEnd pair per full iteration instead of per
    // source statement. Every non-leaf builtin construct is covered now.)
    // a = index into CompiledChunk::nativeStatements. Runtime just does
    // what Evaluator::evalChildren's own per-statement loop already does
    // for one node: derive childCtx via ctx.withScope(...), checkDebug,
    // evalStatement. These are still "leaf-shaped" for what's left here
    // now that Op::PushBuiltinWrap/Op::PushCsgWrap have peeled off every
    // proven-risky construct: real recursion safety for a recursive module
    // chain is covered by CallModule/PushBuiltinWrap/PushCsgWrap/
    // ForIterNext/the Jump-based if/for control flow, not by how many of
    // THESE sit alongside them in the same body.
    NativeStatement,

    // A call to a builtin module found in resolveDispatch() at compile time
    // (cube(), polygon(), text(), ...) -- every builtin the wraps above do
    // not cover. a = index into CompiledChunk::builtinModuleSites. Runs
    // Evaluator::callBuiltinModule with the resolve function the compiler
    // found, after the same scope-wrapped checkDebug as NativeStatement --
    // so no evalStatement dispatch and no runtime name lookup.
    CallBuiltinModule,

    // If/if-else's own condition, evaluated NATIVELY (Evaluator::
    // evalExprMaybeCompiled -- gets the SAME expression-level compilation
    // a bare statement-context expression already would, just not folded
    // into THIS chunk's own instruction stream) rather than compiled
    // inline -- module-body compilation's job is the STATEMENT-level
    // control flow (so a recursive module call nested inside doesn't hide
    // behind a native evalStatement call), not re-deriving expression
    // compilation tryCompileStatementExpr already does. a = index into
    // CompiledChunk::nativeExprs, b = jump target on false (mirrors
    // JumpIfFalse's own semantics, just with a native condition source
    // instead of a popped stack Value).
    NativeCondJumpIfFalse,

    // The "entering this branch/iteration" expr-level checkDebug marker
    // ModularIf/ModularIfElse/ModularFor's own interpreted forms each fire
    // once (see evalStatement's ModularIf/ModularIfElse cases and evalFor,
    // stmt_eval.cpp) -- a = index into CompiledChunk::nativeStatements
    // (reusing that same table; the entry here is whichever ASTNode the
    // interpreter would have passed to checkDebug -- the branch/body's
    // own first statement, or the ModularIf/For node itself when that
    // branch/body is empty).
    NativeCheckDebugExprLevel,

    // One ModularFor assignment's own RHS range/list expression, evaluated
    // NATIVELY (same reasoning as NativeCondJumpIfFalse) and materialized
    // into an IterList exactly like the existing (list-comprehension)
    // Op::IterMaterialize -- a = index into CompiledChunk::nativeExprs, b
    // = iterList id.
    NativeIterMaterialize,

    // Statement-for's own per-iteration advance -- the module-body analog
    // of Op::IterNext, but binding into ctx.let_ (a real, dynamically-
    // discoverable statement-scope variable, exactly like the
    // interpreter's own per-iteration childCtx.let_->set()) instead of a
    // slot, and -- critically -- pushing a FRESH child EvalContext onto
    // f.ctxChain for the upcoming iteration rather than mutating the
    // current one in place: evalFor derives a brand-new childCtx per
    // iteration (see stmt_eval.cpp), so an ordinary local assignment made
    // inside the loop body doesn't trip evalAssignment's own "was
    // assigned on line N but overwritten" warning on iteration 2 onward,
    // and so a value bound in one iteration never leaks into the next.
    // a = name-pool index (the loop variable's own name), b = iterList id,
    // c = jump target on exhaustion (taken WITHOUT pushing a new ctx --
    // mirrors the cartesian loop simply not entering the body once that
    // dimension is exhausted). `node` = the Assignment AST node, for the
    // matching per-iteration checkDebug call (mirrors evalFor's own
    // `checkDebug(*node.assignments[depth], childCtx)`). Always paired
    // with a matching Op::ForIterEnd at the bottom of the SAME dimension's
    // loop body.
    ForIterNext,

    // Pops the ctx Op::ForIterNext just pushed for the iteration that's
    // ending (f.ctxChain.pop_back()) and jumps back to that same
    // ForIterNext instruction to attempt the next one. a = jump target
    // (the matching ForIterNext's own pc).
    ForIterEnd,

    // -- Module-body leaf-statement compilation (throughput, not a --------
    // -- recursion-safety concern -- see NativeStatement's own doc comment
    // for why THAT stayed native for these same node kinds in Stage 2;
    // this closes the "every sub-expression is a separate nested driveVm
    // call via evalExprMaybeCompiled" gap instead by inlining them into
    // the enclosing chunk's own instruction stream) --------------------
    //
    // A module-body statement's own top-level checkDebug -- the compiled
    // analog of what evalChildren's native per-statement loop / Op::
    // NativeStatement's own handler already does for the SAME node
    // (`ev.checkDebug(*stmt, ctx)`, exprLevel=false, forced=false) -- kept
    // as a real op so a compiled statement's debug behavior is identical
    // to its native form: the debugger runs compiled code too.
    // a = index into CompiledChunk::nativeStatements (reusing that table).
    CheckDebugStatement,

    // Assignment's own compiled form -- pops one Value (already evaluated
    // via an ordinary inline compileExpr, NOT native evalExprMaybeCompiled)
    // and replicates Evaluator::evalAssignment exactly: a `$`-prefixed name
    // goes to ctx.dyn (+ dynExplicit), everything else checks
    // ctx.dynPositions for the "assigned but overwritten" warning, then
    // writes ctx.let_ and records this position. Never slot-addressed --
    // module-level/top-level assignments are always ctx-visible, dynamic-
    // scope writes, exactly like today. a = name pool index, pos = the
    // Assignment node's own position (for both the overwritten warning and
    // the position recorded into dynPositions).
    StoreModuleVar,

    // ModularEcho/ModularAssert's own statement form share Op::Echo and
    // Op::AssertPass/AssertFail (below) with the expression forms: both are
    // statement-shaped already (no value pushed, straight fall-through).

    // Isolates ONE inline-compiled sub-expression's own `$`-writes from the
    // rest of this chunk's shared, long-lived ctx -- pushes ctx.
    // letChildCtx() (reads still see through to the parent level; only
    // WRITES are isolated) onto f.ctxChain, mirroring exactly what
    // runCompiledExprChunk's own wrapper already does for a native call
    // into a compiled EXPRESSION chunk (evalExprMaybeCompiled). Needed
    // because a module-body statement's own inline-compiled sub-
    // expression (Assignment's RHS, one echo()/assert() argument) has NO
    // such wrapper of its own the way a genuinely separate chunk call
    // does -- without this, `v1 = let($fn=55) f(); v2 = f();` leaks $fn=55
    // into v2 too (caught for real by UserFunction.
    // DollarVarLetAsAssignmentRhsDoesNotLeak once Assignment got its own
    // inline compiled form). Always emitted, unconditionally, around
    // EVERY such sub-expression -- not just ones statically known to
    // contain a `let($...)` -- for the same reason runCompiledExprChunk's
    // own wrapper is unconditional: a nested call/closure could still
    // reach one indirectly, and the cost when nothing $-scoped is present
    // is just one cheap trail-level open, not a real expression re-walk.
    OpenExprScope,
    // Pops the ctx OpenExprScope just pushed (f.ctxChain.pop_back()) --
    // always paired, immediately after the sub-expression's own compiled
    // code finishes (its RESULT, if any, is already on f.stack by then;
    // this only tears down the ctx, never touches the value stack). Also
    // reused to close Op::OpenLetScope's own child ctx (below) -- both are
    // just "pop the current ctx level", identical either way.
    CloseExprScope,

    // ModularLet's own (statement-form) child scope, ALSO used to bracket
    // an if/else branch body (see ModularIf/ModularIfElse in
    // bytecode_compiler.cpp) -- a branch is its own scope in OpenSCAD and
    // needs exactly this same child ctx, so one opcode covers both -- mirrors
    // Evaluator::evalLetBlock's own `ctx.childCtx(nullptr, std::nullopt,
    // ctx.childrenNodes, ctx.childrenCallerCtx)` call exactly, pushed onto
    // f.ctxChain (Op::CloseExprScope, above, pops it back off once the
    // let-block's own body finishes compiling/running). Every assignment's
    // own RHS is compiled+evaluated BEFORE this runs (while the PARENT ctx
    // is still current -- see ModularLet's own compileOneStatement case,
    // bytecode_compiler.cpp, for why: the statement form's RHS must never
    // see an EARLIER sibling's own write in the SAME let-block, unlike the
    // let-EXPRESSION form's sequential visibility), each left on f.stack;
    // only the WRITES (Op::StoreLetVar, below) happen after this runs.
    OpenLetScope,

    // Op::StoreLetVar -- pops one value and writes it into the CURRENT ctx
    // (by then, the child Op::OpenLetScope just pushed) via the same
    // `$`-prefix branch Op::StoreModuleVar uses, but WITHOUT its
    // dynPositions "assigned but overwritten" bookkeeping -- evalLetBlock's
    // own writes never do that check either (a let-block's own child scope
    // is always fresh, so "reassigning the same name in the same scope"
    // can never happen the way a module-body Assignment's own can). a =
    // name pool index, pos = the Assignment node's own position (unused by
    // the handler itself, kept for consistency/future debugging only).
    StoreLetVar,

    // assert(): the condition is compiled first, then JumpIfFalse to the
    // failure path; the passing path never evaluates any other argument
    // (see Evaluator::evalAssert). a = index into CompiledChunk::assertSites.
    // AssertPass prints the site's unexpected-argument warnings and runs a
    // statement's chained children; it is emitted only when the site has
    // either. AssertFail pops every non-condition argument (source order)
    // and throws via Evaluator::failAssert.
    AssertPass,
    AssertFail,
    // a = nativeStatements index of the AST node whose arm this is. Emitted
    // only when the Evaluator was built with coverage on (compile-time
    // flag, and chunks are per-Evaluator): Evaluator::coverHit(node), nothing
    // else. Marks the arms the debugger never checkpoints in compiled code
    // -- ternary arms, comprehension if/else arms, `&&`/`||` right operands.
    Cover,
};

// Which of an assert() call's arguments are its condition and message, and
// whether the call has any unexpected argument to warn about -- all fixed by
// the call's shape, so worked out once per call site (assertLayout,
// stmt_eval.cpp). -1 = not given.
struct AssertLayout {
    int cond = -1;
    int msg = -1;
    bool warns = false;
};
AssertLayout assertLayout(const std::vector<std::unique_ptr<oscad::Argument>>& arguments);

struct Instruction {
    Op op;
    int a = 0;
    int b = 0;
    // Only meaningful for UnaryOp/BinaryOp (the cases that can warn()).
    const oscad::Position* pos = nullptr;
    // Only meaningful for CheckIterLimit (needs a real ASTNode, not just a
    // Position, for Evaluator::error()'s TRACE walk).
    const oscad::ASTNode* node = nullptr;
    // Only meaningful for IterNext (needs a 3rd int alongside a/b) --
    // declared last so every existing `{op, a, b, pos}` 4-positional
    // aggregate-init call site stays valid unchanged (c/node/pos all
    // default when trailing members are omitted).
    int c = 0;
    // Index into CompiledChunk::stopSites when this instruction begins one
    // of the interpreter's statement-level debug stops, else -1. driveVm
    // stops here when a debugger is attached and the stop's line differs
    // from the frame's last one (or a loop came back round). Fits in the
    // padding after `c`, so it costs no space.
    int stopSite = -1;
};

// A compiled FunctionDeclaration. `params` are always plain-named (a
// $-prefixed parameter bails compilation entirely -- see
// bytecode_compiler.cpp) and each owns exactly one local slot;
// `defaultCode[i]` (parallel to `params`) is that parameter's own default-
// value expression, compiled with an EMPTY local-name scope (see
// bytecode_compiler.cpp's compileDefault) so any reference to ANY parameter
// name inside it -- including its own -- falls through to LOAD_FREE and
// resolves to undef via the ParameterDeclaration fallback, exactly mirroring
// applyDefaults()'s existing sibling-isolated defaultCtx; empty if that
// parameter has no default. `bodyCode` is the function's own expression body.
struct CompiledChunk {
    // String literals whose text holds an escape OpenSCAD calls undefined,
    // with how many: the Evaluator warns for them once, when the chunk is
    // compiled (it has the warning channel; the compiler does not).
    std::vector<std::pair<const oscad::StringLiteral*, int>> undefinedEscapeLiterals;
    // Reassignments merged in the statement lists compiled into this chunk
    // (see mergeReassignments), warned about the same way.
    std::vector<Reassignment> reassignments;
    struct Param {
        std::string name;
        int slot = 0; // unused when isDyn is true -- $-params are never slot-addressed
        // $-prefixed parameter: binds through ctx.dyn (dynamically scoped)
        // instead of a slot -- see compileFunctionLike's own doc comment,
        // bytecode_compiler.cpp, and bindCompiledArgs', bytecode_vm.cpp.
        bool isDyn = false;
    };

    // A call site statically resolved at compile time (see
    // bytecode_compiler.cpp's PrimaryCall case): either a builtin function
    // name (`decl == nullptr`, dispatched through evalBuiltinFunction --
    // `object()` gets its own special dispatch to mergeObjectArgs instead,
    // see bytecode_vm.cpp's CallFn handler, despite still setting
    // isBuiltin=true, since it's already in isBuiltinFunctionName's table),
    // `import` (`isImport=true`, dispatched to importAsValue instead), or a
    // user FunctionDeclaration found via the enclosing declaration's own
    // static scope -- a callee that doesn't resolve to any of these (a
    // function-literal *value* call, an unknown name) bails compilation of
    // the whole containing function instead of appearing here. `argNames[i]`
    // is nullopt for a positional argument, else the named argument's name
    // -- mirrors bindArgs'/resolveArgs' own positional-index-among-
    // positional-args-only rule, replayed at runtime (see bytecode_vm.cpp's
    // CallFn handler).
    struct CallSite {
        bool isBuiltin = false;
        bool isImport = false;
        std::string calleeName;
        const oscad::FunctionDeclaration* decl = nullptr;
        std::vector<std::optional<std::string>> argNames;
        const oscad::ASTNode* callNode = nullptr;
        // Everything below is `calleeName` already looked up, once, here at
        // compile time. The VM used to redo all three on EVERY builtin call:
        // two std::string hashes into static tables plus a string compare
        // against "object", for answers that cannot change once this site is
        // compiled. `declaredParams` points into a function-local static
        // table with process lifetime, so holding the pointer is safe.
        BuiltinFnId builtinId = BuiltinFnId::None;
        const std::vector<std::string>* declaredParams = nullptr;
        bool isObjectBuiltin = false;
        bool isFragmentsBuiltin = false; // needs the frame context ($fn/$fa/$fs)
        // render_module() or function_ref(): needs the frame context and
        // call-order arguments.
        bool isRenderModuleBuiltin = false;
        // Their name lookup scope. A compiled frame's runtime
        // context does not carry the block scope the call sits in, so the
        // compiler's own (the one Op::CallModule resolves against) is kept.
        const oscad::Scope* moduleLookupScope = nullptr;

        // Where each argument of this call goes, worked out once at compile
        // time against `decl`'s parameter list -- see ArgBind. Only filled in
        // for a static user-function callee (`decl` set); a builtin, an
        // import or a dynamic/closure callee has no compile-time parameter
        // list to match against and keeps the name-matching path.
        //
        // The names on both sides of that matching are fixed the moment this
        // site is compiled, but the VM was redoing it on every call, twice:
        // buildBoundArgs linear-scanned a name-keyed BoundArgs (copying each
        // name into it), then bindBoundArgsIntoFrame linear-scanned it again
        // for every parameter, then a third nested loop compared every bound
        // name against every parameter name. A two-argument call did roughly
        // ten std::string comparisons and two string copies to reach an
        // answer that was already known. Binding straight into the frame's
        // slots also MOVES each argument instead of moving it into BoundArgs
        // and copying it back out.
        struct ArgBind {
            int paramIndex = -1;    // >=0: this argument binds that parameter
            // Any FURTHER parameters of the same name. Normally empty, but a
            // declaration may repeat a parameter name -- BOSL2's
            // regular_prism() declares both `length` and `height` twice --
            // and the name-matching path this replaced bound every one of
            // them, because it walked the parameter list asking "is there a
            // bound argument called this?" rather than the other way round.
            // Binding only the first silently left the body reading undef
            // from whichever slot the duplicate name finally resolved to.
            std::vector<int> alsoParams;
            bool toDyn = false;     // instead bind by name into ctx.dyn ($-named, undeclared)
            NamedArgWarning namedWarning = NamedArgWarning::None;
            bool warnTooManyPositional = false;
        };
        std::vector<ArgBind> argBinds;
        bool hasArgPlan = false; // argBinds is authoritative (it is empty for a zero-argument call too)
    };

    // An upvalue read (see Op::LoadUpvalue): `targetDecl` is the enclosing
    // FunctionDeclaration/FunctionLiteral this chunk was lexically nested
    // inside AT COMPILE TIME (matched at runtime via Evaluator::
    // findUpvalue's exact-identity search over the live call stack, the
    // same identity CallStackFrame::declNode is stamped with), `slot` is
    // that declaration's own slot number for the captured variable. `name`
    // is that same variable's source name -- unused by Op::LoadUpvalue
    // itself, needed by Op::MakeClosure's ClosureSite (below), which builds
    // a NAME-keyed captured environment (Closure::capturedLet is a
    // TrailView<Value>, looked up by name at invocation time, exactly like
    // every other escaping closure) rather than a slot-indexed one.
    struct UpvalueRef {
        const oscad::ASTNode* targetDecl = nullptr;
        int slot = 0;
        std::string name;
        // Set only when this entry is a `let(name = function(...) ...)`
        // closure's own reference to ITSELF (bytecode_compiler.cpp's LetOp
        // case, the letrec-style pre-declared-slot path) -- Op::MakeClosure
        // can't read this one out of `slots` the way it does every other
        // capture: at the moment it runs, the closure it's building hasn't
        // been constructed yet (StoreLocal for `name` hasn't executed), so
        // `slots[slot]` would still hold whatever was there before this
        // call. See Op::MakeClosure's own runtime doc comment
        // (bytecode_vm.cpp) for how this is actually resolved (deferred,
        // then patched in after construction).
        bool isSelfReference = false;
    };

    // One FunctionLiteral's own capture list for Op::MakeClosure, computed
    // at compile time (bytecode_compiler.cpp's FunctionLiteral case) as the
    // TRANSITIVE union of: every free variable `node` itself references
    // from outside its own body, PLUS -- for each FunctionLiteral nested
    // anywhere within `node` (however deep) -- whatever THAT nested
    // literal's own ClosureSite still needed from beyond `node`'s own scope
    // (i.e. any capture whose resolution target isn't `node` itself). This
    // "bubbling" is what makes a closure nested inside another compiled-
    // creating closure resolve correctly: at the OUTERMOST level a given
    // capture is actually snapshotted (see Op::MakeClosure's own runtime
    // doc comment, bytecode_vm.cpp), `captures`'s entries resolve against
    // that running chunk's own `slots` array whenever `targetDecl` matches
    // its own declaration -- and, when it doesn't (a capture bubbled up
    // from an even-more-deeply-nested literal), against the enclosing
    // frame via Evaluator::findUpvalue or, failing that, `ctx.let_`
    // (rooted at that OUTER closure's own capturedLet whenever it's itself
    // an escaped invocation) -- regardless of how many literal-within-
    // literal levels `node` was originally nested through in the source.
    //
    // `node`'s own body IS also registered (Evaluator::
    // lookupCompiledLiteralChunk finds a real cache entry for it, same as
    // a zero-capture literal), so a closure invocation can run compiled
    // too, not just its creation: Op::LoadUpvalue/Op::MakeClosure inside
    // that body fall back to `ctx.let_` exactly as described above
    // whenever the live-call-stack walk misses, which is precisely what
    // happens once this closure has actually escaped its creator.
    struct ClosureSite {
        const oscad::FunctionLiteral* node = nullptr;
        std::vector<UpvalueRef> captures;
        // True when the literal's body still contains Op::LoadFree -- a name
        // the compiler could not resolve to a slot or an upvalue. Such a
        // closure is NOT self-contained: LoadFree resolves against whatever
        // ctx is current when the closure is CALLED, so if it escapes the
        // scope that defined it, those names silently resolve to the
        // caller's bindings (or to undef).
        //
        // That is exactly what happens to a function literal declared in a
        // MODULE body: module parameters are bound natively into ctx.let_
        // rather than slot-addressed, and a module chunk is compiled with no
        // enclosing level, so the compiler can resolve none of them. With
        // this set, Op::MakeClosure roots the captured trail at the DEFINING
        // ctx.let_ -- which is what the interpreter has always done
        // unconditionally (see the FunctionLiteral case in expr_eval.cpp).
        bool captureDefiningLet = false;
    };

    // One echo() expression form's own argument names, in source order --
    // see Op::Echo. Not folded into CallSite: an echo() has no callee/decl/
    // isBuiltin identity at all, so those fields would sit permanently
    // unused and misleadingly defaulted.
    struct EchoSite {
        std::vector<std::optional<std::string>> argNames;
        // The ModularEcho statement, when this site came from one -- an
        // `echo(...) cube();` renders its child after echoing, exactly as
        // AssertSite::node does for `assert(...) cube();`. Null for the
        // EXPRESSION form (`echo(...) 1+1`), which has no children.
        const oscad::ModularEcho* node = nullptr;
    };

    // One Op::CallModule site -- a ModularCall statically resolved (at
    // compile time, via the enclosing ModuleDeclaration's own static
    // scope) to a specific user ModuleDeclaration. Unlike CallSite,
    // there's no isBuiltin/isImport branch to represent: a callee that
    // ISN'T a resolved user ModuleDeclaration (a builtin, children(), an
    // unresolvable name) never gets one of these -- it's compiled as a
    // NativeStatement instead (see Op::CallModule's own doc comment for
    // why that's exactly right, not a missed optimization).
    struct ModuleCallSite {
        const oscad::ModuleDeclaration* decl = nullptr;
        const oscad::ModularCall* callNode = nullptr;
        std::string calleeName;
    };

    // One Op::PushBuiltinWrap/PopBuiltinWrap site pair -- a builtin-with-
    // children statement recognized at COMPILE time as one of the small,
    // closed set this covers (see Op::PushBuiltinWrap's own doc comment
    // for the full list and the Windows-crash rationale). Unlike
    // ModuleCallSite, this is NOT "a call" -- see this struct's own `kind`
    // discriminator and Evaluator::evalModularCall/buildTreeNode/
    // evalModifier (csg_resolve.cpp): builtins never touch callStack_ or
    // fire profileEnter/profileExit, native or compiled, so there's no
    // enterUserCall-style bracketing to represent here, just enough to
    // replay the native param-resolution step and rebuild the tagged
    // CSGNode at Pop time.
    //
    // `node`'s concrete type depends on `kind`: every kind except Modifier
    // is a genuine `ModularCall` (down-cast to read `.name`/`.arguments`/
    // `.children`); Modifier sites are the wrapper node itself
    // (`ModularModifierHighlight`/`Background`/`ShowOnly` -- `!`/`#`/`%`;
    // `*`/Disable never reaches here, its child never evaluates at all,
    // so it stays Op::NativeStatement's no-op-shaped native path), which
    // does NOT derive from ModularCall (it derives from
    // ModuleInstantiation directly and carries a single `child`) -- read
    // via its own concrete type when kind == Modifier, never as a
    // ModularCall. Stored as the generic `ASTNode*` here (not a tagged
    // union of concrete pointers) because that's all Op::PopBuiltinWrap
    // itself ever needs `node` for: the resulting CSGNode's own
    // `node`/error-position field.
    //
    // Passthrough/LinearExtrude/RotateExtrude/Projection/Offset/Roof
    // (added for hull()/minkowski()/render()/linear_extrude()/
    // rotate_extrude()/projection()/offset()/roof()) share Transform/
    // Color's exact push-time-computed-params shape, just via a different
    // native compute function each (Op::PushBuiltinWrap's own runtime
    // handler switches on `kind` to pick it). Roof's warnings ($fs/$fa
    // clamping, unknown method) therefore come before its children's
    // output, as in OpenSCAD 2026.02.01.
    struct BuiltinWrapSite {
        enum class Kind {
            Transform,
            Color,
            Modifier,
            Passthrough,   // hull()/minkowski()/render() -- empty params, no compute function needed
            // render() in EXPRESSION position. The only Kind whose Pop
            // does NOT append a CSGNode to the parent's accumulator: it
            // discards the subtree and pushes the measurement object() onto
            // the operand stack instead. Its `node` is a RenderExpression,
            // not a ModularCall -- warnUnexpectedBuiltinArgs already
            // self-guards on that (registry.cpp).
            Measure,
            LinearExtrude,
            RotateExtrude,
            Projection,
            Offset,
            Roof,
        };
        Kind kind;
        std::string tagName; // "translate"/"rotate"/.../"color"/"highlight"/"background"/"show_only"/"hull"/...
        const oscad::ASTNode* node = nullptr;
        // Kind::Measure only. (name, slot) for every local visible at this
        // site, so Op::PushBuiltinWrap can publish them into the children's
        // EvalContext. A render() expression's children are STATEMENT
        // opcodes and resolve names through the context, but a compiled
        // FUNCTION keeps its parameters and lets in frame slots instead --
        // without this, `function f(w) = render() { cube(w); }.volume;`
        // cannot see `w` and silently builds nothing.
        std::vector<std::pair<std::string, int>> capturedLocals;
    };

    // One Op::PushCsgWrap/PopCsgWrap site pair -- see those ops' own doc
    // comments for the full "why union/difference/intersection need
    // bespoke group_sizes bookkeeping instead of just reusing
    // BuiltinWrapSite" rationale. `op` is "union"/"difference"/
    // "intersection" (the 3 names resolveDispatch() maps to resolveCsg,
    // always a genuine ModularCall) OR "intersection_for" (NOT a
    // ModularCall -- a distinct NodeKind/ModuleInstantiation subtype with
    // its own `.assignments`/`.body`, see compileIntersectionForLoop,
    // bytecode_compiler.cpp) -- `node` is therefore the generic ASTNode*
    // BuiltinWrapSite's own Modifier kind already established this pattern
    // for, down-cast to ModularCall only when `hasArgs` is true.
    //
    // `hasArgs`/`includeOpParam` are both true for union/difference/
    // intersection, both false for intersection_for: it isn't a call at
    // all (no `.arguments`, so Op::PushCsgWrap's handler must skip
    // resolveCallArgs/the ctx push entirely -- matches native
    // resolveIntersectionFor, which uses the SAME ctx its caller passed in
    // unchanged, never a $-scoped child of its own), and its own
    // CSGParams has no "op" key at all (generateIntersectionFor is a
    // dedicated, separately-registered generate function, unlike
    // generateCsg which needs "op" in params to disambiguate union/
    // difference/intersection from ONE shared function).
    struct CsgWrapSite {
        std::string op;
        bool hasArgs = true;
        bool includeOpParam = true;
        const oscad::ASTNode* node = nullptr;
    };

    // One Op::AssertPass/AssertFail site. `statement` is null for the
    // expression form, which has no children.
    struct AssertSite {
        AssertLayout layout;
        const std::vector<std::unique_ptr<oscad::Argument>>* arguments = nullptr;
        const oscad::ASTNode* node = nullptr;
        const oscad::ModularAssert* statement = nullptr;
    };

    // Every distinct chunk this SPECIFIC CompiledChunk owns is either a
    // function body (bodyCode is one expression's own instruction stream)
    // or a module body (bodyCode is a compiled STATEMENT list -- see
    // tryCompileModuleBody, bytecode_compiler.cpp) -- never both. `params`/
    // `defaultCode` mean the same thing either way (a ModuleDeclaration's
    // parameters are shaped identically to a FunctionDeclaration's).
    // Gates driveVm's own frame-completion branch (bytecode_vm.cpp):a
    // function frame's completion produces a Value (popped off f.stack);
    // a module frame's produces nothing on the stack at all -- its whole
    // effect already landed in treeStack_ as a side effect of running its
    // own body.
    bool isModule = false;

    // The FunctionDeclaration/FunctionLiteral this chunk's own body was
    // compiled from (bytecode_compiler.cpp's compileFunctionLike sets this
    // to its own `selfDecl` parameter) -- Op::MakeClosure's runtime handler
    // (bytecode_vm.cpp) compares a ClosureSite capture's own `targetDecl`
    // against this to tell "genuinely local to the running chunk" (read
    // `slots` directly) from "bubbled up from a nested literal" (needs the
    // enclosing-frame/capturedLet fallback) apart.
    const oscad::ASTNode* selfDecl = nullptr;

    std::vector<Param> params;
    std::vector<std::vector<Instruction>> defaultCode;
    std::vector<Instruction> bodyCode;
    std::vector<Value> constants;
    std::vector<std::string> names;
    std::vector<CallSite> callSites;
    std::vector<UpvalueRef> upvalues;
    std::vector<ClosureSite> closureSites;
    // Op::MakeModuleClosure's sites. `captures` is applied in order, so a
    // later (more inner) binding of a name wins; a capture whose targetDecl
    // is the chunk's own selfDecl reads this frame's slot.
    struct ModuleClosureSite {
        const oscad::ModuleLiteral* node = nullptr;
        std::vector<UpvalueRef> captures;
    };
    std::vector<ModuleClosureSite> moduleClosureSites;
    std::vector<EchoSite> echoSites;
    // Module-body-only tables (see Op::CallModule/NativeStatement/
    // NativeCondJumpIfFalse/NativeCheckDebugExprLevel/NativeIterMaterialize's
    // own doc comments, above) -- always empty for a function chunk.
    std::vector<ModuleCallSite> moduleCallSites;
    std::vector<BuiltinWrapSite> builtinWrapSites;
    struct BuiltinModuleSite {
        ResolveFn fn = nullptr;
        const oscad::ModularCall* node = nullptr;
    };
    std::vector<BuiltinModuleSite> builtinModuleSites; // see Op::CallBuiltinModule
    std::vector<CsgWrapSite> csgWrapSites;
    std::vector<AssertSite> assertSites;
    std::vector<const oscad::Expression*> nativeExprs;
    std::vector<const oscad::ASTNode*> nativeStatements;
    int numSlots = 0;
    // The source name of each slot, for the debugger: slotNames[i] is what
    // `LoadLocal i`/`StoreLocal i` read and write. Slots are never reused
    // within a chunk, so one name per slot is exact. A compiler temporary
    // (a C-style for's counter) has an empty name, and the vector may be
    // shorter than numSlots when the last slots are temporaries.
    std::vector<std::string> slotNames;
    // The bodyCode pc range [start, end) in which each named slot is in
    // scope, so the debugger shows a slot only while its variable exists.
    // Parallel to slotNames; {-1, -1} for a slot with no range (a
    // temporary, or one declared outside bodyCode).
    struct SlotRange {
        int start = -1;
        int end = -1;
    };
    std::vector<SlotRange> slotRanges;
    // Statement-level stops, see Instruction::stopSite. Several can start
    // on one instruction (a list comprehension's `if` right after its
    // `for` binding): `next` chains them, outermost first, -1 ending it.
    struct StopSite {
        const oscad::ASTNode* node;
        int next;
    };
    std::vector<StopSite> stopSites;
    // Count of distinct ListCompFor-assignment iterLists allocated across
    // this whole chunk (see IterMaterialize/IterReset/IterNext) -- runChunk
    // sizes its own native iterLists/iterIndex scratch vectors to this.
    int numIterLists = 0;

    // FunctionLiteral chunks discovered while compiling THIS chunk (a
    // FunctionLiteral expression appearing anywhere in its body/defaults),
    // recursively containing their own nested literals in turn. The
    // top-level caller (Evaluator::lookupOrCompileChunk) flattens this
    // whole tree into Evaluator::literalChunkCache_ after a successful
    // compile, so Evaluator::evalFunctionLiteral can find a given
    // FunctionLiteral node's own precompiled chunk directly by pointer,
    // without needing to search through whatever chunk originally
    // discovered it.
    std::vector<std::pair<const oscad::FunctionLiteral*, CompiledChunk>> nestedLiterals;
};

} // namespace oscadeval
