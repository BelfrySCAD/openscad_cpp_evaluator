#pragma once

#include "openscad_cpp_parser/position.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace oscad {
class ASTNode;
class Argument;
class ParameterDeclaration;
} // namespace oscad

namespace oscadeval {

struct EvalContext; // for CallStackFrame::bodyCtx (non-owning debug-frame ptr)

// Thrown for any OpenSCAD-level runtime error (assertion failure, a raised
// error(), a debugger "stop" command in a later phase). Carries the fully
// formatted "ERROR: ...\nTRACE: ..." message -- the same text a caller
// prints to the console, matching real OpenSCAD's format exactly.
class EvalError : public std::runtime_error {
public:
    explicit EvalError(const std::string& message) : std::runtime_error(message) {}
};

// A list or object nested past kMaxValueDepth for a walk into it (see
// ValueDepthGuard, value.hpp). Plain text, no location: driveVm turns it
// into a located error().
class ValueTooDeep : public EvalError {
public:
    using EvalError::EvalError;
};

// One call-stack frame (module or function invocation). `declPosition` (the
// callee's own declaration start) is only meaningful for Module frames --
// see traceLines()'s TRACE-line-pair behavior below. Non-owning: valid only
// as long as the AST it points into is alive, same contract as every other
// raw AST pointer this evaluator holds (see evaluator.hpp).
struct CallStackFrame {
    enum class Kind { Module, Function };
    Kind kind;
    std::string name;
    const oscad::Position* callPosition = nullptr;
    const oscad::Position* declPosition = nullptr; // Module frames only

    // This call's own FunctionDeclaration/FunctionLiteral/ModuleDeclaration.
    const oscad::ASTNode* declNode = nullptr;

    // The body EvalContext of this active call, set right after the frame is
    // pushed -- lets the debugger build per-frame local variable snapshots
    // for the whole call stack (not just the innermost frame). Non-owning;
    // valid only while this call is on callStack_ (same lifetime as every
    // other pointer here).
    const EvalContext* bodyCtx = nullptr;
};

// " in file {origin}, line {line}" -- "" if pos is null. The file is named
// relative to the document root (see setDocumentRoot), as OpenSCAD's
// Location::toRelativeString does; `base` overrides that root.
std::string locSuffix(const oscad::Position* pos);
std::string locSuffix(const oscad::Position* pos, const std::string& base);

// `path` relative to directory `base` as std::filesystem::relative gives it
// (symlinks resolved), as OpenSCAD's fs_uncomplete; unchanged if `path` is
// not absolute, `base` is empty, or there is no relative path.
std::string relativeTo(const std::string& path, const std::string& base);

// The directory messages name files relative to: OpenSCAD's document root,
// the main file's directory. Per thread, set by resolveUseScopes() from the
// main file, so every entry point (CLI, bindings, tests) gets it with no
// extra call. Empty: absolute paths.
void setDocumentRoot(const std::string& mainFile);
const std::string& documentRoot();

// Builds the TRACE lines for an error/warning, walking the call stack
// innermost-first (mirrors Evaluator._trace_lines):
//   - innermostFrame, if non-empty (e.g. "assert"):
//       "TRACE: called by '<innermostFrame>'<locSuffix(nodePosition)>"
//   - then each stack frame, innermost (last pushed) first:
//       Module:   "TRACE: call of '<name>()'<locSuffix(declPosition)>"
//                 "TRACE: called by '<name>'<locSuffix(callPosition)>"
//       Function: "TRACE: called by '<name>'<locSuffix(callPosition)>"
// One deliberate departure from the reference: once callStack itself has
// more than a small number of frames, only the innermost and outermost
// few are shown, with a single "... N more frames ..." marker in
// between -- see traceLines()'s own definition (eval_error.cpp) for why.
// The reference never needed this (Python's own recursion limit makes a
// callStack this deep unreachable there); this port's explicit-stack VM
// (Stage 1/2) can legitimately recurse thousands of calls deep, and
// printing one line per frame turned a single error into a
// multi-megabyte message.
std::vector<std::string> traceLines(const oscad::Position* nodePosition,
                                     const std::vector<CallStackFrame>& callStack,
                                     const std::string& innermostFrame = "");

// "ERROR: {msg}{locSuffix(nodePosition)}" followed by traceLines(), each on
// its own line -- the exact multi-line format real OpenSCAD prints. Callers
// needing the full Evaluator::error() behavior (recording to an error log,
// invoking an error-break callback, then throwing) build that on top of
// this once the Evaluator class carries a real call stack (Phase 4+).
std::string formatError(const std::string& msg, const oscad::Position* nodePosition,
                         const std::vector<CallStackFrame>& callStack,
                         const std::string& innermostFrame = "");

// "WARNING: {msg}{locSuffix(nodePosition)}, from {entry file}, line {N}"
// followed by traceLines(). The "from" clause names the OUTERMOST frame's
// call site -- the user's own line that entered the call chain -- because
// a warning raised inside a library otherwise reports only the library's
// own line, which the reader can neither act on nor trace back.
//
// Omitted when the stack is empty (a top-level warning, the common case,
// which stays a single line) or when it would merely repeat the headline.
// Deliberately richer than real OpenSCAD, which prints neither.
std::string formatWarning(const std::string& msg, const oscad::Position* nodePosition,
                           const std::vector<CallStackFrame>& callStack);

// -- Unexpected-argument warnings -----------------------------------------
//
// Real OpenSCAD (Parameters.cc's parse_without_defaults) warns for a named
// argument the callee doesn't declare, and once per call for positional
// arguments past the last parameter. Both are silently dropped otherwise,
// which makes a typo'd argument name invisible -- the call still runs, the
// parameter just keeps its default. Wording is verbatim from 2026.11-RC1,
// which quotes the name.
//
// A named argument gets at most one of three warnings, checked in
// Parameters.cc's order: "argument X supplied more than once" (an earlier
// argument already named it), "argument X overrides positional argument"
// (an earlier positional argument already filled it), or "variable X not
// specified as parameter". The last value given wins in every case.
class Evaluator;

// ContextFrame::is_config_variable: a $-prefixed name other than $children
// is a dynamic-scope override, never a declared parameter, so it is exempt.
bool isConfigVariable(const std::string& name);

// Linear scan -- ponytail: parameter lists are single-digit in practice, so
// a per-call set/map would cost more than it saves.
bool declaresParam(const std::vector<std::unique_ptr<oscad::ParameterDeclaration>>& params, const std::string& name);

void warnUnexpectedNamedArg(Evaluator& ev, const std::string& name, const oscad::Position* pos);
void warnTooManyPositionalArgs(Evaluator& ev, const oscad::Position* pos);

enum class NamedArgWarning : unsigned char { None, Unexpected, SuppliedTwice, OverridesPositional };

// One call's arguments fed in call order, deciding each named argument's
// warning as above. Plain data (no Evaluator), so the bytecode compiler can
// plan the warnings once per call site. ponytail: linear scans, as
// declaresParam -- argument lists are single-digit.
class ArgWarningTracker {
public:
    // `declared`: the callee has a parameter of this name.
    NamedArgWarning named(const std::string& name, bool declared);
    // A positional argument bound to parameter `param`.
    void positional(const std::string& param) { positional_.push_back(param); }
    // Whether an earlier argument named `param` (a positional one skips it).
    bool isNamed(const std::string& param) const;

private:
    std::vector<std::string> named_, positional_;
};

void warnNamedArg(Evaluator& ev, NamedArgWarning w, const std::string& name, const oscad::Position* pos);

// Both warnings at once for a callee whose parameter names are a fixed list
// rather than a declaration -- i.e. a builtin (see builtinParamNames,
// dispatch.hpp). Reports against each argument's own position, which is the
// call's own line in every case that isn't a multi-line argument list.
// `positionalOrder` names the parameters positional arguments fill, in
// order, when that differs from `params` (a builtin module's, see
// builtinPositionalParams); nullptr means `params` itself.
void warnUnexpectedArgs(Evaluator& ev, const std::vector<std::string>& params,
                         const std::vector<std::unique_ptr<oscad::Argument>>& arguments,
                         const std::vector<std::string>* positionalOrder = nullptr);

} // namespace oscadeval
