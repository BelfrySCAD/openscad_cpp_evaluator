#pragma once

#include "openscad_cpp_evaluator/eval_context.hpp"
#include "openscad_cpp_evaluator/value.hpp"

#include "openscad_cpp_parser/ast/expression.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace oscad {
class ModularCall;
}

namespace oscadeval {

class Evaluator;

// A ModularCall/PrimaryCall's evaluated arguments, split into positional
// (indexed by source position, 0-based) and named. Mirrors the Python
// reference's single _resolve_args() dict, which relies on Python dicts
// allowing mixed int/str keys in the one table; C++ needs two containers.
//
// Flat vectors, not unordered_maps: real call arity is almost always a
// handful of arguments (cube(10), translate([x,y,z]), ...), and this is
// rebuilt fresh on every single call/loop-iteration -- an unordered_map
// pays a bucket-array allocation plus one node allocation per entry for
// what a linear scan over a small vector finds just as fast, with a
// single (or zero) allocation total.
struct CallArgs {
    std::vector<std::pair<int, Value>> positional;
    std::vector<std::pair<std::string, Value>> named;

    // Insert-or-overwrite-by-key, matching the assignment semantics
    // (`positional[pos] = v`) the previous unordered_map-based callers
    // relied on (valueToCallArgs / bytecode_vm.cpp can, in principle,
    // write the same key twice).
    void setPositional(int pos, Value v);
    void setNamed(const std::string& name, Value v);

    const Value* findPositional(int pos) const;
    const Value* findNamed(const std::string& name) const;
};

// Evaluates every argument expression against `ctx`. Mirrors
// Evaluator._resolve_args.
CallArgs resolveArgs(Evaluator& ev, const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx);

struct ResolvedCallArgs {
    CallArgs args;
    EvalContext ctx; // == the input ctx, unless a $-prefixed named arg overrode it (see below)
};

// resolveArgs() plus $-prefixed named-argument dynamic-context overrides
// (e.g. `sphere(r=2, $fn=64)`, `circle(r=2, $fn=64)`): any named argument
// starting with '$' is merged into a *new* EvalContext's `dyn` (via
// EvalContext::childCtx's newDyn parameter) rather than left sitting inert
// in the returned CallArgs, so a builtin that reads $fn/$fa/$fs from ctx
// (fnSegmentsFromCtx) sees the override. Mirrors
// Evaluator._resolve_call_args exactly. Every builtin resolve function
// should call this instead of resolveArgs() directly (matching the
// reference -- every migrated _resolve_X does) and use the returned .ctx,
// not the original `ctx`, for anything evaluated afterward (children,
// $fn lookups, ...).
ResolvedCallArgs resolveCallArgs(Evaluator& ev, const std::vector<std::unique_ptr<oscad::Argument>>& arguments,
                                  EvalContext& ctx);

// The same, for a builtin module's call: a positional argument also skips
// the parameters already given by name, as OpenSCAD's Parameters::parse
// does, so `cylinder(h=10, 5)` gives r1=5 rather than losing the 5 to h
// (BelfrySCAD #1128), and an argument the builtin does not expect warns. Use
// this one wherever the call is at hand.
ResolvedCallArgs resolveCallArgs(Evaluator& ev, const oscad::ModularCall& call, EvalContext& ctx);

// Each builtin module's positional parameters, in order: the ones
// OpenSCAD's Parameters::parse takes positionally (its first list), and
// for this port's own builtins the order their getArg calls read. nullptr
// for a builtin that takes none, or that reads its positionals as a list.
const std::vector<std::string>* builtinPositionalParams(const std::string& name);

// Named lookup takes precedence over a positional value at the same slot --
// mirrors Evaluator._get_arg exactly, including that apparent quirk (a call
// site could in principle supply both `cube(10, size=20)`; the named one
// wins). `pos = std::nullopt` for an argument with no positional slot at
// all (e.g. sphere's `d`, only ever named -- a later phase's need, plumbed
// through now since the signature shape matters more than early callers).
//
// An argument given as undef counts as not given, as in every upstream
// builtin (`if (v.isDefined()) ...`): rotate_extrude(angle=undef) is 360
// degrees, not 0. It matters for wrappers that forward their own optional
// parameters -- BOSL2's rotate_extrude override passes `angle=angle`, which
// flattened every plain rotate_extrude() into its profile (#680).
Value getArg(const CallArgs& args, std::optional<int> pos, const std::string& name, Value defaultValue = Value{});

// getArg for a parameter with an alternative name (linear_extrude's
// height/h, rotate_extrude's angle/a): `name` wins when both are given,
// with upstream's warning.
Value getArgOrAlias(Evaluator& ev, const oscad::Position* where, const CallArgs& args, std::optional<int> pos,
                    const std::string& name, const std::string& alias, Value defaultValue);

// Encodes a CallArgs as a single Value (positional -> a list indexed 0..N,
// named -> an object) so a resolve function can carry a call's raw
// arguments across into CSGParams (which only holds Value) for a generate
// function to re-derive its own getArg() lookups from -- needed by any
// builtin whose 2D/3D dispatch (or other per-child-type behavior) can't be
// decided until generate time, when the actual body/section type is known
// (see builtins/transforms.cpp). Round-trips exactly for any CallArgs
// produced by resolveArgs(); a gap in positional indices (not possible
// from resolveArgs() itself, but not assumed away here either) fills with
// undef.
Value callArgsToValue(const CallArgs& args);
CallArgs valueToCallArgs(const Value& v);

// Both Argument subtypes (PositionalArgument/NamedArgument) carry an
// `.expr` member at the same conceptual slot; this reaches it without the
// caller needing to know/switch on which kind it is. Used by assert()'s
// expression form, which (unlike its statement form) indexes raw
// arguments positionally rather than through getArg()/CallArgs -- mirrors
// the reference's own `raw[0].expr` access exactly.
const oscad::Expression* argExpr(const oscad::Argument& arg);

// All positional arguments in call order (0..max index), padding any gap
// with undef -- variadic builtins (max/min/concat/str) need every
// positional argument, not a fixed named slot.
std::vector<Value> allPositional(const CallArgs& args);

// allPositional()'s size and element access, without building the vector.
// The argument CHECKERS (function_builtins.cpp) only ever ask how many
// positional slots there are and look at a couple of them, so they used to
// pay a heap allocation plus a Value copy per slot on every builtin call
// that has a check entry -- 1.97M of the 16.6M allocations in one
// Anklet.scad render. positionalAt() answers undef for a gap, exactly as
// allPositional() pads one.
size_t positionalCount(const CallArgs& args);
const Value& positionalAt(const CallArgs& args, size_t pos);

} // namespace oscadeval
