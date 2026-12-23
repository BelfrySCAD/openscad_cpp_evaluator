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

enum class Ord { Lt, Gt, Le, Ge };

template <class T>
bool ordered(Ord op, const T& x, const T& y) {
    switch (op) {
    case Ord::Lt: return x < y;
    case Ord::Gt: return y < x;
    case Ord::Le: return x < y || x == y; // false for NaN, as x <= y
    case Ord::Ge: return y < x || x == y;
    }
    return false;
}

std::optional<bool> oscOrder(Ord op, const Value& a, const Value& b, std::string& err, int depth = 0);

// The reference's VectorType::operator< (Value.cc): lexicographic, each
// element pair compared with `<` -- equal elements are NOT skipped first, so
// [undef] < [undef] warns -- and an unordered pair makes the whole result
// undef, its message gaining "in vector comparison at index i" per level.
std::optional<bool> vectorLess(const Value& a, const Value& b, std::string& err, int depth) {
    static const ListItems kEmpty;
    const ListPtr& la = std::get<ListPtr>(a);
    const ListPtr& lb = std::get<ListPtr>(b);
    const auto& ia = la ? la->items : kEmpty;
    const auto& ib = lb ? lb->items : kEmpty;
    checkValueDepth(++depth);
    const size_t n = std::min(ia.size(), ib.size());
    for (size_t i = 0; i < n; ++i) {
        const double* da = std::get_if<double>(&ia[i]);
        const double* db = std::get_if<double>(&ib[i]);
        if (da && db) {  // the common case, kept cheap
            if (*da < *db) return true;
            if (*db < *da) return false;
            continue;
        }
        const auto lt = oscOrder(Ord::Lt, ia[i], ib[i], err, depth);
        if (!lt) {
            err += "\n\tin vector comparison at index " + std::to_string(i);
            return std::nullopt;
        }
        if (*lt) return true;
        std::string ignored;
        if (oscOrder(Ord::Lt, ib[i], ia[i], ignored, depth).value_or(false)) return false;
    }
    return ia.size() < ib.size();
}

// `<`/`>`/`<=`/`>=` as the reference's less_visitor & co. (Value.cc):
// same-type numbers/strings/bools compare directly; vectors through
// vectorLess (`a > b` is `b < a`, `a <= b` is `!(b < a)`, `a >= b` is
// `!(a < b)`). Anything else is undef with `err` set: different types are
// "undefined operation (A op B)", same-type undef/object/function the
// reference's own reversed "operation undefined (A op A)". Verified against
// OpenSCAD 2026.11-RC1. Ranges, which the reference orders, still warn.
std::optional<bool> oscOrder(Ord op, const Value& a, const Value& b, std::string& err, int depth) {
    if (const double* da = std::get_if<double>(&a)) {
        if (const double* db = std::get_if<double>(&b)) return ordered(op, *da, *db);
    }
    static constexpr const char* kSym[] = {" < ", " > ", " <= ", " >= "};
    const char* sym = kSym[static_cast<int>(op)];
    if (a.index() != b.index()) {
        err = "undefined operation (" + oscTypeName(a) + sym + oscTypeName(b) + ")";
        return std::nullopt;
    }
    if (const bool* ba = std::get_if<bool>(&a)) return ordered(op, *ba, std::get<bool>(b));
    if (const SharedString* sa = std::get_if<SharedString>(&a)) return ordered(op, *sa, std::get<SharedString>(b));
    if (std::holds_alternative<ListPtr>(a)) {
        const bool swap = op == Ord::Gt || op == Ord::Le;
        const auto lt = swap ? vectorLess(b, a, err, depth) : vectorLess(a, b, err, depth);
        if (!lt) return std::nullopt;
        return (op == Ord::Lt || op == Ord::Gt) ? *lt : !*lt;
    }
    err = "operation undefined (" + oscTypeName(a) + sym + oscTypeName(b) + ")";
    return std::nullopt;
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
            out += ", from " + relativeTo(generateWarnEntry->origin, documentRoot()) + ", line " + std::to_string(generateWarnEntry->line);
        }
        emitWarning(out);
        return;
    }
    emitWarning(formatWarning(message, position, callStack_));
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
        if (const Value* d = libraryDollarDefault(name, ctx)) return *d;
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
        if (warnIfUndef && name == "self")
            warn("Ignoring unknown variable \"self\": a function or module literal has self only when read from an object",
                 position);
        else if (warnIfUndef)
            warn("Ignoring unknown variable \"" + name + "\"", position);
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
        for (const UsedFileGlobals& g : libraryGlobals_) {
            if (!globals && g.root == &fileRoot) globals = &g;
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

const Value* Evaluator::libraryDollarDefault(const std::string& name, const EvalContext& ctx) {
    if (libraryRoots_.empty()) return nullptr;
    const oscad::Scope* root = ctx.scope;
    while (root && root->parent()) root = root->parent();
    if (!root || !libraryRoots_.count(root)) return nullptr;
    fileGlobal(*root, name);  // evaluates the file's globals, once
    const auto it = usedFileCtx_.find(root);
    return it == usedFileCtx_.end() ? nullptr : it->second.dyn->find(name);
}

Value Evaluator::importLibrary(const std::string& path, bool privates, const oscad::ASTNode& node) {
    const std::string key = normalUsePath(path);
    const UsedFileGlobals* lib = nullptr;
    for (const UsedFileGlobals& g : usedFileGlobals_)
        if (g.path == key) { lib = &g; break; }
    for (const UsedFileGlobals& g : libraryGlobals_)
        if (!lib && g.path == key) lib = &g;
    if (!lib) {
        // The run's own table, which this run alone writes: the library's
        // nodes get their scopes the way `use`d files got theirs before the
        // run, or its bodies would run in the caller's scope.
        auto* table = const_cast<oscad::ScopeTable*>(scopeTable_);
        if (!table || !rootCtx_) error("import: a library can only be imported while a script runs", node);
        ImportedLibrary loaded{oscad::getProgramFromFile(path), {}, {}};
        std::vector<const oscad::ASTNode*> nodes = loaded.program.nodes;
        // The shared parse hands back the very nodes the main program holds
        // when it includes the same file (or is this file): scoping them
        // again would move main's own code into the library. Such a library
        // gets a parse of its own instead.
        if (std::any_of(nodes.begin(), nodes.end(), [&](const oscad::ASTNode* n) { return table->get(*n); })) {
            loaded.program = {};
            loaded.owned = oscad::getASTFromFile(path, /*includeComments=*/false, /*processIncludes=*/true);
            nodes.clear();
            for (const auto& n : loaded.owned) nodes.push_back(n.get());
        }
        std::vector<const UsedFileGlobals*> preloaded;
        for (const UsedFileGlobals& g : usedFileGlobals_) preloaded.push_back(&g);
        for (const UsedFileGlobals& g : libraryGlobals_) preloaded.push_back(&g);
        loaded.scopes = resolveLibraryScopes(nodes, path, *table, preloaded,
                                             [this](const std::string& line) { if (echoFn_) echoFn_(line); });
        ImportedLibrary& kept = importedLibraries_.emplace_back(std::move(loaded));
        for (const UsedFileGlobals& g : kept.scopes.usedFileGlobals) libraryGlobals_.push_back(g);
        lib = &libraryGlobals_.back();
    }
    libraryRoots_.insert(lib->root);

    // Source order; a name defined twice keeps its first place and its last
    // definition, as top-level assignments do.
    struct Section {
        std::vector<std::pair<std::string, Value>> items;
        std::unordered_map<std::string, size_t> at;
        void put(const std::string& k, Value v) {
            if (auto [it, fresh] = at.emplace(k, items.size()); !fresh) items[it->second].second = std::move(v);
            else items.emplace_back(k, std::move(v));
        }
        Value done() { return Value{std::make_shared<const ValueObject>(ValueObject{std::move(items)})}; }
    } val, fn, mod;
    const auto exported = [&](const std::string& n) {
        return !n.empty() && n[0] != '$' && (privates || n[0] != '_');
    };
    for (const oscad::ASTNode* n : lib->own) {
        switch (n->kind()) {
            case oscad::NodeKind::Assignment: {
                const std::string& name = static_cast<const oscad::Assignment&>(*n).name->name;
                if (!exported(name)) break;
                const std::optional<const Value*> v = fileGlobal(*lib->root, name);
                val.put(name, v && *v ? **v : Value{});
                break;
            }
            case oscad::NodeKind::FunctionDeclaration: {
                const std::string& name = static_cast<const oscad::FunctionDeclaration&>(*n).name->name;
                if (!exported(name)) break;
                if (ClosurePtr ref = functionReference(name, lib->root)) fn.put(name, Value{std::move(ref)});
                break;
            }
            case oscad::NodeKind::ModuleDeclaration: {
                const std::string& name = static_cast<const oscad::ModuleDeclaration&>(*n).name->name;
                if (!exported(name)) break;
                if (ClosurePtr ref = moduleReference(name, lib->root)) mod.put(name, Value{std::move(ref)});
                break;
            }
            default:
                break;
        }
    }
    std::vector<std::pair<std::string, Value>> items;
    items.emplace_back("_type", Value{SharedString("lib")});
    items.emplace_back("val", val.done());
    items.emplace_back("fn", fn.done());
    items.emplace_back("mod", mod.done());
    return Value{std::make_shared<const ValueObject>(ValueObject{std::move(items)})};
}

// -- List comprehensions ----------------------------------------------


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


void Evaluator::warnDuplicateLet(const std::string& name, const Value& v, const oscad::Position* position) {
    warn("Ignoring duplicate variable assignment \"" + name + "\" = " + fmtValue(v), position);
}


void Evaluator::emitProfileTime(const Value& label, const oscad::Position& pos, double ms) {
    if (echoFn_) echoFn_("PROFILE: " + profileLabel(label, pos) + ": " + fmtMs(ms));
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

// -- Shared binary/unary/index/member primitives --------------------------
// Called by the bytecode VM's generic BINARY_OP/UNARY_OP/INDEX/MEMBER
// opcodes (bytecode_vm.cpp).

Value Evaluator::applyBinaryOp(oscad::NodeKind kind, const Value& a, const Value& b, const oscad::Position& pos) {
    using oscad::NodeKind;
    const auto warnIfUndef = [&](Value result, const Value& lhs, const char* op, const Value& rhs,
                                  const oscad::Position& p) -> Value {
        if (std::holds_alternative<std::monostate>(result)) {
            warn("undefined operation (" + oscTypeName(lhs) + " " + op + " " + oscTypeName(rhs) + ")", &p);
        }
        return result;
    };
    const auto order = [&](Ord op) -> Value {
        if (const double* da = std::get_if<double>(&a)) {
            if (const double* db = std::get_if<double>(&b)) return Value{ordered(op, *da, *db)};
        }
        std::string err;
        if (const auto r = oscOrder(op, a, b, err)) return Value{*r};
        warn(err, &pos);
        return Value{};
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
        case NodeKind::GreaterThanOp: return order(Ord::Gt);
        case NodeKind::GreaterThanOrEqualOp: return order(Ord::Ge);
        case NodeKind::LessThanOp: return order(Ord::Lt);
        case NodeKind::LessThanOrEqualOp: return order(Ord::Le);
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

Value Evaluator::applyMemberAccess(const Value& obj, const std::string& member, MemberUse use, bool* libraryMiss) {
    if (const ListPtr* l = std::get_if<ListPtr>(&obj); l && *l) {
        std::optional<int> idx = swizzleIndex(member);
        if (idx && static_cast<size_t>(*idx) < (*l)->items.size()) return (*l)->items[static_cast<size_t>(*idx)];
        return Value{};
    }
    const ObjectPtr* o = std::get_if<ObjectPtr>(&obj);
    if (!o || !*o) return Value{};
    // Structural, not keyed on _type: any object with a val/fn/mod object
    // gets the fallbacks, so a hand-built one with methods does too.
    const auto inSection = [&](const char* section) -> const Value* {
        const Value* s = (*o)->find(section);
        const ObjectPtr* so = s ? std::get_if<ObjectPtr>(s) : nullptr;
        return so && *so ? (*so)->find(member) : nullptr;
    };
    const auto isKind = [&](const Value* v) {
        const ClosurePtr* c = v ? std::get_if<ClosurePtr>(v) : nullptr;
        return c && *c && (*c)->isModule() == (use == MemberUse::Module);
    };
    const Value* own = (*o)->find(member);
    // The receiver is the object read from, as written, even when the value
    // came out of one of its sections.
    if (use == MemberUse::Value) {
        if (own) return bindSelf(*own, *o);
        if (const Value* v = inSection("val")) return bindSelf(*v, *o);
        if (libraryMiss) {
            for (const char* section : {"val", "fn", "mod"}) {
                const Value* s = (*o)->find(section);
                if (s && std::holds_alternative<ObjectPtr>(*s)) *libraryMiss = true;
            }
        }
        return Value{};
    }
    if (isKind(own)) return bindSelf(*own, *o);
    if (const Value* v = inSection(use == MemberUse::Module ? "mod" : "fn")) return bindSelf(*v, *o);
    if (const Value* v = inSection("val"); isKind(v)) return bindSelf(*v, *o);
    // Nothing of the right kind: the own value, if any, so calling a module
    // as a function still says so.
    return own ? bindSelf(*own, *o) : Value{};
}

Value Evaluator::bindSelf(const Value& v, const ObjectPtr& receiver) {
    const ClosurePtr* cp = std::get_if<ClosurePtr>(&v);
    if (!cp || !*cp || (*cp)->self) return v;  // a bound method stays bound
    const Closure& c = **cp;
    const oscad::ASTNode* literal = c.node ? static_cast<const oscad::ASTNode*>(c.node)
                                           : static_cast<const oscad::ASTNode*>(c.moduleLiteral);
    if (!literal) return v;  // a named declaration never binds self
    auto [it, fresh] = usesSelf_.emplace(literal, false);
    if (fresh) it->second = mentionsName(*literal, "self");
    if (!it->second) return v;
    // Made inside a method, it already has that method's self, lexically.
    if (c.capturedLet && capturedLetTrail(c)->insideBoundMethod()) return v;
    // Bound as one more captured variable, a level above the literal's own
    // captures: the body reads a free `self` from there, a parameter or
    // local named self shadows it, and a literal nested in the body
    // captures it lexically, as it captures anything else.
    Closure bound = c;
    auto trail = c.capturedLet ? capturedLetTrail(c)->openChild(/*isolate=*/false) : TrailView<Value>::makeRoot();
    trail->bindsSelf = true;
    trail->set("self", Value{receiver});
    bound.capturedLet = trail;
    bound.self = receiver;
    return Value{std::make_shared<const Closure>(std::move(bound))};
}

} // namespace oscadeval
