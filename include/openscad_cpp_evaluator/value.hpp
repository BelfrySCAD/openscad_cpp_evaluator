#pragma once

#include "openscad_cpp_evaluator/osc_range.hpp"
#include "openscad_cpp_parser/shared_string.hpp"

#include <atomic>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace oscad {
class FunctionLiteral;
class FunctionDeclaration;
class ModuleDeclaration;
class ModuleLiteral;
class Scope;
} // namespace oscad

namespace oscadeval {

struct ValueList;
struct ValueObject;
struct Closure;

using ListPtr = std::shared_ptr<const ValueList>;
using ObjectPtr = std::shared_ptr<const ValueObject>;
using ClosurePtr = std::shared_ptr<const Closure>;
// A string value: copying one shares its characters (see SharedString), so
// passing a string through variables, arguments, lists and objects never
// copies it.
using SharedString = oscad::SharedString;

// The OpenSCAD dynamic value type. `bool` is a distinct alternative from
// `double` throughout the evaluator -- never implicitly coerced, unlike
// Python's own bool-is-int -- see every free function below.
//
// A function-literal *value* (`g = function(x) x*2;`) is a Closure: the AST
// node pointer plus a captured snapshot of its defining scope's own `let_`
// trail (see Closure's own doc comment below) -- unlike the Python
// reference's _expr_function_literal (a bare `return node`, no capture at
// all), needed for a closure that outlives the call that created it (see
// Closure's doc comment for the motivating BOSL2 example and why the
// simpler bare-pointer approach silently breaks that pattern).
using Value = std::variant<std::monostate, // undef
                            bool,
                            double, // OpenSCAD has one numeric type
                            SharedString,
                            ListPtr,
                            OscRange,
                            ObjectPtr,
                            ClosurePtr>;

// A function-literal value: the AST node (params/body, non-owning -- valid
// as long as the parsed AST it points into is alive, same ownership
// contract as every other raw AST pointer this evaluator holds) plus
// `capturedLet`, a type-erased `shared_ptr<TrailView<Value>>` (see
// scope_trail.hpp) snapshotting the `let_` trail live at the moment this
// literal was evaluated into a value. Type-erased here (not
// `shared_ptr<TrailView<Value>>` directly) purely to avoid a value.hpp <->
// scope_trail.hpp circular include (scope_trail.hpp already includes
// value.hpp for Value itself); callers that need the typed pointer back
// (eval_context.cpp, user_calls.cpp, bytecode_vm.cpp -- anywhere
// scope_trail.hpp is already visible) use capturedLetTrail() below.
//
// WHY this exists: a plain `TrailView` level is popped (and its bindings
// destroyed) the instant the EvalContext holding it goes out of scope --
// fine for ordinary nested evaluation, wrong for a closure that ESCAPES
// its creating call, e.g. BOSL2's `hashmap()`:
//   function make_closure(captured) = function(k) captured + k;
//   c = make_closure(10);
//   echo(c(5));  // must be 15 -- `captured` has to survive make_closure()
//                // having already returned by the time c(5) runs.
// Holding this shared_ptr copy keeps that trail level's refcount above
// zero for as long as ANY closure value referencing it is still reachable,
// so `captured` stays resolvable via the ordinary ancestry-walk lookup
// long after the call that bound it has returned -- no snapshot/copy of
// the bindings themselves needed, just extending what already exists.
// `Closure::operator==` compares `node` only (matching the old bare-
// pointer equality exactly) -- two closures over the same AST node are
// still "the same function", regardless of what each captured.
struct Closure {
    const oscad::FunctionLiteral* node = nullptr;
    std::shared_ptr<void> capturedLet;
    // The literal's own lexical scope, captured when the closure is made.
    // A node no longer carries its scope (one parsed tree is shared
    // between evaluations -- see oscad::ScopeTable), and a closure can be
    // called from generate time, where there is no EvalContext left to
    // look it up through. Not part of identity: operator== still compares
    // `node`, since the same literal always resolves to the same scope
    // within one run.
    const oscad::Scope* scope = nullptr;
    // function_ref("name"): a declared function as a value. `node` is null
    // and exactly one of these is set -- a user function's declaration, or
    // a builtin's name. Called through Evaluator::callFunctionRef.
    const oscad::FunctionDeclaration* decl = nullptr;
    std::string builtin{};
    // A module as a value (`module NAME`, module_ref("name"), or a literal
    // `module(...) { ... }`): `moduleDecl` (a user module's declaration, or
    // the literal's nameless one) or `builtinModule` is set, and none of the
    // function fields above. A literal also sets `moduleLiteral`, for
    // printing, and captures capturedLet/scope as a function literal does.
    // Called by a module call naming a variable that holds one: see
    // Op::CallModuleValue (bytecode_vm.cpp).
    const oscad::ModuleDeclaration* moduleDecl = nullptr;
    const oscad::ModuleLiteral* moduleLiteral = nullptr;
    std::string builtinModule{};

    // A method (#1190): a literal whose body uses `self`, read off this
    // object, which its capturedLet now binds as `self`. Null for anything
    // unbound. Part of identity: two bound methods are equal when they share
    // the literal and the object they were read from.
    std::shared_ptr<const ValueObject> self;

    bool isModule() const { return moduleDecl || !builtinModule.empty(); }

    friend bool operator==(const Closure& a, const Closure& b) {
        return a.node == b.node && a.decl == b.decl && a.builtin == b.builtin && a.moduleDecl == b.moduleDecl &&
               a.builtinModule == b.builtinModule && a.self == b.self;
    }
};

template <typename T>
class TrailView;

// Typed access to Closure::capturedLet -- see its own doc comment for why
// the field itself is type-erased. Only ever called where scope_trail.hpp
// is already included.
inline std::shared_ptr<TrailView<Value>> capturedLetTrail(const Closure& c) {
    return std::static_pointer_cast<TrailView<Value>>(c.capturedLet);
}

// A list's elements: a read-only view of a run of a buffer that other lists
// may share. Lists that are prefixes or suffixes of one another share one
// buffer, which is what makes repeated appending and prepending cheap: `acc`
// and `concat(acc, [x])` are the same buffer, the second one element longer
// (listAppend); `acc` and `concat([x], acc)` likewise, the second starting
// one slot earlier (listPrepend). Defined after Value so both can hold Value
// by value -- the standard recursive-variant pattern.
//
// The buffer only ever grows within the capacity it was given, so element
// addresses never move while any view of it is alive, and an element, once
// written, is never changed. `lo` and `used` bound the slots any view
// reaches; only a list starting exactly at `lo` may extend it downwards, and
// only one ending exactly at `used` may extend it upwards, each claiming its
// new slots with one compare-and-swap, so two lists sharing elements can
// never write the same slot (the loser copies). Slots below `lo` are spare
// room for prepending: undef, and seen by no view.
struct ListBuffer {
    std::vector<Value> v;      // never reallocated once a list views it
    std::atomic<size_t> lo{0};       // first slot any view reaches
    std::atomic<size_t> used{0};     // one past the last slot any view reaches
    // Set when this buffer came from appending (prepending): a list that was
    // extended at one end once is likely to be again at the same end, so ITS
    // copies get half again their size of room at that end, while a one-off
    // concat's result is allocated at exactly its size.
    bool fromAppend = false;
    bool fromPrepend = false;
    // Frees the elements without recursing once per level of nesting: see
    // value.cpp's FreeLevel.
    ~ListBuffer();
};

// A list's elements: the first `size()` of a buffer. A list made by
// makeList keeps its buffer in its own allocation (keep_ empty); one made by
// appending in place views the buffer of the list it extends, and keep_
// holds that list's allocation alive. The element pointer is cached, so a
// read is one hop, as with a plain vector. Neither copyable nor movable:
// an own-buffer view must never outlive the allocation it sits in.
class ListItems {
public:
    ListItems() = default;
    ListItems(const ListItems&) = delete;
    ListItems& operator=(const ListItems&) = delete;

    size_t size() const { return n_; }
    bool empty() const { return n_ == 0; }
    const Value* data() const { return data_; }
    const Value* begin() const { return data_; }
    const Value* end() const { return data_ + n_; }
    const Value& operator[](size_t i) const { return data_[i]; }
    const Value& at(size_t i) const;
    const Value& front() const { return data_[0]; }
    const Value& back() const { return data_[n_ - 1]; }
    // A copy as a plain vector, for the few callers that build on one.
    // Explicit, so a copy is never made by accident binding a reference.
    explicit operator std::vector<Value>() const { return std::vector<Value>(begin(), end()); }
    std::vector<Value> toVector() const { return std::vector<Value>(begin(), end()); }

private:
    std::shared_ptr<const void> keep_;
    ListBuffer* buf_ = nullptr;
    const Value* data_ = nullptr;
    size_t n_ = 0;
    friend ListPtr makeList(std::vector<Value> items);
    friend ListPtr listAppend(const ListPtr& base, std::vector<Value>&& extra);
    friend ListPtr listPrepend(std::vector<Value>&& extra, const ListPtr& base);
    friend ListPtr makeListWithRoom(std::vector<Value> slots, size_t front);
    friend ListPtr listViewOf(const ListPtr& base, ListBuffer* buf, const Value* data, size_t n);
};

struct ValueList {
    ListItems items;
};

// A new list holding `items` (adopted, not copied): one allocation for the
// list and its buffer together, plus the elements' own -- as many as a list
// that was a plain vector cost.
ListPtr makeList(std::vector<Value> items);
inline ListPtr makeList() { return makeList(std::vector<Value>{}); }


// `base` followed by `extra`, sharing base's buffer whenever base is the
// longest list using it and the buffer has room: amortized O(|extra|)
// rather than O(|base| + |extra|), which is what turns the idiomatic
// tail-recursive accumulator, f(i, concat(acc, [x])), from quadratic into
// linear. Safe whatever else still holds `base`: base keeps seeing only
// its own elements.
ListPtr listAppend(const ListPtr& base, std::vector<Value>&& extra);

// `extra` followed by `base`: listAppend's mirror image, sharing base's
// buffer whenever base is the earliest-starting list using it and the
// buffer has room in front -- so f(i, concat([x], acc)) and
// f(i, [x, each acc]) are linear too.
ListPtr listPrepend(std::vector<Value>&& extra, const ListPtr& base);

// Builds a list literal or comprehension result from its contributions. When
// the first contribution is `each <a list>`, the result starts AS that list
// and everything after it is appended with listAppend -- so the other
// accumulator idiom, f(i, [each acc, x]), extends acc in place just as
// concat(acc, [x]) does, instead of copying it. Failing that, when the LAST
// contribution is `each <a list>`, everything before it is prepended to that
// list with listPrepend, so f(i, [x, each acc]) extends acc in place too.
struct ListBuilder {
    ListPtr seed;              // the list an `each` started from, if any
    std::vector<Value> rest;   // everything contributed after it
    ListPtr tail;              // an `each` list contributed last, so far
    void push(Value v) {
        flushTail();
        rest.push_back(std::move(v));
    }
    void appendEach(const Value& v);   // as appendEachInto
    ListPtr finish();

private:
    void flushTail();          // tail stops being last: copy it into rest
};

// Insertion-ordered key/value pairs, not a map: object()'s iteration order
// is observable (doc: openscad_evaluator/docs/evaluator.md, the object()
// entry); `==` ignores it (oscEqual).
//
// find() scans the pairs, except in an object of kIndexMin keys or more,
// which builds a hash index at its first lookup: a flat open-addressed table
// of positions into `items`, sized once from the key count, since an object
// never changes once built. An object that is never looked up -- most of
// object()'s intermediates -- never pays for one.
struct ValueObject {
    std::vector<std::pair<std::string, Value>> items;

    static constexpr size_t kIndexMin = 8;

    ValueObject() = default;
    explicit ValueObject(std::vector<std::pair<std::string, Value>> pairs) : items(std::move(pairs)) {}
    ValueObject(const ValueObject& other) : items(other.items) {}   // the index is not copied
    ValueObject& operator=(const ValueObject&) = delete;
    ~ValueObject();   // frees its values as ~ListBuffer does

    const Value* find(std::string_view key) const;

private:
    const uint32_t* buildIndex() const;
    // [0] the slot mask, then one slot per bucket: a position in `items`
    // plus one, 0 when empty. Published once, by compare-and-swap.
    mutable std::atomic<const uint32_t*> index_{nullptr};
};

// How deeply nested a list or object the operations that walk into one --
// comparison, arithmetic, chr(), cache keys, conversion to Python -- will
// follow. A script can build one far deeper (a recursive function adds a
// level per call), and those walks recurse natively, once per level, so past
// this they stop with an error rather than overflow the stack: 1,000 levels
// stays well inside even a 1 MB thread. Printing and freeing walk with their
// own work lists and take any depth.
inline constexpr int kMaxValueDepth = 1000;

// One level of such a walk, held while walking a list's or object's
// elements. Throws ValueTooDeep (an EvalError, declared in eval_error.hpp)
// when it would be the kMaxValueDepth+1'th; the VM reports it at the call
// it happened in.
[[noreturn]] void throwValueTooDeep();

// The same check with the level passed down as an argument, for the hot
// walks -- equality, arithmetic, ordering, cache keys -- where a
// thread-local counter cost Dalek 6.7% more instructions.
inline void checkValueDepth(int depth) {
    if (depth > kMaxValueDepth) throwValueTooDeep();
}

class ValueDepthGuard {
public:
    ValueDepthGuard();
    ~ValueDepthGuard() { --depth_; }
    ValueDepthGuard(const ValueDepthGuard&) = delete;
    ValueDepthGuard& operator=(const ValueDepthGuard&) = delete;

private:
    static thread_local int depth_;
};

// "undefined" | "bool" | "number" | "string" | "vector" | "object" -- used
// in "undefined operation (...)" comparison warnings. OscRange and
// FunctionLiteral values both fall through to "undefined", matching the
// Python reference's _osc_type_name exactly.
std::string oscTypeName(const Value& v);

// `==`/`!=`: bool is a distinct type from number (`1 == true` is false).
// Lists/objects recurse element-wise; object equality is order-sensitive
// (same keys in the same order, not just the same set).
bool oscEqual(const Value& a, const Value& b);

// Lenient numeric coercion for contexts where the reference implementation
// calls Python's float() unconditionally (range bounds, primitive
// arguments like cube's `size`) and would raise on a genuinely non-numeric
// input -- this port degrades to 0.0 instead of crashing. `bool` coerces to
// 0.0/1.0 (matches Python's float(True) == 1.0); everything else (string,
// list, object, range, undef, function) is 0.0.
double toDoubleLenient(const Value& v);

// OpenSCAD's/Python's truthiness rule for `&&`/`||`/`!`/`if`/ternary
// conditions: undef/false/0.0(-0.0)/""/empty-list/empty-object are falsy;
// everything else -- including NaN and Inf, unlike a naive `v != 0` gut
// check would suggest for those two -- is truthy. OscRange and
// FunctionLiteral values have no falsy state (mirrors Python: neither
// OscRange nor FunctionLiteral define __bool__/__len__, so the default
// "every object is truthy" applies).
bool truthy(const Value& v);

// `<`/`>`/`<=`/`>=` gate: true only for same-type number/number, string/
// string, vector/vector, range/range, or bool/bool pairs -- anything else is an
// "undefined operation" warning at the caller. This function only answers
// "is comparing these two meaningful at all"; it does not itself order
// values (ordering is expr_eval's job, a later phase).
bool oscComparable(const Value& a, const Value& b);

// Vector/scalar arithmetic, recursing into nested lists. `scalar`/`divisor`
// are always plain numbers at every real call site (the caller -- e.g.
// `_expr_mul` -- has already confirmed the non-list operand is numeric
// before dispatching here), so these take `double` rather than `Value`.
// Division by zero follows IEEE 754 (nan for 0/0, signed inf otherwise),
// matching OpenSCAD's own `/` operator.
Value scale(double scalarValue, const Value& value);
Value divScale(const Value& value, double divisor);

// `number / vector`, the mirror of divScale's `vector / number` -- the
// reference divides the scalar by each element in turn (Value.cc's
// `operator/` NUMBER/VECTOR branch, `*this / vecval`), recursing into
// nested lists the same way. `5 / [1, 2]` is `[5, 2.5]`, not undef.
Value divInto(double numerator, const Value& value);

// Elementwise `+`/`-` between two lists (zip semantics: truncates to the
// shorter length when lengths differ), or the scalar/mismatched-type
// fallback (numeric + numeric, everything else -> undef). `vecAdd` rejects
// string operands explicitly (OpenSCAD has no string `+`, unlike Python's
// str concatenation); `vecSub` doesn't need the same guard since there's no
// other type subtraction would otherwise silently succeed on.
Value vecAdd(const Value& a, const Value& b);
Value vecSub(const Value& a, const Value& b);

// OpenSCAD's `*` between two lists: vector.vector -> scalar dot product,
// matrix.vector / vector.matrix -> vector, matrix.matrix -> matrix (mirrors
// numpy.dot's shape rules from the Python reference). Any non-numeric
// element, ragged matrix, or dimension mismatch -> undef.
//
// ponytail: a `bool` element inside either operand is treated as
// non-numeric (-> undef) here, unlike Python's incidental bool-is-int
// duck typing in this one path (`_matmul`'s `a[i] * b[i]` happens to accept
// a Python bool silently). This divergence is undocumented/untested
// behavior in the reference implementation -- revisit only if a real
// script's `*` on a bool-containing vector is shown to need it.
//
// `error`, when non-null, receives the diagnostic for whichever undefined
// case was hit (spec section A6); applyBinaryOp warns with it. It is only
// written on an undef result.
Value matmul(const Value& a, const Value& b, std::string* error = nullptr);

// OpenSCAD's echo()/str() number formatting: at most 6 significant digits,
// fixed-point for exponents in [-5, 5], scientific notation with no leading
// zero on the exponent otherwise (`1e+6` not `1e+06`), "-0.0" -> "0".
//
// ponytail: the reference implementation's internal mantissa rounding uses
// Python's round() (banker's/round-half-to-even); this port uses
// round-half-away-from-zero instead. The two differ only on an exact tie at
// the 6th significant digit, an astronomically rare case for arbitrary
// float input -- upgrade to a banker's-rounding implementation if a real
// script's output is shown to land on one.
std::string formatNumber(double v);

// Resolve the escape sequences in a string literal's source text.
//
// The parser stores a StringLiteral's text exactly as written, backslashes
// and all, so that a literal still reproduces the source it came from and
// pretty-printing round-trips. Cooking is therefore this side's job, and
// until this existed every escape reached scripts intact: "a\nb" was four
// characters, a backslash and an 'n' among them, rather than three.
//
//   \\ \" \n \t \r    the character they name
//   \<newline>        nothing at all -- a line continuation, so the string
//                     carries on with no break in it. A CRLF goes whole:
//                     leaving the CR behind, as the reference
//                     implementation does, puts a stray control character
//                     into the value of any script written on Windows.
//   \<anything else>  that character, with the backslash dropped
//
// A trailing lone backslash is kept as itself. It can only occur in an
// unterminated literal, which is a parse error long before this runs.
// `undefinedEscapes`, when given, counts the escapes OpenSCAD's lexer calls
// undefined (it warns once for each).
std::string unescapeStringLiteral(const std::string& raw, int* undefinedEscapes = nullptr);

// echo()/str()/assert-message display format: "undef" | "true"/"false" |
// "[start : step : end]" (range) | formatNumber() (number) | "[e1, e2, ...]"
// (list, recursive) | "object(k1 = v1, ...)" ("object()" if empty) |
// `"the string"` (quoted) | "<function-literal>" (a function value has no
// meaningful textual form in the reference either -- falls to Python's
// str(), which isn't literally portable; this port picks a fixed
// placeholder instead of trying to reproduce Python's repr). Mirrors
// Evaluator._fmt_val.
std::string fmtValue(const Value& v);

// Read-only view over a for()/intersection_for() loop assignment's expanded
// iteration values (see expandIterable() below). When the source was
// already a list, this just holds the list's own shared_ptr (a refcount
// bump, no copy of `items`); object/string/scalar cases must synthesize a
// fresh vector regardless (there's no existing storage to view), which is
// held instead. A range is neither: it's kept as (start, step, end) and
// each element is produced on demand, in the SAME left-to-right
// accumulation order (`x += step`, repeated) the old eager expansion
// always used -- never a recomputed `start + i*step`, which can round
// differently than repeated addition over many steps, and this codebase's
// float fidelity is meant to be bit-for-bit, not "close enough". No
// vector is ever materialized for a range, however large.
//
// Every real caller reaches elements in strictly increasing order from 0
// (begin()/end()'s range-for, or the bytecode VM's own index that only
// ever increments by exactly 1 -- see bytecode_vm.cpp's Op::IterNext).
// operator[]'s one-slot cursor_ cache exploits exactly that pattern to
// stay O(1) per access; a genuinely out-of-order index (nothing here does
// this today) still returns the CORRECT value by restarting the
// accumulation from `start`, just slower -- never silently wrong.
class IterableValues {
public:
    IterableValues() = default;
    explicit IterableValues(ListPtr list) : list_(std::move(list)) {}
    explicit IterableValues(std::vector<Value> owned)
        : owned_(std::make_shared<std::vector<Value>>(std::move(owned))) {}
    // `maxCount` caps the walk at the range's closed-form element count, as
    // OpenSCAD counts it: a step too small to change `start` (1 at 1e17)
    // leaves x where it is, and `inRange(x)` alone then never ends --
    // uncancellably. [1e17:1:1e17+96] has 97 elements there too.
    IterableValues(double rangeStart, double rangeStep, double rangeEnd, size_t maxCount)
        : rangeStart_(rangeStart), rangeStep_(rangeStep), rangeEnd_(rangeEnd), rangeMax_(maxCount), isRange_(true) {}

    // O(1) for list/owned. For a range this walks the whole sequence once
    // (the same cost expandIterable's old eager version always paid to
    // find this out, just without allocating anything to store it in) --
    // kept for API completeness; no caller in this codebase actually
    // calls size() on a range today (they all reach elements via
    // begin()/end() or the sequential operator[] below, neither of which
    // needs a count up front).
    size_t size() const {
        if (!isRange_) return list_ ? list_->items.size() : (owned_ ? owned_->size() : 0);
        size_t n = 0;
        for (double x = rangeStart_; n < rangeMax_ && inRange(x); x += rangeStep_) ++n;
        return n;
    }

    const Value& operator[](size_t i) const {
        if (!isRange_) return list_ ? list_->items[i] : (*owned_)[i];
        if (!cursor_ || i < cursor_->index) cursor_ = Cursor{0, rangeStart_, Value{}};
        while (cursor_->index < i) {
            cursor_->value += rangeStep_;
            ++cursor_->index;
        }
        cursor_->cached = Value{cursor_->value};
        return cursor_->cached;
    }

    // A sentinel-style forward iterator: `end()`'s own position is never
    // read (operator!= only ever asks "is *this* exhausted", the usual
    // shape for a lazily-produced sequence with no predetermined length)
    // -- see IterableValues::exhausted()/advance()/dereference() below.
    class Iterator {
    public:
        const Value& operator*() const { return owner_->dereference(state_); }
        Iterator& operator++() {
            owner_->advance(state_);
            return *this;
        }
        bool operator!=(const Iterator&) const { return !owner_->exhausted(state_); }

    private:
        friend class IterableValues;
        struct State {
            size_t idx = 0;
            double x = 0;
            mutable Value cached;
        };
        Iterator(const IterableValues* owner, State state) : owner_(owner), state_(state) {}
        const IterableValues* owner_;
        State state_;
    };

    Iterator begin() const { return Iterator(this, Iterator::State{0, rangeStart_, Value{}}); }
    Iterator end() const { return Iterator(this, Iterator::State{}); }

private:
    bool inRange(double x) const {
        if (rangeStep_ > 0) return x <= rangeEnd_ + 1e-10;
        if (rangeStep_ < 0) return x >= rangeEnd_ - 1e-10;
        return false;
    }

    const Value& dereference(const Iterator::State& s) const {
        if (isRange_) {
            s.cached = Value{s.x};
            return s.cached;
        }
        return list_ ? list_->items[s.idx] : (*owned_)[s.idx];
    }

    void advance(Iterator::State& s) const {
        if (isRange_) s.x += rangeStep_;
        ++s.idx;
    }

    bool exhausted(const Iterator::State& s) const {
        if (isRange_) return s.idx >= rangeMax_ || !inRange(s.x);
        const size_t n = list_ ? list_->items.size() : (owned_ ? owned_->size() : 0);
        return s.idx >= n;
    }

    ListPtr list_;
    std::shared_ptr<std::vector<Value>> owned_;
    double rangeStart_ = 0, rangeStep_ = 0, rangeEnd_ = 0;
    size_t rangeMax_ = 0;
    bool isRange_ = false;

    struct Cursor {
        size_t index;
        double value;
        Value cached;
    };
    mutable std::optional<Cursor> cursor_;
};

// Called (count = the range's own requested element count) when a range
// would be rejected for having too many elements -- see expandIterable's
// own doc comment. The caller's own warn(message, position) already knows
// how to format/emit a WARNING; this just hands back the number to put in
// it, keeping expandIterable() itself free of any Evaluator/echo coupling.
using RangeTooManyFn = std::function<void(size_t count)>;

// Converts a for()/intersection_for() loop assignment's evaluated RHS into
// the sequence of values to iterate: undef -> empty, range -> a LAZY
// sequence (matching OscRange's own start/step/end iteration, half-open
// at the far end within a 1e-10 epsilon -- see IterableValues's own doc
// comment; no vector is ever built for this case, however large the
// range), object -> its keys as strings, string -> individual characters
// as 1-character strings, list -> its elements as-is (no copy -- see
// IterableValues), anything else (a bare scalar) -> a single-element
// list. Mirrors the shared expansion logic duplicated across the
// reference's _eval_for/_resolve_intersection_for.
//
// A range whose own element count would be >= 1,000,000 is rejected
// entirely (onTooMany called, empty result returned) rather than iterated
// -- verified empirically against real OpenSCAD.app: a range producing
// exactly 999,999 elements iterates fine; exactly 1,000,000 emits
// "WARNING: Bad range parameter in for statement: too many elements (N)"
// and contributes zero iterations (not a truncation to 999,999, not an
// error like the C-style for's own _MAX_CFOR_ITERATIONS limit -- a
// different mechanism entirely, checked per-range, not against a
// cartesian-product total across a multi-variable for()). The Python
// reference (openscad_evaluator) has no equivalent check at all -- this
// was a real gap in both ports, closed here first since this port is the
// one with a live consumer (BelfrySCAD) that surfaced it. The count is
// computed in closed form (not IterableValues::size()'s O(n) walk) so a
// legitimate huge-but-under-the-limit range never pays an eager pass.
IterableValues expandIterable(const Value& v, const RangeTooManyFn& onTooMany = nullptr);

// `each <body>`'s own flatten-one-level rule (ListBuilder::appendEach,
// the bytecode VM's ACCUM_APPEND_EACH opcode): a list value extends
// `out` with its own items, undef is dropped, anything else appends as a
// single item.
void appendEachInto(std::vector<Value>& out, const Value& v);

} // namespace oscadeval
