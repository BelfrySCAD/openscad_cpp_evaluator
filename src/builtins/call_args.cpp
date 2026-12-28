#include "openscad_cpp_evaluator/call_args.hpp"

#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include "openscad_cpp_parser/ast/module_instantiation.hpp"

#include <algorithm>

namespace oscadeval {

void CallArgs::setPositional(int pos, Value v) {
    for (auto& [k, existing] : positional) {
        if (k == pos) {
            existing = std::move(v);
            return;
        }
    }
    positional.emplace_back(pos, std::move(v));
}

void CallArgs::setNamed(const std::string& name, Value v) {
    for (auto& [k, existing] : named) {
        if (k == name) {
            existing = std::move(v);
            return;
        }
    }
    named.emplace_back(name, std::move(v));
}

const Value* CallArgs::findPositional(int pos) const {
    for (const auto& [k, v] : positional) {
        if (k == pos) return &v;
    }
    return nullptr;
}

// The LAST argument of that name: `cube(size=1, size=2)` is size 2, as in
// OpenSCAD (Parameters.cc sets each in turn), which also warns.
const Value* CallArgs::findNamed(const std::string& name) const {
    for (auto it = named.rbegin(); it != named.rend(); ++it) {
        if (it->first == name) return &it->second;
    }
    return nullptr;
}

CallArgs resolveArgs(Evaluator& ev, const std::vector<std::unique_ptr<oscad::Argument>>& arguments, EvalContext& ctx) {
    CallArgs result;
    result.positional.reserve(arguments.size());
    int pos = 0;
    for (const auto& argPtr : arguments) {
        if (argPtr->kind() == oscad::NodeKind::PositionalArgument) {
            auto& a = static_cast<const oscad::PositionalArgument&>(*argPtr);
            result.positional.emplace_back(pos++, ev.evalExprMaybeCompiled(*a.expr, ctx));
        } else if (argPtr->kind() == oscad::NodeKind::NamedArgument) {
            auto& a = static_cast<const oscad::NamedArgument&>(*argPtr);
            result.named.emplace_back(a.name->name, ev.evalExprMaybeCompiled(*a.expr, ctx));
        }
    }
    return result;
}

namespace {
bool isUndef(const Value& v) { return std::holds_alternative<std::monostate>(v); }
} // namespace

Value getArg(const CallArgs& args, std::optional<int> pos, const std::string& name, Value defaultValue) {
    if (const Value* named = args.findNamed(name); named && !isUndef(*named)) return *named;
    if (pos.has_value()) {
        if (const Value* positional = args.findPositional(*pos); positional && !isUndef(*positional))
            return *positional;
    }
    return defaultValue;
}

Value getArgOrAlias(Evaluator& ev, const oscad::Position* where, const CallArgs& args, std::optional<int> pos,
                    const std::string& name, const std::string& alias, Value defaultValue) {
    const Value primary = getArg(args, pos, name, Value{});
    const Value other = getArg(args, std::nullopt, alias, Value{});
    if (!isUndef(primary)) {
        if (!isUndef(other))
            ev.warn("Specified both \"" + name + "\" and \"" + alias + "\"", where);
        return primary;
    }
    return isUndef(other) ? defaultValue : other;
}

ResolvedCallArgs resolveCallArgs(Evaluator& ev, const std::vector<std::unique_ptr<oscad::Argument>>& arguments,
                                  EvalContext& ctx) {
    CallArgs args = resolveArgs(ev, arguments, ctx);

    bool anyDollar = false;
    for (const auto& [key, value] : args.named) {
        if (!key.empty() && key[0] == '$') {
            anyDollar = true;
            break;
        }
    }
    if (!anyDollar) return ResolvedCallArgs{std::move(args), ctx};

    EvalContext effCtx = ctx.childCtx();
    for (const auto& [key, value] : args.named) {
        if (!key.empty() && key[0] == '$') effCtx.dyn->set(key, value);
    }
    return ResolvedCallArgs{std::move(args), std::move(effCtx)};
}

ResolvedCallArgs resolveCallArgs(Evaluator& ev, const oscad::ModularCall& call, EvalContext& ctx) {
    ResolvedCallArgs r = resolveCallArgs(ev, call.arguments, ctx);
    warnUnexpectedBuiltinArgs(ev, call);  // once all are evaluated
    if (r.args.named.empty() || r.args.positional.empty()) return r;
    const std::vector<std::string>* order = builtinPositionalParams(call.name->name);
    if (!order) return r;
    // Renumber: walk the arguments in call order; a positional one takes
    // the next slot whose parameter no earlier argument has named.
    std::vector<std::string> named;
    size_t next = 0, p = 0;
    for (const auto& a : call.arguments) {
        if (a->kind() == oscad::NodeKind::NamedArgument) {
            named.push_back(static_cast<const oscad::NamedArgument&>(*a).name->name);
            continue;
        }
        while (next < order->size() &&
               std::find(named.begin(), named.end(), (*order)[next]) != named.end())
            ++next;
        r.args.positional[p++].first = static_cast<int>(next++);
    }
    return r;
}

Value callArgsToValue(const CallArgs& args) {
    int maxPos = -1;
    for (const auto& [idx, v] : args.positional) maxPos = std::max(maxPos, idx);
    std::vector<Value> posVec(static_cast<size_t>(maxPos + 1));
    for (const auto& [idx, v] : args.positional) posVec[static_cast<size_t>(idx)] = v;

    std::vector<std::pair<std::string, Value>> namedVec(args.named.begin(), args.named.end());

    std::vector<Value> outer = {
        Value{makeList(std::move(posVec))},
        Value{std::make_shared<const ValueObject>(ValueObject{std::move(namedVec)})},
    };
    return Value{makeList(std::move(outer))};
}

const oscad::Expression* argExpr(const oscad::Argument& arg) {
    if (arg.kind() == oscad::NodeKind::NamedArgument) {
        return static_cast<const oscad::NamedArgument&>(arg).expr.get();
    }
    return static_cast<const oscad::PositionalArgument&>(arg).expr.get();
}

size_t positionalCount(const CallArgs& args) {
    int maxPos = -1;
    for (const auto& [idx, v] : args.positional) maxPos = std::max(maxPos, idx);
    return static_cast<size_t>(maxPos + 1);
}

const Value& positionalAt(const CallArgs& args, size_t pos) {
    static const Value kUndef;
    const Value* v = args.findPositional(static_cast<int>(pos));
    return v ? *v : kUndef;
}

std::vector<Value> allPositional(const CallArgs& args) {
    int maxPos = -1;
    for (const auto& [idx, v] : args.positional) maxPos = std::max(maxPos, idx);
    std::vector<Value> out(static_cast<size_t>(maxPos + 1));
    for (const auto& [idx, v] : args.positional) out[static_cast<size_t>(idx)] = v;
    return out;
}

CallArgs valueToCallArgs(const Value& v) {
    CallArgs args;
    const ListPtr* outer = std::get_if<ListPtr>(&v);
    if (!outer || !*outer || (*outer)->items.size() != 2) return args;

    if (const ListPtr* posList = std::get_if<ListPtr>(&(*outer)->items[0]); posList && *posList) {
        const auto& items = (*posList)->items;
        args.positional.reserve(items.size());
        for (size_t i = 0; i < items.size(); ++i) args.positional.emplace_back(static_cast<int>(i), items[i]);
    }
    if (const ObjectPtr* namedObj = std::get_if<ObjectPtr>(&(*outer)->items[1]); namedObj && *namedObj) {
        args.named.reserve((*namedObj)->items.size());
        for (const auto& [key, value] : (*namedObj)->items) args.named.emplace_back(key, value);
    }
    return args;
}

} // namespace oscadeval
