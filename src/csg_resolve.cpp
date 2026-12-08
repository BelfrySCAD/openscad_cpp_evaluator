#include <functional>
#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include "builtins/builtins.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>

namespace oscadeval {

namespace {
// Scopes Evaluator::inResolvePass_ to one resolveTreeImpl call, restored on
// every exit path including an exception thrown from evalChildren (an
// assert() failure, mid-tree) -- see stmtExprChunkCache_'s own doc comment
// (evaluator.hpp) for why evalExprMaybeCompiled must never touch its cache
// outside an active pass.
class ResolvePassGuard {
public:
    explicit ResolvePassGuard(bool& flag) : flag_(flag) { flag_ = true; }
    ~ResolvePassGuard() { flag_ = false; }
    ResolvePassGuard(const ResolvePassGuard&) = delete;
    ResolvePassGuard& operator=(const ResolvePassGuard&) = delete;

private:
    bool& flag_;
};
} // namespace

void Evaluator::clearPassCaches() {
    stmtExprChunkCache_.clear();
    assignBlockChunkCache_.clear();
    childrenListChunkCache_.clear();
    mergedListCache_.clear();
}

void Evaluator::setTreeDepthOrThrow(CSGNode& node, const oscad::ASTNode& errNode) {
    int maxChildDepth = 0;
    for (const auto& c : node.children) maxChildDepth = std::max(maxChildDepth, c->treeDepth);
    node.treeDepth = maxChildDepth + 1;
    if (node.treeDepth > kMaxCsgTreeDepth) {
        error("Recursion too deep while building geometry", errNode);
    }
}

void Evaluator::buildTreeNode(const std::string& kind, const oscad::ASTNode& node,
                               const std::function<CSGParams()>& resolveBody) {
    // Push a fresh accumulator for whatever CSGNodes get created while
    // resolving THIS node -- i.e. its own children. Any nested
    // evalModularCall/evalModifier triggered from within `resolveBody`
    // (via evalChildren/evalStatement) appends into this frame, since it's
    // now the top of treeStack_.
    treeStack_.emplace_back();
    const std::uint64_t randsBefore = randsCallCount_;
    CSGParams params;
    try {
        params = resolveBody();
    } catch (...) {
        treeStack_.pop_back();
        throw;
    }
    std::vector<std::unique_ptr<CSGNode>> children = std::move(treeStack_.back());
    treeStack_.pop_back();

    // Taint this node if rands() fired anywhere while resolving it -- own
    // resolve or any descendant's (already reflected in each child's own
    // uncacheable flag). See CSGNode::uncacheable's doc comment.
    const bool uncacheable = (randsCallCount_ != randsBefore) ||
                              std::any_of(children.begin(), children.end(), [](const auto& c) { return c->uncacheable; });

    auto treeNode = std::make_unique<CSGNode>();
    treeNode->kind = kind;
    treeNode->node = &node;
    treeNode->isBuiltin = true;
    treeNode->warnEntry = currentWarnEntry();
    treeNode->callChain = internCurrentCallChain();
    treeNode->children = std::move(children);
    treeNode->params = std::move(params);
    treeNode->uncacheable = uncacheable;
    setTreeDepthOrThrow(*treeNode, node);
    treeStack_.back().push_back(std::move(treeNode));
}

void Evaluator::evalModularCall(const oscad::ModularCall& node, EvalContext& ctx) {
    // is_builtin: false when `name` resolves to a user-defined module (a
    // user module can shadow a builtin name, so name/kind alone isn't a
    // unique discriminator -- matches the reference's own comment on
    // _tree_node_kind).
    const oscad::ASTNode* userModuleDecl = ctx.scope->lookupModule(node.name->name);
    bool isBuiltin = (userModuleDecl == nullptr);

    const auto& dispatch = resolveDispatch();
    auto it = isBuiltin ? dispatch.find(node.name->name) : dispatch.end();

    // A module value (#1190): `m();` where no module is named m, but a
    // variable m holds one. Modules always win, so this only reaches a call
    // that would otherwise be an unknown module. A user module or literal
    // runs as a named one would; a builtin runs under its own name (see
    // callName), which the resolvers read in place of the call's.
    std::shared_ptr<TrailView<Value>> capturedLet;
    ClosurePtr moduleValue;
    if (isBuiltin && it == dispatch.end()) {
        const Value v = evalIdentifier(node.name->name, &node.position(), ctx, /*warnIfUndef=*/false);
        if (const ClosurePtr* m = std::get_if<ClosurePtr>(&v); m && *m && (*m)->isModule()) moduleValue = *m;
    }
    if (moduleValue && moduleValue->moduleDecl) {
        userModuleDecl = moduleValue->moduleDecl;
        isBuiltin = false;
        capturedLet = capturedLetTrail(*moduleValue);
    } else if (moduleValue) {
        callBuiltinModuleValue(moduleValue->builtinModule, node, ctx);
        return;
    }
    if (it != dispatch.end()) {
        callBuiltinModule(it->second, node.name->name, node, ctx);
        return;
    }
    if (isBuiltin) {
        warnUnknownModule(node.name->name, node);
        return;
    }
    // A user module is not itself geometry: its body's geometry is spliced
    // into the enclosing accumulator.
    treeStack_.emplace_back();
    const std::uint64_t randsBefore = randsCallCount_;
    try {
        evalUserModule(static_cast<const oscad::ModuleDeclaration&>(*userModuleDecl), node, ctx, capturedLet);
    } catch (...) {
        treeStack_.pop_back();
        throw;
    }
    std::vector<std::unique_ptr<CSGNode>> children = std::move(treeStack_.back());
    treeStack_.pop_back();
    spliceModuleChildren(std::move(children), randsBefore, node);
}

void Evaluator::callBuiltinModuleValue(const std::string& builtin, const oscad::ModularCall& node, EvalContext& ctx) {
    const auto& dispatch = resolveDispatch();
    auto it = dispatch.find(builtin);
    if (it == dispatch.end()) {
        warnUnknownModule(builtin, node);
        return;
    }
    callNameOverrides_.emplace_back(&node, builtin);
    struct PopCallName {
        std::vector<std::pair<const oscad::ModularCall*, std::string>>& v;
        ~PopCallName() { v.pop_back(); }
    } popCallName{callNameOverrides_};
    callBuiltinModule(it->second, builtin, node, ctx);
}

void Evaluator::warnUnknownModule(const std::string& name, const oscad::ModularCall& node) {
    // Genuinely unknown module name (a typo, or a builtin not in
    // this port's registry) -- real OpenSCAD issues a WARNING with
    // TRACE lines and simply produces no geometry for this call,
    // continuing evaluation of everything else. Mirrors
    // _eval_builtin's unknown-module fallback exactly (verified
    // against the Python reference directly).
    std::string msg = "WARNING: Ignoring unknown module '" + name + "'" + locSuffix(&node.position());
    for (const std::string& line : traceLines(&node.position(), callStack_)) msg += "\n" + line;
    if (echoFn_) echoFn_(msg);
}

// The builtin half of evalModularCall, given the resolve function. Also
// what Op::CallBuiltinModule calls, the compiler having found it already.
void Evaluator::callBuiltinModule(ResolveFn fn, const std::string& name, const oscad::ModularCall& node,
                                  EvalContext& ctx) {
    treeStack_.emplace_back();
    const std::uint64_t randsBefore = randsCallCount_;
    CSGParams params;
    const bool profiled = name == "profile_time";
    double profileScriptMs = -1.0;
    try {
        warnUnexpectedBuiltinArgs(*this, node);
        const auto profileStart = profiled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        params = fn(*this, node, ctx);
        if (profiled) {
            profileScriptMs =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - profileStart).count();
        }
    } catch (...) {
        treeStack_.pop_back();
        throw;
    }
    std::vector<std::unique_ptr<CSGNode>> children = std::move(treeStack_.back());
    treeStack_.pop_back();

    // children() is a call-site substitution, not geometry of its own:
    // its subtree is spliced into the enclosing accumulator.
    if (name == "children") {
        spliceModuleChildren(std::move(children), randsBefore, node);
        return;
    }

    const bool uncacheable = (randsCallCount_ != randsBefore) ||
                              std::any_of(children.begin(), children.end(), [](const auto& c) { return c->uncacheable; });
    auto treeNode = std::make_unique<CSGNode>();
    treeNode->kind = name;
    treeNode->node = &node;
    treeNode->isBuiltin = true;
    treeNode->warnEntry = currentWarnEntry();
    treeNode->callChain = internCurrentCallChain();
    treeNode->uncacheable = uncacheable;
    treeNode->children = std::move(children);
    treeNode->params = std::move(params);
    treeNode->profileScriptMs = profileScriptMs;
    setTreeDepthOrThrow(*treeNode, node);
    if (profiled) {
        ++profileNodeCount_;
        // No geometry pass will follow to report it, so report it now.
        if (!generateRequested_) reportProfile(*treeNode, -1.0, false);
    }
    treeStack_.back().push_back(std::move(treeNode));
}

void Evaluator::spliceModuleChildren(std::vector<std::unique_ptr<CSGNode>> children, std::uint64_t randsBefore,
                                      const oscad::ASTNode& callNode) {
    if (randsCallCount_ != randsBefore) {
        // rands() fired directly during *this* call's own resolve (e.g. an
        // assignment before any geometry statement in a user module's
        // body) rather than inside one of the spliced children's own
        // resolve (which already self-taints via the branch below) --
        // propagate onto every spliced child so the taint isn't silently
        // dropped by splicing away the node it would otherwise have
        // landed on.
        for (auto& c : children) c->uncacheable = true;
    }
    if (children.size() > 1) {
        auto unionNode = std::make_unique<CSGNode>();
        unionNode->kind = "union";
        unionNode->node = &callNode;
        unionNode->isBuiltin = false;
        unionNode->warnEntry = currentWarnEntry();
        unionNode->callChain = internCurrentCallChain();
        unionNode->uncacheable = std::any_of(children.begin(), children.end(), [](const auto& c) { return c->uncacheable; });
        unionNode->children = std::move(children);
        setTreeDepthOrThrow(*unionNode, callNode);
        treeStack_.back().push_back(std::move(unionNode));
    } else {
        for (auto& c : children) treeStack_.back().push_back(std::move(c));
    }
}

void Evaluator::evalModifier(const oscad::ModuleInstantiation& child, const oscad::ASTNode& wrapperNode,
                              const std::string& kind, EvalContext& ctx) {
    // Mirrors _resolve_modifier_child: evaluate the single wrapped child
    // for the side effect of building its own CSGNode(s); params are
    // always empty (role tagging happens entirely in the matching
    // generate function -- generateHighlight/Background/ShowOnly).
    buildTreeNode(kind, wrapperNode, [&]() {
        // A single-element evalChildren() call, not a hand-rolled
        // checkDebug+evalStatement pair -- gives the wrapped child its own
        // statement-level stop exactly like the old explicit checkDebug()
        // did (evalChildren's own per-statement loop fires the identical
        // check, at the identical point, for a lone non-declaration
        // non-ModularLet node), while ALSO trying the compiled
        // Op::CallModule path first (tryRunCompiledChildren, the
        // NativeStatement-gap fix) -- so `#recur(n-1);` gets the same
        // depth-safe treatment translate()/union()/let()/intersection_for
        // already do, instead of always falling through evalStatement ->
        // evalModularCall -> evalUserModule capped at kMaxUserCallDepth=30.
        // No double stop: whichever path runs (compiled Op::CallModule,
        // compiled Op::NativeStatement, or the native loop) fires the
        // check exactly once, same as evalChildren's own existing callers.
        evalChildren(std::vector<const oscad::ASTNode*>{&child}, ctx);
        return CSGParams{};
    });
}

void Evaluator::evalIntersectionForNode(const oscad::ModularIntersectionFor& node, EvalContext& ctx) {
    buildTreeNode("intersection_for", node, [&]() { return resolveIntersectionFor(*this, node, ctx); });
}

template <typename NodeList>
std::vector<std::unique_ptr<CSGNode>> Evaluator::resolveTreeImpl(const NodeList& nodes, EvalContext& ctx) {
    // Latch the run's ScopeTable for the helpers the VM reaches without an
    // EvalContext -- see Evaluator::scopeOfNode.
    scopeTable_ = ctx.scopeTable;
    idToNode.clear();
    idToColor.clear();
    syntheticNodes_.clear();
    cacheProducer_.clear(); // holds AST pointers, same lifetime as idToNode's
    mintLog_.clear();
    idToMinter_.clear();
    preorderNodes_.clear();
    treeStack_.clear();
    treeStack_.emplace_back();
    rootCtx_ = &ctx;
    lastCtx_ = &ctx;
    usedFileCtx_.clear();
    generatedNodeCount = 0;
    // Cleared here, not just guarded by inResolvePass_ below, so a host
    // that reuses one Evaluator across separate top-level resolveTree()/
    // evaluate() calls (each against a freshly re-parsed AST -- the normal
    // "re-render after an edit" pattern) never risks a stale entry from a
    // PRIOR pass whose own AST nodes may since have been freed. See
    // stmtExprChunkCache_'s own doc comment (evaluator.hpp) for the full
    // hazard this guards against. assignBlockChunkCache_'s own doc
    // comment already claimed this -- it just wasn't actually done; a
    // real, pre-existing gap, fixed here alongside childrenListChunkCache_
    // getting the same treatment from day one.
    clearPassCaches();
    ResolvePassGuard resolvePassGuard(inResolvePass_);
    evalChildren(nodes, ctx);
    std::vector<std::unique_ptr<CSGNode>> tree = std::move(treeStack_.back());
    treeStack_.pop_back();
    return tree;
}

std::vector<std::unique_ptr<CSGNode>> Evaluator::resolveTree(const std::vector<std::unique_ptr<oscad::ASTNode>>& nodes,
                                                               EvalContext& ctx) {
    return resolveTreeImpl(nodes, ctx);
}

std::vector<std::unique_ptr<CSGNode>> Evaluator::resolveTree(const std::vector<const oscad::ASTNode*>& nodes, EvalContext& ctx) {
    return resolveTreeImpl(nodes, ctx);
}

template <typename NodeList>
std::vector<ColoredBody> Evaluator::evaluateImpl(const NodeList& nodes, EvalContext& ctx,
                                                  const std::unordered_map<std::string, Value>& viewportParams,
                                                  bool generate) {
    // Latch the run's ScopeTable for the helpers the VM reaches without an
    // EvalContext -- see Evaluator::scopeOfNode.
    scopeTable_ = ctx.scopeTable;
    // Seeds ctx.dyn directly, deliberately not touching ctx.dynExplicit --
    // see this method's own doc comment in evaluator.hpp for why that
    // distinction matters to a caller.
    for (const auto& [k, v] : viewportParams) ctx.dyn->set(k, v);

    profileResult.reset();
    coverageResult.reset();
    coverageRecorder_.clear();
    profileSites_.clear();
    profileActive_.clear();
    profileChildTime_.clear();

    using Clock = std::chrono::steady_clock;
    const Clock::time_point resolveStart = profiling_ ? Clock::now() : Clock::time_point{};
    profileNodeCount_ = 0;
    generateRequested_ = generate;
    struct GenerateRequestedGuard {
        bool& flag;
        ~GenerateRequestedGuard() { flag = true; }
    } generateRequestedGuard{generateRequested_};
    std::vector<std::unique_ptr<CSGNode>> tree = resolveTreeImpl(nodes, ctx);
    rerootAtShowOnly(tree);
    checkExportNames(tree);
    const Clock::time_point resolveEnd = profiling_ ? Clock::now() : Clock::time_point{};
    // generate = false is the resolve-only path: the language has run and
    // the tree is built, so anything the script itself gets wrong has already
    // been reported -- only the Manifold work is skipped.
    std::vector<ColoredBody> result = generate ? generateTree(tree) : std::vector<ColoredBody>{};
    const Clock::time_point generateEnd = profiling_ ? Clock::now() : Clock::time_point{};
    csgTree = std::move(tree); // stash for caller inspection -- see the member's own doc comment

    if (profiling_) {
        const double resolveTime = std::chrono::duration<double>(resolveEnd - resolveStart).count();
        const double generateTime = std::chrono::duration<double>(generateEnd - resolveEnd).count();
        double selfSum = 0.0;
        std::vector<CallSiteProfile> sites;
        sites.reserve(profileSites_.size());
        for (const auto& [key, site] : profileSites_) {
            selfSum += site.selfTime;
            sites.push_back(site);
        }
        finalizeProfilePaths();
        profileResult = ProfileResult{
            std::move(sites), profilePaths_, resolveTime, generateTime, resolveTime + generateTime,
            std::max(0.0, resolveTime - selfSum),
        };
    }

    if (coverage_) {
        std::vector<const oscad::ASTNode*> roots;
        roots.reserve(nodes.size());
        for (const auto& n : nodes) roots.push_back(&*n);
        std::vector<const oscad::ASTNode*> extra;
        for (const UsedFileGlobals& g : usedFileGlobals_) {
            extra.insert(extra.end(), g.assignments.begin(), g.assignments.end());
            roots.insert(roots.end(), g.declarations.begin(), g.declarations.end());  // merged by position
        }
        coverageResult = buildCoverageResult(roots, extra, coverageRecorder_);
    }

    const bool anyShowOnly = std::any_of(result.begin(), result.end(),
                                          [](const ColoredBody& b) { return b.role == BodyRole::ShowOnly; });
    if (anyShowOnly) {
        std::vector<ColoredBody> filtered;
        for (ColoredBody& b : result) {
            // rerootAtShowOnly already dropped everything outside the `!`;
            // what is left is its subtree, `%` and `#` bodies included.
            if (b.role == BodyRole::ShowOnly || b.role == BodyRole::Highlight ||
                b.role == BodyRole::HighlightGhost || b.role == BodyRole::Background)
                filtered.push_back(std::move(b));
        }
        return filtered;
    }
    return result;
}


// `!` does not merely tag what it marks -- it makes that subtree the whole
// model. Everything else goes: siblings, and every operation wrapped around
// it. `translate([50,0,0]) !cube(5);` puts a cube at the origin, and
// `linear_extrude(height=10) !circle(10);` leaves a 2D circle rather than a
// cylinder, because the extrude is an ancestor and ancestors are discarded.
//
// Tagging the bodies and filtering them at the end -- which is what this
// did before -- cannot express that: by the time a body carries the tag,
// every ancestor has already been applied to it.
void Evaluator::rerootAtShowOnly(std::vector<std::unique_ptr<CSGNode>>& tree) {
    std::vector<std::unique_ptr<CSGNode>*> found;
    // Pre-order, so `found.front()` is the first one in the source.
    std::function<void(std::vector<std::unique_ptr<CSGNode>>&)> walk =
        [&](std::vector<std::unique_ptr<CSGNode>>& nodes) {
            for (std::unique_ptr<CSGNode>& n : nodes) {
                if (!n) continue;
                if (n->kind == "show_only") found.push_back(&n);
                walk(n->children);
            }
        };
    walk(tree);
    if (found.empty()) return;

    if (found.size() > 1) {
        // Same rule as the reference: warn, and take the first.
        const CSGNode& second = **found[1];
        warn("More than one Root Modifier (!)",
             second.node ? &second.node->position() : nullptr);
    }

    // Moved out before the rest of the tree is dropped -- its owner is
    // somewhere inside what is about to be destroyed.
    std::unique_ptr<CSGNode> chosen = std::move(*found.front());
    tree.clear();
    tree.push_back(std::move(chosen));
}

std::vector<ColoredBody> Evaluator::evaluate(const std::vector<std::unique_ptr<oscad::ASTNode>>& nodes, EvalContext& ctx,
                                              const std::unordered_map<std::string, Value>& viewportParams,
                                              bool generate) {
    return evaluateImpl(nodes, ctx, viewportParams, generate);
}

std::vector<ColoredBody> Evaluator::evaluate(const std::vector<const oscad::ASTNode*>& nodes, EvalContext& ctx,
                                              const std::unordered_map<std::string, Value>& viewportParams,
                                              bool generate) {
    return evaluateImpl(nodes, ctx, viewportParams, generate);
}

} // namespace oscadeval
