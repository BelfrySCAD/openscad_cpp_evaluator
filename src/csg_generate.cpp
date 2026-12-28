#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/export.hpp"

#include <algorithm>
#include <deque>
#include <unordered_set>
#include <cstring>
#include <exception>

namespace oscadeval {

std::vector<ColoredBody> flattenCsgTree(const std::vector<std::unique_ptr<CSGNode>>& tree) {
    std::vector<ColoredBody> result;
    for (const auto& node : tree) {
        for (const ColoredBody& b : node->bodies) result.push_back(b);
    }
    return result;
}

std::vector<ColoredBody> flattenCsgTree(const std::vector<std::unique_ptr<CSGNode>>& tree, size_t begin, size_t count) {
    std::vector<ColoredBody> result;
    const size_t end = std::min(tree.size(), begin + count);
    for (size_t i = begin; i < end; ++i) {
        for (const ColoredBody& b : tree[i]->bodies) result.push_back(b);
    }
    return result;
}

// Shared bottom-up walk behind generateTree() (owning unique_ptr tree) and
// generatePartialTree() (a live, still-being-resolved treeStack_ level,
// which the resolve pass -- not this function -- continues to own): takes
// non-owning CSGNode* so both callers share one implementation without
// either transferring ownership. unique_ptr's constness doesn't propagate
// to the pointee, so mutating node.bodies here is legal even from a const
// vector<unique_ptr<CSGNode>>& (see csg_node.hpp) -- this overload just
// makes that non-owning access explicit for the treeStack_ caller too.
std::optional<std::string> Evaluator::manifoldCacheKey(CSGNode& node) {
    if (!manifoldCache_ || node.uncacheable) return std::nullopt;
    std::string key = cacheKey(node);
    // A key that serialized a function literal is not a pure function of
    // content -- it embeds a raw AST address that the next parse can hand
    // out again. No key means both the get() and the put() are skipped.
    // See CSGNode::keyHasClosure.
    if (node.keyHasClosure) return std::nullopt;
    // A difference() built with keepMinuendColor colours its cut faces
    // differently, so the two modes must never serve each other's bodies.
    // Prefixing every key (not only differences) keeps the rule simple; the
    // cache holds both.
    if (keepMinuendColor) key += ";keepMinuendColor";
    return key;
}

void Evaluator::touchCachedDescendants(CSGNode& node) {
    std::vector<CSGNode*> stack{&node};   // heap stack: see kMaxCsgTreeDepth
    while (!stack.empty()) {
        CSGNode& n = *stack.back();
        stack.pop_back();
        for (const std::unique_ptr<CSGNode>& c : n.children) {
            if (auto key = manifoldCacheKey(*c)) {
                manifoldCache_->touch(*key);
                // The bodies a .csg export writes, which a miss leaves on
                // the node (finishMiss).
                if (c->kind == "offset" || keepsBodiesForCsg(*c)) {
                    if (auto cached = manifoldCache_->get(*key)) c->bodies = std::move(cached->bodies);
                    if (!keepsBodiesForCsg(*c)) c->bodies = std::vector<ColoredBody>();
                }
            }
            stack.push_back(c.get());
        }
    }
}

std::vector<ColoredBody> Evaluator::generateTreeImpl(const std::vector<CSGNode*>& tree) {
    std::vector<ColoredBody> topLevelBodies;
    // Number the tree for cache attribution (CSGNode::preorder). An
    // explicit stack: the tree may be as deep as kMaxCsgTreeDepth. Not for
    // an empty tree: a debugger paused while a tree is generated asks for
    // the partial one, which is empty then.
    if (manifoldCache_ && !tree.empty()) {
        preorderNodes_.clear();
        std::vector<CSGNode*> stack(tree.rbegin(), tree.rend());
        while (!stack.empty()) {
            CSGNode* n = stack.back();
            stack.pop_back();
            n->preorder = static_cast<uint32_t>(preorderNodes_.size());
            preorderNodes_.push_back(n);
            for (auto c = n->children.rbegin(); c != n->children.rend(); ++c) stack.push_back(c->get());
        }
    }
    const auto& dispatch = generateDispatch();

    // Children before parents, with a heap stack of the nodes under way: a
    // tree may be kMaxCsgTreeDepth deep, and this walk used to recurse once
    // per level (about 1 KB of native stack each). A Frame keeps what the
    // recursive version kept in locals across the call into the children.
    // A deque, so a frame stays put while others are pushed: warnCapture
    // points into one.
    struct Frame {
        CSGNode* node;
        bool profiled;
        std::chrono::steady_clock::time_point profileStart;
        std::optional<std::string> key;
        bool savedInsideHull;
        // Everything this subtree warns about, so put() can store it with
        // the bodies. Only collected when the result is actually cacheable --
        // an uncacheable node (rands() taint, a closure in the key)
        // regenerates every time and warns every time by itself.
        std::vector<std::string> subtreeWarnings;
        std::vector<std::string>* savedCapture;
        // Everything minted from here to the put() is this subtree's -- see
        // mintLog_.
        size_t mintStart;
        size_t nextChild;
    };
    std::deque<Frame> stack;
    // RAII, unlike the plain save/restore insideHull and generateWarnEntry
    // use: an EvalError thrown out of a GenerateFn would otherwise leave
    // warnCapture pointing into a destroyed frame for any warning raised
    // afterwards.
    struct CaptureGuard {
        Evaluator& ev;
        std::vector<std::string>* saved;
        ~CaptureGuard() { ev.warnCapture = saved; }
    } captureGuard{*this, warnCapture};

    // Starts a node. A cache hit is finished here; a miss pushes a frame,
    // and finishMiss() runs once its children have been generated.
    auto begin = [&](CSGNode& node) {
        checkCancel();
        // profile_time(): timed from before the cache lookup, so a hit
        // still reports (as cached) rather than vanishing.
        const bool profiled = node.isBuiltin && node.kind == "profile_time";
        const auto profileStart = profiled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};

        // ManifoldCache lookup: node.uncacheable (rands() taint, set
        // during resolve -- see csg_resolve.cpp) always forces a miss,
        // never a hit, and never gets stored either, since its resolved
        // params aren't a pure function of its own content. On a hit,
        // children are never generated at all -- no wasted Manifold work
        // re-deriving results that would just be discarded. Mirrors
        // generate_tree()'s own cache check exactly.
        std::optional<std::string> key = manifoldCacheKey(node);
        std::optional<CachedSubtree> cached = key ? manifoldCache_->get(*key) : std::nullopt;
        if (cached) {
            // The children were not looked up, but they are still in use:
            // an edit to this node alone misses here and hits them. Without
            // this they aged out of a keep_renders cache (#1117) and that
            // edit regenerated the whole subtree.
            touchCachedDescendants(node);
            node.bodies = std::move(cached->bodies);
            // Replay what generating this subtree said the first time. A hit
            // runs none of it again, so without this the diagnostics simply
            // disappear on every render after the first -- which is how a
            // permanently-open polyhedron came to look like an intermittent
            // one (BelfrySCAD #521). Goes through emitWarning so an enclosing
            // capture records them too, exactly as a fresh generate would.
            for (const std::string& w : cached->warnings) emitWarning(w);
            // A hit skips the subtree, profile_time() calls and all.
            if (profileNodeCount_ > 0) reportCachedProfiles(node);
            // Skipped entirely while measuring: restampCachedIds writes
            // idToNode/idToColor, and geometry that is about to be discarded
            // has no click-to-source identity worth recording. See
            // Evaluator::measuring().
            if (node.node && !measuring()) {
                auto producer = cacheProducer_.find(*key);
                restampCachedIds(node.bodies, node,
                                 producer == cacheProducer_.end() ? nullptr : producer->second,
                                 cached->attribution);
            }
            if (profiled) {
                reportProfile(node,
                              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - profileStart).count(),
                              true);
            }
            return;
        }
        Frame& f = stack.emplace_back();
        f.node = &node;
        f.profiled = profiled;
        f.profileStart = profileStart;
        f.key = std::move(key);
        f.nextChild = 0;
        // Saved and restored rather than left set, exactly as
        // generateWarnEntry is: a sibling generated afterwards is not
        // inside this hull.
        f.savedInsideHull = insideHull;
        if (node.isBuiltin && node.kind == "hull") insideHull = true;
        f.savedCapture = warnCapture;
        if (f.key) warnCapture = &f.subtreeWarnings;
        f.mintStart = mintLog_.size();
    };

    auto finishMiss = [&](Frame& f) {
        CSGNode& node = *f.node;
        const std::optional<std::string>& key = f.key;
        insideHull = f.savedInsideHull;

        applyDimensionRules(node);
        ++generatedNodeCount;

        auto it = dispatch.find(node.kind);
        if (node.isBuiltin && it != dispatch.end()) {
            // Resolve captured which user-level call reached this node;
            // republish it so a warning raised inside the GenerateFn
            // can name that line. Restored after (rather than left set)
            // so a sibling generated at top level doesn't inherit it.
            const oscad::Position* savedWarnEntry = generateWarnEntry;
            const uint32_t savedCallChain = generateCallChain;
            const CSGNode* savedGenerating = generatingNode_;
            generateWarnEntry = node.warnEntry;
            generateCallChain = node.callChain;
            generatingNode_ = &node;
            // An operation (union, offset, hull, linear_extrude, ...)
            // sees its 2D children where OpenSCAD's F6 would: with any
            // transform they carry projected onto the plane. Only the
            // transforms, color() and the modifier wrappers pass the
            // carried transform on untouched, so a lifted or tilted 2D
            // shape still displays in place. See projectSectionXform.
            static const std::unordered_set<std::string> kCarriesSectionXform = {
                "translate", "rotate", "scale", "mirror", "multmatrix", "resize",
                "color", "highlight", "background", "show_only", "children"};
            if (!kCarriesSectionXform.count(node.kind)) {
                for (const std::unique_ptr<CSGNode>& c : node.children)
                    for (ColoredBody& b : c->bodies)
                        if (!projectSectionXform(b)) warn(kZeroScale2dWarning, nullptr);
            }
            try {
                node.bodies = it->second(*this, node.params, node.children, *node.node);
            } catch (const std::exception& e) {
                // ponytail: matched on Clipper2's fixed message rather than
                // its Clipper2Exception type, whose header is internal to
                // Manifold's build; anything else is rethrown untouched.
                if (std::strcmp(e.what(), "Values exceed permitted range") != 0) throw;
                // Clipper2, under every 2D boolean and offset, refuses
                // coordinates beyond ~2.3e18 and throws. Uncaught, one
                // oversized shape -- union(){ square(1e20); ... } --
                // aborted the whole render. OpenSCAD itself silently
                // draws nothing for such a node; this draws nothing too,
                // but says why, and keeps the rest of the model.
                warn(node.kind + "(): " + e.what() + " -- coordinates too large for 2D geometry; skipped",
                     &node.node->position());
                node.bodies.clear();
            }
            if (!measuring()) tagSections(node.bodies, *node.node, node.callChain);
            generateWarnEntry = savedWarnEntry;
            generateCallChain = savedCallChain;
            generatingNode_ = savedGenerating;
        } else {
            // No registered GenerateFn for this kind (a builtin with
            // display-only semantics like render(), or a non-builtin
            // node): default to concatenating children's bodies,
            // matching a module body's plain concatenation semantics.
            // Mirrors generate_tree()'s own fallback.
            node.bodies = flattenCsgTree(node.children);
        }
        if (key) {
            warnCapture = f.savedCapture;
            // Merge inward-out: an ancestor still capturing must end up
            // holding this subtree's lines too, since a hit at ITS level
            // skips everything down here.
            if (warnCapture != nullptr)
                warnCapture->insert(warnCapture->end(), f.subtreeWarnings.begin(), f.subtreeWarnings.end());
            // Also while measuring: cacheKey is content-addressed, so the
            // real render can legitimately reuse the geometry.
            // measureCsgSubtree keeps the producer out of the drawing's own
            // table: a node that gets discarded must never be recorded as
            // the origin of geometry a later render draws.
            std::vector<std::pair<uint32_t, uint32_t>> attribution;
            if (node.preorder != UINT32_MAX) {
                for (size_t i = f.mintStart; i < mintLog_.size(); ++i) {
                    const CSGNode* minter = mintLog_[i].second;
                    if (minter->preorder == UINT32_MAX || minter->preorder < node.preorder) continue;
                    attribution.emplace_back(mintLog_[i].first, minter->preorder - node.preorder);
                }
            }
            manifoldCache_->put(*key, node.bodies, std::move(f.subtreeWarnings), std::move(attribution));
            cacheProducer_[*key] = node.node;
        }
        // The children's bodies have been consumed (by the dispatch above,
        // or flattened into this node's own) and nothing reads them again:
        // only a TOP-LEVEL node's bodies leave this function, a cache hit
        // re-fills a node from the cache, and the CSG-tree facade in the
        // bindings never used them. Keeping them held every intermediate
        // result of the whole tree alive until the tree died -- one
        // transformed copy per level per leaf. A cache, when there is one,
        // already holds its own reference to whatever it wants to keep.
        // Move-assign a fresh vector, not clear() or `= {}`: both keep the
        // capacity, and 35K nodes' worth of 592-byte slots was 230MB.
        // Except where a .csg export has nothing else to write.
        for (const std::unique_ptr<CSGNode>& c : node.children)
            if (!keepsBodiesForCsg(*c)) c->bodies = std::vector<ColoredBody>();
        if (f.profiled) {
            reportProfile(node,
                          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - f.profileStart).count(),
                          false);
        }
    };

    for (CSGNode* top : tree) {
        begin(*top);
        while (!stack.empty()) {
            Frame& f = stack.back();
            if (f.nextChild < f.node->children.size()) {
                begin(*f.node->children[f.nextChild++]);
                continue;
            }
            finishMiss(f);
            stack.pop_back();
        }
        for (const ColoredBody& b : top->bodies) topLevelBodies.push_back(b);
    }
    return topLevelBodies;
}


namespace {

// How a node treats children of the "wrong" dimension. Read off OpenSCAD
// 2026.02.01 module by module rather than inferred: essentially everything
// is Group (the reference routes it through applyToChildren, which calls
// isValidDim and then collectChildren2D/3D), with four exceptions.
enum class DimRule {
    Group,   // dimension comes from the first real child; mismatches warn twice
    Only2D,  // always 2D input; a 3D child is dropped with one warning
    Only3D,  // always 3D input; a 2D child is dropped with one warning
    None,    // no dimension diagnostics at all
};

// Nodes that hand their children on as a list instead of combining them
// into one result, so a mixed 2D/3D list reaches nothing that has to pick a
// single dimension. generateTransform and generateColor map over the
// bodies; generateCsg's union keeps a 3D and a 2D accumulator side by side.
//
// difference and intersection are deliberately absent: subtracting or
// intersecting across dimensions has no meaning, and they still collapse to
// one result. hull and minkowski likewise build a single hull.
bool keepsMixedDimensions(const std::string& kind) {
    return kind == "union" || kind == "color" || kind == "translate" ||
           kind == "rotate" || kind == "scale" || kind == "mirror" ||
           kind == "multmatrix" || kind == "resize";
}

DimRule dimRuleFor(const std::string& kind) {
    if (kind == "linear_extrude" || kind == "rotate_extrude") return DimRule::Only2D;
    // offset() takes either: a 2D shape (Clipper's polygon offset) or a
    // solid (offset3d.cpp). The first real child picks, as for a boolean.
    if (kind == "projection") return DimRule::Only3D;
    // roof() warns for neither in the reference, so neither do we.
    if (kind == "roof") return DimRule::None;
    return DimRule::Group;
}

bool isEmptyBody(ColoredBody& b) {
    if (b.body) return bodyIsEmpty(b); // see ColoredBody::knownEmpty
    if (b.section) return b.section->IsEmpty();
    return true;
}

// 3 for a solid, 2 for a section, 0 for "no geometry at all" (which never
// takes part in the dimension decision).
int dimensionOf(const ColoredBody& b) {
    if (b.body) return 3;
    if (b.section) return 2;
    return 0;
}

} // namespace

// Drops children of the wrong dimension, with the reference's own two
// warnings. This is not only about diagnostics: generateCsg builds one
// result and switches on whether it holds a body or a section, so a group
// that changed dimension part-way dereferenced the empty optional and took
// the process down ("mutex lock failed" from the garbage read). Filtering
// here means no downstream generate ever sees a mixed group.
//
// Background (%) children are exempt, matching isValidDim's own
// isBackground() skip -- a ghost of the other dimension is not an error.
void Evaluator::applyDimensionRules(CSGNode& node) {
    const DimRule rule = dimRuleFor(node.kind);
    if (rule == DimRule::None) return;
    std::vector<CSGNode*> kids;
    kids.reserve(node.children.size());
    for (const std::unique_ptr<CSGNode>& c : node.children) kids.push_back(c.get());
    // Only a Group-rule node can keep a mix. linear_extrude and friends take
    // one dimension by definition, so a wrong-dimension child there is still
    // dropped with its warning.
    const bool keepMixed = rule == DimRule::Group && keepsMixedDimensions(node.kind);
    applyDimensionRulesTo(kids, static_cast<int>(rule), keepMixed);
}

// `keepMixed` warns about a mixed group but drops nothing -- the top level's
// behaviour, see generateTree.
void Evaluator::applyDimensionRulesTo(const std::vector<CSGNode*>& children, int ruleValue,
                                       bool keepMixed) {
    const DimRule rule = static_cast<DimRule>(ruleValue);
    int target = rule == DimRule::Only2D ? 2 : rule == DimRule::Only3D ? 3 : 0;
    const auto exempt = [](const ColoredBody& b) {
        return b.role == BodyRole::Background || b.role == BodyRole::HighlightGhost || dimensionOf(b) == 0;
    };
    // As upstream's isValidDim: the first child with geometry fixes the
    // dimension, even an EMPTY one (cube(0) makes the operation 3D), and
    // "Mixing" is warned once, before any "Ignoring", and only for a
    // non-empty child of the other dimension.
    const auto firstMixed = [&]() -> const CSGNode* {
        int dim = target;
        for (CSGNode* child : children) {
            if (!child) continue;
            for (ColoredBody& b : child->bodies) {
                if (exempt(b)) continue;
                if (dim == 0) dim = dimensionOf(b);
                else if (dimensionOf(b) != dim && !isEmptyBody(b)) return child;
            }
        }
        return nullptr;
    };
    if (rule == DimRule::Group && !keepMixed) {
        if (const CSGNode* m = firstMixed())
            warn("Mixing 2D and 3D objects is not supported", m->node ? &m->node->position() : nullptr);
    }

    for (CSGNode* child : children) {
        if (!child) continue;
        std::vector<ColoredBody> kept;
        kept.reserve(child->bodies.size());
        for (ColoredBody& b : child->bodies) {
            const int dim = dimensionOf(b);
            if (exempt(b)) {
                kept.push_back(std::move(b));
                continue;
            }
            // Asked here, of the untransformed child, so the answer rides on
            // the copies the transforms above make (ColoredBody::knownEmpty).
            (void)isEmptyBody(b);
            if (target == 0) {
                target = dim;            // first child with geometry fixes the dimension
                kept.push_back(std::move(b));
                continue;
            }
            if (dim == target) {
                kept.push_back(std::move(b));
                continue;
            }
            const oscad::Position* pos = child->node ? &child->node->position() : nullptr;
            if (keepMixed) {
                // Kept, and silently: the viewport shows both, as OpenSCAD's
                // PREVIEW does (also silent -- checked, 2026.02.01). Its
                // RENDER drops the other dimension with two warnings, and
                // that is what export does (topLevelDimension in export.cpp),
                // warnings included, so a file never holds the mix.
                kept.push_back(std::move(b));
                continue;
            }
            warn(std::string("Ignoring ") + (dim == 3 ? "3D" : "2D") + " child object for " +
                     (target == 3 ? "3D" : "2D") + " operation",
                 pos);
            // dropped
        }
        child->bodies = std::move(kept);
    }
}

std::vector<ColoredBody> Evaluator::generateTree(const std::vector<std::unique_ptr<CSGNode>>& tree) {
    // One render, for the cache's eviction count. Here and not in
    // generateTreeImpl, which a render() expression also calls mid-render.
    if (manifoldCache_) manifoldCache_->beginRender();
    std::vector<CSGNode*> ptrs;
    ptrs.reserve(tree.size());
    for (const std::unique_ptr<CSGNode>& n : tree) ptrs.push_back(n.get());
    std::vector<ColoredBody> bodies = generateTreeImpl(ptrs);
    // The top level is an implicit union, so it gets the same Group warning
    // every other group node gets -- but it KEEPS both dimensions.
    //
    // A real group has to pick one: generateCsg builds a single result and
    // switches on whether it holds a body or a section, so a group that
    // changed dimension part-way used to take the process down. The top
    // level builds no such result; it just hands back a list. Dropping there
    // only lost geometry, and it lost it from the picture: the reference's
    // preview draws top-level 2D and 3D side by side (a 2D shape as a thin
    // slab), which is exactly what BOSL2's debug_bezier() of a 2D bezier
    // relies on -- every curve and control arrow it draws is 2D, so beside
    // a 3D sphere the whole debug overlay vanished.
    applyDimensionRulesTo(ptrs, static_cast<int>(DimRule::Group), /*keepMixed=*/true);
    bodies.clear();
    for (CSGNode* n : ptrs) {
        for (const ColoredBody& b : n->bodies) bodies.push_back(b);
    }
    return bodies;
}

std::vector<ColoredBody> Evaluator::generatePartialTree() {
    // Flatten treeStack_ across every nesting level (mirrors the reference's
    // `[node for level in ev._tree_stack for node in level]`): a CSGNode
    // only lands in its parent's own accumulator once the parent's resolve
    // finishes, so for a script whose whole geometry is one deeply-nested
    // top-level statement, the *top* of the tree stays empty for the entire
    // time spent stepping through its innermost leaves -- flattening every
    // level picks up already-resolved leaves (e.g. a finished cube() sitting
    // in a still-in-progress union()'s accumulator) regardless of how deep.
    std::vector<CSGNode*> flat;
    for (const std::vector<std::unique_ptr<CSGNode>>& level : treeStack_)
        for (const std::unique_ptr<CSGNode>& node : level) flat.push_back(node.get());
    return generateTreeImpl(flat);
}

namespace {
std::shared_ptr<const std::vector<ColoredBody>> remapParts(const std::vector<ColoredBody>& parts,
                                                            const std::unordered_map<uint32_t, uint32_t>& remap) {
    std::vector<ColoredBody> out;
    for (ColoredBody part : parts) {
        if (part.mergedFrom) part.mergedFrom = remapParts(*part.mergedFrom, remap);
        if (part.body && !part.body->IsEmpty()) {
            manifold::MeshGL64 mesh = part.body->GetMeshGL64();
            for (uint32_t& id : mesh.runOriginalID) {
                auto found = remap.find(id);
                if (found != remap.end()) id = found->second;
            }
            part.body = manifold::Manifold(mesh);
        }
        out.push_back(std::move(part));
    }
    return std::make_shared<const std::vector<ColoredBody>>(std::move(out));
}
} // namespace

void Evaluator::restampCachedIds(std::vector<ColoredBody>& bodies, const CSGNode& hit,
                                 const oscad::ASTNode* producer,
                                 const std::vector<std::pair<uint32_t, uint32_t>>& attribution) {
    // A cache hit hands back the geometry AND the originalIDs of whichever
    // call site first produced it. Those IDs are provenance -- "which node
    // made this" -- not content, so two identical shapes at two call sites
    // came back sharing one identity and selecting either picked both.
    //
    // Each distinct run gets a fresh ID, one per run rather than one per
    // body, so a cached subtree made of several parts stays selectable
    // part by part. Which node a fresh ID points at depends on what the old
    // one stood for:
    //
    //   - the reused node itself (`producer`): two separate pieces of
    //     source wrote the same shape, so this copy belongs to the node
    //     reusing it, not the one that happened to be generated first.
    //   - something deeper inside it -- the cube and sphere inside a module
    //     called twice: both calls really do come from that one line of the
    //     module body, so the old node is the honest answer and re-pointing
    //     it at the call site would collapse every part of the call onto a
    //     single line.
    //
    // Across renders the old IDs predate this render's idToNode, so nothing
    // is known about their structure and everything falls to `node`.
    //
    // ponytail: two subtrees identical down to their transforms still
    // share one attribution, since only the inner node is a cache hit and
    // its producer check keeps the first copy's descendants. They occupy
    // the same space, so there is nothing to select apart.
    //
    // All of the above is the FALLBACK. The entry's `attribution` names the
    // node inside the subtree that made each ID, by its pre-order offset,
    // and the hit's own subtree has the same shape (the key covers every
    // child), so that offset finds the matching node here: its own line
    // and its own call chain, across renders too. Without it a module's
    // parts all became the module call from the second render on, and
    // could no longer be selected apart (BelfrySCAD #1123).
    const oscad::ASTNode& node = *hit.node;
    std::unordered_map<uint32_t, uint32_t> relOf(attribution.begin(), attribution.end());
    auto stamp = [&](uint32_t old, uint32_t fresh) {
        const CSGNode* target = nullptr;
        if (hit.preorder != UINT32_MAX) {
            auto rel = relOf.find(old);
            if (rel != relOf.end() && hit.preorder + rel->second < preorderNodes_.size())
                target = preorderNodes_[hit.preorder + rel->second];
        }
        if (target != nullptr && target->node != nullptr) {
            idToNode[fresh] = target->node;
            idToCallChain[fresh] = target->callChain;
            noteMinted(fresh, target);
            return;
        }
        auto found = idToNode.find(old);
        idToNode[fresh] = (found != idToNode.end() && found->second != producer) ? found->second : &node;
        // Unlike idToNode, this is the call site that reached the geometry
        // NOW: whichever node the cached copy is being reused at is the
        // line the user would be shown, whatever produced the original.
        idToCallChain[fresh] = hit.callChain;
        noteMinted(fresh, &hit);
    };
    for (ColoredBody& cb : bodies) {
        // A 2D body's one ID, restamped by the same rule as a solid's runs.
        if (cb.sectionId) {
            const uint32_t fresh = manifold::Manifold::ReserveIDs(1);
            stamp(*cb.sectionId, fresh);
            idToColor[fresh] = cb.color;
            cb.sectionId = fresh;
        }
        if (!cb.body || cb.body->IsEmpty()) continue;
        // MeshGL64, not MeshGL: the body is rebuilt from this mesh below,
        // and MeshGL is float32. Rounding every vertex made a cache hit a
        // slightly different solid from the same shape built fresh, so
        // difference() { sphere(50); sphere(50); } left a shell of slivers
        // wherever one operand came from the cache -- only in the GUI,
        // which has a cache, never in the CLI. A cube survived because its
        // coordinates are exact in float32.
        manifold::MeshGL64 mesh = cb.body->GetMeshGL64();
        if (mesh.runOriginalID.empty()) continue;
        // The first use of a cached body in a render keeps its IDs: nothing
        // else in this render carries them (ReserveIDs never repeats one),
        // and rebuilding the Manifold just to renumber it was most of what
        // a cache hit cost. Only a second use needs fresh ones.
        const bool reuse = std::none_of(mesh.runOriginalID.begin(), mesh.runOriginalID.end(),
                                        [&](uint32_t id) { return idToNode.count(id) != 0; });
        std::unordered_map<uint32_t, uint32_t> remap;
        // fresh ID -> the colour its triangles carried, multi-colour
        // bodies only; what triColors is rebuilt from below.
        std::unordered_map<uint32_t, std::array<float, 4>> runColor;
        for (size_t run = 0; run < mesh.runOriginalID.size(); ++run) {
            uint32_t& id = mesh.runOriginalID[run];
            auto found = remap.find(id);
            if (found == remap.end()) {
                const uint32_t fresh = reuse ? id : manifold::Manifold::ReserveIDs(1);
                stamp(id, fresh);
                // The colour has to be re-recorded too, or a later merge
                // cannot tell this body's runs apart from uncoloured ones
                // (attachTriColors looks runs up here). Across renders
                // the old ID was minted by an earlier Evaluator and this
                // one's idToColor has never heard of it, so the cached
                // body itself is the record: its own colour, or for a
                // multi-colour merge the colour its triangles carry. This
                // is what made `difference() { color("orange") cube();
                // color("cyan") cylinder(); ... }` lose the cyan on the
                // first re-render after an edit and go flat orange on the
                // next (BelfrySCAD #412) -- every cached operand looked
                // uncoloured, so the merge saw nothing to distinguish.
                auto color = idToColor.find(id);
                if (color != idToColor.end()) {
                    idToColor[fresh] = color->second;
                } else if (cb.triColors && run + 1 < mesh.runIndex.size() &&
                           mesh.runIndex[run] / 3 < cb.triColors->size()) {
                    // ponytail: a run whose triangles carry the default
                    // fallback colour reads back as that explicit colour
                    // rather than "follow the theme"; the tint is the same.
                    idToColor[fresh] = (*cb.triColors)[mesh.runIndex[run] / 3];
                } else {
                    idToColor[fresh] = cb.color;
                }
                if (cb.triColors && run + 1 < mesh.runIndex.size() &&
                    mesh.runIndex[run] / 3 < cb.triColors->size()) {
                    runColor[fresh] = (*cb.triColors)[mesh.runIndex[run] / 3];
                }
                found = remap.emplace(id, fresh).first;
            }
            id = found->second;
        }
        if (reuse) continue;
        cb.body = manifold::Manifold(mesh);
        // The unmerged parts a union() remembered (ColoredBody::mergedFrom)
        // share the merged body's IDs, so the same remap applies to them;
        // a part left on the old IDs would look uncoloured next to it.
        if (cb.mergedFrom) cb.mergedFrom = remapParts(*cb.mergedFrom, remap);
        // Rebuilding a Manifold from a mesh can clean it up (degenerate
        // triangles merged away), and triColors is indexed by triangle, so
        // the old array no longer lines up. The RUNS survive the rebuild,
        // and each run's colour was just recorded, so the array is
        // rebuilt from them rather than dropped -- dropping it turned a
        // fully cached multi-colour difference() flat (BelfrySCAD #412).
        if (cb.triColors && cb.body) {
            const manifold::MeshGL rebuilt = cb.body->GetMeshGL();
            const size_t numTris = rebuilt.triVerts.size() / 3;
            std::vector<std::array<float, 4>> triColors(numTris, cb.color.value_or(kThemeBodyColor));
            for (size_t i = 0; i + 1 < rebuilt.runIndex.size() && i < rebuilt.runOriginalID.size(); ++i) {
                auto it = runColor.find(rebuilt.runOriginalID[i]);
                if (it == runColor.end()) continue;
                const size_t start = rebuilt.runIndex[i] / 3;
                const size_t end = std::min<size_t>(rebuilt.runIndex[i + 1] / 3, numTris);
                for (size_t t = start; t < end; ++t) triColors[t] = it->second;
            }
            cb.triColors = std::move(triColors);
        }
    }
}


void Evaluator::recordRunColors(ColoredBody& b, const std::optional<std::array<float, 4>>& rgba) {
    if (b.sectionId) idToColor[*b.sectionId] = rgba;
    if (!b.body || bodyIsEmpty(b)) return;
    // A body that is still one original knows its own ID without building
    // a mesh -- the common case, and the cheap one.
    const int original = b.body->OriginalID();
    if (original >= 0) {
        idToColor[static_cast<uint32_t>(original)] = rgba;
        return;
    }
    for (uint32_t id : b.body->GetMeshGL().runOriginalID) idToColor[id] = rgba;
}

void Evaluator::noteMinted(uint32_t id, const CSGNode* minter) {
    if (!manifoldCache_ || minter == nullptr) return;
    mintLog_.emplace_back(id, minter);
    idToMinter_[id] = minter;
}

void Evaluator::tagSections(std::vector<ColoredBody>& bodies, const oscad::ASTNode& node,
                            uint32_t callChain) {
    for (ColoredBody& cb : bodies) {
        if (!cb.section || cb.body || cb.sectionId) continue;
        const uint32_t id = manifold::Manifold::ReserveIDs(1);
        idToNode[id] = &node;
        idToColor[id] = cb.color;
        idToCallChain[id] = callChain;
        noteMinted(id, generatingNode_);
        cb.sectionId = id;
    }
}

ColoredBody Evaluator::tagGenerated(manifold::Manifold body, const oscad::ASTNode& node, const Value& colorValue) {
    manifold::MeshGL mesh = body.GetMeshGL();
    std::optional<std::array<float, 4>> color = valueToColor(colorValue);
    if (!measuring()) {
        for (uint32_t originalId : mesh.runOriginalID) {
            idToNode[originalId] = &node;
            idToColor[originalId] = color;
            idToCallChain[originalId] = generateCallChain;
            noteMinted(originalId, generatingNode_);
        }
    }
    ColoredBody cb;
    cb.body = std::move(body);
    cb.color = color;
    return cb;
}

ColoredBody Evaluator::tagDisplayOnly(manifold::MeshGL mesh, const oscad::ASTNode& node, const Value& colorValue) {
    const std::optional<std::array<float, 4>> color = valueToColor(colorValue);

    // A Manifold that failed to build carries no run IDs, so reserve one
    // and describe the whole soup as a single run. ReserveIDs() draws from
    // the same global counter Manifold hands to real bodies, so an ID
    // minted here can never collide with one of theirs.
    const uint32_t originalId = manifold::Manifold::ReserveIDs(1);
    mesh.runOriginalID = {originalId};
    mesh.runIndex = {0, static_cast<uint32_t>(mesh.triVerts.size())};
    if (!measuring()) {
        idToNode[originalId] = &node;
        idToColor[originalId] = color;
        idToCallChain[originalId] = generateCallChain;
        noteMinted(originalId, generatingNode_);
    }

    ColoredBody cb;
    // Left set-but-empty rather than nullopt: consumers dereference
    // cb.body unconditionally, and an empty Manifold is also the honest
    // answer to "what solid is this?" -- there isn't one.
    cb.body = manifold::Manifold();
    cb.color = color;
    cb.rawMesh = std::move(mesh);
    return cb;
}

} // namespace oscadeval
