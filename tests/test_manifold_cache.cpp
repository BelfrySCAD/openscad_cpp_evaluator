#include "openscad_cpp_evaluator/manifold_cache.hpp"

#include "openscad_cpp_evaluator/evaluator.hpp"

#include "test_helpers.hpp"

#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <iterator>
#include <numbers>
#include <set>

using namespace oscadeval;
using namespace oscadeval::test;

// -- cacheKey() / canonValue() ---------------------------------------------

TEST(ManifoldCacheKey, BoolAndNumberParamsProduceDifferentCacheKeys) {
    // Named regression test for the exact collision the reference's own
    // _canon docstring calls out: Python's `False == 0`/`True == 1` (and
    // matching hashes) silently colliding two differently-typed cached
    // values. canonValue() tags bool distinctly from double so this can't
    // happen here -- verified directly at the cache-key level, not just
    // indirectly through geometry output.
    CSGNode a;
    a.kind = "x";
    a.isBuiltin = true;
    a.params["p"] = Value{false};

    CSGNode b;
    b.kind = "x";
    b.isBuiltin = true;
    b.params["p"] = Value{0.0};

    EXPECT_NE(cacheKey(a), cacheKey(b));
}

TEST(ManifoldCacheKey, TwoFontsWithTheSameHandleDoNotShareAKey) {
    // A FontHandle indexes the EVALUATOR's own FontProvider, so the first
    // font any evaluator resolves is handle 0 whatever it is. Two
    // evaluators sharing one ManifoldCache -- two tabs in a GUI -- agreed
    // on "font_handle=0" for entirely different fonts, and the second was
    // served the first one's glyphs. text() puts the SPEC in the params
    // too, so the key tells them apart.
    CSGNode a;
    a.kind = "text";
    a.isBuiltin = true;
    a.params["font_handle"] = Value{0.0};
    a.params["font_spec"] = Value{std::string("Arial:style=Regular")};

    CSGNode b;
    b.kind = "text";
    b.isBuiltin = true;
    b.params["font_handle"] = Value{0.0};          // same handle, different font
    b.params["font_spec"] = Value{std::string("Arial:style=Bold")};

    EXPECT_NE(cacheKey(a), cacheKey(b));
}

TEST(ManifoldCacheKey, IdenticalStructureProducesIdenticalKeyRegardlessOfParamInsertionOrder) {
    CSGNode a;
    a.kind = "cube";
    a.isBuiltin = true;
    a.params["size"] = Value{2.0};
    a.params["center"] = Value{true};

    CSGNode b;
    b.kind = "cube";
    b.isBuiltin = true;
    b.params["center"] = Value{true};
    b.params["size"] = Value{2.0};

    EXPECT_EQ(cacheKey(a), cacheKey(b));
}

TEST(ManifoldCacheKey, DifferentKindOrIsBuiltinChangesTheKey) {
    CSGNode a;
    a.kind = "cube";
    a.isBuiltin = true;
    CSGNode b;
    b.kind = "sphere";
    b.isBuiltin = true;
    CSGNode c;
    c.kind = "cube";
    c.isBuiltin = false;

    EXPECT_NE(cacheKey(a), cacheKey(b));
    EXPECT_NE(cacheKey(a), cacheKey(c));
}

TEST(ManifoldCacheKey, DifferentChildrenChangeTheKey) {
    auto child1 = std::make_unique<CSGNode>();
    child1->kind = "cube";
    child1->isBuiltin = true;
    auto child2 = std::make_unique<CSGNode>();
    child2->kind = "sphere";
    child2->isBuiltin = true;

    CSGNode a;
    a.kind = "union";
    a.isBuiltin = true;
    a.children.push_back(std::move(child1));

    CSGNode b;
    b.kind = "union";
    b.isBuiltin = true;
    b.children.push_back(std::move(child2));

    EXPECT_NE(cacheKey(a), cacheKey(b));
}

// -- rands() taint -----------------------------------------------------

TEST(ManifoldCacheUncacheable, PlainNodeIsCacheable) {
    Evaluated e = evalSrc("cube(5);");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_FALSE(e.tree[0]->uncacheable);
}

TEST(ManifoldCacheUncacheable, RandsInOwnArgumentsTaintsTheNode) {
    Evaluated e = evalSrc("cube(rands(1,10,1)[0]);");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_TRUE(e.tree[0]->uncacheable);
}

TEST(ManifoldCacheUncacheable, TaintPropagatesUpThroughUnion) {
    Evaluated e = evalSrc("union() { cube(rands(1,10,1)[0]); cube(2); }");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_EQ(e.tree[0]->kind, "union");
    EXPECT_TRUE(e.tree[0]->uncacheable);
}

TEST(ManifoldCacheUncacheable, RandsBeforeGeometryInModuleBodyTaintsSplicedSibling) {
    // rands() fires during the module's OWN resolve (the assignment,
    // before any geometry statement runs) rather than inside cube(2)'s
    // own resolve -- this exercises spliceModuleChildren's taint
    // propagation (the "assignment before geometry" case the reference's
    // own comment calls out), not the simpler "taint self-detected inside
    // a child's own resolve" path the previous test covers.
    Evaluated e = evalSrc("module m() { x = rands(1,10,1)[0]; cube(2); } m();");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_EQ(e.tree[0]->kind, "cube");
    EXPECT_TRUE(e.tree[0]->uncacheable);
}

// -- closure taint ---------------------------------------------------------

TEST(ManifoldCacheClosure, PlainNodeHasNoClosureTaint) {
    Evaluated e = evalSrc("cube(5);");
    ASSERT_EQ(e.tree.size(), 1u);
    cacheKey(*e.tree[0]);
    EXPECT_FALSE(e.tree[0]->keyHasClosure);
}

TEST(ManifoldCacheClosure, FunctionLiteralParamTaintsTheNode) {
    Evaluated e = evalSrc(
        "levelset(function (x,y,z) x*x+y*y+z*z-100,"
        "         bounds=[[-15,-15,-15],[15,15,15]], edge=5);");
    ASSERT_EQ(e.tree.size(), 1u);
    cacheKey(*e.tree[0]);
    EXPECT_TRUE(e.tree[0]->keyHasClosure);
}

TEST(ManifoldCacheClosure, TaintPropagatesUpThroughATransform) {
    // The parent's key is built from the child's, so a closure below is
    // just as unusable there.
    Evaluated e = evalSrc(
        "translate([1,0,0]) levelset(function (x,y,z) x*x+y*y+z*z-100,"
        "         bounds=[[-15,-15,-15],[15,15,15]], edge=5);");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_EQ(e.tree[0]->kind, "translate");
    cacheKey(*e.tree[0]);
    EXPECT_TRUE(e.tree[0]->keyHasClosure);
}

// The bug this taint exists for, at full size: both closures come from the
// SAME function literal (so canonValue's "F<pointer>" is byte-identical)
// but capture different `r`. Every other cache-key input matches too, so
// before the taint the second levelset() was served the first one's
// geometry and both spheres came out radius 10.
//
// Deterministic on purpose: one evaluation, one AST, so the two closures
// genuinely share a node address rather than relying on the allocator
// handing back a freed one.
TEST(ManifoldCacheClosure, TwoClosuresOverOneLiteralAreNotServedEachOthersGeometry) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated e = evalSrcWithCache(
        "function mk(r) = function (x,y,z) x*x+y*y+z*z-r*r;\n"
        "levelset(mk(10), bounds=[[-15,-15,-15],[15,15,15]], edge=2);\n"
        "translate([40,0,0])\n"
        "  levelset(mk(5), bounds=[[-15,-15,-15],[15,15,15]], edge=2);\n",
        cache);

    ASSERT_EQ(e.bodies.size(), 2u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    ASSERT_TRUE(e.bodies[1].body.has_value());
    const double volBig = e.bodies[0].body->Volume();
    const double volSmall = e.bodies[1].body->Volume();
    // Coarse sampling, so compare the two against each other rather than
    // against 4/3*pi*r^3: r=10 vs r=5 is an 8x volume ratio.
    EXPECT_GT(volBig, 2.0 * volSmall)
        << "the second closure was served the first one's cached geometry";
}

// -- cache reuse -----------------------------------------------------------

TEST(ManifoldCache, CacheHitSkipsRegeneratingTheSubtree) {
    // generatedNodeCount is the proxy: a hit serves the whole subtree at
    // once, so nothing is generated. (Neither idToNode nor a child's own
    // .bodies can tell any more -- restampCachedIds() populates the former
    // on a hit too, on purpose, and an inner node's bodies are released as
    // soon as its parent has consumed them, hit or miss.)
    const char* src = "translate([1,0,0]) cube(5, center=true);";
    auto cache = std::make_shared<ManifoldCache>();

    Evaluated first = evalSrcWithCache(src, cache);
    ASSERT_EQ(first.tree.size(), 1u);
    ASSERT_EQ(first.tree[0]->children.size(), 1u);
    EXPECT_EQ(first.ev.generatedNodeCount, 2u) << "the translate and the cube really were generated";

    Evaluated second = evalSrcWithCache(src, cache);
    ASSERT_EQ(second.tree.size(), 1u);
    EXPECT_EQ(second.ev.generatedNodeCount, 0u)
        << "a cache hit regenerated the subtree it was supposed to replace";

    ASSERT_EQ(second.bodies.size(), 1u);
    ASSERT_TRUE(second.bodies[0].body.has_value());
    EXPECT_NEAR(second.bodies[0].body->Volume(), 125.0, 1e-9);
}

// Geometry served from the cache must still map back to source. Before
// this, a re-render of an unchanged file was all cache hits against a
// fresh Evaluator, so no ID carried a node and nothing in the viewport
// could be picked at all.
TEST(ManifoldCache, GeometryServedFromAnEarlierEvaluateStillMapsToItsSource) {
    auto cache = std::make_shared<ManifoldCache>();
    evalSrcWithCache("cube(5, center=true);", cache);

    Evaluated second = evalSrcWithCache("cube(5, center=true);", cache);
    ASSERT_EQ(second.bodies.size(), 1u);
    const manifold::MeshGL mesh = second.bodies[0].body->GetMeshGL();
    ASSERT_FALSE(mesh.runOriginalID.empty());
    for (uint32_t id : mesh.runOriginalID) {
        ASSERT_EQ(second.ev.idToNode.count(id), 1u) << "cached geometry has no source node";
        EXPECT_NE(second.ev.idToNode.at(id), nullptr);
    }
}

TEST(ManifoldCache, DifferentParamsAreNotServedEachOthersCachedResult) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated a = evalSrcWithCache("cube(2, center=true);", cache);
    Evaluated b = evalSrcWithCache("cube(2, center=false);", cache);
    manifold::Box boxA = a.bodies[0].body->BoundingBox();
    manifold::Box boxB = b.bodies[0].body->BoundingBox();
    EXPECT_NEAR(boxA.min.x, -1.0, 1e-9);
    EXPECT_NEAR(boxB.min.x, 0.0, 1e-9);
}

TEST(ManifoldCache, UncacheableNodeAlwaysRegeneratesNeverHitsOrPopulatesCache) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated first = evalSrcWithCache("cube(rands(5,5,1)[0]);", cache);
    ASSERT_FALSE(first.ev.idToNode.empty());

    Evaluated second = evalSrcWithCache("cube(rands(5,5,1)[0]);", cache);
    // Tainted -> never a cache hit, so real generate work (and thus
    // tagGenerated()) runs again on the second evaluate too.
    EXPECT_FALSE(second.ev.idToNode.empty());
}

// A cache hit must not hand back the originalIDs of whichever call site
// first produced the geometry. Those IDs are provenance, and sharing them
// made two identical shapes one thing to a UI: selecting either picked
// both. Common in CAD, where arrays of identical parts are the norm.
TEST(ManifoldCache, IdenticalShapesAtDifferentCallSitesGetDistinctOriginalIds) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated e = evalSrcWithCache(
        "translate([0,0,0]) cylinder(h=20,r=4,$fn=32);\n"
        "translate([25,0,0]) cylinder(h=20,r=4,$fn=32);\n", cache);
    ASSERT_EQ(e.bodies.size(), 2u);

    // Held in locals: GetMeshGL() returns by value, so taking begin() and
    // end() from two separate calls walks between unrelated buffers.
    const manifold::MeshGL meshA = e.bodies[0].body->GetMeshGL();
    const manifold::MeshGL meshB = e.bodies[1].body->GetMeshGL();
    const std::set<uint32_t> first(meshA.runOriginalID.begin(), meshA.runOriginalID.end());
    const std::set<uint32_t> second(meshB.runOriginalID.begin(), meshB.runOriginalID.end());
    ASSERT_FALSE(first.empty());
    ASSERT_FALSE(second.empty());
    std::vector<uint32_t> shared;
    std::set_intersection(first.begin(), first.end(), second.begin(), second.end(),
                           std::back_inserter(shared));
    EXPECT_TRUE(shared.empty()) << "the two cylinders share an originalID";

    // Both still resolve to a node, so re-stamping does not lose the
    // mapping selection needs.
    for (uint32_t id : first) EXPECT_EQ(e.ev.idToNode.count(id), 1u);
    for (uint32_t id : second) EXPECT_EQ(e.ev.idToNode.count(id), 1u);

    // ...and to *different* nodes. Distinct IDs alone only separated them
    // in the viewport: inheriting the first call site's node left the
    // editor highlighting one line whichever cylinder was picked.
    for (uint32_t a : first)
        for (uint32_t b : second)
            EXPECT_NE(e.ev.idToNode.at(a), e.ev.idToNode.at(b))
                << "both cylinders point at one source node";
}

// A second render is all hits: the first use keeps its IDs (no rebuild),
// and the second still gets its own.
TEST(ManifoldCache, AFullyCachedRenderStillKeepsIdenticalShapesApart) {
    auto cache = std::make_shared<ManifoldCache>();
    const char* src =
        "translate([0,0,0]) cylinder(h=20,r=4,$fn=32);\n"
        "translate([25,0,0]) cylinder(h=20,r=4,$fn=32);\n";
    Evaluated first = evalSrcWithCache(src, cache);
    Evaluated again = evalSrcWithCache(src, cache);
    ASSERT_EQ(again.bodies.size(), 2u);
    const auto ids = [](const ColoredBody& b) {
        const manifold::MeshGL m = b.body->GetMeshGL();
        return std::set<uint32_t>(m.runOriginalID.begin(), m.runOriginalID.end());
    };
    const std::set<uint32_t> a = ids(again.bodies[0]), b = ids(again.bodies[1]);
    EXPECT_EQ(a, ids(first.bodies[0]));
    for (uint32_t x : a) {
        EXPECT_EQ(b.count(x), 0u) << "the two cylinders share an originalID";
        for (uint32_t y : b) EXPECT_NE(again.ev.idToNode.at(x), again.ev.idToNode.at(y));
    }
}

// The other half of that rule. A cached ID standing for something *inside*
// the reused node keeps its own node: both calls of a module really do
// come from the one body that spells the parts out. Re-pointing those at
// the call site would collapse every part of the call onto a single line
// -- the same defect as above, one level down.
TEST(ManifoldCache, PartsOfAReusedModuleKeepTheirOwnSourceNodes) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated e = evalSrcWithCache(
        "module pair() { cube(2); translate([5,0,0]) sphere(1,$fn=8); }\n"
        "pair();\n"
        "translate([0,20,0]) pair();\n", cache);
    ASSERT_EQ(e.bodies.size(), 4u); // cube, sphere, cube, sphere

    std::vector<const oscad::ASTNode*> nodes;
    for (const ColoredBody& b : e.bodies) {
        const manifold::MeshGL mesh = b.body->GetMeshGL();
        ASSERT_EQ(mesh.runOriginalID.size(), 1u);
        const uint32_t id = mesh.runOriginalID[0];
        ASSERT_EQ(e.ev.idToNode.count(id), 1u);
        nodes.push_back(e.ev.idToNode.at(id));
    }
    EXPECT_NE(nodes[0], nodes[1]) << "cube and sphere are not the same source";
    EXPECT_EQ(nodes[0], nodes[2]) << "the second call's cube lost the cube() that wrote it";
    EXPECT_EQ(nodes[1], nodes[3]) << "the second call's sphere lost the sphere() that wrote it";
}

// Re-stamping is per run, not per body, so a cached subtree made of
// several parts stays selectable part by part rather than collapsing into
// one -- which is what Manifold's own AsOriginal() would have done.
TEST(ManifoldCache, ACachedMultiPartSubtreeKeepsOneIdPerPart) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated e = evalSrcWithCache(
        "module pair() { cube(2); translate([5,0,0]) sphere(1,$fn=8); }\n"
        "pair();\n"
        "translate([0,20,0]) pair();\n", cache);
    ASSERT_EQ(e.bodies.size(), 4u);
    std::set<uint32_t> all;
    for (const ColoredBody& b : e.bodies) {
        const manifold::MeshGL mesh = b.body->GetMeshGL();
        for (uint32_t id : mesh.runOriginalID) all.insert(id);
    }
    EXPECT_EQ(all.size(), 4u) << "parts of the reused subtree share IDs";
}

namespace {
// Distinct RGB triples a body's triangles carry (its flat colour if it has
// no per-triangle colours).
std::set<std::array<float, 3>> distinctColors(const ColoredBody& cb) {
    std::set<std::array<float, 3>> out;
    if (cb.triColors) {
        for (const auto& c : *cb.triColors) out.insert({c[0], c[1], c[2]});
    } else if (cb.color) {
        out.insert({(*cb.color)[0], (*cb.color)[1], (*cb.color)[2]});
    }
    return out;
}
} // namespace

TEST(ManifoldCache, CachedOperandsKeepTheirColoursInALaterMerge) {
    // BelfrySCAD #412: edit one subtrahend's colour and re-render with the
    // cache shared, as the GUI does. The unchanged operands are cache hits
    // and their run colours were never re-recorded, so the merge saw them
    // as uncoloured: first re-render lost the cyan, the next (every
    // operand cached) collapsed to flat orange.
    const std::string a =
        "difference() { color(\"orange\") cube(20, center=true);"
        " color(\"cyan\") cylinder(30, r=8, center=true, $fn=24);"
        " color(\"magenta\") rotate([0,90,0]) cylinder(30, r=8, center=true, $fn=24); }";
    const std::string b = [&] { std::string s = a; s.replace(s.find("magenta"), 7, "green"); return s; }();

    const std::set<std::array<float, 3>> wantB = distinctColors(evalSrc(b).bodies[0]);
    ASSERT_EQ(wantB.size(), 3u);

    auto cache = std::make_shared<ManifoldCache>();
    evalSrcWithCache(a, cache);
    EXPECT_EQ(distinctColors(evalSrcWithCache(b, cache).bodies[0]), wantB) << "first re-render";
    EXPECT_EQ(distinctColors(evalSrcWithCache(b, cache).bodies[0]), wantB) << "fully cached";
    // And a cached multi-colour body merged again keeps every colour.
    Evaluated wrapped = evalSrcWithCache("union() { " + b + " translate([30,0,0]) color(\"red\") cube(5); }", cache);
    std::set<std::array<float, 3>> wantWrapped = wantB;
    wantWrapped.insert({1.0f, 0.0f, 0.0f});
    EXPECT_EQ(distinctColors(wrapped.bodies[0]), wantWrapped);
}

TEST(ManifoldCache, OutputIsIdenticalCacheOnVsCacheOffAcrossBuiltinCategories) {
    const std::vector<std::string> scripts = {
        "cube(3);",
        "sphere(r=2, $fn=24);",
        "union() { cube(2); translate([1,1,1]) cube(2); }",
        "difference() { cube(4, center=true); sphere(r=2, $fn=16); }",
        "hull() { cube(1); translate([4,0,0]) sphere(r=1,$fn=16); }",
        "linear_extrude(height=3) circle(2, $fn=16);",
        "roof() square(4, center=true);",
        "text(\"Hi\", size=8, $fn=16);",
    };
    for (const std::string& script : scripts) {
        Evaluated withoutCache = evalSrc(script);
        auto cache = std::make_shared<ManifoldCache>();
        Evaluated withCache = evalSrcWithCache(script, cache);

        ASSERT_EQ(withoutCache.bodies.size(), withCache.bodies.size()) << script;
        for (size_t i = 0; i < withoutCache.bodies.size(); ++i) {
            const ColoredBody& a = withoutCache.bodies[i];
            const ColoredBody& b = withCache.bodies[i];
            ASSERT_EQ(a.body.has_value(), b.body.has_value()) << script;
            ASSERT_EQ(a.section.has_value(), b.section.has_value()) << script;
            if (a.body) {
                EXPECT_NEAR(a.body->Volume(), b.body->Volume(), 1e-6) << script;
                manifold::Box boxA = a.body->BoundingBox(), boxB = b.body->BoundingBox();
                EXPECT_NEAR(boxA.min.x, boxB.min.x, 1e-6) << script;
                EXPECT_NEAR(boxA.max.x, boxB.max.x, 1e-6) << script;
            }
            if (a.section) {
                EXPECT_NEAR(a.section->Area(), b.section->Area(), 1e-6) << script;
            }
        }
    }
}

TEST(ManifoldCache, ClearRemovesEntriesForcingRegeneration) {
    auto cache = std::make_shared<ManifoldCache>();
    Evaluated first = evalSrcWithCache("cube(5);", cache);
    ASSERT_FALSE(first.ev.idToNode.empty());
    cache->clear();
    Evaluated second = evalSrcWithCache("cube(5);", cache);
    EXPECT_FALSE(second.ev.idToNode.empty()); // no longer a cache hit after clear()
}

// An open polyhedron warns every time it is drawn, not only the first time.
// A cache hit runs no GenerateFn, so before warnings were stored in the entry
// the second render of unchanged source went silent and a permanently-broken
// mesh looked intermittent -- BelfrySCAD issue #521, where the author lost an
// afternoon to it and could not find the "sometimes" in their own code.
TEST(ManifoldCache, AHitReplaysTheWarningsGeneratingItRaised) {
    // A cube missing one face: five quads, so the mesh has boundary edges.
    const std::string src = R"(
        polyhedron(
          points=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                  [-1,-1, 1],[1,-1, 1],[1,1, 1],[-1,1, 1]],
          faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3]]);
    )";
    auto cache = std::make_shared<ManifoldCache>();
    auto countWarnings = [&] {
        int n = 0;
        evalSrcWithCache(src, cache, [&](const std::string& line) {
            if (line.find("mesh is not closed") != std::string::npos) ++n;
        });
        return n;
    };
    EXPECT_EQ(countWarnings(), 1) << "cold cache: the generate pass runs and warns";
    EXPECT_EQ(countWarnings(), 1) << "cache hit must replay, not swallow";
    EXPECT_EQ(countWarnings(), 1) << "and keep replaying";
    cache->clear();
    EXPECT_EQ(countWarnings(), 1) << "after clear, generated afresh";
}

// The replay must survive a hit ABOVE the node that warned: a parent entry
// skips its whole subtree, so it has to carry what the subtree said.
TEST(ManifoldCache, AHitOnAnAncestorStillReplaysADescendantsWarning) {
    const std::string src = R"(
        translate([1,0,0]) polyhedron(
          points=[[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                  [-1,-1, 1],[1,-1, 1],[1,1, 1],[-1,1, 1]],
          faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3]]);
    )";
    auto cache = std::make_shared<ManifoldCache>();
    auto countWarnings = [&] {
        int n = 0;
        evalSrcWithCache(src, cache, [&](const std::string& line) {
            if (line.find("mesh is not closed") != std::string::npos) ++n;
        });
        return n;
    };
    EXPECT_EQ(countWarnings(), 1);
    EXPECT_EQ(countWarnings(), 1) << "the translate() hit must replay its child's warning";
}

// A clean script stays clean: replay must not invent warnings, and a hit on
// a node that said nothing must say nothing.
TEST(ManifoldCache, AHitOnAQuietSubtreeStaysQuiet) {
    auto cache = std::make_shared<ManifoldCache>();
    auto countLines = [&] {
        int n = 0;
        evalSrcWithCache("difference() { cube(10, center=true); sphere(6); }", cache,
                         [&](const std::string&) { ++n; });
        return n;
    };
    EXPECT_EQ(countLines(), 0);
    EXPECT_EQ(countLines(), 0);
}

// A cache hit used to come back rebuilt through float32 (MeshGL), so the
// second of two identical spheres was a slightly different solid from the
// first and difference() left a shell of slivers -- in the GUI only, since
// the CLI has no cache. A cube hid it: its coordinates are exact in float.
// Covers the hit within one render, across renders, and the keep-minuend
// path, which rebuilt its parts the same way.
TEST(ManifoldCache, AHitIsTheSameSolidNotAFloatRoundedCopy) {
    const std::string srcs[] = {
        "difference() { sphere(d=100, $fn=16); sphere(d=100, $fn=16); }",
        "difference() { sphere(d=100, style=\"octa\", $fn=16); sphere(d=100, style=\"octa\", $fn=16); }",
        "difference() { rotate([10, 20, 30]) cylinder(h=7.3, r=3.1); rotate([10, 20, 30]) cylinder(h=7.3, r=3.1); }",
    };
    for (const std::string& src : srcs) {
        auto cache = std::make_shared<ManifoldCache>();
        for (int render = 0; render < 2; ++render) {
            Evaluated e = evalSrcWithCache(src, cache);
            for (const ColoredBody& b : e.bodies) {
                EXPECT_TRUE(!b.body || b.body->IsEmpty()) << src << " render " << render;
            }
        }
    }
}

namespace {
// The source line of each part of each drawn body, by its originalID.
std::vector<int> sourceLines(const Evaluated& e) {
    std::vector<int> lines;
    const auto add = [&](uint32_t id) {
        auto node = e.ev.idToNode.find(id);
        lines.push_back(node == e.ev.idToNode.end() ? -1 : node->second->position().line);
    };
    for (const ColoredBody& b : e.bodies) {
        if (b.section) add(b.sectionId.value_or(0));
        else for (uint32_t id : b.body->GetMeshGL().runOriginalID) add(id);
    }
    return lines;
}
} // namespace

// What a render() expression measures is stored for the drawing to use, so
// it must be stored as if it were drawn: which node made each part, and the
// colours of a merge. It was stored without, and the first use of it became
// the source of every other.
TEST(ManifoldCache, ShapesFirstBuiltByARenderExpressionMapToTheirOwnLines) {
    const std::string srcs[] = {
        "x = render() { sphere(5); };\nsphere(5);\ntranslate([20,0,0])\nsphere(5);\n",
        "sphere(5);\ntranslate([20,0,0])\nsphere(5);\nx = render() { sphere(5); };\n",
        "sphere(5);\ntranslate([20,0,0])\nsphere(5);\necho(render() { sphere(5); }.volume);\n",
        // The parts of one shape, and the same part twice in it.
        "module m() { union() {\ncube(2);\ntranslate([9,0,0])\nsphere(1);\ntranslate([20,0,0])\nsphere(1);\n} }\n"
        "x = render_module(\"m\");\nm();\ntranslate([0,9,0]) m();\n",
        "x = render() { square(5); };\nsquare(5);\ntranslate([20,0,0])\nsquare(5);\n",
    };
    for (const std::string& src : srcs) {
        const std::vector<int> want = sourceLines(evalSrc(src));
        auto cache = std::make_shared<ManifoldCache>();
        for (int run = 0; run < 3; ++run)
            EXPECT_EQ(sourceLines(evalSrcWithCache(src, cache)), want) << src << "run " << run;
    }
}

TEST(ManifoldCache, AMergeFirstBuiltByARenderExpressionKeepsItsColours) {
    const std::string shape = "difference() { color(\"red\") cube(10); color(\"blue\") sphere(5); }";
    for (const std::string& src : {"x = render() { " + shape + " };\n" + shape,
                                   std::string("x = render() { difference() { cube(10); sphere(5); } };\n"
                                               "difference() { cube(10); sphere(5); }")}) {
        const Evaluated plain = evalSrc(src);
        const Evaluated cached = evalSrcWithCache(src, std::make_shared<ManifoldCache>());
        ASSERT_EQ(distinctColors(plain.bodies.at(0)).size(), 2u);
        EXPECT_EQ(distinctColors(cached.bodies.at(0)), distinctColors(plain.bodies.at(0))) << src;
    }
}

// A pause in the debugger builds what there is so far, into the same cache.
TEST(ManifoldCache, ShapesFirstBuiltAtADebuggerPauseMapToTheirOwnLines) {
    const std::string src = "sphere(5);\ntranslate([20,0,0])\nsphere(5);\ncube(1);\n";
    auto cache = std::make_shared<ManifoldCache>();
    Evaluator* paused = nullptr;
    DebugHooks hooks;
    hooks.debugHook = [&](int line, int, bool, bool, const std::string&, const std::vector<CallStackFrame>&,
                           const DebugFramesFn&) {
        if (line == 2) paused->generatePartialTree(); // the first sphere
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, cache, hooks);
    paused = &ev;
    auto ast = parseSrc(src);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.resolveTree(ast, ctx);
    EXPECT_EQ(sourceLines(evalSrcWithCache(src, cache)), sourceLines(evalSrc(src)));
}
