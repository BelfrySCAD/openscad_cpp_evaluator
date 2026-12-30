#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/colored_body.hpp"
#include "openscad_cpp_evaluator/export.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <gtest/gtest.h>
#include <set>

using namespace oscadeval;
using namespace oscadeval::test;

// -- difference / intersection -------------------------------------------

TEST(Difference, SubtractsInnerCubeVolume) {
    // Outer [0,2]^3 (vol 8) minus an inner cube fully inside it, [0.5,1.5]^3
    // (vol 1) -> 7.
    Evaluated e = evalSrc("difference() { cube(2); translate([0.5,0.5,0.5]) cube(1); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 7.0, 1e-6);
}

TEST(Difference, MultipleBodiesInFirstStatementFormOnePositiveOperand) {
    // Two disjoint cubes as the FIRST statement's combined bodies (unioned
    // together, vol 16) minus a third cube overlapping only the first one
    // by 1 -- a flat (non-grouped) evaluation would instead treat the
    // second cube as a subtractor of the first, giving the wrong volume.
    Evaluated e = evalSrc("difference() {"
                          "  union() { cube(2); translate([10,0,0]) cube(2); }"
                          "  translate([1,0,0]) cube(2);"
                          "}");
    ASSERT_EQ(e.bodies.size(), 1u);
    // 16 - overlap(1*2*2=4) = 12
    EXPECT_NEAR(e.bodies[0].body->Volume(), 12.0, 1e-6);
}

TEST(Intersection, KeepsOnlyOverlappingVolume) {
    Evaluated e = evalSrc("intersection() { cube(2); translate([1,1,1]) cube(2); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1.0, 1e-6);
}

TEST(Intersection, ADisabledStatementIsNotAnOperandAtAll) {
    // `*cube(1)` produces no CSGNode, so it is not an operand -- the
    // intersection has one child and returns it. This used to assert an
    // EMPTY result on the reasoning that a statement contributing no bodies
    // is "intersection with nothing"; checking against OpenSCAD showed that
    // is wrong (it gives volume 8, the cube(2)), and the same mistake is
    // what made BOSL2's hirth() render nothing at all: its geometry is
    // `intersection(){ ...; if (crop) tube(...); }` and crop defaults false.
    Evaluated e = evalSrc("intersection() { cube(2); *cube(1); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-6);
}

TEST(Intersection, AnUntakenIfIsNotAnOperandEither) {
    // The reported case, reduced. Verified against OpenSCAD: volume 1000.
    Evaluated e = evalSrc("intersection() { cube(10); if (false) sphere(6); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0, 1e-6);
}

TEST(Intersection, EmptyStatementsFollowTheReferenceExactly) {
    // Every row checked against OpenSCAD, not reasoned about. The rule that
    // falls out: a module instantiation or a loop builds a node whatever it
    // contains, so an empty one is an empty operand and annihilates; an
    // `if` with no branch taken, a bare block and a `*`-disabled statement
    // build no node at all and are not operands. An `if` that takes a
    // branch is one, whatever the branch draws.
    struct Case { const char* stmt; bool keepsTheCube; };
    const Case cases[] = {
        {"if (false) sphere(6);",            true},
        {"if (true) { }",                    false},
        {"if (true) if (false) sphere(6);",  false},
        {"if (true) { x = 1; }",             false},
        {"if (false) sphere(6); else { }",   false},
        {"if (false) sphere(6); else if (false) sphere(6);", false},
        {"{ if (false) sphere(6); }",        true},
        {"{ }",                              true},
        {"*cube(1);",                        true},
        {"for (i = [1:0]) sphere(6);",       false},
        {"union() { }",                      false},
        {"group() { }",                      false},
        {"let(x = 1) { }",                   false},
        {"#union() { }",                     false},
    };
    // Each at top level and inside a module body.
    for (const char* wrap : {"%s", "module w() { %s } w();"})
    for (const Case& c : cases) {
        const std::string inner =
            std::string("intersection() { cube(10, center=true); ") + c.stmt + " }";
        std::string src = wrap;
        src.replace(src.find("%s"), 2, inner);
        Evaluated e = evalSrc(src);
        if (c.keepsTheCube) {
            ASSERT_EQ(e.bodies.size(), 1u) << src;
            EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0, 1e-6) << src;
        } else {
            const bool anyVolume = std::any_of(
                e.bodies.begin(), e.bodies.end(),
                [](const ColoredBody& b) { return b.body && !b.body->IsEmpty(); });
            EXPECT_FALSE(anyVolume) << src;
        }
    }
}

TEST(Intersection, BOSL2PartitionShowsOnlyTheHalfItsChildDraws) {
    // partition()'s own shape: `intersection() { if ($children>0)
    // children(); mask }`, once per half. A child drawing nothing for one
    // half must empty that half, not leave its mask behind -- which is what
    // `partition() if ($idx==0) cylinder(...)` drew. Verified against
    // OpenSCAD: only the cube's own volume.
    Evaluated e = evalSrc(
        "module m() { intersection() { if ($children > 0) children(); cube(10); } }"
        "m() if (false) sphere(5);");
    const bool anyVolume = std::any_of(
        e.bodies.begin(), e.bodies.end(),
        [](const ColoredBody& b) { return b.body && !b.body->IsEmpty(); });
    EXPECT_FALSE(anyVolume);
}

TEST(Intersection, AnEmptyUserModuleIsStillAnOperand) {
    // The reference builds a node for a module instantiation whatever the
    // module's body does, so calling one that draws nothing empties the
    // intersection. Verified against OpenSCAD (writes no STL).
    Evaluated e = evalSrc("module m() { } intersection() { cube(10); m(); }");
    const bool anyVolume = std::any_of(
        e.bodies.begin(), e.bodies.end(),
        [](const ColoredBody& b) { return b.body && !b.body->IsEmpty(); });
    EXPECT_FALSE(anyVolume);
}

TEST(Intersection, AnEmptyForLoopIsStillAnOperand) {
    // The one empty statement that DOES annihilate: the reference builds a
    // group node for a for-loop however many times it iterates, so an empty
    // one is an empty operand. Verified against OpenSCAD, which writes no
    // STL at all for this.
    Evaluated e = evalSrc("intersection() { cube(10); for (i = [1:0]) sphere(6); }");
    EXPECT_TRUE(e.bodies.empty());
}

TEST(Union, NoChildrenIsEmpty) {
    Evaluated e = evalSrc("union();");
    EXPECT_TRUE(e.bodies.empty());
}

TEST(Union, SingleChildPassesThroughUnchanged) {
    Evaluated e = evalSrc("union() { cube(2); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-6);
}

TEST(Union, MultipleBodiesInFirstStatementAllSurvive) {
    // Same "a statement can itself contribute multiple bodies" shape as
    // Difference's own regression test above, but for union() -- both
    // disjoint cubes from the first statement's own union() must appear in
    // the outer union's result, not just the first one.
    Evaluated e = evalSrc("union() {"
                          "  union() { cube(2); translate([10,0,0]) cube(2); }"
                          "  translate([1,0,0]) cube(2);"
                          "}");
    ASSERT_EQ(e.bodies.size(), 1u);
    // [0,2]+[1,3] unioned = [0,3] (vol 3*2*2=12), plus disjoint [10,12] (vol 8) -> 20.
    EXPECT_NEAR(e.bodies[0].body->Volume(), 20.0, 1e-6);
}

TEST(Intersection, ADisabledFirstStatementLetsTheNextOneLead) {
    // Verified against OpenSCAD: volume 8, not empty.
    Evaluated e = evalSrc("intersection() { *cube(10); cube(2); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-6);
}

TEST(Difference, ADisabledFirstStatementLetsTheNextOneBecomeTheBase) {
    // Verified against OpenSCAD: volume 8 -- cube(2) becomes the base
    // rather than the difference collapsing to nothing.
    Evaluated e = evalSrc("difference() { *cube(10); cube(2); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-6);
}

TEST(Difference, EmptySubtractorLeavesBaseUnchanged) {
    Evaluated e = evalSrc("difference() { cube(4); *cube(10); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 64.0, 1e-6);
}

TEST(Union, OneInvalidOperandDoesNotDiscardValidSiblings) {
    // Regression: Manifold's own `+` propagates a non-NoError Status()
    // (e.g. NonFiniteVertex, from a degenerate NaN-vertex polyhedron here --
    // in the wild, from an accumulated transform deep in an unrelated
    // ancestor's own positioning math) onto the WHOLE combined result
    // instead of treating the bad operand as a no-op contributor. Before
    // filtering invalid operands out in generateCsg, a single bad part
    // anywhere in a many-operand union() silently discarded every valid
    // sibling too -- found via a real user project (snappy-reprap) where
    // this zeroed out an entire ~65-part extruder assembly with no warning.
    Evaluated e = evalSrc("union() {"
                          "  polyhedron(points=[[0,0,0],[2,0,0],[0,2,0],[0/0,0,2]],"
                          "             faces=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);"
                          "  translate([10,0,0]) cube(2);"
                          "}");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-6); // just the valid cube -- the NaN polyhedron is dropped, not fatal
}

// -- 2D-native boolean CSG (union/difference/intersection applied directly
// to 2D children, not mediated through linear_extrude()) -----------------

TEST(TwoDeeBoolean, UnionOfTwoOverlappingCircles) {
    Evaluated e = evalSrc("union() { circle(2, $fn=64); translate([1,0]) circle(2, $fn=64); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const double singleCircle = 3.14159265358979 * 2.0 * 2.0;
    // Union of two overlapping same-size circles is strictly less than the
    // sum of their areas but strictly more than either alone.
    EXPECT_GT(e.bodies[0].section->Area(), singleCircle);
    EXPECT_LT(e.bodies[0].section->Area(), singleCircle * 2.0);
}

TEST(TwoDeeBoolean, DifferenceSubtractsCircleFromSquare) {
    // square(4, center=true) spans [-2,2]^2; circle(r=1) at the origin is
    // fully inside it, so the whole disc is removed.
    Evaluated e = evalSrc("difference() { square(4, center=true); circle(1, $fn=64); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const double circleArea = 3.14159265358979 * 1.0 * 1.0;
    EXPECT_NEAR(e.bodies[0].section->Area(), 16.0 - circleArea, 0.05);
}

TEST(TwoDeeBoolean, IntersectionOfSquareAndCircle) {
    // square(4, center=true) spans [-2,2]^2; a circle(r=2) at the origin is
    // fully inside it too, so the intersection is the whole disc.
    Evaluated e = evalSrc("intersection() { square(4, center=true); circle(2, $fn=64); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const double circleArea = 3.14159265358979 * 2.0 * 2.0;
    EXPECT_NEAR(e.bodies[0].section->Area(), circleArea, 0.05);
}

TEST(TwoDeeBoolean, ResultCanBeExtrudedAfterward) {
    Evaluated e = evalSrc("linear_extrude(height=3) union() { circle(2, $fn=32); translate([1,0]) circle(2, $fn=32); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    manifold::Box bbox = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bbox.max.z - bbox.min.z, 3.0, 1e-6);
}

// -- modifiers (#/%/!/*) --------------------------------------------------

TEST(Modifiers, DisableProducesNoGeometryAndNoCsgNode) {
    Evaluated e = evalSrc("*cube(1); cube(2);");
    ASSERT_EQ(e.tree.size(), 1u); // only cube(2) got a tree node at all
    EXPECT_EQ(e.tree[0]->kind, "cube");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-9); // cube(2)
}

TEST(Modifiers, HighlightTagsRoleButKeepsGeometry) {
    Evaluated e = evalSrc("#cube(2);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(e.bodies[0].role, BodyRole::Highlight);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-9);
}

TEST(Modifiers, BackgroundIsExcludedFromBooleanMergeButStillReturned) {
    Evaluated e = evalSrc("difference() { cube(2); %translate([0.5,0.5,0.5]) cube(1); }");
    ASSERT_EQ(e.bodies.size(), 2u);
    const bool hasUnalteredCube =
        std::any_of(e.bodies.begin(), e.bodies.end(),
                    [](const ColoredBody& b) { return b.role == BodyRole::Normal && std::abs(b.body->Volume() - 8.0) < 1e-6; });
    const bool hasBackground = std::any_of(e.bodies.begin(), e.bodies.end(),
                                            [](const ColoredBody& b) { return b.role == BodyRole::Background; });
    EXPECT_TRUE(hasUnalteredCube); // the %-tagged cube never subtracted -- difference() saw an empty positive-op group
    EXPECT_TRUE(hasBackground);
}

TEST(Modifiers, TopLevelShowOnlyLeavesNothingButItsOwnSubtree) {
    Evaluated e = evaluateSrc("!cube(1); cube(2); #cube(3);");
    // `!` makes its subtree the whole model, so both siblings go -- the
    // highlighted one included. This test previously expected cube(3) to
    // survive on the strength of its role; the reference implementation
    // renders only cube(1) here (checked against 2021.01).
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(e.bodies[0].role, BodyRole::ShowOnly);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1.0, 1e-9);
}

// The reason a body-role filter could not do this: by the time a body is
// tagged, every operation wrapped around it has already been applied.
TEST(Modifiers, ShowOnlyDiscardsTheOperationsWrappedAroundIt) {
    Evaluated moved = evaluateSrc("translate([50,0,0]) !cube(5);");
    ASSERT_EQ(moved.bodies.size(), 1u);
    const manifold::Box box = moved.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.min.x, 0.0, 1e-9) << "the translate is an ancestor, so it does not apply";
    EXPECT_NEAR(box.max.x, 5.0, 1e-9);
}

// The case that prompted this: an extrude is an ancestor like any other,
// so what is left is the 2D circle rather than the cylinder.
TEST(Modifiers, ShowOnlyInsideAnExtrudeLeavesTheProfile) {
    Evaluated e = evaluateSrc("linear_extrude(height=10) !circle(10);");
    ASSERT_EQ(e.bodies.size(), 1u);
    // What survives is 2D: a section, not a solid. Extruding it is what
    // the discarded ancestor would have done.
    ASSERT_TRUE(e.bodies[0].section.has_value()) << "extruded into a solid";
    const manifold::Rect bounds = e.bodies[0].section->Bounds();
    EXPECT_NEAR(bounds.max.x, 10.0, 0.1);
    EXPECT_NEAR(bounds.min.x, -10.0, 0.1);
}

TEST(Modifiers, MoreThanOneShowOnlyTakesTheFirstAndWarns) {
    std::vector<std::string> echoed;
    Evaluated e = evaluateSrc("translate([50,0,0]) !cube(5);\n!sphere(3);",
                              [&echoed](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box box = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.max.x, 5.0, 1e-9) << "the cube, not the sphere";
    EXPECT_TRUE(std::any_of(echoed.begin(), echoed.end(), [](const std::string& m) {
        return m.find("More than one Root Modifier") != std::string::npos;
    })) << "no warning in: " << (echoed.empty() ? "(nothing)" : echoed.front());
}

// BelfrySCAD #912: a `#` operand inside a `!` subtree. The cut still
// happens, and the operand's drawing-only copy stays a HighlightGhost --
// stamped ShowOnly, it was drawn as solid, standing out of the part.
TEST(Modifiers, ShowOnlyKeepsAHighlightedOperandsGhost) {
    Evaluated e = evaluateSrc(
        "module M() difference() { cube(10); translate([5,5,-5]) #cylinder(h=20, r=2, $fn=16); }\n"
        "!M();");
    ASSERT_EQ(e.bodies.size(), 2u);
    const auto solid = std::find_if(e.bodies.begin(), e.bodies.end(),
                                    [](const ColoredBody& b) { return b.role == BodyRole::ShowOnly; });
    const auto ghost = std::find_if(e.bodies.begin(), e.bodies.end(),
                                    [](const ColoredBody& b) { return b.role == BodyRole::HighlightGhost; });
    ASSERT_NE(solid, e.bodies.end());
    ASSERT_NE(ghost, e.bodies.end());
    EXPECT_LT(solid->body->Volume(), 1000.0 - 40.0) << "the cylinder was not cut away";
}

// As in OpenSCAD: inside the `!`, `%` and `#` keep their looks; outside it,
// nothing survives.
TEST(Modifiers, ShowOnlyKeepsBackgroundAndHighlightInsideIt) {
    Evaluated e = evaluateSrc(
        "!union() { cube(10); %translate([15,0,0]) cube(10); #translate([0,15,0]) cube(10); }\n"
        "translate([-20,0,0]) cube(5);");
    std::vector<BodyRole> roles;
    for (const ColoredBody& b : e.bodies) roles.push_back(b.role);
    EXPECT_EQ(std::count(roles.begin(), roles.end(), BodyRole::Background), 1);
    // A `#` union operand is merged into the solid and drawn by its red copy.
    EXPECT_EQ(std::count(roles.begin(), roles.end(), BodyRole::HighlightGhost), 1);
    EXPECT_EQ(std::count(roles.begin(), roles.end(), BodyRole::ShowOnly), 1);
    EXPECT_EQ(e.bodies.size(), 3u) << "the cube outside the ! survived";
}

TEST(Modifiers, NoShowOnlyMeansAllRolesPassThrough) {
    Evaluated e = evaluateSrc("%cube(1); cube(2);");
    EXPECT_EQ(e.bodies.size(), 2u);
}

// -- polyhedron face triangulation ---------------------------------------

// An L-shaped prism: its top and bottom are 6-gons with one reflex corner.
// Fan-triangulating a concave face lays triangles outside the polygon and
// winds some of them inside out, so the solid comes out the wrong size --
// which is how BOSL2's nurbs_sheet() end caps ended up covering 281% of
// their own area with 15 of 32 triangles reversed.
// A U: vertex 0 cannot see the far arm, so a fan anchored there lays
// triangles across the notch, outside the solid. (An L is not enough on
// its own -- it happens to be star-shaped from its first vertex, so even
// a fan triangulates it correctly, which is why the volume check below
// needs this shape too.)
static const char* kUPrism = R"(
pts = [[0,0],[3,0],[3,3],[2,3],[2,1],[1,1],[1,3],[0,3]];
polyhedron(
  points = concat([for (p=pts) [p[0],p[1],0]], [for (p=pts) [p[0],p[1],1]]),
  faces = concat(
    [[for (i=[0:len(pts)-1]) i]],
    [[for (i=[len(pts)-1:-1:0]) i+len(pts)]],
    [for (i=[0:len(pts)-1]) [i, i+len(pts), (i+1)%len(pts)+len(pts), (i+1)%len(pts)]]
  )
);
)";

static const char* kLPrism = R"(
polyhedron(
    points = [
        [0,0,0], [2,0,0], [2,1,0], [1,1,0], [1,2,0], [0,2,0],
        [0,0,1], [2,0,1], [2,1,1], [1,1,1], [1,2,1], [0,2,1]
    ],
    faces = [
        [0,1,2,3,4,5],
        [11,10,9,8,7,6],
        [0,6,7,1], [1,7,8,2], [2,8,9,3],
        [3,9,10,4], [4,10,11,5], [5,11,6,0]
    ]
);
)";

TEST(PolyhedronFaces, AConcaveFaceGivesTheRightVolume) {
    Evaluated e = evaluateSrc(kLPrism);
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    // The L is 3 square units, extruded 1 high.
    EXPECT_NEAR(e.bodies[0].body->Volume(), 3.0, 1e-9);
}

TEST(PolyhedronFaces, AConcaveFaceGivesTheRightSurfaceArea) {
    Evaluated e = evaluateSrc(kLPrism);
    ASSERT_EQ(e.bodies.size(), 1u);
    // 2 x 3 for the ends, plus a perimeter of 8 x height 1.
    EXPECT_NEAR(e.bodies[0].body->SurfaceArea(), 14.0, 1e-9);
}

TEST(PolyhedronFaces, EachFaceBecomesExactlyNMinusTwoTriangles) {
    Evaluated e = evaluateSrc(kLPrism);
    ASSERT_EQ(e.bodies.size(), 1u);
    // Two 6-gons (4 each) and six quads (2 each).
    const manifold::MeshGL mesh = e.bodies[0].body->GetMeshGL();
    EXPECT_EQ(mesh.triVerts.size() / 3, 4u + 4u + 6u * 2u);
}

// A convex face has to keep working, and a triangle must not be disturbed.
TEST(PolyhedronFaces, AFaceWithAnUnseeableCornerGivesTheRightVolume) {
    Evaluated e = evaluateSrc(kUPrism);
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    // 3x3 less the 1x2 notch, one unit high.
    EXPECT_NEAR(e.bodies[0].body->Volume(), 7.0, 1e-9);
    // Two ends of 7, plus a 16-long perimeter one unit high.
    EXPECT_NEAR(e.bodies[0].body->SurfaceArea(), 30.0, 1e-9);
}

TEST(PolyhedronFaces, AConvexFaceIsUnchanged) {
    Evaluated e = evaluateSrc("cube(2);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-9);
    EXPECT_NEAR(e.bodies[0].body->SurfaceArea(), 24.0, 1e-9);
}

TEST(PolyhedronFaces, ADegenerateFaceDoesNotThrowOrHang) {
    // All points collinear: no plane to project onto. It must fall through
    // rather than spin in the ear-clipping loop.
    Evaluated e = evaluateSrc(R"(
        polyhedron(points=[[0,0,0],[1,0,0],[2,0,0],[0,0,1]],
                   faces=[[0,1,2],[0,2,3],[0,3,1],[1,3,2]]);
    )");
    EXPECT_EQ(e.bodies.size(), 1u);
}

TEST(PolyhedronFaces, FacesTooLargeForSinglePrecisionAreSplit) {
    // libtess2 works in floats: at 1e39 it was given infinities and crashed,
    // and at 1e25 its products overflow.
    for (const char* s : {"1e10", "1e25", "1e39", "1e150"}) {
        std::vector<std::string> said;
        evalSrc(std::string("s = ") + s + ";" + R"(
            L = [[0,0],[2,0],[2,1],[1,1],[1,2],[0,2]];
            r = render() { polyhedron([for (z=[0,1], p=L) [p.x, p.y, z] * s],
                [[0,1,2,3,4,5], [11,10,9,8,7,6], for (i=[0:5]) let(j=(i+1)%6) [i, i+6, j+6, j]]); };
            echo(r.genus, r.dim, len(r.faces), abs(r.boundingbox[1].x / s - 2) < 1e-9);)",
                [&](const std::string& m) { said.push_back(m); });
        ASSERT_EQ(said.size(), 1u) << s;
        EXPECT_EQ(said[0], "ECHO: 0, 3, 20, true") << s;
    }
}

TEST(PolyhedronFaces, AFaceAFewFloatStepsWideIsDrawn) {
    // Between 4 and the float below it: the sweep's margin rounded away, and
    // it ran past its own sentinel and crashed.
    Evaluated e = evalSrc(R"(
        p = [[4-pow(2,-22),4,0],[8,4,0],[8,4-pow(2,-22),0],[0,4,0],[2,3,5]];
        polyhedron(p, [[3,2,1,0],[4,0,1],[4,1,2],[4,2,3],[4,3,0]]);
    )");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_FALSE(e.bodies[0].isDisplayOnly());
    EXPECT_EQ(e.bodies[0].body->NumTri(), 6u);
}

TEST(PolyhedronFaces, AThinFaceFarFromTheOriginKeepsItsSide) {
    // Tetrahedra with one edge split into a face 1e-12 wide, which libtess2
    // cannot cover. Rounding at 1e4 gave the ear clipper a normal of its own
    // making, and the face came out backwards. |det| / 6, as OpenSCAD has it.
    const std::string solid =
        "module v(o,A,B,C,d,e,w) let(m = o + A/2)"
        " polyhedron([o,m+w*d,o+A,m+w*e,o+B,o+C], [[4,2,3,0],[5,0,1,2],[3,2,1,0],[5,4,0],[4,5,2]]);";
    for (const auto& [args, want] : {
             std::pair{"[1e4+12,1e4-18,1e4+4], [-8,2,-14], [-8,16,6], [16,-8,10], [2,0,-1], [1,0,-3], pow(2,-36)", 1376.0 / 6},
             {"[1e4+11,1e4+14,1e4-5], [-16,-18,-16], [-12,-10,-10], [14,-8,-4], [1,1,3], [-1,-1,-1], pow(2,-40)", 248.0 / 6},
             {"[1e3,1e3,1e3], [14,6,2], [0,20,0], [0,0,20], [0,-1,0], [0,0,1], pow(2,-40)", 5600.0 / 6}}) {
        Evaluated e = evalSrc(solid + "v(" + args + ");");
        ASSERT_EQ(e.bodies.size(), 1u);
        ASSERT_FALSE(e.bodies[0].isDisplayOnly()) << args;
        EXPECT_NEAR(e.bodies[0].body->Volume(), want, 1e-6) << args;
    }
}

// -- 2D minkowski ---------------------------------------------------------

// minkowski() used to drop 2D sections on the floor, silently: this
// produced no geometry at all where the reference produces the rounded
// square asked for. Manifold has no 2D Minkowski, so it is built from
// convex pieces and hulls -- see minkowski2d().
TEST(Minkowski2D, RoundsAConvexOutline) {
    Evaluated e = evaluateSrc(
        "linear_extrude(6) minkowski() { square([30,20], center=true); circle(4, $fn=24); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    // A 30x20 rectangle grown by 4: the rectangle, four 4-wide sides, and
    // the corners adding up to one circle. Times 6 high.
    const double expected = (30.0 * 20.0 + 2 * 4 * (30 + 20) + M_PI * 16.0) * 6.0;
    EXPECT_NEAR(e.bodies[0].body->Volume(), expected, expected * 0.01);
    const manifold::Box box = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.max.x - box.min.x, 38.0, 0.01);
    EXPECT_NEAR(box.max.y - box.min.y, 28.0, 0.01);
}

// The case a hull cannot fake: a concave outline has to stay concave.
TEST(Minkowski2D, KeepsAConcaveOutlineConcave) {
    Evaluated e = evaluateSrc(R"(
        linear_extrude(4) minkowski() {
            polygon([[0,0],[40,0],[40,25],[22,25],[22,12],[0,12]]);
            circle(3, $fn=16);
        }
    )");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box box = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.max.x - box.min.x, 46.0, 0.2);
    EXPECT_NEAR(box.max.y - box.min.y, 31.0, 0.2);
    // The notch has to still be a notch. A volume bound is too blunt to
    // say so -- hulling the pieces rather than unioning them lands within
    // 1% of the right answer here -- so probe the hole itself: the L is
    // missing the region x 0..22, y 12..25, and rounding by 3 does not
    // reach anywhere near the middle of it.
    // The probe has to sit inside what a hull WOULD cover and outside the
    // real shape, or it proves nothing: the hull runs from (0,12) to
    // (22,25), and the rounded L stops at y=15 for any x below 22.
    const manifold::Manifold probe =
        manifold::Manifold::Cube({1.0, 1.0, 8.0}).Translate({17.0, 17.0, -2.0});
    EXPECT_TRUE((*e.bodies[0].body ^ probe).IsEmpty()) << "the notch was filled in";
    // ...while somewhere solid is genuinely solid.
    const manifold::Manifold inside =
        manifold::Manifold::Cube({2.0, 2.0, 8.0}).Translate({30.0, 5.0, -2.0});
    EXPECT_FALSE((*e.bodies[0].body ^ inside).IsEmpty());
}

TEST(Minkowski2D, OneSectionIsHandedBackUnchanged) {
    Evaluated e = evaluateSrc("linear_extrude(3) minkowski() { square([10,10]); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 300.0, 1e-6);
}

TEST(Minkowski2D, ThreeDStillWorksAndStillWins) {
    Evaluated a = evaluateSrc("minkowski() { cube([30,20,6], center=true); sphere(3, $fn=12); }");
    ASSERT_EQ(a.bodies.size(), 1u);
    EXPECT_GT(a.bodies[0].body->Volume(), 30.0 * 20.0 * 6.0);
}

// The edge sweep is only valid when the shape being swept is convex and
// contains the origin, and when a third operand is folded rather than
// unioned in. Each of these fails, by a measurable amount, if the
// corresponding step is skipped -- so each is here on its own.

TEST(Minkowski2D, SweepsAConcaveSweeperByItsConvexPieces) {
    // Hulling the sweeper instead of decomposing it computes A (+) hull(B)
    // and comes out at 5092 against the reference's 4992.
    Evaluated e = evaluateSrc(R"(
        linear_extrude(4) minkowski() {
            polygon([[0,0],[40,0],[40,25],[22,25],[22,12],[0,12]]);
            polygon([[0,0],[8,0],[8,8],[5,8],[5,3],[0,3]]);
        }
    )");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4992.0, 5.0);
}

TEST(Minkowski2D, ASweeperAwayFromTheOriginStillLandsInTheRightPlace) {
    // The identity unions A itself, which only holds when the sweeper
    // contains the origin. Without shifting it there and back, the result
    // keeps an untranslated copy of A and starts at x=0 instead of x=16.
    Evaluated e = evaluateSrc(R"(
        linear_extrude(4) minkowski() {
            polygon([[0,0],[40,0],[40,25],[22,25],[22,12],[0,12]]);
            translate([20,0]) circle(4, $fn=24);
        }
    )");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box box = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.min.x, 16.0, 0.2);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 5120.47, 5.0);
}

TEST(Minkowski2D, ThreeOperandsAreSummedInTurnNotUnioned) {
    // A (+) B (+) C, not A (+) (B union C) -- which would give 3711.
    Evaluated e = evaluateSrc(
        "linear_extrude(4) minkowski() { square([30,20], center=true);"
        " circle(3, $fn=16); square([6,2], center=true); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4670.21, 5.0);
    const manifold::Box box = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(box.max.x - box.min.x, 42.0, 0.2);
}

TEST(Minkowski2D, AShapeWithAHoleHasBothItsContoursSwept) {
    // Only the boundary of the shape being swept along is walked, so a
    // hole is not a special case -- it is another contour.
    Evaluated e = evaluateSrc(R"(
        linear_extrude(3) minkowski() {
            difference() { square([40,30], center=true); circle(8, $fn=24); }
            circle(2, $fn=16);
        }
    )");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4141.98, 5.0);
    // The hole shrinks by the sweep rather than filling in.
    const manifold::Manifold probe =
        manifold::Manifold::Cube({1.0, 1.0, 6.0}).Translate({-0.5, -0.5, -1.0});
    EXPECT_TRUE((*e.bodies[0].body ^ probe).IsEmpty()) << "the hole was filled in";
}

// -- fill() ---------------------------------------------------------------
//
// Everything the children enclose together. Each area below was
// checked against OpenSCAD 2026.02.01 by extruding the same shape and
// comparing STL volumes -- the filled cases matched to 0.0000.

TEST(Fill, ClosesAHole) {
    // A 10x10 square with a disc punched out fills back to the solid square.
    Evaluated e = evalSrc(
        "fill() difference() { square(10, center=true); circle(3, $fn=64); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 100.0, 1e-6);
}

TEST(Fill, MergesOverlappingOutlinesIntoOne) {
    // Two holed squares 4 apart make one 14x10 region.
    Evaluated e = evalSrc(
        "fill() { difference() { square(10, center=true); circle(3, $fn=64); }"
        "         translate([4,0]) difference() { square(10, center=true); circle(3, $fn=64); } }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 140.0, 1e-6);
}

TEST(Fill, NestedOutlinesCollapseToTheOutermost) {
    // A ring inside another ring's hole: everything inside the outer one fills.
    Evaluated e = evalSrc(
        "fill() { difference() { circle(10, $fn=64); circle(8, $fn=64); }"
        "         difference() { circle(6, $fn=64); circle(4, $fn=64); } }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    // The 64-segment polygon approximating r=10, not pi*100 exactly.
    EXPECT_NEAR(e.bodies[0].section->Area(), 313.6548, 0.01);
}

TEST(Fill, LeavesADisjointRegionDisjoint) {
    // Nothing to fill and nothing to merge -- two separate squares stay two
    // separate squares, total area unchanged.
    Evaluated e = evalSrc("fill() { square(4); translate([10,0]) square(4); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 32.0, 1e-6);
}

TEST(Fill, HoleLeftOpenToTheOutsideIsNotAHole) {
    // A slot through one wall of the ring: a C, whose inside is a bay.
    Evaluated e = evalSrc("fill() difference() { square(20); translate([2,2]) square(16); translate([9,-1]) square([2,4]); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 400.0 - 256.0 - 4.0, 1e-6);
}

TEST(Fill, SolidShapeIsUnchanged) {
    Evaluated e = evalSrc("fill() square(4, center=true);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 16.0, 1e-9);
}

TEST(Fill, ThreeDeeChildWarnsAndContributesNothing) {
    std::string lastWarning;
    Evaluated e = evalSrc("fill() cube(1);", [&](const std::string& m) { lastWarning = m; });
    EXPECT_NE(lastWarning.find("fill() not yet implemented for 3D"), std::string::npos);
    EXPECT_TRUE(e.bodies.empty());
}

TEST(Fill, NoChildrenIsEmptyNotAnError) {
    Evaluated e = evalSrc("fill();");
    EXPECT_TRUE(e.bodies.empty());
}

namespace {
double filledArea(const std::string& code) {
    Evaluated e = evalSrc(code);
    EXPECT_EQ(e.bodies.size(), 1u) << code;
    return e.bodies.size() == 1 && e.bodies[0].section ? e.bodies[0].section->Area() : -1.0;
}
} // namespace

TEST(Fill, AreasAreOpenScads) {
    // From OpenSCAD 2026.11-RC1.
    const std::pair<double, const char*> shapes[] = {
        {400, "fill() difference(){square(20);translate([5,5])square(5);}"},
        {400, "fill() {difference(){square(20);translate([2,2])square(16);} translate([8,8])square(2);}"},
        {460, "fill() {difference(){square(20);translate([5,-1])square([10,16]);} translate([0,-3])square([20,4]);}"},
        {250, "fill() difference(){square(20);translate([5,-1])square([10,16]);}"},
        {50, "fill() {square(5);translate([5,5])square(5);}"},
        {50, "fill() polygon([[0,0],[10,10],[10,0],[0,10]]);"},
        {100, "fill() difference(){square(10);polygon([[0,5],[5,2],[5,8]]);}"},
        {100, "fill() polygon([[0,0],[10,0],[10,10],[0,10],[2,2],[8,2],[8,8],[2,8]],[[0,1,2,3],[4,5,6,7]]);"},
        {144, "fill() difference(){square(12);translate([3,3])square(3);translate([6,6])square(3);}"},
    };
    for (const auto& [area, code] : shapes) EXPECT_NEAR(filledArea(code), area, 1e-6) << code;
}

TEST(Fill, AHoleThatOtherChildrenCloseIsFilled) {
    // A U and the bar across its mouth: neither has a hole.
    const std::string u = "difference() { square(10); translate([2,2]) square([6,9]); }";
    EXPECT_NEAR(filledArea("fill() " + u), 100.0 - 48.0, 1e-6);
    EXPECT_NEAR(filledArea("fill() { " + u + " translate([0,9]) square([10,1]); }"), 100.0, 1e-6);
}

TEST(Fill, AHoleThatTouchesTheOutlineIsFilledExceptAtTheTop) {
    // From OpenSCAD 2026.11-RC1. A hole that touches the top side is a part of the outline that Clipper2
    // makes, so it stays open. That is a quirk of OpenSCAD, and kept.
    const std::pair<double, const char*> shapes[] = {
        {85, "fill() difference(){square(10);polygon([[5,10],[2,5],[8,5]]);}"},
        {100, "fill() difference(){square(10);polygon([[10,5],[5,8],[5,2]]);}"},
        {100, "fill() difference(){square(10);polygon([[5,0],[8,5],[2,5]]);}"},
        {100, "fill() difference(){square(10);polygon([[0,0],[6,3],[3,6]]);}"},
        {100, "fill() rotate(37) difference(){square(10);polygon([[0,5],[5,2],[5,8]]);}"},
    };
    for (const auto& [area, code] : shapes) EXPECT_NEAR(filledArea(code), area, 1e-6) << code;
}

TEST(Fill, PiecesThatTouchOnlyAtPointsEncloseNothing) {
    // From OpenSCAD 2026.11-RC1: what lies between them is open to the outside.
    const std::pair<double, const char*> shapes[] = {
        {4, "fill() for (p = [[1,0],[0,1],[2,1],[1,2]]) translate(p) square(1);"},
        {50, "fill() difference() { square(10); polygon([[0,5],[5,0],[10,5],[5,10]]); }"},
        {100, "fill() {square(5);translate([5,5])square(5);translate([10,0])square(5);translate([5,-5])square(5);}"},
    };
    for (const auto& [area, code] : shapes) EXPECT_NEAR(filledArea(code), area, 1e-6) << code;
}

TEST(Fill, ChildrenThatMakeNothingGiveNothingAndNoMessage) {
    for (const char* code : {"fill();", "fill() { }", "fill() if (false) square(1);", "fill() square(0);",
                             "fill() difference() { square(1); square(2); }"}) {
        std::vector<std::string> messages;
        Evaluated e = evalSrc(code, [&](const std::string& m) { messages.push_back(m); });
        EXPECT_TRUE(e.bodies.empty()) << code;
        EXPECT_TRUE(messages.empty()) << code << ": " << messages[0];
    }
}

TEST(Fill, SaysOnceThatItTakesNoSolids) {
    std::vector<std::string> messages;
    Evaluated e = evalSrc("\nfill() {\n  cube(1);\n  sphere(2);\n}",
                          [&](const std::string& m) { messages.push_back(m); });
    EXPECT_TRUE(e.bodies.empty());
    ASSERT_EQ(messages.size(), 1u);
    EXPECT_EQ(messages[0].find("WARNING: fill() not yet implemented for 3D in file "), 0u) << messages[0];
    EXPECT_NE(messages[0].find(", line 2"), std::string::npos) << messages[0];
}

TEST(Fill, AnEmptySolidIsASolidToo) {
    std::vector<std::string> messages;
    Evaluated e = evalSrc("fill() cube(0);", [&](const std::string& m) { messages.push_back(m); });
    EXPECT_TRUE(e.bodies.empty());
    ASSERT_EQ(messages.size(), 1u);
    EXPECT_NE(messages[0].find("fill() not yet implemented for 3D"), std::string::npos) << messages[0];
}

TEST(Fill, AFlatChildBeforeASolidIsStillFilled) {
    EXPECT_NEAR(filledArea("fill() { difference() { square(4); translate([1,1]) square(1); } cube(9); }"), 16.0, 1e-6);
}

TEST(Fill, ArgumentsAreUnexpected) {
    std::vector<std::string> messages;
    Evaluated e = evalSrc("fill(1, colour=2) square(3);", [&](const std::string& m) { messages.push_back(m); });
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].section->Area(), 9.0, 1e-9);
    ASSERT_EQ(messages.size(), 2u);
    EXPECT_TRUE(anyContains(messages, "Too many unnamed arguments supplied"));
    EXPECT_TRUE(anyContains(messages, "variable \"colour\" not specified as parameter"));
}

TEST(Fill, ChildrenAreAScopeOfTheirOwn) {
    std::vector<std::string> messages;
    Evaluated e = evalSrc("a = 1; fill() { a = 3; echo(inside=a); square(a); } echo(after=a);",
                          [&](const std::string& m) { messages.push_back(m); });
    EXPECT_EQ(messages, (std::vector<std::string>{"ECHO: inside = 3", "ECHO: after = 1"}));
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].section->Area(), 9.0, 1e-9);
}

TEST(Fill, MarkedChildrenComeAfterTheFilledShapeUnchanged) {
    // Each of them a ring of its own size, so that one filled or left out would show.
    Evaluated e = evalSrc(
        "module ring(s) difference() { square(s); translate([1,1]) square(1); }"
        "fill() { !ring(3); #translate([20,0]) ring(4); %ring(5); ring(10); }");
    const std::vector<std::pair<BodyRole, double>> expected = {{BodyRole::Normal, 116.0},   // the `#` one takes part too
                                                               {BodyRole::Background, 24.0},
                                                               {BodyRole::HighlightGhost, 15.0},
                                                               {BodyRole::ShowOnly, 8.0}};
    ASSERT_EQ(e.bodies.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
        EXPECT_EQ(e.bodies[i].role, expected[i].first) << i;
        ASSERT_TRUE(e.bodies[i].section) << i;
        EXPECT_NEAR(e.bodies[i].section->Area(), expected[i].second, 1e-6) << i;
    }
}

TEST(Fill, AnOpenMeshPassesThrough) {
    Evaluated e = evalSrc("fill() polyhedron([[0,0,0],[1,0,0],[0,1,0]], [[0,1,2]]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_TRUE(e.bodies[0].isDisplayOnly());
}

TEST(Fill, HasTheColourOfTheFirstChildThatTakesPart) {
    Evaluated e = evalSrc(
        "fill() { %color(\"lime\") square(1); color(\"red\") square(2); color(\"blue\") translate([5,0]) square(2); }");
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_NEAR(e.bodies[0].section->Area(), 8.0, 1e-6);
    EXPECT_EQ(e.bodies[0].color, (std::array<float, 4>{1, 0, 0, 1}));
    EXPECT_FALSE(evalSrc("fill() { square(2); color(\"blue\") square(3); }").bodies.at(0).color);
}

// -- Mixed 2D/3D children -------------------------------------------------
//
// A node's dimension is fixed by its first real child; children of the other
// dimension are dropped, with the reference's own two warnings. All 25
// module/shape combinations were diffed against OpenSCAD 2026.02.01 warning
// for warning, and the surviving geometry compared by STL volume.
//
// This is not only a diagnostics fix. generateCsg builds one result and
// switches on whether it holds a body or a section, so before this a group
// that changed dimension part-way dereferenced the empty optional --
// `union() { cube(1); square(4); }` took the process down with "mutex lock
// failed: Invalid argument".

namespace {
std::vector<std::string> dimWarnings(const std::string& code) {
    std::vector<std::string> out;
    evalSrc(code, [&](const std::string& m) {
        if (m.find("Mixing 2D and 3D") != std::string::npos ||
            m.find("child object for") != std::string::npos) {
            out.push_back(m.substr(0, m.find(" in file")));
        }
    });
    std::sort(out.begin(), out.end());
    return out;
}
} // namespace

// Both dimensions survive a union or a transform, in either order, because
// the reference keeps both -- `translate([9,3]) { cube(10); text("hi"); }`
// renders the cube AND the flat text there, which is how BOSL2's joiners
// figure annotates a part. Checked by running the reference, not assumed.
TEST(MixedDimensions, UnionKeepsBothDimensions) {
    for (const char* src : {"union() { cube(1); square(4); }",
                            "union() { square(4); cube(1); }"}) {
        Evaluated e = evalSrc(src);
        ASSERT_EQ(e.bodies.size(), 2u) << src;
        const ColoredBody* solid = nullptr;
        const ColoredBody* flat = nullptr;
        for (const ColoredBody& b : e.bodies) {
            if (b.body) solid = &b;
            if (b.section) flat = &b;
        }
        ASSERT_TRUE(solid) << src;
        ASSERT_TRUE(flat) << src;
        EXPECT_NEAR(solid->body->Volume(), 1.0, 1e-9) << src;
        EXPECT_NEAR(flat->section->Area(), 16.0, 1e-9) << src;
    }
}

TEST(MixedDimensions, TransformKeepsBothDimensions) {
    // The transform maps over its bodies rather than combining them, so the
    // mix reaches nothing that has to choose.
    Evaluated e = evalSrc("translate([0,0,0]) { square(4); cube(1); }");
    ASSERT_EQ(e.bodies.size(), 2u);
}

TEST(MixedDimensions, KeepingBothIsSilent) {
    // The reference warns for none of these -- verified by running it.
    EXPECT_TRUE(dimWarnings("union() { square(4); cube(1); }").empty());
    EXPECT_TRUE(dimWarnings("union() { cube(1); square(4); }").empty());
    EXPECT_TRUE(dimWarnings("translate([0,0,0]) { square(4); cube(1); }").empty());
    EXPECT_TRUE(dimWarnings("scale(2) { square(4); cube(1); }").empty());
    EXPECT_TRUE(dimWarnings("color(\"red\") { square(4); cube(1); }").empty());
    EXPECT_TRUE(dimWarnings("for (i = [0:0]) { square(4); cube(1); }").empty());
    EXPECT_TRUE(dimWarnings("if (true) { square(4); cube(1); }").empty());
}

TEST(MixedDimensions, CombiningOperationsStillPickOne) {
    // These collapse to a single result, so a mix has no meaning and the
    // odd child is still dropped, with both warnings.
    const std::vector<std::string> expected{"WARNING: Ignoring 3D child object for 2D operation",
                                            "WARNING: Mixing 2D and 3D objects is not supported"};
    EXPECT_EQ(dimWarnings("difference() { square(4); cube(1); }"), expected);
    EXPECT_EQ(dimWarnings("intersection() { square(4); cube(1); }"), expected);
    EXPECT_EQ(dimWarnings("hull() { square(4); cube(1); }"), expected);
    // offset() takes either dimension since 3D offset; the first child fixes it.
    EXPECT_EQ(dimWarnings("offset(1) { square(4); cube(1); }"), expected);
    EXPECT_TRUE(dimWarnings("offset(1) cube(1);").empty());
}

TEST(MixedDimensions, FixedDimensionOperationsWarnOnlyOnce) {
    // These are always 2D input, so there is no "mixing" to report -- just
    // the one dropped child. Same for projection, which is always 3D input.
    EXPECT_EQ(dimWarnings("linear_extrude(1) { square(4); cube(1); }"),
              (std::vector<std::string>{"WARNING: Ignoring 3D child object for 2D operation"}));
    EXPECT_EQ(dimWarnings("projection() { square(4); }"),
              (std::vector<std::string>{"WARNING: Ignoring 2D child object for 3D operation"}));
}

TEST(MixedDimensions, BackgroundChildIsExempt) {
    // A % ghost of the other dimension is not an error -- matching
    // isValidDim's own isBackground() skip.
    EXPECT_TRUE(dimWarnings("union() { square(4); %cube(1); }").empty());
}

TEST(MixedDimensions, RoofWarnsForNeither) {
    // Deliberate: the reference reports nothing here either.
    EXPECT_TRUE(dimWarnings("roof() { square(4); cube(1); }").empty());
}

TEST(MixedDimensions, TopLevelKeepsBothDimensionsSilently) {
    // The top level drops NOTHING, and says nothing either: the reference
    // is silent for `square(4); cube(1);` -- verified by running it -- and
    // it draws 2D and 3D side by side in its own preview. Dropping here
    // silently lost the whole of a BOSL2 debug overlay (debug_bezier() of a
    // 2D bezier is entirely 2D) whenever a 3D shape shared the script; the
    // warning went when union and the transforms learned to keep both, so
    // that a docs figure annotating a 3D part with 2D text is not reported
    // as a mistake.
    EXPECT_TRUE(dimWarnings("square(4); cube(1);").empty());
    Evaluated e = evalSrc("square(4); cube(1);");
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_TRUE(e.bodies[0].section.has_value()) << "the 2D shape survived";
    EXPECT_TRUE(e.bodies[1].body.has_value()) << "and so did the 3D one";
}

TEST(MixedDimensions, ExportWritesWhatOpenSCADsRenderKeeps) {
    // The viewport keeps a top-level 2D shape beside the 3D ones (as
    // OpenSCAD's preview does, silently). A file holds what OpenSCAD's
    // RENDER holds: the first object decides the dimension, the others are
    // dropped with its two warnings. Checked against 2026.02.01.
    Evaluated e = evalSrc("cube(1); square(4);");
    const std::vector<ColoredBody> renderable = toRenderableBodies(e.bodies);
    ASSERT_EQ(renderable.size(), 2u) << "both are still drawn";
    const std::vector<ExportObject> objects = splitBodiesForExport(renderable, nullptr);
    ASSERT_EQ(objects.size(), 1u) << "but only the cube is exported";
    float zmin = 1e9f, zmax = -1e9f;
    for (size_t i = 2; i < objects[0].verts.size(); i += 3) {
        zmin = std::min(zmin, objects[0].verts[i]);
        zmax = std::max(zmax, objects[0].verts[i]);
    }
    EXPECT_NEAR(zmax - zmin, 1.0f, 1e-5f);
    const std::vector<std::string> w = mixedDimensionWarnings(renderable);
    ASSERT_EQ(w.size(), 2u);
    EXPECT_EQ(w[0], "Mixing 2D and 3D objects is not supported");
    EXPECT_EQ(w[1], "Ignoring 2D child object for 3D operation");
}

TEST(MixedDimensions, A2DFirstOr2DOnlyModelIsNotA3DObject) {
    // OpenSCAD refuses a mesh export when the first top-level object is
    // 2D -- including a 2D-only model, which used to be written as a
    // 1-unit slab.
    for (const char* src : {"square(4);", "square(4); cube(1);"}) {
        Evaluated e = evalSrc(src);
        EXPECT_THROW(splitBodiesForExport(toRenderableBodies(e.bodies), nullptr), std::runtime_error) << src;
    }
}

TEST(MixedDimensions, ATranslatedTwoDeeShapeKeepsItsZ) {
    // A CrossSection is purely 2D, so `translate([0,0,-1]) square(10)` had
    // nowhere to put the -1 and dropped it. Two 2D shapes meant to be
    // layered then came out exactly coplanar, z-fought, and whichever drew
    // last hid the other -- BOSL2's isosurface contour() Example 1 renders a
    // green contour over a blue backdrop pushed down by 1, and the backdrop
    // covered the contour completely.
    Evaluated e = evalSrc("translate([0,0,-1]) square(10, center=true);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());

    const std::vector<ColoredBody> renderable = toRenderableBodies(e.bodies);
    ASSERT_EQ(renderable.size(), 1u);
    ASSERT_TRUE(renderable[0].body.has_value());
    const manifold::Box box = renderable[0].body->BoundingBox();
    EXPECT_NEAR(box.min.z, -1.0, 1e-9) << "the extruded slab sits where it was moved to";
}

TEST(MixedDimensions, ARotatedTwoDeeShapeLeavesTheXYPlane) {
    // `rotate([90,0,0]) square(10)` stands the square up. A CrossSection
    // cannot hold that either, and dropping it left BOSL2's `rotate($vpr)`
    // labels lying flat -- which read as blobs once the preview slab became
    // a full unit tall rather than a 1e-3 sliver.
    Evaluated e = evalSrc("rotate([90,0,0]) square(10);");
    const std::vector<ColoredBody> renderable = toRenderableBodies(e.bodies);
    ASSERT_EQ(renderable.size(), 1u);
    const manifold::Box box = renderable[0].body->BoundingBox();
    // Standing up: 10 tall in Z, and flat (the slab thickness) in Y.
    EXPECT_NEAR(box.max.z - box.min.z, 10.0, 1e-6);
    EXPECT_NEAR(box.max.y - box.min.y, 1.0, 1e-6) << "the 1-unit slab is now the Y extent";
    EXPECT_NEAR(box.max.x - box.min.x, 10.0, 1e-6);
}

TEST(MixedDimensions, TwoDeeTransformsComposeInSourceOrder) {
    // The outer translate must act AFTER the rotation, not before it: with
    // the rotation carried separately, applying a later transform to the
    // CrossSection would silently reorder them.
    Evaluated e = evalSrc("translate([0,0,7]) rotate([90,0,0]) square(10);");
    const std::vector<ColoredBody> renderable = toRenderableBodies(e.bodies);
    ASSERT_EQ(renderable.size(), 1u);
    const manifold::Box box = renderable[0].body->BoundingBox();
    EXPECT_NEAR(box.min.z, 7.0, 1e-6) << "lifted after standing up";
    EXPECT_NEAR(box.max.z, 17.0, 1e-6);
}

TEST(MixedDimensions, PlanarTransformsStillGoIntoTheCrossSection) {
    // Anything the CrossSection CAN hold still goes there, so 2D booleans
    // and offset() keep working on real 2D geometry.
    Evaluated moved = evalSrc("translate([4,5,6]) square(10);");
    ASSERT_EQ(moved.bodies.size(), 1u);
    ASSERT_TRUE(moved.bodies[0].section.has_value());
    const manifold::Rect r = moved.bodies[0].section->Bounds();
    EXPECT_NEAR(r.min.x, 4.0, 1e-9) << "x/y went into the section itself";
    EXPECT_NEAR(r.min.y, 5.0, 1e-9);

    // ...and the z rode along, so the extruded slab still lands at 6.
    const std::vector<ColoredBody> renderable = toRenderableBodies(moved.bodies);
    EXPECT_NEAR(renderable[0].body->BoundingBox().min.z, 6.0, 1e-9);

    // Two stacked z offsets accumulate rather than the last one winning.
    Evaluated stacked = evalSrc("translate([0,0,2]) translate([0,0,3]) square(10);");
    const std::vector<ColoredBody> r2 = toRenderableBodies(stacked.bodies);
    EXPECT_NEAR(r2[0].body->BoundingBox().min.z, 5.0, 1e-9);
}

// -- transforms on a display-only (open surface) body ---------------------

namespace {
// A cube with one face left off: Manifold rejects it, so it survives only
// as ColoredBody::rawMesh -- the shape that ignored every transform.
constexpr const char* kOpenBox =
    "polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],"
    "                   [0,0,10],[10,0,10],[10,10,10],[0,10,10]],"
    " faces=[[0,1,2,3],[4,5,1,0],[5,6,2,1],[6,7,3,2],[7,4,0,3]]);";

std::array<double, 6> rawBounds(const Evaluated& e) {
    std::array<double, 6> b{1e30, 1e30, 1e30, -1e30, -1e30, -1e30};
    for (const ColoredBody& cb : e.bodies) {
        if (!cb.rawMesh) continue;
        const auto& mesh = *cb.rawMesh;
        for (size_t i = 0; i + 2 < mesh.vertProperties.size(); i += mesh.numProp) {
            for (int k = 0; k < 3; ++k) {
                b[static_cast<size_t>(k)] = std::min(b[static_cast<size_t>(k)],
                                                      static_cast<double>(mesh.vertProperties[i + static_cast<size_t>(k)]));
                b[static_cast<size_t>(k + 3)] = std::max(b[static_cast<size_t>(k + 3)],
                                                         static_cast<double>(mesh.vertProperties[i + static_cast<size_t>(k)]));
            }
        }
    }
    return b;
}
} // namespace

TEST(DisplayOnlyTransforms, RawTrianglesFollowTheSameTransformAsASolid) {
    // The open box and a closed cube occupy the same 10-cube, so after the
    // SAME transform their bounding boxes must still agree. They did not:
    // the raw triangles were left where they were built, so every copy of
    // an open surface stacked at the origin -- BOSL2's skin() style figure
    // showed one shape where the reference shows seven.
    const char* xforms[] = {
        "translate([5,-3,2])",
        "rotate([30,40,50])",
        "scale([2,0.5,1.5])",
        "mirror([1,1,0])",
        "multmatrix([[1,0.2,0,4],[0,1,0,5],[0,0,1,6]])",
        "rotate(35, v=[1,2,3])",
    };
    for (const char* x : xforms) {
        Evaluated open = evalSrc(std::string(x) + " " + kOpenBox);
        Evaluated solid = evalSrc(std::string(x) + " cube(10);");
        ASSERT_EQ(solid.bodies.size(), 1u) << x;
        const manifold::Box want = solid.bodies[0].body->BoundingBox();
        const std::array<double, 6> got = rawBounds(open);
        EXPECT_NEAR(got[0], want.min.x, 1e-4) << x;
        EXPECT_NEAR(got[1], want.min.y, 1e-4) << x;
        EXPECT_NEAR(got[2], want.min.z, 1e-4) << x;
        EXPECT_NEAR(got[3], want.max.x, 1e-4) << x;
        EXPECT_NEAR(got[4], want.max.y, 1e-4) << x;
        EXPECT_NEAR(got[5], want.max.z, 1e-4) << x;
    }
}

TEST(DisplayOnlyTransforms, EachCopyLandsSomewhereDifferent) {
    Evaluated e = evalSrc(std::string("for (i = [0:2]) translate([20*i, 0, 0]) ") + kOpenBox);
    const std::array<double, 6> b = rawBounds(e);
    EXPECT_NEAR(b[0], 0.0, 1e-6);
    EXPECT_NEAR(b[3], 50.0, 1e-6) << "three copies 20 apart span 0..50, not one box";
}

TEST(MixedDimensions, UniformChildrenAreUntouched) {
    EXPECT_TRUE(dimWarnings("union() { cube(1); cube(2); }").empty());
    EXPECT_TRUE(dimWarnings("union() { square(1); square(2); }").empty());
    Evaluated e = evalSrc("union() { cube(1); translate([5,0,0]) cube(1); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 2.0, 1e-9);
}

// -- minkowski_difference() -----------------------------------------------
//
// Erosion: the operation minkowski() has no inverse for. A BelfrySCAD
// extension, because OpenSCAD has no equivalent module and no way to spell
// it in the language -- minkowski() only ever sums.
//
// Eroding a cube by a cube is exact (no curved tool to tessellate), so those
// expectations are equalities rather than tolerances.

TEST(MinkowskiDifference, ErodesACubeExactly) {
    // A 10-cube eroded by a 2-cube is an 8-cube: every face moves in by the
    // tool's half-width.
    Evaluated e = evalSrc("minkowski_difference() { cube(10, center=true); cube(2, center=true); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_NEAR(e.bodies[0].body->Volume(), 512.0, 1e-6);
    const manifold::Box bb = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bb.min.x, -4.0, 1e-9);
    EXPECT_NEAR(bb.max.x, 4.0, 1e-9);
}

TEST(MinkowskiDifference, ErodesByASphereToWithinTessellation) {
    // Same 8-cube, but the tool is a polyhedral sphere whose inradius is a
    // touch under 1, so the result is a touch larger. That gap IS the
    // tessellation and shrinks with $fn -- it is not an error in the erosion.
    Evaluated e = evalSrc("minkowski_difference() { cube(10, center=true); sphere(1, $fn=64); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_NEAR(e.bodies[0].body->Volume(), 512.0, 1.0);
    EXPECT_GT(e.bodies[0].body->Volume(), 512.0);
}

TEST(MinkowskiDifference, ShrinksANonConvexBodyOnEverySide) {
    // The case that motivates the module: a plate with holes, shrunk by a
    // clearance. The bounding box must come in by the tool's radius all
    // round -- 20x20x4 becomes 18x18x2.
    Evaluated e = evalSrc(
        "minkowski_difference() {"
        "  difference() { cube([20,20,4], center=true);"
        "                 for (x=[-6,0,6]) translate([x,0,0]) cylinder(h=6,r=2.5,center=true,$fn=24); }"
        "  sphere(1, $fn=24); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    const manifold::Box bb = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bb.max.x, 9.0, 0.05);
    EXPECT_NEAR(bb.max.y, 9.0, 0.05);
    EXPECT_NEAR(bb.max.z, 1.0, 0.05);
}

TEST(MinkowskiDifference, SingleChildIsANoOp) {
    // Nothing to erode with, so nothing happens -- the same shape
    // minkowski() gives a lone child back.
    Evaluated e = evalSrc("minkowski_difference() { cube(10, center=true); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0, 1e-9);
}

TEST(MinkowskiDifference, NoChildrenIsEmpty) {
    Evaluated e = evalSrc("minkowski_difference();");
    EXPECT_TRUE(e.bodies.empty());
}

TEST(MinkowskiDifference, ErodesSuccessivelyByEveryToolAfterTheFirst) {
    // Two 2-cube tools take 1 off each side twice: 10 -> 8 -> 6.
    Evaluated e = evalSrc(
        "minkowski_difference() { cube(10, center=true); cube(2, center=true); cube(2, center=true); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_NEAR(e.bodies[0].body->Volume(), 216.0, 1e-6);
}

TEST(MinkowskiDifference, TwoDeeChildrenAreIgnoredLikeMinkowskis) {
    // 3D only, matching minkowski()'s own 3D-wins dispatch. 2D erosion
    // already exists as offset(r=-N).
    Evaluated e = evalSrc("minkowski_difference() { square(10); square(2); }");
    EXPECT_TRUE(e.bodies.empty());
}

// -- simplify() -----------------------------------------------------------
//
// Mesh decimation within a tolerance. A BelfrySCAD extension: nothing in the
// OpenSCAD language can reduce a triangle count.

namespace {
const char* kSimplifyModel =
    "difference() { sphere(r=20, $fn=64); "
    "  for (a=[0:60:359]) rotate([0,0,a]) translate([12,0,0]) cylinder(h=60,r=4,center=true,$fn=32); }";

const manifold::Manifold& soleBody(const Evaluated& e) { return *e.bodies[0].body; }
} // namespace

TEST(Simplify, ReducesTriangleCountWithinTolerance) {
    Evaluated plain = evalSrc(std::string(kSimplifyModel) + ";");
    Evaluated cut = evalSrc(std::string("simplify(0.1) ") + kSimplifyModel + ";");
    ASSERT_EQ(cut.bodies.size(), 1u);
    EXPECT_LT(soleBody(cut).NumTri(), soleBody(plain).NumTri());
    // ...without moving the surface much: 0.1 costs well under 1% of volume.
    EXPECT_NEAR(soleBody(cut).Volume(), soleBody(plain).Volume(),
                0.01 * soleBody(plain).Volume());
}

TEST(Simplify, DefaultTolerandeScalesWithTheModel) {
    // No argument means 0.1% of the bounding-box diagonal. Manifold's own
    // default of 0 falls back to the mesh epsilon and does nothing at all,
    // so a bare simplify() must NOT pass zero through -- silently doing
    // nothing is the worst outcome.
    Evaluated plain = evalSrc(std::string(kSimplifyModel) + ";");
    Evaluated def = evalSrc(std::string("simplify() ") + kSimplifyModel + ";");
    EXPECT_LT(soleBody(def).NumTri(), soleBody(plain).NumTri());

    // Scale-independence is the point: the same model 1000x larger must lose
    // the same proportion of its triangles, which an absolute default could
    // never manage.
    Evaluated big = evalSrc(std::string("scale(1000) simplify() ") + kSimplifyModel + ";");
    Evaluated bigPlain = evalSrc(std::string("scale(1000) ") + kSimplifyModel + ";");
    const double ratioSmall = double(soleBody(def).NumTri()) / soleBody(plain).NumTri();
    const double ratioBig = double(soleBody(big).NumTri()) / soleBody(bigPlain).NumTri();
    EXPECT_NEAR(ratioSmall, ratioBig, 0.02);
}

TEST(Simplify, KeepsOriginalIdProvenance) {
    // Selection and drag-to-edit map an AST node to geometry through the
    // original-ID runs, so a simplify() in the chain must not drop them.
    Evaluated plain = evalSrc(std::string(kSimplifyModel) + ";");
    Evaluated cut = evalSrc(std::string("simplify(0.1) ") + kSimplifyModel + ";");
    const manifold::MeshGL a = soleBody(plain).GetMeshGL();
    const manifold::MeshGL b = soleBody(cut).GetMeshGL();
    // Compare the SHAPE of the provenance, not the ID values: tagGenerated
    // stamps fresh ids on every evaluation, so the two runs here carry
    // different numbers for the same parts (1 vs 27 in practice). What must
    // survive simplification is that the runs are still there and still
    // distinguish the same number of contributing parts.
    EXPECT_EQ(a.runOriginalID.size(), b.runOriginalID.size());
    ASSERT_FALSE(b.runOriginalID.empty());
    const std::set<uint32_t> idsA(a.runOriginalID.begin(), a.runOriginalID.end());
    const std::set<uint32_t> idsB(b.runOriginalID.begin(), b.runOriginalID.end());
    EXPECT_EQ(idsA.size(), idsB.size());
}

TEST(Simplify, KeepsTopology) {
    // Six drilled holes must still be six holes -- a decimation that welds
    // one shut has changed the part, not just its mesh.
    Evaluated plain = evalSrc(std::string(kSimplifyModel) + ";");
    Evaluated cut = evalSrc(std::string("simplify(0.1) ") + kSimplifyModel + ";");
    EXPECT_EQ(soleBody(cut).Genus(), soleBody(plain).Genus());
}

TEST(Simplify, WorksOnTwoDeeSections) {
    // The tolerance is in model units here too: on an r=20 circle, 0.1
    // costs 0.5% of the area and 0.5 costs 2.5%.
    Evaluated plain = evalSrc("circle(r=20, $fn=256);");
    Evaluated cut = evalSrc("simplify(0.1) circle(r=20, $fn=256);");
    ASSERT_TRUE(cut.bodies[0].section.has_value());
    EXPECT_NEAR(cut.bodies[0].section->Area(), plain.bodies[0].section->Area(),
                0.01 * plain.bodies[0].section->Area());
    EXPECT_LT(cut.bodies[0].section->Area(), plain.bodies[0].section->Area());
}

TEST(Simplify, NegativeToleranceWarnsAndPassesThrough) {
    std::string last;
    Evaluated e = evalSrc(std::string("simplify(-1) ") + kSimplifyModel + ";",
                           [&](const std::string& m) { last = m; });
    EXPECT_NE(last.find("must not be negative"), std::string::npos) << last;
    Evaluated plain = evalSrc(std::string(kSimplifyModel) + ";");
    EXPECT_EQ(soleBody(e).NumTri(), soleBody(plain).NumTri());
}

TEST(Simplify, NoChildrenIsEmpty) {
    Evaluated e = evalSrc("simplify();");
    EXPECT_TRUE(e.bodies.empty());
}

// -- levelset -------------------------------------------------------------
//
// A solid from a grid of sampled values. Takes a grid rather than an SDF
// callback: measured, building the field in script costs 0.41 us/sample
// against 0.96 us for a closure call, and a grid lets Manifold mesh in
// parallel because nothing re-enters the evaluator.
//
// Accuracy is bounded by the grid, not by Manifold -- it samples on a
// body-centred cubic lattice and the lambda interpolates -- so every
// tolerance here is a percentage, not an epsilon.

namespace {

// field[i][j][k] of the distance from the origin, over [-half, half]^3.
std::string sphereFieldSrc(int n, double half) {
    return "N = " + std::to_string(n) + "; H = " + std::to_string(half) +
            ";\nfunction co(t) = -H + 2*H*t/(N-1);\n"
            "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
            "      sqrt(co(i)*co(i) + co(j)*co(j) + co(k)*co(k)) ]]];\n";
}

std::vector<std::string> levelsetWarnings(const std::string& code) {
    std::vector<std::string> out;
    evalSrc(code, [&](const std::string& m) {
        if (m.rfind("WARNING", 0) == 0) out.push_back(m);
    });
    return out;
}

} // namespace

TEST(LevelSet, ASphereFieldGivesASphere) {
    Evaluated e = evalSrc(sphereFieldSrc(50, 30) +
                           "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 20 * 20 * 20;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.01 * analytic);  // within 1%
    EXPECT_EQ(soleBody(e).Genus(), 0);
}

TEST(LevelSet, AccuracyImprovesWithGridResolution) {
    // The grid is the accuracy limit, so more samples must mean less error.
    // Anything else means the resolution argument is not doing its job.
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 20 * 20 * 20;
    double prevErr = 1e30;
    for (int n : {25, 40, 60}) {
        Evaluated e = evalSrc(sphereFieldSrc(n, 30) +
                               "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20);");
        ASSERT_EQ(e.bodies.size(), 1u) << "n=" << n;
        const double err = std::abs(soleBody(e).Volume() - analytic);
        EXPECT_LT(err, prevErr) << "n=" << n << " was no better than the coarser grid";
        prevErr = err;
    }
}

TEST(LevelSet, ATorusFieldHasGenusOne) {
    // The test that catches an implementation producing plausible-looking
    // but topologically wrong output -- volume alone would not.
    Evaluated e = evalSrc(
        "N = 60; H = 30;\nfunction co(t) = -H + 2*H*t/(N-1);\n"
        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      let(q = sqrt(co(i)*co(i) + co(j)*co(j)) - 15)\n"
        "      sqrt(q*q + co(k)*co(k)) ]]];\n"
        "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=6);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Genus(), 1);
}

TEST(LevelSet, DisjointBlobsComeOutAsSeparateComponents) {
    // Two spheres: Euler characteristic 4, so genus 1 - 4/2 = -1.
    Evaluated e = evalSrc(
        "N = 60; H = 30;\nfunction co(t) = -H + 2*H*t/(N-1);\n"
        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      min(sqrt((co(i)-12)*(co(i)-12) + co(j)*co(j) + co(k)*co(k)),\n"
        "          sqrt((co(i)+12)*(co(i)+12) + co(j)*co(j) + co(k)*co(k))) ]]];\n"
        "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=8);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Genus(), -1);
}

TEST(LevelSet, IndexOrderIsXThenYThenZ) {
    // Deliberately asymmetric: a symmetric field passes even if the axes are
    // transposed, which is the classic marching-cubes bug.
    Evaluated e = evalSrc(
        "N = 60; H = 30;\nfunction co(t) = -H + 2*H*t/(N-1);\n"
        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      max(abs(co(i))/5, abs(co(j))/10, abs(co(k))/20) ]]];\n"
        "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box b = soleBody(e).BoundingBox();
    EXPECT_NEAR(b.max.x, 5.0, 0.6);
    EXPECT_NEAR(b.max.y, 10.0, 0.6);
    EXPECT_NEAR(b.max.z, 20.0, 0.6);
}

TEST(LevelSet, IsovalueSelectsTheSurface) {
    Evaluated small = evalSrc(sphereFieldSrc(40, 30) +
                               "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=10);");
    Evaluated big = evalSrc(sphereFieldSrc(40, 30) +
                             "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20);");
    EXPECT_LT(soleBody(small).Volume(), soleBody(big).Volume());
}

TEST(LevelSet, BoundsPlaceTheResult) {
    Evaluated e = evalSrc(sphereFieldSrc(40, 30) +
                           "levelset(f, bounds=[[100,-30,-30],[160,30,30]], isovalue=20);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box b = soleBody(e).BoundingBox();
    EXPECT_NEAR((b.min.x + b.max.x) / 2, 130.0, 1.0);
}

TEST(LevelSet, AnIsovalueNothingReachesIsEmpty) {
    // A distance field is never negative, so nothing is inside. Not an
    // error: asking is a fair question.
    Evaluated e = evalSrc(sphereFieldSrc(20, 30) +
                           "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=-1);");
    EXPECT_TRUE(e.bodies.empty());
}

TEST(LevelSet, AnIsovalueEverythingSatisfiesFillsTheBounds) {
    // The mirror case, and it is NOT empty: if every sample is inside, the
    // solid is the whole box, clipped at the bounds. Worth pinning, because
    // "nothing crossed the surface" and "everything is inside" look alike
    // from the outside and mean opposite things.
    Evaluated e = evalSrc(sphereFieldSrc(20, 30) +
                           "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=1000);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box b = soleBody(e).BoundingBox();
    EXPECT_NEAR(b.max.x - b.min.x, 60.0, 1.0);
    EXPECT_NEAR(soleBody(e).Volume(), 60.0 * 60.0 * 60.0, 0.02 * 60.0 * 60.0 * 60.0);
}

TEST(LevelSet, MalformedFieldsWarn) {
    for (const char* code : {
             "levelset([[[1,2],[3,4]],[[5,6],[7]]], bounds=[[0,0,0],[1,1,1]]);",   // ragged
             "levelset([[[1,2],[3,\"x\"]],[[5,6],[7,8]]], bounds=[[0,0,0],[1,1,1]]);", // not numeric
             "levelset(5, bounds=[[0,0,0],[1,1,1]]);",                              // not a field
             "levelset([[[1,2],[3,4]],[[5,6],[7,8]]], bounds=[[0,0,0],[0,1,1]]);",  // empty extent
         }) {
        EXPECT_FALSE(levelsetWarnings(code).empty()) << "silent on: " << code;
    }
}

TEST(LevelSet, OversizedGridsWarnInsteadOfOverflowing) {
    // Each of these once wrapped a size_t product into a short buffer that
    // the sample loop wrote past, or asked for tens of GB.
    for (const char* code : {
             "levelset(function(x,y,z) -x, bounds=[[0,0,0],[9223372036854775808,1,1]], edge=1);",
             "levelset(function(x,y,z) -x, bounds=[[0,0,0],[1/0,1,1]], edge=1);",
             "levelset(function(x,y,z) -x, bounds=[[0,0,0],[1,1,1]], edge=0.001);",
             "levelset(function(x,y) -x, bounds=[[0,0],[9223372036854775808,1]], edge=1);",
             "r=[for(k=[0:1625]) 0]; p=[for(j=[0:1625]) r];"
             "levelset([for(i=[0:1625]) p], bounds=[[0,0,0],[1,1,1]]);",
         }) {
        EXPECT_FALSE(levelsetWarnings(code).empty()) << "silent on: " << code;
    }
}

TEST(LevelSet, InfinityIsASampleNotAMalformedField) {
    // INF is BOSL2's name for 1/0, not a builtin, so each script defines it.
    // #744 on BelfrySCAD: a metaball field is 1/0 where a grid point lands on
    // a centre. The field is rectangular; INF made it read as malformed and
    // nothing was drawn. A metaball r/d around the origin, centre sample INF:
    // [1, INF] is the ball of radius r.
    const std::string field =
        "INF = 1/0; N = 21; H = 10;\nfunction co(t) = -H + 2*H*t/(N-1);\n"
        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      let(d = norm([co(i), co(j), co(k)])) d == 0 ? INF : 6 / d ]]];\n";
    const std::vector<std::string> w =
        levelsetWarnings(field + "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=[1, INF]);");
    EXPECT_TRUE(w.empty()) << w.front();
    Evaluated e = evalSrc(field + "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=[1, INF]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 6 * 6 * 6;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.05 * analytic);
    EXPECT_EQ(soleBody(e).Genus(), 0);

    // -INF keeps its sign: the same ball, as a field that is -INF at the centre.
    Evaluated neg = evalSrc(
        "INF = 1/0; N = 21; H = 10;\nfunction co(t) = -H + 2*H*t/(N-1);\n"
        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      let(d = norm([co(i), co(j), co(k)])) d == 0 ? -INF : -6 / d ]]];\n"
        "levelset(f, bounds=[[-H,-H,-H],[H,H,H]], isovalue=-1);");
    ASSERT_EQ(neg.bodies.size(), 1u);
    EXPECT_NEAR(soleBody(neg).Volume(), analytic, 0.05 * analytic);

    // And the 2D reader the same way.
    EXPECT_TRUE(levelsetWarnings(
                    "INF = 1/0; f = [for (i=[-5:5]) [for (j=[-5:5]) let(d = norm([i,j])) d == 0 ? INF : 3 / d]];\n"
                    "levelset(f, bounds=[[-5,-5],[5,5]], isovalue=[1, INF]);")
                    .empty());
}

TEST(LevelSet, NanIsStillAMalformedField) {
    EXPECT_FALSE(levelsetWarnings(
                     "levelset([[[1,2],[3,0/0]],[[5,6],[7,8]]], bounds=[[0,0,0],[1,1,1]]);").empty());
}

TEST(LevelSet, AFunctionReturningMinusInfinityIsFarBelowNotFarAbove) {
    // Every non-finite value used to become +DBL_MAX, so -INF counted as
    // ABOVE every isovalue -- outside a scalar one. -INF over a ball of
    // radius 6 and 0 elsewhere: at or below -1 is that ball, not nothing.
    const std::string src =
        "INF = 1/0; levelset(function(x,y,z) norm([x,y,z]) < 6 ? -INF : 0,\n"
        "         bounds=[[-10,-10,-10],[10,10,10]], isovalue=-1, edge=0.5);";
    EXPECT_TRUE(levelsetWarnings(src).empty());
    Evaluated e = evalSrc(src);
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 6 * 6 * 6;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.1 * analytic);
}

TEST(LevelSet, AnIsovalueNearTheLargestNumberStillCounts) {
    // The distance to it overflowed, and the mesh had points that were no
    // numbers. A corner sample of -INF, or one of INF, in a field of 0.
    const std::string box = "bounds=[[0,0,0],[1,1,1]]";
    const auto field = [](const std::string& corner) {
        return "[for(i=[0:2])[for(j=[0:2])[for(k=[0:2]) i+j+k==6 ? " + corner + " : 0]]], ";
    };
    Evaluated all = evalSrc("levelset(" + field("-1/0") + box + ", isovalue=1.7e308);");
    ASSERT_EQ(all.bodies.size(), 1u);
    EXPECT_NEAR(soleBody(all).Volume(), 1.0, 1e-12);
    // Outside at the corner only. Half way at least, so at most a tetrahedron
    // of side 1/2 is cut off, and it is not nothing.
    Evaluated most = evalSrc("levelset(" + field("1/0") + box + ", isovalue=1.5e308);");
    ASSERT_EQ(most.bodies.size(), 1u);
    EXPECT_LT(soleBody(most).Volume(), 1.0 - 1e-6);
    EXPECT_GE(soleBody(most).Volume(), 1.0 - 1.0 / 48 - 1e-12);
}

TEST(LevelSet, ASampleInsideByNextToNothingIsNoSolid) {
    // The surface goes round the sample at no distance from it: a body of one
    // point, or a sheet, without volume.
    for (const char* in : {"i==0&&j==0&&k==0", "i==1&&j==1&&k==1", "k==1"}) {
        Evaluated e = evalSrc(std::string("levelset([for(i=[0:2])[for(j=[0:2])[for(k=[0:2]) ") + in +
                              " ? -1e-300 : 1]]], bounds=[[0,0,0],[1,1,1]]);");
        EXPECT_TRUE(e.bodies.empty()) << in;
    }
}

TEST(LevelSet, ABoxThatNearlyReachesTheLargestNumberWarns) {
    const std::vector<std::string> w =
        levelsetWarnings("levelset([[[-1,-1],[-1,-1]],[[-1,-1],[-1,-1]]], bounds=[[0,0,0],[1.7e308,1,1]]);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("could not build a closed mesh"), std::string::npos) << w[0];
}

// -- levelset, function form ----------------------------------------------
//
// Same builtin, field given as function(x,y,z) instead of a grid. Slower --
// a closure call per sample, and canParallel must be false because the
// evaluator would otherwise be called back from Manifold's worker threads --
// but MORE accurate, because Manifold picks its own sample points and can
// snap toward the true surface instead of interpolating a fixed lattice.
//
// Measured at matched resolution, sphere against analytic:
//    50^3   grid 0.23s (-0.244%)   function 0.32s (-0.103%)
//   100^3   grid 1.06s (-0.059%)   function 1.91s (-0.025%)

TEST(LevelSetFn, AFunctionFieldGivesTheSameSphere) {
    Evaluated e = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
        "bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=1.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 20 * 20 * 20;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.01 * analytic);
    EXPECT_EQ(soleBody(e).Genus(), 0);
}

TEST(LevelSetFn, AgreesWithTheGridFormOnTheSameField) {
    // The two intakes must describe the same solid; they differ only in how
    // finely they can resolve it.
    Evaluated grid = evalSrc(sphereFieldSrc(50, 30) +
                              "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20);");
    Evaluated fn = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
        "bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=" +
        std::to_string(60.0 / 49.0) + ");");
    ASSERT_EQ(grid.bodies.size(), 1u);
    ASSERT_EQ(fn.bodies.size(), 1u);
    EXPECT_EQ(soleBody(fn).Genus(), soleBody(grid).Genus());
    EXPECT_NEAR(soleBody(fn).Volume(), soleBody(grid).Volume(),
                0.01 * soleBody(grid).Volume());
}

TEST(LevelSetFn, TopologyIsFoundFromAFunctionToo) {
    Evaluated e = evalSrc(
        "levelset(function(x,y,z) let(q = sqrt(x*x+y*y) - 15) sqrt(q*q + z*z), "
        "bounds=[[-30,-30,-30],[30,30,30]], isovalue=6, edge=1.2);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Genus(), 1);
}

TEST(LevelSetFn, AFunctionFieldRequiresEdge) {
    // There is no grid to infer spacing from, and the cost is CUBIC in it --
    // guessing would silently produce either a useless mesh or a ten-minute
    // one. Making the caller say is the safer failure.
    const std::vector<std::string> w = levelsetWarnings(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), bounds=[[-1,-1,-1],[1,1,1]]);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("edge="), std::string::npos) << w[0];
}

// edge= as one spacing per axis (#729 on BelfrySCAD), as BOSL2's
// isosurface() takes voxel_size. LevelSet itself takes one edge length, so
// the field is squashed to unit spacing and the mesh stretched back.

TEST(LevelSetFn, AnEqualVectorEdgeMatchesTheNumber) {
    const std::string f = "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
                          "bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=";
    Evaluated num = evalSrc(f + "1.5);");
    Evaluated vec = evalSrc(f + "[1.5,1.5,1.5]);");
    ASSERT_EQ(num.bodies.size(), 1u);
    ASSERT_EQ(vec.bodies.size(), 1u);
    EXPECT_EQ(soleBody(vec).NumTri(), soleBody(num).NumTri());
    EXPECT_NEAR(soleBody(vec).Volume(), soleBody(num).Volume(), 1e-9 * soleBody(num).Volume());
}

TEST(LevelSetFn, AVectorEdgeIsExactlyAStretchedLattice) {
    // A sphere stretched 4x in z, sampled 4x coarser in z, is the sphere's
    // own mesh stretched: a vertex is a linear interpolation along a lattice
    // edge, and that commutes with an axis scale. So the volume is exactly
    // 4x, not merely close -- anything else means the lattice is not the
    // one asked for.
    Evaluated sphere = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
        "bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=1.5);");
    Evaluated tall = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z/16), "
        "bounds=[[-30,-30,-120],[30,30,120]], isovalue=20, edge=[1.5,1.5,6]);");
    ASSERT_EQ(sphere.bodies.size(), 1u);
    ASSERT_EQ(tall.bodies.size(), 1u);
    EXPECT_EQ(soleBody(tall).NumTri(), soleBody(sphere).NumTri());
    EXPECT_NEAR(soleBody(tall).Volume(), 4.0 * soleBody(sphere).Volume(), 1e-6 * soleBody(tall).Volume());
    EXPECT_EQ(soleBody(tall).Genus(), 0);
}

TEST(LevelSetFn, AVectorEdgeAlsoAppliesToAGrid) {
    // Compared with an isotropic resample, not the default: the default
    // marches the grid itself, which is a different mesher.
    Evaluated fine = evalSrc(sphereFieldSrc(50, 30) +
                              "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=1.2);");
    Evaluated coarseZ = evalSrc(sphereFieldSrc(50, 30) +
                                 "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20, edge=[1.2,1.2,4]);");
    ASSERT_EQ(coarseZ.bodies.size(), 1u);
    EXPECT_LT(soleBody(coarseZ).NumTri(), soleBody(fine).NumTri() * 3 / 4);  // measured 56%
    EXPECT_NEAR(soleBody(coarseZ).Volume(), soleBody(fine).Volume(), 0.03 * soleBody(fine).Volume());
}

TEST(LevelSetFn, AVectorEdgeIn2DSetsEachAxis) {
    // A circle sampled finely in x and coarsely in y has fewer contour
    // points than one sampled finely in both, and still the circle's area.
    const std::string f = "levelset(function(x,y) sqrt(x*x+y*y), "
                          "bounds=[[-30,-30],[30,30]], isovalue=20, edge=";
    Evaluated fine = evalSrc(f + "0.5);");
    Evaluated mixed = evalSrc(f + "[0.5,3]);");
    ASSERT_EQ(mixed.bodies.size(), 1u);
    ASSERT_TRUE(mixed.bodies[0].section);
    EXPECT_LT(mixed.bodies[0].section->NumVert(), fine.bodies[0].section->NumVert());
    const double circle = 3.14159265358979 * 400;
    EXPECT_NEAR(mixed.bodies[0].section->Area(), circle, 0.02 * circle);
}

TEST(LevelSetFn, AVectorEdgeOfTheWrongSizeWarns) {
    for (const char* bad : {"[1,1]", "[1,1,0]", "[1,1,-2]", "[1,\"a\",1]"}) {
        const std::vector<std::string> w = levelsetWarnings(
            std::string("levelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
                        "bounds=[[-3,-3,-3],[3,3,3]], isovalue=2, edge=") + bad + ");");
        ASSERT_GE(w.size(), 1u) << bad;
        EXPECT_NE(w[0].find("[ex, ey, ez]"), std::string::npos) << bad << ": " << w[0];
    }
}

TEST(LevelSetFn, SupportedFeatureSaysAVectorEdgeWorks) {
    // Level 2 is how a library such as BOSL2 tells a build with per-axis
    // edge= from one that would reject it; level 3, one that places a
    // field array from edge= alone (#749 on BelfrySCAD).
    std::vector<std::string> out;
    evalSrc("echo(supported_feature(\"levelset\"));", [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u);
    EXPECT_NE(out[0].find("3"), std::string::npos) << out[0];
}

TEST(LevelSetFn, AFunctionOfTheWrongArityWarns) {
    // One parameter is wrong for either dimension, so the message names both.
    const std::vector<std::string> one = levelsetWarnings(
        "levelset(function(p) 1, bounds=[[-1,-1,-1],[1,1,1]], edge=0.5);");
    ASSERT_EQ(one.size(), 1u);
    EXPECT_NE(one[0].find("function(x,y)"), std::string::npos) << one[0];

    // Two parameters is right for 2D and wrong for 3D, which is only
    // knowable once `bounds` has been read -- hence a second, later check.
    const std::vector<std::string> two = levelsetWarnings(
        "levelset(function(x,y) x, bounds=[[-1,-1,-1],[1,1,1]], edge=0.5);");
    ASSERT_EQ(two.size(), 1u);
    EXPECT_NE(two[0].find("three parameters"), std::string::npos) << two[0];
}

TEST(LevelSetFn, AFieldFunctionCanCaptureOuterVariables) {
    Evaluated e = evalSrc(
        "r = 20;\nlevelset(function(x,y,z) sqrt(x*x+y*y+z*z), "
        "bounds=[[-30,-30,-30],[30,30,30]], isovalue=r, edge=1.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(soleBody(e).Volume(), 4.0 / 3.0 * 3.14159265358979 * 8000, 400.0);
}

TEST(LevelSet, AnExplicitlyUndefIsovalueFallsBackToTheDefault) {
    // Same rule as linear_solve's b, and for the same reason: a wrapper
    // with a fixed signature forwards every parameter, undef included.
    Evaluated withUndef = evalSrc(sphereFieldSrc(30, 30) +
                                   "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=undef);");
    Evaluated withZero = evalSrc(sphereFieldSrc(30, 30) +
                                  "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=0);");
    EXPECT_EQ(withUndef.bodies.size(), withZero.bodies.size());
    EXPECT_TRUE(levelsetWarnings(sphereFieldSrc(30, 30) +
                                  "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=undef);")
                    .empty());
}

// -- levelset: bounded isovalue ranges -------------------------------------
//
// isovalue is unified as a band: a scalar v means [-INF, v] ("at or below",
// the distance-field reading), a range means BETWEEN, and [lo, INF] is
// BOSL2's "at or above" idiom. One LevelSet pass either way -- a bounded
// range could be had as difference(levelset(hi), levelset(lo)), but that
// meshes twice and then booleans.

TEST(LevelSetRange, ABoundedRangeGivesAShell) {
    Evaluated e = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), bounds=[[-30,-30,-30],[30,30,30]], "
        "isovalue=[15,20], edge=1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * (8000 - 3375);
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.01 * analytic);
    EXPECT_EQ(soleBody(e).Genus(), -1);   // hollow: a void inside
}

TEST(LevelSetRange, AnOpenEndedRangeIsBosl2sIdiom) {
    // BOSL2 passes [isovalue, INF] to mean "at or above", the opposite of
    // our scalar default. A caller forwarding BOSL2's own argument gets
    // BOSL2's own semantics with no translation and no invert.
    Evaluated e = evalSrc(
        "levelset(function(x,y,z) sqrt(x*x+y*y+z*z), bounds=[[-30,-30,-30],[30,30,30]], "
        "isovalue=[20,1e18], edge=1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double expect = 60.0 * 60.0 * 60.0 - 4.0 / 3.0 * 3.14159265358979 * 8000;
    EXPECT_NEAR(soleBody(e).Volume(), expect, 0.01 * expect);
}

TEST(LevelSetRange, ABackwardsRangeWarns) {
    EXPECT_FALSE(levelsetWarnings("levelset(function(x,y,z) x, bounds=[[-1,-1,-1],[1,1,1]], "
                                   "isovalue=[5,1], edge=0.5);")
                     .empty());
}

// -- levelset: 2D ----------------------------------------------------------
//
// CrossSection has no contour extraction, so the contours come from marching
// squares here and are handed to CrossSection(Polygons, FillRule). 2D or 3D
// is decided by `bounds`, not guessed from the field.

TEST(LevelSet2d, AFunctionFieldGivesADisc) {
    Evaluated e = evalSrc(
        "levelset(function(x,y) sqrt(x*x+y*y), bounds=[[-30,-30],[30,30]], isovalue=20, edge=0.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 3.14159265358979 * 400, 1.0);
}

TEST(LevelSet2d, AGridFieldGivesTheSameDisc) {
    Evaluated e = evalSrc(
        "N = 121;\nfunction co(t) = -30 + 60*t/(N-1);\n"
        "plane = [for (i=[0:N-1]) [for (j=[0:N-1]) sqrt(co(i)*co(i) + co(j)*co(j)) ]];\n"
        "levelset(plane, bounds=[[-30,-30],[30,30]], isovalue=20);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 3.14159265358979 * 400, 1.0);
}

TEST(LevelSet2d, ARangeGivesAnAnnulusWithARealHole) {
    Evaluated e = evalSrc(
        "levelset(function(x,y) sqrt(x*x+y*y), bounds=[[-30,-30],[30,30]], "
        "isovalue=[15,20], edge=0.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_NEAR(e.bodies[0].section->Area(), 3.14159265358979 * 175, 1.0);
    EXPECT_EQ(e.bodies[0].section->NumContour(), 2u);   // outer + hole
}

TEST(LevelSet2d, AContourRunningOffTheBoxIsClippedExactly) {
    // The padded ring sits a spacing outside the box, so a contour that meets
    // the edge lands out in the padding. Measured before clipping: a
    // half-plane came out 0.9 * spacing too big along every side it touched,
    // an O(h) error where a closed contour is O(h^2). Clipping to `bounds`
    // removes exactly that, and the answer becomes resolution-independent.
    for (const char* edge : {"1", "0.5", "0.25"}) {
        Evaluated e = evalSrc(std::string("levelset(function(x,y) x, bounds=[[-20,-20],[20,20]], "
                                           "isovalue=[-1e18,0], edge=") +
                               edge + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << "edge=" << edge;
        EXPECT_NEAR(e.bodies[0].section->Area(), 800.0, 1e-6) << "edge=" << edge;
    }
}

TEST(LevelSet2d, IndexOrderIsXThenY) {
    // Asymmetric on purpose: a symmetric field passes even transposed.
    Evaluated e = evalSrc(
        "levelset(function(x,y) max(abs(x)/5, abs(y)/15), bounds=[[-30,-30],[30,30]], "
        "isovalue=1, edge=0.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Rect r = e.bodies[0].section->Bounds();
    EXPECT_NEAR(r.max.x, 5.0, 0.6);
    EXPECT_NEAR(r.max.y, 15.0, 0.6);
}

TEST(LevelSet2d, SeparateBlobsStaySeparate) {
    Evaluated e = evalSrc(
        "levelset(function(x,y) min(norm([x-12,y]), norm([x+12,y])), "
        "bounds=[[-30,-30],[30,30]], isovalue=8, edge=0.5);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(e.bodies[0].section->NumContour(), 2u);
    EXPECT_NEAR(e.bodies[0].section->Area(), 2 * 3.14159265358979 * 64, 1.5);
}

TEST(LevelSet2d, A2dFunctionWithA3dBoundsWarns) {
    EXPECT_FALSE(levelsetWarnings("levelset(function(x,y) x, bounds=[[-1,-1,-1],[1,1,1]], edge=0.5);")
                     .empty());
}

TEST(LevelSet2d, A3dArrayWithA2dBoundsWarns) {
    EXPECT_FALSE(levelsetWarnings("levelset([[[1,2],[3,4]],[[5,6],[7,8]]], bounds=[[0,0],[1,1]]);")
                     .empty());
}

TEST(LevelSet, ASurfaceMeetingTheBoxIsCutCleanly) {
    // Manifold closes the mesh where the surface reaches the edge of the box
    // it is given, and that closure follows the SAMPLE LATTICE -- a visible
    // staircase on anything that touches the boundary. A gyroid touches it
    // everywhere, which is how this was found: the shape looked ragged next
    // to BOSL2's isosurface() of the same field.
    //
    // Sampling a padded box and cutting back makes the cut a plane. The
    // numeric form of that: a half-space is EXACTLY half the box, at every
    // resolution. Before the fix it was resolution-dependent.
    //
    // The 2D path had this fixed already (clipToBounds); 3D did not, because
    // 2D was the case that got measured at the time.
    for (const char* edge : {"2", "1", "0.5"}) {
        Evaluated e = evalSrc(std::string("levelset(function(x,y,z) x, "
                                           "bounds=[[-20,-20,-20],[20,20,20]], "
                                           "isovalue=[-1e18,0], edge=") +
                               edge + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << "edge=" << edge;
        EXPECT_NEAR(soleBody(e).Volume(), 32000.0, 1e-6) << "edge=" << edge;
    }
}

TEST(LevelSet, PaddingDoesNotDisturbAShapeInsideTheBox) {
    // The padding is sampled outside the requested bounds, so a shape that
    // never reaches the boundary must come out exactly as before.
    Evaluated e = evalSrc(sphereFieldSrc(50, 30) +
                           "levelset(f, bounds=[[-30,-30,-30],[30,30,30]], isovalue=20);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 8000;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.01 * analytic);
    EXPECT_EQ(soleBody(e).Genus(), 0);
}

TEST(LevelSet, AGridFieldIsAlsoCutCleanlyAtTheBox) {
    // The grid intake cannot sample beyond its data, so past the block the
    // sampler clamps -- the edge values run on into the padding -- and the
    // clip to the bounds makes the cut. It used to read "outside" there
    // instead, which closed the surface AT the box face along Manifold's
    // lattice: a waffle-textured staircase inside the bounds that the clip
    // could not reach (#745 on BelfrySCAD). This test then needed one
    // sample layer of slack; a clean cut needs none.
    for (const char* edge : {"", ", edge=2", ", edge=[1,2,0.5]"}) {
        Evaluated e = evalSrc(
            std::string("N = 41;\nfunction co(t) = -20 + 40*t/(N-1);\n"
                        "f = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1]) co(i) ]]];\n"
                        "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=[-1e18,0]") + edge + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << edge;
        EXPECT_NEAR(soleBody(e).Volume(), 32000.0, 1e-6) << edge;
    }
    // And a curved surface the box cuts through: a sphere of radius 25 in a
    // box of half-width 20. The faces lying flat on x=20 together make the
    // full disc the plane cuts, not a staircase short of it.
    Evaluated s = evalSrc(sphereFieldSrc(41, 20) +
                           "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=25);");
    ASSERT_EQ(s.bodies.size(), 1u);
    const manifold::MeshGL m = soleBody(s).GetMeshGL();
    double capArea = 0;
    for (size_t t = 0; t + 2 < m.triVerts.size(); t += 3) {
        manifold::vec3 p[3];
        for (int k = 0; k < 3; ++k) {
            const size_t v = static_cast<size_t>(m.triVerts[t + static_cast<size_t>(k)]) * m.numProp;
            p[k] = manifold::vec3(m.vertProperties[v], m.vertProperties[v + 1], m.vertProperties[v + 2]);
        }
        if (std::abs(p[0].x - 20) < 1e-6 && std::abs(p[1].x - 20) < 1e-6 && std::abs(p[2].x - 20) < 1e-6)
            capArea += 0.5 * manifold::la::length(manifold::la::cross(p[1] - p[0], p[2] - p[0]));
    }
    // The plane x=20 cuts the sphere in a disc of radius sqrt(25^2 - 20^2)
    // = 15, which fits inside the 40x40 face.
    const double r = 15.0;
    EXPECT_NEAR(capArea, 3.14159265358979 * r * r, 0.03 * 3.14159265358979 * r * r);
}

TEST(LevelSetFn, VerticesInterpolateAsBOSL2Does) {
    // #745 on BelfrySCAD, second round: a function field is sampled onto a
    // regular grid and marched, as BOSL2's isosurface() does, rather than
    // meshed by Manifold::LevelSet, whose body-centred lattice shaded as
    // dimples. Vertices are interpolated linearly along grid edges, so they
    // are near the surface, not on it: the 1/r field at edge=2 is where that
    // is worst. A per-axis edge must mesh as well as a plain one.
    for (const char* edge : {"2", "[1,2,0.4]"}) {
        Evaluated e = evalSrc(std::string("levelset(function(x,y,z) 5 / norm([x,y,z]), "
                                           "bounds=[[-8,-8,-8],[8,8,8]], isovalue=[1, 1/0], edge=") +
                               edge + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << edge;
        const manifold::MeshGL m = soleBody(e).GetMeshGL();
        double worst = 0;
        for (size_t v = 0; v + 2 < m.vertProperties.size(); v += m.numProp)
            worst = std::max(worst, std::abs(manifold::la::length(manifold::vec3(m.vertProperties[v], m.vertProperties[v + 1],
                                                                       m.vertProperties[v + 2])) - 5.0));
        EXPECT_LT(worst, 0.3) << edge;
        EXPECT_EQ(soleBody(e).Genus(), 0) << edge;
    }
}

// -- levelset, grid marched directly ---------------------------------------
//
// At its own spacing a grid is marched as it stands (marchingCubes), not
// resampled through Manifold's body-centred lattice -- which meshed a
// trilinear blend of the data and left #745 on BelfrySCAD's metaballs more
// faceted than BOSL2's isosurface(). The signature of marching the grid: a
// vertex sits on a grid EDGE, so at least two of its coordinates are grid
// lines. Manifold's lattice puts most of them on diagonals. The mesher also
// falls back to resampling if Manifold ever refused its mesh, and this is
// what would catch that happening silently.

namespace {

// Fraction of the body's vertices with two or more coordinates on the grid
// lines lo + i*h. Polygons of 5+ sides get a centroid vertex, which does not
// qualify, so marching the grid scores 0.66-0.81 on the fields below.
// Resampling at an edge 1e-6 away from the grid's scores 0.001-0.024.
double onGridLines(const manifold::Manifold& m, manifold::vec3 lo, manifold::vec3 h) {
    const manifold::MeshGL g = m.GetMeshGL();
    size_t on = 0, all = 0;
    for (size_t v = 0; v + 2 < g.vertProperties.size(); v += g.numProp, ++all) {
        int lines = 0;
        for (int a = 0; a < 3; ++a) {
            const double t = (g.vertProperties[v + static_cast<size_t>(a)] - lo[a]) / h[a];
            lines += std::abs(t - std::round(t)) < 1e-4;
        }
        on += lines >= 2;
    }
    return all ? static_cast<double>(on) / static_cast<double>(all) : 0.0;
}

} // namespace

TEST(LevelSetGrid, TheDefaultMarchesTheGridItself) {
    Evaluated e = evalSrc(sphereFieldSrc(41, 20) +
                           "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=15);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(-20.0), manifold::vec3(1.0)), 0.5);
    EXPECT_EQ(soleBody(e).Genus(), 0);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 15 * 15 * 15;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.01 * analytic);
    // And edge= naming the grid's own spacing is the same request.
    Evaluated same = evalSrc(sphereFieldSrc(41, 20) +
                              "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=15, edge=[1,1,1]);");
    ASSERT_EQ(same.bodies.size(), 1u);
    EXPECT_EQ(soleBody(same).NumTri(), soleBody(e).NumTri());
}

TEST(LevelSetGrid, EdgeWithoutBoundsCentresTheGridOnTheOrigin) {
    // #749 on BelfrySCAD: edge= alone places a field array, its samples
    // edge apart and centred on the origin, as BOSL2's isosurface() places
    // an array given voxel_size. Same mesh as the explicit bounds.
    Evaluated e = evalSrc(sphereFieldSrc(41, 20) + "levelset(f, isovalue=15, edge=1);");
    Evaluated ref = evalSrc(sphereFieldSrc(41, 20) +
                             "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=15);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_EQ(ref.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).NumTri(), soleBody(ref).NumTri());
    EXPECT_NEAR(soleBody(e).Volume(), soleBody(ref).Volume(), 1e-9 * soleBody(ref).Volume());
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(-20.0), manifold::vec3(1.0)), 0.5);
}

TEST(LevelSetGrid, AVectorEdgeWithoutBoundsSpacesEachAxis) {
    // Every sample inside, so the solid is the whole box: 5 x 3 x 4 samples
    // at [1, 2, 0.5] span 4 x 4 x 1.5, centred.
    Evaluated e = evalSrc("f = [for (i=[0:4]) [for (j=[0:2]) [for (k=[0:3]) -1 ]]];\n"
                           "levelset(f, edge=[1, 2, 0.5]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box b = soleBody(e).BoundingBox();
    EXPECT_NEAR(b.min.x, -2.0, 1e-9); EXPECT_NEAR(b.max.x, 2.0, 1e-9);
    EXPECT_NEAR(b.min.y, -2.0, 1e-9); EXPECT_NEAR(b.max.y, 2.0, 1e-9);
    EXPECT_NEAR(b.min.z, -0.75, 1e-9); EXPECT_NEAR(b.max.z, 0.75, 1e-9);
}

TEST(LevelSetGrid, AFunctionIsMarchedOnAGridLandingOnTheBounds) {
    // Per-axis edge [1, 2, 0.4] over a 12 x 16 x 7 box: x and y divide it,
    // z does not (17.5 cells), so z is shrunk to 7/18 -- never coarsened --
    // and the grid's last nodes lie exactly on the box. Every vertex is then
    // on a grid edge.
    Evaluated e = evalSrc("levelset(function(x,y,z) 5 / norm([x,y,z]), isovalue=[1, 1/0], "
                           "bounds=[[-6,-8,0],[6,8,7]], edge=[1,2,0.4]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(-6, -8, 0), manifold::vec3(1, 2, 7.0 / 18.0)), 0.5);
}

TEST(LevelSetGrid, AnArrayAtAnotherEdgeIsResampledOntoAGridLandingOnTheBounds) {
    // #745 on BelfrySCAD: an array resampled at an edge= not dividing the box
    // cut faces that did not follow the rest of the surface, since
    // LevelSet's lattice did not land on the box. 40/2.7 is 14.8 cells, so
    // the grid is 15 cells of 40/15 and the cut faces are its own.
    Evaluated e = evalSrc(sphereFieldSrc(41, 20) +
                           "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=25, edge=2.7);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(-20.0), manifold::vec3(40.0 / 15.0)), 0.5);
}

TEST(LevelSetGrid, A2DFieldArrayIsPlacedByEdgeToo) {
    // field[i][j] says 2D without a bounds to say so.
    Evaluated e = evalSrc("f = [for (i=[0:4]) [for (j=[0:2]) -1 ]];\nlevelset(f, edge=2);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const manifold::Rect r = e.bodies[0].section->Bounds();
    EXPECT_NEAR(r.min.x, -4.0, 1e-9); EXPECT_NEAR(r.max.x, 4.0, 1e-9);
    EXPECT_NEAR(r.min.y, -2.0, 1e-9); EXPECT_NEAR(r.max.y, 2.0, 1e-9);
}

TEST(LevelSetGrid, A2DGridIsResampledAtADifferentEdge) {
    // As in 3D: edge= beside bounds re-samples the plane (bilinearly), where
    // it used to be ignored. A cone sampled every 2, contoured at r=7.
    const std::string field =
        "f = [for (i=[0:10]) [for (j=[0:10]) let(x=-10+2*i, y=-10+2*j) sqrt(x*x+y*y) ]];\n";
    const std::string box = "bounds=[[-10,-10],[10,10]], isovalue=7";
    Evaluated own = evalSrc(field + "levelset(f, " + box + ");");
    Evaluated same = evalSrc(field + "levelset(f, " + box + ", edge=2);");
    Evaluated fine = evalSrc(field + "levelset(f, " + box + ", edge=0.25);");
    for (Evaluated* e : {&own, &same, &fine}) {
        ASSERT_EQ(e->bodies.size(), 1u);
        ASSERT_TRUE(e->bodies[0].section.has_value());
    }
    EXPECT_EQ(same.bodies[0].section->NumVert(), own.bodies[0].section->NumVert());
    EXPECT_GT(fine.bodies[0].section->NumVert(), 4 * own.bodies[0].section->NumVert());
    const double disc = 3.14159265358979 * 49;
    EXPECT_NEAR(fine.bodies[0].section->Area(), disc, 0.03 * disc);
}

TEST(LevelSetGrid, NeitherBoundsNorEdgeSaysWhatIsMissing) {
    const std::vector<std::string> w =
        levelsetWarnings("f = [for (i=[0:4]) [for (j=[0:2]) [for (k=[0:3]) -1 ]]];\nlevelset(f);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("bounds=, or edge="), std::string::npos) << w[0];
    // A function field has no sizes to infer from: bounds stays required.
    const std::vector<std::string> fw =
        levelsetWarnings("levelset(function(x,y,z) x, edge=1);");
    ASSERT_EQ(fw.size(), 1u);
    EXPECT_NE(fw[0].find("bounds must be"), std::string::npos) << fw[0];
}

TEST(LevelSetGrid, ADifferentEdgeStillResamples) {
    Evaluated e = evalSrc(sphereFieldSrc(41, 20) +
                           "levelset(f, bounds=[[-20,-20,-20],[20,20,20]], isovalue=15, edge=0.7);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_LT(onGridLines(soleBody(e), manifold::vec3(-20.0), manifold::vec3(1.0)), 0.1);
}

TEST(LevelSetGrid, SaddlesEverywhereStillCloseTheMesh) {
    // Random samples: ambiguous faces in every direction, which is where a
    // per-cell table cracks. A crack would fail Manifold's check and fall
    // back to resampling, so the vertices would leave the grid lines.
    for (const char* iso : {"0", "[-0.3, 0.4], invert=true"}) {
        Evaluated e = evalSrc(std::string("r = rands(-1, 1, 20*20*20, 42);\n"
                                          "f = [for (i=[0:19]) [for (j=[0:19]) [for (k=[0:19]) r[(i*20+j)*20+k] ]]];\n"
                                          "levelset(f, bounds=[[0,0,0],[19,19,19]], isovalue=") + iso + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << iso;
        EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(0.0), manifold::vec3(1.0)), 0.5) << iso;
        EXPECT_GT(soleBody(e).Volume(), 0.0) << iso;
    }
}

TEST(LevelSetGrid, SamplesExactlyOnTheIsovalueStayManifold) {
    // Integer data at an integer isovalue: crossings land ON grid corners,
    // so several edges share a vertex position. The old resample of this
    // exported 4 non-manifold edges and 2 duplicate faces.
    Evaluated e = evalSrc(
        "f = [for (i=[0:9]) [for (j=[0:9]) [for (k=[0:9]) (i+j+k) % 3 ]]];\n"
        "levelset(f, bounds=[[0,0,0],[9,9,9]], isovalue=1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Status(), manifold::Manifold::Error::NoError);
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(0.0), manifold::vec3(1.0)), 0.5);
}

TEST(LevelSetGrid, UnequalSpacingPerAxisIsMarchedAsIs) {
    // 31 samples over 20 x 40 x 10: three different spacings, no common edge
    // to resample at. A unit-ball field becomes an ellipsoid of semi-axes
    // 8, 16 and 4 at isovalue 0.8.
    Evaluated e = evalSrc(
        "N = 31;\nf = [for (i=[0:N-1]) [for (j=[0:N-1]) [for (k=[0:N-1])\n"
        "      norm([(i-15)/15, (j-15)/15, (k-15)/15]) ]]];\n"
        "levelset(f, bounds=[[-10,-20,-5],[10,20,5]], isovalue=0.8);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_GT(onGridLines(soleBody(e), manifold::vec3(-10, -20, -5), manifold::vec3(20.0 / 30, 40.0 / 30, 10.0 / 30)),
              0.5);
    const double analytic = 4.0 / 3.0 * 3.14159265358979 * 8 * 16 * 4;
    EXPECT_NEAR(soleBody(e).Volume(), analytic, 0.02 * analytic);
}

// -- 2D union keeps every colour (bug report: "multiple colors inside a
// union(), only one color is used") -----------------------------------

namespace {

// (colour, area) per 2D body, in result order.
std::vector<std::pair<std::array<float, 4>, double>> colouredAreas(const std::vector<ColoredBody>& bodies) {
    std::vector<std::pair<std::array<float, 4>, double>> out;
    for (const ColoredBody& b : bodies) {
        if (!b.section) continue;
        out.emplace_back(b.color.value_or(std::array<float, 4>{0, 0, 0, 0}), b.section->Area());
    }
    return out;
}

constexpr std::array<float, 4> kRed{1, 0, 0, 1};
constexpr std::array<float, 4> kBlue{0, 0, 1, 1};

} // namespace

TEST(Union2dColor, KeepsOneBodyPerColour) {
    // A CrossSection has no per-edge provenance for attachTriColors to read
    // back afterwards, so 2D keeps colour by staying in separate parts.
    // Before this, both squares came out red -- the first child's colour
    // for the whole merged section, where OpenSCAD draws red AND blue.
    Evaluated e = evalSrc("union() { color(\"red\") square(10); color(\"blue\") translate([12,0]) square(10); }");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 2u);
    EXPECT_EQ(parts[0].first, kRed);
    EXPECT_EQ(parts[1].first, kBlue);
    EXPECT_NEAR(parts[0].second, 100.0, 1e-6);
    EXPECT_NEAR(parts[1].second, 100.0, 1e-6);
}

TEST(Union2dColor, OneColourStaysOneBody) {
    // Splitting per colour must not split per child: two red squares are
    // one red shape, as they always were.
    Evaluated e = evalSrc("union() { color(\"red\") square(10); color(\"red\") translate([12,0]) square(10); }");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 1u);
    EXPECT_EQ(parts[0].first, kRed);
    EXPECT_NEAR(parts[0].second, 200.0, 1e-6);
}

TEST(Union2dColor, AnUncolouredUnionIsStillASingleBody) {
    Evaluated e = evalSrc("union() { square(10); translate([12,0]) square(10); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_FALSE(e.bodies[0].color.has_value());
}

TEST(Union2dColor, TheLaterColourWinsAnOverlap) {
    // Painter's order, the same rule splitBodiesForExport applies to
    // overlapping 3D solids -- and what OpenSCAD's own preview shows.
    Evaluated e = evalSrc(
        "union() { color(\"red\") square(10); color(\"blue\") translate([5,5]) square(10); }");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 2u);
    EXPECT_EQ(parts[0].first, kRed);
    EXPECT_EQ(parts[1].first, kBlue);
    // Blue keeps its whole square; red is notched by the 5x5 overlap.
    EXPECT_NEAR(parts[1].second, 100.0, 1e-6);
    EXPECT_NEAR(parts[0].second, 75.0, 1e-6);
}

TEST(Union2dColor, DifferenceCutsEveryColouredPart) {
    Evaluated e = evalSrc(
        "difference() {"
        "  union() { color(\"red\") square(10); color(\"blue\") translate([10,0]) square(10); }"
        "  translate([5,0]) square(10);"
        "}");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 2u);
    // The cut spans both: 5 wide off red's right, 5 off blue's left.
    EXPECT_NEAR(parts[0].second, 50.0, 1e-6);
    EXPECT_NEAR(parts[1].second, 50.0, 1e-6);
}

TEST(Union2dColor, IntersectionKeepsColoursToo) {
    Evaluated e = evalSrc(
        "intersection() {"
        "  union() { color(\"red\") square(10); color(\"blue\") translate([10,0]) square(10); }"
        "  translate([5,0]) square(10);"
        "}");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 2u);
    EXPECT_EQ(parts[0].first, kRed);
    EXPECT_EQ(parts[1].first, kBlue);
    EXPECT_NEAR(parts[0].second, 50.0, 1e-6);
    EXPECT_NEAR(parts[1].second, 50.0, 1e-6);
}

TEST(Union2dColor, APartCutAwayEntirelyIsDropped) {
    Evaluated e = evalSrc(
        "difference() {"
        "  union() { color(\"red\") square(10); color(\"blue\") translate([20,0]) square(10); }"
        "  square(10);"
        "}");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 1u);
    EXPECT_EQ(parts[0].first, kBlue);
}

TEST(Union2dColor, ExtrudingAColouredUnionStillDropsColour) {
    // Not a bug, and checked against the real binary: OpenSCAD's own
    // linear_extrude of coloured 2D children draws the default colour too.
    // Splitting 2D by colour must not accidentally start colouring these.
    Evaluated e = evalSrc(
        "linear_extrude(5) union() { color(\"red\") square(10); color(\"blue\") translate([12,0]) square(10); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_FALSE(e.bodies[0].color.has_value());
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0, 1e-6);
}


// -- 3D colour survives a merge (BelfrySCAD #372) -------------------------

namespace {

std::set<std::array<float, 4>> distinctTriColors(const ColoredBody& b) {
    std::set<std::array<float, 4>> out;
    if (b.triColors) out.insert(b.triColors->begin(), b.triColors->end());
    return out;
}

} // namespace

TEST(Union3dColor, ColourAppliedToForwardedChildrenSurvivesTheMerge) {
    // The reported case, reduced out of BOSL2. Its stroke() colours what
    // it draws through exactly this shape -- a module that wraps FORWARDED
    // children in color(). The children were generated in the caller's
    // context, where there is no colour, so tagGenerated() recorded them as
    // uncoloured; color() then stamped cb.color and nothing else. After the
    // merge, attachTriColors had only run IDs to go on, every one of them
    // looked uncoloured, they all "matched", and the union kept the first
    // child's colour -- the whole model came out red.
    Evaluated e = evalSrc(
        "module setcolor(clr) { color(clr) children(); }\n"
        "union() {"
        "  setcolor(\"red\") cube(10);"
        "  translate([12,0,0]) cube(10);"
        "}");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].triColors.has_value());
    const auto colours = distinctTriColors(e.bodies[0]);
    EXPECT_EQ(colours.size(), 2u);
    EXPECT_EQ(colours.count(std::array<float, 4>{1, 0, 0, 1}), 1u);
}

TEST(Union3dColor, AnUncolouredChildDoesNotInheritTheColouredOne) {
    // perRunColor's fallback used to be cb.color -- the FIRST child's
    // colour -- so an uncoloured sibling looked identically coloured, the
    // "do the colours differ?" test said no, and nothing was tagged at all.
    Evaluated e = evalSrc(
        "union() { color(\"red\") cube(10); translate([12,0,0]) cube(10); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].triColors.has_value());
    const auto colours = distinctTriColors(e.bodies[0]);
    EXPECT_EQ(colours.size(), 2u);
    EXPECT_EQ(colours.count(std::array<float, 4>{1, 0, 0, 1}), 1u);
    // ... and the other half is the default, not red.
    for (const auto& c : colours) {
        if (c != std::array<float, 4>{1, 0, 0, 1}) EXPECT_NE(c[0], 1.0f);
    }
}

TEST(Union3dColor, EveryTriangleIsAccountedFor) {
    // triColors must index the body's CURRENT mesh exactly: the renderer
    // masks its vertex arrays with it, so a stale length is an IndexError
    // and a blank viewport, not a wrong colour.
    Evaluated e = evalSrc(
        "union() { color(\"red\") cube(10); color(\"blue\") translate([12,0,0]) cube(10); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].triColors.has_value());
    EXPECT_EQ(e.bodies[0].triColors->size(), e.bodies[0].body->GetMeshGL().triVerts.size() / 3);
}

TEST(Union3dColor, SimplifyDropsPerTriangleColoursRatherThanKeepingStaleOnes) {
    // Decimation changes the triangle count; an array indexed against the
    // old one cannot be salvaged, and handing it on crashes the renderer.
    Evaluated e = evalSrc(
        "simplify(0.5) union() {"
        "  color(\"red\") sphere(10, $fn=32);"
        "  color(\"blue\") translate([25,0,0]) sphere(10, $fn=32);"
        "}");
    ASSERT_FALSE(e.bodies.empty());
    for (const ColoredBody& b : e.bodies) {
        if (!b.body || !b.triColors) continue;
        EXPECT_EQ(b.triColors->size(), b.body->GetMeshGL().triVerts.size() / 3);
    }
}

// ColoredBody::knownEmpty: the emptiness test asks Manifold once and the
// answer rides along on the copies a transform makes, so a transform chain
// never materialises its child just to be asked "are you empty?". An empty
// body stays exempt from the dimension rules however deep it is buried.
TEST(MixedDimensions, EmptyBodyUnderTransformsStillDoesNotFixTheDimension) {
    EXPECT_TRUE(dimWarnings("union() { square(4); "
                            "translate([0,0,1]) rotate(10) scale(2) difference() { cube(1); cube(3, center=true); } }")
                    .empty());
    Evaluated e = evalSrc("translate([1,0,0]) translate([0,1,0]) cube(1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    // Set by the inner translate's own dimension check on the cube, then
    // carried through both transforms' struct copies.
    ASSERT_TRUE(e.bodies[0].knownEmpty.has_value());
    EXPECT_FALSE(*e.bodies[0].knownEmpty);
}

TEST(CsgTree, InnerNodeBodiesAreReleasedOnceTheParentHasConsumedThem) {
    Evaluated e = evalSrc("translate([1,0,0]) union() { cube(1); sphere(1); }");
    ASSERT_EQ(e.tree.size(), 1u);
    EXPECT_EQ(e.tree[0]->bodies.size(), 1u);
    ASSERT_EQ(e.tree[0]->children.size(), 1u);
    EXPECT_TRUE(e.tree[0]->children[0]->bodies.empty());
    for (const auto& leaf : e.tree[0]->children[0]->children) EXPECT_TRUE(leaf->bodies.empty());
    Evaluated plain = evalSrc("union() { cube(1); sphere(1); }"); // the union really was consumed first
    EXPECT_NEAR(e.bodies[0].body->Volume(), plain.bodies[0].body->Volume(), 1e-9);
}

// -- mesh_repair() ----------------------------------------------------------
//
// Issue #190, out of BelfrySCAD #521: a mesh that is almost closed is not a
// solid, and nothing in the language could make it one. The repair itself is
// repairMesh()'s, already covered in test_mesh_check.cpp; these cover the
// module -- that it reaches the raw soup polyhedron() keeps, that the result
// is a real solid, and that tolerance does what it claims.

namespace {
// A 20-cube with its lid left off: five faces, four boundary edges.
const char* kOpenCube =
    "polyhedron(points=[[-10,-10,-10],[10,-10,-10],[10,10,-10],[-10,10,-10],"
    "                   [-10,-10, 10],[10,-10, 10],[10,10, 10],[-10,10, 10]],"
    "           faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3]]);";
} // namespace

TEST(MeshRepairModule, TurnsAnOpenMeshIntoASolid) {
    // Unrepaired, polyhedron() cannot build a Manifold at all: it keeps the
    // triangle soup for display and leaves an EMPTY body behind.
    Evaluated broken = evalSrc(kOpenCube);
    ASSERT_EQ(broken.bodies.size(), 1u);
    EXPECT_TRUE(broken.bodies[0].rawMesh.has_value());
    EXPECT_DOUBLE_EQ(broken.bodies[0].body->Volume(), 0.0);

    Evaluated fixed = evalSrc(std::string("mesh_repair() ") + kOpenCube);
    ASSERT_EQ(fixed.bodies.size(), 1u);
    // The soup is gone: splitByRole() would otherwise keep pulling this
    // aside as un-CSG-able, which is the thing the repair just fixed.
    EXPECT_FALSE(fixed.bodies[0].rawMesh.has_value());
    EXPECT_NEAR(fixed.bodies[0].body->Volume(), 20.0 * 20 * 20, 1e-6);
    EXPECT_EQ(fixed.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
}

TEST(MeshRepairModule, TheResultCanTakePartInCSG) {
    // The whole point. An unrepaired open mesh is display-only.
    Evaluated cut = evalSrc(std::string("difference() { mesh_repair() ") + kOpenCube +
                            " cube(10, center=true); }");
    ASSERT_EQ(cut.bodies.size(), 1u);
    EXPECT_NEAR(cut.bodies[0].body->Volume(), 20.0 * 20 * 20 - 10.0 * 10 * 10, 1e-6);
}

TEST(MeshRepairModule, SaysWhatItDid) {
    std::string said;
    evalSrc(std::string("mesh_repair() ") + kOpenCube,
            [&](const std::string& m) { if (m.find("mesh_repair") != std::string::npos && said.empty()) said = m; });
    EXPECT_NE(said.find("hole filled"), std::string::npos) << said;
}

TEST(MeshRepairModule, LeavesAClosedMeshAloneAndSaysNothing) {
    const char* closed = "cube(10, center=true);";
    std::string said;
    Evaluated e = evalSrc(std::string("mesh_repair() ") + closed,
                          [&](const std::string& m) { if (said.empty()) said = m; });
    EXPECT_EQ(said, "");
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0, 1e-6);
}

TEST(MeshRepairModule, ToleranceWeldsVerticesThatTheDefaultLeavesSplit) {
    // Two cubes sharing a face, with the shared corners 1e-3 apart -- far
    // above GRID_FINE, so the default welds nothing and only hole filling
    // closes it. A tolerance covering the gap welds instead, and the two
    // routes are distinguishable by triangle count: filling ADDS faces.
    const char* split =
        "polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],"
        "                   [0,0,10],[10,0,10],[10,10,10],[0.001,10,10]],"
        "           faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3],[3,7,4,0]]);";
    Evaluated tight = evalSrc(std::string("mesh_repair() ") + split);
    Evaluated loose = evalSrc(std::string("mesh_repair(0.01) ") + split);
    ASSERT_EQ(tight.bodies.size(), 1u);
    ASSERT_EQ(loose.bodies.size(), 1u);
    // Both must end up solid; the looser weld should not need more geometry
    // than the tighter one.
    EXPECT_EQ(tight.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_EQ(loose.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_LE(loose.bodies[0].body->NumTri(), tight.bodies[0].body->NumTri());
    Evaluated named = evalSrc(std::string("mesh_repair(tolerance=0.01) ") + split);
    ASSERT_EQ(named.bodies.size(), 1u);
    EXPECT_EQ(named.bodies[0].body->NumTri(), loose.bodies[0].body->NumTri());
}

TEST(MeshRepairModule, RejectsANegativeTolerance) {
    // polyhedron() warns about the open mesh first, so pick out ours.
    std::string said;
    evalSrc(std::string("mesh_repair(-1) ") + kOpenCube,
            [&](const std::string& m) {
                if (said.empty() && m.find("mesh_repair") != std::string::npos) said = m;
            });
    EXPECT_NE(said.find("must not be negative"), std::string::npos) << said;
}

TEST(MeshRepairModule, IsAdvertisedBySupportedFeature) {
    // A portable script guards on the capability before calling the module,
    // since mesh_repair() is an extension and will not parse upstream.
    std::string said;
    evalSrc("echo(supported_feature(\"mesh-repair\"));",
            [&](const std::string& m) { if (said.empty()) said = m; });
    EXPECT_NE(said.find("1"), std::string::npos) << said;
}

// BelfrySCAD#1261: pieces of a 2D union that miss each other by rounding
// error alone are one shape, as they are on screen; a real gap stays a gap.
TEST(Union2d, PiecesMissingByRoundingErrorAreJoined) {
    const std::string pieces = "square(10); translate([10 + 3e-7, 0]) square([1, 10]);";
    Evaluated u = evalSrc("union() { " + pieces + " }");
    ASSERT_EQ(u.bodies.size(), 1u);
    EXPECT_EQ(u.bodies[0].section->NumContour(), 1u);
    EXPECT_NEAR(u.bodies[0].section->Area(), 110.0, 1e-4);
    // linear_extrude's own union of its children, too.
    Evaluated x = evalSrc("linear_extrude(1) { " + pieces + " }");
    ASSERT_EQ(x.bodies.size(), 1u);
    EXPECT_EQ(x.bodies[0].body->Decompose().size(), 1u);
    Evaluated gap = evalSrc("union() { square(10); translate([10.001, 0]) square([1, 10]); }");
    EXPECT_EQ(gap.bodies[0].section->NumContour(), 2u);
}

// Clipper2 filled one of this frame's eight holes: two crossings rounded to
// one point, and the hole they closed off was thrown away as a stray loop
// (cmake/patch_clipper2.cmake). It is the end of BOSL2's sparse_wall().
TEST(Union2d, AHoleClosedByRoundingIsKept) {
    Evaluated u = evalSrc(
        "k = 0.5428571428571428; h = 5.689230786211394;"
        "union() {"
        "  difference() { square([40,100],center=true); square([30,90],center=true); }"
        "  for (y=[-38,38]) translate([0,y]) for (s=[-k,k])"
        "    multmatrix([[1,0,0,0],[s,1,0,0],[0,0,1,0],[0,0,0,1]]) square([35,h],center=true);"
        "}");
    ASSERT_EQ(u.bodies.size(), 1u);
    const manifold::CrossSection& cs = *u.bodies[0].section;
    // The shape is its own mirror image, so each half covers as much.
    const auto half = [&](double y) {
        return (cs ^ manifold::CrossSection::Square({40, 50}).Translate({-20, y})).Area();
    };
    EXPECT_NEAR(half(0), half(-50), 1e-4);
    EXPECT_EQ(cs.NumContour(), 8u);
}

// BelfrySCAD#1280: closing hairlines left edges of almost no length, and
// offset(delta=) drew a long spike from some of them. The parts here are well
// apart, so offsetting their union is offsetting each one.
static const std::string kPetals =
    "module petal(r) rotate(r) hull() {"
    "  translate([14, 0]) square(3.3, center=true);"
    "  translate([35, 0]) circle(d=11.5, $fa=0.5, $fs=0.4); }";

TEST(Union2d, PartsThatDoNotMeetAreLeftAlone) {
    const double one = evalSrc(kPetals + "offset(delta=0.5) petal(0);").bodies.at(0).section->Area();
    Evaluated all = evalSrc(kPetals + "offset(delta=0.5) for (r = [0:30:359]) petal(r);");
    ASSERT_EQ(all.bodies.size(), 1u);
    EXPECT_EQ(all.bodies[0].section->NumContour(), 12u);
    EXPECT_NEAR(all.bodies[0].section->Area(), 12 * one, 1e-3);
}

// The same with one real hairline to close elsewhere in the union.
TEST(Union2d, ClosingAHairlineLeavesNoSpikesForOffset) {
    const std::string joined = "translate([100, 0]) { square(10); translate([10 + 3e-7, 0]) square([1, 10]); }";
    const double one = evalSrc(kPetals + "offset(delta=0.5) petal(0);").bodies.at(0).section->Area();
    Evaluated all = evalSrc(kPetals + "offset(delta=0.5) { for (r = [0:30:359]) petal(r); " + joined + " }");
    ASSERT_EQ(all.bodies.size(), 1u);
    EXPECT_EQ(all.bodies[0].section->NumContour(), 13u);
    EXPECT_NEAR(all.bodies[0].section->Area(), 12 * one + 12 * 11, 1e-3);
}

// Two halves of a frame that miss each other at both ends: two contours
// before, and two after (the outline and its hole), but they were joined.
TEST(Union2d, AJoinThatMakesAHoleCounts) {
    Evaluated u = evalSrc(
        "module half() difference() { square([10, 20]); translate([5, 5]) square([6, 10]); }"
        "union() { half(); translate([20 + 3e-7, 0]) mirror([1, 0]) half(); }");
    ASSERT_EQ(u.bodies.size(), 1u);
    EXPECT_EQ(u.bodies[0].section->Decompose().size(), 1u);
    EXPECT_NEAR(u.bodies[0].section->Area(), 300.0, 1e-4);
}

// A crack with a dead end: closing it changes neither the number of outlines
// nor of holes, only how long the outline is.
TEST(Union2d, ADeadEndHairlineIsClosed) {
    Evaluated u = evalSrc(
        "union() { square(10); translate([10 + 3e-7, 0]) square(10);"
        "  translate([9, 0]) square([2, 3]); translate([40, 0]) square(10); }");
    ASSERT_EQ(u.bodies.size(), 1u);
    double around = 0;
    for (const auto& loop : u.bodies[0].section->ToPolygons())
        for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
            around += std::hypot(loop[i].x - loop[j].x, loop[i].y - loop[j].y);
    EXPECT_NEAR(around, 60.0 + 40.0, 1e-3);
}

// A union takes all its parts in one pass. It covers what it did when they
// were added one by one: tiles that share edges are one square ...
TEST(Union2d, TilesThatShareEdgesAreOneShape) {
    Evaluated e = evalSrc("union() { for (i=[0:19]) for (j=[0:19]) translate([i, j]) square(1); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(e.bodies[0].section->NumContour(), 1u);
    EXPECT_NEAR(e.bodies[0].section->Area(), 400.0, 1e-6);
}

// ... and a hole stays only where no other part covers it: here each frame
// but the first has its hole covered by the frame before it.
TEST(Union2d, OnlyUncoveredHolesAreLeft) {
    Evaluated e = evalSrc(
        "linear_extrude(1) for (i=[0:9]) translate([i * 5, 0])"
        "difference() { square(10); translate([1, 4]) square(2); }");
    EXPECT_NEAR(soleBody(e).Volume(), 550.0 - 4.0, 1e-6);
}

// Statements of one colour in a row are united together; the painter's order
// between colours stays.
TEST(Union2dColor, AColourComesBackAfterAnother) {
    Evaluated e = evalSrc(
        "union() { color(\"red\") square(10); color(\"red\") translate([5, 0]) square(10);"
        "color(\"blue\") translate([10, 0]) square(10); color(\"red\") translate([18, 0]) square(10); }");
    const auto parts = colouredAreas(e.bodies);
    ASSERT_EQ(parts.size(), 2u);
    EXPECT_EQ(parts[0].first, kRed);
    EXPECT_NEAR(parts[0].second, 100.0 + 100.0, 1e-6);
    EXPECT_NEAR(parts[1].second, 80.0, 1e-6);
}

// One statement with two colours: it covers what came before it, not itself.
TEST(Union2dColor, AStatementOfTwoColoursCoversWhatCameBefore) {
    // Whichever of the two comes first.
    for (const char* order : {"[0, 1]", "[1, 0]"}) {
        Evaluated e = evalSrc(
            "union() { color(\"red\") square(10);"
            "for (i=" + std::string(order) +
            ") color(i == 0 ? \"blue\" : \"red\") translate([i == 0 ? 5 : 12, 0]) square(10); }");
        const auto parts = colouredAreas(e.bodies);
        ASSERT_EQ(parts.size(), 2u);
        EXPECT_EQ(parts[0].first, kRed);
        EXPECT_NEAR(parts[0].second, 50.0 + 100.0, 1e-6);
        EXPECT_NEAR(parts[1].second, 100.0, 1e-6);
    }
}
