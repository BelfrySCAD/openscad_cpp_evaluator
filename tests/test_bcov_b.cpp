// Branch coverage for the geometry builtins: the argument checks, empty and
// degenerate inputs, and less-travelled paths of transforms, topology
// (hull/fill/minkowski/simplify/mesh_repair/levelset), polyhedron, cylinder,
// cube, roof, alpha_wrap, booleans and offset() in 3D. Every expected warning
// text and transformed bounding box here was checked against OpenSCAD
// 2026.11-RC1 where OpenSCAD has the builtin at all.

#include <gtest/gtest.h>

#include <cmath>

#include "openscad_cpp_evaluator/offset3d.hpp"
#include "test_helpers.hpp"

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

std::vector<std::string> warningsOf(const std::string& src) {
    std::vector<std::string> w;
    evalSrc(src, [&](const std::string& m) {
        if (m.rfind("WARNING", 0) == 0 || m.rfind("ERROR", 0) == 0) w.push_back(m);
    });
    return w;
}

// The one warning `src` prints, which must contain `needle`.
void expectOneWarning(const std::string& src, const std::string& needle) {
    const std::vector<std::string> w = warningsOf(src);
    ASSERT_EQ(w.size(), 1u) << src << "\n" << ::testing::PrintToString(w);
    EXPECT_NE(w[0].find(needle), std::string::npos) << src << "\n" << w[0];
}

manifold::Manifold solidOf(const Evaluated& e) {
    std::vector<manifold::Manifold> ms;
    for (const ColoredBody& b : e.bodies)
        if (b.body && b.role == BodyRole::Normal) ms.push_back(*b.body);
    return ms.empty() ? manifold::Manifold() : manifold::Manifold::BatchBoolean(ms, manifold::OpType::Add);
}

manifold::Box boxOf(const std::string& src) { return solidOf(evalSrc(src)).BoundingBox(); }

void expectBox(const std::string& src, manifold::vec3 lo, manifold::vec3 hi) {
    const manifold::Box b = boxOf(src);
    EXPECT_NEAR(b.min.x, lo.x, 1e-9) << src;
    EXPECT_NEAR(b.min.y, lo.y, 1e-9) << src;
    EXPECT_NEAR(b.min.z, lo.z, 1e-9) << src;
    EXPECT_NEAR(b.max.x, hi.x, 1e-9) << src;
    EXPECT_NEAR(b.max.y, hi.y, 1e-9) << src;
    EXPECT_NEAR(b.max.z, hi.z, 1e-9) << src;
}

double areaOf(const Evaluated& e) {
    double a = 0;
    for (const ColoredBody& b : e.bodies)
        if (b.section && b.role == BodyRole::Normal) a += b.section->Area();
    return a;
}

} // namespace

// Relative, as test_offset3d.cpp's: offset pieces are grown by a hair.
#define EXPECT_VOL(src, want) EXPECT_NEAR(solidOf(evalSrc(src)).Volume(), (want), 1e-6 * std::max(1.0, std::fabs(want)))

// -- transforms ---------------------------------------------------------------

TEST(BcovTransforms, BadArgumentsWarnAsOpenScadDoes) {
    expectOneWarning("translate([0,0,1/0]) cube(1);", "Unable to convert translate([0, 0, inf]) parameter");
    expectOneWarning("translate([1/0,0,0]) cube(1);", "Unable to convert translate([inf, 0, 0]) parameter");
    expectOneWarning("translate([0,1/0,0]) cube(1);", "Unable to convert translate([0, inf, 0]) parameter");
    expectOneWarning("mirror(\"x\") cube(1);", "Unable to convert mirror(\"x\") parameter to a vec3 or vec2");
    expectOneWarning("rotate([10,\"a\",30]) cube(1);", "Problem converting rotate(a=[10, \"a\", 30]) parameter");
    expectOneWarning("rotate(a=30, v=\"x\") cube(1);", "Problem converting rotate(..., v=\"x\") parameter");
    expectOneWarning("rotate(a=\"q\", v=\"x\") cube(1);", "Problem converting rotate(a=\"q\", v=\"x\") parameter");
    expectOneWarning("rotate(a=\"q\") cube(1);", "Problem converting rotate(a=\"q\") parameter");
    // A 2-vector holding a non-number is accepted, and moves nothing.
    EXPECT_TRUE(warningsOf("translate([5,\"a\"]) cube(1);").empty());
}

TEST(BcovTransforms, BadArgumentsFallBackAsOpenScadDoes) {
    // Bounding boxes from OpenSCAD 2026.11-RC1 on the same lines.
    expectBox("translate([0,0,1/0]) cube(1);", {0, 0, 0}, {1, 1, 1});
    expectBox("translate([5,\"a\"]) cube(1);", {0, 0, 0}, {1, 1, 1});
    expectBox("mirror(\"x\") cube(1);", {-1, 0, 0}, {0, 1, 1});            // the default normal, [1,0,0]
    expectBox("rotate(a=90, v=\"x\") cube(1);", {-1, 0, 0}, {0, 1, 1});    // the default axis, Z
    expectBox("rotate([90,\"a\",0]) cube(1);", {0, -1, 0}, {1, 0, 1});     // "a" repeats the 0 after it
    expectBox("multmatrix([[1,0,0,1], 5, [0,0,1,\"z\"]]) cube(1);", {1, 0, 0}, {2, 1, 1});
    expectBox("multmatrix([[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,2]]) cube(2);", {0, 0, 0}, {1, 1, 1});
    expectBox("resize(5) cube(1);", {0, 0, 0}, {1, 1, 1});
    expectBox("resize([\"a\",2,3]) cube(1);", {0, 0, 0}, {1, 2, 3});
}

TEST(BcovTransforms, TwoDResizePicksTheLargerRequestedAxis) {
    Evaluated a = evalSrc("resize([10,0], auto=true) square([2,1]);");
    ASSERT_EQ(a.bodies.size(), 1u);
    EXPECT_NEAR(areaOf(a), 50.0, 1e-9);
    Evaluated b = evalSrc("resize([4,6]) square([2,1]);");
    EXPECT_NEAR(areaOf(b), 24.0, 1e-9);
    Evaluated c = evalSrc("resize([0,6], auto=[1,0]) square([2,1]);");   // y leads, x follows it
    EXPECT_NEAR(areaOf(c), 72.0, 1e-9);
}

TEST(BcovTransforms, OutOfPlaneTransformsOfASectionRideAlong) {
    // Each of these takes the square out of the XY plane in a different
    // matrix entry, so the section stays as drawn and the transform is
    // carried for whatever extrudes or exports it.
    struct Case {
        const char* src;
        int col;
        int row;
        double want;
    };
    for (const Case& c : {Case{"rotate([0,90,0]) square(1);", 0, 2, -1.0},
                          Case{"multmatrix([[1,0,1,0],[0,1,0,0],[0,0,1,0]]) square(1);", 2, 0, 1.0},
                          Case{"multmatrix([[1,0,0,0],[0,1,1,0],[0,0,1,0]]) square(1);", 2, 1, 1.0}}) {
        Evaluated e = evalSrc(c.src);
        ASSERT_EQ(e.bodies.size(), 1u) << c.src;
        ASSERT_TRUE(e.bodies[0].section.has_value()) << c.src;
        EXPECT_NEAR(e.bodies[0].section->Area(), 1.0, 1e-9) << c.src;
        EXPECT_NEAR(e.bodies[0].sectionXform[c.col][c.row], c.want, 1e-12) << c.src;
    }
}

namespace {
Evaluated evalKeepingMinuend(const std::string& code) {
    Evaluated e{parseSrc(code), nullptr, Evaluator(), {}, {}};
    e.ev.keepMinuendColor = true;
    e.scope = oscad::buildScopes(e.ast);
    EvalContext ctx = EvalContext::makeRoot(e.scope.get());
    e.tree = e.ev.resolveTree(e.ast, ctx);
    e.bodies = e.ev.generateTree(e.tree);
    return e;
}
} // namespace

TEST(BcovTransforms, MergedPartsMoveAndResizeWithTheirUnion) {
    // A union's unmerged parts (kept under keepMinuendColor) follow every
    // transform of it, nested unions' parts included.
    Evaluated e = evalKeepingMinuend(
        "translate([1,0,0]) union() { color(\"red\") cube(1);"
        "  union() { color(\"blue\") translate([2,0,0]) cube(1); color(\"green\") translate([4,0,0]) cube(1); } }");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].mergedFrom);
    const auto& parts = *e.bodies[0].mergedFrom;
    // The nested union's parts are flattened into the outer one's.
    ASSERT_EQ(parts.size(), 3u);
    EXPECT_NEAR(parts[0].body->BoundingBox().min.x, 1.0, 1e-9);
    EXPECT_NEAR(parts[2].body->BoundingBox().min.x, 5.0, 1e-9);

    Evaluated r = evalKeepingMinuend(
        "resize([12,2,2]) union() { color(\"red\") cube(1); color(\"blue\") translate([5,0,0]) cube(1); }");
    ASSERT_EQ(r.bodies.size(), 1u);
    EXPECT_NEAR(r.bodies[0].body->Volume(), 2 * 2 * 2 * 2.0, 1e-9);
    ASSERT_TRUE(r.bodies[0].mergedFrom);
    EXPECT_NEAR((*r.bodies[0].mergedFrom)[1].body->BoundingBox().min.x, 10.0, 1e-9);
}

// -- cube / cylinder / polyhedron -----------------------------------------------

TEST(BcovPrimitives, NonFiniteOrZeroSizesDrawNothing) {
    for (const char* src : {"cube([1/0,1,1]);", "cube([1,1/0,1]);", "cube([1,1,1/0]);", "cylinder(h=1/0, r=1);",
                            "cylinder(h=1, r1=1/0, r2=1);", "cylinder(h=1, r1=1, r2=1/0);",
                            "cylinder(h=1, r1=0, r2=0);", "cylinder(h=1, r1=-1, r2=1);"}) {
        EXPECT_TRUE(solidOf(evalSrc(src)).IsEmpty()) << src;
    }
    // center=false is the default spelled out.
    expectBox("cylinder(h=2, r=1, center=false, $fn=4);", {-1, -1, 0}, {1, 1, 2});
}

TEST(BcovPrimitives, PolyhedronBadPointsBecomeTheOriginAndWarn) {
    // Point 4 is unused; it is still read, warned about, and kept as the
    // origin so later indices hold. OpenSCAD says the same (as a WARNING).
    const std::string tet = "[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]";
    for (const char* bad : {"[1,2,3,4]", "[1,2,1/0]", "[1,\"a\",3]", "5"}) {
        const std::string src =
            std::string("polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10],") + bad + "]," + tet + ");";
        std::vector<std::string> log;
        Evaluated e = evalSrc(src, [&](const std::string& m) { log.push_back(m); });
        ASSERT_EQ(log.size(), 1u) << src;
        EXPECT_NE(log[0].find("Unable to convert points[4] = "), std::string::npos) << log[0];
        EXPECT_NEAR(std::fabs(solidOf(e).Volume()), 1000.0 / 6, 1e-9) << src;
    }
    // A two-list whose first entry is no list of points is not a VNF: it is
    // read as points, and faces are missing.
    const std::vector<std::string> w = warningsOf("polyhedron([[], [[0,1,2]]]);");
    ASSERT_EQ(w.size(), 3u);
    EXPECT_NE(w[2].find("Unable to convert faces = undef"), std::string::npos) << w[2];
    // Nor is one whose faces entry is empty.
    const std::vector<std::string> w2 = warningsOf("polyhedron([[[0,0,0]], []]);");
    ASSERT_EQ(w2.size(), 3u);
    EXPECT_NE(w2[2].find("Unable to convert faces = undef"), std::string::npos) << w2[2];
}

TEST(BcovPrimitives, InsideOutPolyhedronInAHullSaysNothing) {
    // Turned right side out silently: hull() only needs the points.
    const std::string inside_out =
        "polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10]],[[0,2,1],[0,1,3],[0,3,2],[1,2,3]]);";
    EXPECT_EQ(warningsOf(inside_out).size(), 1u);
    EXPECT_TRUE(warningsOf("hull() " + inside_out).empty());
    EXPECT_NEAR(solidOf(evalSrc("hull() " + inside_out)).Volume(), 1000.0 / 6, 1e-9);
}

TEST(BcovPrimitives, KeyholeFacesFacingXAndYUseTheEarClipper) {
    // test_primitives' keyhole frame (two faces libtess2 cannot take whole),
    // turned so those faces face X, then Y: the ear clipper projects along
    // the normal's largest axis. Rotating the points cyclically keeps the
    // winding, so the volume and genus stay 168 and 1.
    const std::string pts =
        "P = [[0,0,0],[10,0,0],[10,10,0],[0,10,0],[3,3,0],[7,3,0],[7,7,0],[3,7,0],"
        " [0,0,2],[10,0,2],[10,10,2],[0,10,2],[3,3,2],[7,3,2],[7,7,2],[3,7,2],"
        " [0,0,2],[3,3,2],[0,0,0],[3,3,0]];"
        "F = [[8,12,13,14,15,17,16,11,10,9],[0,4,7,6,5,19,18,1,2,3],"
        "  [8,9,1,0],[9,10,2,1],[10,11,3,2],[11,8,0,3],"
        "  [4,5,13,12],[5,6,14,13],[6,7,15,14],[7,4,12,15]];";
    for (const char* perm : {"[p[2], p[0], p[1]]", "[p[1], p[2], p[0]]"}) {
        std::vector<std::string> log;
        Evaluated e = evalSrc(pts + "polyhedron([for (p = P) " + perm + "], F);",
                              [&](const std::string& m) { log.push_back(m); });
        EXPECT_TRUE(log.empty()) << ::testing::PrintToString(log);
        const manifold::Manifold m = solidOf(e);
        EXPECT_EQ(m.Status(), manifold::Manifold::Error::NoError) << perm;
        EXPECT_NEAR(m.Volume(), 168.0, 1e-9) << perm;
        EXPECT_EQ(m.Genus(), 1) << perm;
    }
}

TEST(BcovPrimitives, FacesThatCollapseAreDropped) {
    // [0,1,1,0]: the repeated point goes, then the closing point equal to the
    // first, leaving two points, which is no face. The cube's six real faces
    // are unaffected.
    Evaluated e = evalSrc(
        "polyhedron([[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]],"
        " [[0,1,2,3],[4,5,1,0],[7,6,5,4],[5,6,2,1],[6,7,3,2],[7,4,0,3],[0,1,1,0]]);");
    EXPECT_NEAR(solidOf(e).Volume(), 1.0, 1e-9);
}

// -- hull / fill / minkowski / simplify / mesh_repair -----------------------------

TEST(BcovTopology, OnlyBackgroundChildrenPassThrough) {
    for (const char* op : {"hull()", "fill()", "minkowski()", "minkowski_difference()", "simplify()",
                           "mesh_repair()"}) {
        Evaluated e = evalSrc(std::string(op) + " %cube(1);");
        ASSERT_EQ(e.bodies.size(), 1u) << op;
        EXPECT_EQ(e.bodies[0].role, BodyRole::Background) << op;
        EXPECT_NEAR(e.bodies[0].body->Volume(), 1.0, 1e-9) << op;
    }
}

TEST(BcovTopology, HullOfOnlyAnOpenMeshHullsItsPoints) {
    // An open polyhedron has no solid, only points -- enough for a hull.
    Evaluated e = evalSrc("hull() polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10]],[[0,1,2],[0,3,1]]);");
    EXPECT_NEAR(solidOf(e).Volume(), 1000.0 / 6, 1e-9);
}

TEST(BcovTopology, FillOfNothingDrawsNothing) {
    EXPECT_EQ(areaOf(evalSrc("fill() difference() { square(1); square(2); }")), 0.0);
}

TEST(BcovTopology, MinkowskiWithAHollowSecondShape) {
    // A square ring (4 wide, hole 2) is not one convex outline, so it is cut
    // into triangles; summed with a 10-square it gives the 14-square.
    Evaluated e = evalSrc(
        "minkowski() { square(10); difference() { square(4, center=true); square(2, center=true); } }");
    EXPECT_NEAR(areaOf(e), 196.0, 1e-6);
}

TEST(BcovTopology, SimplifyAndMeshRepairArguments) {
    expectOneWarning("simplify(\"x\") cube(1);", "simplify: tolerance must be a number");
    expectOneWarning("mesh_repair(\"x\") cube(1);", "mesh_repair: tolerance must be a number");
    EXPECT_TRUE(evalSrc("mesh_repair() { }").bodies.empty());
    // A zero tolerance leaves solids and sections as they were.
    EXPECT_NEAR(solidOf(evalSrc("simplify(0) cube(2);")).Volume(), 8.0, 1e-9);
    EXPECT_NEAR(areaOf(evalSrc("simplify(0) square(3);")), 9.0, 1e-9);
    // The default tolerance applies to a section too, and to nothing that is
    // background; mesh_repair leaves sections and background alone.
    Evaluated d = evalSrc("simplify() { circle(10, $fn=64); %square(1); }");
    ASSERT_EQ(d.bodies.size(), 2u);
    EXPECT_NEAR(areaOf(d), 0.5 * 64 * 100 * std::sin(2 * M_PI / 64), 0.5);
    Evaluated m = evalSrc("mesh_repair() { square(3); %square(1); }");
    ASSERT_EQ(m.bodies.size(), 2u);
    EXPECT_NEAR(areaOf(m), 9.0, 1e-9);
}

// -- levelset arguments ------------------------------------------------------------

TEST(BcovLevelSet, MalformedArgumentsWarn) {
    const std::string b3 = ", bounds=[[0,0,0],[1,1,1]]";
    const std::string b2 = ", bounds=[[0,0],[1,1]]";
    const std::string notField = "field must be a function(x,y,z) or a rectangular field[i][j][k] of numbers";
    const std::string notPlane = "2D field must be a rectangular field[i][j] of numbers";
    const std::string few = "the field needs at least 2 samples along each axis";
    const std::string bounds = "bounds must be [[x0,y0],[x1,y1]] or [[x0,y0,z0],[x1,y1,z1]]";
    const std::string place = "a field array needs bounds=, or edge= (its sample spacing) to place it";
    struct Case {
        std::string src;
        std::string needle;
    };
    const std::vector<Case> cases = {
        {"levelset([]" + b3 + ");", notField},
        {"levelset([5, [[1,2],[3,4]]]" + b3 + ");", notField},
        {"levelset([[], [[1,2],[3,4]]]" + b3 + ");", notField},
        {"levelset([[[1,2],[3,4]],[[5,6]]]" + b3 + ");", notField},
        {"levelset([[5,[3,4]],[[5,6],[7,8]]]" + b3 + ");", notField},
        {"levelset([[[],[3,4]],[[5,6],[7,8]]]" + b3 + ");", notField},
        {"levelset([[[1,2],[3,4]]]" + b3 + ");", few},
        {"levelset([[[1,2]],[[3,4]]]" + b3 + ");", few},
        {"levelset([[[1],[2]],[[3],[4]]]" + b3 + ");", few},
        {"levelset([]" + b2 + ");", notPlane},
        {"levelset(5" + b2 + ");", notPlane},
        {"levelset([5,[1,2]]" + b2 + ");", notPlane},
        {"levelset([[],[1,2]]" + b2 + ");", notPlane},
        {"levelset([[1,2],[3]]" + b2 + ");", notPlane},
        {"levelset([[1,2]]" + b2 + ");", notPlane},
        {"levelset([[1],[2]]" + b2 + ");", notPlane},
        {"levelset([[1,2],[3,4]], bounds=[[0,\"a\"],[1,1]]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=[[0,0/0],[1,1]]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=[5,6]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=[[0,0],[1,1,1]]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=[[0],[1]]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=[[0,0]]);", bounds},
        {"levelset([[1,2],[3,4]], bounds=5);", bounds},
        // No bounds: edge= places the array, or fails to.
        {"levelset(5, edge=1);", place},
        {"levelset([5,6], edge=1);", place},
        {"levelset([[],[1]], edge=1);", place},
        {"levelset([[1,2],[3,4]], edge=[1,\"a\"]);", place},
        {"levelset([[1,2],[3,4]], edge=\"x\");", place},
        {"levelset([[1,2],[3,4]], edge=[1,0]);", place},
        {"levelset([[1,2],[3,4]], edge=1/0);", place},
        {"levelset([[1],[2]], edge=1);", place},
        {"levelset([[1,2],[3,4]]" + b2 + ", isovalue=[1,2,3]);", "isovalue must be a number or a [low, high] range"},
        {"levelset([[1,2],[3,4]]" + b2 + ", isovalue=\"x\");", "isovalue must be a number or a [low, high] range"},
        {"levelset(function(x) x" + b3 + ", edge=0.5);", "the field function needs function(x,y) for 2D"},
        {"levelset(function(x,y) x" + b2 + ", edge=5);", "edge is larger than the bounds"},
    };
    for (const Case& c : cases) expectOneWarning(c.src, c.needle);
}

TEST(BcovLevelSet, EdgeVectorsAreCheckedPerAxis) {
    // A wrong-length or non-positive edge vector warns, naming the shape
    // expected for the dimension; the grid's own spacing is then used.
    const std::string field3 = "f = [for (i=[0:2]) [for (j=[0:2]) [for (k=[0:2]) i-1 ]]];";
    expectOneWarning(field3 + "levelset(f, bounds=[[0,0,0],[2,2,2]], edge=[1,1]);",
                     "edge must be a positive number or [ex, ey, ez]");
    expectOneWarning(field3 + "levelset(f, bounds=[[0,0,0],[2,2,2]], edge=[1,0,1]);",
                     "edge must be a positive number or [ex, ey, ez]");
    // An explicit undef isovalue is absent: the default, 0.
    Evaluated e = evalSrc(field3 + "levelset(f, bounds=[[0,0,0],[2,2,2]], isovalue=undef);");
    EXPECT_NEAR(solidOf(e).Volume(), 4.0, 0.05);
}

TEST(BcovLevelSet, TwoDGridsAndBands) {
    // A plane re-sampled along y only: x keeps its own spacing.
    Evaluated a = evalSrc("levelset([[-1,-1,-1],[1,1,1]], bounds=[[0,0],[1,2]], edge=[1, 0.5]);");
    EXPECT_NEAR(areaOf(a), 1.0, 1e-9);
    // [-INF, INF] holds every value: the whole box.
    Evaluated all = evalSrc("levelset([[5,5],[5,5]], bounds=[[0,0],[2,3]], isovalue=[-1/0, 1/0]);");
    EXPECT_NEAR(areaOf(all), 6.0, 1e-9);
    // Nothing at or below the isovalue: nothing at all, silently.
    EXPECT_TRUE(warningsOf("levelset([[5,5],[5,5]], bounds=[[0,0],[1,1]], isovalue=0);").empty());
    EXPECT_TRUE(evalSrc("levelset([[5,5],[5,5]], bounds=[[0,0],[1,1]], isovalue=0);").bodies.empty());
}

TEST(BcovLevelSet, SaddleCellsJoinTheInsideCorners) {
    // A 2x2 field with the inside on one diagonal and an average of exactly
    // 0 at the centre. The two inside corners are joined across the middle,
    // leaving the outside corners as two triangles of 1/8: an area of 3/4.
    // Inverted, the other diagonal is inside, and the same rule applies.
    EXPECT_NEAR(areaOf(evalSrc("levelset([[1,-1],[-1,1]], bounds=[[0,0],[1,1]]);")), 0.75, 1e-9);
    EXPECT_NEAR(areaOf(evalSrc("levelset([[1,-1],[-1,1]], bounds=[[0,0],[1,1]], invert=true);")), 0.75, 1e-9);
}

// -- alpha_wrap ------------------------------------------------------------------

TEST(BcovAlphaWrap, EdgeCasesOfItsInput) {
    // Nothing to wrap: no children, no points.
    EXPECT_TRUE(evalSrc("alpha_wrap() { }").bodies.empty());
    // An empty solid gives no triangles, so nothing is wrapped.
    EXPECT_TRUE(solidOf(evalSrc("alpha_wrap() cube(0);")).IsEmpty());
    // A point that is not three finite numbers refuses the whole cloud.
    for (const char* call : {"alpha_wrap(points = [5]);", "alpha_wrap(points = [[0, 0, 1/0]]);"})
        expectOneWarning(call, "points must be a list of [x, y, z] points");
    expectOneWarning("alpha_wrap(1, 1/0) cube(1);", "alpha_wrap: offset must be a positive number");
    expectOneWarning("alpha_wrap(1/0) cube(1);", "alpha_wrap: alpha must be a positive number");
    // Background and every 2D child pass through; the warning is said once.
    std::vector<std::string> log;
    Evaluated e = evalSrc("alpha_wrap(1, 0.1) { %square(1); square(2); square(3); }",
                          [&](const std::string& m) { log.push_back(m); });
    ASSERT_EQ(log.size(), 1u) << ::testing::PrintToString(log);
    EXPECT_NE(log[0].find("2D children are not wrapped"), std::string::npos);
    EXPECT_EQ(e.bodies.size(), 3u);
    EXPECT_NEAR(areaOf(e), 13.0, 1e-9);
    // Background beside a solid passes through too, unwrapped.
    Evaluated s = evalSrc("alpha_wrap(1, 0.1) { %cube(1); cube(4); }");
    ASSERT_EQ(s.bodies.size(), 2u);
    EXPECT_EQ(s.bodies[1].role, BodyRole::Background);
    EXPECT_NEAR(s.bodies[1].body->Volume(), 1.0, 1e-9);
    EXPECT_GT(s.bodies[0].body->Volume(), 64.0);
}

// -- roof ------------------------------------------------------------------------

TEST(BcovRoof, AnEmptyOutlineHasNoRoof) {
    for (const char* m : {"voronoi", "straight"})
        EXPECT_TRUE(evalSrc(std::string("roof(method=\"") + m + "\") difference() { square(1); square(2); }")
                        .bodies.empty())
                << m;
}

// -- offset() in 3D -----------------------------------------------------------------

TEST(BcovOffset3D, NothingToDoReturnsTheInput) {
    const manifold::Manifold c = manifold::Manifold::Cube({2, 2, 2});
    EXPECT_NEAR(offset3d(c, 0, Offset3DMode::Delta, 8).Volume(), 8.0, 1e-12);
    EXPECT_NEAR(offset3d(c, INFINITY, Offset3DMode::Delta, 8).Volume(), 8.0, 1e-12);
    EXPECT_TRUE(offset3d(manifold::Manifold(), 1, Offset3DMode::Round, 8).IsEmpty());
    // Below what double precision can place against the part: unchanged.
    EXPECT_NEAR(offset3d(manifold::Manifold::Cube({20, 20, 20}), 1e-9, Offset3DMode::Delta, 8).Volume(), 8000.0,
                1e-6);
}

TEST(BcovOffset3D, HollowAndSeparatedSolids) {
    // A cube with a cubic cavity: outward the cavity shrinks, inward it grows.
    const char* hollow = "difference() { cube(10, center=true); cube(4, center=true); }";
    EXPECT_VOL(std::string("offset(delta=1) ") + hollow, 1728.0 - 8);
    EXPECT_VOL(std::string("offset(delta=-1) ") + hollow, 512.0 - 216);
    EXPECT_VOL(std::string("offset(delta=1, chamfer=true) ") + hollow, 1000 + 600 + 60 + 8.0 / 6 - 8);
    // Two cubes apart: not one convex solid, so the pieces are unioned.
    EXPECT_VOL("offset(delta=1) { cube(2); translate([10,0,0]) cube(2); }", 2 * 64.0);
}

TEST(BcovOffset3D, APyramidGrowsAboutItsIncentre) {
    // A regular pyramid has an inscribed sphere, so moving every face out by
    // d is scaling it by (r + d) / r about the sphere's centre. Apexes of 8
    // and 20 faces take the two ways the corner of many faces is built.
    for (int n : {8, 20}) {
        const double R = 4, H = 5, d = 0.5;
        const double base = n / 2.0 * R * R * std::sin(2 * M_PI / n);
        const double side = 2 * R * std::sin(M_PI / n), apothem = R * std::cos(M_PI / n);
        const double S = base + n * side * std::hypot(H, apothem) / 2;
        const double V = base * H / 3, r = 3 * V / S;
        EXPECT_VOL("offset(delta=" + std::to_string(d) + ") cylinder(r1=4, r2=0, h=5, $fn=" + std::to_string(n) + ");",
                   V * std::pow((r + d) / r, 3));
    }
}

// -- booleans ------------------------------------------------------------------------

TEST(BcovBooleans, EmptyStatementsThatAreStillOperands) {
    // Each of these builds a node with nothing in it, so it empties an
    // intersection, as OpenSCAD 2026.11-RC1 does.
    for (const char* empty : {"intersection_for(i=[]) cube(1);", "let(a=1) {}", "#union(){}"})
        EXPECT_TRUE(solidOf(evalSrc(std::string("intersection() { cube(10); ") + empty + " }")).IsEmpty())
                << empty;
    // A % statement is no operand at all.
    EXPECT_NEAR(solidOf(evalSrc("intersection() { cube(10); %sphere(1); }")).Volume(), 1000.0, 1e-9);
    // An empty operand after a 2D minuend subtracts nothing.
    EXPECT_NEAR(areaOf(evalSrc("difference() { square(2); union() {} square(1); }")), 3.0, 1e-9);
}

TEST(BcovBooleans, ThroughAModuleValue) {
    // Reached through a module value, a boolean runs its own resolve: the
    // block's assignments are not operands (a child block cannot declare --
    // a parse error, as in OpenSCAD), and an if is one only when it takes a
    // branch.
    EXPECT_NEAR(solidOf(evalSrc("u = module union; u() { a = 2; b = a; cube(b); }"))
                    .Volume(),
                8.0, 1e-9);
    EXPECT_TRUE(solidOf(evalSrc("i = module intersection; i() { cube(10); if (true) {} }")).IsEmpty());
    EXPECT_NEAR(solidOf(evalSrc("i = module intersection; i() { cube(10); if (false) sphere(6); }")).Volume(),
                1000.0, 1e-9);
    EXPECT_NEAR(solidOf(evalSrc("i = module intersection; i() { cube(10); { } }")).Volume(), 1000.0, 1e-9);
}

TEST(BcovBooleans, ShowOnlyAndCutSubtrahends) {
    // A ! operand is pulled out of the union and shown on its own.
    Evaluated e = evalSrc("union() { !cube(1); cube(2); }");
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_NEAR(solidOf(e).Volume(), 8.0, 1e-9);
    EXPECT_EQ(e.bodies[1].role, BodyRole::ShowOnly);
    // A subtrahend that is itself a cut carries per-triangle colour and no
    // colour of its own: it keeps the colours it has.
    Evaluated c = evalSrc("difference() { cube(10); difference() { cube(5); translate([1,1,1]) cube(2); } }");
    EXPECT_NEAR(solidOf(c).Volume(), 1000.0 - 117.0, 1e-9);
    // Two children of the other dimension: one mixing warning, two drops.
    const std::vector<std::string> w = warningsOf("difference() { cube(2); square(1); square(1); }");
    ASSERT_EQ(w.size(), 3u);
    EXPECT_NE(w[0].find("Mixing 2D and 3D objects is not supported"), std::string::npos);
    EXPECT_NE(w[2].find("Ignoring 2D child object for 3D operation"), std::string::npos);
}

// -- more levelset ------------------------------------------------------------------

TEST(BcovLevelSet, MoreArgumentChecks) {
    expectOneWarning("levelset([[1,2],[3,4]], bounds=[[0,0],[1,1]], edge=[1,1,1]);",
                     "edge must be a positive number or [ex, ey]");
    expectOneWarning("levelset([[[1,2],[3,4]],[[5,6],[7,8]]], bounds=[[0,0,0],[1,1,1]], edge=[1,1/0,1]);",
                     "edge must be a positive number or [ex, ey, ez]");
    expectOneWarning("levelset([[1,2],[3,4]], bounds=[[0,0],[1,1]], edge=-1);", "edge must be positive");
    expectOneWarning("levelset([[1,2],[3,4]], bounds=[[0,0],[1,\"a\"]]);", "bounds must be");
    expectOneWarning("levelset(function(x,y) x, bounds=[[0,0],[1,1]], edge=[0.5, 5]);",
                     "edge is larger than the bounds");
    // A 3D field with nothing inside: nothing, silently.
    EXPECT_TRUE(evalSrc("levelset([[[5,5],[5,5]],[[5,5],[5,5]]], bounds=[[0,0,0],[1,1,1]]);").bodies.empty());
}

// -- cached subtrees --------------------------------------------------------------

namespace {
Evaluated evalWith(const std::string& code, std::shared_ptr<ManifoldCache> cache, bool keepMinuend,
                   EchoFn echo = {}) {
    Evaluated e{parseSrc(code), nullptr, Evaluator(std::move(echo), nullptr, std::move(cache)), {}, {}};
    e.ev.keepMinuendColor = keepMinuend;
    e.scope = oscad::buildScopes(e.ast);
    EvalContext ctx = EvalContext::makeRoot(e.scope.get());
    e.tree = e.ev.resolveTree(e.ast, ctx);
    e.bodies = e.ev.generateTree(e.tree);
    return e;
}
} // namespace

TEST(BcovCache, HitsOnSectionsEmptySolidsAndMergedParts) {
    auto cache = std::make_shared<ManifoldCache>();
    const std::string src = "translate([1,0]) square(2); translate([0,0,5]) cube(0);"
                            "translate([0,0,9]) union() { color(\"red\") cube(1);"
                            "  color(\"blue\") translate([2,0,0]) cube(1); }";
    Evaluated first = evalWith(src, cache, true);
    const size_t entries = cache->size();
    ASSERT_GT(entries, 0u);
    Evaluated again = evalWith(src, cache, true);
    EXPECT_EQ(cache->size(), entries);   // every subtree came from the cache
    // The section keeps its area and gets an ID of this render's own, which
    // still leads back to the square() line.
    double area = 0;
    for (const ColoredBody& b : again.bodies) {
        if (!b.section) continue;
        area += b.section->Area();
        ASSERT_TRUE(b.sectionId.has_value());
        EXPECT_TRUE(again.ev.idToNode.count(*b.sectionId));
    }
    EXPECT_NEAR(area, 4.0, 1e-9);
    // The union's parts are re-stamped with its body, so each keeps its colour.
    const ColoredBody* u = nullptr;
    for (const ColoredBody& b : again.bodies)
        if (b.mergedFrom) u = &b;
    ASSERT_NE(u, nullptr);
    ASSERT_EQ(u->mergedFrom->size(), 2u);
    EXPECT_NEAR(u->body->Volume(), 2.0, 1e-9);
    EXPECT_NEAR((*u->mergedFrom)[1].body->BoundingBox().min.z, 9.0, 1e-9);
}

TEST(BcovCache, MeasuringUsesAndFillsTheCacheButAttributesNothing) {
    auto cache = std::make_shared<ManifoldCache>();
    std::vector<std::string> out;
    evalWith("v = render() { union() { cube(1); translate([2,0,0]) cube(1); } };"
             "w = render() { union() { cube(1); translate([2,0,0]) cube(1); } };"
             "echo(v.volume, w.volume);",
             cache, false, [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], "ECHO: 2, 2");
    EXPECT_GT(cache->size(), 0u);
}

TEST(BcovBooleans, KeepMinuendColorWhileMeasuringOrWithOnePart) {
    // A render() expression measures the same volume either way, so it does
    // not split the minuend; and a union of one remembers no parts.
    std::vector<std::string> out;
    Evaluated e = evalWith(
        "v = render() { difference() { union() { cube(4); translate([4,0,0]) cube(4); }"
        "  translate([2,2,-1]) cube([4,1,6]); } };"
        "echo(v.volume); union() { cube(1); }",
        nullptr, true, [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], "ECHO: 112");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_FALSE(e.bodies[0].mergedFrom);
}

// -- more primitives ------------------------------------------------------------------

TEST(BcovPrimitives, ConesAndTwoDPoints) {
    // r1 = 0 is a cone standing on its point: a square pyramid upside down.
    EXPECT_NEAR(solidOf(evalSrc("cylinder(h=3, r1=0, r2=1, $fn=4);")).Volume(), 2.0, 1e-9);
    // A point of two numbers is a point at z = 0, and no warning.
    EXPECT_TRUE(warningsOf("polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10],[1,2]],"
                           "[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);")
                    .empty());
}

TEST(BcovPrimitives, KeyholeFaceTiltedOffEveryAxis) {
    // The keyhole frame again, tilted 36.87 degrees about Y so its two big
    // faces' normal is (0.6, 0, 0.8): a rotation keeps 168 and genus 1.
    Evaluated e = evalSrc(
        "P = [[0,0,0],[10,0,0],[10,10,0],[0,10,0],[3,3,0],[7,3,0],[7,7,0],[3,7,0],"
        " [0,0,2],[10,0,2],[10,10,2],[0,10,2],[3,3,2],[7,3,2],[7,7,2],[3,7,2],"
        " [0,0,2],[3,3,2],[0,0,0],[3,3,0]];"
        "F = [[8,12,13,14,15,17,16,11,10,9],[0,4,7,6,5,19,18,1,2,3],"
        "  [8,9,1,0],[9,10,2,1],[10,11,3,2],[11,8,0,3],"
        "  [4,5,13,12],[5,6,14,13],[6,7,15,14],[7,4,12,15]];"
        "polyhedron([for (p = P) [0.8*p[0] + 0.6*p[2], p[1], -0.6*p[0] + 0.8*p[2]]], F);");
    const manifold::Manifold m = solidOf(e);
    EXPECT_EQ(m.Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(m.Volume(), 168.0, 1e-9);
    EXPECT_EQ(m.Genus(), 1);
}

TEST(BcovOffset3D, InwardOffsetsGrowACavityAsOutwardOnesGrowASolid) {
    // Shrinking a hollow cube grows its cavity exactly as growing a solid
    // cube of the cavity's size would: chamfered (exact), and rounded
    // (against the Minkowski-sum path outward offsets take).
    const char* hollow = "difference() { cube(10, center=true); cube(4, center=true); }";
    EXPECT_VOL(std::string("offset(delta=-1, chamfer=true) ") + hollow, 512.0 - (64 + 96 + 24 + 8.0 / 6));
    const double grown = solidOf(evalSrc("offset(r=1, $fn=8) cube(4, center=true);")).Volume();
    EXPECT_VOL(std::string("offset(r=-1, $fn=8) ") + hollow, 512.0 - grown);
}

TEST(BcovTransforms, MoreArgumentShapes) {
    // All as OpenSCAD 2026.11-RC1 prints and draws them.
    expectOneWarning("translate([1,\"a\",3]) cube(1);", "Unable to convert translate([1, \"a\", 3]) parameter");
    expectOneWarning("rotate(a=1/0) cube(1);", "Problem converting rotate(a=inf) parameter");
    EXPECT_TRUE(warningsOf("translate([\"a\",5]) cube(1);").empty());
    expectBox("translate([\"a\",5]) cube(1);", {0, 0, 0}, {1, 1, 1});
    expectBox("rotate(a=1/0) cube(1);", {0, 0, 0}, {1, 1, 1});
    EXPECT_NEAR(areaOf(evalSrc("resize([6,4]) square([2,1]);")), 24.0, 1e-9);
    // A 2D shape flattened to nothing is removed, with OpenSCAD's warning --
    // whether a scale does it or resize measures a shape seen edge-on.
    for (const char* src : {"scale([0,1]) square(1);", "resize([2,2]) rotate([90,0,0]) square(1);"}) {
        expectOneWarning(src, "Scaling a 2D object with 0 - removing object");
        EXPECT_EQ(areaOf(evalSrc(src)), 0.0) << src;
    }
}

TEST(BcovBooleans, ModifiedOpenMeshesStayOutOfTheMerge) {
    // An open polyhedron is display-only; under %, # or ! it keeps that
    // modifier's role and never reaches the boolean, which merges the cube
    // alone.
    const std::string open = "polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10]],[[0,1,2],[0,3,1]]);";
    for (const char* mod : {"%", "#", "!"}) {
        Evaluated e = evalSrc(std::string("union() { cube(1); union() { ") + mod + open + " } }");
        EXPECT_NEAR(solidOf(e).Volume(), 1.0, 1e-9) << mod;
        bool sawOpen = false;
        for (const ColoredBody& b : e.bodies) sawOpen |= b.rawMesh.has_value() && b.role != BodyRole::Normal;
        EXPECT_TRUE(sawOpen) << mod;
    }
}
