#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <string>
#include <gtest/gtest.h>
#include <numbers>

using namespace oscadeval;
using namespace oscadeval::test;

// -- sphere ---------------------------------------------------------------

TEST(Sphere, IsWatertightAndApproximatesAnalyticVolume) {
    Evaluated e = evalSrc("sphere(r=2, $fn=32);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_EQ(e.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    const double analytic = 4.0 / 3.0 * std::numbers::pi * 2.0 * 2.0 * 2.0; // r=2
    EXPECT_NEAR(e.bodies[0].body->Volume(), analytic, analytic * 0.05);     // polygon approximation, 5% tolerance
}

TEST(Sphere, DiameterArgumentHalvesToRadius) {
    Evaluated withR = evalSrc("sphere(r=3, $fn=16);");
    Evaluated withD = evalSrc("sphere(d=6, $fn=16);");
    EXPECT_NEAR(withR.bodies[0].body->Volume(), withD.bodies[0].body->Volume(), 1e-9);
}

TEST(Sphere, DefaultRadiusIsOne) {
    // The poles are flat polygon caps (not sharp points, matching real
    // OpenSCAD -- see resolveSphere's doc comment), and ring latitudes are
    // offset by half a step from the true pole, so bbox.max/min.z converge
    // to +-r only as $fn grows -- a high segment count is needed for a
    // tight tolerance here, not a bug in the tolerance itself.
    Evaluated e = evalSrc("sphere($fn=256);");
    manifold::Box bbox = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bbox.max.z, 1.0, 1e-3);
    EXPECT_NEAR(bbox.min.z, -1.0, 1e-3);
}

// -- cylinder ---------------------------------------------------------------

TEST(Cylinder, StraightCylinderVolumeAndBoundsWhenCentered) {
    Evaluated e = evalSrc("cylinder(h=4, r=2, center=true, $fn=64);");
    ASSERT_TRUE(e.bodies[0].body.has_value());
    manifold::Box bbox = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bbox.min.z, -2.0, 1e-6);
    EXPECT_NEAR(bbox.max.z, 2.0, 1e-6);
    const double analytic = std::numbers::pi * 2.0 * 2.0 * 4.0; // pi r^2 h
    EXPECT_NEAR(e.bodies[0].body->Volume(), analytic, analytic * 0.02);
}

TEST(Cylinder, NonNumericRadiusIsIgnoredNotCoerced) {
    // cylinder(30, r=5, true): the `true` lands in r1's slot. The reference
    // applies a radius only if it isNumber(), so this is the r=5 cylinder;
    // lenient conversion made it a cone from r1=1 (BelfrySCAD #409).
    Evaluated e = evalSrc("cylinder(30, r=5, true, $fn=32);");
    ASSERT_TRUE(e.bodies[0].body.has_value());
    const double analytic = std::numbers::pi * 5.0 * 5.0 * 30.0;
    EXPECT_NEAR(e.bodies[0].body->Volume(), analytic, analytic * 0.02);
    // Same rule for every radius spelling, and a string is not a number.
    Evaluated s = evalSrc("cylinder(h=30, r=5, r2=\"7\", $fn=32);");
    EXPECT_NEAR(s.bodies[0].body->Volume(), analytic, analytic * 0.02);
}

TEST(Cylinder, UncenteredSitsOnZEqualsZero) {
    Evaluated e = evalSrc("cylinder(h=5, r=1, $fn=16);");
    manifold::Box bbox = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bbox.min.z, 0.0, 1e-6);
    EXPECT_NEAR(bbox.max.z, 5.0, 1e-6);
}

TEST(Cylinder, ConeFrustumTopWiderThanBottom) {
    Evaluated e = evalSrc("cylinder(h=2, r1=1, r2=3, $fn=32);");
    manifold::Box bbox = e.bodies[0].body->BoundingBox();
    // Top (z=2) has radius 3, bottom (z=0) has radius 1 -- bbox x/y span
    // reflects the wider end.
    EXPECT_NEAR(bbox.max.x, 3.0, 0.05);
}

TEST(Cylinder, DiameterArgumentsHalveToRadii) {
    Evaluated withR = evalSrc("cylinder(h=1, r1=1, r2=2, $fn=16);");
    Evaluated withD = evalSrc("cylinder(h=1, d1=2, d2=4, $fn=16);");
    EXPECT_NEAR(withR.bodies[0].body->Volume(), withD.bodies[0].body->Volume(), 1e-9);
}

TEST(Cylinder, NoRadiusArgumentAtAllDefaultsToRadiusOne) {
    Evaluated withNoArgs = evalSrc("cylinder(h=5, $fn=16);");
    Evaluated withExplicitR = evalSrc("cylinder(h=5, r=1, $fn=16);");
    EXPECT_NEAR(withNoArgs.bodies[0].body->Volume(), withExplicitR.bodies[0].body->Volume(), 1e-9);
}

// r2 does NOT fall back to r1 -- each end defaults to 1 on its own, so
// `cylinder(h, r1=3)` is a cone tapering 3 -> 1, not a straight r=3
// cylinder. Verified against OpenSCAD 2022.08.22 (rbot 3, rtop 1).
TEST(Cylinder, R1OnlyLeavesR2AtItsOwnDefaultOfOne) {
    Evaluated withR1Only = evalSrc("cylinder(h=5, r1=3, $fn=16);");
    Evaluated asCone = evalSrc("cylinder(h=5, r1=3, r2=1, $fn=16);");
    Evaluated asStraight = evalSrc("cylinder(h=5, r1=3, r2=3, $fn=16);");
    EXPECT_NEAR(withR1Only.bodies[0].body->Volume(), asCone.bodies[0].body->Volume(), 1e-9);
    EXPECT_GT(std::abs(withR1Only.bodies[0].body->Volume() - asStraight.bodies[0].body->Volume()), 1.0);
}

// Positional order is (h, r1, r2, center) -- position 1 is r1, not r, so a
// third positional argument really does make a cone and a fourth really
// does centre it. This is the arg-order bug that made `cylinder(10, 5, 2)`
// silently render as a straight r=5 cylinder.
TEST(Cylinder, PositionalArgsAreHR1R2Center) {
    Evaluated positional = evalSrc("cylinder(10, 5, 2, true, $fn=16);");
    Evaluated named = evalSrc("cylinder(h=10, r1=5, r2=2, center=true, $fn=16);");
    EXPECT_NEAR(positional.bodies[0].body->Volume(), named.bodies[0].body->Volume(), 1e-9);
    const manifold::Box bb = positional.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bb.min.z, -5.0, 1e-9);
    EXPECT_NEAR(bb.max.z, 5.0, 1e-9);
}

// Application order: r, then d (which overrides r outright), then r1/r2,
// then d1/d2. Each verified against OpenSCAD 2022.08.22.
TEST(Cylinder, DiameterAndRadiusOverrideOrderMatchesReference) {
    // d=8 sets both ends to 4; the explicit r1=5 then overrides the bottom.
    Evaluated dThenR1 = evalSrc("cylinder(h=10, d=8, r1=5, $fn=16);");
    Evaluated expected1 = evalSrc("cylinder(h=10, r1=5, r2=4, $fn=16);");
    EXPECT_NEAR(dThenR1.bodies[0].body->Volume(), expected1.bodies[0].body->Volume(), 1e-9);

    // r=5 sets both ends; the explicit r2=2 then overrides the top.
    Evaluated rThenR2 = evalSrc("cylinder(h=10, r=5, r2=2, $fn=16);");
    Evaluated expected2 = evalSrc("cylinder(h=10, r1=5, r2=2, $fn=16);");
    EXPECT_NEAR(rThenR2.bodies[0].body->Volume(), expected2.bodies[0].body->Volume(), 1e-9);

    // d wins over r outright rather than deferring to it.
    Evaluated dWinsOverR = evalSrc("cylinder(h=10, r=5, d=8, $fn=16);");
    Evaluated expected3 = evalSrc("cylinder(h=10, r=4, $fn=16);");
    EXPECT_NEAR(dWinsOverR.bodies[0].body->Volume(), expected3.bodies[0].body->Volume(), 1e-9);
}

// -- polyhedron -----------------------------------------------------------

TEST(Polyhedron, TetrahedronVolumeMatchesAnalyticFormula) {
    // Right-angle tetrahedron at the origin with legs along x/y/z of length
    // 2: volume = (1/6) * |x * y * z| = (1/6)*2*2*2 = 4/3. Face winding
    // (CW-from-outside, OpenSCAD convention) matches the Python reference's
    // own test_polyhedron_tetrahedron fixture exactly.
    Evaluated e = evalSrc("polyhedron("
                          "points=[[0,0,0],[2,0,0],[0,2,0],[0,0,2]], "
                          "faces=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);");
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_EQ(e.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4.0 / 3.0, 1e-6);
}

// Two copies of a corner a few ULPs apart, either side of a weld-grid
// boundary (x*1e6 == 0.5): rounding to the grid put them in different cells,
// so the seam stayed open and a sound BOSL2 thread drew as an open surface
// (BelfrySCAD #832). They weld now, and the solid is closed.
TEST(Polyhedron, TwinVerticesStraddlingTheWeldGridStillWeld) {
    std::vector<std::string> log;
    Evaluated e = evalSrc("a = 5e-7 * (1 - 1e-12); b = 5e-7 * (1 + 1e-12);"
                          "polyhedron("
                          "points=[[a,0,0],[2,0,0],[0,2,0],[0,0,2],[b,0,0]], "
                          "faces=[[0,1,2],[0,3,1],[4,2,3],[1,3,2]]);",
                          [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(log.empty()) << log[0];
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_EQ(e.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4.0 / 3.0, 1e-5);
}

TEST(Polyhedron, MissingFacesWarnsAndDrawsNothing) {
    // Upstream builtin_polyhedron warns and draws nothing; the rest of the
    // script carries on (this used to stop the render).
    std::vector<std::string> log;
    Evaluated e = evalSrc("polyhedron(points=[[0,0,0]]); cube(1);", [&](const std::string& m) { log.push_back(m); });
    ASSERT_FALSE(log.empty());
    EXPECT_NE(log[0].find("Unable to convert faces = undef to a vector of vector of point indices"), std::string::npos);
    double volume = 0;
    for (const ColoredBody& b : e.bodies)
        if (b.body) volume += b.body->Volume();
    EXPECT_NEAR(volume, 1.0, 1e-9);
}

// -- 2D primitives ------------------------------------------------------

TEST(Primitives2d, CircleArea) {
    Evaluated e = evalSrc("circle(r=2, $fn=64);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const double analytic = std::numbers::pi * 2.0 * 2.0;
    EXPECT_NEAR(e.bodies[0].section->Area(), analytic, analytic * 0.01);
}

TEST(Primitives2d, SquareAreaAndCenteredBounds) {
    Evaluated uncentered = evalSrc("square([3,4]);");
    EXPECT_NEAR(uncentered.bodies[0].section->Area(), 12.0, 1e-9);
    manifold::Rect bounds = uncentered.bodies[0].section->Bounds();
    EXPECT_NEAR(bounds.min.x, 0.0, 1e-9);

    Evaluated centered = evalSrc("square([3,4], center=true);");
    manifold::Rect cbounds = centered.bodies[0].section->Bounds();
    EXPECT_NEAR(cbounds.min.x, -1.5, 1e-9);
    EXPECT_NEAR(cbounds.min.y, -2.0, 1e-9);
}

TEST(Primitives2d, PolygonSingleContourArea) {
    // Unit right triangle: area = 0.5.
    Evaluated e = evalSrc("polygon(points=[[0,0],[1,0],[0,1]]);");
    EXPECT_NEAR(e.bodies[0].section->Area(), 0.5, 1e-9);
}

TEST(Primitives2d, PolygonEvenOddFillsClockwiseWinding) {
    // A clockwise-wound square (reverse of the usual CCW order) must still
    // fill under EvenOdd -- the default Positive fill rule would silently
    // produce an empty CrossSection for this winding, which is exactly the
    // BOSL2 teardrop2d() bug the reference's doc calls out.
    Evaluated e = evalSrc("polygon(points=[[0,0],[0,1],[1,1],[1,0]]);");
    EXPECT_NEAR(e.bodies[0].section->Area(), 1.0, 1e-9);
}

TEST(Primitives2d, PolygonWithPathsSelectsIndexedContour) {
    Evaluated e = evalSrc("polygon(points=[[0,0],[2,0],[2,2],[0,2]], paths=[[0,1,2,3]]);");
    EXPECT_NEAR(e.bodies[0].section->Area(), 4.0, 1e-9);
}

// -- open (non-closed) polyhedron: display-only ---------------------------

namespace {
// A cube with the -x face omitted: five quads, so four boundary edges.
constexpr const char* kOpenCube =
    "polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],"
    "                   [0,0,10],[10,0,10],[10,10,10],[0,10,10]],"
    "           faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3]]);";
} // namespace

// Manifold cannot represent an open surface, but silently rendering nothing
// left no way to tell a broken polyhedron from a missing one. The triangles
// are kept for display instead, tagged so nothing tries to CSG them.
TEST(Polyhedron, OpenMeshIsKeptForDisplayAndWarns) {
    std::string warning;
    Evaluated e = evalSrc(kOpenCube, [&](const std::string& m) { warning = m; });

    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_TRUE(e.bodies[0].isDisplayOnly());
    EXPECT_TRUE(e.bodies[0].body->IsEmpty());       // no solid, by definition
    EXPECT_EQ(e.bodies[0].rawMesh->triVerts.size(), 10u * 3u);  // 5 quads -> 10 tris

    EXPECT_NE(warning.find("not closed"), std::string::npos) << warning;
    EXPECT_NE(warning.find("4 boundary edge"), std::string::npos) << warning;
}

// The originalID is what maps a picked triangle back to its source line, so
// a display-only body has to carry one or clicking it would select nothing
// -- precisely when a user most wants to be shown the offending code.
// A polyhedron with points but NO faces is empty geometry, not a failure.
// BOSL2's debug_vnf() passes [verts, []] to draw vertex labels with no
// surface at all, and real OpenSCAD 2026.02.01 accepts
// `polyhedron(points=..., faces=[])` silently. This used to report the
// empty mesh as NotManifold and discard it with a warning, which failed
// four BOSL2 geometry.scad examples.
TEST(Polyhedron, NoFacesIsEmptyGeometryAndSilent) {
    std::string warning;
    Evaluated e = evalSrc("polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0]], faces=[]);",
                          [&](const std::string& m) { warning = m; });

    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_TRUE(e.bodies[0].body->IsEmpty());
    EXPECT_FALSE(e.bodies[0].isDisplayOnly());   // nothing to display, not an open surface
    EXPECT_EQ(warning, "") << warning;
}

TEST(Polyhedron, NoPointsAndNoFacesIsAlsoSilent) {
    std::string warning;
    Evaluated e = evalSrc("polyhedron(points=[], faces=[]);",
                          [&](const std::string& m) { warning = m; });
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_TRUE(e.bodies[0].body->IsEmpty());
    EXPECT_EQ(warning, "") << warning;
}

TEST(Polyhedron, OpenMeshCarriesAnOriginalIdForPicking) {
    Evaluated e = evalSrc(kOpenCube);
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::MeshGL& mesh = *e.bodies[0].rawMesh;
    ASSERT_EQ(mesh.runOriginalID.size(), 1u);
    EXPECT_EQ(e.ev.idToNode.count(mesh.runOriginalID[0]), 1u);
    ASSERT_EQ(mesh.runIndex.size(), 2u);
    EXPECT_EQ(mesh.runIndex[1], mesh.triVerts.size());
}

// A closed mesh is still a solid however badly it's wound or built -- only
// an OPEN one takes the display-only path. Manifold's own status name for
// that case ("NotManifold") reads as though it covers these too; it doesn't.
TEST(Polyhedron, ClosedButUglyMeshesStillBuildSolids) {
    // All faces reversed (inside-out).
    Evaluated inverted = evalSrc(
        "polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],"
        "                   [0,0,10],[10,0,10],[10,10,10],[0,10,10]],"
        "           faces=[[3,2,1,0],[5,6,7,4],[1,5,4,0],[2,6,5,1],[3,7,6,2],[0,4,7,3]]);");
    ASSERT_EQ(inverted.bodies.size(), 1u);
    EXPECT_FALSE(inverted.bodies[0].isDisplayOnly());

    // Two tetrahedra meeting at a single (non-manifold) vertex.
    Evaluated pinched = evalSrc(
        "polyhedron(points=[[0,0,0],[10,0,0],[0,10,0],[0,0,10],"
        "                   [0,0,0],[-10,0,0],[0,-10,0],[0,0,-10]],"
        "           faces=[[0,2,1],[0,1,3],[1,2,3],[0,3,2],"
        "                  [4,6,5],[4,5,7],[5,6,7],[4,7,6]]);");
    ASSERT_EQ(pinched.bodies.size(), 1u);
    EXPECT_FALSE(pinched.bodies[0].isDisplayOnly());
}

// A NaN coordinate is NOT drawable: it would poison the scene bounding box
// and send a renderer's camera auto-fit to infinity. Such a mesh keeps the
// old drop-it behaviour -- but now says so instead of vanishing mutely.
// BelfrySCAD #1127: the skin() of a dovetail whose two 12-point end caps
// are not flat. How a face that is not flat folds is a choice; the
// first rule here folded the far cap across its middle where OpenSCAD
// runs it along an edge, and came out 0.007 larger. 6.79212 is OpenSCAD
// 2026.02's volume for exactly this polyhedron.
TEST(Polyhedron, FaceThatIsNotFlatFoldsAsOpenScadFoldsIt) {
    Evaluated e = evalSrc("v = [[[0.8, 0, 0], [0.65, 0, 0.158579], [0.65, 0, 0.441421], [1.15, 0, 0.941421], [1.15, 0, 1.05858], [1.00858, 0, 1.2], [-1.00858, 0, 1.2], [-1.15, 0, 1.05858], [-1.15, 0, 0.941421], [-0.65, 0, 0.441421], [-0.65, 0, 0.158579], [-0.8, 0, 0], [0.941667, 0.1, 0], [0.741667, 0.1, 0.2], [0.741667, 0.1, 0.4], [1.24167, 0.1, 0.9], [1.24167, 0.1, 1.1], [1.04167, 0.1, 1.3], [-1.04167, 0.1, 1.3], [-1.24167, 0.1, 1.1], [-1.24167, 0.1, 0.9], [-0.741667, 0.1, 0.4], [-0.741667, 0.1, 0.2], [-0.941667, 0.1, 0], [0.708333, 2.9, 0], [0.508333, 2.9, 0.2], [0.508333, 2.9, 0.4], [1.00833, 2.9, 0.9], [1.00833, 2.9, 1.1], [0.808333, 2.9, 1.3], [-0.808333, 2.9, 1.3], [-1.00833, 2.9, 1.1], [-1.00833, 2.9, 0.9], [-0.508333, 2.9, 0.4], [-0.508333, 2.9, 0.2], [-0.708333, 2.9, 0], [0.55, 3.185, 0], [0.4, 3, 0.158579], [0.4, 3, 0.441421], [0.9, 3, 0.941421], [0.9, 3, 1.05858], [0.758579, 3, 1.2], [-0.758579, 3, 1.2], [-0.9, 3, 1.05858], [-0.9, 3, 0.941421], [-0.4, 3, 0.441421], [-0.4, 3, 0.158579], [-0.55, 3.185, 0]], [[11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0], [36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47], [0, 13, 12], [0, 1, 13], [1, 2, 13], [13, 2, 14], [2, 3, 14], [14, 3, 15], [3, 4, 15], [15, 4, 16], [4, 5, 16], [16, 5, 17], [5, 6, 17], [17, 6, 18], [6, 19, 18], [6, 7, 19], [7, 8, 19], [19, 8, 20], [8, 21, 20], [8, 9, 21], [9, 10, 21], [21, 10, 22], [10, 11, 22], [22, 11, 23], [11, 0, 23], [23, 0, 12], [12, 13, 24], [24, 13, 25], [13, 14, 25], [25, 14, 26], [14, 27, 26], [14, 15, 27], [15, 16, 27], [27, 16, 28], [16, 17, 28], [28, 17, 29], [17, 18, 29], [29, 18, 30], [18, 31, 30], [18, 19, 31], [19, 20, 31], [31, 20, 32], [20, 21, 32], [32, 21, 33], [21, 22, 33], [33, 22, 34], [22, 35, 34], [22, 23, 35], [23, 12, 35], [35, 12, 24], [24, 25, 36], [36, 25, 37], [25, 26, 37], [37, 26, 38], [26, 39, 38], [26, 27, 39], [27, 28, 39], [39, 28, 40], [28, 29, 40], [40, 29, 41], [29, 30, 41], [41, 30, 42], [30, 43, 42], [30, 31, 43], [31, 32, 43], [43, 32, 44], [32, 33, 44], [44, 33, 45], [33, 34, 45], [45, 34, 46], [34, 47, 46], [34, 35, 47], [35, 24, 47], [47, 24, 36]]]; polyhedron(points=v[0], faces=v[1]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 6.79212, 1e-4);
}

TEST(Polyhedron, NonFiniteVertexIsDiscardedNotDisplayed) {
    std::string warning;
    Evaluated e = evalSrc("polyhedron(points=[[0,0,0],[2,0,0],[0,2,0],[0/0,0,2]],"
                          "           faces=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);",
                          [&](const std::string& m) { if (warning.empty()) warning = m; });
    // Upstream makes a non-finite point [0,0,0], with its own warning.
    for (const ColoredBody& b : e.bodies) EXPECT_FALSE(b.isDisplayOnly());
    EXPECT_NE(warning.find("Unable to convert points[3] = [nan, 0, 2] to a vec3 of numbers"), std::string::npos)
        << warning;
}

// It has no Manifold, so a boolean would have nothing to operate on. It is
// pulled aside like a `%` body and re-joined afterwards, leaving its valid
// siblings to merge normally.
TEST(Polyhedron, OpenMeshIsExcludedFromCsgButSurvivesIt) {
    Evaluated e = evalSrc(std::string("union() { translate([50,0,0]) cube(4); ") + kOpenCube + " }");
    ASSERT_EQ(e.bodies.size(), 2u);

    int solids = 0, displayOnly = 0;
    for (const ColoredBody& b : e.bodies) {
        if (b.isDisplayOnly()) ++displayOnly;
        else if (b.body && !b.body->IsEmpty()) {
            ++solids;
            EXPECT_NEAR(b.body->Volume(), 64.0, 1e-6);  // the cube, unharmed
        }
    }
    EXPECT_EQ(solids, 1);
    EXPECT_EQ(displayOnly, 1);
}

TEST(Polyhedron, PointsThatAreNotAListWarnAsOpenScadDoes) {
    // OpenSCAD 2026.11-RC1: "WARNING: Unable to convert points = 5 to a
    // vector of coordinates", and the top level is empty.
    std::vector<std::string> log;
    Evaluated e = evalSrc("polyhedron(points=5, faces=[[0,1,2]]);", [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(anyContains(log, "Unable to convert points = 5 to a vector of coordinates"))
        << ::testing::PrintToString(log);
    for (const ColoredBody& b : e.bodies) EXPECT_TRUE(!b.body || b.body->IsEmpty());
}

TEST(Polyhedron, FaceWithARepeatedPointIsTheTriangleItReducesTo) {
    // [0,1,2,2] repeats a point, and [0,2,4,3] has point 4 at point 3's
    // position: each is a triangle once the repeat is dropped. The tetrahedron comes out whole.
    std::vector<std::string> log;
    Evaluated e = evalSrc("polyhedron(points=[[0,0,0],[10,0,0],[0,10,0],[0,0,10],[0,0,10]],"
                          " faces=[[0,1,2,2],[0,3,1],[0,2,4,3],[1,3,2]]);",
                          [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(log.empty()) << ::testing::PrintToString(log);
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_EQ(e.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1000.0 / 6.0, 1e-9);
}

TEST(Polyhedron, KeyholeFaceIsTriangulatedByTheEarClipper) {
    // A square frame whose top and bottom are each ONE face: the outer
    // square, a bridge in to the hole, the hole the other way round, and the
    // bridge back out -- how some exporters write a face with a hole, with
    // the bridge's two ends repeated as separate points at the same place.
    // libtess2 merges those, so its triangles never name the copies and the
    // face falls to the ear clipper, which handles the slit. Volume
    // (10^2 - 4^2) * 2 = 168, which is also what OpenSCAD 2026.11-RC1 makes
    // of this file.
    std::vector<std::string> log;
    Evaluated e = evalSrc(
        "polyhedron(points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],[3,3,0],[7,3,0],[7,7,0],[3,7,0],"
        " [0,0,2],[10,0,2],[10,10,2],[0,10,2],[3,3,2],[7,3,2],[7,7,2],[3,7,2],"
        " [0,0,2],[3,3,2],[0,0,0],[3,3,0]],"
        " faces=[[8,12,13,14,15,17,16,11,10,9],[0,4,7,6,5,19,18,1,2,3],"
        "  [8,9,1,0],[9,10,2,1],[10,11,3,2],[11,8,0,3],"
        "  [4,5,13,12],[5,6,14,13],[6,7,15,14],[7,4,12,15]]);",
        [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(log.empty()) << ::testing::PrintToString(log);
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].body.has_value());
    EXPECT_EQ(e.bodies[0].body->Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 168.0, 1e-9);
    EXPECT_EQ(e.bodies[0].body->Genus(), 1);
}

TEST(Polyhedron, AFaceThatIsNotFlatFoldsAsInOpenScad) {
    // The split into triangles decides the shape. Volumes and areas of what OpenSCAD 2026.11-RC1 writes.
    struct Case { const char* code; double volume, area; };
    const Case cases[] = {
        {"polyhedron([[0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 10, 0], [0, 0, 5], [10, 0, 8], [10, 10, 5], [0, "
         "10, 8]],[[0, 1, 2, 3], [7, 6, 5, 4], [0, 4, 5, 1], [1, 5, 6, 2], [2, 6, 7, 3], [3, 7, 4, 0]]);",
         700, 468.628},
        {"polyhedron([[7.0949, 0.0, 0], [2.1399, 6.586, 0], [-3.0965, 2.2497, 0], [-6.8255, -4.959, 0], "
         "[1.7785, -5.4738, 0], [8.3749, -0.6964, 7.0338], [1.3552, 5.4144, 7.2916], [-3.9912, 1.6857, 8.44], "
         "[-7.4556, -4.9587, 7.4232], [0.333, -6.2225, 6.1228]],[[0, 1, 2, 3, 4], [9, 8, 7, 6, 5], [0, 5, 6, "
         "1], [1, 6, 7, 2], [2, 7, 8, 3], [3, 8, 9, 4], [4, 9, 5, 0]]);",
         677.824, 488.911},
        {"polyhedron([[8.2603, 0.0, 0], [2.6802, 4.6422, 0], [-3.2846, 5.6891, 0], [-9.8459, 0.0, 0], "
         "[-3.5613, -6.1683, 0], [2.4256, -4.2012, 0], [8.2603, 0.0, 11.1559], [2.6802, 4.6422, 7.0185], "
         "[-3.2846, 5.6891, 11.9123], [-9.8459, 0.0, 8.4067], [-3.5613, -6.1683, 7.2933], [2.4256, -4.2012, "
         "7.7602]],[[0, 1, 2, 3, 4, 5], [11, 10, 9, 8, 7, 6], [0, 6, 7, 1], [1, 7, 8, 2], [2, 8, 9, 3], [3, 9, "
         "10, 4], [4, 10, 11, 5], [5, 11, 6, 0]]);",
         1121.64, 665.411},
        // a face that ends on its first point
        {"polyhedron([[5.9372, 0.0, 0], [4.7639, 5.9738, 0], [-1.7661, 7.7378, 0], [-6.1438, 2.9587, 0], "
         "[-7.3593, -3.544, 0], [-1.3084, -5.7326, 0], [3.0362, -3.8073, 0], [5.9372, 0.0, 8.3016], [4.7639, "
         "5.9738, 10.4387], [-1.7661, 7.7378, 11.9269], [-6.1438, 2.9587, 8.1356], [-7.3593, -3.544, 11.4468], "
         "[-1.3084, -5.7326, 11.0823], [3.0362, -3.8073, 10.2161]],[[0, 1, 2, 3, 4, 5, 6], [13, 12, 11, 10, 9, "
         "8, 7, 13], [0, 7, 8, 1], [1, 8, 9, 2], [2, 9, 10, 3], [3, 10, 11, 4], [4, 11, 12, 5], [5, 12, 13, "
         "6], [6, 13, 7, 0]]);",
         1211.03, 696.034},
    };
    for (const Case& c : cases) {
        std::vector<std::string> log;
        Evaluated e = evalSrc(c.code, [&](const std::string& m) { log.push_back(m); });
        EXPECT_TRUE(log.empty()) << ::testing::PrintToString(log);
        ASSERT_EQ(e.bodies.size(), 1u);
        EXPECT_NEAR(e.bodies[0].body->Volume(), c.volume, c.volume * 1e-4) << c.code;
        EXPECT_NEAR(e.bodies[0].body->SurfaceArea(), c.area, c.area * 1e-4) << c.code;
    }
}

TEST(Polyhedron, AFaceOfHugeCoordinatesFoldsAsASmallOne) {
    // libtess2 multiplies coordinates in single precision, which overflows from about 1e25. 2^100 and 2^300 are exact.
    for (int power : {100, 300}) {
        Evaluated e = evalSrc("s = 2^" + std::to_string(power) + "; polyhedron(s * "
                              "[[0,0,0],[10,0,0],[10,10,0],[0,10,0],[0,0,5],[10,0,8],[10,10,5],[0,10,8]],"
                              "[[0,1,2,3],[7,6,5,4],[0,4,5,1],[1,5,6,2],[2,6,7,3],[3,7,4,0]]);");
        ASSERT_EQ(e.bodies.size(), 1u);
        EXPECT_NEAR(e.bodies[0].body->Volume() / std::pow(2.0, 3 * power), 700.0, 1e-9) << power;
    }
}

// -- sphere(style=) -------------------------------------------------------
//
// A BelfrySCAD extension naming the tessellation, with BOSL2's five style
// names and constructions. Every vertex/triangle count below was compared
// against BOSL2's own spheroid(r=10, style=..., circum=false, $fn=24), and
// the volumes matched exactly for aligned, stagger and icosa.
//
// Note BOSL2 *shadows* sphere() with its own module, so any comparison has
// to call spheroid() from a BOSL2-including file and sphere() from one
// without -- including BOSL2 to "check the reference" silently compares
// BOSL2 against itself, which is how the first run of this looked correct
// while testing nothing.

namespace {

struct SphereStats {
    size_t verts = 0;
    size_t tris = 0;
    double volume = 0.0;
};

SphereStats sphereStats(const std::string& code) {
    Evaluated e = evalSrc(code);
    EXPECT_EQ(e.bodies.size(), 1u);
    const manifold::Manifold& m = *e.bodies[0].body;
    return {static_cast<size_t>(m.NumVert()), static_cast<size_t>(m.NumTri()), m.Volume()};
}

} // namespace

TEST(SphereStyle, DefaultsToOrigAndIsUnchanged) {
    const SphereStats def = sphereStats("sphere(r=10, $fn=24);");
    const SphereStats orig = sphereStats("sphere(r=10, style=\"orig\", $fn=24);");
    EXPECT_EQ(def.verts, orig.verts);
    EXPECT_EQ(def.tris, orig.tris);
    EXPECT_NEAR(def.volume, orig.volume, 1e-9);
    // The pre-existing OpenSCAD construction: 24 segments x 12 stacks, no
    // pole vertices.
    EXPECT_EQ(orig.verts, 288u);
}

TEST(SphereStyle, AlignedPutsVerticesAtThePoles) {
    Evaluated e = evalSrc("sphere(r=10, style=\"aligned\", $fn=24);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Box bb = e.bodies[0].body->BoundingBox();
    // A pole vertex reaches the full radius; "orig" stops short of it.
    EXPECT_NEAR(bb.max.z, 10.0, 1e-9);
    EXPECT_NEAR(bb.min.z, -10.0, 1e-9);
    const manifold::Box origBb = evalSrc("sphere(r=10, style=\"orig\", $fn=24);").bodies[0].body->BoundingBox();
    EXPECT_LT(origBb.max.z, 10.0);
}

TEST(SphereStyle, AlignedTouchesTheAxesWhenFnIsDivisibleByFour) {
    // $fn divisible by 4 puts a ring on the equator and a vertex on each of
    // +-X and +-Y, so the bounding box reaches the full radius on every
    // axis. That is the whole point of the style.
    Evaluated e = evalSrc("sphere(r=10, style=\"aligned\", $fn=24);");
    const manifold::Box bb = e.bodies[0].body->BoundingBox();
    EXPECT_NEAR(bb.max.x, 10.0, 1e-9);
    EXPECT_NEAR(bb.max.y, 10.0, 1e-9);
    // ...whereas "orig" has no vertex on either axis and falls inside.
    const manifold::Box ob = evalSrc("sphere(r=10, style=\"orig\", $fn=24);").bodies[0].body->BoundingBox();
    EXPECT_LT(ob.max.x, 10.0);
}

TEST(SphereStyle, StaggerHasTheSameCountsAsAlignedButDiffers) {
    const SphereStats a = sphereStats("sphere(r=10, style=\"aligned\", $fn=24);");
    const SphereStats s = sphereStats("sphere(r=10, style=\"stagger\", $fn=24);");
    EXPECT_EQ(a.verts, s.verts);   // same lattice size...
    EXPECT_EQ(a.tris, s.tris);
    EXPECT_GT(std::fabs(a.volume - s.volume), 1.0);   // ...different shape
}

TEST(SphereStyle, EveryStyleMatchesBosl2sCounts) {
    // Compared against BOSL2 spheroid(r=10, style=..., circum=false, $fn=24).
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"aligned\", $fn=24);").verts, 266u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"aligned\", $fn=24);").tris, 528u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"stagger\", $fn=24);").verts, 266u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"octa\", $fn=24);").verts, 146u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"octa\", $fn=24);").tris, 288u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"icosa\", $fn=24);").verts, 252u);
    EXPECT_EQ(sphereStats("sphere(r=10, style=\"icosa\", $fn=24);").tris, 500u);
}

TEST(SphereStyle, EveryStyleMatchesBosl2sVolume) {
    // aligned/stagger/icosa agree with BOSL2 to the last digit. "octa" is
    // upstream OpenSCAD's construction (sphere(style="octa"), 2026-09), not
    // BOSL2's -- same 146/288 topology. 4026.4886 is the hull volume of an
    // independent port of upstream's createGeometryOcta.
    EXPECT_NEAR(sphereStats("sphere(r=10, style=\"aligned\", $fn=24);").volume, 4070.5524, 1e-3);
    EXPECT_NEAR(sphereStats("sphere(r=10, style=\"stagger\", $fn=24);").volume, 4082.1246, 1e-3);
    EXPECT_NEAR(sphereStats("sphere(r=10, style=\"icosa\", $fn=24);").volume, 4097.2467, 1e-3);
    EXPECT_NEAR(sphereStats("sphere(r=10, style=\"octa\", $fn=24);").volume, 4026.4886, 1e-3);
}

// "octa" must be EXACTLY symmetric under the octahedron's 48 symmetries, not
// to rounding: a copy rotated 90 degrees otherwise lands a hair off the
// original, and difference() of the two leaves a mass of sliver shards
// instead of nothing. It used to be Manifold::Sphere, symmetric to ~1e-15.
TEST(SphereStyle, OctaIsExactlyOctahedrallySymmetric) {
    for (int fn : {3, 8, 16, 21, 37, 64}) {
        const std::string sphere = "sphere(d=100, style=\"octa\", $fn=" + std::to_string(fn) + ")";
        Evaluated e = evalSrc(sphere + ";");
        const manifold::MeshGL64 mesh = e.bodies[0].body->GetMeshGL64();
        const size_t n = static_cast<size_t>(std::max(1, (fn + 3) / 4));
        EXPECT_EQ(mesh.vertProperties.size() / 3, 4 * n * n + 2) << fn;
        std::set<std::array<double, 3>> verts;
        for (size_t v = 0; v < mesh.vertProperties.size(); v += 3)
            verts.insert({mesh.vertProperties[v] + 0.0, mesh.vertProperties[v + 1] + 0.0, mesh.vertProperties[v + 2] + 0.0});
        std::array<int, 3> perm{0, 1, 2};
        do {
            for (int signs = 0; signs < 8; ++signs) {
                for (const std::array<double, 3>& p : verts) {
                    std::array<double, 3> q{};
                    for (int a = 0; a < 3; ++a) q[a] = ((signs >> a) & 1 ? -p[perm[a]] : p[perm[a]]) + 0.0;
                    EXPECT_TRUE(verts.count(q)) << fn;
                }
            }
        } while (std::next_permutation(perm.begin(), perm.end()));
        for (const char* rot : {"[90,0,0]", "[0,90,0]", "[0,0,90]", "[180,0,0]"}) {
            Evaluated d = evalSrc("difference() { " + sphere + "; rotate(" + rot + ") " + sphere + "; }");
            for (const ColoredBody& b : d.bodies) EXPECT_TRUE(!b.body || b.body->IsEmpty()) << fn << " " << rot;
        }
    }
}

TEST(SphereStyle, EveryStyleIsAClosedSolidUnderTheTrueVolume) {
    for (const char* st : {"orig", "aligned", "stagger", "octa", "icosa"}) {
        const SphereStats s = sphereStats(std::string("sphere(r=10, style=\"") + st + "\", $fn=24);");
        // Positive volume also means the winding is outward: an inverted
        // solid reports a NEGATIVE volume here, which is how the first cut
        // of aligned/stagger was caught. Checking |volume| would have missed
        // it entirely.
        EXPECT_GT(s.volume, 3900.0) << st;
        EXPECT_LT(s.volume, 4188.7902) << st;   // strictly inside the true sphere
        EXPECT_GT(s.tris, 100u) << st;
    }
}

TEST(SphereStyle, UnknownStyleWarnsAndFallsBackToOrig) {
    std::string last;
    Evaluated e = evalSrc("sphere(r=10, style=\"banana\", $fn=24);",
                           [&](const std::string& m) { last = m; });
    EXPECT_NE(last.find("unknown style"), std::string::npos) << last;
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(static_cast<size_t>(e.bodies[0].body->NumVert()), 288u);   // orig
}

TEST(SphereStyle, NonStringStyleWarnsAndFallsBackToOrig) {
    std::vector<std::string> log;
    Evaluated e = evalSrc("sphere(r=10, style=3, $fn=24);", [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(anyContains(log, "sphere: style must be a string")) << ::testing::PrintToString(log);
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(static_cast<size_t>(e.bodies[0].body->NumVert()), 288u);   // orig
}

TEST(SphereStyle, StyleRespectsFnAndRadius) {
    // Denser $fn subdivides further, and the radius scales the result.
    EXPECT_GT(sphereStats("sphere(r=10, style=\"icosa\", $fn=64);").tris,
              sphereStats("sphere(r=10, style=\"icosa\", $fn=24);").tris);
    const double v10 = sphereStats("sphere(r=10, style=\"aligned\", $fn=24);").volume;
    const double v20 = sphereStats("sphere(r=20, style=\"aligned\", $fn=24);").volume;
    EXPECT_NEAR(v20 / v10, 8.0, 1e-6);   // volume goes as r^3
}

// cube()'s size as OpenSCAD 2026.02.01 reads it: undef, absent or explicit,
// is the default of 1; anything but a number or three numbers warns and
// falls back to 1. Explicit undef built a zero-size cube -- nothing at all.
// BelfrySCAD #566: a closed tetrahedron with two faces wound backwards was
// reported as "mesh is not closed -- 0 boundary edge(s)". It is closed; say
// what is actually wrong, name an edge, and still draw it.
TEST(Primitives, PolyhedronWithReversedFacesSaysSo) {
    std::vector<std::string> log;
    Evaluated e = evalSrc("polyhedron([[0,0,0], [10,0,0], [0,10,0], [0,0,10]],\n"
                          "           [[0,1,2], [0,1,3], [0,2,3], [1,2,3]]);",
                          [&](const std::string& m) { log.push_back(m); });
    ASSERT_EQ(log.size(), 1u);
    EXPECT_NE(log[0].find("faces are not consistently wound -- 4 edge(s)"), std::string::npos) << log[0];
    EXPECT_NE(log[0].find("first at [0, 0, 0] - [10, 0, 0]"), std::string::npos) << log[0];
    EXPECT_EQ(log[0].find("not closed"), std::string::npos) << log[0];
    EXPECT_EQ(log[0].find("open surface"), std::string::npos) << log[0];
    ASSERT_EQ(e.bodies.size(), 1u);  // still drawn, as a display-only surface
}

TEST(Primitives, CubeBadSizeIsAUnitCube) {
    const std::pair<const char*, const char*> cases[] = {
        {"undef", ""},
        {"\"a\"", "size=\"a\""},
        {"[1,2]", "size=[1, 2]"},
        {"true", "size=true"},
        {"[1,\"a\",3]", "size=[1, \"a\", 3]"},
    };
    for (const auto& [arg, shown] : cases) {
        std::vector<std::string> log;
        Evaluated e = evalSrc(std::string("cube(") + arg + ");", [&](const std::string& m) { log.push_back(m); });
        ASSERT_EQ(e.bodies.size(), 1u) << arg;
        ASSERT_TRUE(e.bodies[0].body.has_value()) << arg;
        EXPECT_NEAR(e.bodies[0].body->Volume(), 1.0, 1e-9) << arg;
        if (*shown == '\0') {
            EXPECT_TRUE(log.empty()) << arg;
        } else {
            ASSERT_EQ(log.size(), 1u) << arg;
            EXPECT_EQ(log[0], std::string("WARNING: Unable to convert cube(") + shown +
                                  ", ...) parameter to a number or a vec3 of numbers in file <string>, line 1")
                << arg;
        }
    }
}

TEST(Primitives, CubeKeepsTheSidesItReadBeforeABadOne) {
    // Value::getVec3 assigns element by element and stops at the first that
    // is not a number, so the sides before it stay set. Checked against
    // OpenSCAD 2026.02.01: cube([1,2,undef]) and cube([1,2,"x"]) are 1x2x1
    // (and warn); cube([1,"a",3]) is 1x1x1.
    for (const char* arg : {"[1,2,undef]", "[1,2,\"x\"]"}) {
        std::vector<std::string> log;
        Evaluated e = evalSrc(std::string("cube(") + arg + ");", [&](const std::string& m) { log.push_back(m); });
        ASSERT_EQ(e.bodies.size(), 1u) << arg;
        EXPECT_NEAR(e.bodies[0].body->Volume(), 2.0, 1e-9) << arg;
        EXPECT_EQ(log.size(), 1u) << arg;
    }
}
