// Geometry builtins at their edges: empty, infinite and malformed operands of the
// primitives, extrusions, booleans, hull/minkowski, levelset, roof, offset and alpha_wrap.

#include "test_helpers.hpp"

#include "../src/builtins/builtins.hpp"
#include "openscad_cpp_evaluator/offset3d.hpp"
#include "openscad_cpp_evaluator/segments.hpp"

#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

struct Drawn {
    double volume = 0, area2d = 0;
    manifold::Box box;
    manifold::Rect rect;
    size_t solids = 0, sections = 0;   // non-empty ones
    std::vector<std::string> log;
    bool said(const std::string& s) const { return anyContains(log, s); }
};

Drawn draw(const std::string& src) {
    Drawn d;
    Evaluated e = evaluateSrc(src, [&](const std::string& m) { d.log.push_back(m); });
    for (const ColoredBody& b : e.bodies) {
        if (b.body && !b.body->IsEmpty()) {
            ++d.solids;
            d.volume += b.body->Volume();
            d.box = d.solids == 1 ? b.body->BoundingBox() : d.box.Union(b.body->BoundingBox());
        }
        if (b.section && !b.section->IsEmpty()) {
            ++d.sections;
            d.area2d += b.section->Area();
            d.rect = d.sections == 1 ? b.section->Bounds() : d.rect.Union(b.section->Bounds());
        }
    }
    return d;
}

// The echo of `expr` after `defs`, without its "ECHO: ".
std::string echoOf(const std::string& expr, const std::string& defs = "") {
    std::string got = "<nothing>";
    evalSrc(defs + " echo(" + expr + ");", [&](const std::string& m) {
        if (m.rfind("ECHO: ", 0) == 0) got = m.substr(6);
    });
    return got;
}

} // namespace

// ---- $fn/$fa/$fs/$fe ------------------------------------------------------

TEST(BcovSegments, AnInfiniteCountOrToleranceLeavesATriangle) {
    // OpenSCAD: circle(10, $fn=1/0) is a triangle.
    for (const char* src : {"circle(10, $fn=1/0);", "circle(10, $fe=1/0);"}) {
        Evaluated e = evalSrc(src);
        ASSERT_EQ(e.bodies.size(), 1u) << src;
        EXPECT_EQ(e.bodies[0].section->NumVert(), 3u) << src;
    }
}

TEST(BcovSegments, MissingOrNonNumericSettingsReadAsTheDefaults) {
    CSGParams params;
    params["fn"] = Value{true};
    const Discretizer d = Discretizer::fromParams(params);
    EXPECT_EQ(d.fn, 0.0);
    EXPECT_EQ(d.fe, 0.0);
    EXPECT_EQ(d.fa, 12.0);
    EXPECT_EQ(d.fs, 2.0);
}

TEST(BcovSegments, NoCountWithoutAFiniteAngleRadiusOrTwist) {
    Discretizer d;
    EXPECT_EQ(d.circular(10, kInf), std::nullopt);
    EXPECT_EQ(d.helixSlices(1e-20, 10, 90), std::nullopt);
    EXPECT_EQ(d.helixSlices(100, kNan, 90), std::nullopt);
    EXPECT_EQ(d.helixSlices(100, 10, kNan), std::nullopt);
    EXPECT_EQ(d.conicalHelixSlices(1e-20, 10, 90, 2), std::nullopt);
    EXPECT_EQ(d.diagonalSlices(1e-20, 10), std::nullopt);
    d.fn = kInf;
    EXPECT_EQ(d.helixSlices(100, 10, 90), std::nullopt);
    EXPECT_EQ(d.conicalHelixSlices(100, 10, 90, 2), std::nullopt);
    EXPECT_EQ(d.diagonalSlices(100, 10), std::nullopt);
}

TEST(BcovSegments, FnSetsTheSlicesOfEveryKindOfExtrusion) {
    Discretizer d;
    d.fn = 36;
    EXPECT_EQ(d.conicalHelixSlices(100, 10, 90, 2), 9);     // a quarter of the 36
    EXPECT_EQ(d.conicalHelixSlices(100, 10, 1, 2), 1);
    EXPECT_EQ(d.diagonalSlices(100, 10), 36);
}

TEST(BcovSegments, ATwistCoarserThanItsRadiusTakesOneSlicePer120Degrees) {
    Discretizer d;
    d.fe = 20;
    EXPECT_EQ(d.helixSlices(100, 10, 360), 3);   // r = 10 < $fe
    EXPECT_EQ(d.helixSlices(100, 10, 10), 1);
}

TEST(BcovSegments, SplittingAnOutline) {
    const manifold::SimplePolygon square{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    Discretizer d;
    EXPECT_TRUE(d.splitOutline({}, 10, 1, 1, 4, 0).empty());
    // No slices: only the outline itself is measured, so a 10-long edge at
    // $fs=2 is 5 pieces however large the scale.
    EXPECT_EQ(d.splitOutline(square, 0, 1, 9, 0, 0).size(), 20u);
    // $fa=12 allows 30 pieces round the outline: $fs=1 asks for 40.
    d.fs = 1;
    EXPECT_LE(d.splitOutline(square, 0, 1, 1, 1, 0).size(), 30u);
    EXPECT_GE(d.splitOutline(square, 0, 1, 1, 1, 0).size(), 27u);
    // An outline that already has 360/$fa points is left alone.
    d.fa = 90;
    EXPECT_EQ(d.splitOutline(square, 0, 1, 1, 1, 0).size(), 4u);
}

// ---- 2D primitives --------------------------------------------------------

TEST(BcovPrimitives2D, SizesThatAreNotPositiveAndFiniteDrawNothing) {
    for (const char* src : {"circle(r=0);", "circle(r=-1);", "circle(r=1/0);", "square([1,-1]);", "square([1/0,1]);",
                            "square([1,1/0]);", "cube([1,0,1]);"}) {
        const Drawn d = draw(src);
        EXPECT_EQ(d.sections + d.solids, 0u) << src;
    }
}

TEST(BcovPrimitives2D, AnUnreadableSquareSizeIsAUnitSquareWithAWarning) {
    for (const auto& [src, shown] : std::vector<std::pair<std::string, std::string>>{
             {"square(\"a\");", "\"a\""}, {"square([2,\"a\"]);", "[2, \"a\"]"}, {"square([\"a\",2]);", "[\"a\", 2]"}}) {
        const Drawn d = draw(src);
        EXPECT_NEAR(d.area2d, 1.0, 1e-9) << src;
        EXPECT_TRUE(d.said("Unable to convert square(size=" + shown +
                           ", ...) parameter to a number or a vec2 of numbers"))
            << src;
    }
}

TEST(BcovPrimitives2D, AnUnreadablePointCountsAsTheOrigin) {
    for (const char* point : {"1", "[1, 1, 1]", "[1, \"a\"]", "[1, 1/0]"}) {
        const Drawn d = draw(std::string("polygon([") + point + ", [4,0], [0,4]]);");
        EXPECT_NEAR(d.area2d, 8.0, 1e-6) << point;
        EXPECT_TRUE(d.said("Unable to convert points[0] = ")) << point;
    }
}

TEST(BcovPrimitives2D, AnEnormousPathIndexIsReportedAndSkipped) {
    const Drawn d = draw("polygon([[0,0],[1,0],[0,1]], paths=[[0,1,2,1e30]]);");
    EXPECT_NEAR(d.area2d, 0.5, 1e-9);
    EXPECT_TRUE(d.said("Point index 18446744073709551615 is out of bounds (from paths[0][3])"));
}

TEST(BcovPrimitives2D, PolygonReadsAnObjectsPointsAndPaths) {
    EXPECT_NEAR(draw("polygon(object(points=[[0,0],[4,0],[0,4]]));").area2d, 8.0, 1e-6);
    EXPECT_NEAR(draw("polygon(object(vertices=[[0,0],[4,0],[4,4],[0,4]], paths=[[0,1,2]]));").area2d, 8.0, 1e-6);
    try {
        draw("polygon(object(paths=[[0,1,2]]));");
        FAIL() << "an object without points must be an error";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("polygon: object has no 'vertices' (or 'points') key"), std::string::npos)
            << e.what();
    }
}

// ---- polyhedron -----------------------------------------------------------

TEST(BcovPolyhedron, DegenerateFacesAddNothing) {
    const Drawn d = draw("polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[0,1,2],[0,3,1],[1,3,2],[2,3,0],"
                         "[0,0,1],[0,1,1],[0,1,0],[2,2,2,2],[0,1,0,1]]);");
    EXPECT_NEAR(d.volume, 1.0 / 6, 1e-9);
    EXPECT_TRUE(d.log.empty());
}

TEST(BcovPolyhedron, AFaceOfCollinearPointsClosesASplitEdge) {
    // The edge 0-1 is split at 8 and 9 on one side only; the flat face
    // [1,0,8,9] joins the two sides. OpenSCAD's volume: 27.
    const Drawn d = draw("polyhedron([[0,0,0],[3,0,0],[3,3,0],[0,3,0],[0,0,3],[3,0,3],[3,3,3],[0,3,3],[1,0,0],[2,0,0]],"
                         "[[1,2,3,0],[7,6,5,4],[4,5,1,9,8,0],[5,6,2,1],[6,7,3,2],[7,4,0,3],[8,9,1,0]]);");
    EXPECT_NEAR(d.volume, 27.0, 1e-9);
    EXPECT_TRUE(d.log.empty());
}

TEST(BcovPolyhedron, TwoItemListsThatAreNotAVnfAreReadAsPoints) {
    const Drawn faces = draw("polyhedron([[[0,0,0],[1,0,0],[0,1,0],[0,0,1]], \"a\"]);");
    EXPECT_EQ(faces.solids, 0u);
    EXPECT_TRUE(faces.said("Unable to convert points[1] = \"a\" to a vec3 of numbers"));
    EXPECT_TRUE(faces.said("Unable to convert faces = undef to a vector of vector of point indices"));
    const Drawn verts = draw("polyhedron([\"a\", [[0,1,2]]]);");
    EXPECT_EQ(verts.solids, 0u);
    EXPECT_TRUE(verts.said("Unable to convert points[0] = \"a\" to a vec3 of numbers"));
    EXPECT_TRUE(draw("polyhedron(\"a\");").said("Unable to convert points = \"a\" to a vector of coordinates"));
}

// ---- extrusions, projection, offset ---------------------------------------

TEST(BcovExtrude, AnInfiniteHeightIsAHundredWithAMessage) {
    const Drawn d = draw("linear_extrude(height=1/0) square(1);");
    EXPECT_NEAR(d.volume, 100.0, 1e-9);
    EXPECT_TRUE(d.said("height when specified should be a number"));
}

TEST(BcovExtrude, AVectorThatIsNotThreeNumbersIsStraightUp) {
    const Drawn d = draw("linear_extrude(v=[\"a\",1,3]) square(1);");
    EXPECT_NEAR(d.volume, 1.0, 1e-9);
    EXPECT_NEAR(d.box.max.y, 1.0, 1e-9);
    EXPECT_TRUE(d.said("v when specified should be a 3d vector"));
}

TEST(BcovExtrude, AZeroVectorOrHeightDrawsNothing) {
    EXPECT_EQ(draw("linear_extrude(height=5, v=[0,0,0]) square(1);").solids, 0u);
    EXPECT_EQ(draw("linear_extrude(height=0, twist=20) square(4);").solids, 0u);
}

TEST(BcovExtrude, AVectorLeaningOnlyInYSlidesTheTopInY) {
    const Drawn d = draw("linear_extrude(v=[0,5,10]) square(1);");
    EXPECT_NEAR(d.volume, 10.0, 1e-6);
    EXPECT_NEAR(d.box.max.x, 1.0, 1e-6);
    EXPECT_NEAR(d.box.max.y, 6.0, 1e-6);
}

TEST(BcovExtrude, TwistWithAScaleInYAloneMatchesOpenScad) {
    const Drawn d = draw("linear_extrude(height=10, twist=90, scale=[1,2], $fn=24) square(4);");
    EXPECT_NEAR(d.volume, 239.994, 0.01);
    EXPECT_NEAR(d.box.min.y, -8.0, 1e-6);
    EXPECT_NEAR(d.box.max.y, 4.63384, 1e-4);
}

TEST(BcovExtrude, ANegativeScaleEndsInARidge) {
    // Counted as 0, as OpenSCAD does: half the prism's volume.
    EXPECT_NEAR(draw("linear_extrude(height=10, scale=[-1,1]) square(4);").volume, 80.0, 1e-3);
    EXPECT_NEAR(draw("linear_extrude(height=10, scale=[1,-1]) square(4);").volume, 80.0, 1e-3);
}

TEST(BcovExtrude, RotateExtrudeAngles) {
    // An octagonal ring of radii 2 and 3: (9 - 4) * 2 sqrt(2).
    EXPECT_NEAR(draw("rotate_extrude(angle=1/0, $fn=8) translate([2,0]) square(1);").volume, 10 * std::numbers::sqrt2,
                1e-6);
    EXPECT_EQ(draw("rotate_extrude(angle=0, $fn=8) translate([2,0]) square(1);").solids, 0u);
    EXPECT_EQ(draw("rotate_extrude($fn=8) square(0);").solids, 0u);
}

TEST(BcovExtrude, OnlyATrueBooleanCuts) {
    // Base radius 4 at z=-1: the silhouette is 32, the cut at z=0 is 18.
    const std::string cone = " translate([0,0,-1]) cylinder(h=4, r1=4, r2=0, $fn=4);";
    EXPECT_NEAR(draw("projection(cut=1)" + cone).area2d, 32.0, 1e-6);
    EXPECT_NEAR(draw("projection(cut=true)" + cone).area2d, 18.0, 1e-6);
    EXPECT_EQ(draw("projection() cube(0);").sections, 0u);
}

TEST(BcovExtrude, OffsetOfNothingOrByInfinityIsNothing) {
    for (const char* src : {"offset(1);", "offset(1) cube(0);", "offset(delta=1/0) cube(1);", "offset(r=1/0) square(1);"}) {
        const Drawn d = draw(src);
        EXPECT_EQ(d.solids + d.sections, 0u) << src;
    }
}

TEST(BcovText, UndefinedTextIsSilentlyNothing) {
    const Drawn d = draw("text(undef);");
    EXPECT_EQ(d.sections, 0u);
    EXPECT_TRUE(d.log.empty());
}

TEST(BcovText, ASpaceMovesTheNextLetterAndDrawsNothing) {
    const Drawn close = draw("text(\"II\");"), apart = draw("text(\"I I\");");
    EXPECT_GT(close.area2d, 0.0);
    EXPECT_NEAR(apart.area2d, close.area2d, 1e-3 * close.area2d);
    EXPECT_GT(apart.rect.max.x, close.rect.max.x + 1);
}

// ---- color, export_as, profile_time ---------------------------------------

TEST(BcovColor, OutOfRangeComponentsWarn) {
    EXPECT_TRUE(draw("color([-1,0,0]) cube(1);")
                    .said("color() expects numbers between 0.0 and 1.0. Value of -1.0 is out of range"));
    EXPECT_TRUE(draw("color(\"red\", 2) cube(1);")
                    .said("color() expects alpha between 0.0 and 1.0. Value of 2.0 is out of range"));
}

TEST(BcovExportAs, AnEmptyNameWarnsAndNamesNothing) {
    std::vector<std::string> log;
    Evaluated e = evaluateSrc("export_as(\"\") cube(1);", [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(anyContains(log, "export_as() needs a non-empty name string"));
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_FALSE(e.bodies[0].exportName);
}

// ---- booleans and hull/minkowski ------------------------------------------

TEST(BcovBooleans, EmptySolidsAsOperands) {
    EXPECT_EQ(draw("union() { cube(0); cube(0); }").solids, 0u);
    EXPECT_NEAR(draw("union() { cube(0); cube(1); }").volume, 1.0, 1e-9);
    EXPECT_EQ(draw("intersection() { cube(0); cube(1); }").solids, 0u);
    EXPECT_EQ(draw("intersection() { cube(1); cube(0); }").solids, 0u);
    EXPECT_EQ(draw("difference() { cube(0); cube(1); }").solids, 0u);
    // Neither half's emptiness is known before the union is evaluated.
    EXPECT_NEAR(draw("union() { difference() { cube(1); translate([5,5,5]) cube(1); }"
                     " difference() { translate([2,0,0]) cube(1); translate([5,5,5]) cube(1); } }")
                    .volume,
                2.0, 1e-9);
}

TEST(BcovBooleans, AnOperandThatOverflowedIsLeftOut) {
    EXPECT_NEAR(draw("union() { cube(1); scale(1e200) scale(1e200) cube(1); }").volume, 1.0, 1e-9);
}

TEST(BcovTopology, FillingNothingIsNothing) { EXPECT_EQ(draw("fill() square(0);").sections, 0u); }

TEST(BcovTopology, MinkowskiWithAnEmptyShape) {
    // As OpenSCAD: an empty solid is passed over, an empty outline empties the sum.
    EXPECT_NEAR(draw("minkowski() { cube(3); cube(0); }").volume, 27.0, 1e-9);
    EXPECT_NEAR(draw("minkowski() { cube(0); cube(3); }").volume, 27.0, 1e-9);
    EXPECT_EQ(draw("minkowski() { square(3); square(0); }").sections, 0u);
}

TEST(BcovTopology, MinkowskiWithAnOverflowedSolidSaysSo) {
    const std::string bad = "() { cube(1); scale(1e200) scale(1e200) cube(1); }";
    const Drawn sum = draw("minkowski" + bad);
    EXPECT_EQ(sum.solids, 0u);
    EXPECT_TRUE(sum.said("minkowski: result is not manifold"));
    EXPECT_TRUE(draw("minkowski_difference" + bad).said("minkowski_difference: result is not manifold"));
}

// ---- render() measurements ------------------------------------------------

TEST(BcovMeasure, SeveralFlatShapesAreMeasuredAsOne) {
    EXPECT_EQ(echoOf("o.area, o.dim, len(o.paths)", "o = render() { square(1); translate([5,0]) square(1); };"),
              "2, 2, 2");
}

TEST(BcovMeasure, AnEmptySolidMeasuresAsNothing) {
    EXPECT_EQ(echoOf("o.dim, o.volume, o.boundingbox", "o = render() { cube(0); };"), "0, 0, undef");
}

TEST(BcovMeasure, CornersWhereSolidsTouchAreNotWelded) {
    // Two cubes meeting at a corner or along an edge: welding would pinch the
    // corner, or give the edge four faces, so all 16 points stay.
    const char* corner = "o = render() { cube(1); translate([1,1,1]) cube(1); };";
    const char* edge = "o = render() { cube(1); translate([1,1,0]) cube(1); };";
    EXPECT_EQ(echoOf("len(o.vertices), o.volume", corner), "16, 2");
    EXPECT_EQ(echoOf("len(o.vertices), o.volume", edge), "16, 2");
}

TEST(BcovMeasure, AnOpenSurfaceIsBoundedByItsOwnPoints) {
    EXPECT_EQ(echoOf("o.boundingbox", "o = render() { polyhedron([[5,6,7],[1,8,9],[2,0,3]], [[0,1,2]]); };"),
              "[[1, 0, 3], [5, 8, 9]]");
}

TEST(BcovMeasure, OverflowedSolidsAreLeftOut) {
    const std::string bad = "scale(1e200) scale(1e200) cube(1);";
    std::vector<std::string> log;
    evalSrc("o = render() { " + bad + " }; echo(o.dim); p = render() { cube(2); " + bad + " }; echo(p.volume);",
            [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(anyContains(log, "render(): NonFiniteVertex; nothing to measure"));
    EXPECT_TRUE(anyContains(log, "ECHO: 0"));
    EXPECT_TRUE(anyContains(log, "ECHO: 8"));
}

TEST(BcovMeasure, ColourInsideAMeasurementLeavesNoTrace) {
    Evaluated e = evalSrc("o = render() { color(\"red\") cube(2); }; cube(o.volume);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 512.0, 1e-6);
    EXPECT_EQ(e.ev.idToColor.size(), 1u);
}

TEST(BcovMeasure, RenderModuleNeedsTheEvaluationPass) {
    // A levelset() field runs while geometry is being built.
    std::vector<std::string> log;
    evalSrc("module m() cube(1); f = function(x, y) is_undef(render_module(\"m\")) ? 1 : -1;"
            "levelset(f, [[0,0],[1,1]], edge=1);",
            [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(anyContains(log, "render_module(): geometry is only available during evaluation"));
}

TEST(BcovMeasure, PointsThatAreOneInSinglePrecisionAreWelded) {
    // A tetrahedron whose corner at x=1000 is written twice, 1e-5 apart: open
    // as given, but its drawn (float) mesh has the two corners in one place.
    EXPECT_EQ(echoOf("len(o.vertices), len(o.faces)",
                     "o = render() { polyhedron([[0,0,0],[1000,0,0],[0,1000,0],[0,0,1000],[1000.00001,0,0]],"
                     "[[0,1,2],[0,3,4],[4,3,2],[2,3,0]]); };"),
              "4, 4");
}

TEST(BcovMeasure, AnEmptyOutlineHasNoBounds) {
    EXPECT_EQ(echoOf("o.area, o.perimeter, o.paths, o.boundingbox", "o = render() { square(0); };"), "0, 0, [], undef");
}

TEST(BcovMeasure, SeveralOverflowedSolidsAreReportedOnce) {
    std::vector<std::string> log;
    evalSrc("o = render() { for (i = [1, 2]) scale(1e200) scale(1e200) cube(i); }; echo(o.dim);",
            [&](const std::string& m) { log.push_back(m); });
    ASSERT_EQ(log.size(), 2u) << ::testing::PrintToString(log);
    EXPECT_NE(log[0].find("render(): NonFiniteVertex; nothing to measure"), std::string::npos);
    EXPECT_EQ(log[1], "ECHO: 0");
}

// ---- odds and ends of the builtins above ----------------------------------

TEST(BcovSegments, ANonNumericFnCountsAsZero) {
    // As OpenSCAD: circle(10) at the default $fa=12 has 30 sides.
    EXPECT_EQ(evalSrc("circle(10, $fn=\"a\");").bodies.at(0).section->NumVert(), 30u);
}

TEST(BcovExtrude, TwistWithAUniformScaleMatchesOpenScad) {
    EXPECT_NEAR(draw("linear_extrude(height=10, twist=90, scale=2) square(4);").volume, 373.674, 0.01);
    EXPECT_NEAR(draw("linear_extrude(height=10, twist=90, scale=0.5) square(4);").volume, 94.2813, 0.001);
}

TEST(BcovPolyhedron, AnOpenMeshTooLargeToDrawIsDiscarded) {
    const Drawn d = draw("polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1e300]], [[0,1,2],[0,3,1],[1,3,2]]);");
    EXPECT_EQ(d.solids, 0u);
    EXPECT_TRUE(d.said("polyhedron: NotManifold; geometry discarded"));
}

TEST(BcovPolyhedron, ASelfCrossingFaceIsStillCoveredEdgeToEdge) {
    // The base's sides cross; its signed area is 1.5, so the solid under the
    // apex 5 above it has the signed volume 1.5 * 5 / 3.
    const Drawn d = draw("polyhedron([[0,0,0],[4,0,0],[0,3,0],[3,2,0],[2,1,5]],"
                         "[[0,1,2,3],[1,0,4],[2,1,4],[3,2,4],[0,3,4]]);");
    EXPECT_NEAR(d.volume, 2.5, 1e-9);
}

TEST(BcovProfileTime, ALabelWithoutAFileNamesOnlyTheLine) {
    oscad::Position pos;
    pos.line = 7;
    pos.origin = "";
    EXPECT_EQ(profileLabel(Value{}, pos), "line 7");
    pos.origin = "/a/b/part.scad";
    EXPECT_EQ(profileLabel(Value{}, pos), "line 7 of part.scad");
}

TEST(BcovProfileTime, AModuleInsideACachedSubtreeStillReports) {
    auto cache = std::make_shared<ManifoldCache>();
    const std::string src = "module m() { profile_time(\"part\") sphere(3); } union() { m(); translate([9,0,0]) cube(1); }";
    evalSrcWithCache(src, cache);
    std::vector<std::string> log;
    evalSrcWithCache(src, cache, [&](const std::string& m) { log.push_back(m); });
    ASSERT_EQ(log.size(), 1u) << ::testing::PrintToString(log);
    EXPECT_EQ(log[0].rfind("PROFILE: part: ", 0), 0u) << log[0];
    EXPECT_NE(log[0].find("geometry cached"), std::string::npos) << log[0];
}

TEST(BcovBooleans, ReachedThroughAModuleValue) {
    // `%`, `*` and an untaken `if` are no operands; an empty call is one.
    EXPECT_NEAR(draw("i = module intersection; i() { cube(2); *cube(1); if (false) cube(1); }").volume, 8.0, 1e-9);
    Evaluated e = evalSrc("i = module intersection; i() { cube(2); %cube(1); }");
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 8.0, 1e-9);
    EXPECT_EQ(e.bodies[1].role, BodyRole::Background);
}

TEST(BcovBooleans, AnEmptyPartBesideOneNotYetEvaluated) {
    const std::string cut = "difference() { cube(1); translate([.5,0,0]) cube(1); } ";
    EXPECT_NEAR(draw("union() { " + cut + "cube(0); }").volume, 0.5, 1e-9);
    EXPECT_NEAR(draw("union() { cube(0); " + cut + "}").volume, 0.5, 1e-9);
    // ... and one that turns out empty is dropped like any other.
    const std::string gone = "difference() { cube(1); cube(2); } ";
    EXPECT_EQ(draw("union() { " + gone + "cube(0); }").solids, 0u);
}

TEST(BcovBooleans, KeepingTheMinuendsColourDropsAPartCutAwayWhole) {
    const std::string src = "difference() { union() { color(\"red\") cube(1); color(\"blue\") translate([5,0,0]) cube(2); }"
                            " hull() { translate([-1,-1,-1]) cube(3); } translate([6,-1,-1]) cube(9); }";
    Evaluated e{parseSrc(src), nullptr, Evaluator(), {}, {}};
    e.ev.keepMinuendColor = true;
    e.scope = oscad::buildScopes(e.ast);
    EvalContext ctx = EvalContext::makeRoot(e.scope.get());
    e.bodies = e.ev.evaluate(e.ast, ctx);
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 4.0, 1e-9);   // half the blue cube, the red one gone
    const manifold::MeshGL mesh = e.bodies[0].body->GetMeshGL();
    for (uint32_t id : mesh.runOriginalID) {
        const auto& c = e.ev.idToColor.at(id);
        ASSERT_TRUE(c);
        EXPECT_NEAR((*c)[2], 1.0, 1e-6);
        EXPECT_NEAR((*c)[0], 0.0, 1e-6);
    }
}

TEST(BcovTopology, MinkowskiByAnOutlineWithAPointAlongItsSide) {
    EXPECT_NEAR(draw("minkowski() { square(1); polygon([[0,0],[1,0],[2,0],[2,2],[0,2]]); }").area2d, 9.0, 1e-6);
}

TEST(BcovTopology, MeshRepairSaysWhenItCannotCloseAMesh) {
    // A tetrahedron with a fin on one edge, which three faces then share. The
    // doubled corner gives the repair something to do, the fin defeats it.
    const Drawn d = draw("mesh_repair() polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1],[1,-1,-1],[1,0,1e-8]],"
                         "[[0,1,2],[0,3,5],[1,3,2],[2,3,0],[0,1,4]]);");
    EXPECT_TRUE(d.said("mesh_repair: could not rebuild the repaired mesh (NotManifold); geometry left unchanged"));
}

TEST(BcovTopology, MeshRepairSaysWhyAHoleIsLeftOpen) {
    // The fin alone: nothing to repair, and its two open edges run into the
    // edge with three faces.
    const Drawn d = draw("mesh_repair() polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1],[1,-1,-1]],"
                         "[[0,1,2],[0,3,1],[1,3,2],[2,3,0],[0,1,4]]);");
    EXPECT_TRUE(d.said("mesh_repair: 1 hole(s) left open -- its rim runs into an edge with three or more faces, "
                       "or the faces cannot be wound one way"));
}

TEST(BcovLevelSet, FieldsAndEdgesOfTheWrongKind) {
    EXPECT_TRUE(draw("levelset(module cube, [[0,0],[1,1]], edge=1);")
                    .said("levelset(): the field function needs function(x,y) for 2D or function(x,y,z) for 3D"));
    EXPECT_TRUE(draw("levelset([[1,2],[3,4]], edge=[1]);")
                    .said("levelset(): a field array needs bounds=, or edge= (its sample spacing) to place it"));
}

TEST(BcovLevelSet, ARegionTooSmallForItsGridIsNothing) {
    // Inside only at one corner, and there by next to nothing: the surface
    // lies within rounding error of that corner.
    const std::string field = "levelset([[1e-30,-1],[-1,-1]], bounds=[[0,0],[1,1]], isovalue=[0,1/0]);";
    EXPECT_EQ(draw(field).sections, 0u);
}

TEST(BcovLevelSet, AResampledGridReachesItsLastSample) {
    // The last node at x = -2 + 3.1 lands a rounding error past the bounds.
    const Drawn d = draw("f = [for (i=[0:2]) [for (j=[0:2]) [for (k=[0:2]) 1-i ]]];"
                         "levelset(f, bounds=[[-2,-2,-2],[1.1,1.1,1.1]], edge=1.1);");
    EXPECT_NEAR(d.volume, 3.1 * 3.1 * 1.55, 1e-6);
    EXPECT_NEAR(d.box.max.x, 1.1, 1e-9);
}

// ---- roof() ------------------------------------------------------------------

namespace {

manifold::CrossSection outlineOf(const std::string& shape) {
    Evaluated e = evalSrc("union() {" + shape + "}");
    return *e.bodies.at(0).section;
}

// The volume of the straight-skeleton roof over `shape`, layer by layer: at
// height t it is the outline moved in by t, its corners kept sharp.
double straightRoofVolume(const std::string& shape, double top) {
    const manifold::CrossSection cs = outlineOf(shape);
    constexpr int kLayers = 400;
    double sum = 0;
    for (int i = 0; i < kLayers; ++i)
        sum += cs.Offset(-top * (i + 0.5) / kLayers, manifold::CrossSection::JoinType::Miter, 1000).Area();
    return sum * top / kLayers;
}

// The same for the Voronoi roof, as high as the outline is far away: at height
// t it is every point further than t from the outline.
double voronoiRoofVolume(const std::string& shape, double top) {
    const manifold::CrossSection cs = outlineOf(shape);
    constexpr int kLayers = 400;
    double sum = 0;
    for (int i = 0; i < kLayers; ++i)
        sum += cs.Offset(-top * (i + 0.5) / kLayers, manifold::CrossSection::JoinType::Round, 2, 180).Area();
    return sum * top / kLayers;
}

// `shape` is written with `e`, the grid roof() snaps an outline this size to.
// A few hundred of those -- less than a thousandth of a unit -- leave corners
// all but on edges and edges all but on each other, and the roof must still be
// that of the plain shape, e = 0.
void expectRoofIgnoresHairlines(const char* method, const std::string& shape) {
    const Drawn d = draw(std::string("e=pow(2,-20); roof(method=\"") + method + "\", $fa=3) " + shape);
    ASSERT_EQ(d.solids, 1u) << shape;
    EXPECT_TRUE(d.log.empty()) << shape;
    const std::string plain = "e=0; " + shape;
    const double want = std::string(method) == "straight" ? straightRoofVolume(plain, d.box.max.z)
                                                          : voronoiRoofVolume(plain, d.box.max.z);
    EXPECT_GT(want, 0) << shape;
    EXPECT_NEAR(d.volume, want, 1e-3 * want) << shape;
}

} // namespace

TEST(BcovRoof, OutlinesThatMeetThemselvesRiseInLayers) {
    // Squares and diamonds on a grid: outlines touching at corners, holes
    // touching the rim, and many edges running out at the same moment.
    for (const char* shape : {
             "translate([0,2]) square(2); translate([2,0]) square(2); translate([2,4]) square(2);"
             "translate([4,0]) square(2); translate([4,2]) square(2); translate([4,4]) square(2);",
             "for (p=[[0,0],[0,4],[2,0],[2,8],[4,4],[4,6],[6,0],[6,6],[8,0],[8,2]]) translate(p) square(2);",
             "for (p=[[0,6],[2,0],[2,4],[2,8],[4,0],[4,2],[4,6],[4,8],[6,0],[6,4],[6,8],[8,4],[8,6],[8,8]])"
             " translate(p) square(2);",
             "difference() { square(6); translate([0,1]) circle(2,$fn=4); translate([2,5]) circle(3,$fn=4);"
             " translate([4,2]) circle(2,$fn=4); translate([1,0]) circle(1,$fn=4); }",
             "difference() { square(6); translate([1,6]) circle(3,$fn=4); translate([6,4]) circle(1,$fn=4);"
             " translate([5,1]) circle(1,$fn=4); translate([3,1]) circle(1,$fn=4); }",
             "polygon([[3,4],[8,3],[5,5]]); polygon([[0,3],[2,6],[2,4]]); polygon([[5,6],[2,4],[1,8]]);"
             "polygon([[0,5],[7,8],[8,1]]);",
         }) {
        const Drawn d = draw(std::string("roof(method=\"straight\") {") + shape + "}");
        ASSERT_GT(d.box.max.z, 0.0) << shape;
        const double want = straightRoofVolume(shape, d.box.max.z);
        EXPECT_NEAR(d.volume, want, 1e-3 * want) << shape;
        EXPECT_NEAR(outlineOf(shape).Offset(-d.box.max.z - 1e-3, manifold::CrossSection::JoinType::Miter, 1000).Area(), 0,
                    1e-3) << shape;
    }
}

TEST(BcovRoof, HairlinesInAnOutlineLeaveTheVoronoiRoofAsItWas) {
    for (const char* shape : {
             "difference(){ polygon([[800,-1050*e],[0,0],[400,800]]); polygon([[400,1050*e],[800,0],[400,0]]); }",
             "union(){ polygon([[0,0],[500,250],[250,0],[500,1200*e],[500+600*e,1200*e]]); }",
             "union(){ polygon([[750,750],[-1200*e,1200*e],[250,750],[500,750],[0,600*e]]); }",
             "union(){ polygon([[400-2631*e,0],[-2493*e,800],[400,0],[0,800],[0,400]]); }",
             "union(){ polygon([[600*e,0],[0,750],[250,0],[-1200*e,500],[0,250],[-600*e,500]]); }",
             "union(){ polygon([[0,750+1200*e],[500+600*e,250+600*e],[500,250+600*e]]); "
             "polygon([[250+600*e,250],[250,250],[250,750],[250+600*e,750]]); "
             "polygon([[250,500+600*e],[0,750],[0,500+1200*e],[750,500],[500,750]]); }",
             "union(){ polygon([[0,800-762*e],[-1950*e,800-1161*e],[0,0],[400,0]]); }",
             "union(){ polygon([[400-700*e,1050*e],[0,0],[400,800],[400,0]]); }",
             "polygon([[250-600*e,500],[250,500],[0-1200*e,0+600*e],[500-1200*e,0]]);",
             "polygon([[500+700*e,500+1400*e],[500-2100*e,0],[500+2800*e,500-700*e],[500+2800*e,0],[400,400]]);",
             "polygon([[0,0],[0-600*e,750],[0+600*e,0],[500,750+600*e],[750,500]]);",
             "polygon([[750,0],[250,750-1200*e],[750,0-1200*e],[0,750+600*e],[500+600*e,0-600*e],"
             "[250,250+1200*e],[0,250]]);",
             "polygon([[500+700*e,400],[500-2100*e,800],[500-2800*e,500+2800*e],[500,800],[0,500+1400*e]]);",
         })
        expectRoofIgnoresHairlines("voronoi", shape);
}

TEST(BcovRoof, HairlinesInAnOutlineLeaveTheStraightRoofAsItWas) {
    for (const char* shape : {
             "union(){ polygon([[0,800-1050*e],[800,800-1050*e],[0,800]]); polygon([[800,800],[400,400],[0,400]]); }",
             "union(){ polygon([[450+310*e,0],[450,450],[0,600],[900,0],[300,0],[0,750]]); "
             "polygon([[150,300],[150-513*e,300],[150-208*e,900]]); }",
             "union(){ polygon([[0,750],[750,250-1200*e],[500,750]]); polygon([[250,500],[750+1200*e,250+600*e],[500,250]]); }",
             "union(){ polygon([[500,500],[500-700*e,500-2800*e],[500-1400*e,0],[400,500+2800*e]]); "
             "polygon([[500-1400*e,500-700*e],[500+2800*e,500+2800*e],[0,500+700*e],[500-1400*e,500+1400*e], "
             "[500+2800*e,500+2100*e],[500,500+2100*e],[500+2100*e,500]]); }",
             "union(){ polygon([[0+366*e,750],[750,0],[150+422*e,150],[150-204*e,450],[750,900],[450+459*e,300],[0-214*e,0]]); "
             "polygon([[300-284*e,750],[450,150],[600,900],[450-387*e,300],[600,300]]); }",
             "union(){polygon([[800,800],[800,500-1400*e],[500-700*e,800],[500+2100*e,500+2100*e],[500+700*e,0],"
             "[500-1400*e,500+700*e]]); polygon([[800,400],[500-2800*e,500-700*e],[500-1400*e,500+2800*e],"
             "[500-700*e,500+2800*e],[500-1400*e,500+700*e],[500-2800*e,500+1400*e],[500+2800*e,500]]);}",
         })
        expectRoofIgnoresHairlines("straight", shape);
}

TEST(BcovRoof, ASliverTooThinForTheGridHasNoRoofToSpeakOf) {
    // 800 long and under 0.002 wide.
    const Drawn d = draw("e=pow(2,-20); roof() polygon([[-1050*e,0],[350*e,400+1050*e],[700*e,0],[400-700*e,800]]);");
    EXPECT_LT(d.volume, 1e-3);
    EXPECT_TRUE(d.log.empty());
}

TEST(BcovRoof, AnOutlineTooLargeForANumberHasNoRoof) {
    for (const char* method : {"voronoi", "straight"})
        for (const char* shape : {
                 "scale([1e200,1]) scale([1e200,1]) square(1);",   // an infinite corner
                 // Every coordinate inf - inf.
                 "multmatrix([[1e200,-2e200,0,0],[-2e200,1e200,0,0]]) scale([1e200,1e200]) translate([1,1]) square(1);",
             }) {
            const Drawn d = draw(std::string("roof(method=\"") + method + "\") " + shape);
            EXPECT_EQ(d.solids, 0u) << method << ' ' << shape;
        }
}

TEST(BcovRoof, SquaresTouchingAtACornerEachGetAPyramid) {
    for (const char* method : {"voronoi", "straight"}) {
        const Drawn d = draw(std::string("roof(method=\"") + method + "\") { square(4); translate([4,4]) square(4); }");
        EXPECT_NEAR(d.volume, 2 * 32.0 / 3, 1e-4) << method;
        EXPECT_NEAR(d.box.max.z, 2, 1e-6) << method;
    }
}

TEST(BcovRoof, ANarrowNeckLeavesThePiecesEitherSideAlone) {
    // Two triangles joined by a neck about a millionth as wide as the outline.
    // A triangle's roof is a pyramid as high as its inscribed circle's radius.
    const double area = 500.0 * 800 / 2, r = 2 * area / (800 + 2 * std::hypot(500, 400));
    for (const char* method : {"voronoi", "straight"})
        for (const char* top : {"400.0005", "400.0012"}) {
            const Drawn d = draw(std::string("roof(method=\"") + method + "\") polygon([[0,0],[500,400],[1000,0],[1000,800],[500," +
                                 top + "],[0,800]]);");
            EXPECT_NEAR(d.volume, 2 * area * r / 3, 1e-4 * area * r) << method << ' ' << top;
            EXPECT_NEAR(d.box.max.z, r, 0.01) << method << ' ' << top;
        }
}

TEST(BcovRoof, AStripIsAsHighAsHalfItsWidth) {
    const auto strip = [](const char* method, const std::string& w) {
        return draw(std::string("roof(method=\"") + method + "\") square([1000," + w + "]);");
    };
    const auto want = [](double w) { return w * w * 1000 / 4 - w * w * w / 12; };
    EXPECT_NEAR(strip("straight", "0.0011").volume, want(0.0011), 0.01 * want(0.0011));
    EXPECT_NEAR(strip("voronoi", "0.0015").volume, want(0.0015), 0.01 * want(0.0015));
    // Under a millionth of its length wide, it is closed up as rounding is.
    for (const char* method : {"voronoi", "straight"}) EXPECT_EQ(strip(method, "0.0002").solids, 0u) << method;
}

TEST(BcovRoof, ASpeckBesideAHugeOutlineChangesNothing) {
    for (const char* method : {"voronoi", "straight"}) {
        const Drawn d = draw(std::string("roof(method=\"") + method + "\") { square(1e5); translate([2e5,0]) square(1e-5); }");
        EXPECT_NEAR(d.volume, 1e15 / 6, 1e9) << method;
        EXPECT_NEAR(d.box.max.z, 5e4, 1e-3) << method;
    }
}

TEST(BcovRoof, AnOutlineWithNoAreaHasNoRoof) {
    for (const char* shape : {"intersection() { square(1); translate([5,0]) square(1); }",
                              "polygon([[0,0],[1,0],[2,0]]);", "offset(delta=-2) square(1);"}) {
        const Drawn d = draw(std::string("roof() ") + shape);
        EXPECT_EQ(d.solids, 0u) << shape;
        EXPECT_FALSE(d.said("roof")) << shape;   // and nothing went wrong
    }
}

// ---- offset() of a solid -------------------------------------------------------

namespace {

manifold::Manifold solidOf(const std::string& src) {
    manifold::Manifold m;
    for (const ColoredBody& b : evalSrc(src).bodies)
        if (b.body) m += *b.body;
    return m;
}

// The mitered offset of a convex solid: the space behind all its faces' planes
// moved out by d.
double convexOffsetVolume(const manifold::Manifold& m, double d) {
    const manifold::MeshGL64 g = m.GetMeshGL64();
    manifold::Manifold out = manifold::Manifold::Cube(manifold::vec3(1000), true);
    const auto at = [&](size_t i) {
        const size_t v = g.triVerts[i] * g.numProp;
        return manifold::vec3(g.vertProperties[v], g.vertProperties[v + 1], g.vertProperties[v + 2]);
    };
    for (size_t t = 0; t < g.NumTri(); ++t) {
        const manifold::vec3 n = manifold::la::normalize(
            manifold::la::cross(at(3 * t + 1) - at(3 * t), at(3 * t + 2) - at(3 * t)));
        out = out.TrimByPlane(-n, -(manifold::la::dot(n, at(3 * t)) + d));
    }
    return out.Volume();
}

} // namespace

TEST(BcovOffset3D, ACornerOfUnevenFacesKeepsOnlyItsOutermostPoints) {
    // Where more than three faces meet, some of the points three moved planes
    // share lie outside a fourth plane, and are no corner of the offset.
    for (const char* shape : {
             "scale([1,2,1]) cylinder(r1=3, r2=0, h=4, $fn=5);",
             "hull() { translate([2,5,0]) cube(1); translate([2,5,3]) cube(1); translate([4,4,3]) cube(0.01);"
             " translate([4,3,0]) cube(1); }",
         }) {
        const double want = convexOffsetVolume(solidOf(shape), 1);
        EXPECT_NEAR(draw(std::string("offset(delta=1) ") + shape).volume, want, 1e-5 * want) << shape;
    }
}

TEST(BcovOffset3D, ANeedleThinBladeKeepsItsLongMiter) {
    // A pyramid has an inscribed sphere, of radius 5e-5 here, and moving every
    // face out by 1 scales it by (r + 1) / r: the miter runs out 400,000 units.
    const double V = 50 * 1e-5 * 20 / 3, slant = std::hypot(20 * std::hypot(5, 5e-5), 5 * 5e-5);
    const double S = 50 * 1e-5 + 4 * slant / 2, r = 3 * V / S;
    const double want = V * std::pow((r + 1) / r, 3);
    EXPECT_NEAR(draw("offset(delta=1) scale([1,1e-5,1]) cylinder(r1=5, r2=0, h=20, $fn=4);").volume, want, 1e-3 * want);
}

TEST(BcovOffset3D, EveryCavityIsOffsetByItself) {
    const char* two = "difference() { cube([30,20,20], center=true); translate([-6,0,0]) cube(3, center=true);"
                      " translate([6,0,0]) cube(8, center=true); }";
    EXPECT_NEAR(draw(std::string("offset(delta=1) ") + two).volume, 32 * 22 * 22 - 1 - 216, 1e-3);
    EXPECT_NEAR(draw(std::string("offset(delta=2) ") + two).volume, 34 * 24 * 24 - 64, 1e-3);   // one is filled
    EXPECT_NEAR(draw(std::string("offset(delta=-1) ") + two).volume, 28 * 18 * 18 - 125 - 1000, 1e-3);
    // By less than a thousandth of the cavity.
    EXPECT_NEAR(draw("offset(delta=-0.001) difference() { cube(20, center=true); cube(4, center=true); }").volume,
                std::pow(19.998, 3) - std::pow(4.002, 3), 1e-4);
}

TEST(BcovOffset3D, ARoundedCavityGrowsByTheFacetedBall) {
    // The cavity is the cube swept by the ball of $fn=8: an octagon of radius
    // 1 whichever way it is seen, two cones and two frusta of octagons.
    const double oct = 2 * std::sqrt(2.0), h = std::sqrt(0.5);
    const double ball = 2 * ((1 - h) * oct / 2 + h * oct * (1 + h + 0.5)) / 3;
    const double cavity = 64 + 16 * 3 * 2 + 4 * 3 * oct + ball;
    EXPECT_NEAR(draw("offset(r=-1, $fn=8) difference() { cube(20, center=true); cube(4, center=true); }").volume,
                18 * 18 * 18 - cavity, 1e-3);
}

namespace {

using manifold::Manifold;
using manifold::vec3;

Manifold slab(vec3 lo, vec3 hi) { return Manifold::Cube(hi - lo).Translate(lo); }

Manifold tetra(vec3 a, vec3 b, vec3 c, vec3 d) {
    manifold::MeshGL64 g;
    g.numProp = 3;
    for (const vec3& p : {a, b, c, d}) g.vertProperties.insert(g.vertProperties.end(), {p.x, p.y, p.z});
    g.triVerts = {0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3};
    return Manifold(g);
}

// Each vertex moved by up to 2e along each axis, no two neighbours alike.
Manifold shaken(const Manifold& m, double e, int step) {
    return m.Warp([=](vec3& v) {
        const long q = std::lround(12 * v.x) * step + std::lround(12 * v.y) * (step + 7) +
                       std::lround(12 * v.z) * (step + 31) + 1000003;
        v += vec3(double(q % 5 - 2), double(q / 5 % 5 - 2), double(q / 25 % 5 - 2)) * e;
    });
}

} // namespace

TEST(BcovOffset3D, ASliverBesideACubeIsGoneWhenBothShrink) {
    // A tetrahedron from a hair to 0.002 thick beside a cube of side 2, which
    // is all that can be left.
    const Manifold cube = slab({3, 0, -1}, {5, 2, 1});
    for (const auto& [mode, d] : {std::pair{Offset3DMode::Delta, 0.5}, {Offset3DMode::Delta, 1.0},
                                  {Offset3DMode::Delta, 1.5}, {Offset3DMode::Chamfer, 1.0}})
        for (const double g : {-4e-9, -5e-4, -4e-5, -4e-11, -2e-3, -1e-8, 3e-7}) {
            const Manifold both = cube + tetra({0, 0, 0}, {4, 0, 0}, {2, g, 0}, {1, 1, 3});
            EXPECT_NEAR(offset3d(both, -d, mode, 6).Volume(), std::pow(std::max(0.0, 2 - 2 * d), 3), 1e-3)
                << g << " by " << d;
        }
    // And one lying flat, whose corner is 1e-11 over the opposite face.
    const Manifold flat = cube + tetra({0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {1, 1, 1e-11});
    EXPECT_NEAR(offset3d(flat, -0.1, Offset3DMode::Delta, 5).Volume(), 1.8 * 1.8 * 1.8, 1e-3);
}

TEST(BcovOffset3D, ASheetGrowsToASlabCutOffAtItsEdges) {
    // A triangle of area 8 and next to no thickness, its rim cut flat.
    for (const double g : {1e-7, 1e-8, 1e-9}) {
        const Manifold sheet = tetra({0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {1, 1, g});
        EXPECT_NEAR(offset3d(sheet, 0.75, Offset3DMode::Chamfer, 3).Volume(), 8 * 1.5, 1e-4) << g;
    }
}

TEST(BcovOffset3D, FacesShakenByAHairOffsetAsFlatOnes) {
    // A regular tetrahedron, of inradius 1/sqrt(3): its miter is itself scaled.
    const double r = 1 / std::sqrt(3.0);
    EXPECT_NEAR(offset3d(shaken(Manifold::Tetrahedron().Refine(3), 1e-7, 7), 0.75, Offset3DMode::Delta, 4).Volume(),
                8.0 / 3 * std::pow((r + 0.75) / r, 3), 1e-3);
    // Walls 1 thick, with a window through them, are gone at 1.5.
    const Manifold window = slab({0, 0, 0}, {4, 4, 4}) - slab({1, -1, 1}, {3, 5, 3});
    EXPECT_TRUE(offset3d(shaken(window.Refine(3), 1e-7, 6), -1.5, Offset3DMode::Delta, 6).IsEmpty());
}

TEST(BcovOffset3D, OnlyThePillarsRootIsLeftOfAPlateAsThickAsTheBall) {
    // $fn=4 makes the ball an octahedron of radius 0.5. Its middle fits a plate
    // 1 thick in one plane only, and a 1 by 1 pillar on one line; where they
    // join it has a pyramid of base 1 by 1 and height 0.5 to move in.
    const Manifold m = slab({0, 0, 0}, {4, 4, 1}) + slab({1, 1, 0}, {2, 2, 3});
    for (const Manifold& s : {m, shaken(m.Refine(2), 1e-8, 8), shaken(m.Refine(4), 1e-8, 4)})
        EXPECT_NEAR(offset3d(s, -0.5, Offset3DMode::Round, 4).Volume(), 1.0 / 6, 1e-5);
}

TEST(BcovOffset3D, AConeCutAHairOffItsAxisIsGoneWhenItShrinksPastItsMiddle) {
    // A six-sided cone, with two pieces cut out along planes 3e-11 off its middle.
    const Manifold cut = slab({-5, -5, 0}, {5, 0, 6}).Rotate(0, 0, -45);
    const double w = 3e-11 / std::sqrt(2.0);
    const Manifold cone = Manifold::Cylinder(3, 2, 0, 6) - cut.Translate({w, 0, 2}) -
                          cut.Translate({w, 0, 0}).Rotate(0, 270, 0);
    EXPECT_TRUE(offset3d(cone, -2, Offset3DMode::Delta, 5).IsEmpty());
}

TEST(BcovOffset3D, BoxesThatNearlyMeetLeaveNothingThinnerThanTheOffset) {
    // No part of it is 2 thick; its boxes miss each other's faces by 1e-10 to 1e-6.
    const Manifold m = slab({3, 1, 3}, {6, 3, 7}) + slab({3, 3, 0}, {4, 6, 4 - 1e-10}) -
                       slab({3 + 2e-9, 3, 3}, {6 + 2e-9, 6, 6 + 2e-8}) - slab({4, 1, 4}, {7, 5 + 1e-6, 8});
    EXPECT_NEAR(offset3d(m, -1 + 2e-9, Offset3DMode::Chamfer, 8).Volume(), 0, 1e-6);
}

TEST(BcovOffset3D, ACavityInTheNotchOfAnotherIsNotInsideIt) {
    // An L-shaped cavity, a second one in the L's notch and a loose block in the L.
    const Manifold m = slab({0, 0, 0}, {12, 12, 8}) - slab({1.5, 1.5, 1.5}, {10.5, 4, 6.5}) -
                       slab({1.5, 1.5, 1.5}, {4, 10.5, 6.5}) - slab({7.5, 7.5, 2.5}, {9.5, 9.5, 5.5});
    EXPECT_NEAR(offset3d(m, 0.5, Offset3DMode::Delta, 8).Volume(), 13 * 13 * 9 - 21.75 * 4 - 2, 1e-4);
    const Manifold loose = m + slab({2.2, 2.2, 2.2}, {3.2, 3.2, 5});
    EXPECT_NEAR(offset3d(loose, -0.25, Offset3DMode::Delta, 8).Volume(),
                11.5 * 11.5 * 7.5 - 48 * 5.5 - 2.5 * 2.5 * 3.5 + 0.5 * 0.5 * 2.3, 1e-4);
}

TEST(BcovOffset3D, ASolidOfNoVolumeHasNoOffset) {
    const Manifold flat = Manifold::Hull({{2, 6, 0}, {2, 0, 0}, {4, 6, 4}, {2, 2, 0}});
    const Manifold thin = Manifold::Hull({{6, 0, 4}, {4e-15, 0, 0}, {0, 0, 0}, {2, 6, -4e-15}});
    for (const Offset3DMode mode : {Offset3DMode::Round, Offset3DMode::Delta, Offset3DMode::Chamfer}) {
        EXPECT_TRUE(offset3d(flat, -3, mode, 3).IsEmpty());
        EXPECT_TRUE(offset3d(thin, -1, mode, 8).IsEmpty());
        if (mode != Offset3DMode::Round) EXPECT_TRUE(offset3d(thin, 1, mode, 8).IsEmpty());
        EXPECT_TRUE(offset3d(Manifold(), 1, mode, 8).IsEmpty());
    }
}

TEST(BcovOffset3D, ASpeckHasNothingLeftWhenItShrinks) {
    // The squares of its edges' lengths are below the smallest number.
    for (const double a : {1e-12, 1e-150}) {
        const Manifold cube = Manifold::Cube(vec3(a));
        const Manifold notched = cube - Manifold::Cube(vec3(a / 2));
        for (const Offset3DMode mode : {Offset3DMode::Round, Offset3DMode::Delta, Offset3DMode::Chamfer}) {
            EXPECT_TRUE(offset3d(cube, -1, mode, 6).IsEmpty()) << a;
            EXPECT_TRUE(offset3d(notched, -1, mode, 6).IsEmpty()) << a;
        }
    }
}

TEST(BcovOffset3D, ASliversLongMiterLeavesTheCubeBesideItWhole) {
    // The sliver's edges are 1e-8 sharp and run out hundreds of thousands of
    // units; the cube's own offset must still be in the result.
    const Manifold cube = slab({3, 0, -1}, {5, 2, 1});
    const Manifold got = offset3d(cube + tetra({0, 0, 0}, {2e-8, 0, 0}, {0, 4, 0}, {1, 1, 3}), 1.5, Offset3DMode::Delta, 3);
    EXPECT_EQ(got.Status(), Manifold::Error::NoError);
    EXPECT_LT((slab({1.5, -1.5, -2.5}, {6.5, 3.5, 2.5}) - got).Volume(), 0.01);
}

TEST(BcovOffset3D, ASolidThinnerThanTheOffsetIsGone) {
    // The second cube is 0.1 too thin to survive, the third survives by 1e-4.
    const Drawn d = draw("offset(delta=-1) { cube(10); translate([20,0,0]) cube(1.9); translate([30,0,0]) cube(2.0001); }");
    EXPECT_NEAR(d.volume, 512, 1e-4);
    EXPECT_LT(d.box.max.x, 9.001);
}

TEST(BcovOffset3D, NothingIsMissingWhereSolidsCrossAtOddAngles) {
    // Hundreds of near-coplanar pieces, whose union can drop one: every face
    // moved out by d must still be in the offset, with all it swept, and the
    // offset can reach no further than d past the solid.
    const std::string body = "union() { cylinder(r1=3, r2=0, h=2, $fn=8, center=true);"
                             "translate([3,-2,-2]) rotate([53,82,0]) cube([7,3,4], center=true);"
                             "translate([-1,-1,1]) rotate([46,60,0]) sphere(2, $fn=5);"
                             "translate([-4,-1,-2]) rotate([32,90,0]) cylinder(r1=2, r2=0, h=7, $fn=5, center=true); }";
    const double d = 0.3;
    const manifold::Manifold solid = solidOf(body), got = solidOf("offset(delta=0.3, chamfer=true) " + body);
    const manifold::MeshGL64 g = solid.GetMeshGL64();
    std::vector<manifold::Manifold> swept;
    for (size_t t = 0; t < g.NumTri(); ++t) {
        manifold::vec3 p[3];
        for (int k = 0; k < 3; ++k) {
            const size_t v = g.triVerts[3 * t + k] * g.numProp;
            p[k] = {g.vertProperties[v], g.vertProperties[v + 1], g.vertProperties[v + 2]};
        }
        const manifold::vec3 n = manifold::la::cross(p[1] - p[0], p[2] - p[0]);
        if (manifold::la::length(n) < 1) continue;   // enough without the smallest
        const manifold::vec3 out = n * (d / manifold::la::length(n));
        swept.push_back(manifold::Manifold::Hull({p[0], p[1], p[2], p[0] + out, p[1] + out, p[2] + out}));
    }
    ASSERT_GT(swept.size(), 20u);
    EXPECT_NEAR((manifold::Manifold::BatchBoolean(swept, manifold::OpType::Add) - got).Volume(), 0, 1e-4);
    const manifold::Box a = solid.BoundingBox(), b = got.BoundingBox();
    for (int k = 0; k < 3; ++k) {
        EXPECT_GE(b.min[k], a.min[k] - d - 1e-6);
        EXPECT_LE(b.max[k], a.max[k] + d + 1e-6);
    }
}

TEST(BcovOffset3D, TimingIsPrintedOnRequest) {
    const auto env = [](const char* v) {
#ifdef _WIN32
        _putenv_s("OFFSET3D_TIMING", v);
#else
        if (*v) setenv("OFFSET3D_TIMING", v, 1);
        else unsetenv("OFFSET3D_TIMING");
#endif
    };
    env("1");
    testing::internal::CaptureStderr();
    const double volume = draw("offset(delta=1) cube(10);").volume;
    const std::string err = testing::internal::GetCapturedStderr();
    env("");
    EXPECT_NEAR(volume, 1728, 1e-3);
    for (const char* phase : {"offset3d pieces", "offset3d union", "offset3d simplify", "offset3d clean"})
        EXPECT_NE(err.find(phase), std::string::npos) << phase;
}

// ---- alpha_wrap() ------------------------------------------------------------

TEST(BcovAlphaWrap, AnObtuseTriangleIsWrappedWhicheverCornerComesFirst) {
    // The points within 0.2 of a flat triangle: a slab over each side, half a
    // cylinder along each edge and a ball shared between the corners.
    const double perimeter = 4 + std::hypot(10, 1) + std::hypot(6, 1), o = 0.2, pi = std::numbers::pi;
    const double want = 2 * o * 2 + pi * o * o / 2 * perimeter + 4 * pi / 3 * o * o * o;
    for (const char* face : {"[0,1,2]", "[1,2,0]", "[2,0,1]", "[2,1,0]"}) {
        const Drawn d = draw(std::string("alpha_wrap(0.1, 0.2) polyhedron([[0,0,0],[4,0,0],[-6,1,0]], [") + face + "]);");
        EXPECT_LT(d.volume, want) << face;   // its corners all lie on that surface
        EXPECT_GT(d.volume, 0.93 * want) << face;
        EXPECT_NEAR(d.box.max.x - d.box.min.x, 10.4, 0.05) << face;
        EXPECT_NEAR(d.box.max.z - d.box.min.z, 0.4, 0.01) << face;
    }
}

TEST(BcovAlphaWrap, APointHasNoSizeToScaleTheDefaultsBy) {
    EXPECT_EQ(draw("alpha_wrap(points=[[1,2,3]]);").solids, 0u);
    const Drawn d = draw("alpha_wrap(0.1, 0.5, points=[[1,2,3]]);");
    EXPECT_NEAR(d.volume, std::numbers::pi / 6, 0.05);
    EXPECT_NEAR(d.box.Center().x, 1, 0.02);
}

// ---- Shapes that round to nothing -----------------------------------------

TEST(BcovExtrude, ATurnTooSmallToMoveAVertexDrawsNothing) {
    const Drawn d = draw("rotate_extrude(angle=1e-20) translate([5,0]) square(10);");
    EXPECT_EQ(d.solids, 0u);
    EXPECT_TRUE(d.log.empty());
}

TEST(BcovExtrude, ProjectionLeavesOutBackgroundAndFlatChildren) {
    // The % square is scenery and has no solid to project.
    const Drawn d = draw("projection() { %square(5); cube(1); }");
    EXPECT_NEAR(d.area2d, 1.0, 1e-9);
}

TEST(BcovLevelset, ASpeckTooSmallForTheBoxIsNothing) {
    // Inside by 1e-14 of a cell at one corner sample only.
    const Drawn d = draw("levelset([for(i=[0:2]) [for(j=[0:2]) [for(k=[0:2]) i+j+k==0 ? -1e-14 : 1]]],"
                         " bounds=[[0,0,0],[1,1,1]]);");
    EXPECT_EQ(d.solids, 0u);
    EXPECT_TRUE(d.log.empty());
}

// ---- polyhedron() faces ---------------------------------------------------

TEST(BcovPolyhedron, AFaceWithNoEarStillClosesTheSolid) {
    // A tetrahedron whose faces reach the edge x = 0..10 through two middle
    // points 2^-43 apart, one point once rounded to float. The face between
    // them is so thin that no corner of it counts as an ear.
    const Drawn d = draw("w = pow(2,-44);"
                         "polyhedron([[0,1,0], [5,1-w,0], [10,1,0], [5,1+w,0], [5,-9,0], [5,1,10]],"
                         " [[4,2,3,0], [5,0,1,2], [3,2,1,0], [5,4,0], [4,5,2]]);");
    EXPECT_TRUE(d.log.empty());
    EXPECT_EQ(d.solids, 1u);
    EXPECT_NEAR(d.volume, 1000.0 / 6, 1e-6);
}

TEST(BcovPolyhedron, AFaceThatRunsAlongAnEdgeTwiceKeepsBothSidesOfIt) {
    // Two tetrahedra touching along the edge 0-1, their faces in the plane
    // z = 0 given as one face: 3 1 0, then 2 1 0.
    const Drawn d = draw("polyhedron([[0,0,0], [10,0,0], [0,10,0], [0,-10,0], [1,1,-10], [1,-1,10]],"
                         " [[3,1,0,2,1,0], [4,0,1], [4,1,2], [4,2,0], [5,0,1], [5,1,3], [5,3,0]]);");
    EXPECT_TRUE(d.log.empty());
    EXPECT_NEAR(d.volume, 2 * 1000.0 / 6, 1e-6);
}

TEST(BcovPolyhedron, ATriangleWithTwoSidesIsNotAnOpenSurface) {
    // Closed and consistently wound, but no solid: neither complaint fits.
    const Drawn d = draw("polyhedron([[0,0,0], [1,0,0], [0,1,0]], [[0,1,2], [0,2,1]]);");
    EXPECT_TRUE(d.said("mesh is not a valid solid (1 duplicate face); drawing the object as a surface"));
    EXPECT_FALSE(d.said("not closed"));
    EXPECT_FALSE(d.said("not consistently wound"));
}

// ---- render_module() from C++ ---------------------------------------------

TEST(BcovRenderModule, WithNoLookupScopeItSearchesTheContexts) {
    const auto ast = parseSrc("module m(s) cube(s); echo(\"now\");");
    const auto scope = oscad::buildScopes(ast);
    std::vector<std::string> log;
    Evaluator* self = nullptr;
    Value found, lost;
    // Geometry can only be measured while a script runs: ask from its echo().
    Evaluator ev([&](const std::string& m) {
        log.push_back(m);
        if (m != "ECHO: \"now\"") return;
        const auto call = [&](const oscad::Scope* in) {
            EvalContext ctx = EvalContext::makeRoot(in);
            return self->evalRenderModule({{std::nullopt, Value{SharedString("m")}}, {std::nullopt, Value{2.0}}}, ctx,
                                          *ast.back());
        };
        found = call(scope.get());
        lost = call(nullptr);
    });
    self = &ev;
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    ASSERT_TRUE(isObject(found));
    EXPECT_NEAR(std::get<double>(*objectFieldOrNull(found, "volume")), 8.0, 1e-9);
    EXPECT_TRUE(std::holds_alternative<std::monostate>(lost));
    EXPECT_TRUE(anyContains(log, "no user-defined module named 'm'"));
}

// ---- alpha_wrap(): input that lies exactly on the edge of a rule ----------

TEST(BcovAlphaWrap, TrianglesWithAllThreeCornersInLineAddNothingToThePlateTheyLieIn) {
    // Forty of them, their corners in every order, exactly in the plane.
    const std::string slivers =
        "[for(i=[0:39]) let(a=i%3, b=(i*5)%4, c=1+i%2, d=(i*3)%2+(i%5==0?1:0))"
        " for(j=[[0,2,1],[1,0,2],[0,1,2]][i%3]) (U*(a+c*j)+V*(b+d*j))/8]";
    for (const char* plate : {"U=[0.25,-0.375,1]; V=[0.875,-0.875,0.125];", "U=[0.5,-0.75,1]; V=[-1,0.25,0.625];",
                              "U=[-0.5,0.875,0.25]; V=[0.75,1,-0.375];", "U=[1,0.125,-0.25]; V=[0.375,0.5,0.875];"}) {
        const auto wrap = [&](const std::string& points, const std::string& faces) {
            return draw(plate + std::string("alpha_wrap(0.3, 0.05) polyhedron(concat([[0,0,0], U, U+V, V], ") + points +
                        "), concat([[0,1,2], [0,2,3]], " + faces + "));");
        };
        const Drawn bare = wrap("[]", "[]"), with = wrap(slivers, "[for(i=[0:39]) [4+3*i, 5+3*i, 6+3*i]]");
        EXPECT_EQ(with.solids, 1u) << plate;
        EXPECT_NEAR(with.volume, bare.volume, 1e-9) << plate;
        EXPECT_GT(bare.volume, 0.04) << plate;
    }
}

TEST(BcovAlphaWrap, ABallWhoseCentreIsJustAtTheOffsetStillGetsIn) {
    // Two points 2*offset apart, give or take 1e-5: the balls that come up to
    // the middle have centres within rounding of the offset distance.
    for (const char* cloud :
         {"H=10*(1+1e-6)/0.9996649438686944; D=[0.115,-0.652,0.749]; alpha_wrap(20, 10, points=[H*D,-H*D]);",
          "H=10*(1+1e-6)/1.0000844964301765; D=[-0.877,0.456,0.152]; alpha_wrap(10, 10, points=[H*D,-H*D]);",
          "H=10*(1+9e-6)/1.0006203076092348; D=[0.724,-0.364,-0.587]; alpha_wrap(20, 10, points=[H*D,-H*D]);",
          "H=10*(1+6e-6)/1.0003169497714213; D=[-0.208,0.911,-0.357]; alpha_wrap(10, 10, points=[H*D,-H*D]);"}) {
        const std::string src = cloud;
        const Evaluated e = evalSrc(src);
        ASSERT_EQ(e.bodies.size(), 1u) << src;
        const manifold::Manifold& skin = *e.bodies[0].body;
        ASSERT_EQ(skin.Status(), manifold::Manifold::Error::NoError) << src;
        EXPECT_GT(skin.Volume(), 800) << src;
        // Every corner of the skin is the offset away from the nearer point.
        const Evaluated points = evalSrc(src.substr(0, src.find("alpha_wrap")) +
                                         "for(s=[1,-1]) translate(s*H*D) cube(1e-3, center=true);");
        manifold::vec3 at[2];
        for (int i = 0; i < 2; ++i) {
            const manifold::Box b = points.bodies[points.bodies.size() - 2 + i].body->BoundingBox();
            at[i] = b.Center();
        }
        const manifold::MeshGL64 mesh = skin.GetMeshGL64();
        for (size_t v = 0; v < mesh.vertProperties.size(); v += mesh.numProp) {
            const manifold::vec3 p(mesh.vertProperties[v], mesh.vertProperties[v + 1], mesh.vertProperties[v + 2]);
            EXPECT_NEAR(std::min(manifold::la::length(p - at[0]), manifold::la::length(p - at[1])), 10, 1e-3) << src;
        }
    }
}

TEST(BcovAlphaWrap, TwoPointsTheOffsetApartFromTheMiddleMakeOneSolid) {
    for (const char* h : {"10*(1-56e-6)", "10", "10*(1+49e-6)"}) {
        const Drawn d = draw(std::string("H=") + h + "; alpha_wrap(3, 10, points=[[-H,0,0],[H,0,0]]);");
        EXPECT_EQ(d.solids, 1u) << h;
        EXPECT_TRUE(d.log.empty()) << h;
        // Under two balls of radius 10, and most of them.
        EXPECT_GT(d.volume, 7600) << h;
        EXPECT_LT(d.volume, 8378) << h;
        EXPECT_NEAR(d.box.max.x, 20, 0.5) << h;
        EXPECT_NEAR(d.box.min.x, -20, 0.5) << h;
    }
}

TEST(BcovAlphaWrap, AnOffsetLostInTheCoordinatesRoundingNeverDrawsABrokenSkin) {
    // 1e-10 and less, next to coordinates of 100 and 1000.
    for (const char* src :
         {"alpha_wrap(30, 1e-10, points=[[150,100,150],[100,103,105],[150,103,100],[105,150,103]]);",
          "alpha_wrap(10, 1e-10, points=[[1050,1000,1003],[1005,1000,1005]]);",
          "alpha_wrap(10, 1e-12, points=[[105,100,103],[150,100,105]]);",
          "alpha_wrap(1, 1e-13, points=[[1000,1000,1000],[1050,1000,1000],[1000,1050,1000],[1000,1000,1050]]);"}) {
        const Drawn d = draw(src);
        EXPECT_TRUE(d.solids ? d.volume < 1e-6 : d.said("alpha_wrap: the skin is not manifold")) << src;
    }
}
