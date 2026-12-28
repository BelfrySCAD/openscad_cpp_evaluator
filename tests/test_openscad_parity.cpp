// Behaviour checked case by case against OpenSCAD 2026.02.01 (and upstream
// master's source where newer) in the 2026-10 builtin parity audit. Each
// expectation here is what the reference binary did; the comment names the
// way this evaluator used to differ.

#include "openscad_cpp_evaluator/evaluator.hpp"

#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include <string>
#include <vector>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

struct Outcome {
    std::vector<std::string> log;
    double area = 0;    // total 2D area across sections
    double volume = 0;  // total 3D volume across solids
    size_t bodies = 0;
};

Outcome run(const std::string& src) {
    Outcome r;
    Evaluated e = evaluateSrc(src, [&](const std::string& m) { r.log.push_back(m); });
    for (const ColoredBody& b : e.bodies) {
        // Only what an export would write: not `%` scenery, not `#` ghosts.
        if (b.role == BodyRole::Background || b.role == BodyRole::HighlightGhost) continue;
        if (b.section) r.area += b.section->Area();
        else if (b.body && !b.body->IsEmpty()) r.volume += b.body->Volume();
        if ((b.section && !b.section->IsEmpty()) || (b.body && !b.body->IsEmpty())) ++r.bodies;
    }
    return r;
}

bool logged(const Outcome& r, const std::string& text) {
    for (const std::string& l : r.log)
        if (l.find(text) != std::string::npos) return true;
    return false;
}

}  // namespace

// -- crashes -----------------------------------------------------------------

// An index past the end of `points` read out of bounds: SIGBUS at 1e8, and
// silent undefined behaviour at smaller values.
TEST(Parity, PolygonOutOfRangeIndexIsDroppedWithAWarning) {
    const Outcome r = run("polygon([[0,0],[10,0],[10,10],[0,10]], [[0,1,2,100000000]]);");
    EXPECT_TRUE(logged(r, "Point index 100000000 is out of bounds (from paths[0][3])"));
    EXPECT_NEAR(r.area, 50.0, 1e-9);
}

// rands() with an infinite count saturated to INT_MAX and hung.
TEST(Parity, RandsInfiniteCountResetsToOne) {
    const Outcome r = run("echo(rands(0,1,1/0,1));");
    EXPECT_TRUE(logged(r, "rands() cannot create an infinite number of results"));
    EXPECT_TRUE(logged(r, "resetting number of results to 1"));
    EXPECT_TRUE(logged(r, "ECHO: [0.997185]"));
}

// A point at infinity reached Clipper2 and its range exception aborted the
// whole render; OpenSCAD makes the point [0,0] and carries on.
TEST(Parity, PolygonNonFinitePointBecomesOriginNotAnAbort) {
    const Outcome r = run("polygon([[0,0],[10,0],[10,10],[0,10],[5,1/0]]); translate([20,0]) square(1);");
    EXPECT_TRUE(logged(r, "Unable to convert points[4] = [5, inf] to a vec2 of numbers"));
    EXPECT_NEAR(r.area, 100.0 + 1.0, 1e-9);
}

// Any 2D boolean or offset over coordinates beyond Clipper2's range threw
// out of the whole render. The node is now dropped with a warning.
TEST(Parity, Oversized2DOperationIsSkippedNotFatal) {
    const Outcome r = run("union(){ square(1e20); square(1); } translate([20,0,0]) cube(1);");
    EXPECT_TRUE(logged(r, "coordinates too large for 2D geometry"));
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
}

// -- polygon/square/circle argument handling ----------------------------------

TEST(Parity, PolygonBadInputIsRepairedAsUpstreamDoes) {
    // A malformed point becomes [0,0]: the square loses a corner.
    Outcome r = run("polygon([[0,0],[10,\"a\"],[10,10],[0,10]]);");
    EXPECT_TRUE(logged(r, "Unable to convert points[1] = [10, \"a\"] to a vec2 of numbers"));
    EXPECT_NEAR(r.area, 50.0, 1e-9);
    // paths that is not a list of lists: every entry is reported, and with
    // no path left the points draw as one outline.
    r = run("polygon([[0,0],[10,0],[10,10],[0,10]], [0,1,2]);");
    EXPECT_TRUE(logged(r, "Unable to convert paths[0] = 0 to a vector of numbers"));
    EXPECT_NEAR(r.area, 100.0, 1e-9);
    r = run("polygon([[0,0],[10,0],[10,10],[0,10]], \"abc\");");
    EXPECT_TRUE(logged(r, "Unable to convert paths = \"abc\""));
    EXPECT_NEAR(r.area, 100.0, 1e-9);
    // A string index is skipped; a negative one is point 0, as built.
    r = run("polygon([[0,0],[10,0],[10,10],[0,10]], [[0,1,\"a\",3]]);");
    EXPECT_TRUE(logged(r, "Unable to convert paths[0][2] = \"a\" to a number"));
    EXPECT_NEAR(r.area, 50.0, 1e-9);
    // A missing points list no longer stops the script.
    r = run("polygon(); square(1);");
    EXPECT_TRUE(logged(r, "Unable to convert points = undef to a vector of coordinates"));
    EXPECT_NEAR(r.area, 1.0, 1e-9);
}

TEST(Parity, SquareAndCircleKeepTheirDefaultsForBadSizes) {
    Outcome r = run("square([3]);");
    EXPECT_TRUE(logged(r, "Unable to convert square(size=[3], ...) parameter to a number or a vec2 of numbers"));
    EXPECT_NEAR(r.area, 1.0, 1e-9);
    r = run("square([3,4,5]);");  // a vec2 is exactly two numbers
    EXPECT_NEAR(r.area, 1.0, 1e-9);
    r = run("circle(\"a\", $fn=4);");  // r stays 1, not 0
    EXPECT_NEAR(r.area, 2.0, 1e-9);
    // circle(r, d): both positional, d wins with upstream's warning.
    r = run("circle(3, 5, $fn=4);");
    EXPECT_TRUE(logged(r, "Ignoring radius argument \"r\" as diameter \"d\" is defined too."));
    EXPECT_NEAR(r.area, 2.0 * 2.5 * 2.5, 1e-9);
}

TEST(Parity, SquareCentersOnlyForARealBool) {
    for (const char* c : {"1", "\"yes\"", "[1]"}) {
        Evaluated e = evaluateSrc(std::string("square(2, center=") + c + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << c;
        EXPECT_NEAR(e.bodies[0].section->Bounds().min.x, 0.0, 1e-12) << c;
    }
    Evaluated e = evaluateSrc("square(2, center=true);");
    EXPECT_NEAR(e.bodies[0].section->Bounds().min.x, -1.0, 1e-12);
}

// -- rands ---------------------------------------------------------------------

TEST(Parity, RandsMatchesUpstreamForOddArguments) {
    // Reversed bounds are swapped, not fed backwards to the distribution.
    EXPECT_TRUE(logged(run("echo(rands(1,0,3,7));"), "ECHO: [0.227339, 0.318972, 0.978223]"));
    // The count is |count|, truncated.
    EXPECT_TRUE(logged(run("echo(rands(0,1,-2,7));"), "ECHO: [0.227339, 0.318972]"));
    // A non-integer seed is hashed as upstream does, not truncated to 1.
    EXPECT_FALSE(logged(run("echo(rands(0,1,1,1.5) == rands(0,1,1,1));"), "ECHO: true"));
    // An infinite bound is reset with upstream's two warnings.
    const Outcome r = run("echo(rands(0,1/0,1,1));");
    EXPECT_TRUE(logged(r, "rands() range max cannot be infinite"));
    EXPECT_TRUE(logged(r, "resetting to 89884656743115785407263711865852178399035283762922498299458738401578630390014"));
}

// -- transforms ----------------------------------------------------------------

namespace {
manifold::Rect sectionBounds(const std::string& src) {
    Evaluated e = evaluateSrc(src);
    manifold::Rect r;
    for (const ColoredBody& b : e.bodies)
        if (b.section) r = r.Union(b.section->Bounds());
    return r;
}
manifold::Box solidBounds(const std::string& src) {
    Evaluated e = evaluateSrc(src);
    manifold::Box r;
    for (const ColoredBody& b : e.bodies)
        if (b.body && !b.body->IsEmpty()) r = r.Union(b.body->BoundingBox());
    return r;
}
}  // namespace

// A transform out of the XY plane rides on a 2D shape for display, but every
// 2D operation sees it projected, as OpenSCAD's F6 does. union, offset, hull
// and linear_extrude used the shape as if the transform had not happened.
TEST(Parity, OperationsSeeA2DShapesOutOfPlaneTransformProjected) {
    EXPECT_NEAR(sectionBounds("union(){ multmatrix([[1,0,0,1],[0,1,0,0],[0,0,1,3]]) square(1); "
                              "translate([5,0]) square(1); }").min.x,
                1.0, 1e-9);
    const manifold::Box b =
        solidBounds("linear_extrude(1) multmatrix([[1,0.5,0,1],[0,1,0,2],[0,0,1,3]]) square([1,2]);");
    EXPECT_NEAR(b.min.x, 1.0, 1e-9);
    EXPECT_NEAR(b.max.x, 3.0, 1e-9);
    EXPECT_NEAR(b.max.y, 4.0, 1e-9);
    // A quarter turn out of the plane is singular: the shape is removed.
    const Outcome r = run("linear_extrude(1) rotate([90,0,0]) square(1); cube(0.5);");
    EXPECT_TRUE(logged(r, "Scaling a 2D object with 0 - removing object"));
    EXPECT_NEAR(r.volume, 0.125, 1e-9);
}

TEST(Parity, TwoDRotateHonoursTheAxisAndResizeWorks) {
    // v=[0,0,-1] turns the other way (it used to be ignored for 2D).
    EXPECT_NEAR(sectionBounds("rotate(a=30, v=[0,0,-1]) square([1,2]);").min.y, -0.5, 1e-9);
    const manifold::Rect r = sectionBounds("resize([10,20]) square([1,2]);");
    EXPECT_NEAR(r.max.x, 10.0, 1e-9);
    EXPECT_NEAR(r.max.y, 20.0, 1e-9);
    // A negative newsize leaves its axis alone.
    EXPECT_NEAR(solidBounds("resize([-10,20,30]) cube([1,2,3]);").max.x, 1.0, 1e-9);
}

TEST(Parity, TransformArgumentsFollowUpstream) {
    // mirror with a zero normal is the identity, not a deletion.
    EXPECT_NEAR(run("mirror([0,0,0]) cube([1,2,3]);").volume, 6.0, 1e-9);
    // multmatrix fills from the identity and divides by [3][3].
    EXPECT_NEAR(run("multmatrix([[2,0],[0,3]]) cube([1,2,3]);").volume, 36.0, 1e-9);
    EXPECT_NEAR(run("multmatrix([[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,2]]) cube([1,2,3]);").volume, 0.75, 1e-9);
    // Arguments a transform cannot use are ignored with upstream's warning.
    Outcome r = run("scale([2]) cube(1);");
    EXPECT_TRUE(logged(r, "Unable to convert scale([2]) parameter to a number, a vec3 or vec2 of numbers or a number"));
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
    r = run("rotate(a=[10,20,30], v=[1,0,0]) cube(1);");
    EXPECT_TRUE(logged(r, "When parameter a is supplied as vector, v is ignored"));
    // A NaN in the final matrix removes the object, with upstream's warning.
    r = run("scale(0/0) cube(1); translate([3,0,0]) cube(1);");
    EXPECT_TRUE(logged(r, "Transformation matrix contains Not-a-Number and/or Infinity - removing object."));
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
}

// -- modifiers and operands ------------------------------------------------------

TEST(Parity, BackgroundStatementIsNotAnOperand) {
    EXPECT_NEAR(run("difference(){ %cube(2); translate([1,1,1]) cube(2); }").volume, 8.0, 1e-9);
    EXPECT_NEAR(run("intersection(){ cube(2); %translate([5,0,0]) cube(1); }").volume, 8.0, 1e-9);
    // ...but a module or union() holding only `%` is an empty operand.
    EXPECT_NEAR(run("module m(){ %cube(3); } intersection(){ cube(2); m(); }").volume, 0.0, 1e-9);
}

// A `#` operand is merged AND drawn as a ghost; the ghost used to be
// exported (and re-used by an outer boolean) as real geometry.
TEST(Parity, HighlightedOperandIsNotExportedTwice) {
    Evaluated e = evaluateSrc("difference(){ cube(2); #translate([1,1,1]) cube(2); }");
    double exported = 0;
    bool ghost = false;
    for (const ColoredBody& b : e.bodies) {
        if (b.role == BodyRole::HighlightGhost) ghost = true;
        else if (b.body) exported += b.body->Volume();
    }
    EXPECT_TRUE(ghost);
    EXPECT_NEAR(exported, 7.0, 1e-9);
    // A `#` with nothing merging it is ordinary, exported geometry.
    Evaluated top = evaluateSrc("#cube(2);");
    ASSERT_EQ(top.bodies.size(), 1u);
    EXPECT_EQ(top.bodies[0].role, BodyRole::Highlight);
}

// Manifold::MinkowskiSum unions its first operand into the result.
TEST(Parity, MinkowskiIsExactForOperandsAwayFromTheOrigin) {
    const Outcome r = run("minkowski(){ cube(1); translate([5,0,0]) cube(1); }");
    EXPECT_NEAR(r.volume, 8.0, 1e-9);
    EXPECT_NEAR(solidBounds("minkowski(){ cube(1); translate([5,0,0]) cube(1); }").min.x, 5.0, 1e-9);
}

TEST(Parity, IntersectionForIntersectsEveryStatementFlat) {
    EXPECT_NEAR(run("intersection_for(i=[0:1]){ translate([i*0.5,0,0]) cube(1); translate([3,0,0]) cube(1); }").volume,
                0.0, 1e-9);
}

// -- 3D primitives -------------------------------------------------------------

// Non-positive or non-finite sizes draw nothing, as each upstream
// createGeometry does. sphere(-1) was an inside-out sphere that added
// material to any difference(); cylinder(r2=-2) drew a prism.
TEST(Parity, InvalidPrimitiveSizesDrawNothing) {
    EXPECT_NEAR(run("difference(){ cube(4, center=true); sphere(-1, $fn=12); }").volume, 64.0, 1e-9);
    for (const char* src : {"sphere(-1);", "sphere(0);", "sphere(1/0);", "cylinder(h=2, r1=1, r2=-2);",
                            "cylinder(h=-2, r=1);", "cylinder(h=2, r1=0, r2=0);", "cube([1,1,0]);", "cube(-1);",
                            "hull() cube([1,1,0]);"}) {
        const Outcome r = run(src);
        EXPECT_EQ(r.bodies, 0u) << src;
    }
}

// Arguments that are not numbers keep the defaults rather than becoming 0.
TEST(Parity, PrimitiveArgumentsFollowUpstream) {
    EXPECT_GT(run("sphere(\"a\", $fn=8);").volume, 1.0);  // r = 1, not 0
    EXPECT_NEAR(run("cylinder(h=\"a\", r=1, $fn=4);").volume, 2.0, 1e-9);  // h = 1
    // center= counts only as a real bool.
    EXPECT_NEAR(solidBounds("cube(2, center=1);").min.x, 0.0, 1e-12);
    EXPECT_NEAR(solidBounds("cylinder(h=2, r=1, center=1);").min.z, 0.0, 1e-12);
    // d beats r, with upstream's warnings.
    Outcome r = run("sphere(r=2, d=10, $fn=8);");
    EXPECT_TRUE(logged(r, "Ignoring radius argument \"r\" as diameter \"d\" is defined too."));
    r = run("cylinder(h=1, r=1, r1=2, $fn=8);");
    EXPECT_TRUE(logged(r, "Cylinder parameters ambiguous"));
}

// $fa/$fs below 0.01 are clamped to 0.01 with upstream's warning; they were
// reset to the 12/2 defaults (30 segments here, not OpenSCAD's 32).
TEST(Parity, FragmentAngleAndSizeAreClampedNotReset) {
    Evaluated e = evaluateSrc("cylinder(h=1, r=10, $fa=0);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(e.bodies[0].body->NumVert(), 64u);  // 32 segments, top and bottom
    const Outcome r = run("cylinder(h=1, r=10, $fa=0);");
    EXPECT_TRUE(logged(r, "$fa too small - clamping to 0.010000"));
}

TEST(Parity, PolyhedronBadInputIsReportedAndDroppedNotGuessed) {
    // An out-of-range index is dropped with upstream's warning; it was
    // silently remapped to point 0.
    Outcome r = run("polyhedron([[0,0,0],[10,0,0],[0,10,0],[0,0,10]], [[0,1,2],[0,3,1],[0,2,3],[1,3,9]]);");
    EXPECT_TRUE(logged(r, "Point index 9 is out of bounds (from faces[3][2])"));
    // Missing faces warns and the script carries on.
    r = run("polyhedron([[0,0,0],[1,0,0],[0,1,0]]); cube(1);");
    EXPECT_TRUE(logged(r, "Unable to convert faces = undef to a vector of vector of point indices"));
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
    // The legacy triangles= alias still works, with 2026.02.01's notice.
    r = run("polyhedron(points=[[0,0,0],[10,0,0],[0,10,0],[0,0,10]], triangles=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);");
    EXPECT_TRUE(logged(r, "DEPRECATED: polyhedron(triangles=[]) will be removed in future releases."));
    EXPECT_GT(r.volume, 100.0);
}

// -- offset, extrusions, import, surface ------------------------------------------

// delta= is a sharp (miter) offset and chamfer=true a cut corner; the two
// were swapped. The miter limit is upstream's 1e6, not Manifold's 2.
TEST(Parity, OffsetDeltaIsSharpAndChamferCuts) {
    EXPECT_NEAR(run("offset(delta=2) square(10);").area, 196.0, 1e-9);
    // OpenSCAD's square join cuts each corner: 193.2548 (checked, 2026.02.01).
    EXPECT_NEAR(run("offset(delta=2, chamfer=true) square(10);").area, 193.2548, 1e-3);
    EXPECT_NEAR(sectionBounds("offset(delta=1) polygon([[0,0],[10,0],[0,1]]);").max.x, 30.05, 0.01);
    const Outcome both = run("offset(r=1, delta=3, $fn=8) square(4);");
    EXPECT_TRUE(logged(both, "Ignoring \"delta\" argument as \"r\" is defined too."));
}

TEST(Parity, RotateExtrudeSignsAndSides) {
    // A negative angle is a sweep the other way, not an inside-out solid.
    EXPECT_NEAR(run("rotate_extrude(angle=-90) translate([3,0]) square([1,2]);").volume, 10.7151, 1e-3);
    EXPECT_NEAR(run("difference(){ cube([10,10,1], center=true); "
                    "rotate_extrude(angle=-90) translate([3,0]) square([1,2]); }").volume,
                97.3215, 1e-3);
    // A profile left of the axis is swept where it lies.
    EXPECT_NEAR(run("rotate_extrude($fn=16) translate([-4,0]) square([1,2]);").volume, 42.8604, 1e-3);
    // Across the axis: upstream's error, nothing drawn, the script carries on.
    const Outcome r = run("rotate_extrude() translate([-1,0]) square([3,2]); cube(1);");
    EXPECT_TRUE(logged(r, "ERROR: Children of rotate_extrude() may not lie across the Y axis (Range of X coords for "
                          "all children [-1.00 : 2.00])"));
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
}

// Zero scale with twist or a non-uniform scale: upstream's diagonal choice
// (reversed on the collapsed top slice), not Manifold::Extrude's.
TEST(Parity, LinearExtrudeToZeroScaleMatchesUpstream) {
    EXPECT_NEAR(run("linear_extrude(10, scale=0, twist=180) square(4, center=true);").volume, 55.3393, 1e-3);
    EXPECT_NEAR(run("linear_extrude(10, scale=[0,1], twist=60) square(4, center=true);").volume, 81.7820, 1e-3);
    EXPECT_NEAR(run("linear_extrude(10, scale=[2,0], slices=4) square(4, center=true);").volume, 106.6667, 1e-3);
}

TEST(Parity, ImportCenterAppliesToEveryFormat) {
    const auto path = std::filesystem::temp_directory_path() / "parity_center.off";
    {
        std::ofstream f(path);
        f << "OFF\n4 4 0\n1 1 1\n4 1 1\n1 5 1\n1 1 7\n3 0 2 1\n3 0 1 3\n3 0 3 2\n3 1 2 3\n";
    }
    const manifold::Box b = solidBounds("import(\"" + path.generic_string() + "\", center=true);");
    EXPECT_NEAR(b.min.x, -1.5, 1e-9);
    EXPECT_NEAR(b.max.z, 3.0, 1e-9);
    // Only a real bool centres.
    EXPECT_NEAR(solidBounds("import(\"" + path.generic_string() + "\", center=1);").min.x, 1.0, 1e-9);
    std::filesystem::remove(path);
}

// The first line of a .dat is y = 0 (it was mirrored), and the base sits
// below the lowest height (it was at z = 0, so negative heights inverted).
TEST(Parity, SurfaceDatOrientationAndBase) {
    const auto path = std::filesystem::temp_directory_path() / "parity_surface.dat";
    {
        std::ofstream f(path);
        f << "-5 -5 -5\n9 9 9\n";
    }
    const Outcome r = run("surface(\"" + path.generic_string() + "\");");
    const manifold::Box b = solidBounds("surface(\"" + path.generic_string() + "\");");
    EXPECT_NEAR(b.min.z, -6.0, 1e-9);
    EXPECT_GT(r.volume, 0.0);
    std::filesystem::remove(path);
}

// -- values ----------------------------------------------------------------------

// Builtin functions read their arguments in order, names ignored; the names
// were dropped instead, so sin(a=90) was sin(undef).
TEST(Parity, BuiltinFunctionsTakeNamedArgumentsInOrder) {
    EXPECT_TRUE(logged(run("echo(sin(a=90), pow(y=3,x=2), concat(a=[1],b=[2]), len(v=[1,2]), str(a=1,b=2), max(a=1,b=5));"),
                       "ECHO: 1, 9, [1, 2], 2, \"12\", 5"));
    EXPECT_TRUE(logged(run("echo(rands(0,10,2,seed_value=5) == rands(0,10,2,seed_value=5));"), "ECHO: true"));
}

TEST(Parity, LogTakesABase) {
    EXPECT_TRUE(logged(run("echo(log(2,8), log(0.5,4), log(100));"), "ECHO: 3, -2, 2"));
}

// Printed through double rounding: 123456.5 printed 123456, and a subnormal
// printed "infe-323".
TEST(Parity, NumbersPrintToSixSignificantDigits) {
    EXPECT_TRUE(logged(run("echo(123456.5, 99.99995, 1e-300/1e23, 1234567, 0.0001, 0.00001);"),
                       "ECHO: 123457, 99.9999, 9.88131e-324, 1.23457e+6, 0.0001, 0.00001"));
}

TEST(Parity, RoundIsExactNotFloorOfXPlusHalf) {
    EXPECT_TRUE(logged(run("echo(round(0.49999999999999994), round(2.5), round(-2.5));"), "ECHO: 0, 3, -3"));
}

TEST(Parity, CrossWarnsAboutBadElements) {
    const Outcome r = run("echo(cross([1,0,1/0],[0,1,0]));");
    EXPECT_TRUE(logged(r, "Invalid value (INF) in parameter vector for cross()"));
    EXPECT_TRUE(logged(r, "ECHO: undef"));
    EXPECT_TRUE(logged(run("echo(cross([1,2],[3,4]));"), "ECHO: -2"));
}

TEST(Parity, LookupRejectsANonFiniteKey) {
    const Outcome r = run("echo(lookup(1/0,[[0,0],[1,10]]));");
    EXPECT_TRUE(logged(r, "lookup(inf, ...) first argument is not a number"));
    EXPECT_TRUE(logged(r, "ECHO: undef"));
}

// \U was not an escape at all, and a bad escape passed silently.
TEST(Parity, StringEscapes) {
    EXPECT_TRUE(logged(run("echo(len(\"\\U01F600\"), ord(\"\\U01F600\"));"), "ECHO: 1, 128512"));
    EXPECT_TRUE(logged(run("echo(\"\\q\");"), "Undefined escape sequence"));
}

TEST(Parity, ParentModulesCountsTheModuleItself) {
    EXPECT_TRUE(logged(run("module m() echo($parent_modules); m();"), "ECHO: 1"));
}

// [0:"a"] was [0:0]; OpenSCAD 2026.02 makes it undef, and master warns.
TEST(Parity, RangeBoundsMustBeNumbers) {
    const Outcome r = run("echo([0:\"a\"], [undef:1], [0:\"x\":3], [for (i=[0:\"a\"]) i]);");
    EXPECT_TRUE(logged(r, "ECHO: undef, undef, undef, []"));
    EXPECT_TRUE(logged(r, "Unable to convert [0:...:\"a\"] to a range"));
    EXPECT_TRUE(logged(r, "Unable to convert [...:\"x\":...] to a step value"));
}

// The later binding won; OpenSCAD keeps the first and warns with the value.
TEST(Parity, LetKeepsTheFirstOfARepeatedName) {
    for (const char* src : {"echo(let(a=1, a=a+3) a);", "let(a=1, a=a+3) echo(a);", "echo([let(a=1, a=a+3) a][0]);",
                            "function f(a) = let(a=1, a=a+3) a; echo(f(0));"}) {
        const Outcome r = run(src);
        EXPECT_TRUE(logged(r, "Ignoring duplicate variable assignment \"a\" = 4")) << src;
        EXPECT_TRUE(logged(r, "ECHO: 1")) << src;
    }
}

namespace {
std::string assertError(const std::string& src) {
    try {
        run(src);
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}
}  // namespace

// assert() passed; a message was always quoted; an undef message vanished.
// The message is only evaluated on failure -- which OpenSCAD does NOT do: it
// evaluates every argument, pass or fail. That divergence is deliberate (see
// compileAssert, bytecode_compiler.cpp).
TEST(Parity, AssertFollowsUpstream) {
    EXPECT_NE(assertError("assert();").find("Assertion failed"), std::string::npos);
    EXPECT_NE(assertError("function f() = assert() 1; x = f();").find("Assertion failed"), std::string::npos);
    EXPECT_NE(assertError("assert(false, 42);").find("Assertion 'false' failed: 42"), std::string::npos);
    EXPECT_NE(assertError("x = assert(false, \"m\") 1;").find("Assertion 'false' failed: \"m\""), std::string::npos);
    EXPECT_NE(assertError("assert(undef, undef);").find("failed: undef"), std::string::npos);
    EXPECT_NE(assertError("assert(message=\"m\");").find("Assertion failed: \"m\""), std::string::npos);
    EXPECT_FALSE(logged(run("x = assert(true, echo(\"lazy\") 1) 2;"), "ECHO: \"lazy\""));
    EXPECT_TRUE(logged(run("assert(1, 2, 3);"), "Too many unnamed arguments supplied"));
}

TEST(Parity, ForWithNoVariablesRunsZeroTimes) {
    EXPECT_FALSE(logged(run("for() echo(\"in\");"), "ECHO"));
    EXPECT_FALSE(logged(run("module q() for() echo(\"in\"); q();"), "ECHO"));
    EXPECT_FALSE(logged(run("intersection_for() echo(\"in\");"), "ECHO"));
}

// children(undef) drew every child; a bad vector element aborted the rest.
TEST(Parity, ChildrenIndexMustBeGiven) {
    const Outcome r = run("module m() children(undef); m() { echo(\"a\"); }");
    EXPECT_TRUE(logged(r, "Bad parameter type (undef) for children"));
    EXPECT_FALSE(logged(r, "ECHO"));
    const Outcome v = run("module m() children([\"x\", 0]); m() { echo(\"a\"); }");
    EXPECT_TRUE(logged(v, "Bad parameter type (x) for children"));
    EXPECT_TRUE(logged(v, "ECHO: \"a\""));
    EXPECT_TRUE(logged(run("module m() children(0); m();"), "Children index (0) out of bounds (0 children)"));
}

// The box was the exact outline; OpenSCAD's is hinted and grid-fitted.
TEST(Parity, TextMetricsBoxIsGridFitted) {
    EXPECT_TRUE(logged(run("echo(textmetrics(\"Hello\"));"),
                       "position : [1.1392, -0.1408], size : [29.929, 10.208], ascent : 10.0672, descent : -0.1408,"));
}

// -- messages (tier 5) -------------------------------------------------------------

// The condition was quoted as written; the reference parenthesises every
// binary operator and ternary.
TEST(Parity, AssertQuotesItsConditionAsTheReferenceSpellsIt) {
    EXPECT_NE(assertError("a = 1; assert(a + 1 * 2 > 3);").find("Assertion '((a + (1 * 2)) > 3)' failed"),
              std::string::npos);
    EXPECT_NE(assertError("assert(1 > 2 ? false : true == false);").find("Assertion '((1 > 2) ? false : (true == false))' failed"),
              std::string::npos);
}

TEST(Parity, UnknownVariableIsDoubleQuoted) {
    EXPECT_TRUE(logged(run("echo(nosuch);"), "Ignoring unknown variable \"nosuch\""));
}

// Each parameter of a wrong type warns, in this order whatever the call's, and
// reads as its default -- but `em`, which reads as 0.
TEST(Parity, TextParametersWarnAboutAWrongType) {
    const std::string bad = "(5, \"r\", font=6, direction=7, language=[1], script=1, halign=true, valign=1, spacing=\"x\")";
    for (const std::string name : {"textmetrics", "text"}) {
        std::vector<std::string> got;
        for (const std::string& m : run(name == "text" ? "text" + bad + ";" : "x = textmetrics" + bad + ";").log)
            if (m.rfind("WARNING: ", 0) == 0) got.push_back(m.substr(9, m.find(" in file ") - 9));
        std::vector<std::string> want;
        for (const std::string w :
             {"size=\"r\") Invalid type: expected number, found string", "text=5) Invalid type: expected string, found number",
              "spacing=\"x\") Invalid type: expected number, found string", "font=6) Invalid type: expected string, found number",
              "direction=7) Invalid type: expected string, found number", "language=[1]) Invalid type: expected string, found vector",
              "script=1) Invalid type: expected string, found number", "halign=true) Invalid type: expected string, found bool",
              "valign=1) Invalid type: expected string, found number"})
            want.push_back(name + "(..., " + w);
        EXPECT_EQ(got, want);
    }
    EXPECT_TRUE(logged(run("x = fontmetrics(\"a\");"), "fontmetrics(..., size=\"a\") Invalid type: expected number, found string"));
    EXPECT_TRUE(logged(run("x = fontmetrics(font=5);"), "fontmetrics(..., font=5) Invalid type: expected string, found number"));
    EXPECT_TRUE(logged(run("x = fontmetrics(em=[1]);"), "fontmetrics(..., em=[1]) Invalid type: expected number, found vector"));
    EXPECT_FALSE(logged(run("x = [textmetrics(size=undef, font=undef), fontmetrics(undef, undef)];"), "Invalid type"));
    EXPECT_TRUE(logged(run("echo(textmetrics(\"ab\", size=\"x\", spacing=\"x\") == textmetrics(\"ab\"),"
                           " fontmetrics(size=\"x\") == fontmetrics(), textmetrics(\"ab\", em=\"x\").size);"),
                       "ECHO: true, true, [0, 0]"));
}

TEST(Parity, TextWarnsAboutANonStringText) {
    EXPECT_TRUE(logged(run("text(42);"), "text(..., text=42) Invalid type: expected string, found number"));
    EXPECT_FALSE(logged(run("text(undef);"), "Invalid type"));
}

// A zero step was a silently empty range; the reference counts it as its
// uint32 ceiling and warns wherever it is iterated.
TEST(Parity, ZeroStepRangeIsTooMany) {
    const char* kFor = "Bad range parameter in for statement: too many elements (4294967295)";
    EXPECT_TRUE(logged(run("for (i = [0:0:5]) echo(i);"), kFor));
    EXPECT_TRUE(logged(run("echo([for (i = [0:0:5]) i]);"), kFor));
    EXPECT_TRUE(logged(run("module m() children([0:0:1]); m() cube(1);"),
                       "Bad range parameter for children: too many elements (4294967295)"));
    EXPECT_FALSE(logged(run("echo([for (i = [0:0/0:5]) i]);"), "too many"));  // NaN stays silent
}

// -- OpenSCAD 2026.11 ----------------------------------------------------------

// Objects print in OEP8's `{ name : value, ... }` (upstream #7200); a key
// that is not an identifier is quoted. We printed `{ a = 1; b = 2; }`.
TEST(Parity2026_11, ObjectFormat) {
    const Outcome r = run("echo(object(a=1, b=[2])); echo(object()); "
                          "echo(str(object([[\"a b\", 1], [\"$k\", object(q=true)]])));");
    EXPECT_TRUE(logged(r, "ECHO: { a : 1, b : [2] }"));
    EXPECT_TRUE(logged(r, "ECHO: { }"));
    EXPECT_TRUE(logged(r, "ECHO: \"{ \"a b\" : 1, $k : { q : true } }\""));
}

// Equality ignores key order (upstream #7176).
TEST(Parity2026_11, ObjectEqualityIgnoresKeyOrder) {
    const Outcome r = run("echo(object(x=1, y=2) == object(y=2, x=1)); echo(object(x=1) == object(y=1));");
    EXPECT_TRUE(logged(r, "ECHO: true"));
    EXPECT_TRUE(logged(r, "ECHO: false"));
}

// fragments(r|d), upstream #6890, with the expectations of upstream's own
// tests/data/scad/functions/fragments.scad -- at top level and from inside a
// function body.
TEST(Parity2026_11, Fragments) {
    const Outcome r = run("$fa = 45; $fs = 5; r = 20;\n"
                          "echo(a=fragments(r=r)); echo(b=fragments(d=2*r)); echo(c=fragments(r=r/2, d=2*r));\n"
                          "echo(d=fragments(r=r, $fn=7)); echo(e=fragments(r=r, $fa=1, $fs=1));\n"
                          "echo(f=fragments(20)); echo(g=fragments());\n"
                          "function h(x) = let($fn = 9) fragments(x); echo(h=h(5));\n");
    for (const char* want : {"a = 8", "b = 8", "c = 8", "d = 7", "e = 126", "f = 8", "g = 5", "h = 9"})
        EXPECT_TRUE(logged(r, std::string("ECHO: ") + want)) << want;
    EXPECT_TRUE(logged(r, "Ignoring radius argument \"r\" as diameter \"d\" is defined too."));
}

// A closed polyhedron wound inside out is turned right side out, as upstream's
// Manifold backend now does (#7209) -- and we say so. It used to keep its
// negative volume, which broke booleans with it.
TEST(Parity2026_11, InsideOutPolyhedronIsFlippedWithAWarning) {
    const std::string cube =
        "P=[[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]];\n"
        "F=[[0,1,2,3],[4,5,1,0],[7,6,5,4],[5,6,2,1],[6,7,3,2],[7,4,0,3]];\n"
        "R=[for (f=F) [for (i=[len(f)-1:-1:0]) f[i]]];\n";
    Outcome r = run(cube + "o = render() { polyhedron(P, R); }; echo(v=o.volume);"
                           "difference() { cube(2); polyhedron(P, R); }");
    EXPECT_TRUE(logged(r, "ECHO: v = 1"));
    EXPECT_TRUE(logged(r, "polyhedron: the solid is inside out"));
    EXPECT_NEAR(r.volume, 7.0, 1e-9);
    r = run(cube + "polyhedron(P, F);");  // the right way round says nothing
    EXPECT_TRUE(r.log.empty());
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
}

// Coordinates near 1e300 overflow the volume to NaN, which is not a negative
// volume: the solid is left as written, and nothing warns, as in RC1.
TEST(Parity2026_11, OverflowingVolumeIsNotInsideOut) {
    Outcome r = run("polyhedron(points=[[0,0,0],[1e300,0,0],[0,1e300,0],[0,0,1e300]],"
                    " faces=[[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);");
    EXPECT_FALSE(logged(r, "inside out"));
}

// As upstream's isValidDim: the first operand with geometry fixes the
// dimension even when it is EMPTY, and only a non-empty operand of the other
// dimension is "Mixing". We skipped the empty cube(0), went 2D and drew the
// squares. RC1's three warnings, in this order, and nothing drawn.
TEST(Parity2026_11, AnEmptyFirstOperandStillFixesTheDimension) {
    Outcome r = run("difference() { cube(0); square(2); square(1); }");
    ASSERT_EQ(r.log.size(), 3u);
    EXPECT_TRUE(r.log[0].find("Mixing 2D and 3D objects is not supported") != std::string::npos) << r.log[0];
    EXPECT_TRUE(r.log[1].find("Ignoring 2D child object for 3D operation") != std::string::npos) << r.log[1];
    EXPECT_TRUE(r.log[2].find("Ignoring 2D child object for 3D operation") != std::string::npos) << r.log[2];
    EXPECT_EQ(r.bodies, 0);
    // An empty operand of the other dimension is dropped, but is not "Mixing".
    r = run("difference() { cube(2); square(0); }");
    ASSERT_EQ(r.log.size(), 1u);
    EXPECT_TRUE(r.log[0].find("Ignoring 2D child object for 3D operation") != std::string::npos) << r.log[0];
    EXPECT_NEAR(r.volume, 8.0, 1e-9);
}

// The OFF keyword is optional: a file may open with its counts line, which
// we read as the first vertex, shifting every face (RC1: 4 facets).
TEST(Parity2026_11, OffWithoutItsKeywordImports) {
    const auto path = std::filesystem::temp_directory_path() / "parity_bare.off";
    std::ofstream(path) << "4 4 0\n0 0 0\n10 0 0\n0 10 0\n0 0 10\n3 0 2 1\n3 0 1 3\n3 0 3 2\n3 1 2 3\n";
    Outcome r = run("import(\"" + path.generic_string() + "\");");
    std::filesystem::remove(path);
    EXPECT_TRUE(r.log.empty());
    EXPECT_NEAR(r.volume, 1000.0 / 6, 1e-9);
}

// A group code that is not an integer: OpenSCAD warns, stops reading, and
// loses the entity it was in (here the triangle); we stopped silently and
// kept it. RC1 exports the square alone.
TEST(Parity2026_11, DxfImportStopsAtAnIllegalGroupCode) {
    const auto path = std::filesystem::temp_directory_path() / "parity_illegal.dxf";
    std::ofstream(path) << "0\nSECTION\n2\nENTITIES\n"
                           "0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n10\n0\n20\n0\n10\n10\n20\n0\n10\n10\n20\n10\n10\n0\n20\n10\n"
                           "0\nLWPOLYLINE\n8\n0\n90\n3\n70\n1\n10\n20\n20\n0\n10\n30\n20\n0\n10\n20\n20\n10\n"
                           "xyz\nJUNK\n0\nENDSEC\n0\nEOF\n";
    Outcome r = run("import(\"" + path.generic_string() + "\");");
    std::filesystem::remove(path);
    EXPECT_TRUE(logged(r, "WARNING: Illegal ID 'xyz' in `" + path.generic_string() + "'"));
    EXPECT_NEAR(r.area, 100.0, 1e-9);
}

// -- Group A (2026-12): warning/error text and locations, against 2026.11-RC1 --

// RC1: WARNING: "x" was assigned on line 1 but was overwritten in file t1.scad, line 1
// (and the same quotes at top level, and around the file in the include
// form: "a" was assigned on line 1 of "t1c.scad" but was overwritten ...).
TEST(Parity2026_12, OverwrittenVariableIsQuoted) {
    Outcome r = run("module m() { x = 1; x = 2; } m();\ny = 1;\ny = 2;\n");
    EXPECT_TRUE(logged(r, "WARNING: \"x\" was assigned on line 1 but was overwritten in file <string>, line 1"));
    EXPECT_TRUE(logged(r, "WARNING: \"y\" was assigned on line 2 but was overwritten in file <string>, line 3"));
}

// RC1: ERROR: Can't open file '.../nope.svg', import() at line 1 -- SVG's
// reader alone says ERROR; the render goes on (mesh: "WARNING: Can't open
// import file", DXF: "WARNING: Can't open DXF file", unchanged).
TEST(Parity2026_12, MissingSvgImportIsAnError) {
    const auto path = (std::filesystem::temp_directory_path() / "parity_missing.svg").generic_string();
    std::filesystem::remove(path);
    Outcome r = run("import(\"" + path + "\");\ncube(1);\n");
    EXPECT_TRUE(logged(r, "ERROR: Can't open file '" + path + "', import() at line 1")) << (r.log.empty() ? "" : r.log[0]);
    EXPECT_NEAR(r.volume, 1.0, 1e-9);
}

// RC1: WARNING: Children index (5) out of bounds (1 children) in file t3.scad, line 2
// -- the children() line, not the m() call on line 4.
TEST(Parity2026_12, ChildrenIndexWarningPointsAtChildren) {
    Outcome r = run("module m() {\n  children(5);\n}\nm() cube(1);\n");
    EXPECT_TRUE(logged(r, "WARNING: Children index (5) out of bounds (1 children) in file <string>, line 2"))
        << (r.log.empty() ? "" : r.log[0]);
}

// RC1: ERROR: Recursion detected calling function 'g' in file t4d.scad, line 1
TEST(Parity2026_12, RunawayFunctionRecursionWording) {
    std::string what;
    try {
        run("function g(n) = n == 0 ? 0 : 1 + g(n - 1);\necho(g(1000000));\n");
    } catch (const std::exception& e) {
        what = e.what();
    }
    EXPECT_EQ(what.rfind("ERROR: Recursion detected calling function 'g'", 0), 0u) << what;
}

// RC1: WARNING: Negative parent module index (-1) not allowed in file t5.scad, line 1
TEST(Parity2026_12, NegativeParentModuleIndex) {
    Outcome r = run("echo(parent_module(-1));\n");
    EXPECT_TRUE(logged(r, "WARNING: Negative parent module index (-1) not allowed in file <string>, line 1"));
    EXPECT_FALSE(logged(r, "greater than"));
}

// RC1 counts a zero step as ascending (RangeType::numValues): [0:0:1/0]
// warns "Bad range parameter in for statement: too many elements
// (4294967295)" and gives []; [0:0:-5], [5:0:0] and [0:0:0] give [] silently.
TEST(Parity2026_12, ZeroStepRangeCountsAsAscending) {
    Outcome r = run("echo([for (i=[0:0:1/0]) i]);");
    EXPECT_TRUE(logged(r, "WARNING: Bad range parameter in for statement: too many elements (4294967295)"));
    for (const char* range : {"[0:0:-5]", "[5:0:0]", "[0:0:0]"}) {
        r = run(std::string("echo([for (i=") + range + ") i]);");
        ASSERT_EQ(r.log.size(), 1u) << range << ": " << r.log[0];
        EXPECT_EQ(r.log[0], "ECHO: []") << range;
    }
}

// -- Group B: builtin function semantics ------------------------------------

// An unnamed object() argument that is neither object nor list warns and
// gives undef -- undef included; we skipped undef silently. RC1:
//   WARNING: object(Argument 0 <undefined>) An unnamed argument must be either
//   <object> or <list>, it is <undefined>.  in file t1.scad, line 1
//   ECHO: a = undef
TEST(Parity2026_12, ObjectRejectsAnUndefUnnamedArgument) {
    Outcome r = run("echo(a=object(undef, a=1));");
    EXPECT_TRUE(logged(r, "WARNING: object(Argument 0 <undefined>) An unnamed argument must be either <object> or"
                          " <list>, it is <undefined>."));
    EXPECT_TRUE(logged(r, "ECHO: a = undef"));
}

// Vectors compare element by element with `<`, and a pair of elements that
// does not order makes the whole comparison undef, warning with the element's
// index -- we answered silently. Equal elements are not skipped first, so
// [undef] < [undef] warns too. RC1, for the lines below:
//   WARNING: undefined operation (string < number)
//   	in vector comparison at index 1 in file t2.scad, line 1
//   ECHO: a = undef
//   WARNING: undefined operation (number < string)
//   	in vector comparison at index 1 in file t2.scad, line 2
//   ECHO: b = undef
//   WARNING: undefined operation (string < number)
//   	in vector comparison at index 1
//   	in vector comparison at index 0 in file t2.scad, line 3
//   ECHO: c = undef
//   ECHO: d = true
//   WARNING: operation undefined (undefined < undefined)
//   	in vector comparison at index 0 in file t2.scad, line 5
//   ECHO: e = undef
//   WARNING: operation undefined (object <= object) in file t2.scad, line 6
//   ECHO: f = undef
TEST(Parity2026_12, VectorComparisonWarnsOnAnUnorderedElement) {
    Outcome r = run("echo(a=[1,\"a\"] < [1,2]);\n"
                    "echo(b=[1,\"a\"] <= [1,2]);\n"
                    "echo(c=[[1,\"a\"]] < [[1,2]]);\n"
                    "echo(d=[1,\"a\"] < [2,2]);\n"
                    "echo(e=[undef] >= [undef]);\n"
                    "echo(f=object() <= object());\n");
    ASSERT_EQ(r.log.size(), 11u);
    EXPECT_TRUE(logged(r, "WARNING: undefined operation (string < number)\n\tin vector comparison at index 1 in file"));
    EXPECT_TRUE(logged(r, "WARNING: undefined operation (number < string)\n\tin vector comparison at index 1 in file"));
    EXPECT_TRUE(logged(r, "WARNING: undefined operation (string < number)\n\tin vector comparison at index 1\n"
                          "\tin vector comparison at index 0 in file"));
    EXPECT_TRUE(logged(r, "WARNING: operation undefined (undefined < undefined)\n\tin vector comparison at index 0"));
    EXPECT_TRUE(logged(r, "WARNING: operation undefined (object <= object) in file"));
    EXPECT_TRUE(logged(r, "ECHO: a = undef"));
    EXPECT_TRUE(logged(r, "ECHO: c = undef"));
    EXPECT_TRUE(logged(r, "ECHO: d = true"));
}

// A builtin function reads its arguments in order, names ignored -- a $-name
// included, which we dropped as a $-override. RC1:
//   WARNING: max() parameter could not be converted: argument 0: expected
//   number, found vector ([3, 4]) in file t3.scad, line 1
//   ECHO: a = undef
//   WARNING: len() number of parameters does not match: expected 1, found 2 in file t3.scad, line 2
//   ECHO: b = undef
//   ECHO: c = "13"
TEST(Parity2026_12, BuiltinFunctionCountsADollarArgument) {
    Outcome r = run("echo(a=max([3,4], $fn=3));\n"
                    "echo(b=len([1,2], $fn=3));\n"
                    "echo(c=str(1, $fn=3));\n");
    EXPECT_TRUE(logged(r, "WARNING: max() parameter could not be converted: argument 0: expected number,"
                          " found vector ([3, 4])"));
    EXPECT_TRUE(logged(r, "ECHO: a = undef"));
    EXPECT_TRUE(logged(r, "WARNING: len() number of parameters does not match: expected 1, found 2"));
    EXPECT_TRUE(logged(r, "ECHO: b = undef"));
    EXPECT_TRUE(logged(r, "ECHO: c = \"13\""));
}

// is_undef() with other than one argument evaluates none of them, so an
// unknown variable among them says nothing. RC1, the whole log:
//   WARNING: is_undef() number of parameters does not match: expected 1, found 2 in file t4.scad, line 1
//   ECHO: a = undef
TEST(Parity2026_12, IsUndefWithTheWrongCountEvaluatesNoArgument) {
    Outcome r = run("echo(a=is_undef(nope, 2));");
    ASSERT_EQ(r.log.size(), 2u);
    EXPECT_TRUE(logged(r, "WARNING: is_undef() number of parameters does not match: expected 1, found 2"));
    EXPECT_TRUE(logged(r, "ECHO: a = undef"));
}

// -- Group C (2026-12): scoping, SVG XML ------------------------------------

// A parameter default is evaluated in the DEFINING context before the call's
// frame exists: it sees neither the call's own arguments nor an earlier
// parameter, $-named or not; $-variables come from the caller. We let it see
// both. RC1 for this script:
//   WARNING: Ignoring unknown variable "$x" in file ..., line 1
//   WARNING: undefined operation (undefined + number) in file ..., line 1
//   ECHO: y = undef
//   ECHO: y = 11, x = 5          (q($x=5) with $x = 10 at top level)
//   ECHO: y = 4, x = 1           (q() called from w($x=3))
//   ECHO: f = 11, f2 = 11
//   ECHO: h = 2                  (the tail-recursive call sees the caller's $q=2)
TEST(Parity2026_12, ParameterDefaultsSeeTheCallersDollarVarsNotTheCallsOwn) {
    const Outcome a = run("module q($x=1, y=$x+1) echo(y=y);\nq();\n");
    EXPECT_TRUE(logged(a, "WARNING: Ignoring unknown variable \"$x\""));
    EXPECT_TRUE(logged(a, "ECHO: y = undef"));
    const Outcome b = run("module q($x=1, y=$x+1) echo(y=y, x=$x);\n$x = 10;\nq($x=5);\n"
                          "module w() q();\nw($x=3);\n"
                          "function f(y=$x+1) = y;\necho(f=f(), f2=f($x=4));\n"
                          "function h(n, $q=2, y=$q) = n == 0 ? y : h(n-1);\necho(h=h(3, $q=7));\n");
    EXPECT_TRUE(logged(b, "ECHO: y = 11, x = 5"));
    EXPECT_TRUE(logged(b, "ECHO: y = 4, x = 1"));
    EXPECT_TRUE(logged(b, "ECHO: f = 11, f2 = 11"));
    EXPECT_TRUE(logged(b, "ECHO: h = 2"));
}

// libxml2 refuses a file that is not well-formed, so OpenSCAD imports
// nothing; we read past these and imported the rect. RC1 gives, for each:
//   ERROR: Error parsing file '.../parity_bad.svg', import() at line 1
TEST(Parity2026_12, SvgThatIsNotWellFormedXmlIsAParseError) {
    const auto path = std::filesystem::temp_directory_path() / "parity_bad.svg";
    for (const char* body : {
             R"(<rect hidden x="0" y="0" width="5" height="5"/>)",            // attribute with no value
             R"(<rect x="0" y="0" width="5" height="5" id="&#X41;"/>)",      // uppercase &#X
             R"(<rect x=0 y="0" width="5" height="5"/>)",                    // unquoted value
             R"(<rect x="0" x="1" y="0" width="5" height="5"/>)",            // duplicate attribute
             R"(<rect x="0" y="0" width="5" height="5" id="a&b"/>)",         // bare '&'
             R"(<rect x="0" y="0" width="5" height="5" id="&foo;"/>)",       // undefined entity
             R"(<rect x="0' y="0" width="5" height="5"/>)",                  // mismatched quote
             R"(<rect x="0" y="0" width="5" height="5" id="a<b"/>)",         // '<' in a value
             R"(<rect x="0"y="0" width="5" height="5"/>)",                   // no space between attributes
             R"(<rect x="0" y="0" width="5" height="5" id="&#0;"/>)",        // not an XML Char
             R"(<g>a & b<rect x="0" y="0" width="5" height="5"/></g>)",      // bare '&' in text
         }) {
        std::ofstream(path) << R"(<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10">)" << body
                            << "</svg>\n";
        const std::string err = importFailure("import(\"" + path.generic_string() + "\");");
        EXPECT_NE(err.find("ERROR: Error parsing file '"), std::string::npos) << body << "\n" << err;
    }
    std::ofstream(path) << R"(<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10">)"
                        << R"(<rect x="0" y="0" width="5" height="5"/></svg>junk)" << "\n";  // text after the root
    EXPECT_NE(importFailure("import(\"" + path.generic_string() + "\");").find("ERROR: Error parsing file '"),
              std::string::npos);
    // ... but an entity the DOCTYPE's internal subset declares is fine, and
    // that subset's own '>'s do not end the DOCTYPE (RC1 imports the 5x5 rect).
    std::ofstream(path) << "<!DOCTYPE svg [\n <!ENTITY w \"5\">\n]>\n"
                        << R"(<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10">)"
                        << R"(<rect x="0" y="0" width="&w;" height="5"/></svg>)" << "\n";
    const Outcome ok = run("import(\"" + path.generic_string() + "\");");
    EXPECT_NEAR(ok.area, 25.0, 1e-6);
    std::filesystem::remove(path);
}

// -- Group D (2026-12) -------------------------------------------------------

// Undefined string escapes are a lexer warning: OpenSCAD gives one per escape
// as each file is parsed, in source order, whether or not the string is ever
// evaluated -- the main file (an include where it is included, between the
// reassignment warnings the parser also gives), then each used file once,
// however often it is used. We warned when a literal was first evaluated, so
// f()'s never warned and the rest came in run order. RC1, on these files
// named main.scad/u.scad/i.scad:
//   WARNING: Undefined escape sequence in file main.scad, line 4
//   WARNING: Undefined escape sequence in file main.scad, line 5
//   WARNING: Undefined escape sequence in file main.scad, line 5
//   WARNING: Undefined escape sequence in file i.scad, line 1
//   WARNING: "a" was assigned on line 2 but was overwritten in file main.scad, line 7
//   WARNING: Undefined escape sequence in file u.scad, line 1
//   ECHO: "start"
//   ECHO: "uq", "uq"
TEST(Parity2026_12, UndefinedEscapesWarnAtParseTimeInSourceOrder) {
    const auto u = tempPath("u.scad"), i = tempPath("i.scad"), main = tempPath("main.scad");
    std::ofstream(u) << "function uf() = \"u\\q\";\n";
    std::ofstream(i) << "iv = \"inc\\q\";\n";
    const std::string useLine = "use <" + u.filename().string() + ">\n";
    std::ofstream(main) << "echo(\"start\");\n"
                           "a = 1;\n" + useLine +
                               "function f() = \"\\q\";\n"
                               "s = \"two \\q and \\w\";\n"
                               "include <" + i.filename().string() + ">\n"
                               "a = 2;\n" + useLine +
                               "echo(uf(), uf());\n";
    // Twice on one Evaluator's worth of state: each run is a fresh OpenSCAD
    // process, so each prints its own set.
    for (int run = 0; run < 2; ++run) {
        std::vector<std::string> log;
        auto echo = [&](const std::string& m) {
            const size_t at = m.find(" in file ");
            const size_t line = m.find(", line ");
            if (at == std::string::npos) return log.push_back(m);
            const std::string file = std::filesystem::path(m.substr(at + 9, line - at - 9)).filename().string();
            log.push_back(m.substr(0, at) + " " + file + m.substr(line));
        };
        oscad::ParsedProgram program = oscad::getProgramFromFile(main.string());
        ResolvedUseScopes used = resolveUseScopes(program.nodes, main.string(), echo);
        Evaluator ev(echo);
        ev.setUsedFileGlobals(used.usedFileGlobals);
        EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
        ev.evaluate(used.processedNodes, ctx);
        const std::string esc = "WARNING: Undefined escape sequence ";
        EXPECT_EQ(log, (std::vector<std::string>{
                           esc + main.filename().string() + ", line 4",
                           esc + main.filename().string() + ", line 5",
                           esc + main.filename().string() + ", line 5",
                           esc + i.filename().string() + ", line 1",
                           "WARNING: \"a\" was assigned on line 2 but was overwritten " + main.filename().string() + ", line 7",
                           esc + u.filename().string() + ", line 1",
                           "ECHO: \"start\"",
                           "ECHO: \"uq\", \"uq\"",
                       }))
            << "run " << run;
    }
    std::filesystem::remove(u);
    std::filesystem::remove(i);
    std::filesystem::remove(main);
}

// -- Group E -----------------------------------------------------------------

// A name assigned twice in a module body (or in an if/else, for or child
// block within one) warns as the file is parsed, as RC1's parser does --
// whether or not the module is ever called, once however often it is, and in
// source order among the file's other parse-time warnings. We warned only
// once a module's code was compiled, so an uncalled module never warned.
// A body in an included file follows the top level's included-file rules
// (`im2`'s same-line pair is silent). RC1 (2026.11) on these files:
//   WARNING: Undefined escape sequence in file main.scad, line 4
//   WARNING: "x" was assigned on line 3 but was overwritten in file main.scad, line 5
//   WARNING: "y" was assigned on line 6 but was overwritten in file main.scad, line 6
//   WARNING: "h" was assigned on line 6 but was overwritten in file main.scad, line 7
//   WARNING: "z" was assigned on line 8 but was overwritten in file main.scad, line 8
//   WARNING: "w" was assigned on line 9 but was overwritten in file main.scad, line 9
//   WARNING: "r" was assigned on line 1 of "inc.scad" but was overwritten in file inc.scad, line 2
//   WARNING: "a" was assigned on line 12 but was overwritten in file main.scad, line 13
//   WARNING: Undefined escape sequence in file main.scad, line 15
//   WARNING: "q" was assigned on line 15 but was overwritten in file main.scad, line 15
//   WARNING: "p" was assigned on line 1 of "lib.scad" but was overwritten in file lib.scad, line 2
//   WARNING: Undefined escape sequence in file lib.scad, line 2
TEST(Parity2026_12, ModuleBodyReassignmentsWarnAtParseTime) {
    const auto lib = tempPath("lib.scad"), inc = tempPath("inc.scad"), main = tempPath("main.scad");
    std::ofstream(lib) << "module lm() { p = 1;\n  p = 2; s = \"\\q\"; }\nmodule lm2() { t = 1; t = 2; }\n";
    std::ofstream(inc) << "module im() { r = 1;\n  r = 2; }\nmodule im2() { v = 1; v = 2; }\n";
    std::ofstream(main) << "use <" + lib.filename().string() + ">\n"
                           "module m() {\n"
                           "  x = 1;\n"
                           "  s = \"\\q\";\n"
                           "  x = 2;\n"
                           "  if (true) { y = 1; y = 2; } else { h = 1;\n"
                           "    h = 2; }\n"
                           "  for (i = [0:1]) { z = 1; { z = 2; } }\n"
                           "  module inner() { w = 1; w = 2; }\n"
                           "}\n"
                           "include <" + inc.filename().string() + ">\n"
                           "a = 1;\n"
                           "a = 2;\n"
                           "m(); m(); m();\n"
                           "module never() { q = 1; q = \"\\w\"; }\n";
    std::vector<std::string> log;
    auto echo = [&](const std::string& m) {
        const size_t at = m.find(" in file ");
        const size_t line = m.find(", line ");
        if (at == std::string::npos) return log.push_back(m);
        const std::string file = std::filesystem::path(m.substr(at + 9, line - at - 9)).filename().string();
        log.push_back(m.substr(0, at) + " " + file + m.substr(line));
    };
    oscad::ParsedProgram program = oscad::getProgramFromFile(main.string());
    ResolvedUseScopes used = resolveUseScopes(program.nodes, main.string(), echo);
    Evaluator ev(echo);
    ev.setUsedFileGlobals(used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
    ev.evaluate(used.processedNodes, ctx);
    const std::string M = main.filename().string(), I = inc.filename().string(), L = lib.filename().string();
    const std::string esc = "WARNING: Undefined escape sequence ";
    auto re = [](const std::string& name, int was, const std::string& of, const std::string& file, int line) {
        return "WARNING: \"" + name + "\" was assigned on line " + std::to_string(was) +
               (of.empty() ? "" : " of \"" + of + "\"") + " but was overwritten " + file + ", line " +
               std::to_string(line);
    };
    EXPECT_EQ(log, (std::vector<std::string>{
                       esc + M + ", line 4",
                       re("x", 3, "", M, 5),
                       re("y", 6, "", M, 6),
                       re("h", 6, "", M, 7),
                       re("z", 8, "", M, 8),
                       re("w", 9, "", M, 9),
                       re("r", 1, I, I, 2),
                       re("a", 12, "", M, 13),
                       esc + M + ", line 15",
                       re("q", 15, "", M, 15),
                       re("p", 1, L, L, 2),
                       esc + L + ", line 2",
                   }));
    std::filesystem::remove(lib);
    std::filesystem::remove(inc);
    std::filesystem::remove(main);
}

// ---- Group F: file paths in messages ----

// OpenSCAD names a file in a message relative to the main file's directory
// (Location::toRelativeString(documentRoot), fs::relative), except the
// lexer's warnings, which pass no docPath and so come out relative to the
// working directory. RC1, run from other/ as `-o x.echo ../proj/main.scad`:
//   WARNING: Undefined escape sequence in file ../proj/main.scad, line 3
//   WARNING: Ignoring unknown variable "u_inc" in file sub/inc.scad, line 1
//   ECHO: undef
//   WARNING: Ignoring unknown variable "u_main" in file main.scad, line 2
//   ECHO: undef
TEST(Parity2026_12, MessagesNameFilesRelativeToTheMainFilesDirectory) {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "oscad_parity_paths";
    fs::remove_all(root);
    fs::create_directories(root / "proj" / "sub");
    fs::create_directories(root / "other");
    std::ofstream(root / "proj" / "main.scad") << "include <sub/inc.scad>\necho(u_main);\ns = \"\\q\";\n";
    std::ofstream(root / "proj" / "sub" / "inc.scad") << "echo(u_inc);\n";
    const fs::path cwd = fs::current_path();
    fs::current_path(root / "other");
    std::vector<std::string> log;
    auto echo = [&](const std::string& m) { log.push_back(m); };
    {
        const std::string main = "../proj/main.scad";
        oscad::ParsedProgram program = oscad::getProgramFromFile(main);
        ResolvedUseScopes used = resolveUseScopes(program.nodes, main, echo);
        Evaluator ev(echo);
        ev.setUsedFileGlobals(used.usedFileGlobals);
        EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
        ev.evaluate(used.processedNodes, ctx);
    }
    fs::current_path(cwd);
    fs::remove_all(root);
    EXPECT_EQ(log, (std::vector<std::string>{
                       "WARNING: Undefined escape sequence in file ../proj/main.scad, line 3",
                       "WARNING: Ignoring unknown variable \"u_inc\" in file sub/inc.scad, line 1",
                       "ECHO: undef",
                       "WARNING: Ignoring unknown variable \"u_main\" in file main.scad, line 2",
                       "ECHO: undef",
                   }));
}
