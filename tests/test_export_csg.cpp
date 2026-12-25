#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/manifold_cache.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <manifold/cross_section.h>
#include <manifold/manifold.h>
#include <sstream>

using namespace oscadeval;
using namespace oscadeval::test;

// .csg: the evaluated tree written back out as OpenSCAD source. The layout
// is OpenSCAD's own (`openscad -o x.csg`, 2026.11-RC1), which FreeCAD's
// importer also parses.

namespace {

std::string csgOf(const std::vector<std::unique_ptr<CSGNode>>& tree, const std::vector<ColoredBody>& bodies,
                  std::vector<std::string>* warnings = nullptr) {
    const std::filesystem::path path = tempPath("out.csg");
    ExportOptions opts;
    opts.csgTree = &tree;
    std::vector<std::string> w = exportModel(path.string(), bodies, opts);
    if (warnings) *warnings = std::move(w);
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    in.close();
    std::filesystem::remove(path);
    return text.str();
}

std::string csg(const std::string& code, std::vector<std::string>* warnings = nullptr) {
    Evaluated e = evalSrc(code);
    return csgOf(e.tree, e.bodies, warnings);
}

struct Measure {
    double volume = 0, surface = 0, area2d = 0;
    manifold::Box box;
    manifold::Rect rect;
};

Measure measure(const std::vector<ColoredBody>& bodies) {
    manifold::Manifold solid;
    manifold::CrossSection flat;
    for (const ColoredBody& b : bodies) {
        if (b.role == BodyRole::Background || b.role == BodyRole::HighlightGhost) continue;
        if (b.body) solid += *b.body;
        else if (b.section) flat += *b.section;
    }
    return {solid.Volume(), solid.SurfaceArea(), flat.Area(), solid.BoundingBox(), flat.Bounds()};
}

void expectSame(const Measure& a, const Measure& b, const std::string& what) {
    const double tol = 1e-4;
    EXPECT_NEAR(a.volume, b.volume, tol * (1 + std::fabs(a.volume))) << what;
    EXPECT_NEAR(a.surface, b.surface, tol * (1 + std::fabs(a.surface))) << what;
    EXPECT_NEAR(a.area2d, b.area2d, tol * (1 + std::fabs(a.area2d))) << what;
    if (a.volume != 0) {
        for (int i = 0; i < 3; ++i) {
            EXPECT_NEAR(a.box.min[i], b.box.min[i], tol) << what;
            EXPECT_NEAR(a.box.max[i], b.box.max[i], tol) << what;
        }
    }
    if (a.area2d != 0) {
        for (int i = 0; i < 2; ++i) {
            EXPECT_NEAR(a.rect.min[i], b.rect.min[i], tol) << what;
            EXPECT_NEAR(a.rect.max[i], b.rect.max[i], tol) << what;
        }
    }
}

// The .csg of `code` must evaluate, silently, to the model `code` draws.
void roundTrip(const std::string& code) {
    Evaluated e = evalSrc(code);
    const Measure want = measure(e.bodies);
    ASSERT_TRUE(want.volume > 0 || want.area2d > 0) << "draws nothing: " << code;
    const std::string text = csgOf(e.tree, e.bodies);
    std::vector<std::string> log;
    Evaluated back = evalSrc(text, [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(log.empty()) << code << "\n" << text << "\n" << (log.empty() ? "" : log[0]);
    expectSame(want, measure(back.bodies), code + "\n" + text.substr(0, 2000));
}

} // namespace

TEST(ExportCsg, IsAnOfferedFormat) {
    const std::vector<std::string>& exts = exportExtensions();
    EXPECT_NE(std::find(exts.begin(), exts.end(), ".csg"), exts.end());
}

TEST(ExportCsg, WritesPrimitivesAsOpenScadDoes) {
    EXPECT_EQ(csg("cube([1,2,3], center=true);"), "cube(size = [1, 2, 3], center = true);\n");
    EXPECT_EQ(csg("square([1,2]);"), "square(size = [1, 2], center = false);\n");
    EXPECT_EQ(csg("circle(3);"), "circle($fn = 0, $fa = 12, $fs = 2, r = 3);\n");
    EXPECT_EQ(csg("sphere(3);"), "sphere($fn = 0, $fa = 12, $fs = 2, r = 3);\n");
    EXPECT_EQ(csg("sphere(3, style=\"octa\");"), "sphere($fn = 0, $fa = 12, $fs = 2, r = 3, style = \"octa\");\n");
    EXPECT_EQ(csg("polygon([[0,0],[4,0],[0,4]]);"),
              "polygon(points = [[0, 0], [4, 0], [0, 4]], paths = undef, convexity = 1);\n");
    EXPECT_EQ(csg("polygon([[0,0],[4,0],[0,4]], [[0,1,2]]);"),
              "polygon(points = [[0, 0], [4, 0], [0, 4]], paths = undef, convexity = 1);\n");
}

// The settings as the script gave them, not the side count they come to: a
// default cylinder is $fn = 0, which FreeCAD makes truly round, where 10
// sides would make it a decagonal prism.
TEST(ExportCsg, KeepsTheScriptsOwnFragmentSettings) {
    EXPECT_EQ(csg("cylinder(h=5, r=3);"),
              "cylinder($fn = 0, $fa = 12, $fs = 2, h = 5, r1 = 3, r2 = 3, center = false);\n");
    EXPECT_EQ(csg("cylinder(h=5, r1=3, r2=1, $fn=6, center=true);"),
              "cylinder($fn = 6, $fa = 12, $fs = 2, h = 5, r1 = 3, r2 = 1, center = true);\n");
    EXPECT_EQ(csg("$fa=5; $fs=0.5; circle(3);"), "circle($fn = 0, $fa = 5, $fs = 0.5, r = 3);\n");
}

// $fe is ours, so it is written as the side count it came to.
TEST(ExportCsg, WritesTheSideCountForFe) {
    EXPECT_EQ(csg("circle(10, $fe=0.1);").substr(0, 13), "circle($fn = ");
    roundTrip("circle(10, $fe=0.1);");
    roundTrip("rotate_extrude($fe=0.05) translate([10,0]) square(2);");
}

// A key change here would cost a cache hit between two spellings of the
// same shape; the settings are for the writer alone.
TEST(ExportCsg, FragmentSettingsStayOutOfTheCacheKey) {
    Evaluated a = evalSrc("cylinder(h=5, r=3);");
    Evaluated b = evalSrc("cylinder(h=5, r=3, $fn=10);");
    EXPECT_EQ(cacheKey(*a.tree[0]), cacheKey(*b.tree[0]));
}

TEST(ExportCsg, WritesTransformsAsMatrices) {
    EXPECT_EQ(csg("translate([1,2,3]) cube(1);"),
              "multmatrix([[1, 0, 0, 1], [0, 1, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]]) {\n"
              "\tcube(size = [1, 1, 1], center = false);\n"
              "}\n");
    EXPECT_EQ(csg("color(\"red\", 0.5) cube(1);"),
              "color([1, 0, 0, 0.5]) {\n"
              "\tcube(size = [1, 1, 1], center = false);\n"
              "}\n");
}

TEST(ExportCsg, NumbersRoundTripExactly) {
    EXPECT_EQ(csg("cube([1/3, 1e-7, 1e21]);"), "cube(size = [0.3333333333333333, 1e-07, 1e21], center = false);\n");
}

// Each statement of a boolean is one operand however many nodes it built.
TEST(ExportCsg, KeepsBooleanOperandsTogether) {
    EXPECT_EQ(csg("module two() { cube(2); cube(3); } difference() { two(); cube(1); }"),
              "difference() {\n"
              "\tunion() {\n"
              "\t\tcube(size = [2, 2, 2], center = false);\n"
              "\t\tcube(size = [3, 3, 3], center = false);\n"
              "\t}\n"
              "\tcube(size = [1, 1, 1], center = false);\n"
              "}\n");
}

// FreeCAD stops at an empty group, so a part that draws nothing is left out,
// and takes with it whatever it empties: an intersection, or a difference it
// is the first operand of. An untaken `if` is no operand at all.
TEST(ExportCsg, WritesNothingForWhatDrawsNothing) {
    const std::string cube = "cube(size = [1, 1, 1], center = false);\n";
    for (const char* nothing : {
             "sphere(-1);", "cylinder(h=0, r=1);", "cube([0,1,1]);", "scale([1/0,1,1]) cube(1);", "union() {}",
             "translate([1,0,0]) color(\"red\") union() { union() {} }", "module none() {} intersection() { cube(2); none(); }",
             "module none() {} difference() { none(); cube(2); }", "linear_extrude(0) square(1);", "%cube(9);",
             "render() hull() {}", "text(\"\");", "polyhedron([[0,0,0]], []);",
         }) {
        EXPECT_EQ(csg(std::string("cube(1); ") + nothing), cube) << nothing;
    }
    // what is left of a boolean may be one shape, which needs no boolean
    EXPECT_EQ(csg("module none() {} difference() { cube(1); none(); }"), cube);
}

// BOSL2 wraps every part in a dozen of these.
TEST(ExportCsg, LeavesOutWrappersThatDoNothing) {
    EXPECT_EQ(csg("union() render() translate([0,0,0]) multmatrix() union() { cube(1); }"),
              "cube(size = [1, 1, 1], center = false);\n");
}

// FreeCAD (26.3) stops at an intersection() of any other number of operands.
TEST(ExportCsg, WritesIntersectionsTwoAtATime) {
    const std::string three = csg("intersection() { cube(3); cube(2); cube(1); }");
    EXPECT_EQ(three, "intersection() {\n"
                     "\tintersection() {\n"
                     "\t\tcube(size = [3, 3, 3], center = false);\n"
                     "\t\tcube(size = [2, 2, 2], center = false);\n"
                     "\t}\n"
                     "\tcube(size = [1, 1, 1], center = false);\n"
                     "}\n");
    EXPECT_EQ(csg("intersection() { cube(1); if (false) cube(2); }"), "cube(size = [1, 1, 1], center = false);\n");
    roundTrip("intersection_for(a = [0:25:175]) rotate(a) cube([20, 6, 3], center = true);");
}

// FreeCAD reads one path of a polygon() and mislays the rest, so each
// outline is its own polygon with its holes cut out of it.
TEST(ExportCsg, WritesOnePathPerPolygon) {
    const std::string ring = csg("polygon([[0,0],[9,0],[0,9],[1,1],[3,1],[1,3]], [[0,1,2],[3,4,5]]);");
    EXPECT_EQ(ring.rfind("difference() {\n\tpolygon(points = [[", 0), 0u) << ring;
    EXPECT_EQ(ring.find("]], paths = [["), std::string::npos) << ring;
    // a ring in a ring: the inner one is not lost to the outer one's hole
    roundTrip("difference() { offset(r=0.1) circle(9); circle(7); } difference() { circle(5); circle(3); }");
    roundTrip("fill() { square(3); } fill() translate([9,0]) square(2);");
    roundTrip("polygon([[0,0],[9,0],[9,9],[0,9],[1,1],[8,1],[8,8],[1,8],[3,3],[5,3],[5,5],[3,5]], "
              "[[0,1,2,3],[4,5,6,7],[8,9,10,11]]);");
    roundTrip("text(\"8oO\");");
}

// `%` is scenery and never exported; `#` is ordinary geometry.
TEST(ExportCsg, DropsBackgroundAndKeepsHighlight) {
    EXPECT_EQ(csg("%cube(9); #cube(1);"),
              "cube(size = [1, 1, 1], center = false);\n");
    roundTrip("difference() { %cube(9); cube(4); #cube(2); }");
    roundTrip("module m() { %cube(9); } cube(5); translate([9,0,0]) intersection() { cube(4); m(); }");
    roundTrip("union() { %translate([20,0,0]) cube(9); cube(4); }");
}

TEST(ExportCsg, BuiltinsRoundTrip) {
    for (const char* code : {
             "cube([1,2,3], center=true);", "sphere(5);", "sphere(5, $fn=20);", "sphere(5, style=\"icosa\");",
             "cylinder(h=5, r1=3, r2=0);", "cylinder(h=5, r=3, center=true, $fn=7);",
             "polyhedron([[0,0,0],[9,0,0],[9,9,0],[0,9,0],[4,4,7]], [[0,1,4],[1,2,4],[2,3,4],[3,0,4],[3,2,1,0]]);",
             // inside out: drawn, and written, the right way round
             "polyhedron([[0,0,0],[9,0,0],[9,9,0],[0,9,0],[4,4,7]], [[4,1,0],[4,2,1],[4,3,2],[4,0,3],[0,1,2,3]]);",
             "circle(4);", "square([2,3], center=true);", "polygon([[0,0],[4,0],[0,4],[1,1],[2,1],[1,2]], [[0,1,2],[3,4,5]]);",
             "rotate([10,20,30]) scale([1,2,3]) mirror([1,1,0]) cube(2);", "multmatrix([[1,0.5,0,1],[0,1,0,2]]) cube(2);",
             "resize([10,0,0], auto=true) cube([1,2,3]);", "resize([4,6]) circle(1);",
             "union() { cube(2); translate([1,1,1]) cube(2); }", "intersection_for(i=[0:2]) translate([i,0,0]) cube(4);",
             "for (i=[0:2]) translate([i*3,0,0]) cube(2);", "hull() { cube(2); translate([9,0,0]) sphere(2); }",
             "minkowski() { cube(4); sphere(1); }", "minkowski() { square(4); circle(1); }",
             "linear_extrude(5) circle(3);", "linear_extrude(5, center=true, twist=40, scale=[2,1], slices=8) square(3);",
             "linear_extrude(5, twist=90) square(3);", "linear_extrude(5, scale=[2,1], segments=7) square(3);",
             "linear_extrude(v=[1,2,5]) square(3);", "linear_extrude(4, v=[1,0,1], center=true) square(3);",
             "rotate_extrude() translate([5,0]) circle(1);", "rotate_extrude(angle=100, start=30) translate([5,0]) circle(1);",
             "rotate_extrude(angle=-60) translate([5,0]) square(2);", "projection() sphere(3);",
             "projection(cut=true) rotate([30,0,0]) cube(4, center=true);", "offset(r=1) square(4);",
             "offset(delta=1) square(4);", "offset(delta=1, chamfer=true) square(4);", "offset(r=-1) square(4);",
             "render() cube(2);", "export_as(\"part\") cube(2);", "profile_time(\"t\") cube(2);",
         }) {
        roundTrip(code);
    }
}

// What another program could not rebuild is written as finished geometry.
TEST(ExportCsg, ExtensionsAreWrittenAsFinishedGeometry) {
    for (const char* code : {
             "alpha_wrap(2, 0.2) cube(5);", "offset(r=1, $fn=12) cube(5);", "offset(delta=-1) cube(5);",
             "roof() square(5);", "fill() difference() { circle(5); circle(3); }", "text(\"Bo\");",
             "linear_extrude(2) text(\"Bo\");", "simplify(0.1) sphere(4);", "minkowski_difference() { cube(9); sphere(1); }",
             "mesh_repair() cube(3);", "difference() { offset(r=1, $fn=8) cube(5); translate([2,2,2]) cube(9); }",
             "translate([0,0,3]) alpha_wrap(2, 0.2) { cube(5); translate([4,0,0]) cube(5); }",
             "linear_extrude(3) offset(r=1) text(\"x\");",
         }) {
        roundTrip(code);
    }
    std::vector<std::string> warnings;
    const std::string text = csg("alpha_wrap(2, 0.2) cube(5); alpha_wrap(3, 0.2) cube(5); offset(r=1) cube(5);", &warnings);
    EXPECT_EQ(text.find("alpha_wrap"), std::string::npos);
    EXPECT_NE(text.find("polyhedron(points = "), std::string::npos);
    ASSERT_EQ(warnings.size(), 1u);
    EXPECT_EQ(warnings[0], "written as finished shapes, not editable steps: alpha_wrap(), offset() in 3D.");
    warnings.clear();
    csg("offset(r=1) square(5); cube(3);", &warnings);
    EXPECT_TRUE(warnings.empty()) << warnings[0];
}

// A cache hit skips a subtree, so the finished shapes inside it have to
// come from the cache too.
TEST(ExportCsg, FinishedShapesSurviveACacheHit) {
    auto cache = std::make_shared<ManifoldCache>();
    const std::string code = "difference() { union() { alpha_wrap(2, 0.2) cube(5); text(\"a\"); } "
                             "translate([1,1,1]) offset(r=1, $fn=8) cube(1); }";
    Evaluated first = evalSrcWithCache(code, cache);
    const std::string a = csgOf(first.tree, first.bodies);
    Evaluated second = evalSrcWithCache(code, cache);
    EXPECT_EQ(second.ev.generatedNodeCount, 0u);
    EXPECT_NE(a.find("polyhedron"), std::string::npos);
    EXPECT_EQ(csgOf(second.tree, second.bodies), a);
}

TEST(ExportCsg, AnOpenSurfaceIsWrittenAsItIs) {
    Evaluated e = evalSrc("polyhedron([[0,0,0],[1,0,0],[0,1,0]], [[0,1,2]]);");
    EXPECT_EQ(csgOf(e.tree, e.bodies),
              "polyhedron(points = [[0, 0, 0], [1, 0, 0], [0, 1, 0]], faces = [[0, 1, 2]], convexity = 1);\n");
}

// What a host keeps between render and export: smaller, and the same file.
TEST(ExportCsg, ATrimmedTreeWritesTheSameFile) {
    Evaluated e = evalSrc("translate([1,0,0]) { alpha_wrap(2, 0.2) cube(5); resize([9,9,9]) sphere(2); } color(\"red\") text(\"a\");");
    const std::string before = csgOf(e.tree, e.bodies);
    trimCsgTree(e.tree);
    EXPECT_EQ(csgOf(e.tree, e.bodies), before);
    EXPECT_TRUE(e.tree[0]->children[0]->children.empty());
    EXPECT_TRUE(e.tree[0]->bodies.empty());
}

TEST(ExportCsg, ADeepTreeDoesNotRecurse) {
    std::string code = "module r(n) { if (n > 0) translate([0,0,0.001]) r(n-1); else cube(1); } r(3000);";
    EXPECT_NE(csg(code).find("cube("), std::string::npos);
}

TEST(ExportCsg, NeedsTheTree) {
    Evaluated e = evalSrc("cube(1);");
    EXPECT_THROW(exportModel(tempPath("x.csg").string(), e.bodies, ExportOptions{}), std::runtime_error);
    Evaluated empty = evalSrc("");
    ExportOptions opts;
    opts.csgTree = &empty.tree;
    EXPECT_THROW(exportModel(tempPath("x.csg").string(), empty.bodies, opts), std::runtime_error);
}
