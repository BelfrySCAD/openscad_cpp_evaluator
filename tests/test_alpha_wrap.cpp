// alpha_wrap(alpha, offset) -- shrink-wrap the children (BelfrySCAD #941).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numbers>

#include "test_helpers.hpp"

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

// An L bracket with a 4-wide hole and a 4-wide slot: genus 2.
const char* kBracket =
    "difference() {"
    "  union() { cube([40, 10, 4]); cube([4, 10, 30]); }"
    "  translate([20, 5, -1]) cylinder(d=4, h=10, $fn=48);"
    "  translate([-1, 3, 12]) cube([10, 4, 10]);"
    "}";

std::vector<std::string> warningsOf(const std::string& src) {
    std::vector<std::string> w;
    evalSrc(src, [&](const std::string& m) { if (m.rfind("WARNING", 0) == 0) w.push_back(m); });
    return w;
}

const manifold::Manifold& soleBody(const Evaluated& e) { return *e.bodies.at(0).body; }

// How far the skin's corners are from the line a-b: the least and the most.
std::pair<double, double> distancesFrom(const manifold::Manifold& skin, manifold::vec3 a, manifold::vec3 b) {
    const manifold::MeshGL64 m = skin.GetMeshGL64();
    double least = 1e300, most = 0;
    for (size_t v = 0; v < m.vertProperties.size(); v += m.numProp) {
        const manifold::vec3 p(m.vertProperties[v], m.vertProperties[v + 1], m.vertProperties[v + 2]), ab = b - a;
        const double t = std::clamp(manifold::la::dot(p - a, ab) / manifold::la::dot(ab, ab), 0.0, 1.0);
        const double d = manifold::la::length(p - (a + ab * t));
        least = std::min(least, d);
        most = std::max(most, d);
    }
    return {least, most};
}

} // namespace

TEST(AlphaWrap, BridgesGapsNarrowerThanAlpha) {
    Evaluated plain = evalSrc(std::string(kBracket) + ";");
    ASSERT_EQ(soleBody(plain).Genus(), 2);
    // A ball of radius 3 cannot enter the 4-wide hole or slot: both capped.
    Evaluated wide = evalSrc(std::string("alpha_wrap(3, 0.5) ") + kBracket + ";");
    ASSERT_EQ(wide.bodies.size(), 1u);
    EXPECT_EQ(soleBody(wide).Status(), manifold::Manifold::Error::NoError);
    EXPECT_EQ(soleBody(wide).Genus(), 0);
    // One of radius 0.5 can: both kept.
    Evaluated narrow = evalSrc(std::string("alpha_wrap(0.5, 0.5) ") + kBracket + ";");
    EXPECT_EQ(soleBody(narrow).Genus(), 2);
}

TEST(AlphaWrap, FlatSidesAreMerged) {
    // Two cubes: without the merge the skin was 7,282 triangles; merged at
    // offset/100 it is ~2.2k, with the volume unchanged (#941).
    const std::string two = "{ cube(10); translate([11,0,0]) cube(5); }";
    Evaluated w = evalSrc("alpha_wrap(0.5, 0.01) " + two);
    EXPECT_EQ(soleBody(w).Status(), manifold::Manifold::Error::NoError);
    EXPECT_LT(soleBody(w).NumTri(), 3000u);
    EXPECT_NEAR(soleBody(w).Volume(), 1132.51, 0.01);
}

TEST(AlphaWrap, SkinSitsOffsetOutsideTheInput) {
    Evaluated w = evalSrc(std::string("alpha_wrap(0.5, 0.1) ") + kBracket + ";");
    const manifold::Box bb = soleBody(w).BoundingBox();
    EXPECT_NEAR(bb.min.x, -0.1, 1e-4);
    EXPECT_NEAR(bb.min.y, -0.1, 1e-4);
    EXPECT_NEAR(bb.min.z, -0.1, 1e-4);
    EXPECT_NEAR(bb.max.x, 40.1, 1e-4);
    EXPECT_NEAR(bb.max.y, 10.1, 1e-4);
    EXPECT_NEAR(bb.max.z, 30.1, 1e-4);
    // It encloses the input: wrapping only ever adds volume.
    Evaluated plain = evalSrc(std::string(kBracket) + ";");
    EXPECT_GT(soleBody(w).Volume(), soleBody(plain).Volume());
}

TEST(AlphaWrap, DefaultsScaleWithTheModel) {
    // No arguments: alpha 1/20 of the bounding diagonal, offset alpha/30, so
    // the same model 100x larger wraps to the same shape, scaled.
    Evaluated small = evalSrc(std::string("alpha_wrap() ") + kBracket + ";");
    Evaluated big = evalSrc(std::string("alpha_wrap() scale(100) ") + kBracket + ";");
    // Close, not identical: the scaled input's float coordinates are not
    // exactly 100x the small one's, so near-ties in the Delaunay
    // triangulation can break the other way. Both are valid wraps.
    EXPECT_NEAR(double(soleBody(big).NumTri()), double(soleBody(small).NumTri()), 0.05 * soleBody(small).NumTri());
    EXPECT_NEAR(soleBody(big).Volume(), soleBody(small).Volume() * 1e6, soleBody(big).Volume() * 0.01);
}

TEST(AlphaWrap, WrapsAnOpenPolyhedron) {
    // A box with no top: Manifold refuses it, so polyhedron() keeps the raw
    // triangles. alpha_wrap() wraps those like any other.
    const std::string open =
        "polyhedron([[0,0,0],[10,0,0],[10,10,0],[0,10,0],[0,0,10],[10,0,10],[10,10,10],[0,10,10]],"
        " [[0,3,2,1],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]])";
    std::vector<std::string> w;
    Evaluated e = evalSrc("alpha_wrap(2, 0.2) " + open + ";",
                          [&](const std::string& m) { if (m.find("alpha_wrap") != std::string::npos) w.push_back(m); });
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Status(), manifold::Manifold::Error::NoError);
    EXPECT_GT(soleBody(e).Volume(), 0);
    EXPECT_TRUE(w.empty()) << w[0];
}

TEST(AlphaWrap, OverlappingChildrenWrapAsOne) {
    Evaluated e = evalSrc("alpha_wrap(1, 0.1) { cube(20, center=true); translate([12,0,0]) sphere(12, $fn=48); }");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Genus(), 0);
    EXPECT_EQ(soleBody(e).Status(), manifold::Manifold::Error::NoError);
}

TEST(AlphaWrap, RejectsANonPositiveAlphaOrOffset) {
    for (const char* call : {"alpha_wrap(0) cube(1);", "alpha_wrap(-1) cube(1);", "alpha_wrap(1, 0) cube(1);",
                             "alpha_wrap(\"big\") cube(1);"}) {
        const std::vector<std::string> w = warningsOf(call);
        ASSERT_EQ(w.size(), 1u) << call;
        EXPECT_NE(w[0].find("must be a positive number"), std::string::npos) << w[0];
        // ...and the child is left as it was rather than dropped.
        Evaluated e = evalSrc(call);
        ASSERT_EQ(e.bodies.size(), 1u) << call;
        EXPECT_NEAR(soleBody(e).Volume(), 1.0, 1e-9) << call;
    }
}

TEST(AlphaWrap, LeavesTwoDChildrenAlone) {
    const std::vector<std::string> w = warningsOf("alpha_wrap() square(5);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("2D children are not wrapped"), std::string::npos) << w[0];
}

TEST(AlphaWrap, StopsWhenCancelled) {
    auto ast = parseSrc(std::string("alpha_wrap(0.05, 0.01) ") + kBracket + ";");
    auto scope = oscad::buildScopes(ast);
    Evaluator ev;
    auto flag = std::make_shared<std::atomic<bool>>(false);
    ev.setCancelFlag(flag);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    auto tree = ev.resolveTree(ast, ctx);
    flag->store(true);
    EXPECT_THROW(ev.generateTree(tree), EvalError);
}

namespace {

// 400 points spread evenly over a sphere of radius 10 (a Fibonacci lattice):
// about 1.8 apart, no faces at all.
const char* kSphereCloud =
    "pts = [for (i = [0:399]) let(t = i * 137.508, z = 1 - 2 * (i + 0.5) / 400, r = sqrt(1 - z * z))"
    " 10 * [r * cos(t), r * sin(t), z]];";

} // namespace

TEST(AlphaWrap, PointsWrapACloudIntoASolid) {
    // #1037: a point cloud becomes a closed solid. alpha 3 bridges the ~1.8
    // spacing; the skin sits the default offset, alpha/30, out.
    Evaluated e = evalSrc(std::string(kSphereCloud) + "alpha_wrap(alpha = 3, points = pts);");
    ASSERT_EQ(e.bodies.size(), 1u);
    const manifold::Manifold& m = soleBody(e);
    EXPECT_EQ(m.Status(), manifold::Manifold::Error::NoError);
    EXPECT_EQ(m.Genus(), 0);
    EXPECT_EQ(m.Decompose().size(), 1u);
    const double ball = 4.0 / 3 * M_PI;
    EXPECT_GT(m.Volume(), 0.95 * ball * 1000);            // the sphere the points sample
    EXPECT_LT(m.Volume(), ball * std::pow(10.1, 3));      // no bigger than one offset out
    EXPECT_NEAR(m.BoundingBox().max.z, 10 * (1 - 1.0 / 400) + 0.1, 0.05);
}

TEST(AlphaWrap, ACloudsDefaultAlphaBridgesItsSpacing) {
    // 40 points ~5.3 apart: at the solids' default, 1/20 of the diagonal
    // (1.7), the ball passed between them and each point was wrapped alone,
    // 40 specks. A cloud's default is at least 1.5x its median spacing.
    Evaluated e = evalSrc(
        "pts = [for (i = [0:39]) let(t = i * 137.508, z = 1 - 2 * (i + 0.5) / 40, r = sqrt(1 - z * z))"
        " 10 * [r * cos(t), r * sin(t), z]]; alpha_wrap(points = pts);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Genus(), 0);
    EXPECT_EQ(soleBody(e).Decompose().size(), 1u);
    EXPECT_GT(soleBody(e).Volume(), 3000);
    // A dense cloud closes at the default too.
    Evaluated dense = evalSrc(std::string(kSphereCloud) + "alpha_wrap(points = pts);");
    EXPECT_EQ(soleBody(dense).Genus(), 0);
    EXPECT_EQ(soleBody(dense).Decompose().size(), 1u);
}

TEST(AlphaWrap, PointsAndChildrenTogetherIsAnError) {
    // One input or the other: allowing both later would break no script.
    EXPECT_THROW(evalSrc("alpha_wrap(points = [[0,0,0], [1,0,0], [0,1,0], [0,0,1]]) cube(1);"), EvalError);
}

TEST(AlphaWrap, PointsThatAreNotThreeDWarnAndWrapNothing) {
    for (const char* call : {"alpha_wrap(points = [[0, 0], [1, 0]]);", "alpha_wrap(points = 5);",
                             "alpha_wrap(points = [[0, 0, \"z\"]]);"}) {
        const std::vector<std::string> w = warningsOf(call);
        ASSERT_EQ(w.size(), 1u) << call;
        EXPECT_NE(w[0].find("points must be a list of [x, y, z] points"), std::string::npos) << w[0];
        EXPECT_TRUE(evalSrc(call).bodies.empty()) << call;
    }
    EXPECT_TRUE(evalSrc("alpha_wrap(points = []);").bodies.empty());
}

TEST(AlphaWrap, FeatureLevelTwoMeansPoints) {
    std::vector<std::string> out;
    evalSrc("echo(supported_feature(\"alpha-wrap\"));", [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], "ECHO: 2");
}

TEST(AlphaWrap, ATriangleWithItsCornersInLineIsWrappedAsTheLineItIs) {
    struct Case { const char* call; double offset; manifold::vec3 a, b; };
    const Case cases[] = {
        {"alpha_wrap(0.3, 0.0006568) polyhedron([[0,0,0],[0.421875,-0.5625,1.265625],[-0.1875,0.25,-0.5625]], [[0,2,1]]);",
         0.0006568, {0.421875, -0.5625, 1.265625}, {-0.1875, 0.25, -0.5625}},
        {"alpha_wrap(0.1, 2.53e-06) polyhedron([[0,0,0],[0.125,0.75,-0.75],[-0.125,-0.75,0.75]], [[0,1,2]]);",
         2.53e-6, {0.125, 0.75, -0.75}, {-0.125, -0.75, 0.75}},
        {"alpha_wrap(0.1, 1e-3) polyhedron([[0,0,0],[0.125,0.75,-0.75],[1,6,-6]], [[1,2,0]]);", 1e-3, {0, 0, 0}, {1, 6, -6}},
        // Not quite in line, by 1e-6 of the length: far less than the offset.
        {"alpha_wrap(0.1, 1e-3) polyhedron([[0,0,0],[0.375,0.75,-0.75],[0.5,1,-1.000002]], [[2,0,1]]);", 1e-3, {0, 0, 0},
         {0.5, 1, -1}},
        {"alpha_wrap(0.1, 1e-4) polyhedron([[0,0,0],[0.25,-0.375,0.75],[0.5000005,-0.75,1.5]], [[1,2,0]]);", 1e-4, {0, 0, 0},
         {0.5, -0.75, 1.5}},
    };
    for (const Case& c : cases) {
        const Evaluated e = evalSrc(c.call);
        ASSERT_EQ(e.bodies.size(), 1u) << c.call;
        const manifold::Manifold& skin = soleBody(e);
        ASSERT_EQ(skin.Status(), manifold::Manifold::Error::NoError) << c.call;
        EXPECT_EQ(skin.Decompose().size(), 1u) << c.call;
        const auto [least, most] = distancesFrom(skin, c.a, c.b);
        EXPECT_NEAR(least, c.offset, 0.03 * c.offset) << c.call;
        EXPECT_NEAR(most, c.offset, 0.03 * c.offset) << c.call;
        // A rod with round ends holds it; its corners are all on that surface.
        const double length = manifold::la::length(c.b - c.a), area = std::numbers::pi * c.offset * c.offset;
        EXPECT_LT(skin.Volume(), area * (length + 4 * c.offset / 3)) << c.call;
        EXPECT_GT(skin.Volume(), 0.3 * area * length) << c.call;
    }
}

TEST(AlphaWrap, PointsInOnePlaceMakeABallOfTheOffset) {
    // They have no size to work the default alpha out from; the offset has.
    for (const char* cloud : {"[[1,2,3]]", "[[1,2,3],[1,2,3],[1,2,3.000001]]"}) {
        const Evaluated e = evalSrc(std::string("alpha_wrap(offset=1, points=") + cloud + ");");
        ASSERT_EQ(e.bodies.size(), 1u) << cloud;
        const manifold::Manifold& ball = soleBody(e);
        EXPECT_EQ(ball.Decompose().size(), 1u) << cloud;
        EXPECT_LT(ball.Volume(), 4 * std::numbers::pi / 3 + 1e-5) << cloud;
        EXPECT_GT(ball.Volume(), 4.1) << cloud;
    }
}

TEST(AlphaWrap, PointsInOnePlaceNeedAnAlphaOrAnOffset) {
    for (const char* cloud : {"[[1,2,3]]", "[[1,2,3],[1,2,3]]", "[[0,0,0]]"}) {
        const std::string call = std::string("alpha_wrap(points=") + cloud + ");";
        const std::vector<std::string> w = warningsOf(call);
        ASSERT_EQ(w.size(), 1u) << call;
        EXPECT_NE(w[0].find("alpha or offset must be given"), std::string::npos) << w[0];
        EXPECT_TRUE(evalSrc(call).bodies.empty()) << call;
    }
    EXPECT_FALSE(evalSrc("alpha_wrap(1, points=[[1,2,3],[1,2,3]]);").bodies.empty());
}

TEST(AlphaWrap, AnOffsetFinerThanItsNumbersWarns) {
    for (const char* call :
         {"alpha_wrap(1, 1e-14, points=[[1000,1000,1000],[1050,1000,1000]]);",
          "alpha_wrap(1e-14, 1e-14, points=[[1000,1000,1000]]);", "alpha_wrap(2, 1e-300) cube(10);",
          "alpha_wrap(10, 1e-10, points=[[1050,1000,1003],[1005,1000,1005]]);",
          "alpha_wrap(2, 1e-15) rotate([10,20,30]) cube(10);"}) {
        const std::vector<std::string> w = warningsOf(call);
        ASSERT_EQ(w.size(), 1u) << call;
        EXPECT_NE(w[0].find("alpha or offset is too small"), std::string::npos) << w[0];
    }
    // The children are left as they were.
    EXPECT_NEAR(soleBody(evalSrc("alpha_wrap(2, 1e-300) cube(10);")).Volume(), 1000, 1e-9);
}

TEST(AlphaWrap, AnOffsetNearThePrecisionOfItsNumbersEnds) {
    // Rounding decides whether these can be wrapped; if not, that is said at once.
    for (const char* call : {"alpha_wrap(5, 1e-9, points=[[10,50,0],[70,70,90]]);",
                             "alpha_wrap(30, 1e-9, points=[[85,0,30],[30,55,20],[100,10,50]]);",
                             "alpha_wrap(2, 3e-8, points=[[5.5,9,9.5],[7.5,3.5,0.5],[9.5,9.5,1],[9.5,0.5,6.5],[6.5,9,1]]);"}) {
        const std::vector<std::string> w = warningsOf(call);
        const Evaluated e = evalSrc(call);
        if (w.empty()) {
            EXPECT_EQ(soleBody(e).Status(), manifold::Manifold::Error::NoError) << call;
            EXPECT_LT(soleBody(e).Volume(), 1e-12) << call;
        } else {
            EXPECT_NE(w[0].find("alpha or offset is too small"), std::string::npos) << w[0];
        }
    }
}

TEST(AlphaWrap, AnAlphaThatTakesTooManyPointsIsRefusedAtOnce) {
    for (const char* call : {"alpha_wrap(1e-5) cube(10);", "alpha_wrap(1e-300, 1) cube(10);",
                             "alpha_wrap(1e-5, 1, points=[[0,0,0]]);"}) {
        const std::vector<std::string> w = warningsOf(call);
        ASSERT_EQ(w.size(), 1u) << call;
        EXPECT_NE(w[0].find("more than 5000000 points"), std::string::npos) << w[0];
    }
    EXPECT_NEAR(soleBody(evalSrc("alpha_wrap(1e-5) cube(10);")).Volume(), 1000, 1e-9);
}

TEST(AlphaWrap, ABallThatOnlyJustPassesBetweenTwoPlatesEnds) {
    // Two plates 2 apart with something in the middle, and an offset 35e-6 short of 1: the first ball comes in
    // half way between, that near the offset for a length of 0.5, which is too many steps to take.
    const Evaluated e = evalSrc(
        "alpha_wrap(2, 1 - 35e-6) polyhedron([for(z=[-1,1]) each [[-1.5,-8,z],[1.5,-8,z],[1.5,8,z],[-1.5,8,z]],"
        " [0,0,0],[0,1e-3,0],[0,0,1e-3],[0,0,-1e-3],[0,-1e-3,0], [0,0,8],[0,1,8],[0,-1,8],[0,0,-8],[0,1,-8],[0,-1,-8]],"
        " [[0,1,2],[0,2,3],[4,5,6],[4,6,7],[8,9,10],[8,11,12],[13,14,15],[16,17,18]]);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_EQ(soleBody(e).Status(), manifold::Manifold::Error::NoError);
    // The slab of the plates with their gap, which alpha bridges, and a blob above and below.
    EXPECT_EQ(soleBody(e).Decompose().size(), 3u);
    const manifold::Box box = soleBody(e).BoundingBox();
    EXPECT_NEAR(box.max.z, 9, 0.2);
    EXPECT_NEAR(box.max.y, 9, 0.2);
    EXPECT_NEAR(box.max.x, 2.5, 0.2);
}

TEST(AlphaWrap, FarApartPointsWithASmallOffsetAreBothWrapped) {
    // The box round them was moved by up to a millionth of their distance,
    // which left the first point outside it.
    const Evaluated e = evalSrc("alpha_wrap(1e-4, 1e-4, points=[[0,0,0],[1000,1000,1000]]);");
    std::vector<manifold::Manifold> specks = soleBody(e).Decompose();
    ASSERT_EQ(specks.size(), 2u);
    if (specks[0].BoundingBox().min.x > 1) std::swap(specks[0], specks[1]);
    for (int i = 0; i < 2; ++i) {
        const auto [least, most] = distancesFrom(specks[i], manifold::vec3(1000.0 * i), manifold::vec3(1000.0 * i + 1e-9));
        EXPECT_NEAR(least, 1e-4, 1e-6);
        EXPECT_NEAR(most, 1e-4, 1e-6);
    }
}

TEST(AlphaWrap, TheSameWrapAtAnySize) {
    // Powers of two, so that nothing but the size differs.
    const std::string shape = "alpha_wrap(points=S*[[0,0,0],[4,1,0],[1,5,1],[2,2,6],[5,5,5]]);";
    const Evaluated at1 = evalSrc("S=1; " + shape);
    ASSERT_GT(soleBody(at1).Volume(), 10);
    for (int n : {-60, -40, 40, 200}) {
        const Evaluated e = evalSrc("S=pow(2," + std::to_string(n) + "); " + shape);
        ASSERT_EQ(e.bodies.size(), 1u) << n;
        EXPECT_NEAR(std::ldexp(soleBody(e).Volume(), -3 * n), soleBody(at1).Volume(), 1e-9) << n;
        EXPECT_EQ(soleBody(e).NumTri(), soleBody(at1).NumTri()) << n;
    }
}

TEST(AlphaWrap, SmallSpecksFarApartAreAllWrapped) {
    // Some corners of many cells are 1e-5 apart and the others 50: a sphere
    // through them is hard to work out, and the new points came to coincide.
    for (const char* seed : {"100", "200", "500"}) {
        const Evaluated e = evalSrc(std::string("p=[for(x=[0:2],y=[0:2],z=[0:2]) 40*[x,y,z]+rands(-10,10,3,") + seed +
                                    "+x*9+y*3+z)]; alpha_wrap(8, 2e-5, points=p);");
        ASSERT_EQ(e.bodies.size(), 1u) << seed;
        const std::vector<manifold::Manifold> specks = soleBody(e).Decompose();
        EXPECT_EQ(specks.size(), 27u) << seed;
        for (const manifold::Manifold& s : specks) EXPECT_LT(manifold::la::length(s.BoundingBox().Size()), 7e-5) << seed;
    }
}

TEST(AlphaWrap, ASkinTooLargeForADoubleWarns) {
    const std::vector<std::string> w = warningsOf("alpha_wrap(1e307, 1e307, points=[[1.79e308,0,0]]);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("alpha_wrap: the skin is not manifold"), std::string::npos) << w[0];
    // Its volume is, here.
    const std::vector<std::string> v = warningsOf("alpha_wrap(1e200) cube(1);");
    ASSERT_EQ(v.size(), 1u);
    EXPECT_NE(v[0].find("too small or too large"), std::string::npos) << v[0];
}

TEST(AlphaWrap, ChildrenTooLargeForAFloatWarn) {
    const std::vector<std::string> w = warningsOf("alpha_wrap() cube(1e60);");
    ASSERT_EQ(w.size(), 1u);
    EXPECT_NE(w[0].find("too large to wrap"), std::string::npos) << w[0];
}
