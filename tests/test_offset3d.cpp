// offset() of a solid: r=, delta= and delta= chamfer=true, outward and inward
// (src/builtins/offset3d.cpp). Exact cases only: every one below has an
// analytic volume or an exact Minkowski reference (a cube or octahedron tool
// has no curve to tessellate).

#include <gtest/gtest.h>

#include <cmath>

#include "../src/builtins/offset3d_detail.hpp"
#include "test_helpers.hpp"

using namespace oscadeval;
using namespace oscadeval::test;
using manifold::Manifold;

namespace {

// An L: a 20x10x10 block with an 11x12x6 step cut out of one end.
const char* kL = "difference() { cube([20, 10, 10]); translate([10, -1, 5]) cube([11, 12, 6]); }";

// An orthogonal part with saddle vertices everywhere: a block with a through
// hole, a boss on top and a notch out of one edge.
const char* kPart =
    "union() {"
    "  difference() { cube([20, 20, 10]); translate([7, 7, -1]) cube([6, 6, 12]);"
    "                 translate([16, -1, 7]) cube([4, 22, 3]); }"
    "  translate([2, 2, 10]) cube([5, 5, 4]);"
    "}";

const char* kOcta = "polyhedron([[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]],"
                    "[[0,2,4],[2,1,4],[1,3,4],[3,0,4],[2,0,5],[1,2,5],[3,1,5],[0,3,5]]);";

Manifold solid(const std::string& src) {
    Evaluated e = evalSrc(src);
    std::vector<Manifold> ms;
    for (const ColoredBody& b : e.bodies)
        if (b.body) ms.push_back(*b.body);
    return ms.empty() ? Manifold() : Manifold::BatchBoolean(ms, manifold::OpType::Add);
}

double vol(const std::string& src) { return solid(src).Volume(); }

// Relative: every piece is grown by 1e-9 of the part's size, so that two
// offsets meeting exactly overlap rather than touch.
#define EXPECT_VOL(src, want) EXPECT_NEAR(vol(src), (want), 1e-6 * std::max(1.0, std::fabs(want)))

double symdiff(const Manifold& a, const Manifold& b) { return (a - b).Volume() + (b - a).Volume(); }

} // namespace

TEST(Offset3D, CubeEveryModeBothWays) {
    EXPECT_VOL("offset(delta=1) cube(10);", 1728);
    EXPECT_VOL("offset(delta=1, chamfer=true) cube(10);", 1000 + 600 + 60 + 8.0 / 6);
    // Inward every mode is the same cube: a convex solid has no corner to round.
    EXPECT_VOL("offset(delta=-1) cube(10);", 512);
    EXPECT_VOL("offset(delta=-1, chamfer=true) cube(10);", 512);
    EXPECT_VOL("offset(r=-1, $fn=24) cube(10);", 512);
    // r= outward is the Minkowski sum with an inscribed ball: a little under
    // the true rounded cube. ($fn as for 2D: the default gives r=1 five sides.)
    const double exact = 1600 + 120 * M_PI / 4 + 4.0 / 3 * M_PI;
    const double r = vol("offset(r=1, $fn=24) cube(10);");
    EXPECT_LT(r, exact);
    EXPECT_GT(r, exact * 0.99);
}

TEST(Offset3D, ConvexMiteredOffsetIsExact) {
    // A convex solid's delta= offset is built as one hull: a 64-sided prism
    // grows to the 64-gon whose apothem is one more, extruded 2 taller.
    const double n = 64, a = 5 * std::cos(M_PI / n) + 1;
    EXPECT_VOL("offset(delta=1) cylinder(h=10, r=5, $fn=64);", 12 * n * a * a * std::tan(M_PI / n));
}

TEST(Offset3D, ThinPlateVanishesInward) {
    EXPECT_NEAR(vol("offset(delta=-1) cube([10, 10, 1.5]);"), 0, 1e-9);
    EXPECT_NEAR(vol("offset(r=-1) cube([10, 10, 1.5]);"), 0, 1e-9);
}

TEST(Offset3D, LShapeMatchesAnalyticVolumes) {
    const std::string L = kL;
    EXPECT_VOL("offset(delta=1) " + L, 2568);
    EXPECT_VOL("offset(delta=-1) " + L, 752);
    EXPECT_VOL("offset(delta=-1, chamfer=true) " + L, 756);
    // r= inward rounds the one concave edge (8 long) with the faceted ball.
    EXPECT_NEAR(vol("offset(r=-1, $fn=24) " + L), (94 + 1 - M_PI / 4) * 8, 2e-3 * 752);
}

TEST(Offset3D, OrthogonalPartMatchesMinkowski) {
    const std::string P = kPart;
    for (double d : {1.0, 2.5}) {
        const std::string ds = std::to_string(d);
        const std::string cube = "cube(" + std::to_string(2 * d) + ", center=true);";
        const std::string octa = "scale(" + ds + ") " + kOcta;
        const Manifold ref = solid("minkowski() { " + P + cube + " }");
        EXPECT_LT(symdiff(solid("offset(delta=" + ds + ") " + P), ref), 1e-6 * ref.Volume()) << d;
        const Manifold refC = solid("minkowski() { " + P + octa + " }");
        EXPECT_LT(symdiff(solid("offset(delta=" + ds + ", chamfer=true) " + P), refC), 1e-6 * refC.Volume()) << d;
        const Manifold er = solid("minkowski_difference() { " + P + cube + " }");
        EXPECT_LT(symdiff(solid("offset(delta=-" + ds + ") " + P), er), 1e-6 * er.Volume()) << d;
        const Manifold erC = solid("minkowski_difference() { " + P + octa + " }");
        EXPECT_LT(symdiff(solid("offset(delta=-" + ds + ", chamfer=true) " + P), erC), 1e-6 * erC.Volume()) << d;
    }
}

TEST(Offset3D, TopologyChangesAreKept) {
    // A ring with a 4-wide hole: kept at delta=1, closed at delta=2.5.
    const std::string ring = "difference() { cube([12, 12, 4]); translate([4, 4, -1]) cube([4, 4, 6]); }";
    EXPECT_EQ(solid("offset(delta=1) " + ring).Genus(), 1);
    const Manifold closed = solid("offset(delta=2.5) " + ring);
    EXPECT_EQ(closed.Genus(), 0);
    EXPECT_EQ(closed.Decompose().size(), 1u);
    // A U whose 3-thick base vanishes at delta=-2: the two arms come apart.
    const std::string U = "difference() { cube([20, 10, 15]); translate([5, -1, 3]) cube([10, 12, 20]); }";
    EXPECT_EQ(solid("offset(delta=-2) " + U).Decompose().size(), 2u);
    EXPECT_EQ(solid("offset(delta=-1) " + U).Decompose().size(), 1u);
}

TEST(Offset3D, TouchingAtExactlyTheDistanceJoinsEveryContact) {
    // Grown by 0.5 with chamfers, two parts of this block meet in two places at
    // once: genus -1 (two shells) just short of 0.5, genus 1 just past it. At
    // exactly 0.5 touching counts as joined, at both contacts -- Manifold's own
    // Minkowski sum joins only one of them there (genus 0).
    const std::string P =
        "difference() { difference() { difference() { union() { union() { union() { cube(8);"
        " translate([2, -2, -2]) cube([5, 1, 4]); } translate([3, 3, -2]) cube([5, 4, 6]); }"
        " translate([6, 6, -1]) cube([2, 6, 4]); } translate([2, 7, -1]) cube([5, 6, 6]); }"
        " translate([4, 2, 5]) cube([3, 1, 3]); } translate([2, -1, -2]) cube([2, 6, 6]); }";
    const Manifold o = solid("offset(delta=0.5, chamfer=true) " + P);
    EXPECT_EQ(o.Decompose().size(), 1u);
    EXPECT_EQ(o.Genus(), 1);
    EXPECT_NEAR(o.Volume(), 818.75, 1e-6 * 818.75);
}

TEST(Offset3D, SplitEdgesGiveTheSameOffset) {
    // A 10-cube whose faces are each a 2x2 grid: every edge is two triangle
    // edges and every face eight triangles. Its offset is the plain cube's.
    // (The halves of a split edge once got a wedge each, meeting face to face;
    // on t41 seed 18's refine(2) that left a zero-width crack, genus 1, that
    // cost 0.27 of volume. This cube came out right even then: it guards the
    // one-wedge-per-straight-edge path, it does not reproduce that crack.)
    const std::string grid =
    "polyhedron([[0,0,0],[0,0,5],[0,0,10],[0,5,0],[0,5,5],[0,5,10],[0,10,0],[0,10,5],[0,10,10],[5,0,0"
    "],[5,0,5],[5,0,10],[5,5,0],[5,5,10],[5,10,0],[5,10,5],[5,10,10],[10,0,0],[10,0,5],[10,0,10],[10,"
    "5,0],[10,5,5],[10,5,10],[10,10,0],[10,10,5],[10,10,10]], [[0,3,4],[0,4,1],[1,4,5],[1,5,2],[3,6,7"
    "],[3,7,4],[4,7,8],[4,8,5],[18,21,20],[18,20,17],[19,22,21],[19,21,18],[21,24,23],[21,23,20],[22,"
    "25,24],[22,24,21],[1,10,9],[1,9,0],[2,11,10],[2,10,1],[10,18,17],[10,17,9],[11,19,18],[11,18,10]"
    ",[6,14,15],[6,15,7],[7,15,16],[7,16,8],[14,23,24],[14,24,15],[15,24,25],[15,25,16],[0,9,12],[0,1"
    "2,3],[3,12,14],[3,14,6],[9,17,20],[9,20,12],[12,20,23],[12,23,14],[5,13,11],[5,11,2],[8,16,13],["
    "8,13,5],[13,22,19],[13,19,11],[16,25,22],[16,22,13]]);";
    ASSERT_NEAR(vol(grid), 1000, 1e-9);
    for (const std::string& mode : {"delta=1", "delta=1, chamfer=true", "delta=-1", "delta=-1, chamfer=true"}) {
        const Manifold a = solid("offset(" + mode + ") cube(10);"), b = solid("offset(" + mode + ") " + grid);
        EXPECT_NEAR(b.Volume(), a.Volume(), 1e-6 * a.Volume()) << mode;
        EXPECT_EQ(b.Genus(), 0) << mode;
        EXPECT_EQ(b.Decompose().size(), 1u) << mode;
    }
}

// A cube(2) of 3x3x3 points, each side four squares, with every coordinate
// moved by up to 2e: what a part made with rotate() or trigonometry is like.
std::string uneven(const std::string& e) {
    return "D=[[1,0,0],[0,1,0],[0,0,1]]; e=" + e + ";"
           "function j(q)=let(k=q.x+8*q.y+32*q.z+103)[k%5-2,floor(k/5)%5-2,floor(k/25)%5-2]*e;"
           "Q=[for(x=[0:1],y=[0:1],z=[0:1],a=[0:2]) let(c=[x,y,z],s=c[a],u=D[(a+1)%3],v=D[(a+2)%3],o=c+s*D[a])"
           "   s==1?[o,o+v,o+u+v,o+u]:[o,o+u,o+u+v,o+v]];"
           "module part() polyhedron([for(x=[0:2],y=[0:2],z=[0:2])[x,y,z]+j([x,y,z])],"
           "                         [for(q=Q)[for(p=q)p.x*9+p.y*3+p.z]]);";
}

TEST(Offset3D, SidesFlatToRoundingKeepTheirSlabs) {
    // Points along a side sort by their rounding, and one that came before a
    // corner took the corner out of the slab: 32.94 at 1e-13.
    for (const char* e : {"1e-15", "1e-13", "1e-11"}) {
        const Manifold grown = solid(uneven(e) + "offset(delta=0.75, chamfer=true) part();");
        EXPECT_NEAR(grown.Volume(), 8 + 18 + 12 * 0.75 * 0.75 + 8 * std::pow(0.75, 3) / 6, 1e-6) << e;
        EXPECT_NEAR(solid(uneven(e) + "offset(delta=-0.5, chamfer=true) part();").Volume(), 1, 1e-6) << e;
    }
}

TEST(Offset3D, SidesFlatToAHairKeepTheirCorners) {
    // A neighbour 1e-9 in front of a side made the corner a saddle, which has
    // no miter: the corner came out cut off, 0.04 short.
    for (const char* e : {"3e-10", "3e-9", "3e-8"})
        EXPECT_NEAR(vol(uneven(e) + "offset(delta=0.5) part();"), 27, 1e-5) << e;
}

TEST(Offset3D, AHairlineStepIsNotAFaceOfItsOwn) {
    // Steps of 1e-13 to 1e-8 along an edge: too narrow to have a normal, and
    // the miter on what rounding made of it reached 1e10.
    EXPECT_NEAR(vol("offset(delta=0.5) difference() { cube([2,3,4]);"
                    " translate([2e-11,0,1.5]) rotate(15) translate([-9,-20,0]) cube([9,40,5.5]);"
                    " translate([2,0,0]) mirror([1,0,0]) translate([1e-08,0,3.5]) rotate(70)"
                    " translate([-9,-20,0]) cube([9,40,3.5]); }"),
                3 * 4 * 5, 1e-4);
    for (const char* h : {"1e-13", "2e-12", "3e-11", "4e-10"})
        EXPECT_NEAR(vol(std::string("h=") + h + "; offset(delta=0.5) union() { cube([2,3,4]);"
                        " translate([1.5,h,-h]) cube([1.5,3,4]); translate([2.5,-2*h,3*h]) cube([1.5,3,4]); }"),
                    5 * 4 * 5, 1e-4) << h;
}

TEST(Offset3D, AHairlineStepIsLeftWhereTakingItOutCostsAFeature) {
    // Beside the step a slot, or a sheet, no wider than what has to go with it.
    const std::string step = "cube([2,3,4]); translate([2,1e-10,-1e-10]) cube([1,3,4]);";
    EXPECT_NEAR(vol("offset(delta=0.5) difference() { union() { " + step + " } translate([0.5,0.5,-1]) cube([2e-8,1,9]); }"),
                4 * 4 * 5, 1e-4);
    EXPECT_NEAR(vol("offset(delta=0.5) union() { " + step + " translate([4,0.5,0]) cube([5e-9,1,1]); }"),
                4 * 4 * 5 + 1 * 2 * 2, 1e-4);
}

TEST(Offset3D, ConesAHairApartShrinkAsOne) {
    // Some of the steps between them have an outline without width, and some of
    // the corners planes without a common point.
    const double a = 2 * std::cos(M_PI / 9), in = 3 * a / (a + std::sqrt(a * a + 9));   // apothem, inscribed ball
    for (const char* at : {"[[0,0,0], [1e-14,3e-13,-1e-14], [7e-11,2e-14,-6e-14]]",
                           "[[0,0,0], [-2e-12,3e-11,-1e-11], [-3e-13,6e-13,3e-12]]"})
        EXPECT_NEAR(vol(std::string("offset(delta=-0.1) union() for (p = ") + at +
                        ") translate(p) cylinder(r1=2, r2=0, h=3, $fn=9);"),
                    18 * a * std::sin(M_PI / 9) * std::pow(1 - 0.1 / in, 3), 1e-4) << at;
}

TEST(Offset3D, CavitiesInOneWallAreKept) {
    EXPECT_VOL("offset(delta=0.1) rotate([30,40,20]) difference() { cube(10);"
               " for (p = [[1,1,1],[3,1,1],[1,3,1],[1,1,3]]) translate(p) cube(1); }",
               std::pow(10.2, 3) - 4 * std::pow(0.8, 3));
}

TEST(Offset3D, APartOfAnySizeIsOffsetTheSame) {
    // Below 1e-7 the distance was taken for nothing, whatever it is of the part,
    // and from 1e77 the squares of lengths overflow.
    for (const char* s : {"1e-3", "1e-8", "1e-30", "1e90"})
        for (const std::string& at : {"[0,0,0]", "[5,0,3]"}) {
            const std::string S = std::string("s=") + s + ";";
            const double unit = std::pow(std::stod(s), 3);
            EXPECT_NEAR(vol(S + "offset(delta=s) translate(s*" + at + ") cube(4*s);") / unit, 216, 1e-3) << s;
            EXPECT_NEAR(vol(S + "offset(delta=-s) translate(s*" + at + ") cube(4*s);") / unit, 8, 1e-3) << s;
        }
    // Still nothing: a billionth of the part.
    EXPECT_EQ(vol("offset(delta=1e-9) cube(1);"), 1);
}

TEST(Offset3D, FarFromTheOriginIsTheSame) {
    // The offset runs at the origin: Manifold's union lost 0.35 of this
    // volume at 1e5 from it.
    EXPECT_VOL("offset(delta=1, chamfer=true) translate([1e5, 0, 0]) cube(10);", 1000 + 600 + 60 + 8.0 / 6);
}

TEST(Offset3D, ASolidInsideACavityIsKept) {
    // Each void was taken out after all solids were joined, and with it
    // whatever stood in it.
    const std::string two = "{ difference() { cube(20,center=true); cube(10,center=true); } cube(4,center=true); }";
    EXPECT_VOL("offset(delta=1) " + two, 22 * 22 * 22 - 8 * 8 * 8 + 6 * 6 * 6);
    EXPECT_VOL("offset(delta=-1) " + two, 18 * 18 * 18 - 12 * 12 * 12 + 2 * 2 * 2);
    EXPECT_VOL("offset(r=1) " + two, vol("offset(r=1) difference() { cube(20,center=true); cube(10,center=true); }") +
                                         vol("offset(r=1) cube(4,center=true);"));
    // It grows into the wall round it, and fills the cavity.
    EXPECT_VOL("offset(delta=3.1) " + two, 26.2 * 26.2 * 26.2);
    // Hollow itself, with another solid in it.
    const std::string three = "{ difference() { cube(40,center=true); cube(30,center=true); } "
                              "difference() { cube(20,center=true); cube(10,center=true); } cube(4,center=true); }";
    EXPECT_VOL("offset(delta=1) " + three, 42 * 42 * 42 - 28 * 28 * 28 + 22 * 22 * 22 - 8 * 8 * 8 + 6 * 6 * 6);
    EXPECT_VOL("offset(delta=-1) " + three, 38 * 38 * 38 - 32 * 32 * 32 + 18 * 18 * 18 - 12 * 12 * 12 + 2 * 2 * 2);
}

TEST(Offset3D, FeatureLevel) {
    std::vector<std::string> out;
    evalSrc("echo(supported_feature(\"offset-3d\"));", [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0], "ECHO: 1");
}

TEST(Offset3D, TwoDimensionalOffsetIsUnchanged) {
    // A 2D child still takes Clipper's polygon offset, not the solid one.
    Evaluated e = evalSrc("linear_extrude(1) offset(delta=1) square(10);");
    ASSERT_EQ(e.bodies.size(), 1u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 144, 1e-9);
}

// What Manifold's rounding does to a union only now and then, handed over directly.
TEST(Offset3D, FacetsOfTheDualInAPlaneWithTheOriginAreNoCorners) {
    using offset3d_detail::vec3;
    // A prism of seven sides without a floor: the bottom of its dual is flat, with the origin in it,
    // though a tilted one only but for rounding.
    for (int tilt = 0; tilt < 20; ++tilt) {
        const double s = std::sin(tilt), c = std::cos(tilt);
        const vec3 up{0, -s, c};
        std::vector<vec3> ns{up};
        for (int i = 0; i < 7; ++i) {
            const double x = std::cos(2 * M_PI * i / 7), y = std::sin(2 * M_PI * i / 7);
            ns.push_back({x, y * c, y * s});
        }
        const vec3 at{1, 2, 3};
        const auto corners = offset3d_detail::cornerPoints(at, ns, 2);
        ASSERT_EQ(corners.size(), 7u) << tilt;
        for (const vec3& p : corners) {
            const double z = manifold::la::dot(p - at, up);
            EXPECT_NEAR(z, 2, 1e-9);
            EXPECT_NEAR(manifold::la::length(p - at - z * up), 2 / std::cos(M_PI / 7), 1e-9);
        }
    }
}

// The same with nothing to round, so on every processor.
TEST(Offset3D, PlanesThatMeetInALineOrNotAtAllMakeNoCorner) {
    using offset3d_detail::cornerPoints;
    using offset3d_detail::vec3;
    const vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    EXPECT_EQ(cornerPoints({0, 0, 0}, {x, -x, y, z}, 1).size(), 2u);
    // Seven and up go by the dual.
    EXPECT_EQ(cornerPoints({0, 0, 0}, {z, x, -x, y, -y, {0.6, 0.8, 0}, {-0.6, 0.8, 0}}, 1).size(), 6u);
}

TEST(Offset3D, APieceTheUnionLostIsAddedAgainThreeTimesAtMost) {
    using offset3d_detail::withAllPieces;
    const std::vector<Manifold> cube{Manifold::Cube({1, 1, 1})};
    int tries = 0;
    const auto second = [&](const Manifold& a, const auto& lost) { return ++tries == 2 ? a + lost[0] : a; };
    EXPECT_EQ(withAllPieces(Manifold(), cube, true, 1e-9, second).Volume(), 1);
    EXPECT_EQ(tries, 2);
    const auto never = [&](const Manifold& a, const auto&) { return ++tries, a; };
    EXPECT_TRUE(withAllPieces(Manifold(), cube, true, 1e-9, never).IsEmpty());
    EXPECT_EQ(tries, 5);
}

TEST(Offset3D, ShellsTheUnionMadeUpAreDropped) {
    using offset3d_detail::cleanShells;
    const auto box = [](double size, double at) {
        return Manifold::Cube({size, size, size}, true).Translate({at, 0, 0});
    };
    const Manifold part = box(10, 0);
    const auto none = [] { return std::vector<Manifold>(); };
    // Grown to 12: a void inside the part itself.
    EXPECT_NEAR(cleanShells(box(12, 0) - box(2, 0), part, none, 1).Volume(), 1728, 1e-9);
    // Shrunk to 8: a void in no piece taken out, and a solid outside the part.
    EXPECT_NEAR(cleanShells(box(8, 0) - box(2, 0), part, none, -1).Volume(), 512, 1e-9);
    EXPECT_NEAR(cleanShells(box(8, 0) + box(2, 20), part, none, -1).Volume(), 512, 1e-9);
    // One that a piece does take out stays.
    EXPECT_NEAR(cleanShells(box(8, 0) - box(2, 0), part, [&] { return std::vector{box(2, 0)}; }, -1).Volume(), 504,
                1e-9);
}

TEST(Offset3D, AHullIsTheOffsetOnlyIfItIsOneSolidThatFits) {
    using offset3d_detail::isConvexOffset;
    using offset3d_detail::vec3;
    const std::vector<vec3> planes{{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
    const std::vector<double> at(6, 1.0);
    const std::vector<vec3> corners{{1, 1, 1}, {-1, -1, -1}};
    const auto fits = [&](const Manifold& h) { return isConvexOffset(h, corners, planes, at, 1e-8); };
    const Manifold cube = Manifold::Cube({2, 2, 2}, true);
    EXPECT_TRUE(fits(cube));
    EXPECT_FALSE(fits(Manifold()));
    EXPECT_FALSE(fits(cube - Manifold::Cube({1, 1, 4}, true)));                  // a hole through it
    EXPECT_FALSE(fits(cube + Manifold::Cube({1, 1, 1}).Translate({5, 0, 0})));   // two solids
    // Two again, whose genus adds up to that of one.
    EXPECT_FALSE(fits(cube - Manifold::Cube({1, 1, 4}, true) + Manifold::Cube({1, 1, 1}).Translate({5, 0, 0})));
    EXPECT_FALSE(fits(Manifold::Cube({1, 1, 1}, true)));                         // short of a corner
    EXPECT_FALSE(fits(Manifold::Cube({2, 2, 3}, true)));                         // past a plane
}
