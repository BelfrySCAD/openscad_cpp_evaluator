// Every feature of the language that no other test runs as a script: the forms of
// an expression, and the parameters of the built-in modules, by name and by
// position. The same tables are in openscad_rs_evaluator's test_language_features.rs.
//
// The values agree with OpenSCAD 2022.08.22 where it has the feature.
#include "openscad_cpp_evaluator/evaluator.hpp"

#include "test_helpers.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

struct Expr {
    const char* code;
    const char* value; // as echo() prints it
};

// clang-format off
const Expr kExpressions[] = {
    // literals
    {R"~(.5)~", R"~(0.5)~"},
    {R"~(5.)~", R"~(5)~"},
    {R"~(0x1F)~", R"~(31)~"},
    {R"~(1e3)~", R"~(1000)~"},
    {R"~(2.5E-1)~", R"~(0.25)~"},
    {R"~([1,2,])~", R"~([1, 2])~"},
    {R"~(let() 7)~", R"~(7)~"},
    {R"~(let(a=1,b=a+1,) b)~", R"~(2)~"},
    {R"~("a\tb")~", R"~("a	b")~"},
    {R"~(len("a\tb\nc\rd"))~", R"~(7)~"},
    {R"~(ord("\r"))~", R"~(13)~"},
    {R"~("say \"hi\"")~", R"~("say "hi"")~"},
    {R"~("back\\slash")~", R"~("back\slash")~"},
    {R"~("\x41")~", R"~("A")~"},
    {R"~("\u00e9")~", R"~("é")~"},
    {R"~("\U01F600")~", R"~("😀")~"},
    // operators
    {R"~([[1,2],[3,4]] + [[10,20],[30,40]])~", R"~([[11, 22], [33, 44]])~"},
    {R"~([[1,2],[3,4]] - [[1,1],[1,1]])~", R"~([[0, 1], [2, 3]])~"},
    {R"~([[1,2],[3,4]] * [[0,1],[1,0]])~", R"~([[2, 1], [4, 3]])~"},
    {R"~([[1,2],[3,4]] * [1,1])~", R"~([3, 7])~"},
    {R"~([1,1] * [[1,2],[3,4]])~", R"~([4, 6])~"},
    {R"~([1,2,3] * [4,5,6])~", R"~(32)~"},
    {R"~(2 * [1,2])~", R"~([2, 4])~"},
    {R"~([1,2] * 2)~", R"~([2, 4])~"},
    {R"~([2,4] / 2)~", R"~([1, 2])~"},
    {R"~(2 / [1,2])~", R"~([2, 1])~"},
    {R"~(-[1,[2]])~", R"~([-1, [-2]])~"},
    {R"~(+3)~", R"~(3)~"},
    {R"~(7 % 4)~", R"~(3)~"},
    {R"~(-7 % 4)~", R"~(-3)~"},
    {R"~(2 ^ 10)~", R"~(1024)~"},
    {R"~(2 ^ 3 ^ 2)~", R"~(512)~"},
    {R"~(-2 ^ 2)~", R"~(-4)~"},
    {R"~(1 + 2 * 3 - 4 / 2)~", R"~(5)~"},
    {R"~((1 + 2) * 3)~", R"~(9)~"},
    {R"~(1 < 2)~", R"~(true)~"},
    {R"~(2 < 1)~", R"~(false)~"},
    {R"~(2 > 1)~", R"~(true)~"},
    {R"~(1 > 1)~", R"~(false)~"},
    {R"~(1 <= 1)~", R"~(true)~"},
    {R"~(2 <= 1)~", R"~(false)~"},
    {R"~(1 >= 1)~", R"~(true)~"},
    {R"~(1 >= 2)~", R"~(false)~"},
    {R"~("a" < "b")~", R"~(true)~"},
    {R"~("b" > "a")~", R"~(true)~"},
    {R"~("b" <= "a")~", R"~(false)~"},
    {R"~("a" >= "a")~", R"~(true)~"},
    {R"~(false < true)~", R"~(true)~"},
    {R"~(1 == 1)~", R"~(true)~"},
    {R"~(1 == "1")~", R"~(false)~"},
    {R"~(1 != 2)~", R"~(true)~"},
    {R"~("a" == "a")~", R"~(true)~"},
    {R"~("a" != "a")~", R"~(false)~"},
    {R"~([1,[2]] == [1,[2]])~", R"~(true)~"},
    {R"~([1,2] != [1,3])~", R"~(true)~"},
    {R"~(undef == undef)~", R"~(true)~"},
    {R"~(true == true)~", R"~(true)~"},
    {R"~(true != false)~", R"~(true)~"},
    {R"~([0:2] == [0:1:2])~", R"~(true)~"},
    {R"~([0:2] != [0:3])~", R"~(true)~"},
    {R"~(true && false)~", R"~(false)~"},
    {R"~(true && true)~", R"~(true)~"},
    {R"~(false || true)~", R"~(true)~"},
    {R"~(false || false)~", R"~(false)~"},
    {R"~(!true)~", R"~(false)~"},
    {R"~(!0)~", R"~(true)~"},
    {R"~(!"")~", R"~(true)~"},
    {R"~(![])~", R"~(true)~"},
    {R"~(6 & 3)~", R"~(2)~"},
    {R"~(6 | 3)~", R"~(7)~"},
    {R"~(~5)~", R"~(-6)~"},
    {R"~(1 << 4)~", R"~(16)~"},
    {R"~(256 >> 4)~", R"~(16)~"},
    {R"~(true ? "yes" : "no")~", R"~("yes")~"},
    {R"~(false ? 1 : true ? 2 : 3)~", R"~(2)~"},
    // indexing
    {R"~([10,20,30][1])~", R"~(20)~"},
    {R"~("hello"[1])~", R"~("e")~"},
    {R"~([0:5:20][1])~", R"~(5)~"},
    {R"~([7,8,9].x)~", R"~(7)~"},
    {R"~([7,8,9].y)~", R"~(8)~"},
    {R"~([7,8,9].z)~", R"~(9)~"},
    {R"~([7,8,9][5])~", R"~(undef)~"},
    // comprehensions
    {R"~([for (c = "abc") c])~", R"~(["a", "b", "c"])~"},
    {R"~([for (i = [0:2]) i * i])~", R"~([0, 1, 4])~"},
    {R"~([for (i = [5:-2:0]) i])~", R"~([5, 3, 1])~"},
    {R"~([for (i = [1,2], j = [10,20]) i + j])~", R"~([11, 21, 12, 22])~"},
    {R"~([for (i = 0, j = 1; i < 3; i = i + 1, j = j * 2) j])~", R"~([1, 2, 4])~"},
    {R"~([for (i = [0:4]) if (i % 2 == 0) i])~", R"~([0, 2, 4])~"},
    {R"~([for (i = [0:2]) if (i == 1) "one" else i])~", R"~([0, "one", 2])~"},
    {R"~([for (i = [0:2]) let (k = i * 10) k])~", R"~([0, 10, 20])~"},
    {R"~([each [1,2], each [3:4], 5])~", R"~([1, 2, 3, 4, 5])~"},
    {R"~([for (i = [0:1]) each [i, i]])~", R"~([0, 0, 1, 1])~"},
    // functions
    {R"~((function (x, y = 2) x * y)(5))~", R"~(10)~"},
    {R"~(let (f = function (n) n <= 1 ? 1 : n * f(n - 1)) f(5))~", R"~(120)~"},
    // constants
    {R"~(PI)~", R"~(3.14159)~"},
    {R"~(undef)~", R"~(undef)~"},
    {R"~(1/0)~", R"~(inf)~"},
    {R"~(-1/0)~", R"~(-inf)~"},
    {R"~(0/0)~", R"~(nan)~"},
    {R"~([])~", R"~([])~"},
    {R"~("")~", R"~("")~"},
    // types
    {R"~(is_string("a"))~", R"~(true)~"},
    {R"~(is_string(1))~", R"~(false)~"},
    {R"~(is_bool(false))~", R"~(true)~"},
    {R"~(is_bool(0))~", R"~(false)~"},
    {R"~(is_num(1))~", R"~(true)~"},
    {R"~(is_num("1"))~", R"~(false)~"},
    {R"~(is_undef(undef))~", R"~(true)~"},
    {R"~(is_undef(0))~", R"~(false)~"},
    {R"~(is_list([]))~", R"~(true)~"},
    {R"~(is_list("ab"))~", R"~(false)~"},
    {R"~(is_function(function (x) x))~", R"~(true)~"},
    {R"~(is_function(1))~", R"~(false)~"},
    // mathematics
    {R"~(abs(-3))~", R"~(3)~"},
    {R"~(sign(-2))~", R"~(-1)~"},
    {R"~(sign(0))~", R"~(0)~"},
    {R"~(ceil(1.2))~", R"~(2)~"},
    {R"~(floor(-1.2))~", R"~(-2)~"},
    {R"~(round(2.5))~", R"~(3)~"},
    {R"~(round(-2.5))~", R"~(-3)~"},
    {R"~(sqrt(16))~", R"~(4)~"},
    {R"~(ln(1))~", R"~(0)~"},
    {R"~(log(1000))~", R"~(3)~"},
    {R"~(exp(0))~", R"~(1)~"},
    {R"~(sin(30))~", R"~(0.5)~"},
    {R"~(cos(60))~", R"~(0.5)~"},
    {R"~(tan(45))~", R"~(1)~"},
    {R"~(asin(1))~", R"~(90)~"},
    {R"~(acos(0))~", R"~(90)~"},
    {R"~(atan(1))~", R"~(45)~"},
    {R"~(atan2(1, -1))~", R"~(135)~"},
    {R"~(max(1, 5, 3))~", R"~(5)~"},
    {R"~(max([4, 9]))~", R"~(9)~"},
    {R"~(min(1, 5, 3))~", R"~(1)~"},
    {R"~(min([4, 9]))~", R"~(4)~"},
    {R"~(pow(2, 8))~", R"~(256)~"},
    {R"~(norm([3, 4]))~", R"~(5)~"},
    {R"~(cross([1,0,0], [0,1,0]))~", R"~([0, 0, 1])~"},
    {R"~(cross([1,2], [3,4]))~", R"~(-2)~"},
    // lists and strings
    {R"~(concat([1], 2, [3,[4]]))~", R"~([1, 2, 3, [4]])~"},
    {R"~(len([1,2,3]))~", R"~(3)~"},
    {R"~(len("héllo"))~", R"~(5)~"},
    {R"~(str("a", 1, [true, "b"], undef))~", R"~("a1[true, "b"]undef")~"},
    {R"~(chr(65))~", R"~("A")~"},
    {R"~(chr([72, 105]))~", R"~("Hi")~"},
    {R"~(chr([48:50]))~", R"~("012")~"},
    {R"~(ord("A"))~", R"~(65)~"},
    {R"~(search("b", "abcb"))~", R"~([1])~"},
    {R"~(search("ab", "abcb", 0))~", R"~([[0], [1, 3]])~"},
    {R"~(search(2, [1, 2, 3]))~", R"~([1])~"},
    {R"~(search("b", [["a", 1], ["b", 2]]))~", R"~([1])~"},
    {R"~(lookup(1.5, [[1, 10], [2, 20]]))~", R"~(15)~"},
    {R"~(lookup(9, [[1, 10], [2, 20]]))~", R"~(20)~"},
    {R"~(len(rands(0, 1, 4)))~", R"~(4)~"},
    {R"~(rands(1, 5, 3, 42) == rands(1, 5, 3, 42))~", R"~(true)~"},
    {R"~(len(version()))~", R"~(3)~"},
    {R"~(version_num() > 20210000)~", R"~(true)~"},
    {R"~(is_num(version()[0]))~", R"~(true)~"},
    // special variables
    {R"~($fn)~", R"~(0)~"},
    {R"~($fa)~", R"~(12)~"},
    {R"~($fs)~", R"~(2)~"},
    {R"~($t)~", R"~(0)~"},
    {R"~($preview)~", R"~(false)~"},
};

struct Shape {
    const char* script;
    double volume;
    double lo[3], hi[3];
};

const Shape kShapes[] = {
    {R"~(scale(v=[1,2,3]) cube(1);)~", 6, {0,0,0}, {1,2,3}},
    {R"~(mirror(v=[1,0,0]) cube([1,2,3]);)~", 6, {-1,0,0}, {0,2,3}},
    {R"~(multmatrix(m=[[1,0,0,5],[0,1,0,0],[0,0,1,0]]) cube(1);)~", 1, {5,0,0}, {6,1,1}},
    {R"~(resize(newsize=[3,4,5]) cube(1);)~", 60, {0,0,0}, {3,4,5}},
    {R"~(resize([2,0,0], true, 4) cube(1);)~", 8, {0,0,0}, {2,2,2}},
    {R"~(cube([2,4,6], true);)~", 48, {-1,-2,-3}, {1,2,3}},
    {R"~(polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[0,1,2],[0,3,1],[1,3,2],[0,2,3]], 3);)~", 0.16667, {0,0,0}, {1,1,1}},
    {R"~(render(convexity=2) cube(1);)~", 1, {0,0,0}, {1,1,1}},
    {R"~(render(2) cube(1);)~", 1, {0,0,0}, {1,1,1}},
    {R"~(minkowski(3) { cube(1); cube(2); })~", 27, {0,0,0}, {3,3,3}},
    {R"~(linear_extrude(1) circle(d=6, $fn=4);)~", 18, {-3,-3,0}, {3,3,1}},
    {R"~(linear_extrude(1) square([2,4], true);)~", 8, {-1,-2,0}, {1,2,1}},
    {R"~(linear_extrude(1) polygon([[0,0],[4,0],[0,4]], [[0,1,2]], 3);)~", 8, {0,0,0}, {4,4,1}},
    {R"~(linear_extrude(4, [0,0,1], 1, false, 90, 4, 8) square(2);)~", 16.615, {0,-2,0}, {2.828,2,4}},
    {R"~(linear_extrude(4, twist=90, slices=4) square(2);)~", 17.635, {0,-2,0}, {2.828,2,4}},
    {R"~(linear_extrude(1) projection(true) translate([0,0,1]) cylinder(h=4, r1=4, r2=0, center=true, $fn=4);)~", 18, {-3,-3,0}, {3,3,1}},
    {R"~(rotate_extrude(angle=-90, $fn=8) translate([2,0]) square(1);)~", 3.536, {0,-3,0}, {3,0,1}},
    {R"~(roof("straight") square(4);)~", 10.667, {0,0,0}, {4,4,2}},
    {R"~(roof(method="voronoi", convexity=2) square(4);)~", 10.667, {0,0,0}, {4,4,2}},
    {R"~(simplify(tolerance=1) linear_extrude(10) polygon([[0,0],[5,-0.5],[10,0],[10,10],[0,10]]);)~", 1000, {0,0,0}, {10,10,10}},
    {R"~(alpha_wrap(alpha=2, offset=0.1) cube(4);)~", 71.584, {-0.1,-0.1,-0.1}, {4.1,4.1,4.1}},
    {R"~(export_as(name="part") cube(2);)~", 8, {0,0,0}, {2,2,2}},
    {R"~(levelset(field=function(x,y,z) norm([x,y,z]), bounds=[[-3,-3,-3],[3,3,3]], isovalue=2, invert=false, edge=0.5);)~", 32.292, {-2,-2,-2}, {2,2,2}},
    {R"~(levelset(function(x,y,z) norm([x,y,z]), [[-3,-3,-3],[3,3,3]], 2, true, 0.5);)~", 183.709, {-3,-3,-3}, {3,3,3}},
    {R"~(linear_extrude(1) text(text="Hi", size=10, language="en", script="latin", direction="ltr");)~", 40.743, {1.14,0,0}, {12.18,10.06,1}},
    {R"~(linear_extrude(1) text("Hi", 10, direction="rtl");)~", 40.743, {0.93,0,0}, {11.98,10.06,1}},
    {R"~(linear_extrude(1) text("Hi", 10, direction="ttb");)~", 40.743, {-3.87,-24.58,0}, {3.89,-1.74,1}},
    {R"~(linear_extrude(1) text("Hi", 10, direction="btt");)~", 40.743, {-3.87,-24.33,0}, {3.89,-1.49,1}},
    {R"~(linear_extrude(1) text("Hi", 10, valign="top");)~", 40.743, {1.14,-10.07,0}, {12.18,0,1}},
    {R"~(linear_extrude(1) text("Hi", 10, valign="center", halign="center");)~", 40.743, {-5.42,-5.03,0}, {5.62,5.03,1}},
    {R"~(linear_extrude(1) text("Hg", 10, valign="bottom", halign="right");)~", 61.299, {-16.62,0,0}, {-0.9,12.44,1}},
    {R"~(linear_extrude(1) text("Hg", 10, valign="baseline", halign="left");)~", 61.299, {1.14,-2.88,0}, {16.86,9.56,1}},
    {R"~(module m() children([0:1]); m() { cube(1); translate([2,0,0]) cube(1); translate([9,0,0]) cube(1); })~", 2, {0,0,0}, {3,1,1}},
    {R"~(for (c = "ab") translate([ord(c),0,0]) cube(1);)~", 2, {97,0,0}, {99,1,1}},
    {R"~({ { cube(1); } translate([2,0,0]) cube(1); })~", 2, {0,0,0}, {3,1,1}},
    {R"~(x = 2; if (x == 1) cube(1); else if (x == 2) cube(2); else cube(3);)~", 8, {0,0,0}, {2,2,2}},
    {R"~($q = 2; module m() cube($q); m($q = 3);)~", 27, {0,0,0}, {3,3,3}},
    {R"~(/* one */ cube(2,); // two)~", 8, {0,0,0}, {2,2,2}},
};

// These read the files that writeFiles() makes.
const Shape kFileShapes[] = {
    {R"~(surface("t.dat", true, 3);)~", 7, {-1,-0.5,0}, {1,0.5,6}},
    {R"~(surface(file="t.txt", convexity=3);)~", 7, {0,0,0}, {2,1,6}},
    {R"~(surface("p.bmp");)~", 102.196, {0,0,-1}, {2,1,100}},
    {R"~(surface("p.gif");)~", 102.196, {0,0,-1}, {2,1,100}},
    {R"~(surface("p.jpg");)~", 1, {0,0,49.2}, {1,1,50.2}},
    {R"~(surface("p.jpeg");)~", 1, {0,0,49.2}, {1,1,50.2}},
    {R"~(import(file="c.off", convexity=3);)~", 0.16667, {0,0,0}, {1,1,1}},
    {R"~(linear_extrude(1) import("d.svg", undef, 2);)~", 8, {1,7,0}, {5,9,1}},
    {R"~(linear_extrude(1) import("d.svg", width=20, height=10);)~", 8, {1,7,0}, {5,9,1}},
    {R"~(linear_extrude(1) import(file="l.dxf");)~", 18, {1,1,0}, {14,14,1}},
    {R"~(linear_extrude(1) import("l.dxf", "a");)~", 2, {1,1,0}, {3,2,1}},
    {R"~(linear_extrude(1) import("l.dxf", "a", 1, [1,1], 2);)~", 8, {0,0,0}, {4,2,1}},
};
// clang-format on

// Runs one row; a warning is a failure too.
void check(const Shape& s, const std::string& script) {
    SCOPED_TRACE(s.script);
    std::vector<std::string> log;
    Evaluated e = evalSrc(script, [&](const std::string& m) { log.push_back(m); });
    EXPECT_FALSE(anyContains(log, "WARNING")) << log.front();
    double volume = 0;
    manifold::Box box;
    for (const ColoredBody& b : e.bodies) {
        ASSERT_TRUE(b.body.has_value());
        volume += b.body->Volume();
        box = box.Union(b.body->BoundingBox());
    }
    EXPECT_NEAR(volume, s.volume, 0.01 * s.volume);
    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(box.min[i], s.lo[i], 0.02) << "min " << i;
        EXPECT_NEAR(box.max[i], s.hi[i], 0.02) << "max " << i;
    }
}

std::string bytes(const std::string& hex) {
    std::string out;
    for (size_t i = 0; i < hex.size(); i += 2) out.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    return out;
}

std::string dxfBox(const std::string& layer, double x0, double y0, double x1, double y1) {
    const double p[5][2] = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}, {x0, y0}};
    std::ostringstream s;
    for (int i = 0; i < 4; ++i)
        s << "0\nLINE\n8\n" << layer << "\n10\n" << p[i][0] << "\n20\n" << p[i][1] << "\n11\n" << p[i + 1][0]
          << "\n21\n" << p[i + 1][1] << "\n";
    return s.str();
}

void writeFiles(const std::filesystem::path& dir) {
    const auto write = [&](const char* name, const std::string& content) {
        std::ofstream(dir / name, std::ios::binary) << content;
    };
    write("t.dat", "1 2 3\n4 5 6\n");
    write("t.txt", "1 2 3\n4 5 6\n");
    // Black, grey, white; twice.
    write("p.bmp", bytes(
        "424d4e0000000000000036000000280000000300000002000000010018000000000018000000000000000000000000000000"
        "00000000000000808080ffffff000000000000808080ffffff000000"
    ));
    write("p.gif", bytes(
        "47494638376103000200810000000000808080ffffff0000002c00000000030002000008080001041020504040003b"
    ));
    // 2x2, all of it grey 128.
    const std::string jpeg = bytes(
        "ffd8ffe000104a46494600010100000100010000ffdb0043000302020302020303030304030304050805050404050a070706"
        "080c0a0c0c0b0a0b0b0d0e12100d0e110e0b0b1016101113141515150c0f171816141812141514ffc0000b08000200020101"
        "1100ffc4001f0000010501010101010100000000000000000102030405060708090a0bffc400b51000020103030204030505"
        "04040000017d01020300041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a"
        "25262728292a3435363738393a434445464748494a535455565758595a636465666768696a737475767778797a8384858687"
        "88898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9bac2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2"
        "e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9faffda0008010100003f002bffd9"
    );
    write("p.jpg", jpeg);
    write("p.jpeg", jpeg);
    write("c.off", "OFF\n4 4 0\n0 0 0\n1 0 0\n0 1 0\n0 0 1\n3 0 2 1\n3 0 1 3\n3 1 2 3\n3 0 3 2\n");
    write("d.svg", "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"10mm\" height=\"10mm\" viewBox=\"0 0 10 10\">"
                   "<rect x=\"1\" y=\"1\" width=\"4\" height=\"2\"/></svg>");
    write("l.dxf", "0\nSECTION\n2\nENTITIES\n" + dxfBox("a", 1, 1, 3, 2) + dxfBox("b", 10, 10, 14, 14) +
                       "0\nENDSEC\n0\nEOF\n");
}

} // namespace

TEST(LanguageFeatures, Expressions) {
    for (const Expr& x : kExpressions) {
        std::vector<std::string> log;
        evalSrc(std::string("echo(") + x.code + ");", [&](const std::string& m) { log.push_back(m); });
        ASSERT_FALSE(log.empty()) << x.code;
        EXPECT_EQ(log.back(), std::string("ECHO: ") + x.value) << x.code;
    }
}

TEST(LanguageFeatures, ModulesAndTheirParameters) {
    for (const Shape& s : kShapes) check(s, s.script);
}

TEST(LanguageFeatures, FilesAndTheirParameters) {
    const std::filesystem::path dir = tempPath("files");
    std::filesystem::create_directories(dir);
    writeFiles(dir);
    for (const Shape& s : kFileShapes) {
        // Each script names one file, in the first quotes.
        std::string script = s.script;
        script.insert(script.find('"') + 1, dir.generic_string() + "/");
        check(s, script);
    }
    std::filesystem::remove_all(dir);
}

TEST(LanguageFeatures, ColorByName) {
    Evaluated e = evalSrc("color(c=\"red\", alpha=0.5) cube(1);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].color.has_value());
    EXPECT_EQ(*e.bodies[0].color, (std::array<float, 4>{1.0f, 0.0f, 0.0f, 0.5f}));
}

TEST(LanguageFeatures, ViewportVariablesCanBeRead) {
    std::vector<std::string> log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    auto ast = parseSrc("echo($vpr, $vpt, $vpd, $vpf);");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx,
                {{"$vpr", Value{makeList({Value{55.0}, Value{0.0}, Value{25.0}})}},
                 {"$vpt", Value{makeList({Value{1.0}, Value{2.0}, Value{3.0}})}},
                 {"$vpd", Value{140.0}},
                 {"$vpf", Value{22.5}}});
    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0], "ECHO: [55, 0, 25], [1, 2, 3], 140, 22.5");
}

// The host names the exported file after it, so it only has to reach the host.
TEST(LanguageFeatures, ExportNameReachesTheHost) {
    Evaluator ev;
    auto ast = parseSrc("$export_name = \"lid\"; cube(1);");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    EXPECT_TRUE(ctx.dynExplicit->count("$export_name") > 0);
    EXPECT_EQ(std::get<SharedString>(ctx.dyn->at("$export_name")).str(), "lid");
}
