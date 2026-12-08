// Branch-coverage tests for the language core: builtin functions, values,
// the compiler/VM, user calls, the debugger and the profiler. Every expected
// echo/warning text below was checked against OpenSCAD 2026.11-RC1 unless a
// comment says the behaviour is ours alone.

#include "openscad_cpp_evaluator/evaluator.hpp"

#include "test_helpers.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <string>
#include <vector>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

// Every ECHO/WARNING line the script prints, with the " in file ..." tail
// cut off so the expectations read like the script's own output.
std::vector<std::string> run(const std::string& code) {
    std::vector<std::string> log;
    evalSrc(code, [&](const std::string& m) {
        const size_t at = m.find(" in file ");
        log.push_back(at == std::string::npos ? m : m.substr(0, at));
    });
    return log;
}

} // namespace

// -- builtin functions: argument checks and edge values -------------------

TEST(BcovFunctionBuiltins, MinMaxRejectBoolsEmptiesAndMixedArguments) {
    EXPECT_EQ(run("echo(max(true), min([1,true]), max([]), max(5), min(\"a\"), max(1,true), min(1,[2]), max());"),
              (std::vector<std::string>{
                  "WARNING: max() parameter could not be converted: argument 0: expected number, found bool (true)",
                  "WARNING: min() parameter could not be converted: vector element 1: expected number, found bool (true)",
                  "WARNING: max() number of parameters does not match: expected at least 1 vector element, found 0",
                  "WARNING: min() parameter could not be converted: argument 0: expected number, found string (\"a\")",
                  "WARNING: max() parameter could not be converted: argument 1: expected number, found bool (true)",
                  "WARNING: min() parameter could not be converted: argument 1: expected number, found vector ([2])",
                  "WARNING: max() number of parameters does not match: expected at least 1, found 0",
                  "ECHO: undef, undef, undef, 5, undef, undef, undef, undef",
              }));
}

TEST(BcovFunctionBuiltins, PowTanAndInverseTrigEdgeValues) {
    EXPECT_EQ(run("echo(pow(-8, 1/3), pow(0,-1), pow(-2, 2));"
                  "echo(tan(-30), tan(60), tan(-90), tan(180+30), tan(1e300), tan(120), tan(0), tan(-45));"
                  "echo(tan(30), tan(-60), tan(210), tan(-120));"
                  "echo(asin(0.5), acos(0.5), atan2(1,1), atan2(1,0.0001));"
                  "echo(sign(-2), sign(0/0), ceil(0/0), floor(1/0), floor(0/0), ln(-1), exp(1), exp(0));"),
              (std::vector<std::string>{
                  "ECHO: nan, inf, 4",
                  "ECHO: -0.57735, 1.73205, -inf, 0.57735, nan, -1.73205, 0, -1",
                  "ECHO: 0.57735, -1.73205, 0.57735, 1.73205",
                  "ECHO: 30, 60, 45, 89.9943",
                  "ECHO: -1, 0, nan, inf, nan, nan, 2.71828, 1",
              }));
}

TEST(BcovFunctionBuiltins, OrdChrAndUtf8Decoding) {
    EXPECT_EQ(run("echo(ord(\"é\"), ord(\"€\"), ord(\"\U0001F600\"), ord(\"\"), ord(5));"
                  "echo(chr(0), chr(-1), chr(1e9), chr(55296), chr([65,[66]]), chr([65:67]), chr(\"x\"), chr(65.7));"
                  "echo(chr([0:0]), chr(-5,66));"),
              (std::vector<std::string>{
                  "WARNING: ord() parameter could not be converted: argument 0: expected string, found number (5)",
                  "ECHO: 233, 8364, 128512, undef, undef",
                  "ECHO: \"\", \"\", \"\", \"\", \"AB\", \"ABC\", \"\", \"A\"",
                  "ECHO: \"\", \"B\"",
              }));
}

TEST(BcovFunctionBuiltins, RandsSeedsFromNonFiniteAndNegativeNumbers) {
    // Same seed, same sequence -- including the seeds that need special
    // hashing (infinities, negatives, NaN).
    EXPECT_EQ(run("echo(rands(0,1,1,1/0)[0] == rands(0,1,1,1/0)[0], rands(0,1,1,-1/0)[0] == rands(0,1,1,-1/0)[0],"
                  " rands(0,1,1,-5.5)[0] == rands(0,1,1,-5.5)[0], rands(0,1,1,1/0)[0] != rands(0,1,1,-1/0)[0],"
                  " len(rands(0,1,2,0/0)));"),
              (std::vector<std::string>{"ECHO: true, true, true, true, 2"}));
}

TEST(BcovFunctionBuiltins, SearchCountsColumnsAndNamedArguments) {
    EXPECT_EQ(
        run("echo(search(\"a\", \"banana\", 0), search(\"a\",\"banana\",2), search(\"x\",[\"xa\",\"b\"]),"
            " search([1,2],[[1,\"a\"],[2,\"b\"],[1,\"c\"]], 0), search(3, [[1],[2],\"x\"]), search(\"q\", \"abc\"),"
            " search([], [1]), search(1,[1,2],-1), search(1,[1,1,1],1e19));"
            "echo(search(\"ab\", [\"a\",\"b\",[1]], 1), search(\"z\", [[\"a\",1]], 1, 1), search(1,[[0,1],[1,2]],0,1),"
            " search(5, undef));"
            "echo(search(match_value=\"a\", string_or_vector=\"abca\", num_returns_per_match=0),"
            " search(\"a\",\"abca\",index_col_num=0), search(\"a\",\"abca\",\"x\"), search(\"a\",\"abca\",0/0));"),
        (std::vector<std::string>{
            "WARNING: Invalid entry in search vector at index 0, required number of values in the entry: 1. "
            "Invalid entry: \"xa\"",
            "ECHO: [[1, 3, 5]], [[1, 3]], [], [[0, 2], [1]], [], [], [], [0], [0, 1, 2]",
            "WARNING: Invalid entry in search vector at index 0, required number of values in the entry: 1. "
            "Invalid entry: \"a\"",
            "ECHO: [], [], [0], []",
            "ECHO: [[0, 3]], [[0, 3]], [[0, 3]], [[0, 3]]",
        }));
}

TEST(BcovFunctionBuiltins, LookupAndCrossRejectBadTables) {
    EXPECT_EQ(run("echo(lookup(1.5, [[2,20],[1,10],[3,30]]), lookup(0, [[1,10],[2,20]]), lookup(5, [[1,10],[2,20]]),"
                  " lookup(1, []), lookup(1, [[1,2,3]]), lookup(1, [1]), lookup(2, [[1,\"a\"],[3,30]]),"
                  " lookup(2, [[1,10],[2,15],[2,25],[3,30]]), lookup(1,[[1,2],[2]]));"
                  "echo(cross([1,2],[3,4]), cross([1,\"a\",3],[1,2,3]), cross([1,0/0,3],[1,2,3]),"
                  " cross([1,2,3],[1,1/0,3]), cross([1,2],[1,2,3]), cross([1/0,0,0],[0,1,0]));"),
              (std::vector<std::string>{
                  "ECHO: 15, 10, 20, undef, undef, undef, undef, 15, 2",
                  "WARNING: Invalid value in parameter vector for cross()",
                  "WARNING: Invalid value (NaN) in parameter vector for cross()",
                  "WARNING: Invalid value (INF) in parameter vector for cross()",
                  "WARNING: Invalid vector size of parameter for cross()",
                  "WARNING: Invalid value (INF) in parameter vector for cross()",
                  "ECHO: -2, undef, undef, undef, undef, undef",
              }));
}

TEST(BcovFunctionBuiltins, ConcatLenTypeTestsAndHasKey) {
    EXPECT_EQ(run("echo(concat([1],[2,3,4]), concat(1,[2,3]), concat([1,2,3],[4]), concat([1],2,[3]), concat(),"
                  " concat(\"a\",\"b\"), concat(1,2));"
                  "echo(len([1,2]), len(object(a=1)), len(undef), len(5));"
                  "echo(is_num(0/0), is_list(undef), is_function(undef), is_function(function(x) x),"
                  " is_object(5), is_object(object()));"
                  "echo(has_key(5, \"a\"), has_key(object(a=1), 5), has_key(object(a=1), \"a\"));"
                  "echo(str(1/0), str(-1/0), str(0/0), str(1e21), str(1e-7), str(-0));"),
              (std::vector<std::string>{
                  "ECHO: [1, 2, 3, 4], [1, 2, 3], [1, 2, 3, 4], [1, 2, 3], [], [\"a\", \"b\"], [1, 2]",
                  "WARNING: len() parameter could not be converted: argument 0: expected string, found undefined (undef)",
                  "WARNING: len() parameter could not be converted: argument 0: expected string, found number (5)",
                  "ECHO: 2, 1, undef, undef",
                  "ECHO: false, false, false, true, false, true",
                  "WARNING: has_key() parameter could not be converted: argument 0: expected object, found number (5)",
                  "WARNING: has_key() parameter could not be converted: argument 1: expected string, found number (5)",
                  "ECHO: undef, undef, true",
                  "ECHO: \"inf\", \"-inf\", \"nan\", \"1e+21\", \"1e-7\", \"0\"",
              }));
}

TEST(BcovFunctionBuiltins, IsModuleIsOursAlone) {
    // is_module() is not in OpenSCAD (RC1 warns "Ignoring unknown function").
    EXPECT_EQ(run("m = module(x) { cube(x); }; f = function(x) x; echo(is_module(undef), is_module(f), is_module(m), is_function(m));"),
              (std::vector<std::string>{"ECHO: false, false, true, false"}));
}

TEST(BcovFunctionBuiltins, ObjectRejectsBadUnnamedArguments) {
    EXPECT_EQ(run("echo(object(5), object([1]), object([[1,2]]), object(object(a=1), [[\"b\",2]]));"),
              (std::vector<std::string>{
                  "WARNING: object(Argument 0 <number>) An unnamed argument must be either <object> or <list>, it is "
                  "<number>. ",
                  "WARNING: object( Argument 0 [Element 0 <number>] ) Entry type is not a list, it is <number>. In an "
                  "unnamed list, entries must be [key,value] to set or [key] to delete. The key must be <string>.",
                  "WARNING: object(Argument 0 [Element 0 [<number>,value]]) The key of the entry is not <string> but "
                  "<number>. In an unnamed list, entries must be [key,value] to set or [key] to delete. The key must "
                  "be <string>.",
                  "ECHO: undef, undef, undef, { a : 1, b : 2 }",
              }));
}

TEST(BcovFunctionBuiltins, TypeNamesOfRangesFunctionsAndUndefInWarnings) {
    EXPECT_EQ(run("echo(sin([0:1]), sin(function(x) x), sin(undef));"),
              (std::vector<std::string>{
                  "WARNING: sin() parameter could not be converted: argument 0: expected number, found range ([0 : 1 : 1])",
                  "WARNING: sin() parameter could not be converted: argument 0: expected number, found function "
                  "(function(x) x)",
                  "WARNING: sin() parameter could not be converted: argument 0: expected number, found undefined (undef)",
                  "ECHO: undef, undef, undef",
              }));
}

// -- SVG import: path commands, shapes, page mapping, strokes -------------

namespace {

struct SvgResult {
    double area = -1;
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

// Imports `svg` and returns the area and bounds of what it drew. Areas and
// bounds were read off OpenSCAD RC1's STL of linear_extrude(1) import().
SvgResult importSvg(const std::string& svg) {
    const auto path = tempPath("bcov.svg");
    {
        std::ofstream out(path);
        out << svg;
    }
    Evaluated e = evalSrc("import(\"" + path.generic_string() + "\");");
    std::filesystem::remove(path);
    SvgResult r;
    if (e.bodies.size() != 1 || !e.bodies[0].section) return r;
    const manifold::Rect b = e.bodies[0].section->Bounds();
    return {e.bodies[0].section->Area(), b.min.x, b.min.y, b.max.x, b.max.y};
}

void expectSvg(const SvgResult& r, double area, double x0, double y0, double x1, double y1) {
    EXPECT_NEAR(r.area, area, 1e-3);
    EXPECT_NEAR(r.x0, x0, 1e-3);
    EXPECT_NEAR(r.y0, y0, 1e-3);
    EXPECT_NEAR(r.x1, x1, 1e-3);
    EXPECT_NEAR(r.y1, y1, 1e-3);
}

} // namespace

TEST(BcovSvgImport, RelativeAndSmoothPathCommandsWithPrologAndSingleQuotes) {
    expectSvg(importSvg("<?xml version=\"1.0\"?>\n<!DOCTYPE svg>\n<!-- a comment -->\n"
                        "<svg xmlns=\"http://www.w3.org/2000/svg\" width='30' height='30'>\n"
                        "<path d=\"m 1 1 h 10 v 10 h -10 z m 12 0 l 5 0 l 0 5 l -5 0 z\"/>\n"
                        "<path d=\"M 20 1 q 2 4 4 0 t 4 0 T 32 1 v 3 h -12 z\"/>\n"
                        "<path d=\"M 1 15 c 1 3 3 3 4 0 s 3 -3 4 0 S 12 18 13 15 v 4 h -12 z\"/>\n"
                        "</svg>\n"),
              197.3987, 1.0, -8.417, 32.0, 11.583);
}

TEST(BcovSvgImport, ArcsEllipsesAndRoundedRects) {
    // Large arc with sweep, then a relative small arc against the sweep.
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><path d="M 0 0 A 5 5 0 1 1 10 0 Z"/></svg>)"),
              38.9412, 0, 0, 10, 5);
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><path d="M 20 0 a 5 3 0 0 0 10 0 z"/></svg>)"),
              23.3647, 20, -3, 30, 0);
    // An arc ending where it starts draws nothing.
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><path d="M 60 0 A 5 5 0 0 1 60 0 L 70 0 L 70 10 Z"/></svg>)"),
              50, 60, -10, 70, 0);
    // A zero radius is a straight line, as the SVG spec has it. Deliberately
    // NOT RC1, whose libsvg divides by zero and puts the vertex at the origin
    // (area 200, from x=0).
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><path d="M 40 0 A 0 5 0 0 1 50 10 L 40 10 Z"/></svg>)"),
              50, 40, -10, 50, 0);
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><ellipse cx="5" cy="30" rx="4" ry="2"/></svg>)"),
              25.0295, 1, -32, 9, -28);
    // Rounded rects with only one radius given use it for both.
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><rect x="20" y="25" width="10" height="8" rx="2"/></svg>)"),
              76.5027, 20, -33, 30, -25);
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg"><rect x="40" y="25" width="10" height="8" ry="3"/></svg>)"),
              72.1310, 40, -33, 50, -25);
}

TEST(BcovSvgImport, PageUnitsAspectRatiosAndSingleArgumentTransforms) {
    expectSvg(importSvg(R"svg(<svg xmlns="http://www.w3.org/2000/svg" width="2cm" height="40pt" viewBox="0 0 20 10" preserveAspectRatio="xMinYMax slice">
  <rect x="0" y="0" width="5" height="5"/>
  <g transform="translate(10) scale(2) rotate(30, 1, 1) skewY(10)"><rect width="2" height="2"/></g>
</svg>)svg"),
              81.6406, 0, 6.572, 20.291, 15.144);
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="3pc" height="1in" viewBox="0 0 20 10" preserveAspectRatio="defer none">
  <rect x="0" y="0" width="5" height="5"/>
</svg>)"),
              40.3225, 0, 12.7, 3.175, 25.4);
}

TEST(BcovSvgImport, StrokeJoinsCapsTextContainersAndCharacterReferences) {
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\">\n"
                        "<path d=\"M 0 0 L 10 0 L 10 10\" fill=\"none\" stroke=\"black\" stroke-width=\"2\" "
                        "stroke-linejoin=\"bevel\" stroke-linecap=\"round\"/>\n"
                        "<path d=\"M 20 0 L 30 0 L 30 10\" fill=\"none\" stroke=\"black\" stroke-width=\"2\" "
                        "stroke-linejoin=\"round\" stroke-linecap=\"square\"/>\n"
                        "<text x=\"0\" y=\"0\"><tspan><rect x=\"40\" y=\"0\" width=\"3\" height=\"3\"/></tspan></text>\n"
                        "<rect id=\"&#x41;&#66;\" x='50' y='0' width='4'\n\theight='4'/>\n"
                        "</svg>\n"),
              111.7451, -0.999, -11.0, 54.0, 1.0);
}
// -- values: equality, arithmetic, matrix products, escapes, formatting ---

// Matches RC1 except that RC1 also prints a second, unlocated copy of a
// vector*matrix failure ("Matrix must be rectangular. Problem at row 1").
TEST(BcovValues, OperatorsComparisonsEscapesAndFormatting) {
    EXPECT_EQ(run("echo(object(a=1) == object(a=1,b=2), object(a=1) == [1], object(a=1) == object(b=1), object(a=[1,2]) == object(a=[1,2]));"
                  "f = function(x) x; g = function(x) x;"
                  "echo(f == 5, f == f, f == g, 5 == f);"
                  "echo(true + 1, [1,true] + [1,2], [1,2] - [true,1], \"a\" + 1, 1 + \"a\", [1,2] + \"ab\");"
                  "echo(true * 2, 2 * [true, 1], [1,2]/true, [1,true]/2, 2/[1,true], 3/[0,1], 0/[0], [0,1]/0, [1,\"a\"]*2);"
                  "echo([] * [], [1,2] * [1,2,3], [1,\"a\"] * [1,2], [1,2] * [[1,2],[3,4],[5,6]], [1,2] * [[1,2],[3]], [\"x\",2] * [[1,2],[3,4]], [1,2] * [[1,\"z\"],[3,4]]);"
                  "echo([[1,2],[3,4]] * [1,2,3], [[1,2],[3]] * [1,2], [[1,\"a\"],[3,4]] * [1,2], [[1,2],[3,4]] * [1,\"b\"], [[1,2],5] * [1,2]);"
                  "echo([[1,2],[3,4]] * [[1,2]], [[1,2],[3]] * [[1,2],[3,4]], [[1,2],[3,4]] * [[1,2],[3]], [[\"a\"]] * [[1]], [\"a\"] * [\"b\"]);"
                  "echo(\"\\x41\\x4a\\x4A\\x7F\\x80\", \"\\u00e9\\u00E9\\U01F600\", \"\\q\\u12\", \"\\x0\", \"\\u0000\" == \" \");"
                  "echo(1e15, 1e16, 5e-7, 123456789012, 0.1+0.2, 1/3, -1e-300, 2^60);"
                  "echo(object(a=1), object(), object([\"1a\", 2]), object([\"a b\",2]), object([\"é\",1]), object([\"_x\",1]));"
                  "echo(f, function(x) x+1, len);"
                  "echo([for (x=[0:0:1]) x], [for (x=[1:1/0]) x][0]);"
                  "echo([for (o = object(a=1,b=2)) o], [each object(a=1)], [for (i=undef) i]);"),
              (std::vector<std::string>{
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "ECHO: false, false, false, true",
                  "ECHO: false, true, false, false",
                  "WARNING: undefined operation (bool + number)",
                  "WARNING: undefined operation (string + number)",
                  "WARNING: undefined operation (number + string)",
                  "WARNING: undefined operation (vector + string)",
                  "ECHO: undef, [2, undef], [undef, 1], undef, undef, undef",
                  "WARNING: undefined operation (bool * number)",
                  "WARNING: undefined operation (vector / bool)",
                  "ECHO: undef, [undef, 2], undef, [0.5, undef], [2, undef], [inf, 3], [nan], [nan, inf], [2, undef]",
                  "WARNING: Multiplication is undefined on empty vectors",
                  "WARNING: vector*vector requires matching lengths (2 != 3)",
                  "WARNING: undefined operation (string * number)",
                  "WARNING: vector*matrix requires vector length to match matrix row count (2 != 3)",
                  "WARNING: Matrix must be rectangular. Problem at row 1",
                  "WARNING: undefined vector*vector multiplication where first elements are types string and vector",
                  "WARNING: Matrix must contain only numbers. Problem at row 0, col 1",
                  "ECHO: undef, undef, undef, undef, undef, undef, undef",
                  "WARNING: matrix*vector requires matrix column count to match vector length (2 != 3)",
                  "WARNING: Matrix must be rectangular. Problem at row 1",
                  "WARNING: Matrix must contain only numbers. Problem at row 0, col 1",
                  "WARNING: Vector must contain only numbers. Problem at index 1",
                  "WARNING: Matrix must be rectangular. Problem at row 1",
                  "ECHO: undef, undef, undef, undef, undef",
                  "WARNING: matrix*matrix requires left operand column count to match right operand row count (2 != 1)",
                  "WARNING: matrix*matrix left operand row length does not match right operand row count (1 != 2) at row 1",
                  "WARNING: Matrix must be rectangular. Problem at row 1\n\twhile processing left operand at row 0",
                  "WARNING: Vector must contain only numbers. Problem at index 0\n\twhile processing left operand at row 0",
                  "WARNING: undefined vector*vector multiplication where first elements are types string and string",
                  "ECHO: undef, undef, undef, undef, undef",
                  "ECHO: \"AJJx80\", \"éé😀\", \"qu12\", \"x0\", true",
                  "ECHO: 1e+15, 1e+16, 5e-7, 1.23457e+11, 0.3, 0.333333, -1e-300, 1.15292e+18",
                  "WARNING: object( Argument 0 [Element 0 <string>] ) Entry type is not a list, it is <string>. In an unnamed list, entries must be [key,value] to set or [key] to delete. The key must be <string>.",
                  "WARNING: object( Argument 0 [Element 0 <string>] ) Entry type is not a list, it is <string>. In an unnamed list, entries must be [key,value] to set or [key] to delete. The key must be <string>.",
                  "WARNING: object( Argument 0 [Element 0 <string>] ) Entry type is not a list, it is <string>. In an unnamed list, entries must be [key,value] to set or [key] to delete. The key must be <string>.",
                  "WARNING: object( Argument 0 [Element 0 <string>] ) Entry type is not a list, it is <string>. In an unnamed list, entries must be [key,value] to set or [key] to delete. The key must be <string>.",
                  "ECHO: { a : 1 }, { }, undef, undef, undef, undef",
                  "WARNING: Ignoring unknown variable \"len\"",
                  "ECHO: function(x) x, function(x) (x + 1), undef",
                  "WARNING: Bad range parameter in for statement: too many elements (4294967295)",
                  "WARNING: Bad range parameter in for statement: too many elements (4294967295)",
                  "ECHO: [], undef",
                  "ECHO: [\"a\", \"b\"], [{ a : 1 }], []",
              }));
}

TEST(BcovExprEval, OperatorsIndexingAndMemberAccess) {
    EXPECT_EQ(run("t = true; f = false; l1 = [1,2]; l2 = [1,\"a\"]; l3 = [1,[2]]; s = \"abc\";"
                  "echo(t > f, f < t, t >= t, f <= t, [1,2] < [1,3], [1,2] < [1], [1,2] >= [1,2], [] < [1], [1,[2]] <= [1,[2]]);"
                  "echo(l1 < l1, \"a\" >= \"b\", 1 > \"a\", t <= 1, undef < 1, [0:1] > 1);"
                  "echo(5 | t, t & 1, \"a\" << 1, 1 >> \"b\", 1 << -1, 1 >> 64, 1 << 64, -8 >> 1, ~t, ~5, -\"a\", -[1,[2]], !s);"
                  "echo(5 % t, t ^ 2, 7 % 0, -7 % 3, 2 ^ -1, [1] - 1, 1 - [1], s - 1, t / 2, [1,2]/[1]);"
                  "echo(s[1], s[-1], s[10], s[\"a\"], [0:2:6][0], [0:2:6][1], [0:2:6][2], [0:2:6][3], [0:2:6][\"a\"], object(a=1)[\"a\"], object(a=1)[0], 5[0], l1[-1], l1[\"x\"]);"
                  "echo(l1.x, l1.y, l1.z, l1.w, object(b=3).b, object(b=3).c, t.x, s.x);"
                  "echo(l1 * t, t * l1, \"a\" * 2, [1,2] * undef);"),
              (std::vector<std::string>{
                  "ECHO: true, true, true, true, true, false, true, true, true",
                  "WARNING: undefined operation (number > string)",
                  "WARNING: undefined operation (bool <= number)",
                  "WARNING: undefined operation (undefined < number)",
                  "WARNING: undefined operation (range > number)",
                  "ECHO: false, false, undef, undef, undef, undef",
                  "WARNING: undefined operation (number | bool)",
                  "WARNING: undefined operation (bool & number)",
                  "WARNING: undefined operation (string << number)",
                  "WARNING: undefined operation (number >> string)",
                  "WARNING: negative shift",
                  "WARNING: shift too large",
                  "WARNING: shift too large",
                  "WARNING: undefined operation (~bool)",
                  "WARNING: undefined operation (-string)",
                  "ECHO: undef, undef, undef, undef, undef, undef, undef, -4, undef, -6, undef, [-1, [-2]], false",
                  "WARNING: undefined operation (number % bool)",
                  "WARNING: undefined operation (bool ^ number)",
                  "WARNING: undefined operation (vector - number)",
                  "WARNING: undefined operation (number - vector)",
                  "WARNING: undefined operation (string - number)",
                  "WARNING: undefined operation (bool / number)",
                  "WARNING: undefined operation (vector / vector)",
                  "ECHO: undef, undef, nan, -1, 0.5, undef, undef, undef, undef, undef",
                  "ECHO: \"b\", undef, undef, undef, 0, 2, 6, undef, undef, 1, undef, undef, undef, undef",
                  "ECHO: 1, 2, undef, undef, 3, undef, undef, undef",
                  "WARNING: undefined operation (vector * bool)",
                  "WARNING: undefined operation (bool * vector)",
                  "WARNING: undefined operation (string * number)",
                  "WARNING: undefined operation (vector * undefined)",
                  "ECHO: undef, undef, undef, undef",
              }));
}

// -- import(): centring, repair, hull, and the expression form -------------

namespace {

const char* kClosedCubeOff = "OFF\n8 12 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n1 0 1\n1 1 1\n0 1 1\n"
                             "3 0 2 1\n3 0 3 2\n3 4 5 6\n3 4 6 7\n3 0 1 5\n3 0 5 4\n3 1 2 6\n3 1 6 5\n"
                             "3 2 3 7\n3 2 7 6\n3 3 0 4\n3 3 4 7\n";
const char* kOpenCubeOff = "OFF\n8 10 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n1 0 1\n1 1 1\n0 1 1\n"
                           "3 0 2 1\n3 0 3 2\n3 0 1 5\n3 0 5 4\n3 1 2 6\n3 1 6 5\n3 2 3 7\n3 2 7 6\n3 3 0 4\n3 3 4 7\n";
// A 4x3 rectangle at (10,10), plus an entity DXF import does not support.
const char* kSquareDxf = "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n"
                         "10\n10.0\n20\n10.0\n10\n14.0\n20\n10.0\n10\n14.0\n20\n13.0\n10\n10.0\n20\n13.0\n"
                         "0\nSPLINE\n8\n0\n0\nENDSEC\n0\nEOF\n";

std::string fixture(const std::string& name, const std::string& text) {
    const auto path = tempPath(name);
    std::ofstream(path, std::ios::binary) << text;
    return path.generic_string();
}

} // namespace

TEST(BcovImport, CenteredMeshAndDxfAndAnEmptySvg) {
    // All three checked against RC1 (bounds of the STL it writes).
    const std::string off = fixture("cube.off", kClosedCubeOff);
    const std::string dxf = fixture("sq.dxf", kSquareDxf);
    const std::string svg = fixture("empty.svg", "<svg xmlns=\"http://www.w3.org/2000/svg\"></svg>\n");
    std::vector<std::string> log;
    Evaluated e = evalSrc("import(\"" + off + "\", center=true); import(\"" + dxf + "\", center=true); import(\"" +
                              svg + "\");",
                          [&](const std::string& m) { log.push_back(m); });
    // The empty SVG adds an empty section: nothing drawn, as in RC1.
    ASSERT_EQ(e.bodies.size(), 3u);
    ASSERT_TRUE(e.bodies[2].section);
    EXPECT_TRUE(e.bodies[2].section->IsEmpty());
    ASSERT_TRUE(e.bodies[0].body);
    const manifold::Box b = e.bodies[0].body->BoundingBox();
    EXPECT_EQ(b.min, manifold::vec3(-0.5, -0.5, -0.5));
    EXPECT_EQ(b.max, manifold::vec3(0.5, 0.5, 0.5));
    ASSERT_TRUE(e.bodies[1].section);
    const manifold::Rect r = e.bodies[1].section->Bounds();
    EXPECT_EQ(r.min, manifold::vec2(-2, -1.5));
    EXPECT_EQ(r.max, manifold::vec2(2, 1.5));
    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0].rfind("WARNING: Unsupported DXF Entity 'SPLINE' (1) in \"", 0), 0u) << log[0];
}

TEST(BcovImport, RepairOfASoundMeshIsSilentAndHullTakesAnOpenMeshQuietly) {
    const std::string closed = fixture("closed.off", kClosedCubeOff);
    const std::string open = fixture("open.off", kOpenCubeOff);
    std::vector<std::string> log;
    Evaluated e = evalSrc("import(\"" + closed + "\", repair=true); translate([3,0,0]) hull() import(\"" + open + "\");",
                          [&](const std::string& m) { log.push_back(m); });
    EXPECT_TRUE(log.empty()) << ::testing::PrintToString(log);
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 1.0, 1e-9);
    EXPECT_NEAR(e.bodies[1].body->Volume(), 1.0, 1e-9);
}

TEST(BcovImport, ExpressionFormReadsJsonDxfOptionsAndSvgCentring) {
    const std::string json = fixture("d.json", R"({"on": true, "off": false, "n": null, "v": [1, "x"]})");
    const std::string dxf = fixture("expr.dxf", kSquareDxf);
    const std::string svg =
        fixture("c.svg", R"(<svg xmlns="http://www.w3.org/2000/svg"><rect x="10" y="10" width="4" height="2"/></svg>)");
    const std::string amf = fixture(
        "c.amf", "<?xml version=\"1.0\"?>\n<amf><object id=\"1\"><mesh><vertices>"
                 "<vertex><coordinates><x>0</x><y>0</y><z>0</z></coordinates></vertex>"
                 "<vertex><coordinates><x>1</x><y>0</y><z>0</z></coordinates></vertex>"
                 "<vertex><coordinates><x>0</x><y>1</y><z>0</z></coordinates></vertex>"
                 "</vertices><volume><triangle><v1>0</v1><v2>1</v2><v3>2</v3></triangle></volume></mesh></object>"
                 "<constellation id=\"2\"><instance objectid=\"1\"/></constellation></amf>");
    const std::vector<std::string> log =
        run("j = import(\"" + json + "\"); echo(j.on, j.off, j.n, j.v);"
            "echo(import(\"" + dxf + "\", layer=\"\"));"
            "echo(import(\"" + dxf + "\", origin=[1,2], scale=2));"
            "echo(import(\"" + dxf + "\", origin=[1,\"a\"]));"
            "echo(import(\"" + svg + "\", center=true));"
            "echo(len(import(\"" + amf + "\")[1]));");
    std::vector<std::string> expected{
        "ECHO: true, false, undef, [1, \"x\"]",
        "ECHO: [[[10, 10], [14, 10], [14, 13], [10, 13]]]",
        "ECHO: [[[18, 16], [26, 16], [26, 22], [18, 22]]]",
        "WARNING: Unable to convert import(..., origin=[1, \"a\"]) parameter to vec2",
        "ECHO: [[[10, 10], [14, 10], [14, 13], [10, 13]]]",
        "ECHO: [[[2, -1], [2, 1], [-2, 1], [-2, -1]]]",
        "ECHO: 1",
    };
    // Each of the three DXF reads also reports its SPLINE, and the AMF its constellation.
    std::vector<std::string> rest;
    for (const std::string& m : log) {
        if (m.find("Unsupported DXF Entity 'SPLINE'") != std::string::npos) continue;
        if (m.find("AMF constellations are not applied") != std::string::npos) continue;
        rest.push_back(m);
    }
    EXPECT_EQ(rest, expected);
    EXPECT_EQ(log.size(), expected.size() + 4) << ::testing::PrintToString(log);
}
