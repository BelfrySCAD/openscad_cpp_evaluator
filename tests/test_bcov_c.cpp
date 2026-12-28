// Branch-coverage tests for the language core: builtin functions, values,
// the compiler/VM, user calls, the debugger and the profiler. Every expected
// echo/warning text below was checked against OpenSCAD 2026.11-RC1 unless a
// comment says the behaviour is ours alone.

#include "openscad_cpp_evaluator/eval_use.hpp"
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

// -- debugger seam: step depth, child targets, frames, slot writes ---------

namespace {

struct HookStop {
    int line;
    int depth;
    bool operator==(const HookStop&) const = default;
};

void PrintTo(const HookStop& s, std::ostream* os) { *os << "{" << s.line << ", d" << s.depth << "}"; }

// Runs `src` with `hook` wired in; returns what the script echoed.
std::vector<std::string> runHooked(const std::string& src, Evaluator& ev) {
    auto ast = parseSrc(src);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    return {};
}

} // namespace

TEST(BcovDebugSeam, StepDepthSkipsDeeperStopsWithoutCallingTheHook) {
    const std::string src = "function f(x) = x + 1;\na = f(1);\nb = f(a);\necho(a, b);\n";
    for (const bool withDepth : {false, true}) {
        std::vector<HookStop> stops;
        DebugHooks hooks;
        hooks.debugHook = [&](int line, int depth, bool, bool exprLevel, const std::string&,
                              const std::vector<CallStackFrame>&, const DebugFramesFn&) {
            if (!exprLevel) stops.push_back({line, depth});
            return DebugAction{};
        };
        Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
        // A step over from depth 0: only stops at depth 0 can end it.
        ev.setFastContinueBreakpoints(std::unordered_map<std::string, std::set<int>>{}, false,
                                      withDepth ? std::optional<int>(0) : std::nullopt);
        runHooked(src, ev);
        if (withDepth) {
            EXPECT_EQ(stops, (std::vector<HookStop>{{2, 0}, {3, 0}, {4, 0}}));
        } else {
            EXPECT_EQ(stops, (std::vector<HookStop>{{2, 0}, {1, 1}, {3, 0}, {1, 1}, {4, 0}}));
        }
    }
}

TEST(BcovDebugSeam, ChildTargetsSkipDeclarationsAndNeedForwardedChildren) {
    // Line 3: children() inside w() called with no children -- nothing to aim
    // at. Line 4: a block of nothing but assignments -- nothing either (a
    // child block cannot declare a module or function: a parse error).
    // Line 5: a real child.
    const std::string src = "module w() { children(); }\n"
                            "module d() { cube(1); }\n"
                            "w();\n"
                            "w() { y = 2; z = 3; }\n"
                            "w() d();\n";
    std::vector<std::pair<int, std::optional<std::vector<std::pair<std::string, int>>>>> seen;
    Evaluator* evp = nullptr;
    DebugHooks hooks;
    hooks.debugHook = [&](int line, int, bool, bool exprLevel, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn&) {
        if (!exprLevel) seen.emplace_back(line, evp->lastChildrenPositions());
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    evp = &ev;
    runHooked(src, ev);
    std::vector<std::string> got;
    for (const auto& [line, pos] : seen) {
        std::string s = std::to_string(line) + ":";
        if (!pos) s += "none";
        else
            for (const auto& [o, l] : *pos) s += " " + std::to_string(l);
        got.push_back(s);
    }
    // children() forwards every child node, assignments included, and each
    // assignment stops (line 4, twice) as the forwarded child runs.
    EXPECT_EQ(got, (std::vector<std::string>{"3:none", "1:none", "4:none", "1: 4 4", "4:none", "4:none", "5: 5",
                                             "1: 5", "5:none", "2:none"}));
}

TEST(BcovDebugSeam, FramesInsideNestedCallsAndWritesToNamesNoSlotHolds) {
    // Paused in g() (called from f's let), frame 0 is g's: y in a slot,
    // the global k reachable as an outer variable. Setting a name no live
    // slot of g holds walks past f's frame (another call) and lands in the
    // context instead.
    const std::string src = "k = 5;\n"
                            "function g(y) = y * 2;\n"
                            "function f(x) = let(t = x + 1) g(t) + 0;\n"
                            "function h(z = g(3)) = z;\n"
                            "a = f(1);\n"
                            "b = h();\n"
                            "echo(a, b);\n";
    std::vector<std::string> notes;
    DebugHooks hooks;
    hooks.debugHook = [&](int line, int depth, bool, bool exprLevel, const std::string&,
                          const std::vector<CallStackFrame>& stack, const DebugFramesFn& getFrame) {
        DebugAction action;
        if (exprLevel || line != 2) return action;
        const std::vector<DebugFrame> frames = getFrame();
        std::string s = "d" + std::to_string(depth) + " " + stack.back().name + " frames=" + std::to_string(frames.size());
        for (const char* name : {"y", "t", "x", "z", "k"}) {
            const auto it = frames[0].locals.find(name);
            if (it != frames[0].locals.end()) s += std::string(" ") + name + "=" + fmtValue(it->second);
        }
        notes.push_back(s);
        action.mods.emplace("unused_name", Value{1.0});
        return action;
    };
    Evaluator ev([&](const std::string& m) { notes.push_back(m); }, nullptr, nullptr, hooks);
    runHooked(src, ev);
    EXPECT_EQ(notes, (std::vector<std::string>{"d2 g frames=3 y=2 k=5", "d1 g frames=2 y=3 k=5", "ECHO: 4, 6"}));
}

TEST(BcovProfiling, PathTreeStopsGrowingAtItsNodeCapButKeepsCounting) {
    // 2^18 distinct calling contexts: every f_i calls f_{i+1} from two
    // sites, so the tree would want 2^19 - 1 nodes. It stops at
    // kMaxProfilePathNodes and folds the rest onto the deepest node it has,
    // while every call is still counted.
    std::vector<std::string> log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); }, nullptr, nullptr, DebugHooks{}, /*profiling=*/true);
    auto ast = parseSrc("function f0(x) = f1(x) + f1(x + 1);\nfunction f1(x) = f2(x) + f2(x + 1);\nfunction f2(x) = f3(x) + f3(x + 1);\nfunction f3(x) = f4(x) + f4(x + 1);\nfunction f4(x) = f5(x) + f5(x + 1);\nfunction f5(x) = f6(x) + f6(x + 1);\nfunction f6(x) = f7(x) + f7(x + 1);\nfunction f7(x) = f8(x) + f8(x + 1);\nfunction f8(x) = f9(x) + f9(x + 1);\nfunction f9(x) = f10(x) + f10(x + 1);\nfunction f10(x) = f11(x) + f11(x + 1);\nfunction f11(x) = f12(x) + f12(x + 1);\nfunction f12(x) = f13(x) + f13(x + 1);\nfunction f13(x) = f14(x) + f14(x + 1);\nfunction f14(x) = f15(x) + f15(x + 1);\nfunction f15(x) = f16(x) + f16(x + 1);\nfunction f16(x) = f17(x) + f17(x + 1);\nfunction f17(x) = f18(x) + f18(x + 1);\nfunction f18(x) = x;\necho(f0(0));");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    ASSERT_TRUE(ev.profileResult.has_value());
    const ProfileResult& r = *ev.profileResult;
    EXPECT_EQ(log, (std::vector<std::string>{"ECHO: 2.3593e+6"}));
    EXPECT_EQ(r.paths.size(), 200000u);
    long calls = 0;
    for (const ProfilePathNode& n : r.paths) calls += n.callCount;
    EXPECT_EQ(calls, (1L << 19) - 1);
}
TEST(BcovVm, ClosureFunctionAndModuleArgumentBinding) {
    EXPECT_EQ(run("$q = 0;"
                  "f = function(a, b=2) [a, b, $q];"
                  "echo(f(1, a=5));"
                  "echo(f(b=3, 1));"
                  "echo(f(1, 2, 3));"
                  "echo(f(1, c=4));"
                  "echo(f(1, $q=7));"
                  "echo(f(1, b=1, b=2));"
                  "function h(a, b=2) = [a, b, $q];"
                  "echo(h(b=3, 1), h(1, 2, 3, 4), h(1, $q=8), h(1, c=4));"
                  "module m(a, b=2) echo(a, b, $q);"
                  "m(b=3, 1); m(1, 2, 3); m(1, $q=9); m(1, c=5);"
                  "g = function(n) n == 0 ? 0 : 1 + g(n - 1);"
                  "echo(g(10));"),
              (std::vector<std::string>{
                  "WARNING: argument \"a\" overrides positional argument",
                  "ECHO: [5, 2, 0]",
                  "ECHO: [1, 3, 0]",
                  "WARNING: Too many unnamed arguments supplied",
                  "ECHO: [1, 2, 0]",
                  "WARNING: variable \"c\" not specified as parameter",
                  "ECHO: [1, 2, 0]",
                  "ECHO: [1, 2, 7]",
                  "WARNING: argument \"b\" supplied more than once",
                  "ECHO: [1, 2, 0]",
                  "WARNING: Too many unnamed arguments supplied",
                  "WARNING: variable \"c\" not specified as parameter",
                  "ECHO: [1, 3, 0], [1, 2, 0], [1, 2, 8], [1, 2, 0]",
                  "ECHO: 1, 3, 0",
                  "WARNING: Too many unnamed arguments supplied",
                  "ECHO: 1, 2, 0",
                  "ECHO: 1, 2, 9",
                  "WARNING: variable \"c\" not specified as parameter",
                  "ECHO: 1, 2, 0",
                  "ECHO: 10",
              }));
}


TEST(BcovVm, RunawayRecursionStopsWithAnError) {
    // RC1 stops each of these too, in these words -- except that it names
    // the literal 'g', the variable holding it.
    const std::vector<std::pair<std::string, std::string>> cases{
        {"g = function(n) n == 0 ? 0 : 1 + g(n - 1);\necho(g(1000000));\n",
         "ERROR: Recursion detected calling function '<function literal>'"},
        {"function g(n) = n == 0 ? 0 : 1 + g(n - 1);\necho(g(1000000));\n",
         "ERROR: Recursion detected calling function 'g'"},
        {"module m(n) { if (n > 0) m(n - 1); }\nm(1000000);\n", "ERROR: Recursion detected calling module 'm'"},
        {"module r(n) { if (n > 0) r(n - 1) children(); else children(); }\nr(1000000) cube(1);\n",
         "ERROR: Recursion detected calling module 'r'"},
    };
    for (const auto& [src, headline] : cases) {
        std::vector<std::string> log;
        try {
            evalSrc(src + "echo(\"after\");", [&](const std::string& m) { log.push_back(m); });
        } catch (const std::exception& e) {
            log.insert(log.begin(), e.what());
        }
        ASSERT_FALSE(log.empty()) << src;
        EXPECT_EQ(log[0].rfind(headline, 0), 0u) << src << log[0];
        EXPECT_FALSE(anyContains(log, "ECHO: \"after\"")) << src;
    }
}

TEST(BcovFunctionBuiltins, LinearSolveNonSquareShapesAndRightHandSides) {
    // linear_solve() is ours (RC1 has none); every answer here is worked by
    // hand: least squares for the tall systems, minimum norm for the wide.
    EXPECT_EQ(run("echo(linear_solve([[1,0],[0,1],[1,1]], [[1,2],[3,4],[4,6]]));"
                  "echo(linear_solve([[-1,0],[0,1],[1,1]], [1,1,0]));"
                  "echo(linear_solve([[1,0],[0,1],[1,1]]));"
                  "echo(linear_solve([[1,0,1],[0,1,1]]));"
                  "echo(linear_solve([[1,2,3],[2,4,6]], [1,2]));"
                  "s = linear_solve([[1,0,1],[0,1,1]], [[1,2],[3,4]]).x;"
                  "echo(norm(s[0] - [-1/3, 0]) < 1e-12, norm(s[1] - [5/3, 2]) < 1e-12, norm(s[2] - [4/3, 2]) < 1e-12);"
                  "echo(linear_solve([[1,2],[2,4],[3,6]], [1,2,3]));"
                  "echo(linear_solve([[2,0],[0,4]], [[2,4],[4,8]]));"
                  "echo(linear_solve([[1,2],[3,4]], [1/0, 1]));"),
              (std::vector<std::string>{
                  "ECHO: { x : [[1, 2], [3, 4]], det : undef, singular : false }",
                  "ECHO: { x : [-1, 1], det : undef, singular : false }",
                  "ECHO: { x : undef, det : undef, singular : false }",
                  "ECHO: { x : undef, det : undef, singular : false }",
                  "ECHO: { x : undef, det : undef, singular : true }",
                  "ECHO: true, true, true",
                  "ECHO: { x : undef, det : undef, singular : true }",
                  "ECHO: { x : [[1, 2], [1, 2]], det : 8, singular : false }",
                  "WARNING: linear_solve() right-hand side contains a non-finite value",
                  "ECHO: undef",
              }));
}

TEST(BcovFunctionBuiltins, ParentModuleDefaultsToOneAndInverseTrigOffTheTable) {
    EXPECT_EQ(run("echo(parent_module(), asin(0.3), acos(-0.3), atan2(-1,-1), sign(5), ln(5));"
                  "module pm() echo(parent_module(), parent_module(0));"
                  "pm();"),
              (std::vector<std::string>{
                  "WARNING: Parent module index (1) greater than the number of modules on the stack",
                  "ECHO: undef, 17.4576, 107.458, -135, 1, 1.60944",
                  "WARNING: Parent module index (1) greater than the number of modules on the stack",
                  "ECHO: undef, \"pm\"",
              }));
}
// Matches RC1, except that RC1 places the children(5) warning on the
// children() line in ch(), where we name the ch() call (cut off here).
TEST(BcovUserCalls, DollarParametersLetsEmptyLoopsAndChildren) {
    EXPECT_EQ(run("module q($x = 1, y = 2) echo($x, y);"
                  "q(); q(5); q($x = 7);"
                  "function fd($a, b = 2) = [$a, b, $c];"
                  "$c = 0;"
                  "echo(fd(1), fd($a = 3), fd(4, $c = 9));"
                  "echo(let(a = 1, a = 2) a, let($d = 4) $d, [for (i = [0:1]) let($e = i) $e], [let(b = 1, b = b + 1) b]);"
                  "for (i = [0:1]) {}"
                  "for (i = [0:1]) { x = i; }"
                  "module w() { children(); }"
                  "module n() echo($children, $parent_modules);"
                  "module p() n() children();"
                  "p() { cube(1); cube(2); }"
                  "module ch() { children(0); children([0:1]); children(5); }"
                  "ch() { echo(\"c0\"); echo(\"c1\"); }"
                  "module cd() { $z = 3; children(); }"
                  "cd() echo($z);"),
              (std::vector<std::string>{
                  "ECHO: 1, 2",
                  "ECHO: 5, 2",
                  "ECHO: 7, 2",
                  "ECHO: [1, 2, 0], [3, 2, 0], [4, 2, 9]",
                  "WARNING: Ignoring duplicate variable assignment \"a\" = 2",
                  "WARNING: Ignoring duplicate variable assignment \"b\" = 2",
                  "ECHO: 1, 4, [0, 1], [1]",
                  "ECHO: 1, 2",
                  "ECHO: \"c0\"",
                  "ECHO: \"c0\"",
                  "ECHO: \"c1\"",
                  "WARNING: Children index (5) out of bounds (2 children)",
                  "ECHO: 3",
              }));
}


// -- our extensions: function_ref/module_ref, children(separate), profile_time

TEST(BcovExtensions, FunctionAndModuleRefsRejectBadNames) {
    EXPECT_EQ(run("echo(function_ref(5), function_ref(\"nope\"), function_ref(\"a\", \"b\"), module_ref(name = \"cube\"),"
                  " module_ref(\"nope\"));"
                  "echo(module_ref(\"cube\")(1), function_ref(\"sin\")(30), is_module(module_ref(\"cube\")));"),
              (std::vector<std::string>{
                  "WARNING: function_ref() takes one argument, a function's name as a string",
                  "WARNING: function_ref(): no function named 'nope'",
                  "WARNING: function_ref() takes one argument, a function's name as a string",
                  "WARNING: module_ref() takes one argument, a module's name as a string",
                  "WARNING: module_ref(): no module named 'nope'",
                  "ECHO: undef, undef, undef, undef, undef",
                  "WARNING: A module cannot be called as a function; call it as a statement",
                  "ECHO: undef, 0.5, true",
              }));
}

TEST(BcovExtensions, SeparateChildrenFalseyPositionalAndOutOfRange) {
    const std::string kids = "{ cube(4); translate([1,1,1]) cube(4); }";
    const auto volumeOf = [&](const std::string& body, std::vector<std::string>* log = nullptr) {
        Evaluated e = evalSrc("module s() " + body + "\ns() " + kids, [&](const std::string& m) {
            if (log) log->push_back(m.substr(0, m.find(" in file ")));
        });
        double v = 0;
        for (const ColoredBody& b : e.bodies)
            if (b.body) v += b.body->Volume();
        return v;
    };
    // A falsey separate= is an ordinary children(): one operand, the union.
    EXPECT_NEAR(volumeOf("difference() children(separate = false);"), 101, 1e-9);
    // separate given positionally, after a range index.
    EXPECT_NEAR(volumeOf("difference() children([0:1], true);"), 37, 1e-9);
    EXPECT_NEAR(volumeOf("difference() children(0, true);"), 64, 1e-9);
    std::vector<std::string> log;
    EXPECT_EQ(volumeOf("difference() children(5, separate = true);", &log), 0);
    EXPECT_EQ(log, (std::vector<std::string>{"WARNING: Children index (5) out of bounds (2 children)"}));
}

TEST(BcovExtensions, ProfileTimeLabelFromNamedOrFirstPositional) {
    std::vector<std::string> log = run("x = profile_time(z = 1, label = \"L\") 5;\ny = profile_time(\"P\", \"Q\") 6;\n"
                                       "echo(x, y);");
    ASSERT_EQ(log.size(), 5u) << ::testing::PrintToString(log);
    EXPECT_EQ(log[0], "WARNING: variable \"z\" not specified as parameter");
    EXPECT_EQ(log[1].rfind("PROFILE: L: ", 0), 0u) << log[1];
    EXPECT_EQ(log[2], "WARNING: Too many unnamed arguments supplied");
    EXPECT_EQ(log[3].rfind("PROFILE: P: ", 0), 0u) << log[3];
    EXPECT_EQ(log[4], "ECHO: 5, 6");
}

TEST(BcovValues, ObjectKeyQuotingSmallNumbersZeroStepRangesAndCallableNames) {
    // The first three lines as RC1 prints them.
    EXPECT_EQ(run("echo(object([[\"1a\", 2], [\"a b\", 3], [\"_x\", 4], [\"x1\", 5], [\"\", 6]]));"
                  "echo(1e-5, 5e-5, 0.00005, 1.5e-5, 123456.5, 1234567, 0.000001);"
                  "echo([0:0:1], len([for (x=[0:0:1]) x]));"
                  "echo(-0.0, [1/0, -1/0], 1e100);"),
              (std::vector<std::string>{
                  "ECHO: { \"1a\" : 2, \"a b\" : 3, _x : 4, x1 : 5,  : 6 }",
                  "ECHO: 0.00001, 0.00005, 0.00005, 0.000015, 123457, 1.23457e+6, 1e-6",
                  "WARNING: Bad range parameter in for statement: too many elements (4294967295)",
                  "ECHO: [0 : 0 : 1], 0",
                  "ECHO: 0, [inf, -inf], 1e+100",
              }));
    // References and literals are ours: each prints the way it was made.
    EXPECT_EQ(run("function fz(x) = x; module mz() {} mm = module(x) { cube(x); };"
                  "echo(function_ref(\"sin\"), function_ref(\"fz\"), module_ref(\"mz\"), module_ref(\"cube\"), mm,"
                  " function(x) x);"),
              (std::vector<std::string>{
                  "ECHO: function sin, function fz, module mz, module cube, module(x) { cube(x); }, function(x) x"}));
}

TEST(BcovSvgImport, UseCloneCharacterReferencesBadTransformsAndPercentPages) {
    // <use> by xlink:href and href (a missing id, an id without '#'),
    // decimal and hex character references, exponents and implicit
    // line-tos in paths, an <image> beside shapes, malformed transforms, a
    // percent/em page and a malformed preserveAspectRatio. Checked against RC1.
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"50%\" height=\"2em\" viewBox=\"0 0 20 10\" preserveAspectRatio=\"xFooYMid\">\n  <defs><rect id=\"r\" width=\"2\" height=\"2\"/><circle id=\"c\" r=\"1\"/></defs>\n  <use xlink:href=\"#r\" x=\"5\" y=\"1\"/>\n  <use href=\"#nope\"/>\n  <use href=\"r\"/>\n  <use href=\"#c\" transform=\"translate(10)\" x=\"1\"/>\n  <rect x=\"0\" y=\"0\" width=\"&#51;\" height=\"&#x34;\" fill=\"a&amp;b\"/>\n  <path d=\"M 0 6 L 1e1 6 L 10 7e-0 L 0 7 Z\"/>\n  <path d=\"M0,8-1,9-2,8z\"/>\n  <image x=\"0\" y=\"0\" width=\"1\" height=\"1\" href=\"a.png\"/>\n  <rect transform=\"matrix(1 2 3)\" x=\"15\" y=\"0\" width=\"1\" height=\"1\"/>\n  <rect transform=\"translate(1 2 3) foo(1)\" x=\"17\" y=\"0\" width=\"1\" height=\"1\"/>\n</svg>\n"), 0.9996, -0.353, 4.294, 3.175, 6.058);
}

namespace {

// Imports `svg` with `args`, returning (area, messages).
std::pair<double, std::vector<std::string>> importSvgWith(const std::string& svg, const std::string& args) {
    const auto path = tempPath("bcov_args.svg");
    std::ofstream(path) << svg;
    std::vector<std::string> log;
    Evaluated e = evalSrc("import(\"" + path.generic_string() + "\"" + args + ");",
                          [&](const std::string& m) { log.push_back(m.substr(0, m.find(" in file "))); });
    std::filesystem::remove(path);
    double area = 0;
    for (const ColoredBody& b : e.bodies)
        if (b.section) area += b.section->Area();
    return {area, log};
}

using AreaAndLog = std::pair<double, std::vector<std::string>>;

} // namespace

TEST(BcovSvgImport, LayerAndIdFiltersDpiAndBadViewBoxes) {
    // Areas and the no-match warning checked against RC1.
    const std::string layers = "<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:inkscape=\"http://www.inkscape.org/namespaces/inkscape\" viewBox=\"0 0 -5 5\">\n  <g inkscape:groupmode=\"layer\" inkscape:label=\"L1\"><rect id=\"a\" width=\"2\" height=\"2\"/><rect id=\"b\" x=\"3\" width=\"1\" height=\"1\"/></g>\n  <g inkscape:groupmode=\"layer\" inkscape:label=\"L2\"><rect id=\"a2\" x=\"5\" width=\"3\" height=\"3\"/></g>\n  <g inkscape:groupmode=\"layer\"><rect x=\"9\" width=\"3\" height=\"3\"/></g>\n</svg>\n";
    EXPECT_EQ(importSvgWith(layers, ", layer=\"L1\""), (AreaAndLog{5, {}}));
    EXPECT_EQ(importSvgWith(layers, ", id=\"b\", layer=\"L1\""), (AreaAndLog{1, {}}));
    EXPECT_EQ(importSvgWith(layers, ", id=\"a2\", layer=\"L1\""),
              (AreaAndLog{0, {"WARNING: import() filter id = \"a2\", layer = \"L1\" did not match anything"}}));
    // A dpi of 0 falls back to 72 (RC1 words the warning differently).
    const auto [area, log] = importSvgWith(layers, ", dpi=0");
    EXPECT_NEAR(area, 23, 1e-9);
    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0].rfind("WARNING: Invalid dpi value given, using default of 72 dpi.", 0), 0u) << log[0];
    // A viewBox that is not four numbers is none; so is a bad aspect ratio.
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10" viewBox="0 0 a 5" preserveAspectRatio="xMidYMid foo"><rect width="2" height="2"/></svg>)"),
              4, 0, 1.528, 2, 3.528);
    expectSvg(importSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="10" height="10" viewBox="0 0 20 5" preserveAspectRatio="a b c"><rect width="2" height="2"/></svg>)"),
              0.1245, 0, 1.852, 0.353, 2.205);
}

TEST(BcovSvgImport, AnImageAloneSaysWhyNothingWasImported) {
    // Ours alone: RC1 imports nothing silently.
    const auto [area, log] = importSvgWith(
        R"(<svg xmlns="http://www.w3.org/2000/svg"><image x="0" y="0" width="1" height="1" href="a.png"/></svg>)", "");
    EXPECT_EQ(area, 0);
    ASSERT_EQ(log.size(), 1u);
    EXPECT_NE(log[0].find("the SVG holds only a bitmap <image>, which has no outline to import"), std::string::npos)
        << log[0];
}
// RC1 prints both escape warnings first, at parse time, and once each.
TEST(BcovExprEval, NonNumericOperandsAndEscapesWarnedOncePerLiteral) {
    EXPECT_EQ(run("t = true;"
                  "echo(2 ^ t, t | 5, \"a\" >> 1, t / [1], [1] / [1]);"
                  "for (i = [0:1]) echo(str(\"\\q\", i));"
                  "function u(x) = \"\\w\";"
                  "echo(u(1), u(2));"),
              (std::vector<std::string>{
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "WARNING: undefined operation (number ^ bool)",
                  "WARNING: undefined operation (bool | number)",
                  "WARNING: undefined operation (string >> number)",
                  "WARNING: undefined operation (bool / vector)",
                  "WARNING: undefined operation (vector / vector)",
                  "ECHO: undef, undef, undef, undef, undef",
                  "ECHO: \"q0\"",
                  "ECHO: \"q1\"",
                  "ECHO: \"w\", \"w\"",
              }));
}


TEST(BcovUserCalls, GlobalsOfTwoUsedFilesEachReadByTheirOwnFunctions) {
    // RC1: ECHO: 3, 1.
    const auto a = tempPath("use_a.scad");
    const auto b = tempPath("use_b.scad");
    const auto main = tempPath("use_main.scad");
    std::ofstream(a) << "ga = 1;\nfunction fa() = ga;\n";
    std::ofstream(b) << "gb = 2;\nfunction fb() = gb + 1;\n";
    std::ofstream(main) << "use <" + a.generic_string() + ">\nuse <" + b.generic_string() + ">\necho(fb(), fa());\n";
    std::vector<std::string> log;
    const EchoFn echo = [&](const std::string& m) { log.push_back(m); };
    auto ast = oscad::getASTFromFile(main.string());
    ResolvedUseScopes used = resolveUseScopes(ast, main.string(), echo);
    Evaluator ev(echo);
    ev.setUsedFileGlobals(used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
    ev.evaluate(used.processedNodes, ctx);
    EXPECT_EQ(log, (std::vector<std::string>{"ECHO: 3, 1"}));
    for (const auto& p : {a, b, main}) std::filesystem::remove(p);
}

TEST(BcovProfiling, RecursionThroughAlternatingSitesGetsANodePerLevel) {
    // f recurses from line 2 (even n) and line 3 (odd n), alternately, so no
    // level is a direct self-call of its parent's site; and line 4 calls it
    // twice, at two columns, and line 5 once more.
    Evaluator ev(EchoFn{}, nullptr, nullptr, DebugHooks{}, /*profiling=*/true);
    auto ast = parseSrc("function f(n) = n <= 0 ? 0 :\n"
                        "    n % 2 == 0 ? 1 + f(n - 1) :\n"
                        "    1 + f(n - 1);\n"
                        "x = f(4) + f(3);\n"
                        "y = f(1);\n");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    ASSERT_TRUE(ev.profileResult.has_value());
    const ProfileResult& r = *ev.profileResult;
    // <toplevel>, then f(4)'s chain of 5, f(3)'s of 4 and f(1)'s of 2.
    ASSERT_EQ(r.paths.size(), 12u);
    EXPECT_EQ(r.paths[0].children.size(), 3u);
    std::map<int, int> callsByLine;
    for (const CallSiteProfile& s : r.callSites) callsByLine[s.callLine] += s.callCount;
    EXPECT_EQ(callsByLine, (std::map<int, int>{{2, 3}, {3, 5}, {4, 2}, {5, 1}}));
    for (size_t i = 1; i < r.paths.size(); ++i) EXPECT_EQ(r.paths[i].callCount, 1) << i;
}

TEST(BcovCompiler, EmptyLoopBodiesDynamicLetsAndRecursiveLetLiterals) {
    EXPECT_EQ(run("module e() { for (i = [0:1]) {} intersection_for (i = [0:1]) {} echo(\"e\"); }"
                  "e();"
                  "module l() { let($v = 2) echo($v); let(a = 1, a = 2) echo(a); }"
                  "l();"
                  "function lc() = [for (i = [0:0]) let($w = i + 5, b = 1, b = 2) [$w, b]];"
                  "echo(lc());"
                  "c = true;"
                  "echo(let(g = c ? function(n) n <= 0 ? 0 : 1 + g(n - 1) : function(n) -1) g(3));"
                  "echo(let(g = /* note */ function(n) n <= 0 ? 0 : 2 + g(n - 1)) g(3));"
                  "echo(let(g = c ? function(n) 1 : 5) g(0));"
                  "function h(a) = [a, $zz];"
                  "echo(h(1, $zz = 3));"),
              (std::vector<std::string>{
                  "ECHO: \"e\"",
                  "ECHO: 2",
                  "WARNING: Ignoring duplicate variable assignment \"a\" = 2",
                  "ECHO: 1",
                  "WARNING: Ignoring duplicate variable assignment \"b\" = 2",
                  "ECHO: [[5, 1]]",
                  "ECHO: 3",
                  "ECHO: 6",
                  "ECHO: 1",
                  "ECHO: [1, 3]",
              }));
}


TEST(BcovVm, AssertWithChildrenAndCallsOfNonCallableVariables) {
    EXPECT_EQ(run("module m() { assert(true) echo(\"child\"); }"
                  "m();"
                  "function k(a) = let(q = 5) q(a);"
                  "echo(k(1));"
                  "module w() { z = 3; z(); }"
                  "w();"),
              (std::vector<std::string>{
                  "ECHO: \"child\"",
                  "WARNING: Ignoring unknown function 'q'",
                  "ECHO: undef",
                  "WARNING: Ignoring unknown module 'z'",
              }));
}


TEST(BcovValues, EscapesTiesObjectKeysAndOperandShapes) {
    EXPECT_EQ(run("echo(\"\\x4g|\\x4G|\\xAf|é|\\uZZZZ|\\ud83d|\\U110000|\\U01F600\");"
                  "echo(1.0000051, 2.0000049, 1.2345650001);"
                  "echo(object(), object([[\"é\", 1], [\"x_1\", 2], [\"a-b\", 3]]));"
                  "echo([1/0:0:1]);"
                  "echo([true] + [1], [1] + [true]);"
                  "echo([1, 2] * [\"a\", [1]], [[1]] * [\"a\"], [[1, 2], 5] * [[1], [2]]);"
                  "echo(\"a\" | 1, 1 & \"a\", \"a\" << 1, 1 >> \"a\", 1 << -1, 1 << 64);"
                  "echo([1, 2][-1], [1, 2][1.5]);"
                  "echo(is_undef(1, 2), is_undef(x = 1));"
                  "echo([each []], [for (i = [0:1]) each [], 1]);"
                  "echo(-[1, \"a\"], -\"a\", ![], !object(), ![1]);"),
              (std::vector<std::string>{
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "WARNING: Undefined escape sequence",
                  "ECHO: \"x4g|x4G|xAf|é|uZZZZ| | |😀\"",
                  "ECHO: 1.00001, 2, 1.23457",
                  "ECHO: { }, { \"é\" : 1, x_1 : 2, \"a-b\" : 3 }",
                  "ECHO: [inf : 0 : 1]",
                  "ECHO: [undef], [undef]",
                  "WARNING: undefined vector*vector multiplication where first elements are types number and string",
                  "WARNING: undefined vector*vector multiplication where first elements are types vector and string",
                  "WARNING: matrix*matrix left operand row length does not match right operand row count (0 != 2) at row 1",
                  "ECHO: undef, undef, undef",
                  "WARNING: undefined operation (string | number)",
                  "WARNING: undefined operation (number & string)",
                  "WARNING: undefined operation (string << number)",
                  "WARNING: undefined operation (number >> string)",
                  "WARNING: negative shift",
                  "WARNING: shift too large",
                  "ECHO: undef, undef, undef, undef, undef, undef",
                  "ECHO: undef, 2",
                  "WARNING: is_undef() number of parameters does not match: expected 1, found 2",
                  "ECHO: undef, false",
                  "ECHO: [], [1]",
                  "WARNING: undefined operation (-string)",
                  "ECHO: [-1, undef], undef, true, true, false",
              }));
}

TEST(BcovUserCalls, ChildrenIndexNamedUnknownArgsAndDollarLiteralParams) {
    EXPECT_EQ(run("module pm() echo(parent_module(5));"
                  "pm();"
                  "module ci() children(index = 0);"
                  "ci() echo(\"ci\");"
                  "module cn() children(foo = 1);"
                  "cn() echo(\"cn\");"
                  "children();"
                  "g = function($a) $a + 1;"
                  "echo(g(3));"
                  "echo(g());"),
              (std::vector<std::string>{
                  "WARNING: Parent module index (5) greater than the number of modules on the stack",
                  "ECHO: undef",
                  "ECHO: \"ci\"",
                  "WARNING: variable \"foo\" not specified as parameter",
                  "ECHO: \"cn\"",
                  "ECHO: 4",
                  "WARNING: undefined operation (undefined + number)",
                  "ECHO: undef",
              }));
}


TEST(BcovUserCalls, OursOnlyFunctionRefOverflowAndSeparateWithoutChildren) {
    // function_ref() and children(separate=) are ours: a named argument then
    // two positionals overflow the parameters; a separating forward with no
    // children, or at top level, contributes nothing.
    EXPECT_EQ(run("function f(a, b) = [a, b];\n"
                  "echo(function_ref(\"f\")(b = 1, 2, 3));\n"
                  "module cs() { union() children(separate = true); }\n"
                  "cs();\n"
                  "children(separate = true);\n"),
              (std::vector<std::string>{"WARNING: Too many unnamed arguments supplied", "ECHO: [2, 1]"}));
}

TEST(BcovVm, DollarDefaultsDuplicateParametersAndRandsUnderWrappers) {
    // RC1: the same echoes. A repeated parameter name binds every copy.
    EXPECT_EQ(run("function fd($a = 2, b) = [$a, b];\necho(fd(), fd(b = 1));\n"
                  "module md($a = 3) echo($a);\nmd();\n"
                  "function dd($x, $x) = $x;\necho(dd(5));\n"
                  "function de(x, x) = x;\necho(de(6));\n"
                  "module dm($y, $y) echo($y);\ndm(7);\n"),
              (std::vector<std::string>{"ECHO: [2, undef], [2, 1]", "ECHO: 3", "ECHO: 5", "ECHO: 6", "ECHO: 7"}));
    // rands() under a transform, a nested transform, color(), a modifier and
    // render(): each node is built, and RC1 places all five cubes at x 0..1.
    Evaluated e = evalSrc("module r() {\n"
                          "    translate([rands(0, 0, 1)[0], 0, 0]) cube(1);\n"
                          "    translate([1, 0, 0]) translate([rands(0, 0, 1)[0], 0, 0]) cube(1);\n"
                          "    color(\"red\") translate([rands(0, 0, 1)[0], 0, 0]) cube(1);\n"
                          "    # translate([rands(0, 0, 1)[0], 0, 0]) cube(1);\n"
                          "    render() translate([rands(0, 0, 1)[0], 0, 0]) cube(1);\n"
                          "}\nr();\n");
    double volume = 0, minX = 1e9, maxX = -1e9;
    for (const ColoredBody& b : e.bodies) {
        if (!b.body) continue;
        volume += b.body->Volume();
        minX = std::min(minX, b.body->BoundingBox().min.x);
        maxX = std::max(maxX, b.body->BoundingBox().max.x);
    }
    EXPECT_EQ(minX, 0);
    EXPECT_EQ(maxX, 2);
    EXPECT_NEAR(volume, 5, 1e-9);  // five unit cubes, not yet unioned
}

TEST(BcovVm, AssertWithAnExtraArgumentWarnsThenFails) {
    std::vector<std::string> log;
    try {
        evalSrc("module a() assert(false, \"msg\", 3);\na();\n",
                [&](const std::string& m) { log.push_back(m.substr(0, m.find(" in file "))); });
    } catch (const std::exception& e) {
        log.push_back(std::string(e.what()).substr(0, std::string(e.what()).find(" in file ")));
    }
    EXPECT_EQ(log, (std::vector<std::string>{"WARNING: Too many unnamed arguments supplied",
                                             "ERROR: Assertion 'false' failed: \"msg\""}));
}

TEST(BcovFunctionBuiltins, ZeroTurnsEmptyOrdSearchShapesUnorderedLookupAndBadChr) {
    EXPECT_EQ(run("echo(sin(180), sin(-180), cos(90), cos(270), sin(0));"
                  "echo(ord(\"\"), pow(0, 2), pow(0, -1));"
                  "echo(search(\"a\", \"aba\", 0), search([5, 1], [1, 2]), search(\"a\", [[\"a\"], [1], \"b\"], 0, 1));"
                  "echo(search(match_value = \"a\", string_or_vector = \"abc\"), search(\"x\", [\"a\", [\"x\"]], 0, 0));"
                  "echo(lookup(1.5, [[3, 30], [2, 20], [0, 0]]), lookup(2.5, [[3, 30], [2, 20], [4, 40]]));"
                  "echo(cross([1, \"a\", 0], [0, 1, 0]), cross([0/0, 0, 0], [1, 0, 0]));"
                  "echo(chr(0), chr(55296), chr(1114112), chr(65));"),
              (std::vector<std::string>{
                  "ECHO: 0, 0, 0, 0, 0",
                  "ECHO: undef, 0, inf",
                  "WARNING: Invalid entry in search vector at index 0, required number of values in the entry: 2. Invalid entry: [\"a\"]",
                  "ECHO: [[0, 2]], [[], 0], []",
                  "WARNING: Invalid entry in search vector at index 0, required number of values in the entry: 1. Invalid entry: \"a\"",
                  "ECHO: [0], []",
                  "ECHO: 15, 25",
                  "WARNING: Invalid value in parameter vector for cross()",
                  "WARNING: Invalid value (NaN) in parameter vector for cross()",
                  "ECHO: undef, undef",
                  "ECHO: \"\", \"\", \"\", \"A\"",
              }));
}


TEST(BcovSvgImport, WhitespaceQuotingBadTransformArgsPageUnitsAndAspectRatios) {
    // Each checked against RC1, except k1's arc with ry=0, which follows the
    // SVG spec (a straight line) where RC1 puts a vertex at the origin: RC1
    // gives 7.25 there. The rest: tab/newline/CR in attributes, single quotes,
    // T with no Q before it, an empty polygon, a <use>/<image>/unnamed shape
    // in <defs>, wrong argument counts for transforms, a hidden <image>, a
    // percent/em page with no viewBox, a negative viewBox, malformed
    // preserveAspectRatio values, and a width with a leading space.
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\"><rect x=\"20\" width=\"1\" height=\"1\"/><rect x='0' width=\"2\" height=\"1\"/><path d=\"M0 3\tL1 3\nL1 4\rz\"/><path d=\"M0 6 T 2 8 L 0 8 z\"/><path d=\"M3 0 A 1 0 0 0 1 5 2 L 3 2 z\"/><polygon points=\"\"/><defs><rect width=\"9\" height=\"9\"/><use href=\"#q\"/><image width=\"1\" height=\"1\"/></defs></svg>"), 7.5, 0, -8, 21, 0); // k1
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\"><rect x=\"20\" width=\"1\" height=\"1\"/><rect transform=\"scale(1 2 3)\" width=\"1\" height=\"1\"/><rect transform=\"rotate(1 2)\" x=\"2\" width=\"1\" height=\"1\"/><rect transform=\"skewX(1 2)\" x=\"4\" width=\"1\" height=\"1\"/><rect transform=\"skewY(1 2)\" x=\"6\" width=\"1\" height=\"1\"/><g style=\"display:none\"><image width=\"1\" height=\"1\"/></g></svg>"), 5, 0, -1, 21, 0); // k2
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10%\" height=\"2em\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 1, 20, -1, 21, 0); // k3
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10\" height=\"10\" viewBox=\"0 0 5 -5\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 1, 20, 2.528, 21, 3.528); // k4
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10\" height=\"10\" viewBox=\"0 0 40 5\" preserveAspectRatio=\"xMidYMi\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 0.0078, 1.764, 1.896, 1.852, 1.984); // k5
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10\" height=\"10\" viewBox=\"0 0 40 5\" preserveAspectRatio=\"yMidxMid\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 0.0078, 1.764, 1.896, 1.852, 1.984); // k6
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10\" height=\"10\" viewBox=\"0 0 40 5\" preserveAspectRatio=\"xMidXMid\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 0.0078, 1.764, 1.896, 1.852, 1.984); // k7
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\"10\" height=\"10\" viewBox=\"0 0 40 5\" preserveAspectRatio=\"xMidYFoo\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 0.0078, 1.764, 1.896, 1.852, 1.984); // k8
    expectSvg(importSvg("<svg xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" width=\" 10\" height=\"10\"><rect x=\"20\" width=\"1\" height=\"1\"/></svg>"), 1, 20, 2.528, 21, 3.528); // k9
}

// A step too small to move the start (1 at 1e17, where doubles are 16
// apart) used to leave the walk stuck, hanging uncancellably. It now
// stops at the range's element count, as OpenSCAD 2026.11-RC1 does:
// 97 elements, and 1 for [1e17:1:1e17+3] (whose end rounds to the start).
TEST(BcovExprEval, ARangeWhoseStepCannotMoveItsStartEndsAtItsCount) {
    EXPECT_EQ(run("x = [for (i = [1e17:1:1e17+96]) i]; echo(len(x), x[96]);"
                  "for (i = [1e17:1:1e17+3]) echo(i);"),
              (std::vector<std::string>{"ECHO: 97, 1e+17", "ECHO: 1e+17"}));
}

// Nested echo() children at top level re-enter the VM once each with no
// call running and a children-list chunk (no selfDecl): the native-depth
// guard then had no node to report at and dereferenced null. Audit
// F-c0a08b6f5a.
TEST(BcovExprEval, NativeDepthGuardWithNoCallRunningReportsInsteadOfCrashing) {
    std::string src;
    for (int i = 0; i < 60; ++i) src += "echo(1) ";
    src += "cube(1);";
    try {
        evalSrc(src);
        FAIL() << "expected the native depth guard to stop the script";
    } catch (const EvalError& e) {
        EXPECT_NE(std::string(e.what()).find("Recursion too deep (native call stack)"), std::string::npos) << e.what();
    }
}
