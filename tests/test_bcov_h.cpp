// Branch coverage: function built-ins, Value/OscRange/IterableValues, the debug REPL and the
// evaluator's debug checkpoints, the profile's calling tree, coverage reports and CSS colours.

#include "cli_lib.hpp"
#include "openscad_cpp_evaluator/coverage.hpp"
#include "openscad_cpp_evaluator/css_colors.hpp"
#include "openscad_cpp_evaluator/debug_repl.hpp"
#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/function_builtins.hpp"
#include "openscad_cpp_evaluator/value.hpp"
#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <csignal>
#include <fstream>
#include <latch>
#include <map>
#include <sstream>
#include <thread>
#if defined(_WIN32)
#include <io.h>
#else
#include <unistd.h>
#endif

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

using Lines = std::vector<std::string>;

// Everything the script prints, without the " in file ..., line N" endings.
Lines printed(const std::string& code) {
    Lines log;
    evalSrc(code, [&](const std::string& m) { log.push_back(m.substr(0, m.find(" in file "))); });
    return log;
}

struct Case {
    const char* code;
    Lines expected;
};
void check(const std::vector<Case>& cases) {
    for (const Case& c : cases) EXPECT_EQ(printed(c.code), c.expected) << c.code;
}

std::string writeScript(const std::string& name, const std::string& code) {
    const auto path = tempPath(name);
    std::ofstream(path) << code;
    return path.generic_string();
}
std::string fileName(const std::string& path) { return std::filesystem::path(path).filename().string(); }

} // namespace

// -- function built-ins ----------------------------------------------------
// Expected values and texts in this section are OpenSCAD 2026.11-RC1's own.

TEST(BcovFunctions, CrossChecksEachElementOfBothVectors) {
    check({
        {"echo(cross([1,\"a\"], [2,3]));", {"ECHO: 3"}}, // in 2D anything but a number counts as 0
        {"echo(cross([1,2,3], [1,2,\"a\"]));",
         {"WARNING: Invalid value in parameter vector for cross()", "ECHO: undef"}},
        {"echo(cross([1,2,3], [1,2,0/0]));",
         {"WARNING: Invalid value (NaN) in parameter vector for cross()", "ECHO: undef"}},
        {"echo(cross([1,2,3], [1,1/0,3]));",
         {"WARNING: Invalid value (INF) in parameter vector for cross()", "ECHO: undef"}},
    });
}

TEST(BcovFunctions, TrigOfANonFiniteAngleIsNan) {
    check({{"echo(sin(1/0), cos(-1/0), tan(0/0));", {"ECHO: nan, nan, nan"}}});
}

TEST(BcovFunctions, TanOfAnOddHalfTurnIsNegativeZero) {
    // Only 1/x can tell -0 from 0.
    check({{"echo(1/tan(180), 1/tan(360), 1/tan(-180));", {"ECHO: -inf, inf, -inf"}}});
}

TEST(BcovFunctions, SearchForTextHandlesEmptyStrings) {
    check({
        {"echo(search(\"\", [[\"a\",1]]), search(\"\", \"abc\"));", {"ECHO: [], []"}},
        {"echo(search(\"\", [7]));", {"ECHO: []"}}, // nothing to look for: the entries are not checked
        {"echo(search(\"a\", [[\"\",1], [\"a\",2]]));", {"ECHO: [1]"}},
    });
}

TEST(BcovFunctions, LookupSkipsRowsWithoutANumericKey) {
    check({{"echo(lookup(1, [[0,0], [\"a\",5], [2,20]]));", {"ECHO: 10"}}});
}

TEST(BcovFunctions, ChrOfAFractionBelowOneIsEmpty) {
    check({{"echo(chr(0.5), chr([65, 0.5, 66]), chr(1.5) == chr(1));", {"ECHO: \"\", \"AB\", true"}}});
}

TEST(BcovFunctions, HasKeyWithAMissingArgumentIsUndef) {
    const auto log = printed("a = object(x=1); echo(has_key(a), has_key(), has_key(a, \"x\"));");
    ASSERT_FALSE(log.empty());
    EXPECT_EQ(log.back(), "ECHO: undef, undef, true");
}

TEST(BcovFunctions, TextmetricsOfANonStringMeasuresNothing) {
    const auto log = printed("echo(textmetrics(text=5).advance);");
    ASSERT_FALSE(log.empty());
    EXPECT_EQ(log.back(), "ECHO: [0, 0]");
}

// Our own error: OpenSCAD 2026.11-RC1 aborts on this one.
TEST(BcovFunctions, RandsRefusesMoreResultsThanAListCanHold) {
    check({{"echo(rands(0, 1, 1e300));", {"ERROR: rands() cannot create 1e+300 results", "ECHO: undef"}}});
}

TEST(BcovFunctions, LinearSolveRefusesWhatIsNotAMatrix) {
    const std::string notMatrix = "WARNING: linear_solve() requires a matrix of numbers";
    const std::string notFinite = "WARNING: linear_solve() matrix contains a non-finite value";
    const std::string badRhs =
        "WARNING: linear_solve() right-hand side must be a vector of 2 numbers, or a matrix with that many rows";
    check({
        {"echo(linear_solve([]));", {notMatrix, "ECHO: undef"}},
        {"echo(linear_solve([[], []]));", {notMatrix, "ECHO: undef"}},
        {"echo(linear_solve([[1,0], [0,1/0]]));", {notFinite, "ECHO: undef"}},
        {"echo(linear_solve([[1,0], [0,1]], 5));", {badRhs, "ECHO: undef"}},
        {"echo(linear_solve([[1,0], [0,1]], []));", {badRhs, "ECHO: undef"}},
        {"echo(linear_solve([[1,0], [0,1]], [[1,2]]));", {badRhs, "ECHO: undef"}}, // one row, not two
        {"echo(linear_solve([[1,0], [0,2]], [[1,2], [4,6]]).x);", {"ECHO: [[1, 2], [2, 3]]"}},
    });
}

TEST(BcovFunctions, TheGenericEntryPointLeavesOtherNamesAlone) {
    // object() has a route of its own, and must not be mistaken for a built-in this one runs.
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* call = exprSrc("object(a=1)", ast);
    Evaluator ev;
    EXPECT_EQ(builtinFnIdFor("object"), BuiltinFnId::None);
    EXPECT_TRUE(std::holds_alternative<std::monostate>(evalBuiltinFunction(ev, "object", CallArgs{}, *call)));
}

TEST(BcovFunctions, OrdOfACharacterCutShortIsUndef) {
    // The first two bytes of a four-byte character.
    std::vector<std::string> log;
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* call = exprSrc("ord(\"x\")", ast);
    Evaluator ev([&](const std::string& m) { log.push_back(m.substr(0, m.find(" in file "))); });
    const auto ord = [&](const std::string& s) {
        CallArgs args;
        args.setPositional(0, Value{s});
        return fmtValue(evalBuiltinFunction(ev, "ord", args, *call));
    };
    EXPECT_EQ(ord("\xF0\x9F\x98\x80"), "128512");
    EXPECT_TRUE(log.empty());
    EXPECT_EQ(ord("\xF0\x9F"), "undef");
    EXPECT_EQ(log, Lines{"WARNING: ord() argument '\xF0\x9F' is not a valid utf8 string"});
}

// Value is a public type, so a host can hand over a null list, object or function. It is
// never followed: it is not a list (or object, or function), and holds nothing.
TEST(BcovFunctions, ANullListObjectOrFunctionIsNotOne) {
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* call = exprSrc("f()", ast);
    Evaluator ev;
    const Value one{makeList({Value{1.0}})}, list{ListPtr{}}, object{ObjectPtr{}}, function{ClosurePtr{}};
    const Value name{std::string("a")}, num{1.0};
    const struct {
        const char* function;
        std::vector<Value> args;
        const char* expected;
    } cases[] = {
        {"is_list", {list}, "false"},
        {"is_object", {object}, "false"},
        {"is_function", {function}, "false"},
        {"is_module", {function}, "false"},
        {"len", {list}, "undef"},
        {"len", {object}, "undef"},
        {"chr", {list}, "\"\""},
        {"has_key", {object, name}, "undef"},
        {"max", {list}, "undef"},
        {"linear_solve", {list}, "undef"},
        {"linear_solve", {Value{makeList({list})}}, "undef"},
        {"lookup", {num, Value{makeList({list})}}, "undef"},
        {"search", {num, list}, "[]"},
        {"search", {num, Value{makeList({list, one})}}, "[1]"},
        {"search", {name, Value{makeList({list})}}, "[]"},
        {"search", {list, one}, "undef"},
        {"concat", {list, num}, "[[], 1]"},
        {"concat", {num, list, num}, "[1, [], 1]"},
    };
    for (const auto& c : cases) {
        CallArgs args;
        for (size_t i = 0; i < c.args.size(); ++i) args.setPositional(static_cast<int>(i), c.args[i]);
        EXPECT_EQ(fmtValue(evalBuiltinFunction(ev, c.function, args, *call)), c.expected) << c.function;
    }
    for (const Value& arg : {list, object, Value{makeList({list})}})
        EXPECT_TRUE(std::holds_alternative<std::monostate>(mergeObjectArgs(ev, {{std::nullopt, arg}}, nullptr)));
}

// -- values ----------------------------------------------------------------

TEST(BcovValues, ANullPointerIsNeverFollowed) {
    // As above, for the value operations.
    const Value one{makeList({Value{1.0}})}, list{ListPtr{}}, object{ObjectPtr{}}, function{ClosurePtr{}};
    const Value real{std::make_shared<const Closure>()};
    const auto undef = [](const Value& v) { return std::holds_alternative<std::monostate>(v); };
    EXPECT_EQ(oscTypeName(function), "function");
    EXPECT_EQ(fmtValue(function), "<function-literal>");
    EXPECT_EQ(fmtValue(object), "{ }");
    EXPECT_FALSE(oscEqual(function, real));
    EXPECT_FALSE(oscEqual(real, function));
    EXPECT_FALSE(truthy(list));
    EXPECT_FALSE(truthy(object));
    EXPECT_TRUE(undef(scale(2, list)));
    EXPECT_TRUE(undef(divScale(list, 2)));
    EXPECT_TRUE(undef(divInto(2, list)));
    EXPECT_TRUE(undef(vecAdd(list, one)));
    EXPECT_TRUE(undef(vecAdd(one, list)));
    EXPECT_TRUE(undef(matmul(list, one)));
    EXPECT_TRUE(undef(matmul(one, list)));
    size_t seen = 0;
    for (const Value& none : {list, object})
        for (const Value& x : expandIterable(none)) seen += 1 + x.index();
    EXPECT_EQ(seen, 0u);
    // `each` keeps whole what is not a list.
    std::vector<Value> out;
    appendEachInto(out, list);
    ListBuilder built;
    built.appendEach(list);
    EXPECT_EQ(fmtValue(Value{makeList(out)}), "[[]]");
    EXPECT_EQ(fmtValue(Value{built.finish()}), "[[]]");
    EXPECT_EQ(fmtValue(Value{listPrepend({Value{1.0}}, nullptr)}), "[1]");
}

TEST(BcovValues, AFunctionValueThatNamesNothingStillPrints) {
    EXPECT_EQ(fmtValue(Value{std::make_shared<const Closure>()}), "<function-literal>");
}

TEST(BcovValues, AListWithNoBufferOfItsOwnGrowsAtEitherEnd) {
    const auto empty = std::make_shared<const ValueList>();
    EXPECT_EQ(fmtValue(Value{listAppend(empty, {Value{1.0}, Value{2.0}})}), "[1, 2]");
    EXPECT_EQ(fmtValue(Value{listPrepend({Value{1.0}, Value{2.0}}, empty)}), "[1, 2]");
    EXPECT_EQ(fmtValue(Value{empty}), "[]");
}

TEST(BcovValues, RangesThatYieldNothingAreEqual) {
    // OpenSCAD compares element counts first, so what an empty range was written as is lost.
    check({
        {"echo([0/0:1:5] == [5:1:0], [0:1:0/0] == [5:1:0], [5:0:0] == [5:1:0]);", {"ECHO: true, true, true"}},
        {"echo([0:1:2] == [5:1:0], [5:1:0] == [0:1:2]);", {"ECHO: false, false"}},
        {"echo([0:1:2] == [0:1:2], [0:1:2] == [1:1:2], [0:1:2] == [0:0.5:2], [0:1:2] == [0:1:3]);",
         {"ECHO: true, false, false, false"}},
    });
}

TEST(BcovValues, AnObjectNeverEqualsAnythingButAnObject) {
    check({{"a = object(x=1); echo(a == 5, 5 == a, a == object(x=1), a == object(y=1));",
            {"ECHO: false, false, true, false"}}});
}

TEST(BcovValues, ThreadsThatIndexOneObjectAtOnceFindTheSameMembers) {
    // Large enough that every thread is still building its index when the first is done.
    std::vector<std::pair<std::string, Value>> members;
    for (int i = 0; i < 20000; ++i) members.emplace_back("k" + std::to_string(i), Value{static_cast<double>(i)});
    for (int round = 0; round < 5; ++round) {
        const ValueObject object(members);
        std::vector<const Value*> found(4);
        std::latch start(4);
        std::vector<std::thread> threads;
        for (size_t t = 0; t < found.size(); ++t)
            threads.emplace_back([&, t] {
                start.arrive_and_wait();
                found[t] = object.find("k12345");
            });
        for (std::thread& t : threads) t.join();
        EXPECT_EQ(found, std::vector<const Value*>(4, &object.items[12345].second));
    }
}

TEST(BcovValues, AnObjectIsTrueOnlyWithMembers) {
    check({{"echo(object() ? 1 : 2, object(a=1) ? 1 : 2);", {"ECHO: 2, 1"}}});
}

TEST(BcovValues, FunctionAndModuleValuesAreEqualOnlyToThemselves) {
    check({
        {"function f() = 1; function g() = 2;"
         "echo(function_ref(\"f\") == function_ref(\"f\"), function_ref(\"f\") == function_ref(\"g\"));",
         {"ECHO: true, false"}},
        {"module a() cube(1); module b() cube(1);"
         "echo(module_ref(\"a\") == module_ref(\"a\"), module_ref(\"a\") == module_ref(\"b\"));",
         {"ECHO: true, false"}},
    });
}

TEST(BcovValues, AnUndefinedOperationNamesAModuleOperand) {
    check({{"module a() cube(1); echo(module_ref(\"a\") + 1);",
            {"WARNING: undefined operation (module + number)", "ECHO: undef"}}});
}

TEST(BcovValues, ListProductsNameTheElementThatDoesNotMultiply) {
    check({
        {"echo([1,2] * [[1,2], 3]);", {"WARNING: Matrix must be rectangular. Problem at row 1", "ECHO: undef"}},
        {"echo([1] * []);", {"WARNING: Multiplication is undefined on empty vectors", "ECHO: undef"}},
        {"echo([1,2] * [1,\"a\"]);", {"WARNING: undefined operation (number * string)", "ECHO: undef"}},
    });
}

TEST(BcovValues, DividingAListLeavesUndefWhereAnElementIsNotANumber) {
    check({{"echo([\"a\",4] / 2, 2 / [\"a\",4]);", {"ECHO: [undef, 2], [undef, 0.5]"}}});
}

TEST(BcovValues, AnEscapeWithACharacterThatIsNotAHexDigitIsUndefined) {
    // '/' and ' ' sort before the digits, ':' between them and the letters, 'G' after F.
    for (const char* tail : {"x/1", "x4:", "u00 1", "x4G", "x4g", "x4@"}) {
        int undefined = 0;
        EXPECT_EQ(unescapeStringLiteral(std::string("\\") + tail, &undefined), tail);
        EXPECT_EQ(undefined, 1) << tail;
    }
    check({{"echo(\"\\x4:\");", {"WARNING: Undefined escape sequence", "ECHO: \"x4:\""}}});
}

TEST(BcovValues, SubnormalNumbersRoundOnTheirSeventhDigit) {
    EXPECT_EQ(formatNumber(1.2345654e-310), "1.23457e-310");
    EXPECT_EQ(formatNumber(1.2345644e-310), "1.23456e-310");
}

TEST(BcovValues, EachOfAnEmptyListAddsNothing) {
    check({{"echo([each [1,2], each []], [each [], 1, each []], [1, each []]);", {"ECHO: [1, 2], [1], [1]"}}});
}

TEST(BcovValues, AppendEachIntoCopiesAListsElements) {
    std::vector<Value> out{Value{1.0}};
    appendEachInto(out, Value{makeList({Value{2.0}, Value{makeList({Value{3.0}})}})});
    EXPECT_EQ(fmtValue(Value{makeList(out)}), "[1, 2, [3]]");
}

TEST(BcovValues, OnlyValuesOfOneOrderedTypeAreComparable) {
    const Value b{true}, n{1.0}, s{std::string("a")}, l{makeList({Value{1.0}})};
    EXPECT_TRUE(oscComparable(b, b));
    EXPECT_FALSE(oscComparable(b, n));
    EXPECT_FALSE(oscComparable(n, b));
    EXPECT_TRUE(oscComparable(n, n));
    EXPECT_FALSE(oscComparable(n, s));
    EXPECT_TRUE(oscComparable(s, s));
    EXPECT_TRUE(oscComparable(l, l));
    EXPECT_FALSE(oscComparable(l, n));
    EXPECT_TRUE(oscComparable(Value{OscRange{}}, Value{OscRange{}}));
    EXPECT_FALSE(oscComparable(Value{OscRange{}}, l));
}

TEST(BcovValues, ListAtThrowsPastTheEnd) {
    const ListPtr l = makeList({Value{7.0}});
    EXPECT_EQ(std::get<double>(l->items.at(0)), 7.0);
    EXPECT_THROW(l->items.at(1), std::out_of_range);
}

TEST(BcovValues, ADeepListWithScalarsBesideItsNestingIsFreedWhole) {
    // Past 64 levels a dying list sets its nested elements aside; what is not nested dies in place.
    ListPtr leaf = makeList({Value{1.0}});
    const std::weak_ptr<const ValueList> alive = leaf;
    Value v{std::move(leaf)};
    for (int i = 0; i < 300; ++i) v = Value{makeList({Value{1.0 * i}, v, Value{std::string("x")}})};
    ASSERT_FALSE(alive.expired());
    v = Value{};
    EXPECT_TRUE(alive.expired());
}

namespace {
std::string joined(const IterableValues& it) {
    std::string s;
    for (const Value& v : it) s += fmtValue(v) + " ";
    return s;
}
} // namespace

TEST(BcovValues, IteratingWalksEveryKindOfSource) {
    EXPECT_EQ(joined(expandIterable(Value{})), "");
    EXPECT_EQ(joined(expandIterable(Value{makeList({Value{1.0}, Value{true}})})), "1 true ");
    EXPECT_EQ(joined(expandIterable(Value{std::string("ab")})), "\"a\" \"b\" ");
    EXPECT_EQ(joined(expandIterable(Value{OscRange{3, -1, 1}})), "3 2 1 ");
}

TEST(BcovValues, ARangeStopsAtItsEndEvenBelowItsMaximumCount) {
    const IterableValues it(0, 1, 2.5, 100);
    EXPECT_EQ(it.size(), 3u);
    EXPECT_EQ(joined(it), "0 1 2 ");
    const IterableValues still(1, 0, 5, 3); // a zero step reaches nothing
    EXPECT_EQ(still.size(), 0u);
    EXPECT_EQ(joined(still), "");
}

TEST(BcovValues, AListIsIndexedInPlace) {
    const ListPtr list = makeList({Value{4.0}, Value{true}});
    EXPECT_EQ(&expandIterable(Value{list})[1], &list->items[1]);
    EXPECT_EQ(fmtValue(expandIterable(Value{std::string("ab")})[1]), "\"b\"");
}

TEST(BcovValues, ARangeIndexedOutOfOrderRestartsFromItsStart) {
    const IterableValues it = expandIterable(Value{OscRange{10, 5, 40}});
    for (const auto& [i, want] : std::vector<std::pair<size_t, double>>{{0, 10}, {3, 25}, {3, 25}, {1, 15}, {6, 40}}) {
        EXPECT_EQ(std::get<double>(it[i]), want) << i;
    }
}

// -- CSS colours -------------------------------------------------------------

TEST(BcovColors, AnUnknownXkcdNameIsNotAColor) {
    EXPECT_FALSE(parseColor("xkcd:nosuch"));
    EXPECT_FALSE(parseColor("xkcd:aliceblue")); // a CSS name, not one of the survey's; as OpenSCAD
    EXPECT_TRUE(parseColor("aliceblue"));
}

TEST(BcovColors, ExportColorsFallBackToWhite) {
    EXPECT_EQ(cssColor("nosuch", 0.5), (std::array<double, 4>{1.0, 1.0, 1.0, 0.5}));
    EXPECT_EQ(cssColor("#f00", 0.5), (std::array<double, 4>{1.0, 0.0, 0.0, 0.5}));
}

// -- the debug REPL ------------------------------------------------------------

namespace {

std::string joinLines(const Lines& lines) {
    std::string s;
    for (const std::string& l : lines) s += l + "\n";
    return s;
}

struct Session {
    int exitCode = -1;
    std::string out;
    std::string stops; // "main:2 lib:1 ...": where it paused, in order; a file is what `names` calls it
};

// Runs `script` under the CLI's --debug with `commands` typed at its prompts.
Session debugSession(const std::string& script, const Lines& commands,
                     const std::map<std::string, std::string>& names = {}) {
    const std::string stl = tempPath("dbg_out.off").generic_string();
    std::istringstream in(joinLines(commands));
    std::ostringstream out, err;
    Session s;
    s.exitCode = runCli({script, "-o", stl, "--debug"}, in, out, err);
    std::filesystem::remove(stl);
    s.out = out.str();
    std::istringstream lines(s.out);
    const std::string hit = "Breakpoint hit at ";
    for (std::string line; std::getline(lines, line);) {
        if (line.rfind(hit, 0) != 0) continue;
        const size_t colon = line.rfind(':');
        const std::string file = line.substr(hit.size(), colon - hit.size());
        const auto name = names.find(file);
        s.stops += (name != names.end() ? name->second : file == fileName(script) ? "main" : file) +
                   line.substr(colon) + " ";
    }
    return s;
}

// A REPL driven by hand, for what no script run by the CLI brings about.
struct Repl {
    std::string script = writeScript("repl.scad", "a = 1;\nb = 2;\nc = 3;\n");
    std::istringstream in;
    std::ostringstream out;
    DebugRepl repl;
    explicit Repl(const Lines& commands) : in(joinLines(commands)), repl(script, in, out) {}
    ~Repl() { std::filesystem::remove(script); }
    DebugAction hook(int line, const std::string& origin, bool exprLevel = false, int depth = 0,
                     const std::vector<CallStackFrame>& stack = {}, size_t frames = 0) {
        return repl.debugHook(line, depth, /*forced=*/false, exprLevel, origin, stack,
                              [&] { return std::vector<DebugFrame>(frames); });
    }
    bool said(const std::string& text) const { return out.str().find(text) != std::string::npos; }
};

// Assignments run before the statements around them, so line 4 comes first. The bodies of the
// ifs, on lines 3 and 8, each have a marker of their own that is not a statement.
const char* const kStepScript = "function f(x) = x + 1;\n" // 1
                                "if (f(1) > 0)\n"         // 2
                                "    cube(2);\n"          // 3
                                "y = 3; z = 4;\n"         // 4
                                "w();\n"                  // 5
                                "module w() {\n"          // 6
                                "    if (y > 0)\n"        // 7
                                "        cube(y);\n"      // 8
                                "    sphere(y);\n"        // 9
                                "}\n"                     // 10
                                "sphere(1);\n";           // 11

} // namespace

TEST(BcovRepl, StepVisitsEveryStatementOnce) {
    const std::string script = writeScript("step.scad", kStepScript);
    Lines commands(10, "step");
    commands.front() = "run";
    const Session s = debugSession(script, commands);
    EXPECT_EQ(s.exitCode, 0);
    EXPECT_EQ(s.stops, "main:4 main:2 main:1 main:3 main:5 main:7 main:8 main:9 main:11 ");
    std::filesystem::remove(script);
}

TEST(BcovRepl, NextFinishAndBreakpointsPassOverABodysMarker) {
    const std::string script = writeScript("next.scad", kStepScript);
    EXPECT_EQ(debugSession(script, {"run", "next", "next", "next", "next", "next"}).stops,
              "main:4 main:2 main:3 main:5 main:11 ");
    // One pass through line 3 is one stop there.
    EXPECT_EQ(debugSession(script, {"break 3", "run", "continue", "continue"}).stops, "main:4 main:3 ");
    const Session fin = debugSession(script, {"break 1", "run", "continue", "finish", "print y", "continue"});
    EXPECT_EQ(fin.stops, "main:4 main:1 main:3 ");
    EXPECT_NE(fin.out.find("Value returned is $1 = 2\n"), std::string::npos);
    EXPECT_NE(fin.out.find("$2 = 3\n"), std::string::npos);
    std::filesystem::remove(script);
}

TEST(BcovRepl, ChildStopsInTheCallerWhenTheModuleRunsNoChildren) {
    const std::string script = writeScript("child.scad", kStepScript);
    // From line 7, inside w(): past the rest of its body, out to the next line.
    const Session s = debugSession(script, {"break 7", "run", "continue", "child", "child"});
    EXPECT_EQ(s.stops, "main:4 main:7 main:11 "); // the last child, on sphere(1), has nothing to stop at
    EXPECT_EQ(s.exitCode, 0);
    std::filesystem::remove(script);
}

TEST(BcovRepl, StepStopsOnTheSameLineNumberOfAnotherFile) {
    const std::string lib = writeScript("same_line_lib.scad", "module inner(s) {\n    cube(s);\n}\n");
    const std::string script = writeScript("same_line.scad", "use <" + lib + ">\ninner(3);\n");
    const Session s = debugSession(script, {"run", "step", "continue"}, {{fileName(lib), "lib"}});
    EXPECT_EQ(s.stops, "main:2 lib:2 ");
    std::filesystem::remove(lib);
    std::filesystem::remove(script);
}

TEST(BcovRepl, TheFirstStopIsInTheScriptAndNotInAFileItIncludes) {
    const std::string lib = writeScript("first_lib.scad", "a = 1;\nb = 2;\n");
    const std::string script = writeScript("first.scad", "include <" + lib + ">\nc = 3;\ncube(c);\n");
    EXPECT_EQ(debugSession(script, {"run", "print a", "continue"}, {{fileName(lib), "lib"}}).stops, "main:2 ");
    std::filesystem::remove(lib);
    std::filesystem::remove(script);
}

TEST(BcovRepl, QQuitsBeforeTheRun) {
    const std::string script = writeScript("q.scad", "cube(1);\n");
    const Session s = debugSession(script, {"q", "run", "continue"});
    EXPECT_EQ(s.exitCode, 0);
    EXPECT_EQ(s.out.find("Exported"), std::string::npos);
    EXPECT_EQ(s.stops, "");
    std::filesystem::remove(script);
}

TEST(BcovRepl, SettingAVariableToOneCharacterThatIsNoValueGivesUndef) {
    Repl r({"set a=z", "set a=\"", "set a=", "set a=7", "continue"});
    const DebugAction action = r.hook(1, r.script);
    size_t undefs = 0;
    for (size_t at = 0; (at = r.out.str().find("a will be set to undef on resume", at)) != std::string::npos; ++at) ++undefs;
    EXPECT_EQ(undefs, 3u);
    ASSERT_EQ(action.mods.count("a"), 1u);
    EXPECT_EQ(fmtValue(action.mods.at("a")), "7");
}

TEST(BcovRepl, AFrameWithNothingInItSaysSo) {
    // The first line is blank with no command to repeat yet: nothing but another prompt.
    Repl r({"", "info variables", "frame 3", "print a", "child"});
    const DebugAction action = r.hook(1, r.script);
    EXPECT_FALSE(action.stop);
    EXPECT_TRUE(r.said("(scad-dbg) (scad-dbg) No variables in current context.\n"));
    EXPECT_TRUE(r.said("No frame #3 (have 0..0).\n"));
    EXPECT_TRUE(r.said("No symbol \"a\" in current context.\n"));
}

TEST(BcovRepl, CodeWithNoFileNameIsTheScript) {
    Repl r({"backtrace", "frame", "up", "continue"});
    const oscad::Position nowhere{oscad::SharedString(std::string()), 7, 1, 0, 0};
    CallStackFrame call{CallStackFrame::Kind::Module, "m", &nowhere};
    r.repl.requestPause();
    r.hook(2, "", false, 1, {call}, 2);
    EXPECT_TRUE(r.said("Interrupted at " + fileName(r.script) + ":2\n"));
    EXPECT_TRUE(r.said("->   2\tb = 2;\n")); // and lists the script's own line
    EXPECT_TRUE(r.said("#0  m() at " + fileName(r.script) + ":2\n#1  <toplevel> at ?:7\n"));
    EXPECT_TRUE(r.said("(scad-dbg) #1  <toplevel> at ?:7\n")); // up, to a call from code of no known file
}

TEST(BcovRepl, AFrameWhoseCallHasNoPositionIsPlacedInTheScript) {
    // A function the host calls itself has no line that calls it.
    Repl r({"backtrace", "next", "continue"});
    const oscad::Position decl{oscad::SharedString(r.script), 1, 1, 0, 0};
    const CallStackFrame hosted{CallStackFrame::Kind::Function, "f", nullptr, &decl};
    r.hook(2, r.script, false, 1, {hosted}, 2);
    EXPECT_TRUE(r.said("#0  f() at " + fileName(r.script) + ":2\n#1  <toplevel> at " + fileName(r.script) + ":0\n"));
    EXPECT_FALSE(r.said(":3\n"));
    r.hook(3, r.script, false, 1, {hosted}, 2);  // `next` still works from there
    EXPECT_TRUE(r.said("at " + fileName(r.script) + ":3\n"));
}

TEST(BcovRepl, AFrameWithNoDeclarationHasNoCallerToReturnTo) {
    // Stepping over in a library stops back in the script, whoever called it.
    Repl r({"next", "continue"});
    const oscad::Position call{oscad::SharedString(std::string("other.scad")), 5, 1, 0, 0};
    const CallStackFrame frame{CallStackFrame::Kind::Module, "m", &call, nullptr};
    r.repl.requestPause();
    r.hook(1, "lib.scad", false, 1, {frame}, 2);
    const size_t before = r.out.str().size();
    r.hook(6, "other.scad", false, 0);
    EXPECT_EQ(r.out.str().size(), before);  // passed over: nothing says other.scad called lib.scad's code
    r.hook(2, r.script, false, 0);
    EXPECT_GT(r.out.str().size(), before);
}

TEST(BcovRepl, NextOverChildrenDoesNotStopInTheBlockItRuns) {
    const std::string lib = writeScript("over_lib.scad", "module w() {\n    children();\n    sphere(1);\n}\n");
    const std::string script = writeScript("over.scad", "use <" + lib + ">\nw()\n    cube(1);\n");
    const Session s = debugSession(script, {"run", "step", "next", "continue"}, {{fileName(lib), "lib"}});
    // children() runs line 3 of the script at the same depth, and `next` goes on to the library's.
    EXPECT_EQ(s.stops, "main:2 lib:2 lib:3 ") << s.out;
    std::filesystem::remove(lib);
    std::filesystem::remove(script);
}

TEST(BcovRepl, TheFirstStopIsNeverInsideAnExpression) {
    Repl r({"continue"});
    r.hook(1, r.script, /*exprLevel=*/true);
    EXPECT_EQ(r.out.str(), "");
    r.hook(2, r.script);
    EXPECT_TRUE(r.said("Breakpoint hit at " + fileName(r.script) + ":2"));
}

TEST(BcovRepl, AfterQuitNothingPausesUntilTheNextRun) {
    Repl r({"quit", "continue"});
    EXPECT_TRUE(r.hook(1, r.script).stop);
    EXPECT_EQ(r.repl.takePostRunAction(), PostRunAction::Quit);
    const std::string before = r.out.str();
    EXPECT_TRUE(r.hook(2, r.script).stop);
    r.repl.errorBreak(2, "ERROR: late", r.script, {}, [] { return std::vector<DebugFrame>{}; });
    EXPECT_EQ(r.out.str(), before);
    r.repl.prepareForRun();
    EXPECT_FALSE(r.hook(3, r.script).stop);
    EXPECT_TRUE(r.said("Breakpoint hit at " + fileName(r.script) + ":3"));
}

TEST(BcovRepl, ABreakpointInAnImpossiblePathIsKeptAsTyped) {
    const std::string name(5000, 'n'); // longer than any filesystem allows
    Repl r({"break " + name + ":3", "quit"});
    EXPECT_FALSE(r.repl.runPrompt());
    EXPECT_TRUE(r.said("Breakpoint set at " + name + ":3\n"));
}

TEST(BcovRepl, CtrlCPausesAtTheNextStatement) {
    Repl r({"continue", "continue"});
    r.hook(1, r.script); // the first stop
    r.repl.installInterruptHandler();
    std::raise(SIGINT);
    std::signal(SIGINT, SIG_DFL);
    r.hook(3, r.script);
    EXPECT_TRUE(r.said("Interrupted at " + fileName(r.script) + ":3\n"));
}

TEST(BcovRepl, LineEditingReadsCommandsFromStandardInput) {
#if defined(_WIN32)
    const bool terminal = _isatty(0) != 0;
#else
    const bool terminal = isatty(0) != 0;
#endif
    if (terminal) GTEST_SKIP() << "would read the terminal itself";
    Repl r({"break 1"}); // not this
    std::istringstream typed("break 2\n\ninfo breakpoints\n");
    std::streambuf* const old = std::cin.rdbuf(typed.rdbuf());
    r.repl.enableLineEditing();
    const bool run = r.repl.runPrompt();
    std::cin.rdbuf(old);
    std::cin.clear();
    EXPECT_FALSE(run); // the end of the input quits
    EXPECT_TRUE(r.said("\nbreakpoint at " + fileName(r.script) + ":2\n"));
    EXPECT_FALSE(r.said(":1\n"));
}

// -- debug checkpoints -----------------------------------------------------------

namespace {

struct Stop {
    int line;
    bool exprLevel;
    std::vector<DebugFrame> frames;
    std::optional<std::vector<std::pair<std::string, int>>> targets; // lastChildrenPositions()
};

// Evaluates `code` as a file, so that it can use and import libraries, recording every stop.
std::vector<Stop> stopsOf(const std::string& code, const std::function<void(Evaluator&)>& setup = {}) {
    const std::string path = writeScript("stops.scad", code);
    auto ast = oscad::getASTFromFile(path);
    ResolvedUseScopes used = resolveUseScopes(ast, path, [](const std::string&) {});
    std::vector<Stop> stops;
    Evaluator* self = nullptr;
    DebugHooks hooks;
    hooks.debugHook = [&](int line, int, bool, bool exprLevel, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn& frames) {
        stops.push_back({line, exprLevel, frames(), self->lastChildrenPositions()});
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    self = &ev;
    if (setup) setup(ev);
    ev.setUsedFileGlobals(used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
    ev.evaluate(used.processedNodes, ctx, {}, /*generate=*/false);
    std::filesystem::remove(path);
    return stops;
}

const Stop* stopAt(const std::vector<Stop>& stops, int line) {
    for (const Stop& s : stops)
        if (s.line == line && !s.exprLevel) return &s;
    return nullptr;
}

std::vector<int> targetLines(const Stop* s) {
    std::vector<int> lines;
    if (s && s->targets)
        for (const auto& [origin, line] : *s->targets) lines.push_back(line);
    return lines;
}

} // namespace

TEST(BcovDebug, StepToChildAimsAtStatementsAndNotAssignments) {
    const auto stops = stopsOf("module w() { children(); }\n"
                               "w() {\n"
                               "    a = 1;\n"
                               "    cube(a);\n"
                               "    sphere(a);\n"
                               "}\n");
    EXPECT_EQ(targetLines(stopAt(stops, 2)), (std::vector<int>{4, 5}));
}

TEST(BcovDebug, StepToChildOfALibraryModuleAimsAtItsBlock) {
    const std::string lib = writeScript("aim_lib.scad", "module w() { children(); }\n");
    const auto stops = stopsOf("lib = import(\"" + lib + "\");\n"
                               "lib.w()\n"
                               "    cube(1);\n");
    EXPECT_EQ(targetLines(stopAt(stops, 2)), (std::vector<int>{3}));
    std::filesystem::remove(lib);
}

TEST(BcovDebug, ChildrenOutsideAModuleHasNothingToAimAt) {
    const auto stops = stopsOf("children();\n");
    ASSERT_NE(stopAt(stops, 1), nullptr);
    EXPECT_FALSE(stopAt(stops, 1)->targets);
}

TEST(BcovDebug, AnInnerLetHidesTheOuterVariableOnce) {
    const auto stops = stopsOf("function g(q) =\n"
                               "    q;\n"
                               "function f() = let(x = 1) let(x = 2) g(x) + 1;\n"
                               "y = f();\n");
    // Paused in g(), so frame 1 is f() at its call.
    const Stop* in = nullptr;
    for (const Stop& s : stops)
        if (s.frames.size() == 3) in = &s;
    ASSERT_NE(in, nullptr);
    const DebugFrame& f = in->frames[1];
    ASSERT_EQ(f.localScope.count("x"), 1u);
    EXPECT_EQ(fmtValue(f.localScope.at("x")), "2");
    EXPECT_EQ(std::count(f.dynNames.begin(), f.dynNames.end(), "x"), 1);
}

TEST(BcovDebug, WhileADefaultIsEvaluatedTheBodysVariablesAreNotShown) {
    const auto stops = stopsOf("function g(q) =\n"
                               "    q;\n"
                               "function f(b = g(5)) = let(x = 1) b + x;\n"
                               "y = f();\n");
    const Stop* in = stopAt(stops, 2); // in g(), called for f()'s default
    ASSERT_NE(in, nullptr);
    EXPECT_EQ(fmtValue(in->frames.front().localScope.at("q")), "5");
    for (const DebugFrame& frame : in->frames) EXPECT_EQ(frame.localScope.count("x"), 0u);
}

TEST(BcovDebug, WithoutAListOfBreakpointsEveryStopIsReported) {
    const std::string code = "a = 1;\nb = 2;\ncube(a);\n";
    const size_t all = stopsOf(code).size();
    EXPECT_GE(all, 3u);
    EXPECT_EQ(stopsOf(code, [](Evaluator& ev) { ev.setFastContinueBreakpoints(std::nullopt, true); }).size(), all);
    EXPECT_EQ(stopsOf(code, [](Evaluator& ev) {
                  ev.setFastContinueBreakpoints(std::unordered_map<std::string, std::set<int>>{}, true);
              }).size(), 0u);
}

TEST(BcovDebug, AFrameListsOnlyTheDynamicVariablesThatAreSpecial) {
    // evaluate() seeds whatever names the host gives it; only a $-name is a script's to read.
    auto ast = parseSrc("a = 1;");
    const auto scope = oscad::buildScopes(ast);
    std::vector<DebugFrame> frames;
    DebugHooks hooks;
    hooks.debugHook = [&](int, int, bool, bool, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn& getFrame) {
        frames = getFrame();
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx, {{"$t", Value{0.5}}, {"plain", Value{7.0}}, {"", Value{8.0}}}, /*generate=*/false);
    ASSERT_FALSE(frames.empty());
    EXPECT_EQ(fmtValue(frames[0].localScope.at("$t")), "0.5");
    EXPECT_EQ(frames[0].localScope.count("plain"), 0u);
    EXPECT_EQ(frames[0].localScope.count(""), 0u);
}

TEST(BcovDebug, AFunctionCalledOutsideARunShowsItsOwnVariablesOnly) {
    // A host may call a declared function with no script running, so there are no globals to show.
    auto ast = parseSrc("function f(x) = x + 1;");
    const auto scope = oscad::buildScopes(ast);
    std::vector<DebugFrame> frames;
    DebugHooks hooks;
    hooks.debugHook = [&](int, int, bool, bool, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn& getFrame) {
        frames = getFrame();
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    BoundArgs bound;
    bound.set("x", Value{2.0});
    const Value r = ev.evalUserFunctionFromBound("f", static_cast<const oscad::FunctionDeclaration&>(*ast[0]),
                                                 std::move(bound), ctx, nullptr);
    EXPECT_EQ(fmtValue(r), "3");
    ASSERT_EQ(frames.size(), 2u);
    EXPECT_EQ(fmtValue(frames[0].localScope.at("x")), "2");
    EXPECT_TRUE(frames[0].outerScope.empty());
}

TEST(BcovDebug, AForcedStopIsNeverTakenForItsStatementsOwn) {
    // A call's stop is dropped on the line its statement stopped on, unless it is forced.
    auto ast = parseSrc("cube(1);");
    int stops = 0;
    DebugHooks hooks;
    hooks.debugHook = [&](int, int, bool, bool, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn&) {
        ++stops;
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    ev.checkDebug(*ast[0], ctx);
    ev.checkDebug(*ast[0], ctx, /*forced=*/false, /*exprLevel=*/false, /*callSite=*/true);
    EXPECT_EQ(stops, 1);
    ev.checkDebug(*ast[0], ctx, /*forced=*/true, /*exprLevel=*/false, /*callSite=*/true);
    EXPECT_EQ(stops, 2);
}

TEST(BcovDebug, AnErrorBeforeAnythingRanHasAnEmptyFrame) {
    auto ast = parseSrc("cube(1);");
    std::vector<DebugFrame> frames;
    DebugHooks hooks;
    hooks.errorBreak = [&](int, const std::string&, const std::string&, const std::vector<CallStackFrame>&,
                           const DebugFramesFn& getFrame) { frames = getFrame(); };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks);
    EXPECT_THROW(ev.error("too early", *ast[0]), EvalError);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_TRUE(frames[0].locals.empty());
}

// -- the profile's calling tree -----------------------------------------------------

namespace {
// "name@file x calls(callees)" for the tree under `at`, the file being "lib" or "main".
std::string treeOf(const ProfileResult& r, int at, const std::string& libFile) {
    std::string s;
    for (int c : r.paths[static_cast<size_t>(at)].children) {
        const ProfilePathNode& n = r.paths[static_cast<size_t>(c)];
        s += n.name + "@" + (fileName(n.callOrigin) == libFile ? "lib" : "main") + "x" + std::to_string(n.callCount) + "(" +
             treeOf(r, c, libFile) + ")";
    }
    return s;
}
std::string profileTree(const std::string& libCode, const std::string& code) {
    const std::string lib = writeScript("prof_lib.scad", libCode);
    const std::string path = writeScript("prof.scad", "use <" + lib + ">\n" + code);
    auto ast = oscad::getASTFromFile(path);
    ResolvedUseScopes used = resolveUseScopes(ast, path, [](const std::string&) {});
    Evaluator ev(EchoFn{}, nullptr, nullptr, DebugHooks{}, /*profiling=*/true);
    ev.setUsedFileGlobals(used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
    ev.evaluate(used.processedNodes, ctx, {}, /*generate=*/false);
    const std::string tree = treeOf(ev.profileResult.value(), 0, fileName(lib));
    std::filesystem::remove(lib);
    std::filesystem::remove(path);
    return tree;
}
} // namespace

TEST(BcovProfile, CallsOfOneNameFromTwoFilesAreTwoNodes) {
    // wrap() calls leaf() itself, then runs the leaf() the script gave it.
    EXPECT_EQ(profileTree("module leaf() cube(1);\nmodule wrap() { leaf(); children(); }\n", "wrap() leaf();\n"),
              "wrap@mainx1(leaf@libx1()leaf@mainx1())");
}

TEST(BcovProfile, ACallInsideOneOfTheSameNameFromAnotherFileIsNotRecursion) {
    EXPECT_EQ(profileTree("module leaf() children();\nmodule both() leaf() children();\n", "both() leaf() cube(1);\n"),
              "both@mainx1(leaf@libx1(leaf@mainx1()))");
}

TEST(BcovProfile, AHostsOwnCallsAreCountedByNameAndKind) {
    // The calls a host brackets itself have no position, which leaves the name and the kind.
    auto ast = parseSrc("function f() = 1;\nmodule f() cube(1);\na = 1;");
    const auto scope = oscad::buildScopes(ast);
    Evaluator* self = nullptr;
    DebugHooks hooks;
    hooks.debugHook = [&](int, int, bool, bool, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn&) {
        using Kind = CallStackFrame::Kind;
        EvalContext ctx = EvalContext::makeRoot(scope.get());
        const auto enter = [&](size_t decl, Kind kind) { return self->enterUserCall("f", *ast[decl], ctx, nullptr, false, kind); };
        const auto module = enter(1, Kind::Module);
        const auto function = enter(0, Kind::Function);
        unsigned guard = 0;
        self->recordTailCallHop("g", *ast[0], nullptr, guard);
        self->exitUserCallException(function);
        self->exitUserCallException(module);
        self->exitUserCallException(enter(0, Kind::Function));
        return DebugAction{};
    };
    Evaluator ev(EchoFn{}, nullptr, nullptr, hooks, /*profiling=*/true);
    self = &ev;
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx, {}, /*generate=*/false);
    const ProfileResult& r = ev.profileResult.value();
    std::string calls;
    for (const ProfilePathNode& n : r.paths) calls += n.kind + " " + n.name + ":" + std::to_string(n.callLine) + " ";
    // The function inside the module is not the module calling itself, nor is the one after it.
    EXPECT_EQ(calls, " <toplevel>:0 module f:0 function f:0 function f:0 ");
    const auto tail = std::find_if(r.callSites.begin(), r.callSites.end(), [](const CallSiteProfile& s) { return s.name == "g"; });
    ASSERT_NE(tail, r.callSites.end());
    EXPECT_EQ(tail->callCount, 1);
    EXPECT_EQ(tail->callLine, 0);
    EXPECT_EQ(tail->declLine, 1);
}

// -- coverage ---------------------------------------------------------------------

namespace {
CoverageResult cover(const std::string& code) {
    auto ast = parseSrc(code);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    Evaluator ev(EchoFn{}, nullptr, nullptr, {}, false, /*coverage=*/true);
    ev.evaluate(ast, ctx, {}, /*generate=*/false);
    return ev.coverageResult.value();
}
} // namespace

TEST(BcovCoverage, AModifiedStatementCountsOnceWithWhatItHolds) {
    struct {
        const char* code;
        int statements, hit;
    } const cases[] = {
        {"#cube(1);", 1, 1},
        {"#%cube(1);", 1, 1},
        {"#for (i = [0:1]) cube(1);", 2, 2},
        {"#intersection_for (i = [0:1]) cube(1);", 2, 2},
        {"#let (a = 1) cube(a);", 2, 2},
        {"#echo(\"x\") cube(1);", 2, 2},
        {"#assert(true) cube(1);", 2, 2},
        {"#if (true) cube(1);", 2, 2},
        {"#if (false) cube(1);", 2, 1},
        {"#if (true) cube(1); else sphere(1);", 3, 2},
    };
    for (const auto& c : cases) {
        const CoverageResult r = cover(c.code);
        EXPECT_EQ(r.total.statements, c.statements) << c.code;
        EXPECT_EQ(r.total.statements_hit, c.hit) << c.code;
    }
}

TEST(BcovCoverage, OnlyTheFirstStatementOfAnArmStandsForTheArm) {
    const CoverageResult r = cover("if (true) { cube(1); sphere(1); } else { cube(2); sphere(2); }");
    EXPECT_EQ(r.total.statements, 5);
    EXPECT_EQ(r.total.branches, 2);
    EXPECT_EQ(r.total.branches_hit, 1);
}

TEST(BcovCoverage, ACallThroughAnObjectIsAStatementLikeAnyOther) {
    const CoverageResult r = cover("module w() cube(1);\n"
                                   "a = object(m = module_ref(\"w\"));\n"
                                   "a.m();\n");
    EXPECT_EQ(r.total.statements, 3); // the assignment, the call, and cube(1)
    EXPECT_EQ(r.total.statements_hit, 3);
    EXPECT_EQ(r.total.bodies_hit, 1);
}

TEST(BcovCoverage, AFileParsedTwiceIsCountedOnceWithItsHitsAdded) {
    const std::string code = "a = 1;\nif (a > 0) cube(a);\n";
    const auto one = oscad::getASTFromString(code, false, "f.scad");
    const auto two = oscad::getASTFromString(code, false, "f.scad");
    std::vector<const oscad::ASTNode*> roots;
    for (const auto* ast : {&one, &two})
        for (const auto& n : *ast) roots.push_back(n.get());
    CoverageRecorder recorder;
    recorder.hit(*one[0]);
    recorder.hit(*two[0]);
    const CoverageResult r = buildCoverageResult(roots, {}, recorder);
    ASSERT_EQ(r.spans.size(), 3u); // the assignment, the if, and cube(), which is the if's arm
    EXPECT_EQ(r.spans[0].hits, 2u);
    EXPECT_EQ(r.spans[1].hits, 0u);
    EXPECT_FALSE(r.spans[1].arm);
    EXPECT_TRUE(r.spans[2].arm);
    EXPECT_EQ(r.total.statements, 3);
}

TEST(BcovCoverage, ATreeNothingRanInHasNoHits) {
    const auto ast = parseSrc("a = 1; cube(a);");
    const CoverageResult r = buildCoverageResult({ast[0].get(), ast[1].get()}, {}, CoverageRecorder{});
    EXPECT_EQ(r.total.statements, 2);
    EXPECT_EQ(r.total.statements_hit, 0);
}

TEST(BcovCoverage, AFileWithNoneOfAKindIsFullyCoveredInIt) {
    const CoverageFileSummary none;
    for (const double percent : {none.percent(), none.statement_percent(), none.branch_percent(), none.body_percent()})
        EXPECT_EQ(percent, 100);
}
