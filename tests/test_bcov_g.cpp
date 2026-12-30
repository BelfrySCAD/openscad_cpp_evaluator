// The language core: operators, argument binding, calls, children(), imported libraries, the bytecode
// compiler's and VM's rarer paths, and the scope trails. Expected echoes and warnings are OpenSCAD's.
#include "../src/builtins/builtins.hpp"
#include "openscad_cpp_evaluator/bytecode_compiler.hpp"
#include "openscad_cpp_evaluator/coverage.hpp"
#include "openscad_cpp_evaluator/call_args.hpp"
#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/eval_error.hpp"
#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/scope_trail.hpp"
#include "test_helpers.hpp"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>

namespace oscadeval::test {
namespace {

using Log = std::vector<std::string>;

// Everything a script prints, TRACE lines dropped.
Log logOf(const std::string& code) {
    Log log;
    evalSrc(code, [&](const std::string& m) { log.push_back(m.substr(0, m.find("\nTRACE"))); });
    return log;
}

struct Case {
    const char* code;
    Log expected;
};

void expectLogs(const std::vector<Case>& cases) {
    for (const Case& c : cases) EXPECT_EQ(logOf(c.code), c.expected) << c.code;
}

double totalVolume(const Evaluated& e) {
    double v = 0;
    for (const ColoredBody& b : e.bodies) v += b.body->Volume();
    return v;
}

// -- Operators ---------------------------------------------------------

TEST(BcovOperators, OrderingComparesStringsBooleansAndVectors) {
    expectLogs({
        {"echo(\"a\" <= \"a\", true <= true, \"b\" >= \"a\", true >= false, \"a\" >= \"b\");",
         {"ECHO: true, true, true, true, false"}},
        // Vectors compare element by element: the first that differs decides.
        {"echo([2] > [1], [1] > [2], [2,1] < [1,5], [1,2] < [1,2], [1] <= [1], [1] < [1,0]);",
         {"ECHO: true, false, false, false, true, true"}},
        {"echo([[2]] < [[1]], [[1]] < [[2]], [[1],0] < [[1],1]);", {"ECHO: false, true, true"}},
    });
}

TEST(BcovOperators, ANanInAVectorIsLikeAnEqualElement) {
    // Alone it makes all four false; between two vectors the next element, or the length, decides.
    expectLogs({
        {"n = 0/0; echo(n < 1, n > 1, n <= 1, n >= 1);",
         {"ECHO: false, false, false, false"}},
        {"n = 0/0; echo([n] < [1], [n] > [1], [n] <= [1], [n] >= [1]);",
         {"ECHO: false, false, true, true"}},
        {"n = 0/0; echo([n,1] < [1,2], [1,n] > [2], [n] < [1,1], [[n],2] >= [[1],1]);",
         {"ECHO: true, false, true, true"}},
    });
}

TEST(BcovOperators, RangesAreOrdered) {
    // An empty one is least; then begin, step and number of values decide.
    expectLogs({
        {"echo([0:2] < [1:2], [0:2:2] > [0:3], [0:2] < [0:3], [0:2] >= [0:1:2.5]);",
         {"ECHO: true, true, true, true"}},
        {"e = [5:-1:6]; echo(e < [-9:0], [0:2] <= e, e < e, e >= [7:-1:9]);",
         {"ECHO: true, false, false, true"}},
        {"echo([1:0:1] > [0:9], [1:0:1] < [1:2], [1:0:1] <= [1:0:5], [1:0:1] >= [1:0:5]);",
         {"ECHO: true, true, true, true"}},
        {"echo([[0:2]] < [[0:3]], [0:1:2.5] == [0:2], [0:1:3] == [0:2]);",
         {"ECHO: true, true, false"}},
    });
}

TEST(BcovOperators, AWarningNamesTheOperandsAsTheyWereCompared) {
    // `>` and `<=` compare the elements of two vectors the other way round.
    expectLogs({
        {"echo([1] > [\"a\"]);",
         {"WARNING: undefined operation (string < number)\n\tin vector comparison at index 0 in file <string>, line 1",
          "ECHO: undef"}},
        {"echo([1] >= [\"a\"]);",
         {"WARNING: undefined operation (number < string)\n\tin vector comparison at index 0 in file <string>, line 1",
          "ECHO: undef"}},
        {"echo([0,[[1,true]]] <= [0,[[1,undef]]]);",
         {"WARNING: undefined operation (undefined < bool)\n\tin vector comparison at index 1\n\tin vector comparison at index 0\n\tin vector comparison at index 1 in file <string>, line 1",
          "ECHO: undef"}},
        {"echo([[1]] < [1]);",
         {"WARNING: undefined operation (vector < number)\n\tin vector comparison at index 0 in file <string>, line 1",
          "ECHO: undef"}},
        {"echo([1] <= [0:2]);",
         {"WARNING: undefined operation (vector <= range) in file <string>, line 1",
          "ECHO: undef"}},
        {"f = function(x) x; echo(f > f);",
         {"WARNING: operation undefined (function > function) in file <string>, line 1",
          "ECHO: undef"}},
    });
}

TEST(BcovOperators, UndefinedOperandTypesWarnAndGiveUndef) {
    expectLogs({
        {"echo(5 / \"a\");", {"WARNING: undefined operation (number / string) in file <string>, line 1", "ECHO: undef"}},
        {"for (i = [0 : \"a\"]) echo(i);",
         {"WARNING: Unable to convert [0:...:\"a\"] to a range in file <string>, line 1"}},
    });
}

// -- Binding arguments -------------------------------------------------

TEST(BcovArgs, SurplusPositionalArgumentsWarnOncePerCall) {
    const std::string w = "WARNING: Too many unnamed arguments supplied in file <string>, line 1";
    expectLogs({
        {"module m(a) echo(a); m(1, 2, 3);", {w, "ECHO: 1"}},
        {"g = function(a) a; echo(g(1, 2, 3));", {w, "ECHO: 1"}},
        {"function f(a, b) = [a, b]; echo(f(1, 2, 3, 4));", {w, "ECHO: [1, 2]"}},
    });
}

TEST(BcovArgs, ADollarParameterNotPassedIsUndefWithoutAWarning) {
    expectLogs({{"module m($q) echo($q); m(); m(3);", {"ECHO: undef", "ECHO: 3"}}});
}

TEST(BcovArgs, ExtraArgumentsToAReferenceWarnOnce) {
    expectLogs({{"function f(a) = a; r = function_ref(\"f\"); echo(r(1, 2, 3));",
                 {"WARNING: Too many unnamed arguments supplied in file <string>, line 1", "ECHO: 1"}}});
}

TEST(BcovArgs, ChildrenCountIsNotAConfigurationVariable) {
    // The one $-name a call warns about, though it is still set.
    expectLogs({{"module m() echo($children); m($children = 5); m($other = 1);",
                 {"WARNING: variable \"$children\" not specified as parameter in file <string>, line 1", "ECHO: 5", "ECHO: 0"}}});
}

TEST(BcovArgs, ANamedArgumentAfterPositionalOnesOnABuiltinWithNone) {
    // union() takes no positional argument, but $fn still reaches its children:
    // a "cylinder" of four sides, 2 r^2 h.
    Log log;
    auto e = evalSrc("union(5, $fn = 4) cylinder(r = 1, h = 1);", [&](const std::string& m) { log.push_back(m); });
    EXPECT_NEAR(totalVolume(e), 2, 1e-9);
    EXPECT_EQ(log, Log{"WARNING: Too many unnamed arguments supplied in file <string>, line 1"});
}

TEST(BcovArgs, AssertArgumentsNamedTwiceWarn) {
    expectLogs({
        {"assert(true, condition = true);",
         {"WARNING: argument \"condition\" overrides positional argument in file <string>, line 1"}},
        {"assert(condition = true, condition = true, \"m\");",
         {"WARNING: argument \"condition\" supplied more than once in file <string>, line 1"}},
        {"assert(true, \"x\", message = \"y\");",
         {"WARNING: argument \"message\" overrides positional argument in file <string>, line 1"}},
        {"assert(true, $foo = 3); echo(1);", {"ECHO: 1"}},  // $-names never warn
    });
}

// -- Calls -------------------------------------------------------------

TEST(BcovCalls, CallingWhatIsNotAFunctionGivesUndef) {
    const Log log = logOf("function t(x) = [1][0](x); echo([function(a) a + 1][0](4), t(3), [1][0](4));");
    ASSERT_FALSE(log.empty());
    EXPECT_EQ(log.back(), "ECHO: 5, undef, undef");
}

TEST(BcovCalls, ParentModuleCountsModulesNotTheFunctionsBetween) {
    expectLogs({
        {"module a() b(); module b() echo(f(), g()); function f() = parent_module(0); function g() = parent_module(1); a();",
         {"ECHO: \"b\", \"a\""}},
    });
    const Log log = logOf("module a() echo(parent_module(-1)); a();");
    EXPECT_TRUE(anyContains(log, "WARNING: Negative parent module index (-1) not allowed"));
    EXPECT_EQ(log.back(), "ECHO: undef");
}

TEST(BcovCalls, ANestedTailRecursiveFunctionSeesItsModulesVariables) {
    // f is declared inside M, so its tail call keeps M's scope; the surplus
    // arguments warn once per call, not again when they are bound.
    const Log log = logOf(
        "module M(n) { function f(k) = k <= 0 ? n : f(k - 1, 7, 8); function g(k) = k <= 0 ? n : 1 + g(k - 1);"
        " function h() = f(1) + g(2); echo(f(3), g(3), h()); } M(5);");
    // The same by name.
    expectLogs({{"module M(n) { function f(k) = k <= 0 ? n : f(k = k - 1); echo(f(3)); } M(5);", {"ECHO: 5"}}});
    EXPECT_EQ(log.back(), "ECHO: 5, 8, 12");
    EXPECT_EQ(std::count_if(log.begin(), log.end(),
                            [](const std::string& m) { return m.find("Too many unnamed") != std::string::npos; }),
              4);  // f(3) recurses three times, f(1) once
}

TEST(BcovCalls, AModuleValueInADollarVariableIsCalledByName) {
    auto e = evalSrc("$m = module(s) { cube(s); }; $m(2);");
    EXPECT_NEAR(totalVolume(e), 8, 1e-9);
    expectLogs({{"$nope(3);", {"WARNING: Ignoring unknown module '$nope' in file <string>, line 1"}}});
}

TEST(BcovCalls, AVariableReadBeforeItsAssignmentInAModuleIsUnknown) {
    const Log log = logOf("module m() { a = b; b = 1; echo(a, b); } m();");
    ASSERT_EQ(log.size(), 2u);
    EXPECT_NE(log[0].find("WARNING: Ignoring unknown variable \"b\""), std::string::npos);
    EXPECT_EQ(log[1], "ECHO: undef, 1");
}

// -- children() --------------------------------------------------------

TEST(BcovChildren, IndexIsAcceptedByName) {
    expectLogs({{"module p() { children(index = 1); children([2 : -1 : 0]); } p() { echo(0); echo(1); echo(2); }",
                 {"ECHO: 1", "ECHO: 2", "ECHO: 1", "ECHO: 0"}}});
}

TEST(BcovChildren, OutsideAModuleThereAreNone) {
    auto e = evalSrc("children(); children(0); children(separate = true); cube(1);");
    EXPECT_NEAR(totalVolume(e), 1, 1e-9);
}

TEST(BcovChildren, SeparateFalseForwardsOneOperand) {
    // One operand: the difference keeps both cubes. Two: the second is cut from the first.
    const std::string kids = " { cube(2); cube([2, 2, 1]); }";
    EXPECT_NEAR(totalVolume(evalSrc("module d(s) difference() children(separate = s); d(false)" + kids)), 8, 1e-9);
    EXPECT_NEAR(totalVolume(evalSrc("module d(s) difference() children(separate = s); d(true)" + kids)), 4, 1e-9);
    EXPECT_NEAR(totalVolume(evalSrc("module d() difference() children(index = 0); d()" + kids)), 8, 1e-9);
}

TEST(BcovChildren, SeparateFalseInAPlainBlockCountsAsOneChild) {
    expectLogs({{"module n() echo($children); module p(s) { n() { children(separate = s); } }"
                 " p(false) { cube(1); cube(2); } p(true) { cube(1); cube(2); }",
                 {"ECHO: 1", "ECHO: 2"}}});
}

TEST(BcovChildren, TheBlocksVariablesAreSetEachTimeAChildIsDrawn) {
    auto e = evalSrc("module m() { children(0); translate([20, 0, 0]) children(0); } m() { a = 3; b = a + 1; cube(a + b); }");
    EXPECT_NEAR(totalVolume(e), 2 * 343, 1e-9);
}

// -- function_ref() / module_ref() ------------------------------------

TEST(BcovRefs, WrongArgumentsWarnAndGiveUndef) {
    const std::string f = "WARNING: function_ref() takes one argument, a function's name as a string in file <string>, line 1";
    const std::string m = "WARNING: module_ref() takes one argument, a module's name as a string in file <string>, line 1";
    for (const char* args : {"()", "(\"sin\", 1)", "(3)", "(name = \"sin\")"}) {
        const Log fl = logOf(std::string("echo(function_ref") + args + ");");
        EXPECT_EQ(fl.back(), "ECHO: undef") << args;
        EXPECT_TRUE(anyContains(fl, f)) << args;
        const Log ml = logOf(std::string("echo(module_ref") + args + ");");
        EXPECT_EQ(ml.back(), "ECHO: undef") << args;
        EXPECT_TRUE(anyContains(ml, m)) << args;
    }
}

TEST(BcovRefs, ReferencesToTheReferenceFunctionsWork) {
    auto e = evalSrc(
        "module plate(s) cube([s, s, 1]);"
        "fr = function_ref(\"function_ref\"); mr = function_ref(\"module_ref\");"
        "sine = fr(\"sin\"); echo(sine(90)); pl = mr(\"plate\"); pl(3);");
    EXPECT_NEAR(totalVolume(e), 9, 1e-9);
    expectLogs({{"fr = function_ref(\"function_ref\"); s = fr(\"sin\"); echo(s(90));", {"ECHO: 1"}}});
}


// -- Values read by name ----------------------------------------------

TEST(BcovMembers, ObjectMembersByName) {
    expectLogs({
        {"o = object(a = object(b = 3), val = [1, 2, 3]); echo(o.a.b, o.a.c, o.val.z, o.val.zz);",
         {"ECHO: 3, undef, 3, undef"}},
        // A key that is there holding undef is no miss, and neither is a
        // miss on an object that is not shaped like a library.
        {"o = object(val = object(k = undef)); echo(o.val.k);", {"ECHO: undef"}},
        {"o = object(val = 3); echo(o.zork);", {"ECHO: undef"}},
        {"o = object(val = object(k = 1)); echo(o.zork);",
         {"WARNING: Ignoring unknown variable \"o.zork\" in file <string>, line 1", "ECHO: undef"}},
    });
}

TEST(BcovMembers, AMemberNamedChildrenIsNotTheBuiltin) {
    auto e = evalSrc("o = object(children = module(s = 2) { cube(s); }); difference() { o.children(3); o.children(); }");
    EXPECT_NEAR(totalVolume(e), 27 - 8, 1e-9);
}

// -- What the compiler handles specially ------------------------------

TEST(BcovCompile, LetInAParameterDefault) {
    expectLogs({{"function f(x = let(q = 2) q * 3, y = [for (i = [0 : 2]) i]) = [x, y]; echo(f(), f(1, 2));",
                 {"ECHO: [6, [0, 1, 2]], [1, 2]"}}});
}

TEST(BcovCompile, LetInAListComprehension) {
    const std::string w = "WARNING: Ignoring duplicate variable assignment \"a\" = 5 in file <string>, line 1";
    expectLogs({
        {"echo([for (i = [1, 2]) let(a = i, a = 5) a]);", {w, w, "ECHO: [1, 2]"}},
        {"function q() = $q; echo([for (i = [1, 2]) let($q = i * 2) q()]);", {"ECHO: [2, 4]"}},
        {"echo([for (i = 0; i < 2; i = i + 1) let(k = i * 2) k]);", {"ECHO: [0, 2]"}},
        // The same before an if, which is parsed as a comprehension of its own.
        {"echo([for (i = [1, 2]) let(a = i, a = 5) if (a > 1) a]);", {w, w, "ECHO: [2]"}},
        {"function q() = $q; echo([for (i = [1, 2]) let($q = i * 2) if (i > 1) q()]);", {"ECHO: [4]"}},
    });
}

TEST(BcovCompile, AnEmptyIfBranchDrawsNothing) {
    EXPECT_NEAR(totalVolume(evalSrc("if (false) {} else cube(2); if (true) {} else cube(1);")), 8, 1e-9);
}

TEST(BcovCompile, ClosuresCaptureFromEveryEnclosingLevel) {
    expectLogs({
        // k needs a and b, from two different functions further out.
        {"g = function(a) let(h = function(b) let(k = function(c) [a, b, c]) k) h; echo(g(1)(2)(3));", {"ECHO: [1, 2, 3]"}},
        // Module variables, read by a nested literal's body and by its default.
        {"module m(p) { v = 10; h = function(x, d = p + v) let(i = function(y) x + y + d + v) i(1); echo(h(100));"
         " f = function(q = v) q; echo(f()); } m(1000);",
         {"ECHO: 1121", "ECHO: 10"}},
        {"module m(p) { v = 10; f = function(a = 1) function(q = v) q + a; echo(f()()); } m(1);", {"ECHO: 11"}},
        {"module m() { v = 10; f = function(a) let(z = v) function(b) a + b + z; echo(f(1)(2)); } m();", {"ECHO: 13"}},
        {"f = function(a) function(b) function(c) function(d) [a, b, c, d]; echo(f(1)(2)(3)(4));", {"ECHO: [1, 2, 3, 4]"}},
    });
}

TEST(BcovCompile, AModuleLiteralInANestedFunctionSeesWhatThatFunctionCaptured) {
    auto e = evalSrc("f = function(a) function(b) let(z = a) module(s) { cube([a, b, s]); }; m = f(2)(3); m(4);");
    EXPECT_NEAR(totalVolume(e), 24, 1e-9);
}

TEST(BcovCompile, AssertAndStrPrintDefaultsAndLets) {
    expectLogs({{"echo(function(a = 1, b) a + b, function(x) [for (i = [1]) let(a = i) a]);",
                 {"ECHO: function(a = 1, b) (a + b), function(x) [for(i = [1]) (let(a = i) a)]"}}});
}

TEST(BcovCompile, AFunctionEndingInACallOfItsModulesLiteral) {
    expectLogs({
        {"module m() { f = function(x) x + 1; function g(n) = n > 5 ? f(n) : g(n + 1); echo(g(1)); } m();", {"ECHO: 7"}},
        {"module m(k) { f = function(x) x + k; function g(n) = f(n); echo(g(1), g(2)); } m(10);", {"ECHO: 11, 12"}},
    });
}

TEST(BcovCompile, AFunctionPrintsEveryKindOfComprehension) {
    expectLogs({
        {"echo(function(n) [for (i = 0; i < n; i = i + 1) i]);", {"ECHO: function(n) [for(i = 0;(i < n);i = (i + 1)) i]"}},
        {"echo(function(n) [for (i = [0:n]) if (i > 1) i else -i]);",
         {"ECHO: function(n) [for(i = [0 : n]) (if((i > 1)) (i) else (-i))]"}},
        {"echo(function(n) [for (i = [0:n]) let(a = i) let(b = a) if (b > 1) a]);",
         {"ECHO: function(n) [for(i = [0 : n]) (let(a = i) (let(b = a) (if((b > 1)) (a))))]"}},
        // Not OpenSCAD's: printed as written.
        {"echo(function() function sin);", {"ECHO: function() function sin"}},
    });
}

TEST(BcovCompile, ALetVariableIsUnknownToAFunctionCalledBeforeItsAssignment) {
    // The literal reads b, assigned after x: called for x it is not there yet.
    for (const char* code : {"echo(let(a = function() b(), x = a(), b = function() 5) x);",
                             "echo(let(a = function() function() b(), x = a()(), b = function() 5) x);"}) {
        const Log log = logOf(code);
        EXPECT_EQ(log.back(), "ECHO: undef") << code;
    }
    EXPECT_TRUE(anyContains(logOf("echo(let(a = function() b(), x = a(), b = function() 5) x);"),
                            "WARNING: Ignoring unknown function 'b' in file <string>, line 1"));
    // Made for x, but called after b was assigned.
    EXPECT_EQ(logOf("m = let(a = function() module() { echo(b); }, x = a(), b = function() 5) x; m();"),
              Log{"ECHO: function() 5"});
    // Of two literals only one reads b, whichever is chosen.
    expectLogs({{"function f(c) = let(a = c ? function() b() : function() 1, b = function() 5) a(); echo(f(true), f(false));",
                 {"ECHO: 5, 1"}}});
}

// An expression of no kind the compiler knows.
struct UnknownExpression : oscad::Expression {
    explicit UnknownExpression(const oscad::Position& p) : Expression(oscad::NodeKind::UseStatement, p) {}
    std::string toString() const override { return "?"; }
};

TEST(BcovCompile, AnExpressionOfAnUnknownKindIsAnInternalErrorAtItsLine) {
    const auto errorWith = [](const std::string& code, auto replace) -> std::string {
        auto ast = parseSrc(code);
        replace(*ast[0]);
        auto scope = oscad::buildScopes(ast);
        Evaluator ev;
        EvalContext ctx = EvalContext::makeRoot(scope.get());
        try {
            ev.evaluate(ast, ctx);
        } catch (const EvalError& e) {
            return e.what();
        }
        return "<no error>";
    };
    const auto put = [](std::unique_ptr<oscad::Expression>& e) { e = std::make_unique<UnknownExpression>(e->position()); };
    const std::string msg = "ERROR: internal error: this code could not be compiled in file <string>, line 1";
    using namespace oscad;
    EXPECT_EQ(errorWith("x = 1;", [&](ASTNode& n) { put(static_cast<Assignment&>(n).expr); }).find(msg), 0u);
    EXPECT_EQ(errorWith("x = function() 1;", [&](ASTNode& n) {
                  put(static_cast<FunctionLiteral&>(*static_cast<Assignment&>(n).expr).body);
              }).find(msg), 0u);
    EXPECT_EQ(errorWith("function f() = 1;\nx = f();", [&](ASTNode& n) { put(static_cast<FunctionDeclaration&>(n).expr); }).find(msg), 0u);
    EXPECT_EQ(errorWith("module m() { v = 1; }\nm();", [&](ASTNode& n) {
                  put(static_cast<Assignment&>(*static_cast<ModuleDeclaration&>(n).children[0]).expr);
              }).find(msg), 0u);
    EXPECT_EQ(errorWith("cube(1);", [&](ASTNode& n) {
                  put(static_cast<PositionalArgument&>(*static_cast<ModularCall&>(n).arguments[0]).expr);
              }).find(msg), 0u);
}

TEST(BcovCompile, WithoutAScopeTableALiteralKeepsItsDefiningScope) {
    // Which names are file globals cannot be told then.
    auto ast = parseSrc("g = 2; a = function(x) x + g; function h(p) = p;");
    auto scope = oscad::buildScopes(ast);
    const oscad::Expression& literal = *static_cast<oscad::Assignment&>(*ast[1]).expr;
    for (const oscad::ScopeTable* table : {scope->rootTable(), static_cast<const oscad::ScopeTable*>(nullptr)}) {
        const auto chunk = tryCompileStatementExpr(literal, scope.get(), table);
        ASSERT_TRUE(chunk.has_value());
        ASSERT_EQ(chunk->closureSites.size(), 1u);
        EXPECT_EQ(chunk->closureSites[0].captureDefiningLet, table == nullptr);
    }
    const auto h = tryCompileFunction(static_cast<oscad::FunctionDeclaration&>(*ast[2]), nullptr);
    ASSERT_TRUE(h.has_value());
    EXPECT_EQ(h->params.size(), 1u);
}

TEST(BcovCompile, CommentsKeptInTheTreeChangeNothing) {
    const std::string code =
        "f = /* a */ function(n) /* b */ n <= 0 ? 0 : /* c */ n + f(n - 1) /* d */;\n"
        "echo(let(g = /* e */ function(n) n <= 0 ? 0 : 1 + g(n - 1) /* h */) g(4));\n"
        "x = [/* i */ 1 /* j */, 2]; echo(x /* k */, 3 /* l */ + 4);\n"
        "assert(/* m */ x == [1, 2] /* n */); echo(str(function(a) /* o */ a /* p */ + 1));";
    const auto run = [&](bool comments) {
        Log log;
        auto ast = oscad::getASTFromString(code, comments);
        auto scope = oscad::buildScopes(ast);
        Evaluator ev([&](const std::string& m) { log.push_back(m); });
        EvalContext ctx = EvalContext::makeRoot(scope.get());
        ev.evaluate(ast, ctx);
        return log;
    };
    EXPECT_EQ(run(true), run(false));
    EXPECT_EQ(run(true), (Log{"ECHO: 4", "ECHO: [1, 2], 7", "ECHO: \"function(a) (a + 1)\""}));
}

// -- Limits ------------------------------------------------------------

std::string errorOf(const std::string& code) {
    try {
        evalSrc(code);
    } catch (const EvalError& e) {
        return e.what();
    }
    return "<no error>";
}

TEST(BcovLimits, RunawayRecursionIsALocatedError) {
    const std::string r = "function r(n) = n <= 0 ? 0 : 1 + function_ref(\"r\")(n - 1);\n";
    EXPECT_EQ(logOf(r + "echo(r(20));"), Log{"ECHO: 20"});
    EXPECT_EQ(errorOf(r + "echo(r(1000));").find("ERROR: Recursion detected calling function 'r' in file <string>, line 1"), 0u);

    const std::string m = "module m(n) { v = n > 0 ? render_module(\"m\", n - 1).volume : 0; cube(1 + v); }\n";
    EXPECT_EQ(errorOf(m + "m(1000);").find("ERROR: Recursion detected calling module 'm' in file <string>, line 1"), 0u);

    // Each level's cube size is evaluated on the native stack.
    const std::string c = "module c(n) { cube(n > 0 ? render() { c(n - 1); }.volume : 1); }\n";
    EXPECT_NEAR(totalVolume(evalSrc(c + "c(10);")), 1, 1e-9);
    EXPECT_EQ(errorOf(c + "c(1000);").find("ERROR: Recursion too deep (native call stack) in file <string>, line 1"), 0u);

    // With no call running, the operator nearest to where it stopped says where.
    std::string nested = "1";
    for (int i = 0; i < 100; ++i) nested = "render() { cube(" + nested + "); }.volume";
    EXPECT_EQ(errorOf("\n\nx = " + nested + ";").find("ERROR: Recursion too deep (native call stack) in file <string>, line 3"),
              0u);
}

TEST(BcovLimits, TooDeepWithNothingToPointAtIsStillAnError) {
    // Each echo() runs its child on the native stack; the innermost draws
    // nothing, so there is no instruction to take a line from.
    std::string code = "*cube(1);";
    for (int i = 0; i < 60; ++i) code = "echo() " + code;
    EXPECT_EQ(errorOf(code), "ERROR: Recursion too deep (native call stack)");
}

TEST(BcovLimits, TooDeepInAStatementListWithNoCodeIsStillAnError) {
    auto ast = parseSrc("function f() = 1;");
    auto scope = oscad::buildScopes(ast);
    Evaluator ev;
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.driveVmNativeDepth_ = Evaluator::kMaxDriveVmNativeDepth;
    try {
        ev.evalChildren(ast, ctx);
        ADD_FAILURE() << "no error";
    } catch (const EvalError& e) {
        EXPECT_STREQ(e.what(), "ERROR: Recursion too deep (native call stack)");
    }
}

TEST(BcovLimits, AModuleOrChildrenPastTheCallLimitIsALocatedError) {
    // A million functions deep already, with room for `room` frames more. Built
    // here because making the calls takes seconds; the run only goes down to its own frame.
    const auto errorWithRoomFor = [](size_t room, const std::string& code) -> std::string {
        auto ast = parseSrc(code);
        auto scope = oscad::buildScopes(ast);
        Evaluator ev;
        ev.vmCallStack_.resize(Evaluator::kMaxVmCallStackDepth - room);
        ev.vmCallBrackets_.resize(Evaluator::kMaxVmCallStackDepth - room);
        EvalContext ctx = EvalContext::makeRoot(scope.get());
        try {
            ev.evaluate(ast, ctx);
        } catch (const EvalError& e) {
            return e.what();
        }
        return "<no error>";
    };
    const std::string code = "module m() children();\nm() cube(1);";
    EXPECT_EQ(errorWithRoomFor(3, code), "<no error>");  // the file, m and its children
    EXPECT_EQ(errorWithRoomFor(2, code).find("ERROR: Recursion too deep while forwarding children() in file <string>, line 1"), 0u);
    EXPECT_EQ(errorWithRoomFor(1, code).find("ERROR: Recursion detected calling module 'm' in file <string>, line 1"), 0u);
}

TEST(BcovLimits, ATooDeepValueIsReportedAtTheCallThatWalkedIt) {
    const std::string nest = "function nest(n, a = []) = n <= 0 ? a : nest(n - 1, [a]);\n";
    const std::string msg = "ERROR: a list or object nested more than 1000 levels deep in file <string>, line 2";
    EXPECT_EQ(errorOf(nest + "function cmp(a, b) = a == b;\necho(cmp(nest(2000), nest(2000)));").find(msg), 0u);
    EXPECT_EQ(errorOf(nest + "function cmp(a, b) = a < b;\necho(cmp(nest(2000), nest(2000)));").find(msg), 0u);
    EXPECT_EQ(errorOf(nest + "module cmp(a, b) echo(a == b);\ncmp(nest(2000), nest(2000));").find(msg), 0u);
}

TEST(BcovLimits, AnErrorInACallStillEndsItsProfileEntry) {
    Evaluator ev(EchoFn{}, nullptr, nullptr, DebugHooks{}, /*profiling=*/true);
    auto ast = parseSrc("function bad(x) = assert(false) x; module m() echo(bad(1)); m();");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    EXPECT_THROW(ev.evaluate(ast, ctx), EvalError);
    // The next run on the same evaluator starts clean: m() is profiled as a call of its own.
    auto ast2 = parseSrc("module m() cube(1); m(); m();");
    auto scope2 = oscad::buildScopes(ast2);
    EvalContext ctx2 = EvalContext::makeRoot(scope2.get());
    ev.evaluate(ast2, ctx2);
    ASSERT_TRUE(ev.profileResult.has_value());
    int calls = 0;
    for (const auto& s : ev.profileResult->callSites) if (s.kind == "module" && s.name == "m") calls += static_cast<int>(s.callCount);
    EXPECT_EQ(calls, 2);
}

TEST(BcovLimits, TheCheckpointHookRunsAndCanStopARender) {
    auto ast = parseSrc("function f(n) = n <= 0 ? 0 : f(n - 1); x = f(5000); cube(x + 1);");
    auto scope = oscad::buildScopes(ast);
    Evaluator ev;
    int calls = 0;
    ev.setCheckpointHook([&] { ++calls; });
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    EXPECT_EQ(ev.evaluate(ast, ctx).size(), 1u);
    EXPECT_GT(calls, 0);
    ev.setCheckpointHook([] { throw EvalError("stopped by the host"); });
    EvalContext ctx2 = EvalContext::makeRoot(scope.get());
    EXPECT_THROW(ev.evaluate(ast, ctx2), EvalError);
}

// -- Warnings raised while geometry is built --------------------------

TEST(BcovWarnings, AGenerateTimeWarningNamesTheCallOnlyWhenItIsOnAnotherLine) {
    const std::string bad = "polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[2,1,0],[1,3,0],[3,2,0],[2,3,1]]);";
    const auto warning = [](const std::string& code) {
        for (const std::string& m : logOf(code))
            if (m.find("inside out") != std::string::npos) return m.substr(m.find(" in file"));
        return std::string("<no warning>");
    };
    EXPECT_EQ(warning(bad), " in file <string>, line 1");
    EXPECT_EQ(warning("module m() " + bad + " m();"), " in file <string>, line 1");
    EXPECT_EQ(warning("module m()\n" + bad + "\nm();"), " in file <string>, line 2, from <string>, line 3");
}

TEST(BcovWarnings, AWarningWithNoPlaceOfItsOwnNamesTheCall) {
    const auto dat = tempPath("bad.dat");
    std::ofstream(dat) << "1 2\n3 x\n";
    const std::string call = "surface(\"" + dat.generic_string() + "\");";
    const auto last = [](const Log& log) { return log.empty() ? std::string() : log.back().substr(log.back().rfind("target")); };
    EXPECT_EQ(last(logOf(call)), "target");
    EXPECT_EQ(last(logOf("module s()\n" + call + "\ns();")), "target, from <string>, line 3");
    std::filesystem::remove(dat);
}

// -- Used files and imported libraries --------------------------------

struct FileRun {
    Log log;
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    ResolvedUseScopes used;
    std::unique_ptr<Evaluator> ev;
    std::vector<ColoredBody> bodies;
};

std::string writeFile(const std::string& name, const std::string& text) {
    const auto p = tempPath(name);
    std::ofstream(p) << text;
    return p.generic_string();
}

// Runs `main` from a file, as the CLI does. `tellGlobals` false: a host that
// never calls setUsedFileGlobals(). `quiet`: one with no log at all.
std::unique_ptr<FileRun> runFile(const std::string& main, bool tellGlobals = true, bool quiet = false) {
    auto r = std::make_unique<FileRun>();
    const std::string path = writeFile("main.scad", main);
    r->ast = oscad::getASTFromFile(path);
    EchoFn log;
    if (!quiet) log = [r = r.get()](const std::string& m) { r->log.push_back(m.substr(0, m.find("\nTRACE"))); };
    r->used = resolveUseScopes(r->ast, path, log);
    r->ev = std::make_unique<Evaluator>(log);
    if (tellGlobals) r->ev->setUsedFileGlobals(r->used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(r->used.rootScope.get());
    r->bodies = r->ev->evaluate(r->used.processedNodes, ctx);
    return r;
}

double totalVolume(const FileRun& r) {
    double v = 0;
    for (const ColoredBody& b : r.bodies) v += b.body->Volume();
    return v;
}

TEST(BcovLibraries, TheLastDefinitionOfAnExportWins) {
    const std::string a = writeFile("a.scad",
                                    "w = 2;\nw = 3;\nfunction g() = 1; function g() = 2;\n"
                                    "module b() cube(1); module b() cube(2);\n");
    const std::string b = writeFile("b.scad", "k = 11; function gk() = k;");
    const std::string main = "a = import(\"" + a + "\"); b = import(\"" + b + "\"); c = import(\"" + b +
                             "\");\necho(a.g(), a.w, b.gk(), b == c); a.b();";
    auto r = runFile(main);
    ASSERT_EQ(r->log.size(), 2u);
    // The library's parse-time warnings, printed as it is loaded.
    EXPECT_EQ(r->log[0].find("WARNING: \"w\" was assigned on line 1"), 0u) << r->log[0];
    EXPECT_NE(r->log[0].find("but was overwritten in file "), std::string::npos) << r->log[0];
    EXPECT_EQ(r->log[1], "ECHO: 2, 3, 11, true");
    EXPECT_NEAR(totalVolume(*r), 8, 1e-9);
    EXPECT_NEAR(totalVolume(*runFile(main, true, /*quiet=*/true)), 8, 1e-9);
}

TEST(BcovLibraries, ALibrarysDollarDefaultsReachItsNestedModules) {
    const std::string a = writeFile("a.scad",
                                    "$size = 7; $shape = module(s) { cube(s); };\n"
                                    "module outer() { module inner() { $shape(2); echo($size); } inner(); }\n");
    const std::string imp = "a = import(\"" + a + "\");";
    auto r = runFile(imp + " a.outer();");
    EXPECT_EQ(r->log, Log{"ECHO: 7"});
    EXPECT_NEAR(totalVolume(*r), 8, 1e-9);
    // The caller's own value comes before the library's default.
    auto r2 = runFile(imp + " $size = 1; a.outer();");
    EXPECT_EQ(r2->log, Log{"ECHO: 1"});
}

TEST(BcovLibraries, AUsedFilesGlobalsAreReadEvenByAHostThatDoesNotListThem) {
    const std::string a = writeFile("a.scad", "k = 5; j = k + 1; function gj() = j; module m() cube(k);");
    const std::string main = "k = 1; use <" + a + ">\necho(gj()); m();";
    for (bool tell : {true, false}) {
        auto r = runFile(main, tell);
        EXPECT_EQ(r->log, Log{"ECHO: 6"}) << tell;
        EXPECT_NEAR(totalVolume(*r), 125, 1e-9) << tell;
    }
}

TEST(BcovLibraries, AnEmptyOrBrokenUsedFileAddsNothing) {
    const std::string empty = writeFile("empty.scad", "");
    const std::string broken = writeFile("broken.scad", "module (");
    auto r = runFile("use <" + empty + ">\ncube(2);");
    EXPECT_TRUE(r->log.empty());
    EXPECT_NEAR(totalVolume(*r), 8, 1e-9);
    auto r2 = runFile("use <" + broken + ">\ncube(2);");
    ASSERT_EQ(r2->log.size(), 1u);
    EXPECT_EQ(r2->log[0].find("use error: "), 0u);
    EXPECT_NEAR(totalVolume(*r2), 8, 1e-9);
    EXPECT_NEAR(totalVolume(*runFile("use <" + broken + ">\ncube(2);", true, /*quiet=*/true)), 8, 1e-9);
}

TEST(BcovLibraries, ANestedFunctionKeepsItsModulesVariablesWhenAnotherFilesModuleIsRunning) {
    // wrap() is still running, from another file, at offsets that enclose f's in this one.
    const std::string pad(400, ' ');
    const std::string a = writeFile("a.scad", "module wrap() {" + pad + "children();}");
    auto r = runFile("use <" + a + ">\nmodule before() { children(); }\n"
                     "module M(n) { v = n; function f(k) = k <= 0 ? v : 1 + f(k - 1); echo(f(3)); }\n"
                     "module after() { children(); }\n"
                     "wrap() before() after() M(5);");
    EXPECT_EQ(r->log, Log{"ECHO: 8"});
}

TEST(BcovLibraries, OffsetsInAnotherFileNeverCountAsNesting) {
    // f starts where wrap() does in the other file; one is longer, then they
    // span the same offsets exactly, then the other is longer.
    const std::string before = "module M(n) { v = n; ", f = "function f(k) = k <= 0 ? v : 1 + f(k - 1);";
    const std::string head = "module wrap() {", tailText = "children();}";
    for (size_t length : {f.size() + 9, f.size(), f.size() - 1}) {
        const std::string a = writeFile("wrap" + std::to_string(length) + ".scad", "");
        const std::string use = "use <" + a + ">\n";
        writeFile("wrap" + std::to_string(length) + ".scad",
                  std::string(use.size() + before.size(), ' ') + head +
                      std::string(length - head.size() - tailText.size(), ' ') + tailText);
        auto r = runFile(use + before + f + " echo(f(3)); } wrap() M(5);");
        EXPECT_EQ(r->log, Log{"ECHO: 8"}) << length;
    }
}

TEST(BcovLibraries, AWarningInALibrarysModuleNamesTheCallInTheMainFile) {
    const std::string a = writeFile(
        "a.scad", "module bad() polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[2,1,0],[1,3,0],[3,2,0],[2,3,1]]);");
    auto r = runFile("use <" + a + ">\nbad();");
    ASSERT_EQ(r->log.size(), 1u);
    EXPECT_NE(r->log[0].find("a.scad, line 1, from "), std::string::npos) << r->log[0];
    EXPECT_NE(r->log[0].find("main.scad, line 2"), std::string::npos) << r->log[0];
}

TEST(BcovLibraries, AUseInASourceWithNoFileOfItsOwnIsFoundBesideTheMainFile) {
    const std::string a = writeFile("a.scad", "module m() cube(2);");
    const auto main = std::filesystem::path(writeFile("main.scad", ""));
    auto ast = oscad::getASTFromString("use <" + std::filesystem::path(a).filename().generic_string() + ">\nm();", false, "");
    auto used = resolveUseScopes(ast, main.generic_string(), {});
    Evaluator ev;
    ev.setUsedFileGlobals(used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(used.rootScope.get());
    const auto bodies = ev.evaluate(used.processedNodes, ctx);
    ASSERT_EQ(bodies.size(), 1u);
    EXPECT_NEAR(bodies[0].body->Volume(), 8, 1e-9);
}

TEST(BcovLibraries, ABadEscapeBesideACommentStillWarns) {
    const std::string path = writeFile("main.scad", "x = /* c */ \"a\\qb\" /* d */;\n");
    Log log;
    auto ast = oscad::getASTFromFile(path, /*includeComments=*/true);
    resolveUseScopes(ast, path, [&](const std::string& m) { log.push_back(m); });
    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0].find("WARNING: Undefined escape sequence"), 0u) << log[0];
}

TEST(BcovLibraries, AHostWithNoRootScopeStillImports) {
    // An unset $-variable asks the library's defaults only in the library's own code.
    const std::string a = writeFile("a.scad", "$q = 7; k = 5;");
    auto ast = parseSrc("a = import(\"" + a + "\"); x = is_undef($q) ? a.k : 0; echo(x);");
    auto scope = oscad::buildScopes(ast);
    Log log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    EvalContext ctx = EvalContext::makeRoot(nullptr, scope->rootTable());
    ev.evaluate(ast, ctx);
    EXPECT_EQ(log, Log{"ECHO: 5"});
}

TEST(BcovLibraries, ScopesAreResolvedWithNoLog) {
    const std::string path = writeFile("a.scad", "k = 5; k = 6; function f() = k;");
    const auto ast = oscad::getASTFromFile(path);
    std::vector<const oscad::ASTNode*> nodes;
    for (const auto& n : ast) nodes.push_back(n.get());
    oscad::ScopeTable table;
    const ResolvedUseScopes r = resolveLibraryScopes(nodes, path, table, {}, {});
    ASSERT_EQ(r.usedFileGlobals.size(), 1u);
    EXPECT_EQ(r.usedFileGlobals[0].path, normalUsePath(path));
    EXPECT_EQ(r.usedFileGlobals[0].assignments.size(), 1u);  // the two are merged
}

TEST(BcovLibraries, ImportingALibraryNeedsARunningScript) {
    const std::string a = writeFile("a.scad", "k = 5;");
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* e = exprSrc("import(\"" + a + "\")", ast);
    ASSERT_NE(e, nullptr);
    Evaluator ev;
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    try {
        ev.evalExprMaybeCompiled(*e, ctx);
        ADD_FAILURE() << "no error";
    } catch (const EvalError& err) {
        EXPECT_NE(std::string(err.what()).find("import: a library can only be imported while a script runs"),
                  std::string::npos) << err.what();
    }
}

// -- A host that built no scopes --------------------------------------

TEST(BcovNoScopes, BuiltinsAndLiteralsWorkWithoutAScopeTree) {
    // Named functions and modules, and globals read inside a function, need the
    // scope tree to be found; builtins and function or module literals do not.
    Log log;
    auto ast = parseSrc(
        "f = function(n) n <= 0 ? 0 : 2 + f(n - 1); g = function(x, y = 3) [x, y]; s = function_ref(\"sin\");"
        "echo(g(1), s(90), let(h = function(n, a) n <= 0 ? a : h(n - 1, a * 2)) h(3, 1));"
        "m = module(s) { translate([1, 0, 0]) cube(s); }; m(2);"
        "c = module_ref(\"cube\"); translate([9, 0, 0]) c(1);"
        "y = let(h = function(n) n + 1) h(4); echo(y); *cube(50);"
        "nosuch(); echo(nosuch(1));");
    Evaluator ev([&](const std::string& m) { log.push_back(m.substr(0, m.find("\nTRACE"))); });
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    double volume = 0;
    for (const ColoredBody& b : ev.evaluate(ast, ctx)) volume += b.body->Volume();
    EXPECT_NEAR(volume, 9, 1e-9);
    EXPECT_EQ(log, (Log{"ECHO: [1, 3], 1, 8", "ECHO: 5", "WARNING: Ignoring unknown module 'nosuch' in file <string>, line 1",
                        "WARNING: Ignoring unknown function 'nosuch' in file <string>, line 1", "ECHO: undef"}));
}

TEST(BcovNoScopes, ALiteralReadsAGlobalWhereItWasWritten) {
    Log log;
    auto ast = parseSrc("k = 3; f = function(x) x + k; echo(f(1));");
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    ev.evaluate(ast, ctx);
    EXPECT_EQ(log, Log{"ECHO: 4"});
}

TEST(BcovNoScopes, AnExplicitScopeTableIsUsedAsGiven) {
    auto ast = parseSrc("a = 1;");
    auto scope = oscad::buildScopes(ast);
    const EvalContext ctx = EvalContext::makeRoot(nullptr, scope->rootTable());
    EXPECT_EQ(ctx.scope, nullptr);
    EXPECT_EQ(ctx.scopeOf(*ast[0]), scope.get());
}

// -- The public operator and argument API ------------------------------

TEST(BcovApi, OperatorsTakeNumbersDirectly) {
    using K = oscad::NodeKind;
    Evaluator ev;
    const oscad::Position pos{};
    const Value a{6.0}, b{4.0};
    const auto num = [&](K k) { return std::get<double>(ev.applyBinaryOp(k, a, b, pos)); };
    EXPECT_EQ(num(K::AdditionOp), 10);
    EXPECT_EQ(num(K::SubtractionOp), 2);
    EXPECT_EQ(num(K::MultiplicationOp), 24);
    EXPECT_EQ(num(K::DivisionOp), 1.5);
    const auto cmp = [&](K k, const Value& x, const Value& y) { return std::get<bool>(ev.applyBinaryOp(k, x, y, pos)); };
    EXPECT_TRUE(cmp(K::GreaterThanOp, a, b));
    EXPECT_FALSE(cmp(K::LessThanOp, a, b));
    EXPECT_TRUE(cmp(K::GreaterThanOrEqualOp, a, a));
    EXPECT_THROW(ev.applyBinaryOp(K::NumberLiteral, a, b, pos), std::logic_error);
    EXPECT_THROW(ev.applyUnaryOp(K::NumberLiteral, a, pos), std::logic_error);
}

TEST(BcovApi, NullListsAndObjectsReadAsEmpty) {
    using K = oscad::NodeKind;
    Evaluator ev;
    const oscad::Position pos{};
    const Value none{ListPtr{}}, one = Value{makeList({Value{1.0}})}, noObject{ObjectPtr{}};
    EXPECT_TRUE(std::get<bool>(ev.applyBinaryOp(K::LessThanOp, none, one, pos)));
    EXPECT_FALSE(std::get<bool>(ev.applyBinaryOp(K::LessThanOp, one, none, pos)));
    // Nested too, and equal to another null or an empty list: then the 1 and 2 after it decide.
    const Value empty{makeList()}, null1{makeList({none, Value{1.0}})};
    EXPECT_FALSE(std::get<bool>(ev.applyBinaryOp(K::LessThanOp, empty, none, pos)));
    for (const Value& e : {none, empty})
        EXPECT_TRUE(std::get<bool>(ev.applyBinaryOp(K::GreaterThanOp, Value{makeList({e, Value{2.0}})}, null1, pos)));
    const Value undef{};
    EXPECT_EQ(ev.applyIndexAccess(none, Value{0.0}).index(), undef.index());
    EXPECT_EQ(ev.applyIndexAccess(noObject, Value{std::string("k")}).index(), undef.index());
    EXPECT_EQ(ev.applyMemberAccess(none, "x").index(), undef.index());
    EXPECT_EQ(ev.applyMemberAccess(noObject, "x").index(), undef.index());
    const Value object{std::make_shared<const ValueObject>(ValueObject{{{"k", Value{2.0}}}})};
    EXPECT_EQ(std::get<double>(ev.applyMemberAccess(object, "k")), 2);
    EXPECT_EQ(ev.applyMemberAccess(object, "x").index(), undef.index());
}

TEST(BcovApi, NullFunctionValuesAreNoFunctions) {
    Evaluator ev;
    const Value fn{ClosurePtr{}};
    const Value object{std::make_shared<const ValueObject>(ValueObject{{{"f", fn}, {"val", Value{ObjectPtr{}}}}})};
    EXPECT_TRUE(std::holds_alternative<ClosurePtr>(ev.applyMemberAccess(object, "f")));
    EXPECT_TRUE(std::holds_alternative<ClosurePtr>(ev.applyMemberAccess(object, "f", Evaluator::MemberUse::Function)));
    EXPECT_TRUE(std::holds_alternative<std::monostate>(ev.applyMemberAccess(object, "g")));

    // Handed in by a host, one is called like any other value that is no function.
    Log log;
    auto ast = parseSrc("function t() = $f(1); echo($f(1), t()); $f();");
    auto scope = oscad::buildScopes(ast);
    Evaluator run([&](const std::string& m) { log.push_back(m.substr(0, m.find("\nTRACE"))); });
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    run.evaluate(ast, ctx, {{"$f", fn}});
    const std::string unknown = "WARNING: Ignoring unknown function '$f' in file <string>, line 1";
    EXPECT_EQ(log, (Log{unknown, unknown, "ECHO: undef, undef",
                        "WARNING: Ignoring unknown module '$f' in file <string>, line 1"}));
}

TEST(BcovApi, AFunctionFromAnotherRunIsALocatedError) {
    auto ast = parseSrc("f = function(x) x;");
    auto scope = oscad::buildScopes(ast);
    Evaluator first;
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    first.evaluate(ast, ctx);
    const Value* f = ctx.let_->find("f");
    ASSERT_NE(f, nullptr);

    auto ast2 = parseSrc("echo($f(1));");
    auto scope2 = oscad::buildScopes(ast2);
    Evaluator second;
    EvalContext ctx2 = EvalContext::makeRoot(scope2.get());
    try {
        second.evaluate(ast2, ctx2, {{"$f", *f}});
        ADD_FAILURE() << "no error";
    } catch (const EvalError& e) {
        EXPECT_EQ(std::string(e.what()).find("ERROR: internal error: this code could not be compiled in file <string>, line 1"),
                  0u) << e.what();
    }
}

TEST(BcovApi, ANullListIsNoColor) {
    auto ast = parseSrc("color($c) cube(1);");
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    Evaluator ev;
    const auto bodies = ev.evaluate(ast, ctx, {{"$c", Value{ListPtr{}}}});
    ASSERT_EQ(bodies.size(), 1u);
    EXPECT_EQ(bodies[0].color, (std::array<float, 4>{1, 1, 1, 1}));   // as for an empty list
}

TEST(BcovApi, AProductOfNullListsSaysWhatWasMultiplied) {
    Log log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    const Value none{ListPtr{}};
    EXPECT_TRUE(std::holds_alternative<std::monostate>(
        ev.applyBinaryOp(oscad::NodeKind::MultiplicationOp, none, none, oscad::Position{})));
    ASSERT_EQ(log.size(), 1u);
    EXPECT_EQ(log[0].find("WARNING: undefined operation (vector * vector)"), 0u) << log[0];
}

TEST(BcovApi, IdentifiersReadOutsideACall) {
    auto ast = parseSrc("function f(p) = p;");
    auto scope = oscad::buildScopes(ast);
    const auto& decl = static_cast<const oscad::FunctionDeclaration&>(*ast[0]);
    Log log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    // f's own scope, with f not running: there is no p.
    EvalContext ctx = EvalContext::makeRoot(scope->rootTable()->get(*decl.expr), scope->rootTable());
    EXPECT_TRUE(std::holds_alternative<std::monostate>(ev.evalIdentifier("p", &decl.position(), ctx, true)));
    EXPECT_EQ(log, Log{"WARNING: Ignoring unknown variable \"p\" in file <string>, line 1"});
    log.clear();
    // Nor is a variable's scope known without the table: its expression is evaluated.
    auto file = parseSrc("k = 3;");
    auto fileScope = oscad::buildScopes(file);
    EvalContext bare = EvalContext::makeRoot(fileScope.get());
    bare.scopeTable = nullptr;
    EXPECT_EQ(ev.evalIdentifier("k", nullptr, bare, true), Value{3.0});
    ev.evalIdentifier("$nope", &decl.position(), ctx, false);
    EXPECT_TRUE(log.empty());
    ev.evalIdentifier("$nope", &decl.position(), ctx, true);
    EXPECT_EQ(log, Log{"WARNING: Ignoring unknown variable \"$nope\" in file <string>, line 1"});
}

TEST(BcovApi, AFileWithNothingToCoverIsFullyCovered) {
    CoverageFileSummary s;
    EXPECT_EQ(s.percent(), 100);
    EXPECT_EQ(s.statement_percent(), 100);
    EXPECT_EQ(s.branch_percent(), 100);
    EXPECT_EQ(s.body_percent(), 100);
    s.statements = s.branches = 4;
    s.statements_hit = 1;
    EXPECT_EQ(s.statement_percent(), 25);
    EXPECT_EQ(s.branch_percent(), 0);
}

TEST(BcovApi, ParentModuleOfANegativeOrMissingLevelIsUndef) {
    const Evaluator ev;
    for (int i : {-1, 0, 3}) EXPECT_TRUE(std::holds_alternative<std::monostate>(ev.parentModuleName(i))) << i;
}

TEST(BcovApi, TheChildrenResolverDrawsWhatWasForwarded) {
    // Compiled code forwards children() itself; a host may call the registered resolver.
    auto ast = parseSrc("children(0); cube(1);");
    const auto& call = static_cast<const oscad::ModularCall&>(*ast[0]);
    Evaluator ev;
    EvalContext root = EvalContext::makeRoot(nullptr);
    ev.treeStack_.emplace_back();
    const ResolveFn resolve = resolveDispatch().at("children");
    resolve(ev, call, root);
    EXPECT_TRUE(ev.treeStack_.back().empty());
    EvalContext in = root.callCtx(nullptr, std::nullopt,
                                  std::make_shared<const ChildrenNodeList>(ChildrenNodeList{ast[1].get()}), &root);
    resolve(ev, call, in);
    ASSERT_EQ(ev.treeStack_.back().size(), 1u);
    EXPECT_EQ(ev.treeStack_.back()[0]->kind, "cube");
}

TEST(BcovApi, ACallWithNoPositionHasNoLineInItsWarnings) {
    const CallStackFrame frame{CallStackFrame::Kind::Function, "f"};
    EXPECT_EQ(formatWarning("w", nullptr, {frame}), "WARNING: w\nTRACE: called by 'f'");

    // Its geometry carries no call chain either.
    auto ast = parseSrc("function f() = render() { cube(2); }.volume;");
    auto scope = oscad::buildScopes(ast);
    Evaluator ev;
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.evaluate(ast, ctx);
    const auto& decl = static_cast<const oscad::FunctionDeclaration&>(*ast[0]);
    ev.treeStack_.emplace_back();
    EXPECT_NEAR(std::get<double>(ev.evalUserFunctionFromBound("f", decl, {}, ctx, nullptr)), 8, 1e-9);
    EXPECT_TRUE(ev.callChains_.empty());
    ev.evalUserFunctionFromBound("f", decl, {}, ctx, &decl.position());
    EXPECT_EQ(ev.callChains_.size(), 1u);
}

TEST(BcovApi, AGenerateTimeWarningWithNoPositionNamesTheCall) {
    Log log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    oscad::Position entry;
    entry.origin = "main.scad";
    entry.line = 4;
    ev.generateWarnEntry = &entry;
    ev.warn("w", nullptr);
    EXPECT_EQ(log, Log{"WARNING: w, from main.scad, line 4"});
}

#ifndef _WIN32
TEST(BcovApi, APathTheSystemRefusesIsUsedAsGiven) {
    const std::string base = std::filesystem::temp_directory_path().generic_string();
    const std::string tooLong = base + "/" + std::string(5000, 'x') + "/a.scad";
    EXPECT_EQ(relativeTo(tooLong, base), tooLong);

    // With the current directory gone a relative name cannot be made absolute.
    const auto was = std::filesystem::current_path();
    const auto dir = tempPath("gone");
    std::filesystem::create_directory(dir);
    std::filesystem::current_path(dir);
    std::filesystem::remove(dir);
    const std::string got = normalUsePath("sub/../x.scad");
    std::filesystem::current_path(was);
    EXPECT_EQ(got, "x.scad");
}
#endif

TEST(BcovApi, CallArgsSettersReplace) {
    CallArgs args;
    args.setPositional(0, Value{1.0});
    args.setPositional(0, Value{2.0});
    args.setNamed("r", Value{3.0});
    args.setNamed("r", Value{4.0});
    ASSERT_EQ(args.positional.size(), 1u);
    ASSERT_EQ(args.named.size(), 1u);
    EXPECT_EQ(std::get<double>(*args.findPositional(0)), 2);
    EXPECT_EQ(std::get<double>(*args.findNamed("r")), 4);
    EXPECT_TRUE(std::holds_alternative<std::monostate>(positionalAt(args, 7)));
}

TEST(BcovApi, CallArgsRoundTripAndMalformedValuesGiveNone) {
    CallArgs args;
    args.setPositional(1, Value{5.0});
    args.setNamed("auto", Value{true});
    const CallArgs back = valueToCallArgs(callArgsToValue(args));
    ASSERT_EQ(back.positional.size(), 2u);  // slot 0 comes back as undef
    EXPECT_EQ(std::get<double>(*back.findPositional(1)), 5);
    EXPECT_TRUE(std::get<bool>(*back.findNamed("auto")));
    const Value n{1.0};
    for (const Value& bad : {n, Value{ListPtr{}}, Value{makeList({n})}, Value{makeList({n, n})},
                             Value{makeList({Value{ListPtr{}}, Value{ObjectPtr{}}})}}) {
        const CallArgs none = valueToCallArgs(bad);
        EXPECT_TRUE(none.positional.empty() && none.named.empty());
    }
}

TEST(BcovApi, ACallContextTakesAColor) {
    const std::array<double, 4> red{1, 0, 0, 1}, blue{0, 0, 1, 1};
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    ctx.color = blue;
    EXPECT_EQ(ctx.callCtx(nullptr, red).color, red);
    EXPECT_EQ(ctx.callCtx().color, blue);
    EXPECT_EQ(ctx.callCtxFromCapturedLet(ctx.let_, nullptr, red).color, red);
    EXPECT_EQ(ctx.callCtxFromCapturedLet(ctx.let_).color, blue);
}

TEST(BcovApi, WithoutADocumentRootPathsPrintInFull) {
    const std::string file = (std::filesystem::temp_directory_path() / "sub" / "x.scad").generic_string();
    const std::string was = documentRoot();
    setDocumentRoot((std::filesystem::temp_directory_path() / "main.scad").generic_string());
    EXPECT_EQ(relativeTo(file, documentRoot()), "sub/x.scad");
    setDocumentRoot("");
    EXPECT_EQ(documentRoot(), "");
    EXPECT_EQ(relativeTo(file, documentRoot()), file);
    if (!was.empty()) setDocumentRoot((std::filesystem::path(was) / "main.scad").generic_string());
}

// -- Scope trails ------------------------------------------------------

TEST(BcovScopeTrail, CopyVisibleShowsOneLevelWhatAnotherSees) {
    auto root = IndexedTrailView<int>::makeRoot(std::make_shared<DynNameIntern>());
    root->set("$shared", 1);
    auto caller = root->openChild(false);
    caller->set("$a", 2);
    caller->set("$skip", 3);
    const auto copyTo = [&](const std::shared_ptr<IndexedTrailView<int>>& dst) {
        root->storage()->copyVisible(
            caller->level(), dst->level(), [](const std::string& n) { return n != "$skip"; },
            [](int src, const int* old) { return old ? 100 * src + *old % 100 : src; });
    };
    auto sibling = root->openChild(false);
    sibling->set("$a", 5);
    sibling->set("$own", 6);
    copyTo(sibling);
    EXPECT_EQ(sibling->at("$a"), 205) << "merged with the value already there";
    EXPECT_EQ(sibling->at("$own"), 6);
    EXPECT_EQ(sibling->at("$shared"), 1);
    EXPECT_EQ(sibling->find("$skip"), nullptr);
    EXPECT_EQ(root->storage()->debugEntryCountForTesting("$shared"), 1u) << "seen by both already, so not copied";

    const auto between = root->openChild(false);
    auto grandchild = between->openChild(false);  // not opened straight off the shared level
    copyTo(grandchild);
    EXPECT_EQ(grandchild->at("$a"), 2);
    EXPECT_EQ(root->storage()->debugEntryCountForTesting("$shared"), 1u);

    auto isolated = root->openChild(true);  // shares no level at all
    EXPECT_EQ(isolated->find("$shared"), nullptr);
    copyTo(isolated);
    EXPECT_EQ(isolated->at("$shared"), 1);
    EXPECT_EQ(isolated->at("$a"), 2);
    EXPECT_EQ(isolated->find("$own"), nullptr);
    EXPECT_EQ(root->storage()->lookupById(-1, root->level()), nullptr);
}

TEST(BcovScopeTrail, AChildContextTakesTheScopeItIsGiven) {
    auto ast = parseSrc("k = 3;");
    auto scope = oscad::buildScopes(ast);
    const EvalContext root = EvalContext::makeRoot(nullptr);
    EXPECT_EQ(root.childCtx(scope.get()).scope, scope.get());
    EXPECT_EQ(root.childCtx(scope.get()).childCtx().scope, scope.get());
}

TEST(BcovScopeTrail, ANameNeverSetIsNotExplicit) {
    EvalContext ctx = EvalContext::makeRoot(nullptr);
    EXPECT_FALSE(ctx.dynExplicit->find("$nope"));
    EXPECT_FALSE(ctx.dynExplicit->find("$fn"));  // only a default
    ctx.dynExplicit->set("$fn", true);
    EXPECT_TRUE(ctx.dynExplicit->find("$fn"));
}

TEST(BcovScopeTrail, DollarItemsListsOnlyVisibleDollarNames) {
    auto root = TrailView<int>::makeRoot();
    root->set("$a", 1);
    root->set("b", 2);
    auto child = root->openChild(false);
    child->set("$c", 3);
    using Items = std::vector<std::pair<std::string, int>>;
    EXPECT_EQ(child->dollarItems(), (Items{{"$a", 1}, {"$c", 3}}));
    EXPECT_EQ(root->dollarItems(), (Items{{"$a", 1}}));
}

} // namespace
} // namespace oscadeval::test
