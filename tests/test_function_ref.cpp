// function_ref("name"): a declared function, user-defined or builtin, as a
// function value, through an ordinary function call so a library that must
// also load in OpenSCAD can contain it (BelfrySCAD #1190).

#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

std::vector<std::string> outputOf(const std::string& code) {
    auto captured = std::make_shared<std::vector<std::string>>();
    evalSrc(code, [captured](const std::string& m) { captured->push_back(m); });
    return *captured;
}

class ScopedVm {
public:
    explicit ScopedVm(bool enabled) { Evaluator::setBytecodeVmEnabledForTesting(enabled); }
    ~ScopedVm() { Evaluator::setBytecodeVmEnabledForTesting(std::nullopt); }
};

// Output under both engines, which must agree. The VM only runs function
// bodies, so each case also goes through a function.
std::vector<std::string> both(const std::string& code) {
    std::vector<std::string> interp, vm;
    {
        ScopedVm guard(false);
        interp = outputOf(code);
    }
    {
        ScopedVm guard(true);
        vm = outputOf(code);
    }
    EXPECT_EQ(interp, vm) << code;
    return vm;
}

} // namespace

TEST(FunctionRef, CallsABuiltin) {
    EXPECT_EQ(both("c = function_ref(\"cos\");\n"
                   "function f() = function_ref(\"cos\")(60);\n"
                   "echo(c(60), f(), function_ref(\"max\")(1, 5, 3), function_ref(\"str\")(\"a\", 1));"),
              std::vector<std::string>{"ECHO: 0.5, 0.5, 5, \"a1\""});
}

TEST(FunctionRef, CallsAUserFunctionBindingArgumentsAsACallDoes) {
    EXPECT_EQ(both("function sq(x, k=1) = k*x*x;\n"
                   "s = function_ref(\"sq\");\n"
                   "function g() = [s(3), s(3, k=2), s(k=3, x=2)];\n"
                   "echo(s(3), s(3, k=2), s(k=3, x=2), g());"),
              std::vector<std::string>{"ECHO: 9, 18, 12, [9, 18, 12]"});
}

TEST(FunctionRef, IsAFunctionValue) {
    EXPECT_EQ(both("function sq(x) = x*x;\n"
                   "function apply(f, x) = f(x);\n"
                   "echo(is_function(function_ref(\"sin\")), apply(function_ref(\"sq\"), 4),"
                   " [for (f = [function_ref(\"abs\"), function_ref(\"sq\")]) f(-3)]);"),
              std::vector<std::string>{"ECHO: true, 16, [3, 9]"});
}

TEST(FunctionRef, PrintsAndComparesByName) {
    EXPECT_EQ(both("function sq(x) = x*x;\n"
                   "c = function_ref(\"cos\");\n"
                   "echo(c, function_ref(\"sq\"), c == function_ref(\"cos\"), c == function_ref(\"sin\"),"
                   " function_ref(\"sq\") == function_ref(\"sq\"));"),
              std::vector<std::string>{"ECHO: function cos, function sq, true, false, true"});
}

TEST(FunctionRef, AUserFunctionShadowsABuiltin) {
    EXPECT_EQ(both("function norm(v) = 999;\necho(function_ref(\"norm\")([3, 4]));"),
              std::vector<std::string>{"ECHO: 999"});
}

TEST(FunctionRef, LooksTheFunctionUpFromTheCallSite) {
    EXPECT_EQ(both("function sq(x) = x*x;\n"
                   "module m() { function sq(x) = -x; echo(function_ref(\"sq\")(2)); }\n"
                   "function outer() = let(f = function_ref(\"sq\")) f(5);\n"
                   "m();\necho(function_ref(\"sq\")(2), outer());"),
              (std::vector<std::string>{"ECHO: -2", "ECHO: 4, 25"}));
}

TEST(FunctionRef, ReachesTheSpecialBuiltins) {
    EXPECT_EQ(both("module c(s) cube(s);\n"
                   "echo(function_ref(\"object\")(a=1).a, function_ref(\"render_module\")(\"c\", 2).volume,"
                   " function_ref(\"fragments\")(r=10, $fn=7));"),
              std::vector<std::string>{"ECHO: 1, 8, 7"});
}

TEST(FunctionRef, RejectsWhatItCannotReference) {
    const auto out = both("echo(function_ref(\"nope\"), function_ref(3), function_ref(), function_ref(\"import\"));");
    ASSERT_FALSE(out.empty());
    EXPECT_EQ(out.back(), "ECHO: undef, undef, undef, undef");
    EXPECT_TRUE(anyContains(out, "no function named 'nope'"));
    EXPECT_TRUE(anyContains(out, "function_ref() takes one argument"));
}

TEST(FunctionRef, IsAnnouncedAsAFeature) {
    EXPECT_EQ(both("echo(supported_feature(\"function-ref\"));"), std::vector<std::string>{"ECHO: 1"});
}

// `function NAME`: the same reference as syntax (needs the parser's
// FunctionReference node). Compiled code resolves it once, to a constant.
TEST(FunctionRef, SyntaxFormIsTheSameReference) {
    EXPECT_EQ(both("function sq(x, k=1) = k*x*x;\n"
                   "c = function cos;\n"
                   "function f() = let(s = function sq) [s(3, k=2), (function sin)(90)];\n"
                   "echo(c(60), f(), c, function sq, c == function_ref(\"cos\"), [function abs, function sq][1](4));"),
              std::vector<std::string>{"ECHO: 0.5, [18, 1], function cos, function sq, true, 16"});
}

TEST(FunctionRef, SyntaxFormLooksTheFunctionUpWhereItIsWritten) {
    EXPECT_EQ(both("function sq(x) = x*x;\n"
                   "function norm(v) = 999;\n"
                   "module m() { function sq(x) = -x; echo((function sq)(2)); }\n"
                   "function outer() = let(f = function sq) f(5);\n"
                   "m();\necho(outer(), (function norm)([3, 4]));"),
              (std::vector<std::string>{"ECHO: -2", "ECHO: 25, 999"}));
}

TEST(FunctionRef, SyntaxFormWarnsAboutAnUnknownName) {
    const auto out = both("function f() = function nope;\necho(function nope, f());");
    ASSERT_FALSE(out.empty());
    EXPECT_EQ(out.back(), "ECHO: undef, undef");
    EXPECT_TRUE(anyContains(out, "Ignoring unknown function 'nope'"));
}
