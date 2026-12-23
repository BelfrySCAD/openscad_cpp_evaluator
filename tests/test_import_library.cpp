// `lib = import("lib.scad")` (BelfrySCAD #1190): a library as an object,
// object(_type="lib", val=..., fn=..., mod=...), with the shortcuts that
// let `lib.shape();` and `lib.foo()` reach into mod and fn.

#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "test_helpers.hpp"

#include "openscad_cpp_parser/api.hpp"

#include <fstream>
#include <gtest/gtest.h>

using namespace oscadeval;
using oscadeval::test::tempPath;

namespace {

std::string writeFile(const std::string& name, const std::string& content) {
    const auto p = tempPath(name);
    std::ofstream(p) << content;
    return p.string();
}

struct Run {
    std::shared_ptr<std::vector<std::string>> log = std::make_shared<std::vector<std::string>>();
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    ResolvedUseScopes used;
    Evaluator ev{[log = log](const std::string& m) { log->push_back(m); }};
    std::vector<ColoredBody> bodies;
};

// `main` as a file beside the libraries, so a relative import finds them.
std::unique_ptr<Run> run(const std::string& main) {
    auto r = std::make_unique<Run>();
    const std::string path = writeFile("main.scad", main);
    r->ast = oscad::getASTFromFile(path);
    auto log = r->log;
    r->used = resolveUseScopes(r->ast, path, [log](const std::string& m) { log->push_back(m); });
    r->ev.setUsedFileGlobals(r->used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(r->used.rootScope.get());
    r->bodies = r->ev.evaluate(r->used.processedNodes, ctx);
    return r;
}

std::string lines(const std::vector<std::string>& log) {
    std::string s;
    for (const auto& l : log) s += l + "\n";
    return s;
}

const char* kLib = R"(
UP = [0, 0, 1];
_hidden = 5;
$special = 6;
r = rands(0, 1, 1)[0];
function box(x) = x * 2;
module box(x) cube(x);
function getr() = r;
function _priv() = 1;
cube = 99;
module usesCube() cube(1);
)";

} // namespace

TEST(ImportLibrary, ShapeAndExplicitForms) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("lib = import(\"" + lib + "\");\n"
                 "echo(lib._type, lib.val);\n"
                 "echo(lib.fn.box(3), is_function(lib.fn.box), is_module(lib.mod.box), is_function(lib.mod.box));\n"
                 "echo([for (k = lib.fn) k], [for (k = lib.mod) k]);\n");
    const std::string out = lines(*r->log);
    EXPECT_NE(out.find("ECHO: \"lib\", { UP : [0, 0, 1], r : "), std::string::npos) << out;
    EXPECT_NE(out.find(", cube : 99 }"), std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: 6, true, true, false"), std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: [\"box\", \"getr\"], [\"box\", \"usesCube\"]"), std::string::npos) << out;
}

TEST(ImportLibrary, PrivatesAndDollarNames) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("a = import(\"" + lib + "\"); b = import(\"" + lib + "\", privates=true);\n"
                 "echo(is_undef(a.val._hidden), b.val._hidden, b.fn._priv(), is_undef(b.val[\"$special\"]));\n");
    EXPECT_NE(lines(*r->log).find("ECHO: true, 5, 1, true"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, GlobalsOnceAndSharedScope) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("use <" + lib + ">\n"
                 "a = import(\"" + lib + "\"); b = import(\"" + lib + "\");\n"
                 "echo(a == b, a.val.r == b.val.r, a.fn.getr() == a.val.r, getr() == a.val.r);\n");
    EXPECT_NE(lines(*r->log).find("ECHO: true, true, true, true"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, NoLeakageEitherWay) {
    const std::string lib = writeFile("lib.scad", R"(
k = 1;
function readsK() = k;
function readsCallerOnly() = callerOnly;
module drawsCube() cube(2);
)");
    auto r = run("module cube(s) sphere(s);\n"
                 "k = 100; callerOnly = 7;\n"
                 "lib = import(\"" + lib + "\");\n"
                 "echo(lib.fn.readsK(), is_undef(lib.fn.readsCallerOnly()));\n"
                 "echo(is_undef(readsK));\n"
                 "m = lib.mod.drawsCube; m();\n");
    const std::string out = lines(*r->log);
    EXPECT_NE(out.find("ECHO: 1, true"), std::string::npos) << out;
    ASSERT_EQ(r->bodies.size(), 1u);
    // The library's cube(2) is the builtin, not the caller's sphere-drawing cube.
    EXPECT_NEAR(r->bodies[0].body->Volume(), 8.0, 1e-9);
}

TEST(ImportLibrary, IncludesAreExportedUsesAreNot) {
    const std::string inner = writeFile("inner.scad", "function inc() = 1; INC = 2;");
    const std::string used = writeFile("used.scad", "function usedFn() = 3;");
    const std::string lib = writeFile("lib.scad", "include <" + inner + ">\nuse <" + used + ">\nfunction own() = usedFn();");
    auto r = run("lib = import(\"" + lib + "\");\n"
                 "echo([for (k = lib.fn) k], lib.val.INC, lib.fn.own());\n");
    EXPECT_NE(lines(*r->log).find("ECHO: [\"inc\", \"own\"], 2, 3"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, ASyntaxErrorIsAnImportError) {
    const std::string lib = writeFile("lib.scad", "function f( = 1;");
    try {
        run("lib = import(\"" + lib + "\");");
        FAIL() << "no error";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("import: Syntax error in "), std::string::npos) << e.what();
    }
}

// -- Shortcuts --------------------------------------------------------------

TEST(LibraryShortcuts, PositionPicksTheNamespace) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("lib = import(\"" + lib + "\");\n"
                 "echo(lib.box(3), lib.UP, lib[\"UP\"]);\n"
                 "lib.box(2);\n"
                 "lib.mod.box(1);\n");
    EXPECT_NE(lines(*r->log).find("ECHO: 6, [0, 0, 1], undef"), std::string::npos) << lines(*r->log);
    ASSERT_EQ(r->bodies.size(), 2u);
}

TEST(LibraryShortcuts, OwnKeysComeFirst) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("lib0 = import(\"" + lib + "\");\n"
                 "lib = object(lib0, box=function(x) -x, UP=\"own\", shape=module() { sphere(1); });\n"
                 "echo(lib.box(3), lib.UP, lib.fn.box(3));\n"
                 "lib.box(2);\n"
                 "lib.shape();\n");
    EXPECT_NE(lines(*r->log).find("ECHO: -3, \"own\", 6"), std::string::npos) << lines(*r->log);
    // The own `box` is a function, so the statement call still finds lib.mod.box.
    ASSERT_EQ(r->bodies.size(), 2u);
}

TEST(LibraryShortcuts, ValHoldsCallables) {
    auto r = run("o = object(val=object(f=function(x) x+1, m=module() { cube(1); }));\n"
                 "echo(o.f(1));\n"
                 "o.m();\n");
    EXPECT_NE(lines(*r->log).find("ECHO: 2"), std::string::npos) << lines(*r->log);
    ASSERT_EQ(r->bodies.size(), 1u);
}

TEST(LibraryShortcuts, AnObjectWithoutSectionsBehavesAsBefore) {
    auto r = run("o = object(f=function(x) x*10, m=module(s) { cube(s); });\n"
                 "echo(o.f(2), is_undef(o.nope));\n"
                 "o.m(2);\n");
    EXPECT_NE(lines(*r->log).find("ECHO: 20, true"), std::string::npos) << lines(*r->log);
    ASSERT_EQ(r->bodies.size(), 1u);
    EXPECT_NEAR(r->bodies[0].body->Volume(), 8.0, 1e-9);
}

TEST(LibraryShortcuts, AMissNamesTheMember) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("lib = import(\"" + lib + "\");\n"
                 "x = lib.nope(1);\n"
                 "lib.mod.nope();\n"
                 "y = lib.mod.box(1);\n");
    const std::string out = lines(*r->log);
    EXPECT_NE(out.find("Ignoring unknown function 'lib.nope'"), std::string::npos) << out;
    EXPECT_NE(out.find("Ignoring unknown module 'lib.mod.nope'"), std::string::npos) << out;
    EXPECT_NE(out.find("A module cannot be called as a function"), std::string::npos) << out;
}

TEST(LibraryShortcuts, ReceiverFromAParameterAndALoop) {
    auto r = run("module drawAll(objs) for (o = objs) o.m();\n"
                 "function callIt(o) = o.f(1);\n"
                 "a = object(m=module() { cube(1); }, f=function(x) x+1);\n"
                 "drawAll([a, a]);\n"
                 "echo(callIt(a), let(b = a) b.f(5));\n");
    EXPECT_NE(lines(*r->log).find("ECHO: 2, 6"), std::string::npos) << lines(*r->log);
    ASSERT_EQ(r->bodies.size(), 2u);
}
