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

#if defined(_WIN32)
void setEnv(const char* k, const std::string& v) { _putenv_s(k, v.c_str()); }
#else
void setEnv(const char* k, const std::string& v) { setenv(k, v.c_str(), 1); }
#endif

std::string writeFile(const std::string& name, const std::string& content) {
    const auto p = tempPath(name);
    std::ofstream(p) << content;
    return p.generic_string();  // forward slashes: it goes inside .scad string literals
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

// The bindings' path (BelfrySCAD's every render): includes come from the
// shared parse cache, so the main program and a library can hold the very
// same included nodes.
std::unique_ptr<Run> runShared(const std::string& main, int runs = 1) {
    auto r = std::make_unique<Run>();
    const std::string path = writeFile("main.scad", main);
    oscad::ParsedProgram program = oscad::getProgramFromFile(path);
    auto log = r->log;
    r->used = resolveUseScopes(program.nodes, path, [log](const std::string& m) { log->push_back(m); });
    r->ev.setUsedFileGlobals(r->used.usedFileGlobals);
    for (int i = 0; i < runs; ++i) {
        EvalContext ctx = EvalContext::makeRoot(r->used.rootScope.get());
        r->bodies = r->ev.evaluate(r->used.processedNodes, ctx);
    }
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

// The caller's own `wall`, set after the library was loaded, used to hide the
// library's from the library's own code.
TEST(ImportLibrary, TheCallersVariablesNeverHideTheLibrarys) {
    const std::string lib = writeFile("lib.scad", "wall = 2; function w() = wall; module m() cube(wall); module e() echo(wall);");
    auto r = run("b = import(\"" + lib + "\"); wall = 9;\necho(b.w(), wall); b.e(); b.m();");
    EXPECT_EQ(lines(*r->log), "ECHO: 2, 9\nECHO: 2\n");
    ASSERT_EQ(r->bodies.size(), 1u);
    EXPECT_NEAR(r->bodies[0].body->Volume(), 8.0, 1e-9);
    // A used file's globals are read once too, here by x.
    auto u = run("use <" + lib + ">\nx = w(); wall = 9;\necho(x, w(), wall);");
    EXPECT_EQ(lines(*u->log), "ECHO: 2, 2, 9\n");
}

// The library's own names, its globals and helper modules, still resolve there.
TEST(ImportLibrary, RenderModuleMeasuresALibraryModule) {
    const std::string lib = writeFile("measured.scad", "wall = 2;\nmodule _slab(s) cube([s, s, wall]);\nmodule plate(s) _slab(s);\n");
    auto r = run("b = import(\"" + lib + "\"); wall = 9;\n"
                 "echo(render_module(b.mod.plate, 5).volume, render_module(b.mod.plate, s=1).volume);");
    EXPECT_EQ(lines(*r->log), "ECHO: 50, 2\n");
    EXPECT_TRUE(r->bodies.empty());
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

// -- self -------------------------------------------------------------------

namespace {
std::string echoes(const std::string& src) {
    auto r = run(src);
    return lines(*r->log);
}
} // namespace

TEST(Self, FunctionalUpdateChains) {
    const std::string out = echoes(
        "o = object(_type=\"incr\", x=0, incr=function(y=1) object(self, x=self.x+y));\n"
        "o2 = o.incr(); o3 = o.incr().incr(); o4 = o3.incr(10);\n"
        "echo(o2.x, o3.x, o4.x, o4._type);\n");
    EXPECT_NE(out.find("ECHO: 1, 2, 12, \"incr\""), std::string::npos) << out;
}

TEST(Self, ADetachedMethodKeepsItsObject) {
    auto r = run("c = object(r=2, area=function() self.r*self.r, draw=module(h) { cylinder(r=self.r, h=h); });\n"
                 "a = c.area; d = c.draw;\n"
                 "echo(a());\n"
                 "d(1);\n");
    EXPECT_NE(lines(*r->log).find("ECHO: 4"), std::string::npos) << lines(*r->log);
    ASSERT_EQ(r->bodies.size(), 1u);
}

TEST(Self, ACopyRebinds) {
    const std::string out = echoes(
        "c = object(r=2, area=function() self.r*self.r);\n"
        "echo(object(c, r=3).area(), c.area());\n");
    EXPECT_NE(out.find("ECHO: 9, 4"), std::string::npos) << out;
}

TEST(Self, ABoundMethodStaysBound) {
    const std::string out = echoes(
        "c = object(r=2, area=function() self.r*self.r);\n"
        "k = object(r=5, m=c.area);\n"
        "echo(k.m());\n");
    EXPECT_NE(out.find("ECHO: 4"), std::string::npos) << out;
}

TEST(Self, BracketsAreRaw) {
    const std::string out = echoes(
        "c = object(r=2, area=function() self.r*self.r);\n"
        "f = c[\"area\"];\n"
        "echo(is_undef(f()));\n");
    EXPECT_NE(out.find("Ignoring unknown variable \"self\": a function or module literal has self only when read from an object"),
              std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: true"), std::string::npos) << out;
}

TEST(Self, Equality) {
    const std::string out = echoes(
        "c = object(r=2, area=function() self.r, plain=function() 1);\n"
        "d = object(c);\n"
        "echo(c.area == c.area, c.area == d.area, c.plain == d.plain, c.plain == c[\"plain\"], c.area == c[\"area\"]);\n");
    EXPECT_NE(out.find("ECHO: true, false, true, true, false"), std::string::npos) << out;
}

TEST(Self, TheReceiverIsTheObjectReadFrom) {
    const std::string out = echoes(
        "lib = object(tag=\"outer\", val=object(tag=\"inner\", who=function() self.tag));\n"
        "echo(lib.who(), lib.val.who());\n");
    EXPECT_NE(out.find("ECHO: \"outer\", \"inner\""), std::string::npos) << out;
}

TEST(Self, NestedLiteralsCaptureLexically) {
    const std::string out = echoes(
        "c = object(r=2, adder=function() function(y) self.r + y);\n"
        "other = object(r=100, f=c.adder());\n"
        "echo(c.adder()(1), other.f(1));\n");
    EXPECT_NE(out.find("ECHO: 3, 3"), std::string::npos) << out;
}

TEST(Self, ChildrenSeeTheCallersSelf) {
    auto r = run("inner = object(s=1, wrap=module() { echo(\"in\", self.s); children(); });\n"
                 "outer = object(s=2, go=module() { inner.wrap() echo(\"child\", self.s); });\n"
                 "outer.go();\n");
    const std::string out = lines(*r->log);
    EXPECT_NE(out.find("ECHO: \"in\", 1"), std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: \"child\", 2"), std::string::npos) << out;
}

TEST(Self, ALocalNamedSelfShadowsIt) {
    const std::string out = echoes(
        "c = object(r=2, f=function(self) self, g=function() let(self = 7) self);\n"
        "echo(c.f(5), c.g());\n");
    EXPECT_NE(out.find("ECHO: 5, 7"), std::string::npos) << out;
}

TEST(Self, RecursionThroughSelf) {
    const std::string out = echoes(
        "m = object(fact=function(n) n <= 1 ? 1 : n * self.fact(n - 1));\n"
        "echo(m.fact(5));\n");
    EXPECT_NE(out.find("ECHO: 120"), std::string::npos) << out;
}

TEST(Self, NamedDeclarationsAndPlainLiteralsAreUnchanged) {
    const std::string out = echoes(
        "function f() = 1;\n"
        "g = function(x) x;\n"
        "o = object(f=function_ref(\"f\"), g=g);\n"
        "echo(o.f == function_ref(\"f\"), o.g == g, is_function(o.g));\n");
    EXPECT_NE(out.find("ECHO: true, true, true"), std::string::npos) << out;
}

TEST(Self, IsAnOrdinaryNameOutsideALiteral) {
    const std::string out = echoes("self = 3; echo(self);\n");
    EXPECT_NE(out.find("ECHO: 3"), std::string::npos) << out;
}

TEST(ImportLibrary, FeaturesAreAdvertised) {
    const std::string out = echoes("echo(supported_feature(\"import-library\"), supported_feature(\"self\"));");
    EXPECT_NE(out.find("ECHO: 1, 1"), std::string::npos) << out;
}

TEST(ImportLibrary, FoundInTheLibrariesFolder) {
    // As `use <mylib/lib.scad>` would find it: through OPENSCADPATH. ctest
    // runs each test in its own process, so setting it here is contained.
    const auto dir = tempPath("libs");
    std::filesystem::create_directories(dir / "mylib");
    std::ofstream(dir / "mylib" / "lib.scad") << kLib;
    setEnv("OPENSCADPATH", dir.generic_string());
    auto r = run("lib = import(\"mylib/lib.scad\"); echo(lib.fn.box(1));");
    setEnv("OPENSCADPATH", "");
    EXPECT_NE(lines(*r->log).find("ECHO: 2"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, DollarDefaultsFromTheLibrarysTopLevel) {
    const std::string lib = writeFile("lib.scad", R"(
$mode = "lib default";
function mode() = $mode;
module show() echo($mode);
)");
    const std::string out = echoes("lib = import(\"" + lib + "\");\n"
                                   "echo(lib.mode(), let($mode = \"caller\") lib.mode());\n"
                                   "lib.show();\n"
                                   "echo(is_undef($mode));\n");
    EXPECT_NE(out.find("ECHO: \"lib default\", \"caller\""), std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: \"lib default\"\n"), std::string::npos) << out;
    EXPECT_NE(out.find("ECHO: true"), std::string::npos) << out;
}

// -- Review fixes -----------------------------------------------------------

TEST(ImportLibrary, SharedIncludesKeepTheMainFilesScope) {
    // The library includes what main includes: importing it must not move
    // main's own copy of those nodes into the library's scope.
    const std::string common = writeFile("common.scad", "size = 1; function sz() = size; module part() cube(sz());");
    const std::string lib = writeFile("mylib.scad", "include <" + common + ">\nmodule widget() part();");
    auto r = runShared("include <" + common + ">\nsize = 2;\ns = sz();\nw = import(\"" + lib + "\");\npart();\necho(s);", 2);
    ASSERT_EQ(r->bodies.size(), 1u) << lines(*r->log);
    EXPECT_NEAR(r->bodies[0].body->Volume(), 8.0, 1e-9) << lines(*r->log);
    EXPECT_FALSE(oscadeval::test::anyContains(*r->log, "unknown variable")) << lines(*r->log);
}

TEST(ImportLibrary, ImportingTheMainFileLeavesItsGlobalsAlone) {
    const std::string path = tempPath("main.scad").generic_string();
    auto r = runShared("r = rands(0, 1, 1)[0]; function g() = r;\nme = import(\"" + path + "\");\necho(r == g());");
    EXPECT_NE(lines(*r->log).find("ECHO: true"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, AFileUsedByMainAndByTheLibraryIsOneFile) {
    const std::string x = writeFile("X.scad", "r = rands(0, 1, 1)[0]; function getr() = r;");
    const std::string lib = writeFile("lib.scad", "use <" + x + ">\nfunction lr() = getr();");
    auto r = run("use <" + x + ">\nL = import(\"" + lib + "\");\nX = import(\"" + x + "\");\n"
                 "echo(getr() == L.fn.lr(), getr() == X.fn.getr());");
    EXPECT_NE(lines(*r->log).find("ECHO: true, true"), std::string::npos) << lines(*r->log);
}

TEST(ImportLibrary, AValueMissWarns) {
    const std::string lib = writeFile("lib.scad", kLib);
    auto r = run("L = import(\"" + lib + "\");\nx = L.NOPE;\ny = L.val.NOPE2;\no = object(a = 1);\nz = o.nope;");
    const std::string out = lines(*r->log);
    EXPECT_NE(out.find("Ignoring unknown variable \"L.NOPE\""), std::string::npos) << out;
    EXPECT_NE(out.find("Ignoring unknown variable \"L.val.NOPE2\""), std::string::npos) << out;
    EXPECT_EQ(out.find("o.nope"), std::string::npos) << out;  // a plain object stays silent
}

TEST(ImportLibrary, DollarDefaultsDoNotDependOnAUseLine) {
    const std::string lib = writeFile("lib.scad", "$mode = \"lib default\"; function mode() = $mode;");
    const std::string used = writeFile("used.scad", "$umode = \"used\"; function umode() = $umode;");
    auto r = run("use <" + lib + ">\nuse <" + used + ">\nL = import(\"" + lib + "\");\necho(L.mode(), is_undef(umode()));");
    EXPECT_NE(lines(*r->log).find("ECHO: \"lib default\", true"), std::string::npos) << lines(*r->log);
}
