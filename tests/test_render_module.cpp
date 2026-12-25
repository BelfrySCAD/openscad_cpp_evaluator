// render_module("name", args...): render() in expression position, reached
// through an ordinary function call so a library that must also load in
// OpenSCAD can contain it (BelfrySCAD #1188).

#include "test_helpers.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

std::vector<std::string> echoesOf(const std::string& code, Evaluated* out = nullptr) {
    auto captured = std::make_shared<std::vector<std::string>>();
    Evaluated e = evalSrc(code, [captured](const std::string& m) { captured->push_back(m); });
    if (out) *out = std::move(e);
    return *captured;
}

std::vector<std::string> only(const std::vector<std::string>& lines, const std::string& prefix) {
    std::vector<std::string> out;
    for (const std::string& l : lines)
        if (l.rfind(prefix, 0) == 0) out.push_back(l);
    return out;
}

} // namespace

TEST(RenderModule, MatchesRenderExpression) {
    const auto e = only(echoesOf("module c(s) cube(s);\n"
                                 "a = render_module(\"c\", 10);\n"
                                 "b = render() { c(10); };\n"
                                 "echo(a.volume, a.vertices == b.vertices, a.faces == b.faces, a._type);"),
                        "ECHO");
    ASSERT_EQ(e.size(), 1u);
    EXPECT_EQ(e[0], "ECHO: 1000, true, true, \"geom\"");
}

TEST(RenderModule, BindsArgumentsLikeAModuleCall) {
    const auto e = only(echoesOf("module m(a, b=1) cube([a, b, 1]);\n"
                                 "echo(render_module(\"m\", 2).volume,"
                                 " render_module(\"m\", 2, b=3).volume,"
                                 " render_module(\"m\", b=3, 2).volume);"),  // positional takes the next unbound
                        "ECHO");
    ASSERT_EQ(e.size(), 1u);
    EXPECT_EQ(e[0], "ECHO: 2, 6, 6");
}

TEST(RenderModule, PassesDollarVariables) {
    const auto e = only(echoesOf("module s() sphere(10);\n"
                                 "echo(len(render_module(\"s\", $fn=8).faces) < len(render_module(\"s\", $fn=64).faces));\n"
                                 "$fn = 8; a = render_module(\"s\"); echo(len(a.faces) == len(render_module(\"s\", $fn=8).faces));"),
                        "ECHO");
    ASSERT_EQ(e.size(), 2u);
    EXPECT_EQ(e[0], "ECHO: true");
    EXPECT_EQ(e[1], "ECHO: true");
}

TEST(RenderModule, MeasuresTwoDimensionalGeometry) {
    // BOSL2's case: an offset path, read back as vertices.
    const auto e = only(echoesOf("module _off(r, path) offset(delta=r) polygon(path);\n"
                                 "o = render_module(\"_off\", 1, path=[[0,0],[10,0],[10,10],[0,10]]);\n"
                                 "echo(o.dim, o.area);"),
                        "ECHO");
    ASSERT_EQ(e.size(), 1u);
    EXPECT_EQ(e[0], "ECHO: 2, 144");
}

TEST(RenderModule, LooksTheModuleUpFromTheCallSite) {
    const auto lines = echoesOf("module outer() { module inner() cube(2); echo(render_module(\"inner\").volume); }\n"
                                "outer();\n"
                                "x = render_module(\"inner\");\necho(x);");
    const auto e = only(lines, "ECHO");
    ASSERT_EQ(e.size(), 2u);
    EXPECT_EQ(e[0], "ECHO: 8");
    EXPECT_EQ(e[1], "ECHO: undef");
    EXPECT_TRUE(anyContains(lines, "render_module(): no user-defined module named 'inner'"));
}

TEST(RenderModule, DrawsNothing) {
    Evaluated ev;
    echoesOf("module c() cube(5);\nx = render_module(\"c\");\ncube(1);", &ev);
    size_t drawn = 0;
    for (const ColoredBody& b : ev.bodies)
        if (b.body && !b.body->IsEmpty()) ++drawn;
    EXPECT_EQ(drawn, 1u);
}

TEST(RenderModule, RejectsWhatItCannotRun) {
    const auto lines = echoesOf("module c() cube(1);\n"
                                "echo(render_module(), render_module(5), render_module(name=\"c\"), render_module(\"cube\"));");
    EXPECT_EQ(only(lines, "ECHO"), std::vector<std::string>{"ECHO: undef, undef, undef, undef"});
    EXPECT_TRUE(anyContains(lines, "render_module(): the first argument must be a module or a module's name"));
    EXPECT_TRUE(anyContains(lines, "render_module(): no user-defined module named 'cube'"));
}

// A module value where the name goes (BelfrySCAD #1190).
TEST(RenderModule, TakesAModuleValue) {
    EXPECT_EQ(only(echoesOf("module c(s, h=1) cube([s, s, h]);\n"
                            "m = module_ref(\"c\");\n"
                            "echo(render_module(m, 2).volume, render_module(module_ref(\"c\"), h=3, 2).volume);\n"
                            "o = object(draw=m); echo(render_module(o.draw, 5).volume);"), "ECHO"),
              (std::vector<std::string>{"ECHO: 4, 12", "ECHO: 25"}));
}

TEST(RenderModule, AModuleLiteralKeepsTheVariablesItWasWrittenWith) {
    const auto lines = echoesOf("function make(w) = module(h) { cube([w, w, h]); };\n"
                                "m = make(3);\n"
                                "echo(render_module(m, 2).volume);\n"
                                "function size(w) = render_module(module(h) { cube([w, w, h]); }, 1).volume;\n"
                                "echo(size(4));\n"
                                "o = object(w=5, draw=module(h) { cube([self.w, self.w, h]); });\n"
                                "echo(render_module(o.draw, 1).volume);"
                                "w = 9; echo(render_module(m, 2).volume);");
    EXPECT_EQ(lines, (std::vector<std::string>{"ECHO: 18", "ECHO: 16", "ECHO: 25", "ECHO: 18"}));
}

TEST(RenderModule, NamesALiteralInATrace) {
    const auto lines = echoesOf("x = render_module(module() { sphere(\"a\" + 1); echo(parent_module(0)); });");
    EXPECT_TRUE(anyContains(lines, "ECHO: \"<module literal>\"")) << ::testing::PrintToString(lines);
}

TEST(RenderModule, RefusesABuiltinModuleValueByName) {
    const auto lines = echoesOf("echo(render_module(module_ref(\"cube\"), 2), render_module(function(x) x));");
    EXPECT_EQ(only(lines, "ECHO"), std::vector<std::string>{"ECHO: undef, undef"});
    EXPECT_TRUE(anyContains(lines, "render_module(): no user-defined module named 'cube'"));
    EXPECT_TRUE(anyContains(lines, "render_module(): the first argument must be a module or a module's name"));
}

TEST(RenderModule, WarnsAboutAnUndeclaredArgumentAsAModuleCallDoes) {
    const auto lines = echoesOf("module c(s) cube(s);\nx = render_module(\"c\", 1, q=2);");
    EXPECT_TRUE(anyContains(lines, "q")) << "no warning about q";
}

TEST(RenderModule, IsAnnouncedAsAFeature) {
    EXPECT_EQ(only(echoesOf("echo(supported_feature(\"render-module\"));"), "ECHO"),
              std::vector<std::string>{"ECHO: 2"});
}

TEST(RenderModule, OutsideAnEvaluationWarnsAndIsUndef) {
    // A host evaluating an expression directly has no tree to build into.
    std::vector<std::string> log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* expr = exprSrc("render_module(\"c\")", ast);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    EXPECT_TRUE(std::holds_alternative<std::monostate>(ev.evalExprMaybeCompiled(*expr, ctx)));
    EXPECT_TRUE(anyContains(log, "render_module(): geometry is only available during evaluation"))
        << ::testing::PrintToString(log);
}

namespace {
// Resolves `code` on `ev`, which is left for the caller to inspect.
void resolveOn(Evaluator& ev, const std::string& code) {
    auto ast = parseSrc(code);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    ev.resolveTree(ast, ctx);
}
} // namespace

TEST(RenderModule, RestoresItsStateWhenTheModuleBodyThrows) {
    Evaluator ev;
    EXPECT_THROW(resolveOn(ev, "module m() { assert(false); cube(1); }\nx = render_module(\"m\");"), std::exception);
    EXPECT_FALSE(ev.measuringForTesting());
}

TEST(RenderModule, RestoresItsStateWhenMeasuringThrows) {
    // The open polyhedron warns while its geometry is built for the
    // measurement; a host cancels by throwing from the echo callback there.
    struct Cancel {};
    Evaluator ev([](const std::string& m) {
        if (m.find("mesh is not closed") != std::string::npos) throw Cancel{};
    });
    EXPECT_THROW(resolveOn(ev, "module m() polyhedron(points=[[0,0,0],[10,0,0],[0,10,0],[0,0,10]],"
                               " faces=[[0,1,2],[0,3,1],[0,2,3]]);\nx = render_module(\"m\");"),
                 Cancel);
    EXPECT_FALSE(ev.measuringForTesting());
}
