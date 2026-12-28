
// Modules as values (BelfrySCAD #1190): `module NAME`, module_ref("name") and
// module literals `module(...) { ... }`. A module call naming no module runs
// the module a variable of that name holds.

#include "openscad_cpp_evaluator/bytecode_compiler.hpp"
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

} // namespace

TEST(ModuleRef, CallsAUserModuleWithArgumentsAndChildren) {
    EXPECT_EQ(outputOf("module box(s) { cube(s); children(); }\n"
                       "m = module box;\n"
                       "v = render() { m(2) translate([5, 0, 0]) cube(1); };\n"
                       "echo(v.volume, is_module(m), is_function(m), m, m == module_ref(\"box\"));"),
              std::vector<std::string>{"ECHO: 9, true, false, module box, true"});
}

TEST(ModuleRef, CallsBuiltinModules) {
    EXPECT_EQ(outputOf("c = module cube; t = module translate; d = module difference;\n"
                       "v = render() { c(2); t([5, 0, 0]) c(1); };\n"
                       "w = render() { d() { c(2); c(1); } };\n"
                       "echo(v.volume, w.volume, c, c == (module cube), c == (module sphere));"),
              std::vector<std::string>{"ECHO: 9, 7, module cube, true, false"});
}

// render() written as a call is compiled to a passthrough; reached through a
// module value it runs its resolve function instead, with the same result.
TEST(ModuleRef, CallsRenderThroughAValue) {
    EXPECT_EQ(outputOf("r = module_ref(\"render\");  // `render` is a keyword, so no `module render`\n"
                       "v = render() { r() { cube(2); translate([5, 0, 0]) cube(1); } };\n"
                       "echo(v.volume);"),
              std::vector<std::string>{"ECHO: 9"});
}

TEST(ModuleRef, IsPassedToAModule) {
    EXPECT_EQ(outputOf("module box(s) cube(s);\n"
                       "module row(m, n) for (i = [0:n-1]) translate([3*i, 0, 0]) m(1);\n"
                       "a = render() { row(module cube, 3); };\n"
                       "b = render() { row(module box, 2); };\n"
                       "c = render() { row(module(s) { cube(2*s); }, 2); };\n"
                       "echo(a.volume, b.volume, c.volume);"),
              std::vector<std::string>{"ECHO: 3, 2, 16"});
}

TEST(ModuleLiteral, CapturesItsEnvironment) {
    EXPECT_EQ(outputOf("function scaled(k) = module(s) { cube(s*k); children(); };\n"
                       "m = scaled(2);\n"
                       "v = render() { m(1) translate([5, 0, 0]) cube(1); };\n"
                       "echo(v.volume);"),
              std::vector<std::string>{"ECHO: 9"});
}

// Inside two and three function literals: each hands on what the module reads.
TEST(ModuleLiteral, CapturesTheVariablesOfOuterFunctionLiterals) {
    EXPECT_EQ(outputOf("f = function(a) function(b) module(s) { echo(a, b, s); };\n"
                       "m = f(2)(3); m(4);\n"
                       "g = function(a) function(b) function(c) let(d = 9) module(s) { echo(a, b, c, d, s); };\n"
                       "n = g(1)(2)(3); n(4);\n"
                       "h = function(a, b) function(a) module() { echo(a, b); };\n"
                       "k = h(1, 2)(3); k();"),
              (std::vector<std::string>{"ECHO: 2, 3, 4", "ECHO: 1, 2, 3, 9, 4", "ECHO: 3, 2"}));
    // And the module body around them, once that is over.
    EXPECT_EQ(outputOf("module M(p) { $r = function(a) module() { echo(p, a); }; children(); }\n"
                       "M(5) { m = $r(1); m(); }"),
              std::vector<std::string>{"ECHO: 5, 1"});
}

TEST(ModuleLiteral, SeesItsChildren) {
    EXPECT_EQ(outputOf("m = module() { echo($children); children(1); };\n"
                       "v = render() { m() { cube(1); cube(2); } };\n"
                       "echo(v.volume);"),
              (std::vector<std::string>{"ECHO: 2", "ECHO: 8"}));
}

TEST(ModuleLiteral, PrintsAsItsSource) {
    EXPECT_EQ(outputOf("m = module(x) { cube(x); };\necho(m, is_module(m));"),
              std::vector<std::string>{"ECHO: module(x) { cube(x); }, true"});
}

TEST(ModuleLiteral, EachLiteralDrawsItsOwnBody) {
    // The same call site, two different modules: nothing cached may cross.
    EXPECT_EQ(outputOf("module apply(m) m();\n"
                       "a = render() { apply(module() { cube(1); }); };\n"
                       "b = render() { apply(module() { cube(2); }); };\n"
                       "echo(a.volume, b.volume);"),
              std::vector<std::string>{"ECHO: 1, 8"});
}

TEST(ModuleRef, ModulesWinOverVariables) {
    EXPECT_EQ(outputOf("module two() cube(2);\n"
                       "two = module(s) { cube(5); };\n"
                       "cube = module sphere;\n"
                       "v = render() { two(); translate([5, 0, 0]) cube(1); };\n"
                       "echo(v.volume);"),
              std::vector<std::string>{"ECHO: 9"});
}

TEST(ModuleRef, RejectsWhatIsNotAModule) {
    const auto out = outputOf("f = function(x) x;\nf();\nm = module cube;\necho(m(1));");
    ASSERT_FALSE(out.empty());
    EXPECT_EQ(out.back(), "ECHO: undef");
    EXPECT_TRUE(anyContains(out, "Ignoring unknown module 'f'"));
    EXPECT_TRUE(anyContains(out, "A module cannot be called as a function"));
}

TEST(ModuleRef, WarnsAboutAnUnknownName) {
    const auto out = outputOf("echo(module nope, module children, module_ref(\"nope\"), module_ref(3));");
    ASSERT_FALSE(out.empty());
    EXPECT_EQ(out.back(), "ECHO: undef, undef, undef, undef");
    EXPECT_TRUE(anyContains(out, "Ignoring unknown module 'nope'"));
    EXPECT_TRUE(anyContains(out, "module_ref(): no module named 'nope'"));
    EXPECT_TRUE(anyContains(out, "module_ref() takes one argument"));
}

TEST(ModuleRef, WorksInsideFunctionsAndModules) {
    // References and a literal, used inside function and module bodies.
    EXPECT_EQ(outputOf("module box(s) cube(s);\n"
                       "function pick(i) = [module box, module_ref(\"cube\"), module(s) { cube(3*s); }][i];\n"
                       "module run(i) { m = pick(i); m(1); }\n"
                       "v = render() { run(0); translate([5, 0, 0]) run(1); translate([10, 0, 0]) run(2); };\n"
                       "echo(v.volume);"),
              std::vector<std::string>{"ECHO: 29"});
}

// Declared in a module and called from outside its body: it still reads the
// variables of the module call it was taken from.
TEST(ModuleRef, KeepsTheVariablesOfTheModuleItIsDeclaredIn) {
    for (const std::string ref : {"module_ref(\"g\")", "module g"})
        EXPECT_EQ(outputOf("module M(p) { $r = " + ref + "; q = p + 1; module g(x) echo(p, q, x); children(); }\n"
                           "M(5) M(7) $r(1);\nM(5) { $r(2); }"),
                  (std::vector<std::string>{"ECHO: 7, 8, 1", "ECHO: 5, 6, 2"}));
}

TEST(ModuleRef, IsAnnouncedAsAFeature) {
    EXPECT_EQ(outputOf("echo(supported_feature(\"module-ref\"));"), std::vector<std::string>{"ECHO: 1"});
}

TEST(ModuleLiteral, GoesByTheNameItIsCalledThrough) {
    EXPECT_EQ(outputOf("m = module() { echo(parent_module(0), $parent_modules); };\nmodule outer() m();\nouter();"),
              std::vector<std::string>{"ECHO: \"m\", 2"});
}

// Module literals run on the VM: a body holding one still compiles (the
// literal becomes Op::MakeModuleClosure), and so does the literal's own body.
TEST(ModuleLiteral, CompilesToBytecode) {
    auto ast = parseSrc("function scaled(k) = let(j = k + 1) module(s) { cube(s*k*j); children(); };\n"
                        "module run(n) { m = module() { cube(n); }; m(); }");
    auto scope = oscad::buildScopes(ast);
    const auto& fn = static_cast<const oscad::FunctionDeclaration&>(*ast[0]);
    const auto& mod = static_cast<const oscad::ModuleDeclaration&>(*ast[1]);
    EXPECT_TRUE(tryCompileFunction(fn, scope->rootTable()).has_value());
    EXPECT_TRUE(tryCompileModuleBody(mod, scope->rootTable()).has_value());
    const auto& let = static_cast<const oscad::LetOp&>(*fn.expr);
    const auto& lit = static_cast<const oscad::ModuleLiteral&>(*let.body);
    EXPECT_TRUE(tryCompileModuleBody(*lit.decl, scope->rootTable()).has_value());
}

TEST(ModuleLiteral, CapturesSlotLocalsOnTheVm) {
    // k is a function parameter and j a let: both live in VM slots, which
    // the literal must carry with it once the function has returned.
    EXPECT_EQ(outputOf("function scaled(k) = let(j = k + 1) module(s) { cube(s*k*j); children(); };\n"
                       "function pick(i) = [for (t = [1, 2]) scaled(t)][i];\n"
                       "m = pick(1);\n"
                       "v = render() { m(1) translate([10, 0, 0]) cube(1); };\n"
                       "echo(v.volume);"),
              std::vector<std::string>{"ECHO: 217"});
}

// A leaf builtin module call gets its own op, its resolve function found at
// compile time.
TEST(ModuleBodyCompiles, BuiltinModuleCallsGetTheirOwnOp) {
    auto ast = parseSrc("module m(r) { cube(r); polygon([[0, 0], [1, 0], [0, 1]]); text(\"a\"); nope(); }");
    auto scope = oscad::buildScopes(ast);
    auto chunk = tryCompileModuleBody(static_cast<const oscad::ModuleDeclaration&>(*ast[0]), scope->rootTable());
    ASSERT_TRUE(chunk.has_value());
    int builtin = 0, moduleValue = 0, native = 0;
    for (const Instruction& ins : chunk->bodyCode) {
        builtin += ins.op == Op::CallBuiltinModule;
        moduleValue += ins.op == Op::CallModuleValue;
        native += ins.op == Op::NativeStatement;
    }
    EXPECT_EQ(builtin, 3);
    EXPECT_EQ(moduleValue, 1); // nope(): perhaps a module value; warned about at runtime if not
    EXPECT_EQ(native, 0);
}

// Recursion through a module value is as deep on the VM as through a named
// module (Op::CallModuleValue): it used to stop at kMaxUserCallDepth (30),
// every hop a native call.
TEST(ModuleRef, RecursesAsDeepAsANamedModuleOnTheVm) {
    EXPECT_EQ(outputOf("m = module(self, n) { if (n > 0) self(self, n - 1); else echo(parent_module(0)); };\n"
                       "module via(n) { r = module via; if (n > 0) r(n - 1); else echo(\"ref\"); }\n"
                       "m(m, 2000); via(2000);"),
              (std::vector<std::string>{"ECHO: \"self\"", "ECHO: \"ref\""}));
}
