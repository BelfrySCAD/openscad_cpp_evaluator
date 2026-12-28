// Tests for `use <file>` statement resolution (eval_use.hpp/.cpp) --
// cross-checked directly against the Python reference's resolve_use_scopes
// on identical fixtures before being ported here (no existing Python test
// suite for this feature to port test cases *from* -- these were written
// from scratch, then verified byte-for-byte against real Python output).

#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"

#include "openscad_cpp_parser/api.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

using namespace oscadeval;

namespace {

std::filesystem::path writeFile(const std::string& name, const std::string& content) {
    const auto p = std::filesystem::temp_directory_path() / ("oscad_use_test_" + name);
    std::ofstream out(p);
    out << content;
    return p;
}

struct UseEvaluated {
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    ResolvedUseScopes used;
    Evaluator ev;
    std::vector<ColoredBody> bodies;
};

UseEvaluated evalFile(const std::filesystem::path& path, EchoFn echoFn = {}) {
    UseEvaluated e{oscad::getASTFromFile(path.string()), {}, Evaluator(echoFn), {}};
    e.used = resolveUseScopes(e.ast, path.string(), echoFn);
    e.ev.setUsedFileGlobals(e.used.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(e.used.rootScope.get());
    e.bodies = e.ev.evaluate(e.used.processedNodes, ctx);
    return e;
}

} // namespace

TEST(UseStatement, InjectsFunctionAndModuleButNotVariables) {
    auto lib = writeFile("lib1.scad", "lib_var = 100;\n"
                                       "function lib_add(a, b) = a + b + lib_var;\n"
                                       "module lib_cube(s) { cube(s); }\n");
    auto main = writeFile("main1.scad", "use <" + lib.string() + ">\n"
                                         "echo(lib_add(1, 2));\n"
                                         "echo(is_undef(lib_var));\n"
                                         "lib_cube(5);\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });

    // Two, not three: is_undef() is a probe and does not warn about the name
    // it is asking about -- matching the reference, which is silent for this
    // exact script. `ECHO: true` is what proves lib_var wasn't injected; the
    // warning this used to also assert was our own divergence, not the point.
    ASSERT_EQ(echoed.size(), 2u);
    EXPECT_EQ(echoed[0], "ECHO: 103"); // 1 + 2 + lib_var(100) -- proves lib_add's body resolves
                                        // lib_var from *its own* file's scope (reanchoring)
    EXPECT_EQ(echoed[1], "ECHO: true"); // is_undef(lib_var) in main's own scope -- NOT injected
    EXPECT_EQ(e.bodies.size(), 1u);     // lib_cube(5) still produced geometry
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

TEST(UseStatement, NestedUseNotReExported) {
    auto base = writeFile("base2.scad", "function base_fn(x) = x * 10;\n");
    auto mid = writeFile("mid2.scad", "use <" + base.string() + ">\n"
                                       "function mid_fn(x) = base_fn(x) + 1;\n");
    auto main = writeFile("main2.scad", "use <" + mid.string() + ">\n"
                                         "echo(mid_fn(5));\n"
                                         "echo(is_undef(base_fn(5)));\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });

    ASSERT_EQ(echoed.size(), 3u);
    EXPECT_EQ(echoed[0], "ECHO: 51"); // mid_fn can call base_fn (its own use)
    EXPECT_NE(echoed[1].find("WARNING: Ignoring unknown function 'base_fn'"), std::string::npos); // not re-exported
    EXPECT_EQ(echoed[2], "ECHO: true");
    std::filesystem::remove(base);
    std::filesystem::remove(mid);
    std::filesystem::remove(main);
}

TEST(UseStatement, MissingFileSilentlySkipped) {
    // Real OpenSCAD (and this port's own Python reference) doesn't warn at
    // all for a use target that can't be found -- verified directly
    // against the Python reference.
    auto main = writeFile("main3.scad", "use <does_not_exist_xyz_12345.scad>\n"
                                         "cube(2);\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_TRUE(echoed.empty());
    EXPECT_EQ(e.bodies.size(), 1u);
    std::filesystem::remove(main);
}

// Only what is missing is left out, as in OpenSCAD -- a file its include
// includes counts too. (The main file's own missing include stays an error.)
TEST(UseStatement, MissingIncludeInAUsedFileWarnsAndKeepsTheRest) {
    auto mid = writeFile("incmid.scad", "include <does_not_exist_b.scad>\nfunction mid() = 2;\n");
    auto lib = writeFile("inclib.scad", "function first() = 1;\ninclude <does_not_exist_a.scad>\ninclude <" + mid.string() +
                                            ">\ninclude <" + mid.string() + ">\nmodule zz() cube(mid());\n");
    auto main = writeFile("incmain.scad", "use <" + lib.string() + ">\nuse <" + lib.string() +
                                              ">\necho(first(), mid());\nzz();\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 3u);
    EXPECT_EQ(echoed[0].find("WARNING: Can't find include file 'does_not_exist_a.scad'. in file "), 0u) << echoed[0];
    EXPECT_NE(echoed[0].find("inclib.scad, line 2"), std::string::npos) << echoed[0];
    EXPECT_EQ(echoed[1].find("WARNING: Can't find include file 'does_not_exist_b.scad'. in file "), 0u) << echoed[1];
    EXPECT_NE(echoed[1].find("incmid.scad, line 1"), std::string::npos) << echoed[1];
    EXPECT_EQ(echoed[2], "ECHO: 1, 2");
    EXPECT_EQ(e.bodies.size(), 1u);
    std::filesystem::remove(mid);
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

TEST(UseStatement, SyntaxErrorInUsedFileLogsAndContinues) {
    auto bad = writeFile("bad4.scad", "this is not valid scad ((((\n");
    auto main = writeFile("main4.scad", "use <" + bad.string() + ">\n"
                                         "cube(2);\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 1u);
    EXPECT_NE(echoed[0].find("use error:"), std::string::npos);
    EXPECT_EQ(e.bodies.size(), 1u); // evaluation continues with just main's own nodes
    std::filesystem::remove(bad);
    std::filesystem::remove(main);
}

// Whatever its name: only a file that is not there is passed over in silence.
TEST(UseStatement, AnErrorInAUsedFileNamedNotFoundIsReported) {
    for (const char* name : {"part not found.scad", "No such file.scad"}) {
        auto bad = writeFile(name, "x = ;\n");
        auto main = writeFile("mainnf.scad", "use <" + bad.string() + ">\ncube(2);\n");
        std::vector<std::string> echoed;
        UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
        ASSERT_EQ(echoed.size(), 1u) << name;
        EXPECT_EQ(echoed[0].find("use error: Syntax error in "), 0u) << echoed[0];
        EXPECT_EQ(e.bodies.size(), 1u);
        std::filesystem::remove(bad);
        std::filesystem::remove(main);
    }
}

TEST(UseStatement, NoUseStatementsLeavesOwnNodesUnchanged) {
    auto main = writeFile("main5.scad", "cube(3);\n");
    UseEvaluated e = evalFile(main);
    EXPECT_EQ(e.used.processedNodes.size(), e.ast.size());
    EXPECT_EQ(e.bodies.size(), 1u);
    std::filesystem::remove(main);
}

// A file's globals are evaluated ONCE per run. OpenSCAD re-evaluates a used
// file's globals on every call into it (a long-standing upstream bug, not
// reference behaviour); this evaluator used to re-evaluate ANY global on
// every READ from inside a function, so `g() != g()` below.
TEST(UseStatement, UsedFileGlobalsEvaluatedOncePerRun) {
    auto lib = writeFile("lib_once.scad", "r = rands(0, 1, 1);\n"
                                           "function g() = r;\n"
                                           "function h() = r;\n");
    auto main = writeFile("main_once.scad", "use <" + lib.string() + ">\n"
                                             "echo(g() == g(), g() == h());\n");
    std::vector<std::string> echoed;
    evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 1u);
    EXPECT_EQ(echoed[0], "ECHO: true, true");
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

// Source order, eagerly, so a later global read from an earlier one's
// initializer is undef with one warning -- what OpenSCAD prints too (three
// times there, once per call).
TEST(UseStatement, UsedFileForwardReadIsUndef) {
    auto lib = writeFile("lib_fwd.scad", "q = is_undef(w) ? \"early\" : w;\n"
                                          "w = 5;\n"
                                          "function uq() = q;\n"
                                          "function uw() = w;\n");
    auto main = writeFile("main_fwd.scad", "use <" + lib.string() + ">\n"
                                            "echo(uq(), uw(), uq());\n");
    std::vector<std::string> echoed;
    evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 1u);
    EXPECT_EQ(echoed[0], "ECHO: \"early\", 5, \"early\"");
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

// The main file's globals go the same way: read back from the values the
// top-level pass already computed, never re-evaluated.
TEST(UseStatement, MainFileGlobalReadFromFunctionIsStable) {
    auto main = writeFile("main_stable.scad", "r = rands(0, 1, 1);\n"
                                               "function f() = r;\n"
                                               "echo(f() == f(), f() == r);\n"
                                               "x = g();\n"
                                               "function g() = y;\n"
                                               "y = 1;\n"
                                               "echo(x);\n");
    std::vector<std::string> echoed;
    evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 3u);
    EXPECT_NE(echoed[0].find("Ignoring unknown variable \"y\""), std::string::npos); // forward read: undef, as in OpenSCAD
    EXPECT_EQ(echoed[1], "ECHO: true, true");
    EXPECT_EQ(echoed[2], "ECHO: undef");
    std::filesystem::remove(main);
}

// BelfrySCAD #809: OpenSCAD evaluates a reassigned variable at its FIRST
// assignment with its LAST value, so a main file overriding an included
// library's default changes everything the library derives from it -- the
// standard way to configure a library. And it says nothing: overriding an
// included file's variable is configuration, not a mistake. Expected values
// and warnings checked against OpenSCAD 2026.02.01.
TEST(IncludeReassignment, MainFileOverrideReachesValuesTheLibraryDerives) {
    auto lib = writeFile("reassign_lib.scad", "x = 1;\ny = x * 10;\no = object(k = 5);\np = o.k;\n");
    auto main = writeFile("reassign_main.scad", "include <" + lib.string() + ">\n"
                                                 "x = 2;\no = object(k = 7);\necho(y = y, p = p);\n");
    std::vector<std::string> out;
    evalFile(main, [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 1u) << "no warnings: overriding an include is configuration";
    EXPECT_EQ(out[0], "ECHO: y = 20, p = 7");
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

TEST(IncludeReassignment, IncludeOverwritingTheMainFileWarnsNamingIt) {
    auto lib = writeFile("reassign_lib2.scad", "a = 1;\n");
    auto main = writeFile("reassign_main2.scad", "a = 2;\ninclude <" + lib.string() + ">\necho(a = a);\n");
    std::vector<std::string> out;
    evalFile(main, [&](const std::string& m) { out.push_back(m); });
    ASSERT_EQ(out.size(), 2u);
    EXPECT_EQ(out[0], "WARNING: \"a\" was assigned on line 1 of \"" + main.filename().string() +
                          "\" but was overwritten in file " + lib.filename().string() + ", line 1");   // both named from the main file's directory
    EXPECT_EQ(out[1], "ECHO: a = 1");
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
}

// --- cycles and fan-out (2026-12 security audit) ----------------------------

TEST(UseStatement, AFileUsingItselfIsQuietAndStillWorks) {
    // Recursed until the stack overflowed.
    auto self = writeFile("self.scad", "use <oscad_use_test_self.scad>\nfunction f() = 1;\necho(f());\n");
    std::vector<std::string> echoed;
    evalFile(self, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_EQ(echoed, std::vector<std::string>{"ECHO: 1"});
    std::filesystem::remove(self);
}

TEST(UseStatement, TwoFilesUsingEachOtherSeeEachOthersDeclarations) {
    // b uses c uses b: as in OpenSCAD (checked, 2026.11-RC1), c's fc() can
    // call b's fb(), and each body reads its own file's globals.
    auto b = writeFile("cyc_b.scad", "use <oscad_use_test_cyc_c.scad>\nbv = 2;\nfunction fb() = bv;\necho(fc());\n");
    auto c = writeFile("cyc_c.scad", "use <oscad_use_test_cyc_b.scad>\ncv = 1;\nfunction fc() = fb() + cv;\n");
    std::vector<std::string> echoed;
    evalFile(b, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_EQ(echoed, std::vector<std::string>{"ECHO: 3"});
    std::filesystem::remove(b);
    std::filesystem::remove(c);
}

TEST(UseStatement, AUseBackToTheMainFileSeesItsDeclarations) {
    auto a = writeFile("back_a.scad", "use <oscad_use_test_back_b.scad>\nfunction fa() = 10;\necho(fb());\n");
    auto b = writeFile("back_b.scad", "use <oscad_use_test_back_a.scad>\nfunction fb() = fa() + 1;\n");
    std::vector<std::string> echoed;
    evalFile(a, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_EQ(echoed, std::vector<std::string>{"ECHO: 11"});
    std::filesystem::remove(a);
    std::filesystem::remove(b);
}

TEST(UseStatement, UsesDoublingAtEveryLevelLoadEachFileOnce) {
    // f_k uses g_k and h_k, which both use f_{k+1}: each file used to be
    // resolved again at every use, 2^40 times for the last.
    const int levels = 40;
    std::vector<std::filesystem::path> files;
    for (int k = 0; k < levels; ++k) {
        const std::string next = "oscad_use_test_fan_f" + std::to_string(k + 1) + ".scad";
        files.push_back(writeFile("fan_f" + std::to_string(k) + ".scad",
                                  "use <oscad_use_test_fan_g" + std::to_string(k) + ".scad>\nuse <oscad_use_test_fan_h" +
                                      std::to_string(k) + ".scad>\nfunction f" + std::to_string(k) + "() = 1;\n"));
        files.push_back(writeFile("fan_g" + std::to_string(k) + ".scad", "use <" + next + ">\nfunction g" + std::to_string(k) + "() = f" + std::to_string(k + 1) + "();\n"));
        files.push_back(writeFile("fan_h" + std::to_string(k) + ".scad", "use <" + next + ">\n"));
    }
    files.push_back(writeFile("fan_f" + std::to_string(levels) + ".scad", "function f" + std::to_string(levels) + "() = 7;\n"));
    // The main file uses g0, which reaches f1, then g1/h1, f2, ... f40.
    const auto main = writeFile("fan_main.scad", "use <oscad_use_test_fan_g0.scad>\necho(g0());\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_EQ(echoed, std::vector<std::string>{"ECHO: 1"});  // g0() = f1()
    // g0, f1..f40, and g1..g39 and h1..h39: each loaded once.
    EXPECT_EQ(e.used.usedFileAsts.size(), size_t{1 + levels + 2 * (levels - 1)});
    std::filesystem::remove(main);
    for (const auto& f : files) std::filesystem::remove(f);
}

// --- more parity with OpenSCAD 2026.11-RC1 (each checked against it) --------

TEST(UseStatement, AFileUsedAgainTakesItsPlaceAtItsLastUse) {
    // x and y both define n(): `use x; use y; use x` gives x's, and without
    // the second use of x, y's. Each file is injected once, where it was
    // last used, so the last definition is the same file as before.
    auto x = writeFile("prec_x.scad", "function n() = \"x\";\n");
    auto y = writeFile("prec_y.scad", "function n() = \"y\";\n");
    auto xyx = writeFile("prec_xyx.scad",
                         "use <oscad_use_test_prec_x.scad>\nuse <oscad_use_test_prec_y.scad>\nuse <oscad_use_test_prec_x.scad>\necho(n());\n");
    auto xy = writeFile("prec_xy.scad", "use <oscad_use_test_prec_x.scad>\nuse <oscad_use_test_prec_y.scad>\necho(n());\n");
    std::vector<std::string> a, b;
    evalFile(xyx, [&](const std::string& m) { a.push_back(m); });
    evalFile(xy, [&](const std::string& m) { b.push_back(m); });
    EXPECT_EQ(a, std::vector<std::string>{"ECHO: \"x\""});
    EXPECT_EQ(b, std::vector<std::string>{"ECHO: \"y\""});
    for (const auto& f : {x, y, xyx, xy}) std::filesystem::remove(f);
}

TEST(UseStatement, AFileReachedTwoWaysIsLoadedOnceWithOneSetOfGlobals) {
    // main uses l and r, which both use base: one base, read by both.
    auto base = writeFile("dia_base.scad", "k = 5;\nfunction fbase() = k;\n");
    auto l = writeFile("dia_l.scad", "use <oscad_use_test_dia_base.scad>\nfunction fl() = fbase();\n");
    auto r = writeFile("dia_r.scad", "use <oscad_use_test_dia_base.scad>\nfunction fr() = fbase();\n");
    auto main = writeFile("dia_main.scad",
                          "use <oscad_use_test_dia_l.scad>\nuse <oscad_use_test_dia_r.scad>\necho([fl(), fr()]);\n");
    std::vector<std::string> echoed;
    UseEvaluated e = evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    EXPECT_EQ(echoed, std::vector<std::string>{"ECHO: [5, 5]"});
    EXPECT_EQ(e.used.usedFileAsts.size(), 3u);     // l, r and base, once each
    EXPECT_EQ(e.used.usedFileGlobals.size(), 3u);  // and one set of globals each
    for (const auto& f : {base, l, r, main}) std::filesystem::remove(f);
}

TEST(UseStatement, ACycleDoesNotPassNamesThrough) {
    // main uses p; p and q use each other. p sees q's fq(), main does not.
    auto p = writeFile("thru_p.scad", "use <oscad_use_test_thru_q.scad>\nfunction fp() = fq() * 2;\n");
    auto q = writeFile("thru_q.scad", "use <oscad_use_test_thru_p.scad>\nfunction fq() = 21;\n");
    auto main = writeFile("thru_main.scad", "use <oscad_use_test_thru_p.scad>\necho(fp());\necho(fq());\n");
    std::vector<std::string> echoed;
    evalFile(main, [&](const std::string& m) { echoed.push_back(m); });
    ASSERT_EQ(echoed.size(), 3u);
    EXPECT_EQ(echoed[0], "ECHO: 42");
    EXPECT_NE(echoed[1].find("WARNING: Ignoring unknown function 'fq'"), std::string::npos) << echoed[1];
    EXPECT_EQ(echoed[2], "ECHO: undef");
    for (const auto& f : {p, q, main}) std::filesystem::remove(f);
}
