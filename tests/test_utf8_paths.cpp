// BelfrySCAD #1185: a script in a folder with a non-ASCII name could not be
// read on Windows, nor could anything it used, imported or exported there.
// Paths arrive as UTF-8, and std::filesystem, fstream and fopen read a
// narrow string in the ANSI code page on Windows. Only the Windows runner
// can fail this; elsewhere narrow strings are UTF-8 already.
#include "test_helpers.hpp"

#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/eval_use.hpp"
#include "openscad_cpp_evaluator/utf8.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace oscadeval;
namespace fs = std::filesystem;

TEST(Utf8Paths, AScriptInANonAsciiFolderUsesImportsAndExports) {
    // UCNs, so the name is right whatever encoding the compiler reads this
    // file in: "тест ü".
    const fs::path dir = fs::temp_directory_path() / std::u8string(u8"тест ü");
    fs::create_directories(dir);
    std::ofstream(dir / "lib.scad") << "module m() cube(1);\n";
    std::ofstream(dir / "h.dat") << "0 1\n1 2\n";
    std::ofstream(dir / "tet.stl") << "solid t\n"
        "facet normal 0 0 -1\nouter loop\nvertex 0 0 0\nvertex 0 1 0\nvertex 1 0 0\nendloop\nendfacet\n"
        "facet normal 0 -1 0\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 0 1\nendloop\nendfacet\n"
        "facet normal -1 0 0\nouter loop\nvertex 0 0 0\nvertex 0 0 1\nvertex 0 1 0\nendloop\nendfacet\n"
        "facet normal 1 1 1\nouter loop\nvertex 1 0 0\nvertex 0 1 0\nvertex 0 0 1\nendloop\nendfacet\n"
        "endsolid t\n";
    std::ofstream(dir / "main.scad") << "use <lib.scad>\n"
                                        "m();\n"
                                        "translate([5, 0, 0]) import(\"tet.stl\");\n"
                                        "translate([10, 0, 0]) surface(\"h.dat\");\n";
    const std::string main = oscad::utf8FromPath(dir / "main.scad");

    std::vector<std::string> messages;
    auto ast = oscad::getASTFromFile(main);
    ResolvedUseScopes uses = resolveUseScopes(ast, main, {});
    Evaluator ev([&](const std::string& m) { messages.push_back(m); });
    ev.setUsedFileGlobals(uses.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(uses.rootScope.get());
    std::vector<ColoredBody> bodies = ev.evaluate(uses.processedNodes, ctx);

    for (const std::string& m : messages) ADD_FAILURE() << m;
    size_t solids = 0;
    for (const ColoredBody& b : bodies) solids += b.body && !b.body->IsEmpty();
    EXPECT_EQ(solids, 3u);   // the used module's cube, the STL and the surface

    const fs::path out = dir / std::u8string(u8"выход.stl");   // "выход"
    exportModel(oscad::utf8FromPath(out), bodies);
    std::error_code ec;
    EXPECT_GT(fs::file_size(out, ec), 0u) << ec.message();

    fs::remove_all(dir, ec);
}

// The string helpers count and index CHARACTERS, not bytes, for every
// encoded length, and step over a malformed sequence instead of stalling.
TEST(Utf8, EncodesEachLengthAndIndexesByCharacter) {
    EXPECT_EQ(utf8Encode(0x41), "A");
    EXPECT_EQ(utf8Encode(0xE9), "\xC3\xA9");             // é
    EXPECT_EQ(utf8Encode(0x20AC), "\xE2\x82\xAC");       // €
    EXPECT_EQ(utf8Encode(0x1F600), "\xF0\x9F\x98\x80");  // 😀
    const std::string s = "A" + utf8Encode(0xE9) + utf8Encode(0x20AC) + utf8Encode(0x1F600);
    EXPECT_FALSE(utf8IsAscii(s));
    EXPECT_EQ(utf8Length(s), 4u);
    EXPECT_EQ(utf8CharAt(s, 2), "\xE2\x82\xAC");
    EXPECT_EQ(utf8CharAt(s, 4), "") << "past the end";
    EXPECT_EQ(utf8Chars(s), (std::vector<std::string>{"A", "\xC3\xA9", "\xE2\x82\xAC", "\xF0\x9F\x98\x80"}));
    EXPECT_EQ(utf8CharAt("abc", 1), "b");
    EXPECT_EQ(utf8CharAt("abc", 3), "");
    EXPECT_EQ(utf8Chars("ab"), (std::vector<std::string>{"a", "b"}));
    const std::string stray = "\x80\x80" "a"; // continuation bytes with no lead
    EXPECT_EQ(utf8Length(stray), 2u) << "the first stray byte swallows the next, then 'a'";
}
