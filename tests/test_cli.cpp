// In-process tests for the CLI (tools/cli/cli_lib.hpp) and its --debug REPL
// (debug_repl.hpp) -- ported from the reference's own test_cli.py, using
// runCli() directly (no subprocess spawned) exactly the way that file uses
// cli.main() directly with monkeypatched input()/capsys.

#include "cli_lib.hpp"

#include "openscad_cpp_evaluator/debug_repl.hpp"
#include "openscad_cpp_evaluator/export.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif
#include <gtest/gtest.h>
#include <sstream>

using namespace oscadeval;

namespace {

const char* kCubeScript = "cube([10, 10, 10]);\n";
const char* kModuleScript = "width = 10;\n"
                            "cube([width, width, width]);\n"
                            "echo(\"hi\");\n";
// A function and a module deliberately sharing the name "fib" -- for
// "list fib" ambiguity tests.
const char* kAmbiguousNameScript = "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                    "module thing(x) {\n"
                                    "    cube(x);\n"
                                    "}\n"
                                    "module fib() {\n"
                                    "    sphere(1);\n"
                                    "}\n"
                                    "thing(1);\n";

// One directory per process, created once.
//
// These tests write a script, run the CLI on it, and delete both it and
// their output again -- and they collide heavily on names: three share
// "m.scad" as input and twenty-four write "m_out.stl". Sharing one temp
// directory meant that under `ctest -j` a test would delete the script
// another was still reading (runCli then returns 1) or remove an output
// another had just written (exists(out) then fails). It looked like shared
// state in the debug REPL; it was only the filenames.
//
// The process id is what makes this work. ctest runs each discovered test
// as its OWN process, so a static counter or a hash of the script name is
// identical in every one of them -- an earlier attempt keyed on exactly
// that and changed nothing, because every process produced the same
// directory name. Names stay as they were, which matters: some tests
// assert on the filename the debugger prints ("m.scad:1").
const std::filesystem::path& testScratchDir() {
    // Removed on the way out. The tests delete their own scripts and
    // outputs, but the directory itself would otherwise pile up -- one per
    // test process per run, which is 1,482 of them a suite.
    struct Scratch {
        std::filesystem::path path;
        Scratch() {
            path = std::filesystem::temp_directory_path() /
                   ("oscad_cli_test_" +
                    std::to_string(static_cast<unsigned long long>(::getpid())));
            std::filesystem::create_directories(path);
        }
        ~Scratch() {
            std::error_code ec;
            std::filesystem::remove_all(path, ec); // best effort
        }
    };
    static const Scratch scratch;
    return scratch.path;
}

std::filesystem::path writeScript(const std::string& name, const std::string& text) {
    const std::filesystem::path p = testScratchDir() / name;
    std::ofstream out(p);
    out << text;
    return p;
}

std::string readFile(const std::filesystem::path& p) {
    std::ifstream in(p);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// Feeds `responses` into runCli() as canned REPL input lines, mirroring
// the reference's own _feed_input helper.
std::istringstream feedInput(const std::vector<std::string>& responses) {
    std::string joined;
    for (const auto& r : responses) joined += r + "\n";
    return std::istringstream(joined);
}

} // namespace

// -- export formats -------------------------------------------------------

TEST(CliExportFormats, StlExport) {
    auto src = writeScript("cube.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, ObjExport) {
    // Distinct script name: these tests delete their own input, and
    // ctest -j runs them concurrently in one directory.
    auto src = writeScript("cube_obj.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.obj";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    // OBJ now carries the object split, so the file opens with its mtllib
    // and an `o` group rather than going straight to vertices, and a
    // companion .mtl is written alongside for the colours.
    const std::string obj = readFile(out);
    EXPECT_TRUE(obj.rfind("mtllib ", 0) == 0) << obj.substr(0, 40);
    EXPECT_NE(obj.find("\no object_1\n"), std::string::npos);
    EXPECT_NE(obj.find("\nv "), std::string::npos);
    EXPECT_NE(obj.find("\nf "), std::string::npos);
    auto mtl = src.parent_path() / "cube_out.mtl";
    EXPECT_TRUE(std::filesystem::exists(mtl));
    std::filesystem::remove(mtl);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, PlyExport) {
    // Distinct script name: these tests delete their own input, and
    // ctest -j runs them concurrently in one directory.
    auto src = writeScript("cube_ply.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.ply";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    EXPECT_TRUE(readFile(out).rfind("ply\nformat binary_little_endian 1.0\n", 0) == 0);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, VrmlExport) {
    // Distinct script name: these tests delete their own input, and
    // ctest -j runs them concurrently in one directory.
    auto src = writeScript("cube_wrl.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.wrl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    const std::string wrl = readFile(out);
    // The version the full-colour front ends name.
    EXPECT_TRUE(wrl.rfind("#VRML V2.0 utf8\n", 0) == 0);
    EXPECT_NE(wrl.find("IndexedFaceSet"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, X3dExport) {
    // Distinct script name: these tests delete their own input, and
    // ctest -j runs them concurrently in one directory.
    auto src = writeScript("cube_x3d.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.x3d";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    const std::string x3d = readFile(out);
    EXPECT_NE(x3d.find("<X3D profile=\"Interchange\" version=\"3.3\">"), std::string::npos);
    EXPECT_NE(x3d.find("<IndexedFaceSet"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, AsciiStlExport) {
    // Distinct script name: these tests delete their own input, and
    // ctest -j runs them concurrently in one directory.
    auto src = writeScript("cube_astl.scad", kCubeScript);
    auto out = src.parent_path() / "cube_ascii.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--ascii-stl"}, std::cin, stdout_, stderr_), 0);
    EXPECT_TRUE(readFile(out).rfind("solid OpenSCAD_Model\n", 0) == 0);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, OffExport) {
    auto src = writeScript("cube.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.off";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    EXPECT_TRUE(readFile(out).rfind("OFF\n", 0) == 0);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, ThreeMfExport) {
    auto src = writeScript("cube.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.3mf";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliExportFormats, EveryLibraryFormatIsInferredFromItsExtension) {
    // The extension list is the library's (exportExtensions()); 2D formats
    // get a 2D model and 3D formats a 3D one, so each export succeeds.
    auto cube = writeScript("cube.scad", kCubeScript);
    auto square = writeScript("square.scad", "square(5);");
    for (const std::string& ext : exportExtensions()) {
        const bool is2d = ext == ".svg" || ext == ".pdf" || ext == ".dxf";
        auto src = is2d ? square : cube;
        auto out = src.parent_path() / ("infer_out" + ext);
        std::filesystem::remove(out);
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0) << ext << ": " << stderr_.str();
        EXPECT_TRUE(std::filesystem::exists(out)) << ext;
        std::filesystem::remove(out);
        std::filesystem::remove(std::filesystem::path(out).replace_extension(".mtl"));
    }
    std::filesystem::remove(cube);
    std::filesystem::remove(square);
}

TEST(CliExportFormats, UnrecognizedExtensionErrors) {
    auto src = writeScript("cube.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.xyz";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 1);
    EXPECT_FALSE(std::filesystem::exists(out));
    EXPECT_NE(stderr_.str().find("cannot infer output format"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliExportFormats, ExplicitFormatOverridesExtension) {
    auto src = writeScript("cube.scad", kCubeScript);
    auto out = src.parent_path() / "cube_out.mesh";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--format", "stl"}, std::cin, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

// -- --profile ------------------------------------------------------------

TEST(CliProfile, WritesReportWithCallSiteAndSummary) {
    // A recursive user function gives real call sites to report on --
    // fib(0)/fib(1) never recurse further, so the tree stays small.
    auto src = writeScript("profile.scad", "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                            "cube([fib(4)+1, 1, 1]);\n");
    auto out = src.parent_path() / "profile_out.stl";
    auto report = src.parent_path() / "profile_out.txt";
    std::filesystem::remove(out);
    std::filesystem::remove(report);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string()}, std::cin, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    ASSERT_TRUE(std::filesystem::exists(report));
    const std::string text = readFile(report);
    EXPECT_NE(text.find("Profile report for"), std::string::npos);
    EXPECT_NE(text.find("Total time:"), std::string::npos);
    EXPECT_NE(text.find("fib"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
}

TEST(CliProfile, UnwritableProfilePathReturns1) {
    auto src = writeScript("profile2.scad", kCubeScript);
    auto out = src.parent_path() / "profile2_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    // A path inside a nonexistent directory can never be opened for writing.
    const std::string badPath = (src.parent_path() / "no_such_dir_xyz" / "p.txt").string();
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", badPath}, std::cin, stdout_, stderr_), 1);
    EXPECT_NE(stderr_.str().find("error:"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliProfile, SortCallsOrdersHigherCallCountFirst) {
    // fib(6): the recursive call site is "fib(n-1)"/"fib(n-2)" on line 1
    // (many calls); the toplevel call site is "fib(6)" on line 2 (one
    // call). --profile-sort calls must put the former's row first
    // regardless of self time. Keyed on the unique "file:line" location
    // column rather than exact column spacing, which is an implementation
    // detail this test shouldn't depend on.
    auto src = writeScript("profile3.scad", "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                             "cube([fib(6)+1, 1, 1]);\n");
    auto out = src.parent_path() / "profile3_out.stl";
    auto report = src.parent_path() / "profile3_out.txt";
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-sort", "calls"},
                      std::cin, stdout_, stderr_),
              0);
    const std::string text = readFile(report);
    const size_t recursiveRow = text.find("profile3.scad:1");
    const size_t toplevelRow = text.find("profile3.scad:2");
    ASSERT_NE(recursiveRow, std::string::npos);
    ASSERT_NE(toplevelRow, std::string::npos);
    EXPECT_LT(recursiveRow, toplevelRow);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
}

TEST(CliProfile, MinCallsFiltersOutLowVolumeCallSites) {
    // Same script/call sites as above -- the line-2 (toplevel, 1 call)
    // site is filtered out by a threshold the line-1 (recursive, dozens
    // of calls) site clears.
    auto src = writeScript("profile4.scad", "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                             "cube([fib(6)+1, 1, 1]);\n");
    auto out = src.parent_path() / "profile4_out.stl";
    auto report = src.parent_path() / "profile4_out.txt";
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(
        runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-min-calls", "10"},
               std::cin, stdout_, stderr_),
        0);
    const std::string text = readFile(report);
    EXPECT_NE(text.find("profile4.scad:1"), std::string::npos);
    EXPECT_EQ(text.find("profile4.scad:2"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
}

TEST(CliProfile, CsvFormatWritesHeaderAndCommaSeparatedRows) {
    auto src = writeScript("profile5.scad", "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                             "cube([fib(4)+1, 1, 1]);\n");
    auto out = src.parent_path() / "profile5_out.stl";
    auto report = src.parent_path() / "profile5_out.csv";
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-format", "csv"},
                      std::cin, stdout_, stderr_),
              0);
    const std::string text = readFile(report);
    EXPECT_NE(text.find("# total_time,"), std::string::npos);
    EXPECT_NE(text.find("kind,name,caller,call_origin,call_line,call_column,call_count,self_time,cumulative_time\n"), std::string::npos);
    EXPECT_NE(text.find("function,fib,"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
}

TEST(CliProfile, InvalidProfileSortReturns1) {
    auto src = writeScript("profile6.scad", kCubeScript);
    auto out = src.parent_path() / "profile6_out.stl";
    auto report = src.parent_path() / "profile6_out.txt";
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-sort", "bogus"},
                      std::cin, stdout_, stderr_),
              1);
    EXPECT_NE(stderr_.str().find("--profile-sort"), std::string::npos);
    EXPECT_FALSE(std::filesystem::exists(report));
    std::filesystem::remove(src);
}

TEST(CliProfile, InvalidProfileFormatReturns1) {
    auto src = writeScript("profile7.scad", kCubeScript);
    auto out = src.parent_path() / "profile7_out.stl";
    auto report = src.parent_path() / "profile7_out.txt";
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-format", "bogus"},
                      std::cin, stdout_, stderr_),
              1);
    EXPECT_NE(stderr_.str().find("--profile-format"), std::string::npos);
    EXPECT_FALSE(std::filesystem::exists(report));
    std::filesystem::remove(src);
}

namespace {

// The data rows of a --profile-format csv report, each split on commas
// (the "#" summary lines and the header dropped). Only for reports whose
// fields need no quoting.
std::vector<std::vector<std::string>> csvRows(const std::string& text) {
    std::vector<std::vector<std::string>> rows;
    std::istringstream in(text);
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        if (header) {
            header = false;
            continue;
        }
        std::vector<std::string> fields;
        std::istringstream ls(line);
        std::string f;
        while (std::getline(ls, f, ',')) fields.push_back(f);
        rows.push_back(std::move(fields));
    }
    return rows;
}

// Runs `script` under --profile as csv with `extra` options; returns the
// report, or "" when the run failed.
std::string profileCsv(const std::string& name, const std::string& script, const std::vector<std::string>& extra) {
    auto src = writeScript(name + ".scad", script);
    auto out = src.parent_path() / (name + "_out.stl");
    auto report = src.parent_path() / (name + "_out.csv");
    std::vector<std::string> args = {src.string(), "-o", out.string(), "--profile", report.string(), "--profile-format", "csv"};
    args.insert(args.end(), extra.begin(), extra.end());
    std::ostringstream stdout_, stderr_;
    const int rc = runCli(args, std::cin, stdout_, stderr_);
    const std::string text = rc == 0 ? readFile(report) : "";
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
    return text;
}

const char* kTwoFunctionScript = "function zeta(x) = x + 1;\n"
                                 "function alpha(x) = zeta(x) * 2;\n"
                                 "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
                                 "cube([alpha(1) + fib(5), 1, 1]);\n";

} // namespace

TEST(CliProfile, SortCumulativeOrdersRowsByCumulativeTimeDescending) {
    const auto rows = csvRows(profileCsv("profile8", kTwoFunctionScript, {"--profile-sort", "cumulative"}));
    ASSERT_GE(rows.size(), 3u);
    for (size_t i = 1; i < rows.size(); ++i) {
        ASSERT_EQ(rows[i].size(), 9u);
        EXPECT_GE(std::stod(rows[i - 1][8]), std::stod(rows[i][8])) << "row " << i;
    }
}

TEST(CliProfile, SortNameOrdersRowsAlphabetically) {
    const auto rows = csvRows(profileCsv("profile9", kTwoFunctionScript, {"--profile-sort", "name"}));
    ASSERT_GE(rows.size(), 3u);
    std::vector<std::string> names;
    for (const auto& r : rows) names.push_back(r[1]);
    EXPECT_TRUE(std::is_sorted(names.begin(), names.end()));
    EXPECT_NE(std::find(names.begin(), names.end(), "alpha"), names.end());
    EXPECT_NE(std::find(names.begin(), names.end(), "zeta"), names.end());
    // fib's two recursive call sites share a name and a line, so the
    // column breaks the tie: fib(n-1) before fib(n-2).
    std::vector<int> fibLine3Columns;
    for (const auto& r : rows)
        if (r[1] == "fib" && r[4] == "3") fibLine3Columns.push_back(std::stoi(r[5]));
    ASSERT_EQ(fibLine3Columns.size(), 2u);
    EXPECT_LT(fibLine3Columns[0], fibLine3Columns[1]);
}

TEST(CliProfile, MinSelfFiltersByThreshold) {
    // Zero keeps everything; a threshold no call reaches keeps nothing but
    // the summary and the header.
    EXPECT_GE(csvRows(profileCsv("profile10", kTwoFunctionScript, {"--profile-min-self", "0"})).size(), 3u);
    const std::string none = profileCsv("profile11", kTwoFunctionScript, {"--profile-min-self", "1e9"});
    EXPECT_NE(none.find("kind,name,caller"), std::string::npos);
    EXPECT_TRUE(csvRows(none).empty()) << none;
}

TEST(CliProfile, NonNumericThresholdsReturn1) {
    auto src = writeScript("profile12.scad", kCubeScript);
    auto out = src.parent_path() / "profile12_out.stl";
    auto report = src.parent_path() / "profile12_out.txt";
    const std::vector<std::pair<std::string, std::string>> bad = {
        {"--profile-min-self", "abc"}, {"--profile-min-self", "1.5x"}, {"--profile-min-calls", "ten"},
        {"--profile-min-calls", "3.5"}};
    for (const auto& [opt, value] : bad) {
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), opt, value}, std::cin, stdout_,
                         stderr_),
                  1)
            << opt << " " << value;
        const std::string kind = opt == "--profile-min-self" ? "a number" : "an integer";
        EXPECT_EQ(stderr_.str(), "error: " + opt + " must be " + kind + " (got '" + value + "')\n");
        EXPECT_FALSE(std::filesystem::exists(report));
        EXPECT_FALSE(std::filesystem::exists(out));
    }
    std::filesystem::remove(src);
}

TEST(CliProfile, CsvQuotesAFieldHoldingACommaOrQuote) {
    // The source path is the call_origin column; a comma (and, where the
    // file system allows one, a double quote) in it must be RFC 4180 quoted.
#ifdef _WIN32
    const std::string name = "prof,ile";
#else
    const std::string name = "prof,i\"le";
#endif
    auto src = writeScript(name + ".scad", "function f(x) = x;\ncube([f(1), 1, 1]);\n");
    auto out = src.parent_path() / "profile13_out.stl";
    auto report = src.parent_path() / "profile13_out.csv";
    std::ostringstream stdout_, stderr_;
    ASSERT_EQ(runCli({src.string(), "-o", out.string(), "--profile", report.string(), "--profile-format", "csv"},
                     std::cin, stdout_, stderr_),
              0)
        << stderr_.str();
    const std::string text = readFile(report);
    std::string quoted = "\"";
    for (char c : src.string()) quoted += c == '"' ? std::string("\"\"") : std::string(1, c);
    quoted += "\"";
    EXPECT_NE(text.find("function,f,<toplevel>," + quoted + ",2,"), std::string::npos) << text;
    std::filesystem::remove(src);
    std::filesystem::remove(out);
    std::filesystem::remove(report);
}

// -- arguments ----------------------------------------------------------

TEST(CliArguments, MissingInputOrOutputPrintsUsage) {
    for (const std::vector<std::string>& args : {std::vector<std::string>{}, std::vector<std::string>{"in.scad"},
                                                 std::vector<std::string>{"-o", "out.stl"}}) {
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli(args, std::cin, stdout_, stderr_), 1);
        const std::string err = stderr_.str();
        EXPECT_EQ(err.rfind("usage: openscad-cpp-evaluator <input.scad> -o <output> [--format ", 0), 0u) << err;
        // Every library format, '|'-separated, in the library's own order.
        std::string formats;
        for (const std::string& ext : exportExtensions()) formats += (formats.empty() ? "" : "|") + ext.substr(1);
        EXPECT_NE(err.find("[--format " + formats + "]"), std::string::npos) << err;
        EXPECT_NE(err.find("[--strict-commas]"), std::string::npos);
        EXPECT_TRUE(stdout_.str().empty());
    }
}

TEST(CliArguments, StrictCommasRejectsATrailingComma) {
    auto src = writeScript("trailing_comma.scad", "cube([1, 1, 1],);\n");
    auto out = src.parent_path() / "trailing_comma_out.stl";
    std::filesystem::remove(out);
    {
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--strict-commas"}, std::cin, stdout_, stderr_), 1);
        EXPECT_FALSE(std::filesystem::exists(out));
        EXPECT_FALSE(stderr_.str().empty());
    }
    {
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0) << stderr_.str();
        EXPECT_TRUE(std::filesystem::exists(out));
    }
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

// -- use <file> ---------------------------------------------------------

TEST(CliUseStatement, InjectsModuleAndExports) {
    auto lib = writeScript("use_lib.scad", "module lib_cube(s) { cube(s); }\n");
    auto main = writeScript("use_main.scad", "use <" + lib.string() + ">\nlib_cube(5);\n");
    auto out = main.parent_path() / "use_main_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({main.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(lib);
    std::filesystem::remove(main);
    std::filesystem::remove(out);
}

// -- error handling ---------------------------------------------------

TEST(CliErrorHandling, SyntaxErrorReturns1) {
    auto src = writeScript("bad.scad", "cube([10,10,10]\n");
    auto out = src.parent_path() / "bad_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 1);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliErrorHandling, EvalErrorReturns1AndPrintsToStderr) {
    auto src = writeScript("err.scad", "assert(false, \"boom\");\n");
    auto out = src.parent_path() / "err_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 1);
    EXPECT_NE(stderr_.str().find("boom"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliErrorHandling, TwoDimensionalModelToStlReturns1) {
    // exportModel refuses a 2D model for a mesh format by throwing a plain
    // std::exception, which the CLI prints with an "ERROR: " prefix.
    auto src = writeScript("flat.scad", "square(5);\n");
    auto out = src.parent_path() / "flat_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 1);
    EXPECT_EQ(stderr_.str(), "ERROR: Current top level object is not a 3D object.\n");
    EXPECT_EQ(stdout_.str().find("Exported to"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliErrorHandling, ExportWarningsGoToStderrAndStillExport) {
    // An open surface is written as-is, with a warning, not refused.
    auto src = writeScript("open_surface.scad", "polyhedron([[0,0,0],[1,0,0],[0,1,0]], [[0,1,2]]);\n");
    auto out = src.parent_path() / "open_surface_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    EXPECT_NE(stderr_.str().find("WARNING: export: part 1 is not a closed solid"), std::string::npos) << stderr_.str();
    EXPECT_NE(stdout_.str().find("Exported to " + out.string()), std::string::npos);
    EXPECT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliErrorHandling, EchoGoesToStdout) {
    auto src = writeScript("echo.scad", kModuleScript);
    auto out = src.parent_path() / "echo_out.stl";
    std::filesystem::remove(out);
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string()}, std::cin, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("ECHO: \"hi\""), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

// -- --debug REPL -----------------------------------------------------

TEST(CliDebugRepl, BreakpointThenContinueExports) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    // "run" itself pauses at line 1 first (break-on-first, gdb "start"
    // style); the first "continue" resumes to the line-2 breakpoint, the
    // second runs it to completion.
    std::istringstream stdin_ = feedInput({"break 2", "run", "continue", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, PrintShowsVariableAfterAssignment) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    // break_on_first pauses at line 1 (before `width` is assigned), "next"
    // steps to line 2, where `width` is now visible.
    std::istringstream stdin_ = feedInput({"run", "next", "print width", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("$1 = 10"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, QuitMidDebugAbortsWithoutExporting) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 1);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, QuitBeforeRunExitsCleanlyWithoutExporting) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, SetOverridesVariableOnResume) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.off";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 2", "run", "continue", "set width=2", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);

    std::ifstream in(out);
    std::string line;
    std::getline(in, line); // "OFF"
    std::getline(in, line); // "$verts $tris 0"
    double maxCoord = 0.0;
    while (std::getline(in, line)) {
        if (line.rfind("3 ", 0) == 0) continue; // a face line, not a vertex
        std::istringstream ls(line);
        double v;
        while (ls >> v) maxCoord = std::max(maxCoord, std::fabs(v));
    }
    in.close(); // Windows can't remove() a file while it's still open.
    EXPECT_DOUBLE_EQ(maxCoord, 2.0); // would be 10.0 without the override
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, ErrorBreakLetsUserInspectThenAborts) {
    auto src = writeScript("err.scad", "assert(false, \"boom\");\n");
    auto out = src.parent_path() / "err_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 1);
    EXPECT_NE(stderr_.str().find("boom"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListShowsSourceFromUseInjectedFileWhenPausedThere) {
    // A breakpoint hit inside a `use <file>`-injected module's own body
    // lives in a *different* file than the main script -- `list` (both the
    // automatic display on the breakpoint hit and an explicit `list`
    // command) must show that file's lines, not the main script's.
    auto lib = writeScript("dbg_lib.scad", "module lib_cube(s) {\n    cube(s);\n}\n");
    auto src = writeScript("dbg_main.scad", "use <" + lib.string() + ">\nlib_cube(5);\n");
    auto out = src.parent_path() / "dbg_main_out.stl";
    std::filesystem::remove(out);
    // "run" pauses at main:1 first (break-on-first); "continue" resumes to
    // the lib.scad:2 breakpoint (whose hit auto-lists); "list" re-lists
    // explicitly from the same paused location.
    std::istringstream stdin_ = feedInput({"break " + lib.string() + ":2", "run", "continue", "list", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    // "cube(s);" only exists in lib.scad -- before the fix, listSource()
    // always read sourcePath_'s own lines regardless of which file the
    // debugger was actually paused in, so this string could never appear
    // (main's own line 2 is "lib_cube(5);", not "cube(s);").
    EXPECT_NE(stdout_.str().find("cube(s);"), std::string::npos);
    std::filesystem::remove(lib);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, PreRunEofExitsCleanlyWithoutExporting) {
    // Closing stdin (no "quit" command at all) before "run" must be
    // handled the same as an explicit quit -- runPrompt()'s own
    // std::getline-fails branch, distinct from QuitBeforeRunExitsCleanly's
    // explicit "quit" command.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_(""); // immediate EOF
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, PreRunCommandDispatchCoversAllBranches) {
    // Every pre-run command runPrompt() dispatches, beyond the plain
    // "break"/"run"/"quit" already exercised by other tests: an
    // unparsable "break"/"delete" location (parseLocation's own failure
    // path), "delete" of one breakpoint vs. "delete" with no args
    // (clear-all), "info breakpoints" both with and without any set,
    // "list" with a numeric arg and with an unparsable one, "help", and an
    // unrecognized command.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({
        "break bogus",
        "delete bogus",
        "break 2",
        "info breakpoints",
        "delete 2",
        "info breakpoints",
        "delete",
        "info bogus_sub_command",
        "list 2",
        "list abc",
        "help",
        "totally_unknown_command",
        "quit",
    });
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("Usage: break [file:]line"), std::string::npos);
    EXPECT_NE(log.find("Usage: delete [file:]line"), std::string::npos);
    EXPECT_NE(log.find("Breakpoint set at"), std::string::npos);
    EXPECT_NE(log.find("breakpoint at"), std::string::npos);
    EXPECT_NE(log.find("No breakpoints set."), std::string::npos);
    EXPECT_NE(log.find("All breakpoints deleted"), std::string::npos);
    EXPECT_NE(log.find("Undefined info command: \"bogus_sub_command\""), std::string::npos);
    EXPECT_NE(log.find("Commands (before"), std::string::npos);
    EXPECT_NE(log.find("Undefined command: \"totally_unknown_command\""), std::string::npos);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, PausedEofAbortsWithoutExporting) {
    // interact()'s own std::getline-fails branch (distinct from
    // QuitMidDebugAbortsWithoutExporting's explicit "quit"): closing
    // stdin while paused must abort exactly like "quit" would.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run"}); // pauses (break-on-first), then EOF
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 1);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, PausedCommandDispatchCoversAllBranches) {
    // Every paused-REPL command interact() dispatches, beyond the
    // print/set/continue already exercised elsewhere: "print" with no
    // argument and with an unknown symbol (both usage-error branches),
    // "set" with no "=" at all (usage error), a quoted-string "set" value
    // and a bare-token "set" value that parses as neither number nor
    // quoted string (parseValueForRepl's undef fallback), "delete" while
    // paused, "help", and an unrecognized command.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({
        "run",
        "print",
        "print does_not_exist",
        "set",
        "set width=\"hi\"",
        "set width=not_a_number",
        "delete",
        "info bogus_sub_command",
        "help",
        "totally_unknown_command",
        "continue",
    });
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("Usage: print <name>"), std::string::npos);
    EXPECT_NE(log.find("No symbol \"does_not_exist\" in current context."), std::string::npos);
    EXPECT_NE(log.find("Usage: set <name>=<value>"), std::string::npos);
    EXPECT_NE(log.find("width will be set to"), std::string::npos);
    EXPECT_NE(log.find("All breakpoints deleted"), std::string::npos);
    EXPECT_NE(log.find("Undefined info command: \"bogus_sub_command\""), std::string::npos);
    EXPECT_NE(log.find("Commands (while paused)"), std::string::npos);
    EXPECT_NE(log.find("Undefined command: \"totally_unknown_command\""), std::string::npos);
    ASSERT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, StepEntersNextStatement) {
    // "step"'s own stepCmd_="into" branch in debugHook -- distinct from
    // PrintShowsVariableAfterAssignment's "next" ("over"), which is the
    // only step-family command any other existing test exercises.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "step", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    // Two separate pauses expected: break-on-first at line 1, then "step"
    // landing on line 2.
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("Breakpoint hit at " + src.filename().string() + ":1"), std::string::npos);
    EXPECT_NE(log.find("Breakpoint hit at " + src.filename().string() + ":2"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, NextLeavesAModuleOfAnotherFile) {
    auto lib = writeScript("dbg_next_lib.scad", "module inner(n) {\n    cube(n);\n    cube(n+1);\n}\n");
    auto src = writeScript("dbg_next_main.scad", "use <" + lib.string() + ">\ninner(3);\nsphere(4);\n");
    auto out = src.parent_path() / "dbg_next_out.stl";
    std::istringstream stdin_ = feedInput({"break " + lib.string() + ":3", "run", "continue", "next", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("Breakpoint hit at dbg_next_main.scad:3"), std::string::npos) << stdout_.str();
    // The same from an included file to the one that includes it, where the
    // depth stays.
    src = writeScript("dbg_next_main.scad", "include <" + lib.string() + ">\nsphere(4);\n");
    writeScript("dbg_next_lib.scad", "cube(1);\ncube(2);\n");
    std::istringstream stdin2 = feedInput({"break " + lib.string() + ":2", "run", "next", "continue"});
    std::ostringstream stdout2;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin2, stdout2, stderr_), 0);
    EXPECT_NE(stdout2.str().find("Breakpoint hit at dbg_next_main.scad:2"), std::string::npos) << stdout2.str();
    std::filesystem::remove(lib);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, NextPassesOverAFileThatIsNotReturnedTo) {
    const auto lib = writeScript("dbg_pass_lib.scad", "module inner() {\n    union() children();\n}\n"
                                                      "module outer() {\n    inner() children();\n    cube(1);\n}\n");
    const auto out = lib.parent_path() / "dbg_pass_out.stl";
    // Where `next` stops after line `from` of the main script.
    auto next = [&](const std::string& script, int from) {
        const auto src = writeScript("dbg_pass_main.scad", script);
        std::istringstream in = feedInput({"break " + std::to_string(from), "run", "continue", "next", "quit"});
        std::ostringstream said, err;
        runCli({src.string(), "-o", out.string(), "--debug"}, in, said, err);
        const std::string text = said.str(), hit = "Breakpoint hit at ";
        const size_t at = text.rfind(hit);
        return at == std::string::npos ? text : text.substr(at + hit.size(), text.find('\n', at) - at - hit.size());
    };
    // The library that ran the child just left.
    EXPECT_EQ(next("use <" + lib.string() + ">\nouter()\n    cube(7);\nsphere(4);\n", 3), "dbg_pass_main.scad:4");
    // An include ahead.
    writeScript("dbg_pass_lib.scad", "cube(1);\n");
    EXPECT_EQ(next("cube(1);\ncube(2);\ninclude <" + lib.string() + ">\nsphere(4);\n", 2), "dbg_pass_main.scad:4");
    // But a library that called another's module is returned to.
    const auto lib2 = writeScript("dbg_pass_lib2.scad", "module b() {\n    cube(1);\n}\n");
    writeScript("dbg_pass_lib.scad", "use <" + lib2.string() + ">\nmodule a() {\n    b();\n    cube(2);\n}\n");
    const auto src = writeScript("dbg_pass_main.scad", "use <" + lib.string() + ">\na();\n");
    std::istringstream in = feedInput({"break " + lib2.string() + ":2", "run", "continue", "next", "quit"});
    std::ostringstream said, err;
    runCli({src.string(), "-o", out.string(), "--debug"}, in, said, err);
    EXPECT_NE(said.str().find("Breakpoint hit at dbg_pass_lib.scad:4"), std::string::npos) << said.str();
    for (const auto& f : {lib, lib2, src, out}) std::filesystem::remove(f);
}

TEST(CliDebugRepl, FinishInsideFunctionPrintsReturnedValueAndBacktraceShowsCallFrame) {
    // "finish" (returnHook's own print, only reachable from inside a user
    // *function* call -- modules never invoke returnHook) and backtrace's
    // "haveFrame" branch (a non-empty call stack), neither reachable from
    // any existing test (which only ever pause at toplevel or inside a
    // module).
    auto src = writeScript("fn.scad", "function f(x) = x + 1;\ny = f(2);\necho(y);\ncube(1);\n");
    auto out = src.parent_path() / "fn_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 1", "run", "continue", "backtrace", "finish", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("#0  f() at " + src.filename().string() + ":1"), std::string::npos);
    EXPECT_NE(log.find("#1  <toplevel> at " + src.filename().string() + ":2"), std::string::npos);
    EXPECT_NE(log.find("Value returned is $1 = 3"), std::string::npos);
    ASSERT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, ChildStepsToChildrenCallForwardedStatement) {
    // Paused at the `wrapper() { cube(1); sphere(1); }` call itself
    // (line 4), "child" should run until wrapper's own `children();`
    // (line 2) forwards control to one of that call's own children --
    // here, cube(1) at line 5, its first child statement -- not stop at
    // line 2 itself (children() is not one of the snapshotted targets,
    // only the block's own top-level statements are). "run" itself
    // already pauses directly at line 4 (break-on-first and the explicit
    // breakpoint coincide there, since line 1 is a declaration and is
    // never checked) -- no preceding "continue" needed.
    auto src = writeScript("children.scad", "module wrapper() {\n"
                                             "    children();\n"
                                             "}\n"
                                             "wrapper() {\n"
                                             "    cube(1);\n"
                                             "    sphere(1);\n"
                                             "}\n");
    auto out = src.parent_path() / "children_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 4", "run", "child", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("Breakpoint hit at " + src.filename().string() + ":5"), std::string::npos);
    EXPECT_NE(log.find("cube(1);"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, ChildFallsBackToCallReturnWhenChildrenNeverInvoked) {
    // A module that never calls children() at all -- the target position
    // is never reached, so "child" relies purely on the depth-drop
    // fallback (or, issued at top level with nothing shallower to drop
    // to, simply lets the rest of the script run normally) -- either way
    // evaluation must still complete, not hang.
    auto src = writeScript("noop.scad", "module noop() {\n"
                                         "}\n"
                                         "noop() {\n"
                                         "    cube(1);\n"
                                         "}\n"
                                         "sphere(1);\n");
    auto out = src.parent_path() / "noop_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 3", "run", "child", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    ASSERT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, RequestPauseCausesNextDebugHookCallToPauseLikeABreakpoint) {
    // requestPause() sets the exact same flag a real SIGINT handler would
    // (see its own doc comment -- the in-process test harness here, an
    // injected istream/ostream with no subprocess, can't deliver a real
    // OS signal). Constructs a DebugRepl directly (not through runCli())
    // and drives debugHook() by hand so this is isolated from
    // breakOnFirst_/breakpoints_/stepHit -- a different origin than the
    // constructed source path means break-on-first can't be what's
    // causing the pause, so this specifically proves requestPause()'s
    // own contribution to the shouldPause OR-chain.
    auto src = writeScript("m.scad", kModuleScript);
    std::ostringstream out;
    std::istringstream stdin_ = feedInput({"continue"});
    DebugRepl repl(src.string(), stdin_, out);
    repl.requestPause();
    std::vector<CallStackFrame> callStack;
    DebugAction action =
        repl.debugHook(5, 0, /*forced=*/false, /*exprLevel=*/false, "/some/other/file.scad", callStack,
                       [] { return std::vector<DebugFrame>{}; });
    EXPECT_FALSE(action.stop);
    EXPECT_NE(out.str().find("Interrupted at"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, StopReturnsToPreRunPromptThenRunExports) {
    // "stop" aborts the current evaluation but -- unlike "quit" -- returns
    // to the pre-run prompt instead of exiting the CLI; a plain "run" from
    // there starts a fresh evaluation that completes normally.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "stop", "run", "continue", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("Evaluation stopped."), std::string::npos);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, StopThenQuitAbortsWithoutExporting) {
    // If the user never restarts after "stop", quitting from the pre-run
    // prompt behaves exactly like never having run at all -- no export,
    // but a clean exit (0), matching QuitBeforeRunExitsCleanlyWithoutExporting.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "stop", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, RestartWhilePausedAbortsAndRunsAgainFromStart) {
    // "restart" while paused aborts the current run and immediately
    // re-runs (no intervening pre-run prompt) -- breakpoints carry over,
    // so the fresh run pauses at the same breakpoint again before
    // finally being allowed to complete.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 2", "run", "continue", "restart", "continue", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    // Each full run pauses twice (break-on-first at line 1, then the
    // explicit breakpoint at line 2); running twice (once before "restart",
    // once after) means "Breakpoint hit" must appear exactly 4 times --
    // proving the second run genuinely started over from the top rather
    // than "restart" being a no-op or immediately finishing.
    const std::string text = stdout_.str();
    int hitCount = 0;
    for (size_t pos = text.find("Breakpoint hit"); pos != std::string::npos; pos = text.find("Breakpoint hit", pos + 1)) {
        ++hitCount;
    }
    EXPECT_EQ(hitCount, 4);
    ASSERT_TRUE(std::filesystem::exists(out));
    EXPECT_GT(std::filesystem::file_size(out), 0u);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, RestartAcceptedAtPreRunPromptAfterStop) {
    // A user who just typed "stop" naturally reaches for "restart" again
    // out of habit -- with nothing currently running, it must behave
    // exactly like "run" at the pre-run prompt, not "Undefined command".
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "stop", "restart", "continue", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_EQ(stdout_.str().find("Undefined command"), std::string::npos);
    ASSERT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, ExitAliasWorksLikeQuitBeforeAndDuringRun) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out1 = src.parent_path() / "m_out1.stl";
    auto out2 = src.parent_path() / "m_out2.stl";
    std::filesystem::remove(out1);
    std::filesystem::remove(out2);
    {
        std::istringstream stdin_ = feedInput({"exit"});
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out1.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
        EXPECT_FALSE(std::filesystem::exists(out1));
    }
    {
        std::istringstream stdin_ = feedInput({"run", "exit"});
        std::ostringstream stdout_, stderr_;
        EXPECT_EQ(runCli({src.string(), "-o", out2.string(), "--debug"}, stdin_, stdout_, stderr_), 1);
        EXPECT_FALSE(std::filesystem::exists(out2));
    }
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, InfoFunctionsAndModulesListUserDeclarationsBeforeAndDuringRun) {
    auto src = writeScript(
        "m.scad",
        "function fib(n) = n < 2 ? n : fib(n-1) + fib(n-2);\n"
        "module wrapper(s) {\n"
        "    children();\n"
        "}\n"
        "wrapper(1) {\n"
        "    cube(1);\n"
        "}\n");
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"info functions", "info modules", "run", "info functions", "info modules", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    // writeScript()'s actual filename is "oscad_cli_test_m.scad", not
    // literally "m.scad" -- "fib(n) at " and "m.scad:1" are checked as
    // separate substrings rather than one combined string spanning across
    // that filename, which a literal "at m.scad:1" would require (and
    // never find, since "at " isn't immediately followed by "m.scad").
    const std::string text = stdout_.str();
    EXPECT_NE(text.find("User-defined functions:"), std::string::npos);
    EXPECT_NE(text.find("fib(n) at "), std::string::npos);
    EXPECT_NE(text.find("m.scad:1"), std::string::npos);
    EXPECT_NE(text.find("User-defined modules:"), std::string::npos);
    EXPECT_NE(text.find("wrapper(s) at "), std::string::npos);
    EXPECT_NE(text.find("m.scad:2"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, InfoFunctionsAndModulesReportNoneWhenScriptDeclaresNeither) {
    auto src = writeScript("m.scad", kCubeScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"info functions", "info modules", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string text = stdout_.str();
    EXPECT_NE(text.find("No user-defined functions."), std::string::npos);
    EXPECT_NE(text.find("No user-defined modules."), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, InfoVariablesShowsCurrentlyVisibleVariablesOnlyWhilePaused) {
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    // Pre-run: no variables to show yet (nothing has executed). Paused
    // after "next" (past the `width` assignment): `width` is visible.
    std::istringstream stdin_ = feedInput({"info variables", "run", "next", "info variables", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string text = stdout_.str();
    EXPECT_NE(text.find("No variables to show before \"run\"."), std::string::npos);
    EXPECT_NE(text.find("width = 10"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, BlankLineRepeatsLastStepCommand) {
    // "next" once, then two blank lines -- mirrors gdb's own repeat-last-
    // command convention. Four statement lines means four total pauses
    // (break-on-first at line 1, then one "next" advance per subsequent
    // command) if the repeat genuinely re-issued "next" each time.
    auto src = writeScript("m.scad", "a = 1;\nb = 2;\nc = 3;\ncube(1);\n");
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "next", "", "", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string text = stdout_.str();
    EXPECT_NE(text.find("m.scad:1"), std::string::npos);
    EXPECT_NE(text.find("m.scad:2"), std::string::npos);
    EXPECT_NE(text.find("m.scad:3"), std::string::npos);
    EXPECT_NE(text.find("m.scad:4"), std::string::npos);
    ASSERT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, BlankLineBeforeAnyRepeatableCommandIsANoOp) {
    // A blank line before any of step/next/child/restart/continue/finish/
    // list has ever been issued has nothing to repeat -- must fall back
    // to the pre-feature behavior (silently re-prompt), not crash or
    // treat it as some other command.
    auto src = writeScript("m.scad", kModuleScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "", "print width", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_EQ(stdout_.str().find("Undefined command"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

// -- list <name> ----------------------------------------------------------

TEST(CliDebugRepl, ListByNameJumpsToUnambiguousDeclaration) {
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list thing", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("module thing(x) {"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListByAmbiguousNameReportsBothNamespacesAndListsNothing) {
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list fib", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string text = stdout_.str();
    EXPECT_NE(text.find("Both a function and a module are named \"fib\""), std::string::npos);
    EXPECT_NE(text.find("list function:fib"), std::string::npos);
    EXPECT_NE(text.find("list module:fib"), std::string::npos);
    // Ambiguous means nothing gets listed -- neither declaration's own
    // source line should appear.
    EXPECT_EQ(text.find("function fib(n)"), std::string::npos);
    EXPECT_EQ(text.find("module fib() {"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListWithFunctionQualifierDisambiguatesFromModule) {
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list function:fib", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("function fib(n)"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListWithModuleQualifierDisambiguatesFromFunction) {
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list module:fib", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("module fib() {"), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListByUnknownNameReportsNoSymbol) {
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list bogus_name", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("No symbol \"bogus_name\" in current context."), std::string::npos);
    std::filesystem::remove(src);
}

TEST(CliDebugRepl, ListByNameWorksFromPausedPromptToo) {
    // Jumping to a named declaration's own source works while paused too,
    // and shows source from *that* declaration's location, not wherever
    // the debugger is currently paused.
    auto src = writeScript("m.scad", kAmbiguousNameScript);
    auto out = src.parent_path() / "m_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"run", "list thing", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    EXPECT_NE(stdout_.str().find("module thing(x) {"), std::string::npos);
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, UpDownAndFrameMoveTheInspectedFrame) {
    // Paused inside f(): frame #0 is f's (x visible), #1 the toplevel call
    // site (x not). up/down stop at either end; frame N selects, and says
    // why it will not.
    auto src = writeScript("frames.scad", "function f(x) = x + 1;\ny = f(2);\necho(y);\ncube(1);\n");
    auto out = src.parent_path() / "frames_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"break 1", "run", "continue", "up", "up", "print x", "down", "down", "print x",
                                           "frame", "frame 1", "frame 7", "frame x", "info breakpoints", "break 3",
                                           "continue", "continue"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string expected = "(scad-dbg) #1  <toplevel> at frames.scad:2\n"
                                 "(scad-dbg) Already at the outermost frame.\n"
                                 "(scad-dbg) No symbol \"x\" in current context.\n"
                                 "(scad-dbg) #0  f() at frames.scad:1\n"
                                 "(scad-dbg) Already at the innermost frame.\n"
                                 "(scad-dbg) $1 = 2\n"
                                 "(scad-dbg) #0  f() at frames.scad:1\n"
                                 "(scad-dbg) #1  <toplevel> at frames.scad:2\n"
                                 "(scad-dbg) No frame #7 (have 0..1).\n"
                                 "(scad-dbg) Usage: frame <n>\n"
                                 "(scad-dbg) breakpoint at frames.scad:1\n"
                                 "(scad-dbg) Breakpoint set at frames.scad:3\n"
                                 "(scad-dbg) \nBreakpoint hit at frames.scad:3\n";
    EXPECT_NE(stdout_.str().find(expected), std::string::npos) << stdout_.str();
    EXPECT_NE(stdout_.str().find("ECHO: 3"), std::string::npos);
    EXPECT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

TEST(CliDebugRepl, BlankLineAtThePreRunPromptRepeatsList) {
    auto src = writeScript("prerun_repeat.scad", "a = 1;\ncube(a);\n");
    auto out = src.parent_path() / "prerun_repeat_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"list", "", "quit"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string listing = "     1\ta = 1;\n     2\tcube(a);\n";
    EXPECT_NE(stdout_.str().find("(scad-dbg) " + listing + "(scad-dbg) " + listing + "(scad-dbg) "), std::string::npos)
        << stdout_.str();
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

// Every short alias, at both prompts, plus set's undef/true/false values,
// "delete" of a file with no breakpoints, and step/next/finish/child in one
// run through a function call, a module call with a child, and a list
// comprehension whose calls "next" must step over.
TEST(CliDebugRepl, AliasesAndStepsThroughCallsInOneSession) {
    auto src = writeScript("alias.scad", "function f(x) = x + 1;\n"
                                         "module m() { cube(1); children(); }\n"
                                         "a = f(1);\n"
                                         "m() sphere(1);\n"
                                         "b = [for (i=[0:1]) f(i)];\n"
                                         "echo(a, b);\n");
    auto out = src.parent_path() / "alias_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"b 6", "d 6", "d nowhere.scad:3", "l 1", "h", "r",
                                           "info variables", "s", "bt", "where", "f", "f 0", "fin",
                                           "n", "sc", "n", "p a", "set a=true", "set q=undef", "set z=false",
                                           "l", "b 6", "d 6", "h", "c"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 0);
    const std::string log = stdout_.str();
    // Pre-run: b/d/l/h, then r. "d" of the only breakpoint leaves none, and
    // deleting from a file that has none is silent.
    EXPECT_NE(log.find("(scad-dbg) Breakpoint set at alias.scad:6\n(scad-dbg) (scad-dbg) (scad-dbg)      1\tfunction"),
              std::string::npos) << log;
    EXPECT_NE(log.find("Commands (before \"run\")"), std::string::npos);
    // Paused on the first statement nothing is assigned yet: only the
    // special variables are visible.
    EXPECT_NE(log.find("->   3\ta = f(1);\n     4\tm() sphere(1);\n     5\tb = [for (i=[0:1]) f(i)];\n     6\t"
                       "echo(a, b);\n(scad-dbg) $_BELFRYSCAD = "),
              std::string::npos) << log;
    EXPECT_NE(log.find("(scad-dbg) #0  f() at alias.scad:1\n#1  <toplevel> at alias.scad:3\n"
                       "(scad-dbg) #0  f() at alias.scad:1\n#1  <toplevel> at alias.scad:3\n"
                       "(scad-dbg) #0  f() at alias.scad:1\n(scad-dbg) #0  f() at alias.scad:1\n"
                       "(scad-dbg) Value returned is $1 = 2\n\nBreakpoint hit at alias.scad:5\n"),
              std::string::npos) << log;
    // Top-level assignments run first, so "next" from line 5 lands on the
    // module call at 4, and "child" on its child, on the same line.
    const size_t at4 = log.find("Breakpoint hit at alias.scad:4");
    ASSERT_NE(at4, std::string::npos) << log;
    EXPECT_NE(log.find("Breakpoint hit at alias.scad:4", at4 + 1), std::string::npos) << log;
    EXPECT_NE(log.find("(scad-dbg) $2 = 2\n(scad-dbg) a will be set to true on resume\n"
                       "(scad-dbg) q will be set to undef on resume\n(scad-dbg) z will be set to false on resume\n"),
              std::string::npos) << log;
    EXPECT_NE(log.find("Commands (while paused)"), std::string::npos);
    EXPECT_NE(log.find("ECHO: true, [1, 2]"), std::string::npos) << log;
    EXPECT_TRUE(std::filesystem::exists(out));
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}

// "finish" out of f() past the return of the g() it calls (a deeper return,
// which must not be reported), the single-letter quit/restart aliases, a
// blank line before anything repeatable, and set values with a stray quote.
TEST(CliDebugRepl, FinishPastANestedReturnAndShortAliases) {
    auto src = writeScript("fin.scad", "function g(x) = x * 2;\n"
                                       "function f(x) = g(x) + 1;\n"
                                       "a = f(1);\n"
                                       "echo(a);\n");
    auto out = src.parent_path() / "fin_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"", "b 2", "r", "c", "fin", "set p=\"abc", "set q=abc\"", "p p", "r",
                                           "q"});
    std::ostringstream stdout_, stderr_;
    EXPECT_EQ(runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_), 1);
    const std::string log = stdout_.str();
    // One returned value only -- f's, not g's.
    EXPECT_NE(log.find("(scad-dbg) Value returned is $1 = 3\n"), std::string::npos) << log;
    EXPECT_EQ(log.find("Value returned is $2"), std::string::npos) << log;
    EXPECT_NE(log.find("p will be set to undef on resume\n(scad-dbg) q will be set to undef on resume\n"),
              std::string::npos) << log;
    // "r" while paused starts over: break-on-first stops at line 3 again,
    // and "q" there quits without exporting.
    const size_t first = log.find("Breakpoint hit at fin.scad:3");
    ASSERT_NE(first, std::string::npos) << log;
    EXPECT_NE(log.find("Breakpoint hit at fin.scad:3", first + 1), std::string::npos) << log;
    EXPECT_FALSE(std::filesystem::exists(out));
    std::filesystem::remove(src);
}

// breakpoint() stops even under "continue", with no breakpoint set.
TEST(CliDebugRepl, BreakpointBuiltinStopsAContinue) {
    auto src = writeScript("forced.scad", "a = 1;\nbreakpoint();\necho(a);\n");
    auto out = src.parent_path() / "forced_out.stl";
    std::filesystem::remove(out);
    std::istringstream stdin_ = feedInput({"r", "c", "c"});
    std::ostringstream stdout_, stderr_;
    runCli({src.string(), "-o", out.string(), "--debug"}, stdin_, stdout_, stderr_);
    const std::string log = stdout_.str();
    EXPECT_NE(log.find("Breakpoint hit at forced.scad:1"), std::string::npos) << log;
    EXPECT_NE(log.find("Breakpoint hit at forced.scad:2"), std::string::npos) << log;
    EXPECT_NE(log.find("ECHO: 1"), std::string::npos) << log;
    std::filesystem::remove(src);
    std::filesystem::remove(out);
}
