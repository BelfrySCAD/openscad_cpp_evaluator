#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/mesh_import.hpp"
#include "openscad_cpp_evaluator/zip_stored.hpp"

#include "test_helpers.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <sstream>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

std::vector<std::string> namesOf(const std::vector<ExportObject>& objs) {
    std::vector<std::string> out;
    for (const ExportObject& o : objs) out.push_back(o.name);
    return out;
}

std::vector<std::string> split(const std::string& code, bool components = false, bool colors = true) {
    Evaluated e = evaluateSrc(code);
    return namesOf(splitBodiesForExport(e.bodies, nullptr, components, colors));
}

std::vector<std::string> warningsOf(const std::string& code) {
    std::vector<std::string> log;
    evaluateSrc(code, [&](const std::string& m) { log.push_back(m); });
    return log;
}

size_t countOf(const std::string& s, const std::string& sub) {
    size_t n = 0;
    for (size_t at = s.find(sub); at != std::string::npos; at = s.find(sub, at + 1)) ++n;
    return n;
}

// The 3MF model XML for `code` from <resources> on, and its slicer part
// names (Metadata/model_settings.config), "" when it has none.
std::pair<std::string, std::string> threeMfFilesOf(const std::string& code, bool components = false) {
    Evaluated e = evaluateSrc(code);
    const std::string path = tempPath("export_as_nested.3mf").string();
    writeThreeMf(path, splitBodiesForExport(e.bodies, nullptr, components));
    const std::vector<uint8_t> bytes = readStoredZipEntry(path, "3D/3dmodel.model");
    std::string settings;
    try {
        const std::vector<uint8_t> b = readStoredZipEntry(path, "Metadata/model_settings.config");
        settings.assign(b.begin(), b.end());
    } catch (const std::runtime_error&) {
    }
    EXPECT_EQ(loadThreeMf(path).tris.size() > 0, true);
    std::filesystem::remove(path);
    const std::string xml(bytes.begin(), bytes.end());
    return {xml.substr(xml.find("<resources>")), settings};
}

std::string threeMfOf(const std::string& code, bool components = false) {
    return threeMfFilesOf(code, components).first;
}

std::string slurp(const std::filesystem::path& p) {
    std::ifstream in(p);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

} // namespace

TEST(ExportAs, TouchingNamedPartsStaySeparate) {
    // Same colour, sharing a face: without names these weld into one object.
    EXPECT_EQ(split(R"(export_as("jar") cube(10); export_as("lid") translate([10,0,0]) cube(10);)"),
              (std::vector<std::string>{"jar", "lid"}));
}

TEST(ExportAs, NameSurvivesTransformsAndColor) {
    EXPECT_EQ(split(R"(translate([5,0,0]) color("red") export_as("jar") rotate(10) cube(10);)"),
              (std::vector<std::string>{"jar"}));
}

TEST(ExportAs, UnnamedGeometryKeepsAutomaticNaming) {
    EXPECT_EQ(split(R"(export_as("jar") cube(10); translate([20,0,0]) cube(10);)"),
              (std::vector<std::string>{"jar", ""}));
}

TEST(ExportAs, NamedPartIsOneObjectEvenWithColorsNotSplit) {
    EXPECT_EQ(split(R"(export_as("jar") cube(10); export_as("lid") translate([10,0,0]) cube(10);)", false, false),
              (std::vector<std::string>{"jar", "lid"}));
}

TEST(ExportAs, PiecesOfOnePartAreNumbered) {
    const std::string code = R"(export_as("leg") { cube(1); translate([5,0,0]) cube(1); })";
    // A named part follows the components option like unnamed geometry:
    // one object unsplit, numbered pieces split.
    EXPECT_EQ(split(code), (std::vector<std::string>{"leg"}));
    EXPECT_EQ(split(code, /*components=*/true), (std::vector<std::string>{"leg_1", "leg_2"}));
    EXPECT_EQ(split(R"(export_as("leg") cube(1);)"), (std::vector<std::string>{"leg"}));
}

TEST(ExportAs, InnerNameIsAPartOfTheOuter) {
    Evaluated e = evaluateSrc(R"(export_as("kit") { export_as("jar") cube(1); translate([5,0,0]) cube(1); })");
    const std::vector<ExportObject> objs = splitBodiesForExport(e.bodies);
    ASSERT_EQ(objs.size(), 2u);
    EXPECT_EQ(objs[0].name, "jar");
    EXPECT_EQ(objs[0].owners, (std::vector<std::string>{"kit"}));
    // kit's own cube is a part of kit, not a sibling of it.
    EXPECT_EQ(objs[1].name, "kit");
    EXPECT_EQ(objs[1].owners, (std::vector<std::string>{"kit"}));
}

TEST(ExportAs, ThreeMfNestsPartsAsComponents) {
    const std::string xml = threeMfOf(
        R"(export_as("kit") { cube(1); translate([5,0,0]) export_as("jar") { cube(1); translate([0,5,0]) export_as("lid") cube(1); } })");
    // Meshes 2 (kit's own), 4 (jar's own), 6 (lid); then jar's group 7 =
    // {4, 6} (deepest first), then kit 8 = {2, 7}. Only kit is placed.
    EXPECT_NE(xml.find("<object id=\"7\" type=\"model\" name=\"jar\"><components><component objectid=\"4\"/>"
                       "<component objectid=\"6\"/></components></object>"),
              std::string::npos)
        << xml;
    EXPECT_NE(xml.find("<object id=\"8\" type=\"model\" name=\"kit\"><components><component objectid=\"2\"/>"
                       "<component objectid=\"7\"/></components></object>"),
              std::string::npos)
        << xml;
    EXPECT_NE(xml.find("<build><item objectid=\"8\"/></build>"), std::string::npos) << xml;
}

TEST(ExportAs, ThreeMfNamesNestedPartsForTheSlicer) {
    const auto [xml, settings] = threeMfFilesOf(
        R"(export_as("kit") { cube(1); translate([5,0,0]) export_as("jar") { cube(1); translate([0,5,0]) export_as("lid") cube(1); } })");
    // The placed object by its id, every mesh under it (however deep) by
    // its own id, each with its leaf name.
    EXPECT_EQ(settings, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<config>\n"
                        "  <object id=\"8\">\n    <metadata key=\"name\" value=\"kit\"/>\n"
                        "    <part id=\"2\" subtype=\"normal_part\">\n      <metadata key=\"name\" value=\"kit\"/>\n    </part>\n"
                        "    <part id=\"4\" subtype=\"normal_part\">\n      <metadata key=\"name\" value=\"jar\"/>\n    </part>\n"
                        "    <part id=\"6\" subtype=\"normal_part\">\n      <metadata key=\"name\" value=\"lid\"/>\n    </part>\n"
                        "  </object>\n</config>\n");
    // Split pieces keep their numbered names.
    const std::string legs =
        threeMfFilesOf(R"(export_as("a") export_as("leg") { cube(1); translate([5,0,0]) cube(1); })", true).second;
    EXPECT_NE(legs.find("value=\"leg_1\""), std::string::npos) << legs;
    EXPECT_NE(legs.find("value=\"leg_2\""), std::string::npos) << legs;
}

TEST(ExportAs, ThreeMfFlatNamesAreUnchanged) {
    const std::string xml =
        threeMfOf(R"(export_as("jar") cube(1); export_as("lid") translate([5,0,0]) cube(1); translate([9,0,0]) cube(1);)");
    EXPECT_EQ(countOf(xml, "<components>"), 0u);
    EXPECT_EQ(threeMfFilesOf(R"(export_as("jar") cube(1); translate([5,0,0]) cube(1);)").second, "");
    EXPECT_NE(xml.find("<build><item objectid=\"2\"/><item objectid=\"4\"/><item objectid=\"6\"/></build>"),
              std::string::npos)
        << xml;
}

TEST(ExportAs, PiecesAreNumberedWithinAPart) {
    const std::string code =
        R"(export_as("a") export_as("leg") { cube(1); translate([5,0,0]) cube(1); } export_as("b") translate([0,9,0]) export_as("leg") cube(1);)";
    // leg under a and leg under b are two parts: neither is numbered for the
    // other, but a's leg in two pieces is.
    EXPECT_EQ(split(code), (std::vector<std::string>{"leg", "leg"}));
    EXPECT_EQ(split(code, /*components=*/true), (std::vector<std::string>{"leg_1", "leg_2", "leg"}));
    const std::string xml = threeMfOf(code, /*components=*/true);
    EXPECT_EQ(countOf(xml, "<item objectid="), 2u) << xml;
}

TEST(ExportAs, DuplicateWarningIsKeyedByPath) {
    EXPECT_FALSE(anyContains(
        warningsOf(R"(export_as("a") export_as("leg") cube(1); export_as("b") translate([0,9,0]) export_as("leg") cube(1);)"),
        "used more than once"));
    EXPECT_TRUE(anyContains(
        warningsOf(R"(export_as("a") { export_as("leg") cube(1); translate([0,9,0]) export_as("leg") cube(1); })"),
        "export_as(\"leg\") is used more than once"));
}

TEST(ExportAs, NameInsideAMergingOperationWarns) {
    const auto log = warningsOf(R"(union() { export_as("jar") cube(1); cube(2); })");
    EXPECT_TRUE(anyContains(log, "export_as(\"jar\") is inside union()"));
    // Through a user module too: the module is not the merger, union() is.
    EXPECT_TRUE(anyContains(warningsOf(R"(module m() export_as("a") cube(1); difference() { m(); cube(0.5); })"),
                            "export_as(\"a\") is inside difference()"));
}

TEST(ExportAs, DuplicateNameWarnsAndMerges) {
    const std::string code = R"(export_as("jar") cube(1); export_as("jar") translate([5,0,0]) cube(1);)";
    EXPECT_TRUE(anyContains(warningsOf(code), "export_as(\"jar\") is used more than once"));
    // One name, two disjoint pieces: one object, or numbered pieces when split.
    EXPECT_EQ(split(code), (std::vector<std::string>{"jar"}));
    EXPECT_EQ(split(code, /*components=*/true), (std::vector<std::string>{"jar_1", "jar_2"}));
}

TEST(ExportAs, MissingNameWarns) {
    EXPECT_TRUE(anyContains(warningsOf("export_as() cube(1);"), "export_as() needs a non-empty name string"));
    EXPECT_EQ(split("export_as() cube(1);"), (std::vector<std::string>{""}));
}

TEST(ExportAs, WritersCarryTheName) {
    Evaluated e = evaluateSrc(R"(export_as("big jar") cube(10); export_as("a&b") translate([20,0,0]) cube(1);)");
    const auto dir = std::filesystem::temp_directory_path();
    exportModel((dir / "oscad_eval_test_export_as.obj").string(), e.bodies);
    const std::string obj = slurp(dir / "oscad_eval_test_export_as.obj");
    EXPECT_NE(obj.find("o big_jar\n"), std::string::npos);
    exportModel((dir / "oscad_eval_test_export_as.amf").string(), e.bodies);
    const std::string amf = slurp(dir / "oscad_eval_test_export_as.amf");
    EXPECT_NE(amf.find("<metadata type=\"name\">a&amp;b</metadata>"), std::string::npos);
}

TEST(ExportAs, FeatureIsAdvertised) {
    EXPECT_TRUE(anyContains(warningsOf(R"(echo(supported_feature("export-as"));)"), "ECHO: 1"));
}

TEST(ExportAs, PartWithCutFacesIsOneObject) {
    // #1211: a difference()'s cut faces give it per-triangle colour, which
    // kept it apart from the rest of its part, numbered A_1 and A_2 unless
    // the script added union(). Now one object, as with union(), with the
    // cut faces still in their own colour.
    const std::string body = "cube(10); translate([10,0,0]) difference() { cube(10); translate([5,5,5]) cube(10); }";
    EXPECT_EQ(split("export_as(\"A\") { " + body + " }"), (std::vector<std::string>{"A"}));
    EXPECT_EQ(split("module m() { " + body + " } export_as(\"A\") m();"), (std::vector<std::string>{"A"}));
    Evaluated e = evaluateSrc("export_as(\"A\") { " + body + " }");
    const std::vector<ExportObject> objs = splitBodiesForExport(e.bodies, nullptr, false, true);
    ASSERT_EQ(objs.size(), 1u);
    ASSERT_EQ(objs[0].triColors.size() * 3, objs[0].tris.size());
    EXPECT_EQ(std::count(objs[0].triColors.begin(), objs[0].triColors.end(), kCutFaceColor), 6);
    // Plain colours still split a part by colour.
    EXPECT_EQ(split(R"(export_as("A") { color("red") cube(1); color("blue") translate([1,0,0]) cube(1); })"),
              (std::vector<std::string>{"A_1", "A_2"}));
}
