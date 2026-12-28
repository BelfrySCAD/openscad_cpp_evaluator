// Imported files are untrusted: each of these is small, and made a
// importer hang, crash or exhaust memory until its limit was added. Each
// must now finish quickly with an error (or with what the file really
// draws). From the 2026-12 security audit.

#include "openscad_cpp_evaluator/dxf_svg_import.hpp"
#include "openscad_cpp_evaluator/mesh_import.hpp"
#include "openscad_cpp_evaluator/zip_stored.hpp"

#include "test_helpers.hpp"

#include <filesystem>
#include <fstream>
#include <functional>
#include <gtest/gtest.h>
#include <string>

using namespace oscadeval;
using oscadeval::test::tempPath;

namespace {

std::string write(const std::string& name, const std::string& text) {
    const auto p = tempPath(name);
    std::ofstream(p, std::ios::binary) << text;
    return p.string();
}

// The error `load` throws for a file holding `text`, or "" if none.
std::string errorOf(const std::string& name, const std::string& text, const std::function<void(const std::string&)>& load) {
    const std::string p = write(name, text);
    std::string err;
    try {
        load(p);
    } catch (const std::exception& e) {
        err = e.what();
    }
    std::filesystem::remove(p);
    return err;
}

std::string repeat(const std::string& s, int n) {
    std::string out;
    for (int i = 0; i < n; ++i) out += s;
    return out;
}

const auto dxf = [](const std::string& p) { loadDxf(p); };
const auto x3d = [](const std::string& p) { loadX3d(p); };
const auto vrml = [](const std::string& p) { loadVrml(p); };
const auto svg = [](const std::string& p) { loadSvgContours(p); };

std::string dxfEntities(const std::string& blocks, const std::string& entities) {
    return "0\nSECTION\n2\nBLOCKS\n" + blocks + "0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" + entities +
           "0\nENDSEC\n0\nEOF\n";
}

} // namespace

TEST(HostileImports, DxfArcWithAHugeOrInfiniteAngleEnds) {
    // `while (a1 < a0) a1 += 360` ran ~1e297 times for these.
    for (const char* a0 : {"1e300", "inf"}) {
        const std::string arc = std::string("0\nARC\n8\n0\n10\n0\n20\n0\n40\n1\n50\n") + a0 + "\n51\n0\n";
        DxfImport d;
        EXPECT_NO_THROW(d = loadDxf(write("arc.dxf", dxfEntities("", arc)))) << a0;
    }
    // An ordinary arc is unchanged: from 350 to 10 degrees is a 20 degree arc.
    const auto small = loadDxf(write("arc.dxf", dxfEntities("", "0\nARC\n8\n0\n10\n0\n20\n0\n40\n10\n50\n350\n51\n10\n")));
    ASSERT_EQ(small.contours.size(), 1u);
}

TEST(HostileImports, DxfArcSweepingAlmostForeverIsRefused) {
    // A gap of 1e300 degrees asked the discretizer for INT_MAX segments.
    const std::string arc = "0\nARC\n8\n0\n10\n0\n20\n0\n40\n1\n50\n0\n51\n1e300\n";
    EXPECT_NE(errorOf("arc.dxf", dxfEntities("", arc), dxf).find("expands to more than"), std::string::npos);
}

TEST(HostileImports, DxfBlocksInsertingEachOtherTwiceAreRefused) {
    // Block k inserts block k-1 twice: 2^32 segments within the depth cap.
    std::string blocks = "0\nBLOCK\n2\nB0\n0\nLINE\n8\n0\n10\n0\n20\n0\n11\n1\n21\n0\n0\nENDBLK\n";
    for (int k = 1; k <= 40; ++k) {
        const std::string prev = "B" + std::to_string(k - 1);
        blocks += "0\nBLOCK\n2\nB" + std::to_string(k) + "\n0\nINSERT\n2\n" + prev + "\n10\n0\n20\n0\n0\nINSERT\n2\n" +
                  prev + "\n10\n0\n20\n1\n0\nENDBLK\n";
    }
    EXPECT_NE(errorOf("bomb.dxf", dxfEntities(blocks, "0\nINSERT\n2\nB40\n10\n0\n20\n0\n"), dxf).find("expands to more than"),
              std::string::npos);
}

TEST(HostileImports, ThreeMfComponentsDoublingAtEveryLevelAreRefused) {
    std::string objects =
        R"(<object id="1" type="model"><mesh><vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/>)"
        R"(<vertex x="0" y="1" z="0"/></vertices><triangles><triangle v1="0" v2="1" v3="2"/></triangles></mesh></object>)";
    for (int k = 2; k <= 50; ++k) {
        const std::string prev = std::to_string(k - 1);
        objects += "<object id=\"" + std::to_string(k) + "\" type=\"model\"><components><component objectid=\"" + prev +
                   "\"/><component objectid=\"" + prev + "\"/></components></object>";
    }
    const std::string xml = R"(<?xml version="1.0"?><model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><resources>)" +
                            objects + R"(</resources><build><item objectid="50"/></build></model>)";
    const auto p = tempPath("bomb.3mf");
    writeStoredZip(p.string(), {ZipEntry{"3D/3dmodel.model", std::vector<uint8_t>(xml.begin(), xml.end())}});
    std::string err;
    try {
        loadThreeMf(p.string());
    } catch (const std::exception& e) {
        err = e.what();
    }
    std::filesystem::remove(p);
    EXPECT_NE(err.find("expands to more than"), std::string::npos) << err;
}

TEST(HostileImports, X3dStraySlashInATagIsAnErrorNotAHang) {
    EXPECT_NE(errorOf("slash.x3d", "<X3D><Scene><Group / x></Group></Scene></X3D>", x3d).find("malformed"), std::string::npos);
}

TEST(HostileImports, X3dNestedTooDeeplyIsRefused) {
    const std::string text = "<X3D><Scene>" + repeat("<Group>", 200000) + repeat("</Group>", 200000) + "</Scene></X3D>";
    EXPECT_NE(errorOf("deep.x3d", text, x3d).find("levels deep"), std::string::npos);
}

TEST(HostileImports, X3dUseOfItsOwnAncestorIsRefused) {
    const std::string text = "<X3D><Scene><Transform DEF='A'><Transform USE='A'/></Transform></Scene></X3D>";
    EXPECT_NE(errorOf("cycle.x3d", text, x3d).find("levels deep"), std::string::npos);
}

TEST(HostileImports, X3dUsesDoublingAtEveryLevelAreRefused) {
    std::string text = "<X3D><Scene><Group DEF='G0'><Shape><IndexedFaceSet coordIndex='0 1 2 -1'>"
                       "<Coordinate point='0 0 0 1 0 0 0 1 0'/></IndexedFaceSet></Shape></Group>";
    for (int k = 1; k <= 40; ++k) {
        const std::string prev = "G" + std::to_string(k - 1);
        text += "<Group DEF='G" + std::to_string(k) + "'><Group USE='" + prev + "'/><Group USE='" + prev + "'/></Group>";
    }
    text += "</Scene></X3D>";
    EXPECT_NE(errorOf("bomb.x3d", text, x3d).find("expands to more than"), std::string::npos);
}

TEST(HostileImports, VrmlNestedTooDeeplyIsRefused) {
    const std::string text = "#VRML V2.0 utf8\n" + repeat("Group { children [ ", 200000) + repeat("] } ", 200000);
    EXPECT_NE(errorOf("deep.wrl", text, vrml).find("levels deep"), std::string::npos);
}

TEST(HostileImports, VrmlUsesDoublingAtEveryLevelAreRefused) {
    std::string text = "#VRML V2.0 utf8\nDEF G0 Shape { geometry IndexedFaceSet { coord Coordinate { point [ 0 0 0, 1 0 0, 0 1 0 ] } "
                       "coordIndex [ 0 1 2 -1 ] } }\n";
    for (int k = 1; k <= 40; ++k) {
        const std::string prev = "G" + std::to_string(k - 1);
        text += "DEF G" + std::to_string(k) + " Group { children [ USE " + prev + " USE " + prev + " ] }\n";
    }
    EXPECT_NE(errorOf("bomb.wrl", text, vrml).find("expands to more than"), std::string::npos);
}

TEST(HostileImports, VrmlUseChainFarDeeperThanTheFileNestsFreesOnItsOwn) {
    // Each DEF holds the previous one: a graph 20,000 deep from a flat file,
    // which shared_ptr used to free one stack frame per level.
    std::string text = "#VRML V2.0 utf8\nDEF G0 Group { }\n";
    for (int k = 1; k <= 20000; ++k)
        text += "DEF G" + std::to_string(k) + " Group { children [ USE G" + std::to_string(k - 1) + " ] }\n";
    EXPECT_NE(errorOf("chain.wrl", text, vrml).find("levels deep"), std::string::npos);
}

TEST(HostileImports, SvgNestedTooDeeplyIsRefused) {
    const std::string text = "<svg xmlns='http://www.w3.org/2000/svg'>" + repeat("<g>", 200000) + repeat("</g>", 200000) + "</svg>";
    EXPECT_NE(errorOf("deep.svg", text, svg).find("not a well-formed"), std::string::npos);
}

TEST(HostileImports, SvgEntityNamedInEveryAttributeIsRefused) {
    // 100 KB declared once, named 3,000 times: 300 MB decoded.
    const std::string text = "<!DOCTYPE svg [<!ENTITY e \"" + std::string(100000, 'x') + "\">]>"
                             "<svg xmlns='http://www.w3.org/2000/svg'>" + repeat("<g a=\"&e;\"/>", 3000) + "</svg>";
    EXPECT_NE(errorOf("amp.svg", text, svg).find("not a well-formed"), std::string::npos);
}

// Entities naming entities ("billion laughs"): ten times ten times ..., the
// last holding a letter or nothing at all, in an attribute and in text; and
// a chain, a ring and a parameter entity's version of the same.
TEST(HostileImports, SvgEntitiesMultiplyingThroughOthersAreRefused) {
    const auto levels = [](const std::string& leaf, int fan, int count) {
        std::string s = "<!ENTITY e0 \"" + leaf + "\">";
        for (int k = 1; k <= count; ++k)
            s += "<!ENTITY e" + std::to_string(k) + " \"" + repeat("&e" + std::to_string(k - 1) + ";", fan) + "\">";
        return s;
    };
    const std::vector<std::string> subsets = {
        levels("x", 10, 12), levels("", 10, 12), levels("", 2, 100), levels("<g a='x'/>", 10, 12), levels("x", 1, 100000),
        "<!ENTITY e0 \"&e1;&e1;\"><!ENTITY e1 \"&e0;&e0;\">"};
    const std::vector<std::string> last = {"e12", "e12", "e100", "e12", "e100000", "e0"};
    for (size_t k = 0; k < subsets.size(); ++k)
        for (const std::string& root : {"<svg><g a=\"&" + last[k] + ";\"/></svg>", "<svg>&" + last[k] + ";</svg>"})
            EXPECT_NE(errorOf("laughs.svg", "<!DOCTYPE svg [" + subsets[k] + "]>" + root, svg).find("not a well-formed"),
                      std::string::npos)
                << k << root;
    std::string parameters = "<!ENTITY % e0 \" \">";
    for (int k = 1; k <= 12; ++k)
        parameters += "<!ENTITY % e" + std::to_string(k) + " \"" + repeat("&#37;e" + std::to_string(k - 1) + ";", 10) + "\">";
    EXPECT_NE(errorOf("laughs.svg", "<!DOCTYPE svg [" + parameters + "%e12;]><svg/>", svg).find("not a well-formed"),
              std::string::npos);
}

TEST(HostileImports, SvgLargeDoctypeSubsetIsReadWithoutRecursion) {
    // std::regex could recurse once per character of a 5 MB entity value.
    const std::string text = "<!DOCTYPE svg [<!ENTITY w \"" + std::string(5'000'000, ' ') + "5\"><!ENTITY s '3'>]>"
                             "<svg xmlns='http://www.w3.org/2000/svg'><rect width=\"&s;\" height=\"&s;\"/></svg>";
    const std::string p = write("subset.svg", text);
    const auto contours = loadSvgContours(p);
    std::filesystem::remove(p);
    EXPECT_EQ(contours.size(), 1u);  // the 3x3 rect, its size read through an entity
}

TEST(HostileImports, SvgCurvesTooFineForTheirNumberAreRefused) {
    // Refused while the path is built: its points would take 160 GB.
    Discretizer disc;
    disc.fn = 1e9;
    const auto fine = [&](const std::string& p) { loadSvgContours(p, {}, nullptr, 72.0, false, disc); };
    EXPECT_NE(errorOf("fine.svg", "<svg><path d=\"M0,0 " + repeat("Q5,5 9,0 ", 100000) + "z\"/></svg>", fine)
                  .find("expands to more than"),
              std::string::npos);
}

TEST(HostileImports, SvgUseClonesOfALargeGroupAreRefused) {
    const std::string text = "<svg xmlns='http://www.w3.org/2000/svg' xmlns:xlink='http://www.w3.org/1999/xlink'><defs><g id='d'>" +
                             repeat("<circle r='1'/>", 2000) + "</g></defs>" + repeat("<use xlink:href='#d'/>", 30000) + "</svg>";
    EXPECT_NE(errorOf("clones.svg", text, svg).find("expands to more than"), std::string::npos);
}
