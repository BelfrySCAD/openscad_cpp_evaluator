// Branch coverage of the file readers (DXF, SVG, meshes, surface(), dxf_dim(), ZIP),
// of font matching and loading, and of the CLI's arguments and reports.

#include "cli_lib.hpp"
#include "openscad_cpp_evaluator/dxf_svg_import.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/font_match.hpp"
#include "openscad_cpp_evaluator/freetype_font_provider.hpp"
#include "openscad_cpp_evaluator/mesh_import.hpp"
#include "openscad_cpp_evaluator/text_metrics.hpp"
#include "openscad_cpp_evaluator/zip_stored.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <gtest/gtest.h>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <thread>

#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#endif

using namespace oscadeval;
using namespace oscadeval::test;
namespace fs = std::filesystem;

namespace {

// A file in the temp directory for one test, removed with it.
struct TempFile {
    fs::path path;
    TempFile(const std::string& name, const std::string& bytes) : path(tempPath(name)) {
        std::ofstream(path, std::ios::binary) << bytes;
    }
    TempFile(const TempFile&) = delete;
    ~TempFile() {
        std::error_code ec;
        fs::permissions(path, fs::perms::owner_all, ec);
        fs::remove_all(path, ec);
    }
    std::string str() const { return path.generic_string(); }
    std::string quoted() const { return "\"" + str() + "\""; }
};

// What a script drew and printed.
struct Ran {
    double area = 0, volume = 0;
    size_t bodies = 0;
    manifold::Rect box;
    manifold::Box box3;
    std::vector<std::string> log;
    bool logged(const std::string& s) const { return anyContains(log, s); }
    std::string all() const {
        std::string s;
        for (const std::string& m : log) s += m + "\n";
        return s;
    }
};

Ran run(const std::string& code) {
    Ran r;
    Evaluated e = evalSrc(code, [&](const std::string& m) { r.log.push_back(m); });
    r.bodies = e.bodies.size();
    for (const ColoredBody& b : e.bodies) {
        if (b.section && !b.section->IsEmpty()) {
            r.area += b.section->Area();
            r.box = b.section->Bounds();
        } else if (b.body) {
            r.volume += b.body->Volume();
            r.box3 = b.body->BoundingBox();
        }
    }
    return r;
}

// import()s a file holding `text`; `args` starts with a comma.
Ran importText(const std::string& name, const std::string& text, const std::string& args = "") {
    const TempFile f(name, text);
    return run("import(" + f.quoted() + args + ");");
}

void expectBox(const Ran& r, double x0, double y0, double x1, double y1, const std::string& what) {
    EXPECT_NEAR(r.box.min.x, x0, 1e-3) << what;
    EXPECT_NEAR(r.box.min.y, y0, 1e-3) << what;
    EXPECT_NEAR(r.box.max.x, x1, 1e-3) << what;
    EXPECT_NEAR(r.box.max.y, y1, 1e-3) << what;
}

// -- DXF text ----------------------------------------------------------------

using Groups = std::vector<std::pair<int, std::string>>;

std::string dxf(const Groups& groups) {
    std::string s;
    for (const auto& [code, value] : groups) s += std::to_string(code) + "\n" + value + "\n";
    return s;
}

std::string line(const std::string& x0, const std::string& y0, const std::string& x1, const std::string& y1) {
    return dxf({{0, "LINE"}, {8, "0"}, {10, x0}, {20, y0}, {11, x1}, {21, y1}});
}

// A 4x4 square at the origin, as four LINEs: area 16.
const std::string kSquare = line("0", "0", "4", "0") + line("4", "0", "4", "4") + line("4", "4", "0", "4") +
                            line("0", "4", "0", "0");

std::string entities(const std::string& body) {
    return dxf({{0, "SECTION"}, {2, "ENTITIES"}}) + body + dxf({{0, "ENDSEC"}, {0, "EOF"}});
}

// A DIMENSION from (1, 2) to (4, 6): 3 by 4, so 5 long.
std::string dimension(int flags, const std::string& layer = "L", const std::string& name = "n") {
    return dxf({{0, "DIMENSION"}, {8, layer}, {1, name}, {70, std::to_string(flags)}, {13, "1"}, {23, "2"}, {14, "4"},
                {24, "6"}});
}

const std::string kRect = "<rect width=\"5\" height=\"2\"/>";

}  // namespace

// -- DXF import --------------------------------------------------------------
// Every area, and every warning, is OpenSCAD 2026.11-RC1's for the same file.

TEST(BcovDxfImport, EntitiesThatCannotBeDrawnLeaveTheRestAlone) {
    const std::vector<std::pair<const char*, std::string>> cases = {
        {"x0 infinite", line("inf", "0", "1", "1")},
        {"y0 not a number", line("0", "nan", "1", "1")},
        {"x1 infinite", line("0", "0", "-inf", "1")},
        {"y1 infinite", line("0", "0", "1", "inf")},
        {"arc to an infinite angle",
         dxf({{0, "ARC"}, {8, "0"}, {10, "9"}, {20, "9"}, {40, "1"}, {50, "0"}, {51, "inf"}})},
        // Whole turns are added until the end is no less than the start: an empty arc here.
        {"ellipse ending one turn before its start",
         dxf({{0, "ELLIPSE"}, {8, "0"}, {10, "9"}, {20, "9"}, {11, "1"}, {21, "0"}, {40, ".5"},
              {41, "6.283185307179586"}, {42, "0"}})},
        {"closed polyline of one point", dxf({{0, "LWPOLYLINE"}, {8, "0"}, {70, "1"}, {10, "9"}, {20, "9"}})},
        {"BLOCK among the entities", dxf({{0, "BLOCK"}, {2, "b"}, {0, "ENDBLK"}})},
    };
    for (const auto& [what, extra] : cases) {
        const Ran r = importText("a.dxf", entities(kSquare + extra));
        EXPECT_NEAR(r.area, 16, 1e-6) << what;
        EXPECT_TRUE(r.log.empty()) << what << ": " << r.all();
    }
}

TEST(BcovDxfImport, AnEntityShortOfACoordinateIsNotDrawn) {
    const std::vector<std::pair<const char*, std::string>> cases = {
        {"line with one y", dxf({{0, "LINE"}, {10, "9"}, {20, "9"}, {11, "10"}})},
        {"circle without x", dxf({{0, "CIRCLE"}, {20, "9"}, {40, "1"}})},
        {"circle without y", dxf({{0, "CIRCLE"}, {10, "9"}, {40, "1"}})},
    };
    for (const auto& [what, extra] : cases) {
        const Ran r = importText("a.dxf", entities(kSquare + extra));
        EXPECT_NEAR(r.area, 16, 1e-6) << what;
        EXPECT_TRUE(r.logged("Not enough input values for ENDSEC. in '")) << what << ": " << r.all();
    }
}

TEST(BcovDxfImport, AnEmptyNumberIsIllegalAndSkipped) {
    // The good x that follows is used: a 4-gon of radius 1 (area 2) at (9, 9).
    const Ran r = importText("a.dxf",
                             entities(kSquare + dxf({{0, "CIRCLE"}, {10, ""}, {10, "9"}, {20, "9"}, {40, "1"}})),
                             ", $fn=4");
    EXPECT_NEAR(r.area, 18, 1e-2);
    EXPECT_TRUE(r.logged("Illegal value ''in `")) << r.all();
}

TEST(BcovDxfImport, AnOutlineWithDiagonalsIsStillTheOutline) {
    // No loose end anywhere. Walked round the outline first, the diagonal from
    // (0,4) leads back to a corner already passed, so it is not followed.
    const Ran r = importText("a.dxf", entities(line("0", "0", "4", "0") + line("4", "0", "4", "4") +
                                               line("4", "4", "0", "4") + line("0", "4", "4", "0") +
                                               line("0", "4", "0", "0") + line("0", "0", "4", "4")));
    EXPECT_NEAR(r.area, 16, 1e-6);
}

TEST(BcovDxfImport, APathStuckAtItsEndGrowsFromItsStart) {
    // The path (9,2) (1,6) (2,5) (1,5) can go no further, and gains (0,5) at
    // its start: area 5, where the four points alone would make 3.5. What is
    // left over lies along y = 5 and encloses nothing.
    const Ran r = importText("a.dxf", entities(line("1", "5", "3", "5") + line("1", "5", "0", "5") +
                                               line("9", "2", "1", "6") + line("9", "2", "0", "5") +
                                               line("1", "6", "2", "5") + line("0", "5", "3", "5") +
                                               line("1", "5", "2", "5") + line("2", "5", "3", "5")));
    EXPECT_NEAR(r.area, 5, 1e-3);
}

TEST(BcovDxfImport, APathThatDoesNotCloseLosesTheEndItsTurnSays) {
    // Two triangles of area 8 joined by a chain from (10, 0) to (0, 0), which
    // is the third path taken and the only one that does not close. Its
    // leftmost point is its last. Turning left there it loses that point,
    // and what is left has area 8; else it loses its first, leaving 12.
    for (const auto& [y, area] : {std::pair{"4", 28.0}, {"-4", 24.0}}) {
        const Ran r = importText("a.dxf", entities(line("-4", "2", "0", "0") + line("0", "0", "-4", "-2") +
                                                   line("-4", "-2", "-4", "2") + line("10", "0", "10", y) +
                                                   line("10", y, "6", "0") + line("6", "0", "0", "0") +
                                                   line("10", "0", "14", "2") + line("14", "2", "14", "-2") +
                                                   line("14", "-2", "10", "0")));
        EXPECT_NEAR(r.area, area, 1e-2) << y;
    }
}

TEST(BcovDxfImport, FlagsPastAnIntAreIllegalAndSkipped) {
    const std::string closed = dxf({{0, "LWPOLYLINE"}, {8, "0"}, {70, "-9999999999"}, {70, "9999999999"}});
    const Ran r = importText("a.dxf", entities(kSquare + closed));
    EXPECT_NEAR(r.area, 16, 1e-6);
    EXPECT_TRUE(r.logged("Illegal value '-9999999999'in `")) << r.all();
    EXPECT_TRUE(r.logged("Illegal value '9999999999'in `")) << r.all();
}

TEST(BcovDxfImport, AnEntityInTheBlocksSectionOutsideAnyBlockIsIgnored) {
    const std::string text = dxf({{0, "SECTION"}, {2, "BLOCKS"}}) + line("0", "0", "9", "9") +
                             dxf({{0, "BLOCK"}, {2, "b"}}) + kSquare + dxf({{0, "ENDBLK"}, {0, "ENDSEC"}}) +
                             entities(dxf({{0, "INSERT"}, {8, "0"}, {2, "b"}, {10, "1"}, {20, "1"}}));
    const Ran r = importText("a.dxf", text);
    EXPECT_NEAR(r.area, 16, 1e-6);
    expectBox(r, 1, 1, 5, 5, "block");
}

TEST(BcovDxfImport, AVertexOutsideAPolylineIsIgnored) {
    const Ran r = importText("a.dxf", entities(kSquare + dxf({{0, "VERTEX"}, {10, "9"}, {20, "9"}, {0, "SEQEND"}})));
    EXPECT_NEAR(r.area, 16, 1e-6);
    expectBox(r, 0, 0, 4, 4, "square");
}

TEST(BcovDxfImport, AGroupCodeWithNoValueLineEndsTheFile) {
    const Ran r = importText("a.dxf", entities(kSquare) + "8\n");
    EXPECT_NEAR(r.area, 16, 1e-6);
    EXPECT_TRUE(r.log.empty()) << r.all();
}

TEST(BcovDxfImport, AnOriginThatIsNotTwoNumbersIsIgnoredWithAWarning) {
    for (const char* origin : {"[\"a\", 1]", "[1, \"a\"]"}) {
        const Ran r = importText("a.dxf", entities(kSquare), std::string(", origin=") + origin);
        expectBox(r, 0, 0, 4, 4, origin);
        EXPECT_TRUE(r.logged(std::string("Unable to convert import(..., origin=") + origin + ") parameter to vec2"))
            << r.all();
    }
}

TEST(BcovDxfImport, CenteringAnEmptyDrawingDrawsNothing) {
    const Ran r = importText("a.dxf", entities(""), ", center=true");
    EXPECT_EQ(r.area, 0);
    EXPECT_TRUE(r.log.empty()) << r.all();
}

TEST(BcovDxfImport, ARefusedDrawingFailsOnlyTheImport) {
    // A sweep of 1e300 degrees would be more segments than any import may make.
    const TempFile f("a.dxf", entities(dxf({{0, "ARC"}, {8, "0"}, {10, "9"}, {20, "9"}, {40, "1"}, {50, "0"},
                                            {51, "1e300"}})));
    const std::string err = importFailure("import(" + f.quoted() + ");");
    EXPECT_EQ(err.rfind("ERROR: DXF file '" + f.str() + "': expands to more than 20000000 elements", 0), 0u) << err;
}

// -- dxf_dim() and dxf_cross() -----------------------------------------------
// Values and warnings are RC1's for the same file and call.

namespace {

// The ECHO of `call`, its FILE replaced by a DXF holding `text`, and the log.
std::pair<std::string, Ran> dxfCall(const std::string& text, std::string call) {
    const TempFile f("d.dxf", text);
    if (const size_t at = call.find("FILE"); at != std::string::npos) call.replace(at, 4, f.quoted());
    Ran r = run("echo(" + call + ");");
    std::string echo;
    for (const std::string& m : r.log)
        if (m.rfind("ECHO: ", 0) == 0) echo = m.substr(6);
    return {echo, std::move(r)};
}

}  // namespace

TEST(BcovDxfDim, ReadsTheDimensionPastWhateverElseTheFileHolds) {
    const std::string dim = dimension(1);
    const std::vector<std::pair<const char*, std::string>> cases = {
        {"empty layer and name", entities(dimension(1, "", ""))},
        {"a last group code with no value", entities(dim) + "0\n"},
        {"groups before the first entity", dxf({{999, "hello"}, {10, "5"}}) + entities(dim)},
        {"group codes that hold no used coordinate",
         entities(dim + dxf({{17, "99"}, {18, "99"}, {19, "99"}, {27, "99"}, {28, "99"}, {210, "99"}}))},
    };
    for (const auto& [what, text] : cases) {
        const auto [echo, r] = dxfCall(text, "dxf_dim(FILE)");
        EXPECT_EQ(echo, "5") << what;
        EXPECT_EQ(r.log.size(), 1u) << what << ": " << r.all();
    }
}

TEST(BcovDxfDim, AnIllegalGroupCodeStopsTheReading) {
    const std::string dim = dimension(1);
    struct Case {
        const char *what, *id;
        std::string text;
        const char* echo;
    };
    const std::vector<Case> cases = {
        {"after a whole file", "", entities(dim) + "\n5\n", "5"},
        {"number with a tail, in a later entity", "10x", entities(dim + dxf({{0, "POINT"}}) + "10x\n5\n"), "5"},
        {"in the dimension itself, which is lost", "10x", entities(dim + "10x\n5\n"), "undef"},
        {"before any entity", "zz", "zz\n5\n" + entities(dim), "undef"},
    };
    for (const Case& c : cases) {
        const auto [echo, r] = dxfCall(c.text, "dxf_dim(FILE)");
        EXPECT_EQ(echo, c.echo) << c.what;
        EXPECT_TRUE(r.logged("WARNING: Illegal ID '" + std::string(c.id) + "' in `")) << c.what << ": " << r.all();
    }
}

// As OpenSCAD 2026.11-RC1: warned about, and what was read before stays.
TEST(BcovDxfDim, AnIllegalValueWarnsAndIsPassedOver) {
    const std::vector<std::pair<int, const char*>> cases = {{14, "1e999"}, {14, "1e-400"}, {23, "abc"}, {40, "7x"},
                                                            {41, ""},      {70, "1e999"},  {70, "1.0"}};
    for (const auto& [code, value] : cases) {
        const auto [echo, r] = dxfCall(entities(dimension(1) + dxf({{code, value}})), "dxf_dim(FILE)");
        EXPECT_EQ(echo, "5") << code << " " << value;
        EXPECT_TRUE(r.logged(std::string("WARNING: Illegal value '") + value + "'in `")) << r.all();
        EXPECT_EQ(r.log.size(), 2u) << r.all();
    }
}

TEST(BcovDxfDim, PlacementMovesPositionsAndScalesThem) {
    // Ordinate dimensions: point 3's x (flag 64) or y, as (v - origin) * scale.
    // Groups 11, 12 and 16 are other points, which must not disturb it.
    const std::string rest = dxf({{11, "7"}, {21, "7"}, {12, "7"}, {22, "7"}, {16, "7"}, {26, "7"}});
    const std::string call = "dxf_dim(FILE, origin=[-1, -2], scale=2)";
    EXPECT_EQ(dxfCall(entities(dimension(6 + 64) + rest), call).first, "4");
    EXPECT_EQ(dxfCall(entities(dimension(6) + rest), call).first, "8");
}

TEST(BcovDxfDim, AnOriginThatIsNotTwoNumbersIsIgnoredWithAWarning) {
    for (const char* origin : {"5", "[\"a\", 1]", "[1, \"a\"]"}) {
        const auto [echo, r] = dxfCall(entities(dimension(6 + 64)), std::string("dxf_dim(FILE, origin=") + origin + ")");
        EXPECT_EQ(echo, "1") << origin;
        EXPECT_TRUE(r.logged(std::string("dxf_dim(..., origin=") + origin + ") could not be converted")) << r.all();
    }
}

TEST(BcovDxfDim, NoFileGivenIsReportedAsAnEmptyName) {
    for (const char* call : {"dxf_dim()", "dxf_cross()"}) {
        const auto [echo, r] = dxfCall("", call);
        EXPECT_EQ(echo, "undef") << call;
        EXPECT_TRUE(r.logged("Can't open DXF file ''!")) << r.all();
    }
}

TEST(BcovDxfDim, LayerPassesOverADimensionOnAnother) {
    const std::string other = dxf({{0, "DIMENSION"}, {8, "M"}, {70, "1"}, {13, "0"}, {23, "0"}, {14, "3"}, {24, "0"}});
    EXPECT_EQ(dxfCall(entities(dimension(1) + other), "dxf_dim(FILE, layer=\"M\")").first, "3");
}

TEST(BcovDxfCross, OnlyTheFirstTwoFreeLinesCount) {
    const std::string text =
        entities(line("0", "0", "4", "4") + line("0", "4", "4", "0") + line("0", "1", "4", "1"));
    EXPECT_EQ(dxfCall(text, "dxf_cross(FILE)").first, "[2, 2]");
}

// -- SVG import --------------------------------------------------------------
// What parses, what is refused, and every area and box is RC1's.

TEST(BcovSvg, AMalformedFileIsAParseError) {
    const auto entity = [](const std::string& decl) {
        return "<!DOCTYPE svg [" + decl + "]><svg><rect width=\"&w;\" height=\"2\"/></svg>";
    };
    const auto width = [](const std::string& w) { return "<svg><rect width=\"" + w + "\" height=\"2\"/></svg>"; };
    const std::vector<std::string> cases = {
        // Declarations that declare no entity w, which the drawing then names.
        entity("<!ENTITY"), entity("<!ENTITYw \"5\">"), entity("<!ENTITY w"), entity("<!ENTITY w "),
        entity("<!ENTITY % w \"5\">"), entity("<!ENTITY w% \"5\">"), entity("<!ENTITY w 5>"), entity("<!ENTITY w \"5>"),
        entity("<!ENTITY w \"5\""), entity("<!ENTITY w \"5\" x>"),
        // References naming no character.
        width("&;"), width("&x;"), width("&#x;"), width("&#123456789;"), width("&#x110000;"),
        // Constructs the file ends inside of.
        "<svg>" + kRect + "<!-- junk", "<svg>" + kRect + "<![CDATA[ junk</svg>", "<svg>" + kRect + "<?pi </svg>",
        "<!DOCTYPE svg", "<!DOCTYPE svg [ <!ENTITY w \"5\"> <svg>" + kRect + "</svg>", "<svg", "<svg ", "<svg /",
        "<svg widt", "<svg width ", "<svg width=", "<svg width=\"5\"", "<svg>" + kRect + "</svg",
        // Attributes with no value, or given twice.
        "<svg><rect hidden width=\"5\" height=\"2\"/></svg>", "<svg><rect width=\"5\" height=\"2\" hidden></rect></svg>",
        "<svg><rect width=\"5\" height=\"2\" width=\"6\"/></svg>",
        // A second root element.
        "<svg>" + kRect + "</svg><g/>",
        // A quote that never closes, and references that do not end in ';'.
        "<svg a=\"5", width("&#53"), width("&#53x;"),
        // Words XML does not know, or not there.
        "<?a+b?><svg>" + kRect + "</svg>", entity("<!ENTITY v FOO \"5\"><!ENTITY w \"5\">"),
        "<!DOCTYPE svg FOO \"x\"><svg>" + kRect + "</svg>", "<svg>" + kRect + "</svg x>",
        // A parameter entity that would end the declarations it stands in.
        entity("<!ENTITY w \"5\"><!ENTITY % p \"]\">%p;"),
        // Declarations the file ends inside of.
        "<!DOCTYPE svg [<!ELEMENT svg ANY", "<!DOCTYPE svg [", "<?xml version=\"1.0\""};
    for (const std::string& text : cases) {
        const TempFile f("a.svg", text);
        EXPECT_EQ(importFailure("import(" + f.quoted() + ");"),
                  "ERROR: Error parsing file '" + f.str() + "', import() at line 1")
            << text;
    }
}

TEST(BcovSvg, WellFormedOdditiesDrawTheRect) {
    // Each draws the 5x2 rect from (0, 0) down to (5, -2), but for `args`' effect.
    struct Case {
        std::string text, args;
    };
    const std::vector<Case> cases = {
        {"<!DOCTYPE svg [<!ENTITY w \"5\" >]><svg><rect width=\"&w;\" height=\"2\"/></svg>", ""},
        {"\xEF\xBB\xBF<svg>" + kRect + "</svg>", ""},                   // a byte-order mark
        {"<svg>" + kRect + "</svg><!-- junk --><?pi x?>", ""},
        {"<svg><g/>" + kRect + "</svg>", ""},
        {"<?xml-stylesheet href=\"a\"?><svg>" + kRect + "</svg>", ""},   // not an XML declaration
        {"<!DOCTYPE svg SYSTEM 'a.dtd'><svg>" + kRect + "</svg>", ""},
        {"<!DOCTYPE svg [<!ENTITY w PUBLIC \"a\" \"b\">]><svg>" + kRect + "</svg>", ""},
        {"<svg>&amp;" + kRect + "</svg>", ""},
        {"<svg><rect _a=\"1\" \xC3\xA9=\"1\" a.b=\"1\" width=\"5\" height=\"2\"/></svg>", ""},
        {"<svg><rect x=\" 5\" width=\"5\" height=\"2\"/></svg>", ""},   // not a number: 0
        {"<svg><path d=\"\"/>" + kRect + "</svg>", ""},
        {"<svg><rect id=\"&#xE000;\" width=\"5\" height=\"2\"/></svg>", ", id=\"\xEE\x80\x80\""},
        {"<svg><rect id=\"5\" width=\"5\" height=\"2\"/><rect width=\"50\" height=\"2\"/></svg>", ", id=5"},
        // White space given as a reference still separates class names.
        {"<svg><rect class=\"cut&#9;x\" width=\"5\" height=\"2\"/><rect width=\"9\" height=\"9\"/></svg>", ", class=\"cut\""},
        {"<svg><rect class=\"cut&#10;x\" width=\"5\" height=\"2\"/><rect width=\"9\" height=\"9\"/></svg>", ", class=\"cut\""},
        {"<svg><rect class=\"cut&#13;x\" width=\"5\" height=\"2\"/><rect width=\"9\" height=\"9\"/></svg>", ", class=\"cut\""},
        {"<svg>" + kRect + "</svg>", ", center=1"},                     // center counts only as a boolean
        // An <svg> inside <defs> cannot be used.
        {"<svg><defs><svg id=\"a\"><rect width=\"9\" height=\"9\"/></svg></defs>" + kRect + "<use href=\"#a\"/></svg>", ""},
    };
    for (const Case& c : cases) {
        const Ran r = importText("a.svg", c.text, c.args);
        EXPECT_NEAR(r.area, 10, 1e-6) << c.text << c.args << "\n" << r.all();
        expectBox(r, 0, -2, 5, 0, c.text + c.args);
        EXPECT_TRUE(r.log.empty()) << c.text << c.args << "\n" << r.all();
    }
}

TEST(BcovSvg, CenterTruePutsTheMiddleAtTheOrigin) {
    expectBox(importText("a.svg", "<svg>" + kRect + "</svg>", ", center=true"), -2.5, -1, 2.5, 1, "center");
}

TEST(BcovSvg, AnEmptyIdDoesNotMatchAnElementWithoutOne) {
    const Ran r = importText("a.svg", "<svg>" + kRect + "</svg>", ", id=\"\"");
    EXPECT_EQ(r.area, 0);
    EXPECT_TRUE(r.logged("import() filter id = \"\" did not match anything")) << r.all();
}

TEST(BcovSvg, PathDataAndPresentationQuirksFollowOpenscad) {
    struct Case {
        const char* what;
        std::string element;
        double area, x0, y0, x1, y1;
    };
    const auto path = [](const std::string& d) { return "<path d=\"" + d + "\"/>"; };
    const std::vector<Case> cases = {
        {"malformed style declarations are passed over",
         "<line x1=\"0\" y1=\"0\" x2=\"10\" y2=\"0\" style=\"display;a:b:c;stroke-width:4\"/>", 40, 0, -2, 10, 2},
        {"a number before any transform", "<rect transform=\"5 translate(2)\" width=\"5\" height=\"2\"/>", 10, 2, -2, 7, 0},
        {"an exponent after a space", path("M0,0 L1e 1,0 L10,10 z"), 50, 0, -10, 10, 0},
        {"numbers before any command", path("5 5 M0,0 L10,0 L10,10 z"), 50, 0, -10, 10, 0},
        {"z twice", path("M0,0 L10,0 L10,10 z z"), 50, 0, -10, 10, 0},
        // Ending on its start is as good as z: filled, not stroked.
        {"an outline closed by hand", path("M0,0 L10,0 L10,10 L0,0"), 50, 0, -10, 10, 0},
        {"two closed by hand", path("M0,0 L10,0 L10,10 L0,0 M20,0 L30,0 L30,10 L20,0"), 100, 0, -10, 30, 0},
    };
    for (const Case& c : cases) {
        const Ran r = importText("a.svg", "<svg>" + c.element + "</svg>");
        EXPECT_NEAR(r.area, c.area, 1e-3) << c.what;
        expectBox(r, c.x0, c.y0, c.x1, c.y1, c.what);
    }
}

TEST(BcovSvg, AnArcStraightDownIsAHalfCircle) {
    // From (0, 0) to (0, 10) at radius 5: x alike, y not.
    const Ran r = importText("a.svg", "<svg><path d=\"M0,0 A5,5 0 0,1 0,10 z\"/></svg>", ", $fn=200");
    EXPECT_NEAR(r.area, 3.14159265 * 25 / 2, 0.05);
    expectBox(r, 0, -10, 5, 0, "arc");
}

TEST(BcovSvg, AnInfiniteFnStillDrawsACurveInTwentySegments) {
    // 20 chords of a parabola 5 high on a base of 10: 100/3 * (1 - 1/20^2).
    const Ran r = importText("a.svg", "<svg><path d=\"M0,0 Q5,10 10,0 z\"/></svg>", ", $fn=1/0");
    EXPECT_NEAR(r.area, 100.0 / 3 * (1 - 1.0 / 400), 1e-3);
}

TEST(BcovSvg, AnUnreadablePageSizeIsNoSize) {
    // width="abc" is the viewBox's 10 at 72 dpi, the smaller scale of the two.
    const double mm = 25.4 / 72;
    const Ran r = importText("a.svg", "<svg width=\"abc\" height=\"20\" viewBox=\"0 0 10 10\">" + kRect + "</svg>");
    EXPECT_NEAR(r.box.max.x - r.box.min.x, 5 * mm, 1e-3);
    EXPECT_NEAR(r.area, 10 * mm * mm, 1e-3);
    // "10px" in a viewBox makes it no viewBox: one unit is one millimetre on a 20 mm page.
    expectBox(importText("a.svg", "<svg width=\"20mm\" height=\"20mm\" viewBox=\"0 0 10 10px\">" + kRect + "</svg>"), 0,
              18, 5, 20, "viewBox");
}

TEST(BcovSvg, ADpiOfZeroIsTheDefault72) {
    const TempFile f("a.svg", "<svg width=\"72\" height=\"72\" viewBox=\"0 0 72 72\"><rect width=\"72\" height=\"72\"/></svg>");
    const std::vector<Contour2d> c = loadSvgContours(f.path.string(), {}, nullptr, 0.0);
    ASSERT_EQ(c.size(), 1u);
    double right = 0;
    for (const auto& p : c[0]) right = std::max(right, p[0]);
    EXPECT_NEAR(right, 25.4, 1e-6);  // an inch
}

// -- import(): other types and arguments ---------------------------------------

TEST(BcovFileImport, AFileThatCannotBeOpenedIsReported) {
    // Windows cannot take away read permission this way, and root reads anything.
    const TempFile svg("a.svg", "<svg>" + kRect + "</svg>"), dxfFile("a.dxf", entities(kSquare)), json("a.json", "5"),
        dat("a.dat", "1 2\n3 4\n");
    for (const TempFile* f : {&svg, &dxfFile, &json, &dat}) fs::permissions(f->path, fs::perms::none);
    if (std::ifstream(svg.path)) GTEST_SKIP() << "files cannot be made unreadable here";
    EXPECT_EQ(importFailure("import(" + svg.quoted() + ");"),
              "ERROR: Error parsing file '" + svg.str() + "', import() at line 1");
    const std::string err = importFailure("import(" + dxfFile.quoted() + ");");
    EXPECT_NE(err.find("could not open '" + dxfFile.str() + "'"), std::string::npos) << err;
    try {
        run("x = import(" + json.quoted() + ");");
        ADD_FAILURE() << "no error";
    } catch (const std::exception& e) {
        EXPECT_NE(std::string(e.what()).find("import: could not open '" + json.str() + "'"), std::string::npos) << e.what();
    }
    const Ran r = run("surface(" + dat.quoted() + ");");
    EXPECT_EQ(r.bodies, 0u);
    EXPECT_TRUE(r.logged("The file '" + dat.str() + "' couldn't be opened.")) << r.all();
}

TEST(BcovFileImport, ANumberIsNotAFileType) {
    const std::string err = importFailure("import(5);");
    EXPECT_EQ(err.rfind("ERROR: Unsupported file format while trying to import file '", 0), 0u) << err;
    EXPECT_NE(err.find("5\"', import() at line 1"), std::string::npos) << err;
}

TEST(BcovFileImport, CenteringAMeshOfNothingDrawsNothing) {
    const Ran r = importText("a.obj", "# nothing\n", ", center=true");
    EXPECT_EQ(r.bodies, 0u);
    EXPECT_TRUE(r.log.empty()) << r.all();
}

TEST(BcovFileImport, ObjCoordinateWithATailNamesItsLine) {
    const TempFile f("a.obj", "v 0 0 0\nv 1 2x 0\nv 0 1 0\nf 1 2 3\n");
    const std::string err = importFailure("import(" + f.quoted() + ");");
    EXPECT_NE(err.find("line 2: can't parse vertex line 'v 1 2x 0'"), std::string::npos) << err;
}

TEST(BcovFileImport, OffWithoutAKeywordStartsAtItsCounts) {
    // A unit cube; the first token is three characters long, as a keyword is.
    const Ran r = importText("a.off",
                             "008 006 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n0 0 1\n1 0 1\n1 1 1\n0 1 1\n"
                             "4 3 2 1 0\n4 4 5 6 7\n4 0 1 5 4\n4 1 2 6 5\n4 2 3 7 6\n4 3 0 4 7\n");
    EXPECT_NEAR(r.volume, 1, 1e-9) << r.all();
}

TEST(BcovFileImport, AMissingLibraryIsUndefWithAWarning) {
    const Ran r = run("echo(import(\"bcov_no_such_library.scad\"));");
    EXPECT_TRUE(r.logged("Could not read file 'bcov_no_such_library.scad'")) << r.all();
    EXPECT_TRUE(r.logged("ECHO: undef")) << r.all();
}

TEST(BcovFileImport, AScriptWithNoFileOfItsOwnReadsFromTheWorkingFolder) {
    std::vector<std::string> log;
    Evaluator ev([&](const std::string& m) { log.push_back(m); });
    const auto ast = oscad::getASTFromString("import(\"bcov_no_such_file.stl\");", false, "");
    const auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    EXPECT_TRUE(ev.evaluate(ast, ctx).empty());
    EXPECT_TRUE(anyContains(log, "Can't open import file 'bcov_no_such_file.stl', import() at line 1"));
}

TEST(BcovFileImport, PrivatesCountsOnlyAsABoolean) {
    const TempFile f("lib.scad", "_hidden = 7;\nshown = 8;\n");
    const auto echo = [&](const std::string& privates) {
        return run("b = import(" + f.quoted() + ", privates=" + privates + "); echo(b.shown, b._hidden);");
    };
    EXPECT_TRUE(echo("true").logged("ECHO: 8, 7"));
    EXPECT_TRUE(echo("1").logged("ECHO: 8, undef"));
}

TEST(BcovFileImport, CenterInAnExpressionCountsOnlyAsABoolean) {
    const TempFile f("a.svg", "<svg>" + kRect + "</svg>");
    const auto left = [&](const std::string& center) {
        return run("echo(min([for (p = import(" + f.quoted() + ", center=" + center + ")[0]) p.x]));").all();
    };
    EXPECT_EQ(left("true"), "ECHO: -2.5\n");
    EXPECT_EQ(left("1"), "ECHO: 0\n");
}

namespace {

const std::string kTetraVertices =
    "<vertices><vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"6\" y=\"0\" z=\"0\"/>"
    "<vertex x=\"0\" y=\"1\" z=\"0\"/><vertex x=\"0\" y=\"0\" z=\"1\"/></vertices>";

// A 3MF object holding a tetrahedron of volume 1, its last triangle's last corner `v`.
std::string tetraObject(const std::string& v = "3") {
    return "<object id=\"1\"><mesh>" + kTetraVertices +
           "<triangles><triangle v1=\"0\" v2=\"2\" v3=\"1\"/><triangle v1=\"0\" v2=\"1\" v3=\"3\"/>"
           "<triangle v1=\"1\" v2=\"2\" v3=\"3\"/><triangle v1=\"2\" v2=\"0\" v3=\"" + v + "\"/></triangles></mesh></object>";
}

std::string model(const std::string& objects, const std::string& items) {
    return "<model><resources>" + objects + "</resources><build>" + items + "</build></model>";
}

ZipEntry entry(const std::string& name, const std::string& text) {
    return ZipEntry{name, std::vector<uint8_t>(text.begin(), text.end())};
}

}  // namespace

TEST(BcovThreeMf, ATriangleNamingNoVertexIsAnError) {
    for (const char* v : {"9", "-1"}) {
        const TempFile f("a.3mf", "");
        writeStoredZip(f.path.string(), {entry("3D/3dmodel.model", model(tetraObject(v), "<item objectid=\"1\"/>"))});
        const std::string err = importFailure("import(" + f.quoted() + ");");
        EXPECT_NE(err.find(std::string("face index ") + v + " is past its 4 vertices"), std::string::npos) << err;
    }
}

TEST(BcovThreeMf, AnObjectInAnotherPartIsFoundOrReportedByPart) {
    const TempFile f("a.3mf", "");
    const auto import = [&](const std::string& item) {
        writeStoredZip(f.path.string(), {entry("3D/3dmodel.model", model("", item)), entry("3D/part.model", model(tetraObject(), ""))});
        return "import(" + f.quoted() + ");";
    };
    // The part's name with its leading '/' or without it.
    EXPECT_NEAR(run(import("<item objectid=\"1\" p:path=\"/3D/part.model\"/>")).volume, 1, 1e-9);
    EXPECT_NEAR(run(import("<item objectid=\"1\" p:path=\"3D/part.model\"/>")).volume, 1, 1e-9);
    const std::string err = importFailure(import("<item objectid=\"7\" p:path=\"/3D/part.model\"/>"));
    EXPECT_NE(err.find("object 7 of /3D/part.model is used but never defined"), std::string::npos) << err;
}

TEST(BcovFileImport, ARepairThatBreaksAGoodMeshDoesNotSayStill) {
    // Two closed tetrahedra (volume 1/6 each) whose vertical edges are 0.05
    // apart. Welding them at 0.5 leaves one edge with four faces, which the
    // file did not have: "still not manifold" would be false.
    const std::string off =
        "OFF\n8 8 0\n0 0 0\n-1 0 0\n0 -1 0\n0 0 1\n0.05 0 0\n1.05 0 0\n0.05 1 0\n0.05 0 1\n"
        "3 0 2 1\n3 0 1 3\n3 1 2 3\n3 2 0 3\n3 4 6 5\n3 4 5 7\n3 5 6 7\n3 6 4 7\n";
    const Ran asIs = importText("a.off", off);
    EXPECT_NEAR(asIs.volume, 1.0 / 3, 1e-9);
    EXPECT_TRUE(asIs.log.empty()) << asIs.all();
    const Ran r = importText("a.off", off, ", repair=true, tolerance=0.5");
    EXPECT_TRUE(r.logged("import: repaired the mesh")) << r.all();
    EXPECT_FALSE(r.logged("still not manifold")) << r.all();
}

// -- the import limit ---------------------------------------------------------
// Small files that multiply themselves past the 20 million elements an import
// may make. tests/test_hostile_imports.cpp has those that reach it by nesting.

namespace {

std::string repeated(const std::string& s, int n) {
    std::string out;
    for (int i = 0; i < n; ++i) out += s;
    return out;
}

// What `load` says of a file holding `text`, or "" if it reads it.
std::string loadError(const std::string& name, const std::string& text, const std::function<void(const std::string&)>& load) {
    const TempFile f(name, text);
    try {
        load(f.str());
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

}  // namespace

TEST(BcovImportLimit, ABlockOfManyLinesInsertedOftenIsRefused) {
    // 2,001 times 10,000 lines, counted as each block is built. Stretched to
    // infinity, none of them is kept.
    const std::string blocks = dxf({{0, "SECTION"}, {2, "BLOCKS"}, {0, "BLOCK"}, {2, "b"}}) +
                               repeated(line("0", "0", "1", "0"), 10000) + dxf({{0, "ENDBLK"}, {0, "ENDSEC"}});
    const std::string insert = dxf({{0, "INSERT"}, {2, "b"}, {10, "0"}, {20, "0"}, {41, "inf"}});
    const std::string err = loadError("many.dxf", blocks + entities(repeated(insert, 2001)),
                                      [](const std::string& p) { loadDxf(p); });
    EXPECT_NE(err.find("expands to more than 20000000 elements"), std::string::npos) << err;
}

TEST(BcovImportLimit, AMeshOfManyTrianglesUsedOftenIsRefused) {
    // One face of 20,002 corners is 20,000 triangles; it is placed 1,002 times.
    const std::string corners = repeated("0 1 2 ", 6667) + "0";
    const std::string x3d = "<X3D><Scene><Shape DEF='S'><IndexedFaceSet coordIndex='" + corners +
                            "'><Coordinate point='0 0 0 1 0 0 0 1 0'/></IndexedFaceSet></Shape>" +
                            repeated("<Shape USE='S'/>", 1001) + "</Scene></X3D>";
    EXPECT_EQ(loadError("many.x3d", x3d, [](const std::string& p) { loadX3d(p); }),
              "X3D: expands to more than 20000000 elements");
    const std::string vrml = "#VRML V2.0 utf8\nDEF S Shape { geometry IndexedFaceSet { coord Coordinate { "
                             "point [ 0 0 0, 1 0 0, 0 1 0 ] } coordIndex [ " + corners + " ] } }\n" +
                             repeated("USE S\n", 1001);
    EXPECT_EQ(loadError("many.wrl", vrml, [](const std::string& p) { loadVrml(p); }),
              "VRML: expands to more than 20000000 elements");
}

TEST(BcovImportLimit, ElementsThatDrawNothingCountToo) {
    // 199 curves of 100,001 points leave room for fewer than 100,000 elements.
    const std::string text = "<svg>" + repeated("<path d=\"M0,0 Q0,0 0,0\"/>", 199) + repeated("<a/>", 100000) + "</svg>";
    Discretizer disc;
    disc.fn = 1e5;
    EXPECT_EQ(loadError("many.svg", text, [&](const std::string& p) { loadSvgContours(p, {}, nullptr, 72.0, false, disc); }),
              "SVG: expands to more than 20000000 elements");
}

#ifndef _WIN32
TEST(BcovImportLimit, AFileWithNoSizeCannotBeRead) {
    // A pipe opens, but has no end to seek to.
    const fs::path pipe = tempPath("pipe");
    fs::remove(pipe);
    ASSERT_EQ(mkfifo(pipe.c_str(), 0600), 0);
    const int held = open(pipe.c_str(), O_RDWR | O_NONBLOCK);  // or opening it to read would wait
    ASSERT_GE(held, 0);
    const auto error = [&](const std::function<void(const std::string&)>& load) {
        try {
            load(pipe.string());
        } catch (const std::exception& e) {
            return std::string(e.what());
        }
        return std::string();
    };
    EXPECT_EQ(error([](const std::string& p) { loadStl(p); }), "could not read '" + pipe.string() + "'");
    EXPECT_EQ(error([](const std::string& p) { readStoredZipEntry(p, "a"); }), "Could not read '" + pipe.string() + "'");
    close(held);
    fs::remove(pipe);
}
#endif

TEST(BcovMesh, AnAmfEndingInsideATagKeepsTheObjectsBeforeIt) {
    const std::string box = "<vertices>"
        "<vertex><coordinates><x>0</x><y>0</y><z>0</z></coordinates></vertex>"
        "<vertex><coordinates><x>1</x><y>0</y><z>0</z></coordinates></vertex>"
        "<vertex><coordinates><x>0</x><y>1</y><z>0</z></coordinates></vertex>"
        "<vertex><coordinates><x>0</x><y>0</y><z>1</z></coordinates></vertex></vertices><volume>"
        "<triangle><v1>0</v1><v2>2</v2><v3>1</v3></triangle><triangle><v1>0</v1><v2>1</v2><v3>3</v3></triangle>"
        "<triangle><v1>1</v1><v2>2</v2><v3>3</v3></triangle><triangle><v1>0</v1><v2>3</v2><v3>2</v3></triangle></volume>";
    EXPECT_NEAR(importText("a.amf", "<amf><object id=\"1\"><mesh>" + box + "</mesh></object><object").volume, 1.0 / 6, 1e-9);
}

// -- surface() ---------------------------------------------------------------
// Volumes and warnings are RC1's.

TEST(BcovSurface, CenterAndInvertCountOnlyAsBooleans) {
    const TempFile f("a.dat", "1 2 3\n4 5 6\n");
    // Base 1 below the lowest height, mean height 3.5: 2 x 1 x 3.5.
    for (const char* args : {", center=1", ", invert=1"}) {
        const Ran r = run("surface(" + f.quoted() + args + ");");
        EXPECT_NEAR(r.volume, 7, 1e-9) << args;
        EXPECT_NEAR(r.box3.min.x, 0, 1e-9) << args;
        EXPECT_NEAR(r.box3.max.z, 6, 1e-9) << args;
    }
}

TEST(BcovSurface, WithoutAUsableFileNameItNamesWhatItWasGiven) {
    for (const auto& [args, name] : std::vector<std::pair<std::string, std::string>>{{"", ""}, {"\"\"", ""}, {"5", "5"}}) {
        const Ran r = run("surface(" + args + ");");
        EXPECT_EQ(r.bodies, 0u);
        EXPECT_TRUE(r.logged("The file '" + name + "' couldn't be opened.")) << args << ": " << r.all();
    }
}

TEST(BcovSurface, GridsAreReadAsOpenscadReadsThem) {
    const std::string illegal = "bad lexical cast: source type value could not be interpreted as target";
    struct Case {
        const char* text;
        double volume;  // of the 2x2 grid 1 2 / 3 4: mean height 2.5
        bool warns;
    };
    const std::vector<Case> cases = {
        {"1 2\n3 4", 2.5, false},                    // the last line needs no newline
        {"# hi\n1 2\n\n   \n3 4\n", 2.5, false},     // comments and blank lines
        {"1\n2\n3\n", 0, false},                     // one column
        {"1 2\n3 x\n4 5\n", 0, true},
        {"1 2x\n3 4\n", 0, true},
        {"1 2\n3 1e999\n", 0, true},                 // a number no double holds, too big
        {"1 2\n3 1e-400\n", 0, true},                // or too small
        {"1 2\n3 1e-310\n", 0, true},                // or only as a subnormal,
        {"1 2\n3 0x1p-1074\n", 0, true},             // in hex too, which RC1 does read
        {"1 2\n3 # 4\n", 0, true},                   // a comment starts a line or nothing
        {"1 2\n3 4\n5 x", 0, false},                 // silent in an unterminated last line
    };
    for (const Case& c : cases) {
        const TempFile f("a.dat", c.text);
        const Ran r = run("surface(" + f.quoted() + ");");
        EXPECT_NEAR(r.volume, c.volume, 1e-9) << c.text;
        EXPECT_EQ(r.logged("Illegal value in '" + f.str() + "': " + illegal), c.warns) << c.text << "\n" << r.all();
        EXPECT_EQ(r.log.size(), c.warns ? 1u : 0u) << c.text << "\n" << r.all();
    }
}

TEST(BcovSurface, OnlyAFileNamedAsAnImageIsReadAsOne) {
    // Text all the same, if a bad grid.
    const TempFile f("a.dat", "GIF8 1\n2 3\n");
    EXPECT_TRUE(run("surface(" + f.quoted() + ");").logged("Illegal value in '" + f.str() + "'"));
}

TEST(BcovSurface, ADamagedPngDrawsNothing) {
    const TempFile f("a.png", "\x89PNG\r\n\x1a\ngarbage");
    const Ran r = run("surface(" + f.quoted() + ");");
    EXPECT_EQ(r.bodies, 0u);
    EXPECT_TRUE(r.logged("Can't read PNG image '" + f.str() + "'")) << r.all();
}

namespace {

template <typename T>
void putBE(std::string& out, T v) {
    for (size_t i = sizeof(T); i-- > 0;) out.push_back(static_cast<char>((v >> (8 * i)) & 0xFF));
}

}  // namespace

TEST(BcovSurface, AnImagePastTheImportLimitIsRefused) {
    // 5000 x 4001 pixels, at one bit each and all black.
    const std::vector<uint8_t> raw(4001 * (1 + 5000 / 8), 0);
    const std::vector<uint8_t> z = zlibCompress(raw.data(), raw.size());
    std::string png = "\x89PNG\r\n\x1a\n";
    const auto chunk = [&](const std::string& type, const std::string& data) {
        putBE<uint32_t>(png, static_cast<uint32_t>(data.size()));
        png += type + data + std::string(4, '\0');  // the reader ignores the checksum
    };
    std::string ihdr;
    putBE<uint32_t>(ihdr, 5000);
    putBE<uint32_t>(ihdr, 4001);
    ihdr += std::string("\1\0\0\0\0", 5);
    chunk("IHDR", ihdr);
    chunk("IDAT", std::string(z.begin(), z.end()));
    chunk("IEND", "");
    const TempFile f("big.png", png);
    const Ran r = run("surface(" + f.quoted() + ");");
    EXPECT_EQ(r.bodies, 0u);
    EXPECT_TRUE(r.logged("The file '" + f.str() + "' has more than 20000000 heights.")) << r.all();
}

// -- ZIP ----------------------------------------------------------------------

namespace {

std::string fileText(const fs::path& p) {
    std::ifstream in(p, std::ios::binary);
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

template <typename T>
void pokeLE(std::string& s, size_t at, T v) {
    for (size_t i = 0; i < sizeof(T); ++i) s[at + i] = static_cast<char>((v >> (8 * i)) & 0xFF);
}

std::string zipError(const std::string& bytes) {
    const TempFile f("bad.zip", bytes);
    try {
        readStoredZipEntry(f.path.string(), "a.txt");
    } catch (const std::exception& e) {
        return e.what();
    }
    return "";
}

}  // namespace

TEST(BcovZip, RecordsRunningPastTheEndAreRefused) {
    const TempFile f("a.zip", "");
    writeStoredZip(f.path.string(), {entry("a.txt", "hello")});
    const std::string good = fileText(f.path);
    ASSERT_EQ(good.size(), 113u);  // local entry 40, directory 51, end record 22
    ASSERT_EQ(zipError(good), "");
    constexpr size_t cd = 40, eocd = 91;

    std::string b = good;  // the entry's header would start 10 bytes before the end
    pokeLE<uint32_t>(b, cd + 42, 103);
    EXPECT_NE(zipError(b).find("corrupt local file header for 'a.txt'"), std::string::npos) << zipError(b);

    b = good;  // its name would run past the end
    pokeLE<uint16_t>(b, 26, 60000);
    EXPECT_NE(zipError(b).find("truncated entry 'a.txt'"), std::string::npos) << zipError(b);

    // A ZIP64 locator pointing at its own last bytes: too few left for the record.
    b = good.substr(0, eocd) + std::string(20, '\0') + good.substr(eocd);
    pokeLE<uint32_t>(b, eocd, 0x07064b50u);
    pokeLE<uint64_t>(b, eocd + 8, b.size() - 30);
    pokeLE<uint32_t>(b, b.size() - 22 + 16, 0xFFFFFFFFu);
    EXPECT_NE(zipError(b).find("corrupt ZIP64 end of central directory"), std::string::npos) << zipError(b);
}

TEST(BcovZip, MoreThanDeflateCanExpandToIsAnImpossibleSize) {
    const TempFile f("a.zip", "");
    writeDeflateZip(f.path.string(), {entry("a.txt", std::string(4096, 'x'))});
    std::string b = fileText(f.path);
    ASSERT_EQ(zipError(b), "");
    pokeLE<uint32_t>(b, b.size() - 22 - 51 + 24, 100000000u);  // under 2 GB, far over 1032:1
    EXPECT_NE(zipError(b).find("entry 'a.txt' declares an impossible size"), std::string::npos) << zipError(b);

    b = fileText(f.path);
    pokeLE<uint32_t>(b, b.size() - 22 - 51 + 20, 0x90000000u);  // over the 2 GB the inflater can take
    EXPECT_NE(zipError(b).find("entry 'a.txt' declares an impossible size"), std::string::npos) << zipError(b);
}

// -- font specs ----------------------------------------------------------------

TEST(BcovFontSpec, OddSpecsReadAsFontconfigReadsThem) {
    using V = std::vector<double>;
    using S = std::vector<std::string>;
    EXPECT_FALSE(parseFontSpec("A:weight=80x").valid);
    EXPECT_EQ(parseFontSpec("A::bold").weights, V{200});
    EXPECT_TRUE(parseFontSpec("A:=5").valid);
    // Any spacing of 100 is monospace, whatever comes after it.
    EXPECT_EQ(parseFontSpec("A:spacing=mono:spacing=0").families, (S{"monospace", "A"}));
    // A range is accepted, not matched: the property's own default.
    EXPECT_EQ(parseFontSpec("A:weight=[50 200]").weights, V{80});
    EXPECT_EQ(parseFontSpec("A:width=[50 200]").widths, V{100});
    EXPECT_TRUE(parseFontSpec("A:weight=[50 200]").valid);
    EXPECT_EQ(parseFontSpec("A:fontfeatures=liga;;kern").features, (S{"liga", "kern"}));
}

TEST(BcovFontSpec, WeightAndWidthOutsideTheScaleAreItsEnds) {
    EXPECT_EQ(fontconfigWeight(50), 0);
    EXPECT_EQ(fontconfigWeight(1000), 215);
    EXPECT_EQ(fontconfigWeight(1500), 215);
    EXPECT_EQ(fontconfigWidth(0), 100);
    EXPECT_EQ(fontconfigWidth(9), 200);
    EXPECT_EQ(fontconfigWidth(10), 100);
}

TEST(BcovFontSpec, FamiliarNamesStandForTheirGenericFamily) {
    const auto first = [](const char* name) {
        const std::vector<std::string> v = expandGenericFamily(name);
        return v.empty() ? std::string() : v[0];
    };
    for (const char* n : {"sans", "Helvetica", "Arial"}) EXPECT_EQ(first(n), "Liberation Sans") << n;
    for (const char* n : {"serif", "Times", "Times New Roman"}) EXPECT_EQ(first(n), "Liberation Serif") << n;
    for (const char* n : {"mono", "Courier", "Courier New"}) EXPECT_EQ(first(n), "Liberation Mono") << n;
    EXPECT_EQ(first("Comic Sans MS"), "");
}

TEST(BcovFontSpec, AFamilyWithNoRegularFaceGivesItsFirst) {
    const std::vector<FontFace> faces = {{"/a", 0, "Other", "Regular"}, {"/b", 0, "H", "Book"}, {"/c", 0, "H", "Heavy"}};
    EXPECT_EQ(matchFace(parseFontSpec("H"), faces)->style, "Book");
}

TEST(BcovTextAlign, AnUnknownValueNeedsNoWarningFunction) {
    TextMeasurement m;
    m.hasInk = true;
    m.vertical = true;
    m.left = -3, m.right = 4, m.advanceY = -20;
    using P = std::pair<double, double>;
    EXPECT_EQ(textAlignOffset("middle", "baseline", m, nullptr), P(0, 0));
    EXPECT_EQ(textAlignOffset("center", "center", m, nullptr), P(0, 10));
    m.vertical = false;
    m.ascent = 7;
    EXPECT_EQ(textAlignOffset("middle", "top", m, nullptr), P(0, -7));
}

// -- font files ------------------------------------------------------------------

namespace {

// A TrueType font of 1000 units per em. Glyph 0 is empty, 1 ("A") a 500x700
// box; 2 ("B") is cut short, so it cannot be loaded; 3 ("C") and 4 ("D") are
// contours enclosing nothing, a point and a level line. All advance 600.
// `base` is where the font will start within its file. An empty family or
// style is left out of the name table. `macStyle` is 1 for bold, 2 for italic;
// `weight` is the OS/2 table's, and without one there is no such table.
std::string makeTtf(const std::string& family, const std::string& style, uint32_t base = 0, int macStyle = 0,
                    std::optional<int> weight = {}) {
    const auto glyph = [](const std::vector<std::pair<int, int>>& pts) {
        std::string g;
        const auto s16 = [&](int v) { putBE<uint16_t>(g, static_cast<uint16_t>(v)); };
        int x1 = 0, y1 = 0;
        for (const auto& [x, y] : pts) x1 = std::max(x1, x), y1 = std::max(y1, y);
        for (int v : {1, 0, 0, x1, y1, static_cast<int>(pts.size()) - 1, 0}) s16(v);
        for (size_t i = 0; i < pts.size(); ++i) g += '\1';  // on the curve, 16-bit deltas
        int at = 0;
        for (const auto& [x, y] : pts) s16(x - at), at = x;
        at = 0;
        for (const auto& [x, y] : pts) s16(y - at), at = y;
        while (g.size() % 4) g += '\0';
        return g;
    };
    const std::vector<std::string> glyphs = {"", glyph({{0, 0}, {0, 700}, {500, 700}, {500, 0}}),
                                             std::string("\0\1\0\0\0\0\1\xF4\2\xBC\0\xFF", 12),
                                             glyph({{0, 0}, {0, 0}, {0, 0}}), glyph({{0, 0}, {250, 0}, {500, 0}})};
    std::map<std::string, std::string> t;
    std::string &glyf = t["glyf"], &loca = t["loca"], &hmtx = t["hmtx"];
    putBE<uint32_t>(loca, 0);
    for (const std::string& g : glyphs) {
        glyf += g;
        putBE<uint32_t>(loca, static_cast<uint32_t>(glyf.size()));
        putBE<uint16_t>(hmtx, 600);
        putBE<uint16_t>(hmtx, 0);
    }
    const auto u16s = [](const std::vector<int>& v) {
        std::string s;
        for (int x : v) putBE<uint16_t>(s, static_cast<uint16_t>(x));
        return s;
    };
    const int n = static_cast<int>(glyphs.size());
    //            version  revision  checksum  magic           flags  em   dates                   box              mac ppem dir loca glyf
    t["head"] = u16s({1, 0, 1, 0, 0, 0, 0x5F0F, 0x3CF5, 0, 1000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 500, 700, macStyle, 8, 2, 1, 0});
    t["hhea"] = u16s({1, 0, 800, -200, 0, 600, 0, 0, 500, 1, 0, 0, 0, 0, 0, 0, 0, n});
    t["maxp"] = u16s({1, 0, n, 4, 1, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0, 0});
    if (weight) {
        std::vector<int> os2(39, 0);  // version 0, regular
        os2[2] = *weight, os2[3] = 5;
        t["OS/2"] = u16s(os2);
    }
    // One subtable, Windows Unicode, format 6: 'A' onwards is glyph 1 onwards.
    t["cmap"] = u16s({0, 1, 3, 1, 0, 12, 6, 18, 0, 'A', 4, 1, 2, 3, 4});
    std::string strings;
    std::vector<int> records;
    int count = 0;
    for (const auto& [id, text] : {std::pair{1, family}, std::pair{2, style}}) {
        if (text.empty()) continue;
        ++count;
        for (int v : {3, 1, 0x409, id, static_cast<int>(2 * text.size()), static_cast<int>(strings.size())}) records.push_back(v);
        for (char c : text) strings += std::string(1, '\0') + c;
    }
    t["name"] = u16s({0, count, 6 + 12 * count}) + u16s(records) + strings;

    std::string font = std::string("\0\1\0\0", 4) + u16s({static_cast<int>(t.size()), 0, 0, 0});
    std::string body;
    const size_t start = font.size() + 16 * t.size();
    for (const auto& [tag, data] : t) {
        font += tag;
        putBE<uint32_t>(font, 0);
        putBE<uint32_t>(font, static_cast<uint32_t>(base + start + body.size()));
        putBE<uint32_t>(font, static_cast<uint32_t>(data.size()));
        body += data;
        while (body.size() % 4) body += '\0';
    }
    return font + body;
}

void setEnv(const char* name, const std::string& value) {
#ifdef _WIN32
    _putenv_s(name, value.c_str());
#else
    setenv(name, value.c_str(), 1);
#endif
}

// A folder of fonts OPENSCAD_FONT_PATH names while this lives.
struct FontFolder {
    fs::path dir = tempPath("fonts");
    explicit FontFolder(const std::vector<std::pair<std::string, std::string>>& files) {
        fs::create_directories(dir);
        for (const auto& [name, bytes] : files) std::ofstream(dir / name, std::ios::binary) << bytes;
        setEnv("OPENSCAD_FONT_PATH", dir.string());
    }
    ~FontFolder() {
        setEnv("OPENSCAD_FONT_PATH", "");
        std::error_code ec;
        fs::remove_all(dir, ec);
    }
};

// The styles listFonts() gives for `family`.
std::vector<std::string> stylesOf(const std::string& family) {
    std::vector<std::string> out;
    for (const FontFace& f : FreetypeFontProvider().listFonts())
        if (f.family == family) out.push_back(f.style);
    return out;
}

}  // namespace

TEST(BcovFontFiles, OpenscadFontPathFilesAreFoundByExtension) {
    const FontFolder folder({{"a.ttf", "x"}, {"b.otc", "x"}, {"c.txt", "x"}, {"d.TTC", "x"}});
    fs::create_directory(folder.dir / "folder.ttf");
    std::vector<std::string> found;
    for (const std::string& f : findFontFiles()) {
        const fs::path p = fs::path(f);
        if (p.parent_path() == folder.dir) found.push_back(p.filename().string());
    }
    std::sort(found.begin(), found.end());
    EXPECT_EQ(found, (std::vector<std::string>{"a.ttf", "b.otc", "d.TTC"}));
}

TEST(BcovFontFiles, AFontIsDrawnInItsOwnOutlines) {
    const FontFolder folder({{"box.ttf", makeTtf("Bcov Box", "Regular")}});
    // size 7.2 is 0.01 a unit (size * 100/72 / 1000).
    const Ran r = run("text(\"A\", size=7.2, font=\"Bcov Box\");");
    EXPECT_NEAR(r.area, 35, 1e-6);
    expectBox(r, 0, 0, 5, 7, "A");
}

TEST(BcovFontFiles, AGlyphThatCannotBeLoadedDrawsNothing) {
    const FontFolder folder({{"box.ttf", makeTtf("Bcov Box", "Regular")}});
    const Ran r = run("text(\"BA\", size=7.2, font=\"Bcov Box\");");
    EXPECT_NEAR(r.area, 35, 1e-6);  // the A alone, after B's advance
    expectBox(r, 6, 0, 11, 7, "BA");
    // Its height comes from the glyph, so in a vertical run it takes none.
    const auto metrics = [](const std::string& text, const std::string& what) {
        return run("echo(textmetrics(\"" + text + "\", size=7.2, font=\"Bcov Box\", direction=\"ttb\")." + what + ");").all();
    };
    EXPECT_EQ(metrics("AB", "advance"), metrics("A", "advance"));
    EXPECT_EQ(metrics("AB", "size"), metrics("A", "size"));
    EXPECT_EQ(metrics("B", "size"), "ECHO: [0, 0]\n");
}

TEST(BcovFontFiles, AContourEnclosingNothingHasNoInk) {
    const FontFolder folder({{"box.ttf", makeTtf("Bcov Box", "Regular")}});
    for (const char* text : {"C", "D"}) {
        const Ran r = run(std::string("echo(textmetrics(\"") + text + "\", size=7.2, font=\"Bcov Box\").size);");
        EXPECT_EQ(r.all(), "ECHO: [0, 0]\n") << text;
    }
}

TEST(BcovFontFiles, UnusableFilesAndFacesAreLeftOut) {
    // A collection of two faces, the second pointing at bytes that are no font.
    std::string ttc = "ttcf";
    putBE<uint32_t>(ttc, 0x00010000);
    putBE<uint32_t>(ttc, 2);
    putBE<uint32_t>(ttc, 20);
    putBE<uint32_t>(ttc, 0);
    ttc += makeTtf("Bcov Pair", "Regular", 20);
    const FontFolder folder({{"junk.ttf", "this is no font"},
                             {"pair.ttc", ttc},
                             {"nameless.ttf", makeTtf("", "Bcov Orphan")},
                             {"plain.ttf", makeTtf("Bcov Plain", "")},
                             {"box.ttf", makeTtf("Bcov Box", "Wide")}});
    EXPECT_EQ(stylesOf("Bcov Pair"), std::vector<std::string>{"Regular"});
    EXPECT_EQ(stylesOf("Bcov Box"), std::vector<std::string>{"Wide"});
    EXPECT_EQ(stylesOf("Bcov Plain").size(), 1u);
    for (const FontFace& f : FreetypeFontProvider().listFonts()) {
        EXPECT_FALSE(f.family.empty()) << f.path;
        EXPECT_NE(f.style, "Bcov Orphan");
    }
}

TEST(BcovFontFiles, AFontDeletedSinceTheScanFallsBackToTheDefault) {
    const FontFolder folder({{"box.ttf", makeTtf("Bcov Box", "Regular")}});
    FreetypeFontProvider fonts;
    fonts.listFonts();
    fs::remove(folder.dir / "box.ttf");
    EXPECT_EQ(fonts.metrics(fonts.resolveFont("Bcov Box")).family, "Liberation Sans");
}

TEST(BcovFontFiles, WeightAndSlantComeFromTheFontsTables) {
    // With no OS/2 weight, or a zero one, fontconfig's 200 if bold and 80 if not.
    const FontFolder folder({{"a.ttf", makeTtf("Bcov Face", "A", 0, 1)},
                             {"b.ttf", makeTtf("Bcov Face", "B", 0, 0, 0)},
                             {"c.ttf", makeTtf("Bcov Face", "C", 0, 0, 900)},
                             {"d.ttf", makeTtf("Bcov Face", "D Italic", 0, 2)},
                             {"e.ttf", makeTtf("Bcov Face", "E Oblique", 0, 2)}});
    std::map<std::string, std::pair<double, double>> got;
    for (const FontFace& f : FreetypeFontProvider().listFonts())
        if (f.family == "Bcov Face") got[f.style] = {f.weight, f.slant};
    const std::map<std::string, std::pair<double, double>> want = {
        {"A", {200, 0}}, {"B", {80, 0}}, {"C", {210, 0}}, {"D Italic", {80, 100}}, {"E Oblique", {80, 110}}};
    EXPECT_EQ(got, want);
}

TEST(BcovFontFiles, AStyleInTwoFilesIsListedOnce) {
    const std::string box = makeTtf("Bcov Box", "Regular");
    const FontFolder folder({{"a.ttf", box}, {"b.ttf", box}, {"c.ttf", makeTtf("Bcov Box", "Wide")}});
    EXPECT_EQ(stylesOf("Bcov Box"), (std::vector<std::string>{"Regular", "Wide"}));
}

TEST(BcovFontFiles, AFontWithNoStyleNameHasAnEmptyOne) {
    // Bitstream's PFR is the one outline format FreeType gives no style for: a
    // font of one 600-wide character in a box from (0, 0) to (500, 700).
    std::string pfr = "PFR0";
    const auto u16 = [&](int v) { putBE<uint16_t>(pfr, static_cast<uint16_t>(v)); };
    const auto u24 = [&](int v) { pfr += '\0', u16(v); };
    for (int v : {4, 0x0D0A, 58, 7, 58}) u16(v);
    pfr.resize(58);           // the rest of the header is not used
    u16(1), u16(18), u24(65); // one logical font: its size and place
    pfr.resize(65 + 13);      // its matrix and flags
    const std::string name = "Bcov Pfr";
    u16(64), u24(83);         // its physical font
    u16(0), u16(1000), u16(1000);
    u16(0), u16(0), u16(500), u16(700);
    pfr += '\x80';            // extra items
    u16(600);
    pfr += '\1', pfr += static_cast<char>(name.size()), pfr += '\2', pfr += name;  // the font's id
    u24(0);
    pfr.resize(pfr.size() + 1 + 6);  // no blue values, no stems
    u16(1);
    pfr += "A\1", u16(1);
    pfr.resize(160);

    const FontFolder folder({{"box.ttf", pfr}});
    EXPECT_EQ(stylesOf("Bcov Pfr"), std::vector<std::string>{""});
    FreetypeFontProvider fonts;
    const FontMetrics m = fonts.metrics(fonts.resolveFont("Bcov Pfr"));
    EXPECT_EQ(m.family, "Bcov Pfr");
    EXPECT_EQ(m.style, "");
    EXPECT_EQ(m.unitsPerEm, 1000);
    EXPECT_EQ(m.ascent, 700);
}

TEST(BcovFontFiles, AFontReplacedSinceTheScanIsReadAsItIsNow) {
    const std::string bitmaps = "STARTFONT 2.1\nFONT -b-bcovbits-medium-r-normal--8-80-75-75-c-80-iso10646-1\nSIZE 8 75 75\n"
                                "FONTBOUNDINGBOX 8 1 0 0\nSTARTPROPERTIES 3\nFAMILY_NAME \"bcovbits\"\nFONT_ASCENT 8\n"
                                "FONT_DESCENT 0\nENDPROPERTIES\nCHARS 1\nSTARTCHAR A\nENCODING 65\nSWIDTH 1000 0\nDWIDTH 8 0\n"
                                "BBX 8 1 0 0\nBITMAP\nFF\nENDCHAR\nENDFONT\n";
    const auto familyAfter = [](const std::string& bytes) {
        const FontFolder folder({{"box.ttf", makeTtf("Bcov Box", "Regular")}});
        FreetypeFontProvider fonts;
        fonts.listFonts();
        std::ofstream(folder.dir / "box.ttf", std::ios::binary) << bytes;
        return fonts.metrics(fonts.resolveFont("Bcov Box")).family;
    };
    EXPECT_EQ(familyAfter(makeTtf("Bcov New", "Regular")), "Bcov New");
    EXPECT_EQ(familyAfter(makeTtf("", "Regular")), "");
    // A font of bitmaps has no outlines to draw: the default, and never listed.
    EXPECT_EQ(familyAfter(bitmaps), "Liberation Sans");
    const FontFolder folder({{"bits.ttf", bitmaps}});
    EXPECT_TRUE(stylesOf("bcovbits").empty());
}

TEST(BcovFontFiles, CubicOutlinesAreFollowed) {
    // A bare CFF font whose glyph 1 is one Bezier from (0, 0) to (100, 0)
    // with controls (0, 100) and (100, 100): (50, 75) half way.
    const auto index = [](const std::vector<std::string>& items) {
        std::string s;
        putBE<uint16_t>(s, static_cast<uint16_t>(items.size()));
        s += '\1';
        size_t at = 1;
        s += static_cast<char>(at);
        for (const std::string& i : items) s += static_cast<char>(at += i.size());
        for (const std::string& i : items) s += i;
        return s;
    };
    const auto num = [](int v) { return static_cast<char>(139 + v); };
    const std::string moveTo = {num(0), num(0), 21}, curve = {num(0), num(100), num(100), num(0), num(0), num(-100), 8};
    const std::string endchar(1, 14);
    const auto top = [](uint32_t charStrings) {
        std::string d(1, 29);
        putBE<uint32_t>(d, charStrings);
        return d + std::string(1, 17);  // CharStrings
    };
    std::string font = std::string("\1\0\4\1", 4) + index({"BcovCff"});
    const size_t rest = index({top(0)}).size() + 2 * 2;  // and the empty String and Global Subr INDEXes
    font += index({top(static_cast<uint32_t>(font.size() + rest))}) + std::string(4, '\0');
    font += index({endchar, moveTo + curve + endchar});

    const FontFolder folder({{"curve.otf", font}});
    FreetypeFontProvider fonts;
    const FontHandle h = fonts.resolveFont("BcovCff");
    ASSERT_EQ(fonts.metrics(h).family, "BcovCff");
    const GlyphContours c = fonts.glyphOutline(h, 1, 2);
    ASSERT_EQ(c.size(), 1u);
    ASSERT_GE(c[0].size(), 3u);
    const double want[3][2] = {{0, 0}, {50, 75}, {100, 0}};
    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(c[0][i][0], want[i][0], 1e-9) << i;
        EXPECT_NEAR(c[0][i][1], want[i][1], 1e-9) << i;
    }
}

TEST(BcovFontFiles, AMalformedFeatureIsSkipped) {
    const auto width = [](const std::string& font) {
        return run("echo(textmetrics(\"AVAV\", font=\"" + font + "\").advance.x);").all();
    };
    const std::string off = width("Liberation Sans:fontfeatures=-kern");
    EXPECT_NE(off, width("Liberation Sans"));  // the pairs are kerned by default
    EXPECT_EQ(width("Liberation Sans:fontfeatures=kern=x;-kern"), off);
    EXPECT_EQ(width("Liberation Sans:fontfeatures=kern=x"), width("Liberation Sans"));
}

TEST(BcovFontFiles, AnEmptyHomeNamesNoFontFolder) {
    // Joined to "", the user's font folders would be looked for where the program runs.
    const TempFile dir("home", "");
    fs::remove(dir.path);
    fs::create_directories(dir.path / "Library" / "Fonts");
    fs::create_directories(dir.path / ".fonts");
    const fs::path cwd = fs::current_path();
    const char* old = std::getenv("HOME");
    const std::string home = old ? old : "";
    fs::current_path(dir.path);
    setEnv("HOME", "");
    const std::vector<std::string> dirs = systemFontDirs();
    setEnv("HOME", home);
    fs::current_path(cwd);
    for (const std::string& d : dirs) EXPECT_TRUE(fs::path(d).is_absolute()) << d;
}

// -- CLI ---------------------------------------------------------------------------

namespace {

struct CliRun {
    int status;
    std::string out, err;
};

CliRun cli(const std::vector<std::string>& args, const std::string& input = "") {
    std::istringstream in(input);
    std::ostringstream out, err;
    const int status = runCli(args, in, out, err);
    return {status, out.str(), err.str()};
}

}  // namespace

TEST(BcovCli, AnOptionWithoutItsValueIsNotTakenAsOne) {
    for (const char* opt : {"-o", "--format", "--profile", "--profile-format", "--profile-sort", "--profile-min-self",
                            "--profile-min-calls"}) {
        const CliRun r = cli({opt});
        EXPECT_EQ(r.status, 1) << opt;
        EXPECT_EQ(r.err.rfind("usage: ", 0), 0u) << opt << ": " << r.err;
    }
}

TEST(BcovCli, OnlyTheFirstPlainArgumentIsTheInput) {
    const TempFile src("a.scad", "cube(1);"), out("a.stl", "");
    const CliRun r = cli({src.path.string(), "no_such_file.scad", "-o", out.path.string()});
    EXPECT_EQ(r.status, 0) << r.err;
    EXPECT_EQ(r.out, "Exported to " + out.path.string() + "\n");
}

TEST(BcovCli, TheDebuggerReadsFromCinWhenItsOutputIsCaptured) {
    const TempFile src("a.scad", "cube(1);"), out("a.stl", "");
    fs::remove(out.path);
    std::istringstream typed("quit\n");
    std::streambuf* old = std::cin.rdbuf(typed.rdbuf());
    std::ostringstream stdout_, stderr_;
    const int status = runCli({src.path.string(), "-o", out.path.string(), "--debug"}, std::cin, stdout_, stderr_);
    std::cin.rdbuf(old);
    EXPECT_EQ(status, 0) << stderr_.str();
    EXPECT_FALSE(stdout_.str().empty());          // the prompt went to the stream given
    EXPECT_FALSE(fs::exists(out.path));           // quit before anything ran
}

TEST(BcovCli, InfoShowsEveryParameterWithItsDefault) {
    const TempFile src("a.scad", "function area(w, h=2) = w * h;\nmodule plate(w, h, t=1) cube([w, h, t]);\n");
    const CliRun r = cli({src.path.string(), "-o", tempPath("a.stl").string(), "--debug"}, "info functions\ninfo modules\nquit\n");
    EXPECT_EQ(r.status, 0) << r.err;
    EXPECT_NE(r.out.find("area(w, h=2) at "), std::string::npos) << r.out;
    EXPECT_NE(r.out.find("plate(w, h, t=1) at "), std::string::npos) << r.out;
}

namespace {

// The rows of functions in a profile of a.scad, holding `code`, as name@line, with "lib" before the line for b.scad's.
std::vector<std::string> functionRows(const std::string& code, const std::string& sort) {
    const TempFile src("a.scad", code), out("a.stl", ""), report("a.csv", "");
    const CliRun r = cli({src.path.string(), "-o", out.path.string(), "--profile", report.path.string(),
                          "--profile-format", "csv", "--profile-sort", sort});
    EXPECT_EQ(r.status, 0) << r.err;
    std::vector<std::string> v;
    std::ifstream in(report.path);
    for (std::string l; std::getline(in, l);) {
        if (l.rfind("function,", 0) != 0) continue;
        std::vector<std::string> cell;
        std::istringstream ls(l);
        for (std::string c; std::getline(ls, c, ',');) cell.push_back(c);
        v.push_back(cell[1] + (cell[3].find("b.scad") != std::string::npos ? "@lib" : "@") + cell[4]);
    }
    return v;
}

using Rows = std::vector<std::string>;

}  // namespace

TEST(BcovCli, ProfileRowsThatTieAreOrderedByPlace) {
    // Every site here is called once. By count they go by file, line and
    // column, not by name; by name, two calls of `same` go by file and line.
    const TempFile lib("b.scad", "function same(x) = x;\nfunction inner(x) = same(x);\n");
    const std::string code = "use <" + lib.path.filename().generic_string() + ">\n"
                             "function zz(x) = x;\nfunction yy(x) = x;\n"
                             "a = zz(1) + yy(2);\nb = inner(3);\nc = same(4);\nd = same(5);\ncube(a + b + c + d);\n";
    EXPECT_EQ(functionRows(code, "calls"), (Rows{"zz@4", "yy@4", "inner@5", "same@6", "same@7", "same@lib2"}));
    EXPECT_EQ(functionRows(code, "name"), (Rows{"inner@5", "same@6", "same@7", "same@lib2", "yy@4", "zz@4"}));
}

TEST(BcovCli, ProfileTimesThatTieAreOrderedByPlace) {
    // A function called in tail position runs in its caller's time, so zz's and
    // yy's own is exactly 0.
    const std::string code = "function xx(x) = zz(x);\nfunction zz(x) = yy(x);\nfunction yy(x) = x;\ncube(xx(1));\n";
    for (const char* sort : {"self", "cumulative"}) EXPECT_EQ(functionRows(code, sort), (Rows{"xx@4", "zz@1", "yy@2"})) << sort;
}

TEST(BcovCli, ProfileRowsAtOnePlaceAreOrderedByName) {
    // Both calls of make(1)(2) start where it does.
    const std::string code = "function make(a) = function(b) a + b;\ncube(make(1)(2));\n";
    EXPECT_EQ(functionRows(code, "calls"), (Rows{"<function literal>@2", "make@2"}));
}

#ifndef _WIN32
TEST(BcovCli, TheDebuggerAtATerminalRecallsEarlierCommands) {
    // The program's own input and output become one end of a pseudo-terminal, and a thread types at the other.
    const TempFile src("a.scad", "cube(1);\ncube(2);\n"), out("a.stl", "");
    fs::remove(out.path);
    const int far = posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(far, 0);
    ASSERT_EQ(grantpt(far), 0);
    ASSERT_EQ(unlockpt(far), 0);
    const int near = open(ptsname(far), O_RDWR | O_NOCTTY);
    ASSERT_GE(near, 0);
    winsize size{};
    size.ws_row = 24, size.ws_col = 80;
    ASSERT_EQ(ioctl(near, TIOCSWINSZ, &size), 0);

    std::string seen;
    std::thread typist([&] {
        size_t from = 0;
        const auto read = [&] {
            pollfd p{far, POLLIN, 0};
            char buf[512];
            const ssize_t n = poll(&p, 1, 10000) > 0 ? ::read(far, buf, sizeof buf) : -1;
            if (n > 0) seen.append(buf, static_cast<size_t>(n));
            return n > 0;
        };
        const auto answer = [&](const std::string& prompt, const std::string& keys) {
            size_t at;
            while ((at = seen.find(prompt, from)) == std::string::npos)
                if (!read()) return;
            from = at + prompt.size();
            EXPECT_EQ(write(far, keys.data(), keys.size()), static_cast<ssize_t>(keys.size()));
        };
        const std::string prompt = "(scad-dbg) ";
        answer(prompt, "break 2\r");
        answer("Breakpoint set at", "");
        answer(prompt, "\x1b[A\r");  // the up arrow
        answer("Breakpoint set at", "");
        answer(prompt, "quit\r");
        while (read()) {
        }
        close(far);  // had an answer not come, this ends the input
    });

    const char* old = std::getenv("TERM");
    const std::string term = old ? old : "";
    setEnv("TERM", "xterm");
    std::cout.flush();
    const int in0 = dup(0), out1 = dup(1);
    dup2(near, 0);
    dup2(near, 1);
    close(near);
    std::cout << std::unitbuf;
    std::ostringstream err;
    const int status = runCli({src.path.string(), "-o", out.path.string(), "--debug"}, std::cin, std::cout, err);
    std::cout << std::nounitbuf;
    dup2(in0, 0);
    dup2(out1, 1);
    close(in0);
    close(out1);
    setEnv("TERM", term);
    typist.join();

    EXPECT_EQ(status, 0) << err.str();
    const size_t first = seen.find("Breakpoint set at");
    ASSERT_NE(first, std::string::npos) << seen;
    EXPECT_NE(seen.find("Breakpoint set at", first + 1), std::string::npos) << seen;
    EXPECT_FALSE(fs::exists(out.path));
}
#endif
