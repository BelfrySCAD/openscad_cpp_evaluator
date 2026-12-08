// Branch-coverage tests (group A) for the DXF importer, kept apart from
// test_dxf_svg_import.cpp. Imports through the evaluator, as a script would.
#include "test_helpers.hpp"

#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <manifold/cross_section.h>
#include <sstream>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

std::string dxfFile(const std::string& entities, const std::string& blocks = "") {
    return "0\nSECTION\n2\nBLOCKS\n" + blocks + "0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" + entities +
           "0\nENDSEC\n0\nEOF\n";
}

std::string lineEnt(double x1, double y1, double x2, double y2) {
    std::ostringstream s;
    s << "0\nLINE\n8\n0\n10\n" << x1 << "\n20\n" << y1 << "\n11\n" << x2 << "\n21\n" << y2 << "\n";
    return s.str();
}

struct DxfRun {
    manifold::CrossSection section;
};

DxfRun importDxf(const std::string& dxf) {
    const auto path = tempPath("case.dxf");
    std::ofstream(path, std::ios::binary) << dxf;
    DxfRun run;
    Evaluated e = evalSrc("import(\"" + path.generic_string() + "\");", [](const std::string&) {});
    if (!e.bodies.empty() && e.bodies[0].section) run.section = *e.bodies[0].section;
    std::filesystem::remove(path);
    return run;
}

}  // namespace

// An ARC from 270 to 90 degrees and an ELLIPSE from pi to 0 both wrap
// through zero, counter-clockwise. Bounds are OpenSCAD 2026.11-RC1's for
// the same files.
TEST(DxfImport, ArcsAndEllipsesEndingBeforeTheyStartWrapAround) {
    const manifold::Rect arc =
        importDxf(dxfFile("0\nARC\n8\n0\n10\n0\n20\n0\n40\n100\n50\n270\n51\n90\n")).section.Bounds();
    EXPECT_NEAR(arc.min.x, 0.0, 1e-3);
    EXPECT_NEAR(arc.max.x, 99.4521, 1e-3);
    EXPECT_NEAR(arc.min.y, -100.0, 1e-3);
    EXPECT_NEAR(arc.max.y, 100.0, 1e-3);
    const manifold::Rect ell =
        importDxf(dxfFile("0\nELLIPSE\n8\n0\n10\n0\n20\n0\n11\n10\n21\n0\n40\n0.5\n41\n3.141592653589793\n42\n0\n"))
            .section.Bounds();
    EXPECT_NEAR(ell.min.x, -10.0, 1e-3);
    EXPECT_NEAR(ell.max.x, 10.0, 1e-3);
    EXPECT_NEAR(ell.min.y, -4.97266, 1e-3);
    EXPECT_NEAR(ell.max.y, 0.0, 1e-3);
}

// An INSERT of a block nobody defined draws nothing, and a block that
// inserts itself stops expanding rather than recursing forever; neither
// disturbs the triangle beside it (OpenSCAD 2026.11-RC1 agrees for the
// missing block). A blank group-code line is skipped.
TEST(DxfImport, MissingAndSelfInsertingBlocksDrawNothing) {
    const std::string tri = lineEnt(0, 0, 10, 0) + lineEnt(10, 0, 10, 10) + "\n\n" + lineEnt(10, 10, 0, 0);
    const std::string self = "0\nBLOCK\n8\n0\n2\nloop\n70\n0\n10\n0\n20\n0\n0\nINSERT\n8\n0\n2\nloop\n10\n0\n20\n0\n0\nENDBLK\n";
    const DxfRun r = importDxf(dxfFile(tri + "0\nINSERT\n8\n0\n2\nnone\n10\n0\n20\n0\n"
                                             "0\nINSERT\n8\n0\n2\nloop\n10\n0\n20\n0\n",
                                       self));
    EXPECT_NEAR(r.section.Area(), 50.0, 1e-9);
}

// A group code that is not a number ends the file there; OpenSCAD 2026.11-RC1
// draws the same triangle alone (and also warns "Illegal ID", which this
// importer does not).
TEST(DxfImport, ANonNumericGroupCodeEndsTheFile) {
    const std::string tri = lineEnt(0, 0, 10, 0) + lineEnt(10, 0, 10, 10) + lineEnt(10, 10, 0, 0);
    const std::string square = lineEnt(20, 0, 30, 0) + lineEnt(30, 0, 30, 10) + lineEnt(30, 10, 20, 10) +
                               lineEnt(20, 10, 20, 0);
    EXPECT_NEAR(importDxf(dxfFile(tri + "0\nPOINT\nxyz\nnope\n" + square)).section.Area(), 50.0, 1e-9);
}
