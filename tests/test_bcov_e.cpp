// Branch coverage: the export writers and their object split, mesh checks and repair, the
// geometry cache, and the rare paths of the CSG tree's resolve and generate passes.
#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_evaluator/manifold_cache.hpp"
#include "openscad_cpp_evaluator/mesh_check.hpp"

#include "test_helpers.hpp"

#include <algorithm>
#include <clocale>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <limits>
#include <map>
#include <sstream>
#include <stb_image.h>

using namespace oscadeval;
using namespace oscadeval::test;
namespace fs = std::filesystem;

namespace {

using Color = std::array<float, 4>;
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr Color kRed{1, 0, 0, 1}, kBlue{0, 0, 1, 1};

std::string slurp(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

// The same with "\n" line ends: text formats get Windows' own there.
std::string text(std::string s) {
    std::erase(s, '\r');
    return s;
}

// What `write` puts in a file with that extension.
template <typename Write>
std::string written(const std::string& ext, Write write) {
    const fs::path path = tempPath("out" + ext);
    write(path.string());
    const std::string text = slurp(path);
    fs::remove(path);
    return text;
}

std::string exported(const std::string& ext, const std::vector<ColoredBody>& bodies,
                     std::vector<std::string>* warnings = nullptr, const ExportOptions& opts = {}) {
    return written(ext, [&](const std::string& path) {
        std::vector<std::string> w = exportModel(path, bodies, opts);
        if (warnings) *warnings = std::move(w);
    });
}

template <typename F>
std::string thrown(F f) {
    try {
        f();
    } catch (const std::exception& e) {
        return e.what();
    }
    return "<nothing thrown>";
}

size_t count(const std::string& text, const std::string& what) {
    size_t n = 0;
    for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + what.size())) ++n;
    return n;
}

ColoredBody solid(manifold::Manifold m, std::optional<Color> color = std::nullopt) {
    ColoredBody b;
    b.body = std::move(m);
    b.color = color;
    return b;
}

ColoredBody flat(manifold::CrossSection s) {
    ColoredBody b;
    b.section = std::move(s);
    return b;
}

manifold::Manifold box(double x, double y, double z, double sx, double sy, double sz) {
    return manifold::Manifold::Cube({sx, sy, sz}).Translate({x, y, z});
}

// Triangles no Manifold could be built from, as an open polyhedron() leaves them.
ColoredBody loose(std::vector<float> verts, std::vector<uint32_t> tris) {
    ColoredBody b;
    b.body = manifold::Manifold();
    manifold::MeshGL m;
    m.numProp = 3;
    m.vertProperties = std::move(verts);
    m.triVerts = std::move(tris);
    b.rawMesh = std::move(m);
    return b;
}

ColoredBody oneTriangle() { return loose({0, 0, 0, 1, 0, 0, 0, 1, 0}, {0, 1, 2}); }

ExportObject object(std::vector<float> verts, std::vector<uint32_t> tris) {
    ExportObject o;
    o.verts = std::move(verts);
    o.tris = std::move(tris);
    return o;
}

// The bodies a host hands to export: 2D shapes already thickened for display.
std::vector<ColoredBody> hostBodies(const std::string& code) { return toRenderableBodies(evalSrc(code).bodies); }

// Binary STL: each triangle's normal and corners.
std::vector<std::array<float, 12>> stlTriangles(const std::string& stl) {
    uint32_t n = 0;
    std::memcpy(&n, stl.data() + 80, 4);
    std::vector<std::array<float, 12>> out(n);
    for (uint32_t i = 0; i < n; ++i) std::memcpy(out[i].data(), stl.data() + 84 + 50 * i, 48);
    return out;
}

double stlVolume(const std::string& stl) {
    double v = 0;
    for (const auto& t : stlTriangles(stl)) {
        const manifold::vec3 a(t[3], t[4], t[5]), b(t[6], t[7], t[8]), c(t[9], t[10], t[11]);
        v += manifold::la::dot(a, manifold::la::cross(b, c)) / 6;
    }
    return v;
}

// A PDF's page content, inflated when it was compressed.
std::string pdfStream(const std::string& pdf) {
    const size_t start = pdf.find("stream\n") + 7;
    const std::string raw = pdf.substr(start, pdf.find("\nendstream", start) - start);
    if (pdf.find("/FlateDecode") == std::string::npos) return raw;
    int n = 0;
    char* text = stbi_zlib_decode_malloc(raw.data(), static_cast<int>(raw.size()), &n);
    if (!text) return "<not a zlib stream>";
    std::string out(text, text + n);
    free(text);
    return out;
}

manifold::MeshGL64 mesh64(std::vector<double> verts, std::vector<uint64_t> tris) {
    manifold::MeshGL64 m;
    m.numProp = 3;
    m.vertProperties = std::move(verts);
    m.triVerts = std::move(tris);
    return m;
}

} // namespace

// -- colored_body ---------------------------------------------------------

TEST(BcovColoredBody, OnlyFourNumbersAreAColour) {
    const auto list = [](std::vector<Value> items) { return Value{makeList(std::move(items))}; };
    EXPECT_EQ(valueToColor(list({Value{1.0}, Value{0.5}, Value{0.25}, Value{1.0}})), (Color{1, 0.5f, 0.25f, 1}));
    EXPECT_EQ(valueToColor(list({Value{1.0}, Value{0.5}, Value{0.25}})), std::nullopt);
    EXPECT_EQ(valueToColor(list({Value{1.0}, Value{true}, Value{0.25}, Value{1.0}})), std::nullopt);
    EXPECT_EQ(valueToColor(Value{1.0}), std::nullopt);
    EXPECT_EQ(valueToColor(Value{ListPtr{}}), std::nullopt);
}

TEST(BcovColoredBody, ABodyWithNoSolidIsEmptyAndValid) {
    ColoredBody none;
    EXPECT_TRUE(bodyIsEmpty(none));
    EXPECT_EQ(bodyStatus(none), manifold::Manifold::Error::NoError);
    ColoredBody cube = solid(box(0, 0, 0, 1, 1, 1));
    EXPECT_FALSE(bodyIsEmpty(cube));
}

TEST(BcovColoredBody, AUnionsEmptinessFollowsFromItsKnownOperands) {
    const auto unionOf = [](std::vector<std::optional<bool>> known) {
        std::vector<ColoredBody> bodies;
        for (const auto& k : known) {
            bodies.emplace_back();
            bodies.back().knownEmpty = k;
        }
        return unionEmptyOf(bodies, [](const ColoredBody& b) -> const ColoredBody& { return b; });
    };
    EXPECT_EQ(unionOf({true, true}), true);
    EXPECT_EQ(unionOf({true, false}), false);
    EXPECT_EQ(unionOf({std::nullopt, false}), false);       // one solid settles it
    EXPECT_EQ(unionOf({true, std::nullopt}), std::nullopt); // the unknown one could be either
}

TEST(BcovColoredBody, A2dShapeWithNoIdStillGetsItsSlab) {
    ColoredBody square = flat(manifold::CrossSection::Square({4, 3}));
    ColoredBody empty = flat(manifold::CrossSection());
    empty.sectionId = manifold::Manifold::ReserveIDs(1);
    const std::vector<ColoredBody> out = toRenderableBodies({square, empty, ColoredBody{}}, 2.0);
    ASSERT_EQ(out.size(), 3u);
    EXPECT_NEAR(out[0].body->Volume(), 24, 1e-9);
    EXPECT_TRUE(out[0].flatPreview);
    EXPECT_TRUE(out[1].flatPreview);
    EXPECT_TRUE(out[1].body->IsEmpty());
    EXPECT_FALSE(out[2].flatPreview);
    EXPECT_FALSE(out[2].body.has_value());
}

TEST(BcovUnionWelded, InvalidAndEmptyPartsAreSkipped) {
    const manifold::Manifold cube = box(0, 0, 0, 2, 2, 2);
    const manifold::Manifold invalid = cube.Scale({std::nan(""), 1, 1});
    ASSERT_NE(invalid.Status(), manifold::Manifold::Error::NoError);
    EXPECT_NEAR(unionWelded({invalid, cube, manifold::Manifold()}).Volume(), 8, 1e-9);
    const manifold::Manifold nothing = unionWelded({invalid, manifold::Manifold()});
    EXPECT_TRUE(nothing.IsEmpty());
    EXPECT_EQ(nothing.Status(), manifold::Manifold::Error::NoError);
}

TEST(BcovUnionWelded, PartsWithVertexNormalsStillWeld) {
    // CalculateNormals keeps each corner once per face, merged by index only.
    const manifold::Manifold a = box(0, 0, 0, 1, 1, 1).CalculateNormals(0);
    const manifold::Manifold b = box(1, 0, 0, 1, 1, 1).CalculateNormals(0);
    ASSERT_FALSE(a.GetMeshGL64().mergeFromVert.empty());
    const manifold::Manifold both = unionWelded({a, b});
    EXPECT_NEAR(both.Volume(), 2, 1e-6);
    EXPECT_NEAR(both.SurfaceArea(), 10, 1e-6);   // a 2x1x1 box: no wall inside
}

TEST(BcovUnionWelded, ASmallPartOnABigTiltedFaceLeavesNoWall) {
    // The tilt is far below the contact reach over the small face, and far
    // above it over the big one, so only the big plane sees the contact.
    const manifold::Manifold small = box(0, 0, 0, 1, 1, 1);
    const manifold::Manifold big = box(-50, -50, -100, 100, 100, 100).Rotate(0, 5e-8 * 180 / 3.14159265358979, 0);
    const manifold::Manifold both = unionWelded({small, big});
    EXPECT_NEAR(both.Volume(), 1e6 + 1, 1e-3);
    EXPECT_NEAR(both.SurfaceArea(), 60000 + 4, 1e-3);   // the 1x1 contact is on neither side
}

TEST(BcovUnionWelded, AZeroAreaFaceOnTheContactDoesNoHarm) {
    // A corner tetrahedron with a vertex half way up its edge on the z axis,
    // joined in by a face of no area, against the unit cube beside it.
    // Moved onto the edge afterwards: Manifold turns such a face away itself
    // when it is given one.
    const manifold::Manifold tetra =
        manifold::Manifold(mesh64({0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, -0.2, -0.2, 0.5},
                                  {0, 2, 1, 0, 1, 4, 4, 1, 3, 1, 2, 3, 0, 3, 2, 0, 4, 3}))
            .Warp([](manifold::vec3& p) { if (p.z == 0.5) p = {0, 0, 0.5}; });
    ASSERT_NE(checkMesh(tetra.GetMeshGL64()).degenerateFaces, 0u);
    const manifold::Manifold cube = box(-1, 0, 0, 1, 1, 1);
    for (const manifold::Manifold& both : {unionWelded({tetra, cube}), unionWelded({cube, tetra})}) {
        EXPECT_NEAR(both.Volume(), 1 + 1.0 / 6, 1e-6);
        // Each loses the half square they share: 6 - 1/2, and 3/2 + sqrt(3)/2 - 1/2.
        EXPECT_NEAR(both.SurfaceArea(), 6.5 + std::sqrt(3) / 2, 1e-6);
    }
}

// A square of half-diagonal `r` that is `thickness` deep at its middle and nothing at its
// edge, where its upper and lower faces cancel out.
static manifold::Manifold lens(double x, double y, double z, double r, double thickness) {
    return manifold::Manifold(mesh64({x + r, y, z, x, y + r, z, x - r, y, z, x, y - r, z, x, y, z + 1, x, y, z - 1},
                                     {0, 1, 4, 1, 2, 4, 2, 3, 4, 3, 0, 4, 1, 0, 5, 2, 1, 5, 3, 2, 5, 0, 3, 5}))
        .Warp([=](manifold::vec3& p) { p.z = z + (p.z - z) * thickness / 2; });
}

TEST(BcovUnionWelded, ASheetWithNoThicknessLeavesASolidAsItWas) {
    const manifold::Manifold cube = box(-1, -1, -2, 2, 2, 2);
    ASSERT_FALSE(lens(0, 0, 0, 0.5, 0).IsEmpty());
    for (const manifold::Manifold& both : {unionWelded({cube, lens(0, 0, 0, 0.5, 0)}), unionWelded({lens(0, 0, 0, 0.5, 0), cube})}) {
        EXPECT_EQ(both.Status(), manifold::Manifold::Error::NoError);
        EXPECT_NEAR(both.Volume(), 8, 1e-9);
        EXPECT_NEAR(both.SurfaceArea(), 24, 1e-9);
    }
}

TEST(BcovUnionWelded, SheetsInOnePlaneAreStillNothing) {
    // The whole model has no height to divide into cells.
    const manifold::Manifold both = unionWelded({lens(0, 0, 3, 1, 0), lens(0.5, 0, 3, 1, 0)});
    EXPECT_EQ(both.Status(), manifold::Manifold::Error::NoError);
    EXPECT_EQ(both.Volume(), 0);
}

// -- export ---------------------------------------------------------------

TEST(BcovExportStl, WriteStlSkipsBodiesWithNoSolid) {
    const std::vector<ColoredBody> bodies{flat(manifold::CrossSection::Square({9, 9})), solid(manifold::Manifold()),
                                          solid(box(0, 0, 0, 2, 2, 2))};
    EXPECT_NEAR(stlVolume(written(".stl", [&](const std::string& p) { writeStl(p, bodies); })), 8, 1e-6);
    EXPECT_EQ(thrown([&] { writeStl(tempPath("none.stl").string(), {bodies[0], bodies[1]}); }), "No geometry to export");
}

TEST(BcovExportStl, AZeroAreaFaceKeepsAZeroNormalWhenSliversAreKept) {
    // The second triangle's corners are in line.
    const std::vector<ColoredBody> bodies{
        loose({0, 0, 0, 1, 0, 0, 0, 1, 0, 2, 0, 0}, {0, 1, 2, 0, 1, 3})};
    ExportOptions keep;
    keep.stripSlivers = false;
    const auto tris = stlTriangles(exported(".stl", bodies, nullptr, keep));
    ASSERT_EQ(tris.size(), 2u);
    EXPECT_EQ((std::array<float, 3>{tris[0][0], tris[0][1], tris[0][2]}), (std::array<float, 3>{0, 0, 1}));
    EXPECT_EQ((std::array<float, 3>{tris[1][0], tris[1][1], tris[1][2]}), (std::array<float, 3>{0, 0, 0}));
}

TEST(BcovExportObj, APathWithNoExtensionGetsMtlAppended) {
    const fs::path path = fs::temp_directory_path() / "oscad_eval_bcov_obj_no_extension";
    writeObj(path.string(), splitBodiesForExport({solid(box(0, 0, 0, 1, 1, 1), kRed)}));
    const std::string obj = text(slurp(path)), mtl = text(slurp(path.string() + ".mtl"));
    fs::remove(path);
    fs::remove(path.string() + ".mtl");
    EXPECT_EQ(obj.substr(0, obj.find('\n')), "mtllib oscad_eval_bcov_obj_no_extension.mtl");
    EXPECT_EQ(mtl, "newmtl color_1\nKd 1 0 0\n\n");
}

TEST(BcovExportObj, AMtlThatCannotBeWrittenIsAnError) {
    const fs::path obj = tempPath("m.obj"), mtl = tempPath("m.mtl");
    fs::create_directory(mtl);   // a directory where the file should go
    const std::string error =
        thrown([&] { writeObj(obj.string(), splitBodiesForExport({solid(box(0, 0, 0, 1, 1, 1))})); });
    fs::remove(obj);
    fs::remove(mtl);
    EXPECT_EQ(error, "Could not open '" + mtl.string() + "' for writing");
}

TEST(BcovExportDimension, TheFirstBodyDrawnDecides) {
    const ColoredBody square = flat(manifold::CrossSection::Square({1, 1})), noSquare = flat(manifold::CrossSection());
    const ColoredBody cube = solid(box(0, 0, 0, 1, 1, 1)), noCube = solid(manifold::Manifold());
    const ColoredBody noSlab = toRenderableBodies({noSquare})[0];
    ASSERT_TRUE(noSlab.flatPreview);
    ColoredBody ghost = cube;
    ghost.role = BodyRole::HighlightGhost;
    const struct { std::vector<ColoredBody> bodies; int dim; } cases[] = {
        {{cube, square}, 3},          {{square, cube}, 2},           {{ghost, square}, 2}, {{noSquare, square}, 2},
        {{oneTriangle(), square}, 3}, {{ColoredBody{}, square}, 2}, {{noSlab, square}, 2}, {{noSquare, noSlab, noCube, loose({}, {})}, 0},
    };
    for (size_t i = 0; i < std::size(cases); ++i) EXPECT_EQ(topLevelDimension(cases[i].bodies), cases[i].dim) << i;
}

TEST(BcovExportDimension, MixingIsSaidOnceAndEachDroppedObjectNamed) {
    const ColoredBody square = flat(manifold::CrossSection::Square({1, 1})), noSquare = flat(manifold::CrossSection());
    const ColoredBody cube = solid(box(0, 0, 0, 1, 1, 1)), noCube = solid(manifold::Manifold());
    const std::string mixing = "Mixing 2D and 3D objects is not supported";
    using Lines = std::vector<std::string>;
    EXPECT_EQ(mixedDimensionWarnings({noSquare, noCube}), Lines{});
    EXPECT_EQ(mixedDimensionWarnings({cube, noSquare, toRenderableBodies({noSquare})[0], ColoredBody{}, cube}), Lines{});
    EXPECT_EQ(mixedDimensionWarnings({cube, square, noCube, square}),
              (Lines{mixing, "Ignoring 2D child object for 3D operation", "Ignoring 2D child object for 3D operation"}));
    EXPECT_EQ(mixedDimensionWarnings({square, noCube, loose({}, {}), oneTriangle()}),
              (Lines{mixing, "Ignoring 3D child object for 2D operation"}));
}

TEST(BcovExportSplit, OpenShellsAreWrittenWithTheirColoursAndEmptyOnesAreNot) {
    ColoredBody painted = oneTriangle();
    painted.triColors = std::vector<Color>{kThemeBodyColor};
    const std::vector<ColoredBody> bodies{ColoredBody{}, loose({}, {}), painted, solid(manifold::Manifold())};
    std::vector<int> open;
    const std::vector<ExportObject> out = splitBodiesForExport(bodies, &open);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].tris, (std::vector<uint32_t>{0, 1, 2}));
    // The theme's stand-in is written as the colour it stands for.
    EXPECT_EQ(out[0].triColors, std::vector<Color>{kDefaultGeometryColor});
    EXPECT_EQ(open, std::vector<int>{3});
    EXPECT_EQ(splitBodiesForExport(bodies).size(), 1u);   // the caller need not ask which
}

TEST(BcovExportSplit, ANumPropOfZeroMeansBarePositions) {
    ColoredBody b = oneTriangle();
    b.rawMesh->numProp = 0;
    const std::vector<ExportObject> out = splitBodiesForExport({b});
    ASSERT_EQ(out.size(), 1u);
    EXPECT_EQ(out[0].verts, b.rawMesh->vertProperties);
    EXPECT_EQ(text(exported(".off", {b})), "OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n");
}

TEST(BcovExportSplit, InterleavedPartsOfTheSameNameAreGathered) {
    // Each part is two bodies, one of them in two colours, so each is one object.
    const std::vector<ExportObject> out = splitBodiesForExport(
        evalSrc("module two(x) translate([x,0,0]) union() { color(\"red\") cube(1); color(\"blue\") translate([1,0,0]) cube(1); }"
                "export_as(\"a\") two(0); export_as(\"b\") two(10); export_as(\"a\") two(3); export_as(\"b\") two(13);")
            .bodies);
    ASSERT_EQ(out.size(), 2u);
    EXPECT_EQ(out[0].name, "a");
    EXPECT_EQ(out[1].name, "b");
    for (const ExportObject& o : out) EXPECT_EQ(o.triColors.size(), o.tris.size() / 3);
}

TEST(BcovExportSplit, APartWhoseSurfaceIsAllOneColourIsOneColour) {
    // The two-tone piece is buried in the red block, so no blue is left to see.
    const std::vector<ExportObject> out = splitBodiesForExport(
        evalSrc("export_as(\"p\") { union() { color(\"lime\") cube(1); color(\"blue\") translate([1,0,0]) cube(1); }"
                " color(\"red\") translate([-1,-1,-1]) cube(5); }")
            .bodies);
    ASSERT_EQ(out.size(), 1u);
    EXPECT_TRUE(out[0].triColors.empty());
    EXPECT_EQ(out[0].color, kRed);
}

TEST(BcovExportSplit, ASheetWithNoThicknessIsNotAnObject) {
    const std::vector<ColoredBody> bodies{solid(box(0, 0, 0, 10, 10, 10)), solid(box(20, 0, 0, 10, 10, 1e-8))};
    const std::vector<ExportObject> split = splitBodiesForExport(bodies, nullptr, /*splitComponents=*/true);
    ASSERT_EQ(split.size(), 1u);
    EXPECT_FLOAT_EQ(*std::max_element(split[0].verts.begin(), split[0].verts.end()), 10);
    EXPECT_EQ(thrown([&] { exported(".3mf", {bodies[1]}); }), "No geometry to export");
}

TEST(BcovExportSplit, SheetsThatJoinToNothingAreNotAnObject) {
    // Two overlapping sheets, a hair thick or not at all: their union has no faces left.
    for (const double thickness : {0.0, 2e-14}) {
        ColoredBody twoTone = solid(lens(0, 0, 0, 1, thickness), kRed), plain = solid(lens(0.5, 0, 0, 1, thickness), kRed);
        for (const char* name : {"", "part"}) {
            if (*name) {
                twoTone.exportName = plain.exportName = name;
                twoTone.triColors = std::vector<Color>(twoTone.body->NumTri(), kRed);
                twoTone.triColors->front() = kBlue;
            }
            const std::vector<ExportObject> out = splitBodiesForExport({twoTone, plain, solid(box(5, 5, 5, 1, 1, 1), kRed)});
            ASSERT_EQ(out.size(), 1u) << name << thickness;
            EXPECT_EQ(*std::min_element(out[0].verts.begin(), out[0].verts.end()), 5);
            EXPECT_TRUE(splitBodiesForExport({twoTone, plain}).empty()) << name << thickness;
        }
    }
}

TEST(BcovExportSplit, ALaterBodyCanTakeAwayAWholeColour) {
    // The two-tone body's blue half is inside the later green block and its
    // red half is not, so what is left of it is plain red.
    const std::vector<ExportObject> out = splitBodiesForExport(
        evalSrc("union() { color(\"red\") cube(1); color(\"blue\") translate([5,0,0]) cube(1); }"
                "color(\"lime\") translate([4,-1,-1]) cube(3);")
            .bodies);
    ASSERT_EQ(out.size(), 2u);
    EXPECT_EQ(out[0].color, kRed);
    EXPECT_TRUE(out[0].triColors.empty());
    EXPECT_EQ(out[1].color, (Color{0, 1, 0, 1}));
}

TEST(BcovExportFormats, FaceColoursAreToldApartByEachChannel) {
    ExportObject o = object({0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2});
    o.triColors = {{1, 0, 0, 1}, {1, 1, 0, 1}, {1, 1, 1, 1}, {1, 1, 0, 1}};
    const std::string wrl = text(written(".wrl", [&](const std::string& p) { writeVrml(p, {o}); }));
    EXPECT_NE(wrl.find("color [\n        1 0 0,\n        1 1 0,\n        1 1 1,\n      ]"), std::string::npos) << wrl;
    EXPECT_NE(wrl.find("colorIndex [\n      0,\n      1,\n      2,\n      1,\n    ]"), std::string::npos) << wrl;
    const std::string x3d = written(".x3d", [&](const std::string& p) { writeX3d(p, {o}); });
    EXPECT_NE(x3d.find("colorIndex=\"0 1 2 1\""), std::string::npos) << x3d;
    EXPECT_NE(x3d.find("<Color color=\"1 0 0 1 1 0 1 1 1\" />"), std::string::npos) << x3d;
}

TEST(BcovExportFormats, TheExtensionIsReadFromTheFileNameAlone) {
    const std::vector<ColoredBody> cube{solid(box(0, 0, 0, 1, 1, 1))};
    EXPECT_EQ(thrown([&] { exportModel("model", cube); }), "Unsupported export format ''");
    EXPECT_EQ(thrown([&] { exportModel("model.xyz", cube); }), "Unsupported export format '.xyz'");
    EXPECT_EQ(thrown([&] { exportModel("dir.stl/model", cube); }), "Unsupported export format ''");
}

TEST(BcovExportFormats, AMeshFileHoldsOnlyThe3dPartsOfAMixedModel) {
    // By OpenSCAD: the first object makes it 3D, and the square is ignored.
    std::vector<ColoredBody> bodies = hostBodies("cube(2); translate([10,0]) square(5);");
    std::vector<std::string> warnings;
    EXPECT_NEAR(stlVolume(exported(".stl", bodies, &warnings)), 8, 1e-6);
    EXPECT_EQ(warnings, (std::vector<std::string>{"Mixing 2D and 3D objects is not supported",
                                                  "Ignoring 2D child object for 3D operation"}));
    // The same before a host thickens the square, and with bodies that hold nothing.
    bodies = evalSrc("cube(2); translate([10,0]) square(5);").bodies;
    bodies.push_back(ColoredBody{});
    bodies.push_back(solid(manifold::Manifold()));
    bodies.push_back(loose({}, {}));
    EXPECT_NEAR(stlVolume(exported(".stl", bodies, &warnings)), 8, 1e-6);
    EXPECT_EQ(warnings.size(), 2u);
    EXPECT_EQ(count(exported(".amf", bodies, &warnings), "<object"), 1u);
    EXPECT_EQ(warnings.size(), 2u);
}

TEST(BcovExport2d, SceneryIsLeftOutOfADrawing) {
    const std::string svg = exported(".svg", hostBodies("%square(50); square([4,3]);"));
    EXPECT_EQ(count(svg, "<path"), 1u);
    EXPECT_NE(svg.find("viewBox=\"-1 -4 6 5\""), std::string::npos) << svg;
}

TEST(BcovExport2d, AModelWithNoAreaIsRefused) {
    const std::string path = tempPath("no.svg").string();
    EXPECT_EQ(thrown([&] { writeSvg(path, {solid(manifold::Manifold()), ColoredBody{}}); }), "No geometry to export");
    EXPECT_EQ(thrown([&] { writeSvg(path, {loose({}, {})}); }), "Current top level object is not a 2D object.");
}

TEST(BcovExport2d, AnEmptyShapeAddsNothingToThePdf) {
    ExportPdfOptions opts;
    opts.showScale = false;
    opts.addMetaData = false;
    const ColoredBody square = flat(manifold::CrossSection::Square({10, 10})), none = flat(manifold::CrossSection());
    const auto pdf = [&](const std::vector<ColoredBody>& bodies) {
        return written(".pdf", [&](const std::string& p) { writePdf(p, bodies, opts); });
    };
    EXPECT_EQ(pdf({square, none}), pdf({square}));
}

TEST(BcovExport2d, AHullWithNoAreaIsWrittenAsWhatIsLeftOfIt) {
    // Manifold's hull of fewer than three points is one contour with no points,
    // and of points in a line one with the line's two ends.
    const ColoredBody none = flat(manifold::CrossSection::Hull(manifold::SimplePolygon{{0, 0}, {1, 1}}));
    const ColoredBody line = flat(manifold::CrossSection::Hull(manifold::SimplePolygon{{1, 2}, {3, 4}, {5, 6}}));
    ASSERT_EQ(none.section->ToPolygons().at(0).size(), 0u);
    ASSERT_EQ(line.section->ToPolygons().at(0).size(), 2u);
    const ColoredBody square = flat(manifold::CrossSection::Square({10, 10}));
    ExportOptions opts;
    opts.pdf.addMetaData = false;
    EXPECT_EQ(count(exported(".svg", {square, none}), "M "), 1u);
    EXPECT_EQ(exported(".pdf", {square, none}, nullptr, opts), exported(".pdf", {square}, nullptr, opts));
    EXPECT_EQ(exported(".dxf", {square, none}), exported(".dxf", {square}));
    const std::string dxf = text(exported(".dxf", {square, line}));
    EXPECT_NE(dxf.find("LWPOLYLINE\n"), std::string::npos);
    EXPECT_NE(dxf.find("  0\nLINE\n100\nAcDbEntity\n  8\n0\n100\nAcDbLine\n"
                       " 10\n1\n 20\n2\n 11\n5\n 21\n6\n"),
              std::string::npos) << dxf;
}

TEST(BcovExport2d, ADxfCoordinateReadsBackAsTheSameNumber) {
    // 0.1 + 0.2 needs all 17 digits.
    const std::string dxf = text(exported(".dxf", {flat(manifold::CrossSection::Square({0.1 + 0.2, 1.5}))}));
    EXPECT_NE(dxf.find(" 10\n0.30000000000000004\n 20\n1.5\n"), std::string::npos) << dxf;
    // 2^-44: of 16 digits, those nearest to it read back as another number.
    const std::string tiny = text(exported(".dxf", {flat(manifold::CrossSection::Square({std::ldexp(1.0, -44), 1e6}))}));
    EXPECT_NE(tiny.find(" 10\n5.6843418860808015e-14\n 20\n1e+06\n"), std::string::npos) << tiny;
}

TEST(BcovExport2d, AModelTooBigForThePaperSaysSo) {
    std::vector<std::string> warnings;
    const std::string pdf = exported(".pdf", {flat(manifold::CrossSection::Square({500, 10}))}, &warnings);
    EXPECT_EQ(warnings, std::vector<std::string>{"The model is 500 x 10 mm, larger than the printable area of 188.736 x 275.872 mm: "
                                                 "it will run off the page. Choose a larger paper size, turn the page or "
                                                 "scale the model down."});
    EXPECT_EQ(pdf.rfind("%PDF-1.4", 0), 0u);
}

TEST(BcovExport2d, AGridSizeThatIsNoSizeMeansTwoMillimetres) {
    const auto grid = [](double size) {
        ExportPdfOptions opts;
        opts.showGrid = true;
        opts.gridSize = size;
        opts.addMetaData = false;
        return written(".pdf", [&](const std::string& p) { writePdf(p, {flat(manifold::CrossSection::Square({10, 10}))}, opts); });
    };
    const std::string two = grid(2);
    EXPECT_NE(grid(5), two);
    for (const double size : {0.0, 0.5, -3.0, std::nan("")}) EXPECT_EQ(grid(size), two) << size;
}

TEST(BcovExport, AFileReadsTheSameWhateverTheLocale) {
    // Where the machine has a locale with a decimal comma: a file's numbers are not
    // written for a person. Coordinates 1.5, and a page 595.2756 points wide.
    const ColoredBody body = solid(box(0, 0, 0, 1.5, 1.5, 1.5)), section = flat(manifold::CrossSection::Square({1.5, 1.5}));
    ExportOptions opts;
    opts.pdf.addMetaData = false;
    opts.asciiStl = true;
    const std::vector<std::pair<const char*, ColoredBody>> files{
        {".off", body}, {".stl", body}, {".obj", body}, {".ply", body}, {".pov", body}, {".wrl", body}, {".x3d", body},
        {".amf", body}, {".3mf", body}, {".pdf", section}, {".svg", section}, {".dxf", section}};
    const auto all = [&] {
        std::vector<std::string> out;
        for (const auto& [ext, b] : files) out.push_back(exported(ext, {b}, nullptr, opts));
        return out;
    };
    struct Restore {
        std::string was = std::setlocale(LC_NUMERIC, nullptr);
        ~Restore() { std::setlocale(LC_NUMERIC, was.c_str()); }
    } restore;
    std::setlocale(LC_NUMERIC, "C");
    const std::vector<std::string> plain = all();
    EXPECT_NE(plain[0].find("1.5 1.5 1.5"), std::string::npos);
    for (const char* name : {"de_DE.UTF-8", "de_DE.utf8", "fr_FR.UTF-8", "German_Germany.1252"}) {
        if (!std::setlocale(LC_NUMERIC, name)) continue;
        const std::vector<std::string> there = all();
        for (size_t i = 0; i < files.size(); ++i) EXPECT_TRUE(there[i] == plain[i]) << files[i].first << " in " << name;
    }
}

TEST(BcovExport2d, AStreamDeflateCannotShrinkIsWrittenRaw) {
    // Neither stroked nor filled: a few dozen characters of path and no more,
    // ended with `n`, which paints nothing.
    ExportPdfOptions opts;
    opts.showScale = false;
    opts.stroke = false;
    // Coordinates with nothing in common, so there is nothing to compress.
    const std::string pdf = written(".pdf", [&](const std::string& p) {
        writePdf(p, {flat(manifold::CrossSection(manifold::Polygons{{{0, 0}, {23.7193, 4.8261}, {9.0467, 31.5982}}}))}, opts);
    });
    EXPECT_EQ(pdf.find("/FlateDecode"), std::string::npos) << pdf;
    const std::string stream = pdfStream(pdf);
    EXPECT_NE(pdf.find("/Length " + std::to_string(stream.size()) + " >>"), std::string::npos) << pdf;
    // 23.7193 x 31.5982 mm about the page's middle, (297.5, 421) points.
    EXPECT_NE(stream.find("263.882"), std::string::npos) << stream;
    EXPECT_NE(stream.find("331.117"), std::string::npos) << stream;
    EXPECT_NE(stream.find("376.215"), std::string::npos) << stream;
    EXPECT_NE(stream.find("465.784"), std::string::npos) << stream;
    EXPECT_NE(stream.find("h\nn\nQ\n"), std::string::npos) << stream;
}

TEST(BcovExport2d, PdfNumbersAreNeverMinusZeroOrInfinite) {
    ExportPdfOptions opts;
    opts.showScale = false;
    opts.strokeWidth = kInf;
    // A hair wider than A4's 595 points, so its left edge is at -0.00002.
    const std::string pdf = written(".pdf", [&](const std::string& p) {
        writePdf(p, {flat(manifold::CrossSection(manifold::Polygons{{{0, 0}, {209.90279, 0}, {0, 25.4}}}))}, opts);
    });
    const std::string stream = pdfStream(pdf);
    EXPECT_NE(stream.find("\n0 w\n"), std::string::npos) << stream;
    EXPECT_NE(stream.find("\n0 385 "), std::string::npos) << stream;
    EXPECT_EQ(stream.find("-0"), std::string::npos) << stream;
}

TEST(BcovExportPov, AnObjectWithNoFacesIsNeitherWrittenNorMeasured) {
    const ExportObject tri = object({0, 0, 0, 2, 0, 0, 0, 2, 0}, {0, 1, 2});
    const auto pov = [](const std::vector<ExportObject>& objects) {
        return written(".pov", [&](const std::string& p) { writePov(p, objects); });
    };
    EXPECT_EQ(pov({object({100, 100, 100}, {}), tri}), pov({tri}));
}

TEST(BcovExportPov, ACoordinateReadsBackAsTheSameFloat) {
    // This float needs all nine digits: with eight, 0.11862504, it is the one below.
    const ExportObject tri = object({0.118625045f, 0, 0, 2, 0, 0, 0, 2, 0}, {0, 1, 2});
    ASSERT_NE(0.11862504f, 0.118625045f);
    const std::string pov = written(".pov", [&](const std::string& p) { writePov(p, {tri}); });
    EXPECT_NE(pov.find("<0.118625045, 0, 0>"), std::string::npos) << pov;
}

TEST(BcovExportPov, NumbersThatAreNotFiniteAreWrittenAsZero) {
    ExportPovOptions opts;
    opts.camera = ExportPovCamera{};
    opts.camera->distance = kInf;
    opts.camera->vpt[0] = std::nan("");
    ExportObject tri = object({0, 0, 0, 2, 0, 0, 0, 2, 0}, {0, 1, 2});
    tri.color = {std::nanf(""), 0.5f, 1, 1};
    const std::string pov = text(written(".pov", [&](const std::string& p) { writePov(p, {tri}, opts); }));
    EXPECT_NE(pov.find(" location <0, 0, 0>\n"), std::string::npos) << pov;
    EXPECT_NE(pov.find("translate <0, 0, 0>\n"), std::string::npos) << pov;
    EXPECT_NE(pov.find("rgbf <0, 0.5, 1, 0>"), std::string::npos) << pov;
}

// -- mesh_check -----------------------------------------------------------

namespace {

// A tetrahedron with vertex 4 half way along the edge from 0 to 3: the face
// on one side of the edge is split there, the face `back` on the other side
// is whole, and the zero-area face `sliver` joins them.
manifold::MeshGL64 tJoint(int axis, std::array<uint64_t, 3> back, std::array<uint64_t, 3> sliver) {
    const double points[5][3] = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0.5}};
    std::vector<double> verts;
    for (const auto& p : points)
        for (int k = 0; k < 3; ++k) verts.push_back(p[(k + axis) % 3]);
    return mesh64(verts, {0, 2, 1, 0, 1, 4, 4, 1, 3, 1, 2, 3, back[0], back[1], back[2], sliver[0], sliver[1], sliver[2]});
}

} // namespace

TEST(BcovSliverStrip, ATJointIsClosedWhateverItsAxisAndHoweverItsFacesStart) {
    const std::array<uint64_t, 3> back{0, 3, 2}, sliver{0, 4, 3};
    for (int axis = 0; axis < 3; ++axis) {
        for (int r = 0; r < 3; ++r) {
            const auto turn = [r](const std::array<uint64_t, 3>& f) {
                return std::array<uint64_t, 3>{f[r], f[(r + 1) % 3], f[(r + 2) % 3]};
            };
            const manifold::MeshGL64 mesh = tJoint(axis, turn(back), turn(sliver));
            ASSERT_EQ(checkMesh(mesh).summary(), "1 degenerate face");
            SliverStripReport report;
            const manifold::MeshGL64 out = stripSlivers(mesh, report);
            EXPECT_EQ(checkMesh(out).summary(), "") << axis << r;
            EXPECT_EQ(out.triVerts.size(), 6u * 3);   // the whole face became two
            EXPECT_EQ(report.removed, 1u);
            EXPECT_EQ(report.restitched, 1u);
            EXPECT_EQ(report.needles, 0u);
        }
    }
}

TEST(BcovSliverStrip, AReversedNeighbourIsSplitWithoutBeingTurnedRound) {
    const std::array<uint64_t, 3> back{3, 0, 2};   // wound against the rest
    for (int r = 0; r < 3; ++r) {
        SliverStripReport report;
        const manifold::MeshGL64 out =
            stripSlivers(tJoint(0, {back[r], back[(r + 1) % 3], back[(r + 2) % 3]}, {0, 4, 3}), report);
        EXPECT_EQ(report.restitched, 1u);
        // Still closed, and the two halves disagree with their neighbours on
        // their outer edges: 0-4, 4-3, 3-2 and 2-0.
        EXPECT_EQ(checkMesh(out).summary(), "4 inconsistently wound edges");
    }
}

TEST(BcovSliverStrip, AStackOfSliversNeverLeavesAHole) {
    // An edge halved again and again towards one end, each half joined to the
    // last by a zero-area face, so they clear a layer at a time. A stack deeper
    // than the twelve passes allowed is left with some, but still closed.
    for (size_t n : {5u, 13u}) {
        std::vector<double> verts{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1};
        std::vector<uint64_t> tris{0, 2, 1, 1, 2, 3, 0, 3, 2};
        uint64_t outer = 1;
        for (size_t i = 0; i < n; ++i) {
            const uint64_t mid = 4 + i;
            verts.insert(verts.end(), {std::ldexp(1.0, -static_cast<int>(i) - 1), 0, 0});
            tris.insert(tris.end(), {0, outer, mid, mid, outer, 3});
            outer = mid;
        }
        tris.insert(tris.end(), {0, outer, 3});
        const manifold::MeshGL64 mesh = mesh64(verts, tris);
        ASSERT_TRUE(checkMesh(mesh).ok());
        ASSERT_EQ(checkMesh(mesh).degenerateFaces, n);
        SliverStripReport report;
        const MeshDiagnosis after = checkMesh(stripSlivers(mesh, report));
        EXPECT_TRUE(after.ok()) << after.summary();
        if (n == 5) EXPECT_EQ(after.degenerateFaces, 0u);
        else EXPECT_EQ(report.passes, 12u);
    }
}

TEST(BcovSliverStrip, ACornerInTwoCopiesBecomesOne) {
    // The tetrahedron's top is vertex 3 for two faces and vertex 4 for the
    // third, with a needle along each edge between them.
    const manifold::MeshGL64 mesh = mesh64({0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1},
                                           {0, 2, 1, 0, 1, 3, 1, 2, 4, 0, 3, 2, 3, 1, 4, 4, 2, 3});
    ASSERT_EQ(checkMesh(mesh).summary(), "2 degenerate faces, 1 unwelded vertex");
    SliverStripReport report;
    const manifold::MeshGL64 out = stripSlivers(mesh, report);
    EXPECT_EQ(out.triVerts, (std::vector<uint64_t>{0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2}));
    EXPECT_EQ(report.needles, 2u);
    EXPECT_EQ(report.restitched, 0u);
}

TEST(BcovMeshCheck, AFaceNamingAVertexThatDoesNotExistIsReported) {
    // A whole tetrahedron and one face too many, naming the first vertex past the
    // end or one far past it.
    const manifold::MeshGL64 tetra = mesh64({0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2});
    for (const uint64_t missing : {uint64_t{4}, uint64_t{1000000}, (uint64_t{1} << 32) + 1}) {
        for (int corner = 0; corner < 3; ++corner) {
            manifold::MeshGL64 mesh = tetra;
            for (int i = 0; i < 3; ++i) mesh.triVerts.push_back(i == corner ? missing : static_cast<uint64_t>(i));
            const MeshDiagnosis d = checkMesh(mesh);
            EXPECT_EQ(d.summary(), "1 face naming a missing vertex") << missing << corner;
            EXPECT_FALSE(d.manifold());
            // Repair drops it; strip has no business with it and leaves it be.
            MeshRepairReport repaired;
            EXPECT_EQ(repairMesh(mesh, repaired).triVerts, tetra.triVerts);
            EXPECT_EQ(repaired.summary(), "1 degenerate face dropped");
            SliverStripReport stripped;
            EXPECT_EQ(stripSlivers(mesh, stripped).triVerts.size(), 15u);
            EXPECT_EQ(stripped.passes, 0u);
        }
    }
}

TEST(BcovMeshCheck, CopiesOfAVertexThatManifoldNamesAreOneVertex) {
    // A cube with normals has three copies of each corner, one for each face there.
    const manifold::Manifold cube = manifold::Manifold::Cube({1, 1, 1}).CalculateNormals(0);
    manifold::MeshGL64 mesh = cube.GetMeshGL64();
    ASSERT_EQ(mesh.NumVert(), 24u);
    EXPECT_EQ(checkMesh(mesh).summary(), "");
    EXPECT_EQ(checkMesh(cube.GetMeshGL()).summary(), "");
    EXPECT_TRUE(checkExportBodies({solid(cube)}).empty());
    // A hole is still a hole, and a copy of nothing is a missing vertex.
    manifold::MeshGL64 open = mesh;
    open.triVerts.resize(open.triVerts.size() - 3);
    EXPECT_EQ(checkMesh(open).summary(), "3 boundary edges");
    const uint64_t corner = mesh.mergeFromVert[0];
    const size_t faces = static_cast<size_t>(std::count(mesh.triVerts.begin(), mesh.triVerts.end(), corner));
    for (const uint64_t nowhere : {uint64_t{24}, uint64_t{1} << 40}) {
        manifold::MeshGL64 lost = mesh;
        lost.mergeToVert[0] = nowhere;
        EXPECT_EQ(checkMesh(lost).missingVertexFaces, faces);
    }
    // One that names no vertex is no copy, nor is one whose other half is missing.
    mesh.mergeFromVert.push_back(24);
    mesh.mergeToVert.push_back(0);
    mesh.mergeFromVert.push_back(mesh.mergeToVert[0]);
    EXPECT_EQ(checkMesh(mesh).summary(), "");
    mesh.triVerts[0] = 24;
    EXPECT_EQ(checkMesh(mesh).missingVertexFaces, 1u);
}

TEST(BcovMeshCheck, AMeshWithNoRoomForAPositionHasNoVertices) {
    // Fewer than three values a vertex cannot be read as positions two or one apart.
    manifold::MeshGL64 mesh = mesh64({0, 0, 0, 1}, {0, 1, 3});
    mesh.numProp = 1;
    EXPECT_EQ(checkMesh(mesh).summary(), "1 face naming a missing vertex");
}

TEST(BcovMeshRepair, AHoleOfAnySizeIsClosed) {
    // A cone without its base, whose rim has more than 100,000 edges.
    const size_t rim = 100002;
    std::vector<double> points;
    std::vector<uint64_t> faces;
    for (size_t i = 0; i < rim; ++i) {
        const double a = 2 * std::acos(-1.0) * static_cast<double>(i) / rim;
        points.insert(points.end(), {1000 * std::cos(a), 1000 * std::sin(a), 0});
        faces.insert(faces.end(), {i, (i + 1) % rim, rim});
    }
    points.insert(points.end(), {0, 0, 1000});
    const manifold::MeshGL64 cone = mesh64(points, faces);
    ASSERT_EQ(checkMesh(cone).summary(), "100002 boundary edges");
    MeshRepairReport report;
    EXPECT_EQ(checkMesh(repairMesh(cone, report)).summary(), "");
    EXPECT_EQ(report.summary(), "1 hole filled (100000 triangles)");
}

TEST(BcovMeshRepair, AHoleWithNoRimOfItsOwnIsReportedOpen) {
    // A whole tetrahedron with a fin on its edge from 1 to 2: that edge has three
    // faces, so the fin's other two edges are open and lead back to nothing.
    std::vector<uint64_t> faces{0, 2, 1, 0, 1, 3, 1, 2, 3, 0, 3, 2, 1, 2, 4};
    const std::vector<double> points{0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1};
    MeshRepairReport report;
    EXPECT_EQ(repairMesh(mesh64(points, faces), report).triVerts, faces);
    EXPECT_EQ(report.summary(), "1 hole left open");
    EXPECT_FALSE(report.didAnything());
    // Without the face 0 3 2 there is a hole to fill as well.
    faces.erase(faces.begin() + 9, faces.begin() + 12);
    EXPECT_EQ(checkMesh(repairMesh(mesh64(points, faces), report)).summary(), "2 boundary edges, 1 non-manifold edge");
    EXPECT_EQ(report.summary(), "1 hole filled (1 triangles), 1 hole left open");
}

TEST(BcovMeshRepair, AMeshOfNothingButDegenerateFacesComesOutEmpty) {
    MeshRepairReport report;
    const manifold::MeshGL64 out = repairMesh(mesh64({0, 0, 0, 1, 0, 0, 0, 0, 0}, {0, 1, 2}), report, 1e-6);
    EXPECT_TRUE(out.triVerts.empty());
    EXPECT_EQ(report.droppedDegenerate, 1u);
    EXPECT_EQ(report.filledHoles, 0u);
}

// -- manifold_cache -------------------------------------------------------

TEST(BcovCache, EntriesNoRecentRenderUsedAreDropped) {
    ManifoldCache cache(2);
    cache.put("idle", {}, {});
    cache.put("touched", {}, {});
    cache.put("read", {}, {});
    for (int render = 0; render < 5; ++render) {
        cache.beginRender();
        cache.touch("touched");
        cache.touch("no such key");   // and does not make one
        EXPECT_TRUE(cache.get("read").has_value());
        EXPECT_EQ(cache.size(), render < 2 ? 3u : 2u) << render;
    }
    EXPECT_FALSE(cache.get("idle").has_value());
    EXPECT_TRUE(cache.get("touched").has_value());
}

TEST(BcovCache, AnAnimationKeepsItsStillPartsAndForgetsTheRest) {
    auto cache = std::make_shared<ManifoldCache>(1);
    size_t size = 0;
    for (int frame = 0; frame < 6; ++frame) {
        Evaluated e = evalSrcWithCache("sphere(5); translate([" + std::to_string(20 + frame) + ",0,0]) cube(2);", cache);
        // The sphere and the cube are hits from the second frame on.
        EXPECT_EQ(e.ev.generatedNodeCount, frame == 0 ? 3 : 1);
        if (frame == 2) size = cache->size();
        if (frame > 2) EXPECT_EQ(cache->size(), size);
    }
}

TEST(BcovCache, ANullListOrObjectIsKeyedAsAnEmptyOne) {
    // Value is a public type, so a host can hand over a null; no script makes one.
    const auto keyOf = [](Value v) {
        CSGNode node;
        node.kind = "cube";
        node.params["size"] = std::move(v);
        return cacheKey(node);
    };
    EXPECT_EQ(keyOf(Value{ListPtr{}}), keyOf(Value{makeList()}));
    EXPECT_EQ(keyOf(Value{ObjectPtr{}}), keyOf(Value{std::make_shared<const ValueObject>()}));
    EXPECT_NE(keyOf(Value{ListPtr{}}), keyOf(Value{ObjectPtr{}}));
    EXPECT_EQ(keyOf(Value{ClosurePtr{}}), keyOf(Value{std::make_shared<const Closure>()}));
}

TEST(BcovCache, AFunctionAnywhereInAParameterKeepsANodeOut) {
    const Value fn{ClosurePtr(std::make_shared<Closure>())};
    const auto hasClosure = [](Value v) {
        CSGNode parent;
        parent.kind = "union";
        for (int i = 0; i < 2; ++i) {
            parent.children.push_back(std::make_unique<CSGNode>());
            parent.children.back()->kind = "cube";
        }
        parent.children[0]->params["size"] = std::move(v);
        cacheKey(parent);
        EXPECT_EQ(parent.keyHasClosure, parent.children[0]->keyHasClosure);
        EXPECT_FALSE(parent.children[1]->keyHasClosure);
        return parent.keyHasClosure;
    };
    const auto obj = [](Value v) {
        auto o = std::make_shared<ValueObject>();
        o->items.push_back({"a", Value{1.0}});
        o->items.push_back({"b", std::move(v)});
        return Value{ObjectPtr(o)};
    };
    EXPECT_FALSE(hasClosure(Value{1.0}));
    EXPECT_TRUE(hasClosure(fn));
    EXPECT_TRUE(hasClosure(Value{makeList({Value{1.0}, fn})}));
    EXPECT_FALSE(hasClosure(Value{makeList({Value{1.0}, Value{2.0}})}));
    EXPECT_TRUE(hasClosure(obj(fn)));
    EXPECT_FALSE(hasClosure(obj(Value{2.0})));
}

// -- csg_generate ---------------------------------------------------------

namespace {

// The source line each solid's surface is attributed to, one per run.
std::vector<int> linesOf(Evaluated& e) {
    std::vector<int> lines;
    for (const ColoredBody& b : e.bodies) {
        for (uint32_t id : b.body->GetMeshGL().runOriginalID) {
            const auto it = e.ev.idToNode.find(id);
            lines.push_back(it == e.ev.idToNode.end() ? 0 : it->second->position().line);
        }
    }
    std::sort(lines.begin(), lines.end());
    return lines;
}

Evaluated evalKeepingMinuend(const std::string& code, std::shared_ptr<ManifoldCache> cache) {
    Evaluated e{parseSrc(code), nullptr, Evaluator({}, nullptr, std::move(cache)), {}, {}};
    e.ev.keepMinuendColor = true;
    e.scope = oscad::buildScopes(e.ast);
    EvalContext ctx = EvalContext::makeRoot(e.scope.get());
    e.tree = e.ev.resolveTree(e.ast, ctx);
    e.bodies = e.ev.generateTree(e.tree);
    return e;
}

// How much of a body's surface each colour covers.
std::map<Color, double> areasByColor(const ColoredBody& b) {
    const manifold::MeshGL m = b.body->GetMeshGL();
    const auto at = [&](uint32_t v) {
        return manifold::vec3(m.vertProperties[v * m.numProp], m.vertProperties[v * m.numProp + 1], m.vertProperties[v * m.numProp + 2]);
    };
    std::map<Color, double> areas;
    for (size_t t = 0; t < m.triVerts.size() / 3; ++t) {
        const manifold::vec3 p = at(m.triVerts[3 * t]);
        const Color c = b.triColors ? b.triColors->at(t) : b.color.value_or(kThemeBodyColor);
        areas[c] += manifold::la::length(manifold::la::cross(at(m.triVerts[3 * t + 1]) - p, at(m.triVerts[3 * t + 2]) - p)) / 2;
    }
    return areas;
}

} // namespace

TEST(BcovGenerate, ACachedOffsetUnderAnotherOpIsNotKeptIn2d) {
    // Only a solid's offset() writes its body to .csg; a 2D one is written as
    // the call, whether it was just built or came from the cache.
    for (const char* code : {"linear_extrude(2) offset(delta=1) square(5);", "translate([1,0,0]) offset(delta=1) cube(5);"}) {
        const bool is2d = std::string(code)[0] == 'l';
        auto cache = std::make_shared<ManifoldCache>();
        const Evaluated first = evalSrcWithCache(code, cache), again = evalSrcWithCache(code, cache);
        EXPECT_EQ(again.ev.generatedNodeCount, 0);
        for (const Evaluated* e : {&first, &again}) {
            const CSGNode& offset = *e->tree[0]->children[0];
            ASSERT_EQ(offset.kind, "offset");
            EXPECT_EQ(offset.bodies.size(), is2d ? 0u : 1u);
            EXPECT_NEAR(e->bodies[0].body->Volume(), is2d ? 7 * 7 * 2 : 7 * 7 * 7, 1e-6);
        }
    }
}

TEST(BcovGenerate, AnErrorRaisedWhileBuildingGeometryIsNotSwallowed) {
    // The field function runs while the surface is built, not while the script is read.
    EXPECT_NE(thrown([] {
                  evalSrc("levelset(function(x,y,z) assert(x < 0, \"field failed\") x, [[-1,-1,-1],[1,1,1]], 0, edge=1);");
              }).find("field failed"),
              std::string::npos);
}

TEST(BcovGenerate, ACachedMinuendUsedTwiceCutsInEachPartsOwnColour) {
    // Three blocks in a row, the last merged onto the union of the first two,
    // with an empty part and one buried in the last. The second use is a
    // cache hit, and is notched across the red and blue ones.
    Evaluated e = evalKeepingMinuend(
        "module row() union() {"
        "  union() { color(\"red\") cube(10); color(\"blue\") translate([10,0,0]) cube(10); }"
        "  color(\"white\") cube(0);"
        "  color(\"lime\") translate([20,0,0]) cube(10);"
        "  color(\"white\") translate([22,2,2]) cube(2);"
        "}"
        "row(); translate([0,30,0]) difference() { row(); translate([5,2,5]) cube([10,6,10]); }"
        "translate([0,60,0]) row();",
        std::make_shared<ManifoldCache>());
    ASSERT_EQ(e.bodies.size(), 3u);
    const Color lime{0, 1, 0, 1};
    for (size_t i : {0u, 2u}) {
        EXPECT_NEAR(e.bodies[i].body->Volume(), 3000, 1e-6);
        const auto areas = areasByColor(e.bodies[i]);
        EXPECT_EQ(areas.size(), 3u) << i;
        EXPECT_NEAR(areas.at(kRed), 500, 1e-3) << i;
        EXPECT_NEAR(areas.at(kBlue), 400, 1e-3) << i;
        EXPECT_NEAR(areas.at(lime), 500, 1e-3) << i;
    }
    EXPECT_NEAR(e.bodies[1].body->Volume(), 2700, 1e-6);
    const auto areas = areasByColor(e.bodies[1]);
    EXPECT_EQ(areas.size(), 3u);
    // Each half loses 5x6 of its top and gains a 6x5 end, 5x6 floor and two 5x5 sides.
    EXPECT_NEAR(areas.at(kRed), 500 - 30 + 110, 1e-3);
    EXPECT_NEAR(areas.at(kBlue), 400 - 30 + 110, 1e-3);
    EXPECT_NEAR(areas.at(lime), 500, 1e-3);
}

TEST(BcovGenerate, PausingToLookAtAPartialModelChangesNoAttribution) {
    // A debugger draws what is resolved so far, which fills the cache before
    // the tree is numbered. The finished model must still know its lines.
    const std::string src =
        "sphere(5, $fn=8);\n"
        "translate([20,0,0])\n"
        "  sphere(5, $fn=8);\n"
        "union() {\n"
        "  translate([40,0,0]) cube(4);\n"
        "  translate([60,0,0]) cube(5);\n"
        "}\n"
        "cube(1);\n";
    Evaluator* running = nullptr;
    size_t partial = 0;
    DebugHooks hooks;
    hooks.debugHook = [&](int line, int, bool, bool exprLevel, const std::string&, const std::vector<CallStackFrame>&,
                          const DebugFramesFn&) {
        if (line == 8 && !exprLevel) partial = running->generatePartialTree().size();
        return DebugAction{};
    };
    Evaluated e{parseSrc(src), nullptr, Evaluator({}, nullptr, std::make_shared<ManifoldCache>(), hooks), {}, {}};
    running = &e.ev;
    e.scope = oscad::buildScopes(e.ast);
    EvalContext ctx = EvalContext::makeRoot(e.scope.get());
    e.bodies = e.ev.evaluate(e.ast, ctx);
    EXPECT_EQ(partial, 3u);
    EXPECT_EQ(linesOf(e), (std::vector<int>{1, 3, 5, 6, 8}));
}

TEST(BcovGenerate, AShapeFirstBuiltToBeMeasuredBelongsToTheLineThatDrawsIt) {
    // The measured sphere is never drawn, but it is what the cache holds.
    const std::string src = "x = render() { sphere(5, $fn=8); };\n\nsphere(5, $fn=8);\n";
    auto cache = std::make_shared<ManifoldCache>();
    for (int render = 0; render < 2; ++render) {
        Evaluated e = evalSrcWithCache(src, cache);
        EXPECT_EQ(linesOf(e), std::vector<int>{3}) << render;
    }
}

TEST(BcovGenerate, AShapeMeasuredTwiceIsAttributedToNoLine) {
    // The second measurement comes from the cache, and is thrown away like the first.
    Evaluated e = evalSrcWithCache("x = render() { sphere(5, $fn=8); };\n"
                                   "y = render() { sphere(5, $fn=8); };\n"
                                   "if (x.volume == y.volume && x.volume > 0) cube(1);\n",
                                   std::make_shared<ManifoldCache>());
    EXPECT_EQ(linesOf(e), std::vector<int>{3});
    EXPECT_EQ(e.ev.idToNode.size(), 1u);
}

TEST(BcovGenerate, AStepWhoseOwnBodyLeftTheCacheStillExportsAsACall) {
    // Two caches, one holding only what the whole model came to.
    const std::string code = "linear_extrude(5) offset(r=1) square(10);";
    auto all = std::make_shared<ManifoldCache>(), top = std::make_shared<ManifoldCache>();
    const Evaluated first = evalSrcWithCache(code, all);
    const std::string key = *first.tree[0]->cachedKey;
    const auto entry = all->get(key);
    ASSERT_TRUE(entry.has_value());
    top->put(key, entry->bodies, entry->warnings, entry->attribution);
    const Evaluated again = evalSrcWithCache(code, top);
    EXPECT_EQ(again.ev.generatedNodeCount, 0);
    const auto csg = [](const Evaluated& e) { return written(".csg", [&](const std::string& p) { writeCsg(p, e.tree); }); };
    EXPECT_EQ(csg(again), csg(first));
    EXPECT_NE(csg(first).find("offset("), std::string::npos);
}

TEST(BcovGenerate, ACachedCutKeepsItsColoursWhenOneOperandNeverTouchedIt) {
    // The green cylinder is nowhere near the cut, so it has no face to colour.
    const std::string code = "difference() {\n  color(\"red\") cube(10);\n  color(\"blue\") translate([5,5,5]) cube(10);\n"
                             "  color(\"lime\") translate([50,0,0]) cylinder(r=1, h=1);\n}\n";
    auto cache = std::make_shared<ManifoldCache>();
    for (int render = 0; render < 2; ++render) {
        const Evaluated e = evalSrcWithCache(code + "translate([30,0,0]) " + code, cache);
        ASSERT_EQ(e.bodies.size(), 2u);
        for (const ColoredBody& b : e.bodies) {
            const auto areas = areasByColor(b);
            EXPECT_EQ(areas.size(), 2u) << render;
            EXPECT_NEAR(areas.at(kRed), 600 - 75, 1e-3) << render;
            EXPECT_NEAR(areas.at(kBlue), 75, 1e-3) << render;
        }
    }
}

TEST(BcovGenerate, AReusedBodysFacesFallToTheLineThatReusedIt) {
    // Without an attribution: the shape's own line, unless that is the one
    // whose body was cached, or unknown, which are the reusing node's to claim.
    const auto cache = std::make_shared<ManifoldCache>();
    Evaluated e = evalSrcWithCache("cube(1);\nsphere(1);\ncylinder(1);\n", cache);
    const oscad::ASTNode *producer = e.ast[0].get(), *inner = e.ast[1].get(), *reuser = e.ast[2].get();
    CSGNode hit;
    hit.node = reuser;
    const auto restamped = [&](const CSGNode& at, const oscad::ASTNode* was, const std::vector<std::pair<uint32_t, uint32_t>>& attribution) {
        // Two copies of one original, so one ID on two runs.
        const manifold::Manifold cube = manifold::Manifold::Cube({1, 1, 1}).AsOriginal();
        const uint32_t id = static_cast<uint32_t>(cube.OriginalID());
        if (was) e.ev.idToNode[id] = was;
        std::vector<std::pair<uint32_t, uint32_t>> named = attribution;
        for (auto& a : named) a.first = id;
        std::vector<ColoredBody> bodies{solid(cube + cube.Translate({5, 0, 0}))};
        e.ev.restampCachedIds(bodies, at, producer, named);
        const auto ids = bodies[0].body->GetMeshGL().runOriginalID;
        EXPECT_EQ(ids.size(), 2u);
        EXPECT_EQ(ids.front(), ids.back());
        EXPECT_NEAR(bodies[0].body->Volume(), 2, 1e-9);
        return e.ev.idToNode.at(ids.front());
    };
    EXPECT_EQ(restamped(hit, inner, {}), inner);
    EXPECT_EQ(restamped(hit, producer, {}), reuser);
    EXPECT_EQ(restamped(hit, nullptr, {}), reuser);
    // In a numbered tree an attribution names a node by its place after the
    // hit's; one past the end of the tree names none.
    const CSGNode& first = *e.tree[0];
    ASSERT_EQ(first.preorder, 0u);
    EXPECT_EQ(restamped(first, inner, {{0, 2}}), e.tree[2]->node);
    EXPECT_EQ(restamped(first, inner, {{0, 1000}}), inner);
    EXPECT_EQ(restamped(first, inner, {}), inner);
}

TEST(BcovGenerate, AShapeMadeOutsideAnyNodeHasNoMinter) {
    auto ast = parseSrc("cube(1);");
    Evaluator ev({}, nullptr, std::make_shared<ManifoldCache>());
    const ColoredBody made = ev.tagGenerated(manifold::Manifold::Cube({1, 1, 1}).AsOriginal(), *ast[0], Value{});
    const uint32_t id = static_cast<uint32_t>(made.body->OriginalID());
    EXPECT_EQ(ev.idToNode.at(id), ast[0].get());
    EXPECT_TRUE(ev.idToMinter_.empty());
    const CSGNode node;
    ev.noteMinted(id, &node);
    EXPECT_EQ(ev.idToMinter_.at(id), &node);
}

// -- csg_resolve ----------------------------------------------------------

TEST(BcovResolve, TheRootModifierKeepsAHighlightInsideIt) {
    const Evaluated e = evaluateSrc("module m() { cube(5); #translate([10,0,0]) cube(2); } cube(50); !m();");
    ASSERT_EQ(e.bodies.size(), 2u);
    EXPECT_EQ(e.bodies[0].role, BodyRole::ShowOnly);
    EXPECT_NEAR(e.bodies[0].body->Volume(), 125, 1e-9);
    EXPECT_EQ(e.bodies[1].role, BodyRole::Highlight);
    EXPECT_NEAR(e.bodies[1].body->Volume(), 8, 1e-9);
}

TEST(BcovResolve, CoverageListsAnImportedLibrarysDeclarations) {
    const fs::path lib = tempPath("lib.scad"), main = tempPath("main.scad");
    std::ofstream(lib) << "g = 1;\nfunction hit(x) = x + g;\nfunction miss(x) = x;\n";
    std::ofstream(main) << "b = import(\"" << lib.generic_string() << "\");\necho(b.hit(1), b.hit(2));\n";
    std::vector<std::string> log;
    auto ast = oscad::getASTFromFile(main.string());
    ResolvedUseScopes uses = resolveUseScopes(ast, main.string(), {});
    Evaluator ev([&](const std::string& m) { log.push_back(m); }, nullptr, nullptr, {}, false, /*coverage=*/true);
    ev.setUsedFileGlobals(uses.usedFileGlobals);
    EvalContext ctx = EvalContext::makeRoot(uses.rootScope.get());
    ev.evaluate(uses.processedNodes, ctx, {}, false);
    fs::remove(lib);
    fs::remove(main);
    EXPECT_EQ(log, std::vector<std::string>{"ECHO: 2, 3"});
    ASSERT_TRUE(ev.coverageResult.has_value());
    std::map<int, uint32_t> bodies, statements;
    for (const CoverageSpan& s : ev.coverageResult->spans) {
        if (fs::path(s.origin).filename() != lib.filename()) continue;
        if (s.kind == CoverageKind::Body) bodies[s.line] = s.hits;
        if (s.kind == CoverageKind::Statement) statements[s.line] = s.hits;
    }
    EXPECT_EQ(bodies, (std::map<int, uint32_t>{{2, 2}, {3, 0}}));
    EXPECT_EQ(statements[1], 1u);
}

// -- export_csg -----------------------------------------------------------

namespace {

std::string csgText(const std::vector<std::unique_ptr<CSGNode>>& tree) {
    return written(".csg", [&](const std::string& p) { writeCsg(p, tree); });
}

std::string csgOf(const std::string& code) { return csgText(evalSrc(code).tree); }

double volumeOf(const std::string& code) {
    double v = 0;
    for (const ColoredBody& b : evalSrc(code).bodies)
        if (b.body && !isModifierGhost(b)) v += b.body->Volume();
    return v;
}

} // namespace

TEST(BcovExportCsg, WhatDrawsNothingIsLeftOut) {
    // Each of these is an empty object in OpenSCAD 2026.11-RC1.
    const std::string square = "square(size = [1, 1], center = false);\n";
    for (const char* nothing :
         {"cube([1/0,1,1]);", "cube([1,-1,1]);", "sphere(0);", "circle(0);", "circle(-3);", "square([0,1]);", "square([1,-1]);",
          "square([1/0,1]);", "cylinder(h=1, r1=-1, r2=2);", "cylinder(h=1, r1=1, r2=-2);", "cylinder(h=1, r=0);",
          "rotate_extrude(angle=0) translate([2,0]) square(1);", "intersection_for(i=[0,1]) cube([i,1,1]);",
          "fill() %square(9);", "mesh_repair() difference() { #cube(1); translate([-1,-1,-1]) cube(5); }"})
        EXPECT_EQ(csgOf(std::string(nothing) + " square(1);"), square) << nothing;
}

TEST(BcovExportCsg, AnOffsetByInfinityIsLeftOutAsItIsNotDrawn) {
    ASSERT_TRUE(evalSrc("offset(r=1/0) square(1);").bodies.empty());
    EXPECT_EQ(csgOf("offset(r=1/0) square(1); square(1);"), "square(size = [1, 1], center = false);\n");
}

TEST(BcovExportCsg, AnOpenInsideOutSurfaceKeepsTheFacesTheScriptGave) {
    // Closed, it would have been turned round when drawn, and written so.
    const std::string points = "[[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 5]]";
    const std::string faces = "[[0, 2, 1], [0, 1, 3], [1, 2, 3]]", turned = "[[0, 1, 2], [0, 3, 1], [1, 3, 2]]";
    for (const std::string& f : {faces, turned})
        EXPECT_NE(csgOf("polyhedron(" + points + ", " + f + ");").find("faces = " + f), std::string::npos)
            << csgOf("polyhedron(" + points + ", " + f + ");");
}

TEST(BcovExportCsg, AFinishedShapeIsWrittenWithoutItsScenery) {
    const std::string background = csgOf("mesh_repair() { cube(2); %cube(9); }");
    const std::string ghost = csgOf("mesh_repair() difference() { cube(2); #translate([1,1,1]) cube(9); }");
    const std::string empty = csgOf("mesh_repair() { cube(0); cube(2); }");
    EXPECT_NEAR(volumeOf(background), 8, 1e-6) << background;
    EXPECT_NEAR(volumeOf(ghost), 7, 1e-6) << ghost;
    EXPECT_NEAR(volumeOf(empty), 8, 1e-6) << empty;
    for (const std::string& text : {background, ghost, empty}) EXPECT_EQ(count(text, "polyhedron("), 1u) << text;
}

TEST(BcovExportCsg, AnOpenShellIsWrittenAsItsTriangles) {
    EXPECT_EQ(csgOf("minkowski_difference() polyhedron([[0,0,0],[1,0,0],[0,1,0]], [[0,1,2]]);"),
              "polyhedron(points = [[0, 0, 0], [1, 0, 0], [0, 1, 0]], faces = [[0, 1, 2]], convexity = 10);\n");
}

TEST(BcovExportCsg, AColourInsideAFinishedShapeIsWritten) {
    const std::string inside = csgOf("simplify() color(\"red\") cube(1);");
    EXPECT_EQ(inside.rfind("color([1, 0, 0, 1]) {\n\tpolyhedron(", 0), 0u) << inside;
    // One outside is written once, by the color() itself.
    EXPECT_EQ(count(csgOf("color(\"red\") roof() square(4);"), "color("), 1u);
}

TEST(BcovExportCsg, ACornerKeptOncePerFaceIsOnePoint) {
    std::vector<std::unique_ptr<CSGNode>> tree;
    tree.push_back(std::make_unique<CSGNode>());
    tree[0]->kind = "import";
    tree[0]->bodies.push_back(solid(box(0, 0, 0, 2, 2, 2).CalculateNormals(0)));
    ASSERT_GT(tree[0]->bodies[0].body->GetMeshGL64().NumVert(), 8u);
    const std::string text = csgText(tree);
    const std::string points = text.substr(0, text.find("faces"));
    EXPECT_EQ(count(points, "["), 8u + 1) << text;
    EXPECT_NEAR(volumeOf(text), 8, 1e-6);
}

TEST(BcovExportCsg, AFinishedShapeOfAnotherColourSaysWhich) {
    // As a file with its own colours, imported inside a color(), and a body with nothing in it.
    std::vector<std::unique_ptr<CSGNode>> tree;
    tree.push_back(std::make_unique<CSGNode>());
    tree[0]->kind = "import";
    tree[0]->params["color"] = Value{makeList({Value{1.0}, Value{0.0}, Value{0.0}, Value{1.0}})};
    tree[0]->bodies = {ColoredBody{}, solid(box(0, 0, 0, 1, 1, 1), kRed), solid(box(2, 0, 0, 1, 1, 1), kBlue)};
    const std::string text = csgText(tree);
    EXPECT_EQ(count(text, "polyhedron("), 2u) << text;
    EXPECT_EQ(count(text, "color("), 1u) << text;
    EXPECT_NE(text.find("color([0, 0, 1, 1])"), std::string::npos) << text;
}

TEST(BcovExportCsg, PathsThatCancelOutLeaveNoOutline) {
    // Drawn twice, a path is inside an even number of outlines.
    const std::string code = "polygon([[0,0],[4,0],[0,4]], paths=[[0,1,2],[0,1,2]]);";
    const Evaluated drawn = evalSrc(code);
    for (const ColoredBody& b : drawn.bodies) EXPECT_TRUE(!b.section || b.section->IsEmpty());
    const std::string text = csgOf(code + " square(1);");
    EXPECT_EQ(text, "union();\nsquare(size = [1, 1], center = false);\n");
}

TEST(BcovExportCsg, AColourThatCannotBeReadChangesNothing) {
    EXPECT_EQ(csgOf("color(\"nosuch\") cube(1);"), "cube(size = [1, 1, 1], center = false);\n");
}

TEST(BcovExportCsg, EachAxisOfAnExtrusionsScaleAndSlantIsWritten) {
    EXPECT_NE(csgOf("linear_extrude(2, scale=[1,2]) square(1);").find("scale = [1, 2]"), std::string::npos);
    // `v` leans the extrusion: half a unit sideways per unit up.
    EXPECT_EQ(csgOf("linear_extrude(v=[0,1,2]) square(1);").rfind("multmatrix([[1, 0, 0, 0], [0, 1, 0.5, 0], ", 0), 0u);
    EXPECT_EQ(csgOf("linear_extrude(v=[1,0,2]) square(1);").rfind("multmatrix([[1, 0, 0.5, 0], [0, 1, 0, 0], ", 0), 0u);
}

TEST(BcovExportCsg, AnExplicitFnKeepsACurveEditableDespiteFe) {
    // $fn wins over $fe, so the side count does not hang on the outline.
    const std::string text = csgOf("rotate_extrude($fe=0.05, $fn=8) translate([2,0]) square(1);");
    EXPECT_EQ(text.rfind("rotate_extrude(angle = 360, ", 0), 0u) << text;
    EXPECT_NE(text.find("$fn = 8"), std::string::npos) << text;
}

TEST(BcovExportCsg, AFileThatCannotBeWrittenIsAnError) {
    const fs::path dir = tempPath("dir");
    fs::create_directory(dir);
    const Evaluated e = evalSrc("cube(1);");
    const std::string error = thrown([&] { writeCsg(dir.string(), e.tree); });
    fs::remove(dir);
    EXPECT_EQ(error, "Could not open '" + dir.string() + "' for writing");
}
