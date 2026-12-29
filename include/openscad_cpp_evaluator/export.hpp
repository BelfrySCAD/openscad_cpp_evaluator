#pragma once

#include "openscad_cpp_evaluator/colored_body.hpp"
#include "openscad_cpp_evaluator/csg_node.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace oscadeval {

// The colour every object falls back to when the script gave none.
inline constexpr std::array<float, 4> kDefaultExportColor = {0.8f, 0.8f, 0.8f, 1.0f};

// One object in a file format that can hold more than one -- 3MF, OBJ,
// VRML, X3D. `triColors` is empty for the ordinary flat-coloured object,
// or one RGBA per triangle when the surface came out of a multi-colour CSG
// merge (see splitBodiesForExport).
struct ExportObject {
    std::vector<float> verts;   // xyz triples
    std::vector<uint32_t> tris; // vertex-index triples
    std::array<float, 4> color = kDefaultExportColor;
    std::vector<std::array<float, 4>> triColors;
    // export_as()'s name, numbered "name_1", "name_2", ... when the part
    // comes out as several objects. Empty for geometry no export_as()
    // named; each writer then names it as it always has.
    std::string name;
    // The export_as() path of the part this object belongs to, outermost
    // first: empty for a top-level object, else a component of that part
    // (only 3MF writes the nesting; the other writers use `name` alone).
    std::vector<std::string> owners;
};

// The implicit top-level union, cut into objects that never overlap.
//
// Top level in OpenSCAD is an implicit union, so `cube(100); cube(100,
// center=true);` is ONE solid -- writing the bodies as they arrive put both
// cubes in the file separately, overlapping, with their interior faces
// intact. Three rules, in order:
//
//   1. Union, never concatenate. Concatenating is only right while the
//      bodies are disjoint; where two touch, each writes its own copy of
//      the shared face and the result is non-manifold.
//   2. One object per colour, and no two objects share volume. Where
//      differently-coloured solids overlap the LATER one owns the shared
//      volume and the earlier is notched around it -- painter's order, so
//      `color("red") body(); color("blue") detail();` leaves the detail
//      whole. Only the invisible interior is affected: the visible surface
//      is identical either way.
//   3. One object per connected component -- OPTIONAL, and off by default.
//      Rules 1 and 2 are about correctness; this one is presentation, and
//      it is the one that diverges from OpenSCAD, which writes a single
//      object however many disjoint pieces the model has. Splitting turned
//      `cube(10); translate([20,0,0]) cube(10);` into two 3MF objects and a
//      multiboard tile into hundreds, which slicers list individually and
//      Prusa Slicer complains about (issue #319). Ask for it when separate
//      pieces are what you want; leave it off to match OpenSCAD.
//
// A body Manifold rejected (an open shell is not a solid) can take part in
// none of that: it keeps its own triangles and its own object, and its
// 1-based index is appended to `openParts` for the caller to warn about.
// The dimension OpenSCAD's render gives these top-level bodies: that of the
// first one with geometry (2 or 3), or 0 for none.
int topLevelDimension(const std::vector<ColoredBody>& bodies);

// OpenSCAD's render warnings for a top level that mixes 2D and 3D; export
// writes only the first object's dimension.
std::vector<std::string> mixedDimensionWarnings(const std::vector<ColoredBody>& bodies);

std::vector<ExportObject> splitBodiesForExport(const std::vector<ColoredBody>& bodies,
                                                std::vector<int>* openParts = nullptr,
                                                bool splitComponents = false,
                                                bool splitColors = true);

// Writes a binary STL: composes every body's mesh into one solid (bodies
// with no `.body` -- 2D-only sections -- or an empty Manifold are
// skipped), per-triangle normals computed from vertex winding. Mirrors
// export.py's write_stl exactly (80-byte zero header, uint32 LE triangle
// count, 50 bytes/triangle: 3x float32 normal, 3x3 float32 vertices,
// uint16 attr=0). Throws std::runtime_error if there's no 3D geometry to
// export, or if the file can't be opened for writing.
//
// 3MF and format-from-extension dispatch land in Phase 5 per the plan's
// phased build order.
// One message per body that is not a closed manifold solid, ready to print.
// Empty when everything is sound.
//
// Returned rather than logged so each front end can surface it its own way,
// and so export.cpp needs no logging dependency. Nothing here refuses to
// write: a deliberately open surface is a legitimate thing to export, and
// silently blocking a save would be worse than an honest warning.
std::vector<std::string> checkExportBodies(const std::vector<ColoredBody>& bodies);

void writeStl(const std::string& path, const std::vector<ColoredBody>& bodies);

// Wavefront OBJ: one `o` group per object, `usemtl` naming a material in a
// companion .mtl written alongside (so an OBJ export produces TWO files).
// A multi-coloured surface becomes runs of faces with a `usemtl` between
// them, in triangle order -- the only per-face colour OBJ has.
void writeObj(const std::string& path, const std::vector<ExportObject>& objects);

// Binary little-endian PLY, one flat mesh with per-vertex colour. PLY has
// no object concept, so the objects are concatenated; an object carrying
// per-triangle colour is unwelded (three vertices per triangle), since a
// vertex shared by two differently-coloured triangles has no single answer.
void writePly(const std::string& path, const std::vector<ExportObject>& objects);

// VRML97 ("#VRML V2.0 utf8"), one Shape per object. Per-face colour rides
// on a Color node with `colorPerVertex FALSE`. Neither this nor X3D can
// carry per-triangle alpha, so the object's base alpha applies to the whole
// shape through Material.transparency (which is 1 - alpha).
void writeVrml(const std::string& path, const std::vector<ExportObject>& objects);

// X3D 3.3, Interchange profile -- the XML encoding of what writeVrml emits,
// node for node. Interchange is the accurate claim: per Annex B it is
// Geometry3D level 2 (IndexedFaceSet), Rendering level 3 (Coordinate,
// Color) and Shape level 1 (Appearance, Material), exactly the nodes used.
void writeX3d(const std::string& path, const std::vector<ExportObject>& objects);

// AMF 1.1. XML like X3D, but its colour lives on the <volume>, not the
// face: a mesh holds one vertex list and one <volume> per material. An
// object whose triangles are not all one colour therefore becomes several
// volumes -- which is what a multimaterial slicer reads as separate
// materials to assign to tools.
void writeAmf(const std::string& path, const std::vector<ExportObject>& objects);

// 3MF: one mesh object + a base-color colorgroup per body (skipping empty
// bodies), written as a DEFLATE-compressed ZIP (writeDeflateZip, see
// zip_stored.hpp) -- the XML is highly compressible, so storing it would
// make the file several times larger for nothing. An entry that does not
// actually shrink is stored raw, as any ZIP writer would.
// Mirrors export.py's write_3mf's XML shape exactly (core + material
// namespaces, %.6g vertex formatting); throws std::runtime_error if there's
// no geometry to export. An object with `owners` is a component of its
// export_as() part, written as an object of <components>; only top-level
// objects get a <build> item.
void writeThreeMf(const std::string& path, const std::vector<ExportObject>& objects);

// -- 2D ------------------------------------------------------------------

// Options for the SVG writer, named and defaulted after OpenSCAD's own
// `-O export-svg/...` set. `stroke`/`strokeWidth` are not purely cosmetic:
// half the stroke width pads the page, so turning the stroke off shrinks
// the document.
struct ExportSvgOptions {
    bool fill = false;
    std::string fillColor = "white";
    bool stroke = true;
    std::string strokeColor = "black";
    double strokeWidth = 0.35;
};

// SVG 1.1, 1 unit = 1 mm: one <path> per body with all its contours in it, on
// a page that is the model's bounds (and half the stroke round them) in whole
// millimetres. Throws std::runtime_error if the model is 3D.
void writeSvg(const std::string& path, const std::vector<ColoredBody>& bodies,
              const ExportSvgOptions& opts = {});

// DXF: each contour a closed LWPOLYLINE on layer 0, or a LINE if it has two
// points. Coordinates are written in full, as the file may drive a cutter.
// Throws as writeSvg does.
void writeDxf(const std::string& path, const std::vector<ColoredBody>& bodies);

// Options for the PDF writer, named and defaulted after OpenSCAD's own
// `-O export-pdf/...` set.
struct ExportPdfOptions {
    enum class Paper { A6, A5, A4, A3, Letter, Legal, Tabloid };
    // AUTO picks landscape when the model is wider than it is tall.
    enum class Orientation { Portrait, Landscape, Auto };

    Paper paper = Paper::A4;
    Orientation orientation = Orientation::Portrait;
    // The ruler, its labels and the caption that explains them. This is
    // what makes a printed page a measuring tool rather than a plot, and
    // is why the format was asked for at all.
    bool showScale = true;
    bool showScaleMsg = true;
    bool showGrid = false;
    double gridSize = 10.0;
    // Drawn top-left when set. The DESIGN's name -- the writer has no
    // way to know it, so a caller that wants it must pass it.
    bool showFilename = false;
    std::string designFilename;
    bool fill = false;
    std::string fillColor = "black";
    bool stroke = true;
    std::string strokeColor = "black";
    double strokeWidth = 0.35;
    bool addMetaData = true;
    std::string metaTitle;
    std::string metaAuthor;
    std::string metaSubject;
    std::string metaKeywords;
};

// "a4"/"letter"/... (case-insensitive) -> Paper. Returns false for a name
// it does not know, leaving `out` untouched.
bool paperFromName(const std::string& name, ExportPdfOptions::Paper& out);
// "portrait"/"landscape"/"auto" -> Orientation, same contract.
bool orientationFromName(const std::string& name, ExportPdfOptions::Orientation& out);

// PDF 1.4: one page of a fixed size, the model at its true size in the middle,
// and a ruler in the model's coordinates to check a print by. Returns the
// warnings to surface; throws std::runtime_error if the model is not 2D, there
// is nothing to draw, or the file cannot be opened.
std::vector<std::string> writePdf(const std::string& path, const std::vector<ColoredBody>& bodies,
                                   const ExportPdfOptions& opts = {});

// -- one entry point ------------------------------------------------------

// POV-Ray's camera, as OpenSCAD's viewport states it: $vpt, $vpr, $vpd and
// the field of view. Without one the scene is framed from the model's
// bounding box, as OpenSCAD frames it when it has no camera to pass.
struct ExportPovCamera {
    double vpt[3] = {0, 0, 0};
    double vpr[3] = {0, 0, 0};
    double distance = 0;
    double fov = 22.5;
};

struct ExportPovOptions {
    std::optional<ExportPovCamera> camera;
};

// POV-Ray scene description. Every object splitBodiesForExport produces is
// one mesh2 -- a welded vertex list, a texture per colour, and a texture
// index per triangle, so per-triangle colour needs no unwelding -- with
// inside_vector, which makes it a SOLID to POV-Ray (refraction, CSG). The
// rest of the scene (material, lights, default camera) is spec section F2.
// Colour is rgbf with filter = 1 - alpha. Numbers are the shortest text that
// round-trips, in the classic locale.
void writePov(const std::string& path, const std::vector<ExportObject>& objects,
              const ExportPovOptions& opts = {});

struct ExportOptions {
    // Empty means "decide from the path's extension".
    std::string format;
    // .stl only; binary otherwise.
    bool asciiStl = false;
    // Remove zero-area faces before writing the single-mesh formats. They
    // break no topology, but slicers commonly discard them and are then
    // left with the holes their removal opens.
    bool stripSlivers = true;
    // Rule 3 of splitBodiesForExport: give every disconnected piece its own
    // object in the multi-object formats (3MF, AMF, OBJ, PLY, VRML, X3D).
    // Off matches OpenSCAD, which writes one object per colour however many
    // pieces it is in; see that function's own comment for why the default
    // moved here.
    bool splitComponents = false;
    // Rule 2 of splitBodiesForExport: one object per colour. That is what
    // a MULTI-MATERIAL print wants -- each colour becomes something the
    // slicer assigns to a filament. Turn it off for a single-material
    // print, which wants one welded solid instead: no seams between
    // colour regions, and no per-triangle colour it has no use for.
    bool splitColors = true;
    // .svg only.
    ExportSvgOptions svg;
    // .pdf only.
    ExportPdfOptions pdf;
    // .pov only.
    ExportPovOptions pov;
    // .csg only, and required there: the generated tree the bodies came from
    // (Evaluator::csgTree). Borrowed for the call.
    const std::vector<std::unique_ptr<CSGNode>>* csgTree = nullptr;
};

// Writes `bodies` to `path`, choosing the writer from the extension (or
// opts.format) and applying the same repair/verification policy the GUI
// used to apply itself. Returns the warnings to surface -- open shells,
// mesh problems, sliver removal -- rather than logging them, so each front
// end can present them its own way.
//
// Nothing here refuses to write: a deliberately open surface is a
// legitimate export, and blocking a save the user asked for would be worse
// than saying so. Throws std::runtime_error only when there is no geometry
// at all, the format is unknown, or the file cannot be opened.
std::vector<std::string> exportModel(const std::string& path, const std::vector<ColoredBody>& bodies,
                                      const ExportOptions& opts = {});

// Writes the tree back out as OpenSCAD source, in the layout of OpenSCAD's own
// .csg export: every call resolved to plain numbers, transforms as
// multmatrix(). Unlike every other format it keeps the shapes exact, so
// FreeCAD, which reads .csg, can build true cylinders and save STEP. A node
// keepsBodiesForCsg() names is written as its finished mesh or outline
// instead. Returns the warnings to surface.
std::vector<std::string> writeCsg(const std::string& path, const std::vector<std::unique_ptr<CSGNode>>& tree);

// True for a generated node OpenSCAD or FreeCAD could not rebuild from its
// arguments -- our own extensions, and anything that reads a font or a file.
// generateTree() leaves these nodes their bodies, for writeCsg().
bool keepsBodiesForCsg(const CSGNode& node);

// Drops everything writeCsg() does not read, for a host that keeps the tree
// from render to export.
void trimCsgTree(std::vector<std::unique_ptr<CSGNode>>& tree);

// The extensions exportModel understands, lower-case and dot-prefixed.
const std::vector<std::string>& exportExtensions();

} // namespace oscadeval
