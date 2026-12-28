#include "openscad_cpp_evaluator/export.hpp"
#include "openscad_cpp_parser/utf8_path.hpp"

#include "openscad_cpp_evaluator/always.hpp"
#include "openscad_cpp_evaluator/mesh_check.hpp"

#include "openscad_cpp_evaluator/css_colors.hpp"
#include "openscad_cpp_evaluator/zip_stored.hpp"

#include <manifold/manifold.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <locale>
#include <map>
#include <sstream>
#include <optional>
#include <set>
#include <stdexcept>

namespace oscadeval {

namespace {

std::optional<manifold::MeshGL> composeMesh(const std::vector<ColoredBody>& bodies) {
    std::vector<manifold::Manifold> manifolds;
    for (const auto& b : bodies) {
        if (b.body && !b.body->IsEmpty()) manifolds.push_back(*b.body);
    }
    if (manifolds.empty()) return std::nullopt;
    manifold::MeshGL mesh = unionWelded(std::move(manifolds)).GetMeshGL();
    return mesh.triVerts.empty() ? std::nullopt : std::optional(std::move(mesh));
}

struct Vec3f {
    float x, y, z;
};

Vec3f sub(const Vec3f& a, const Vec3f& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3f cross(const Vec3f& a, const Vec3f& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vec3f normalized(const Vec3f& v) {
    const float len = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (len <= 0.0f) return {0.0f, 0.0f, 0.0f};
    return {v.x / len, v.y / len, v.z / len};
}

// printf's %.6g, whatever the locale: a comma would break every text format.
std::string formatG6(float v) {
    char buf[32];
    return {buf, std::to_chars(buf, buf + sizeof buf, static_cast<double>(v), std::chars_format::general, 6).ptr};
}

// ponytail: writes raw host-endian bytes for float/uint32/uint16, assuming
// a little-endian host -- true for every realistic deployment target
// (x86_64/ARM64 on macOS/Linux/Windows). Upgrade to explicit byte-swapping
// if a big-endian target ever matters.
template <typename T>
void writeRaw(std::ofstream& out, T v) {
    out.write(reinterpret_cast<const char*>(&v), sizeof(v));
}

} // namespace

void writeStl(const std::string& path, const std::vector<ColoredBody>& bodies) {
    std::optional<manifold::MeshGL> mesh = composeMesh(bodies);
    if (!mesh) throw std::runtime_error("No geometry to export");

    const auto vertexAt = [&](uint32_t vertIndex) -> Vec3f {
        const size_t base = static_cast<size_t>(vertIndex) * mesh->numProp;
        return {mesh->vertProperties[base], mesh->vertProperties[base + 1], mesh->vertProperties[base + 2]};
    };

    const size_t triCount = mesh->triVerts.size() / 3;

    std::ofstream out(oscad::pathFromUtf8(path), std::ios::binary);
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");

    char header[80] = {};
    out.write(header, sizeof(header));
    writeRaw(out, static_cast<uint32_t>(triCount));

    for (size_t t = 0; t < triCount; ++t) {
        const uint32_t i0 = mesh->triVerts[t * 3 + 0];
        const uint32_t i1 = mesh->triVerts[t * 3 + 1];
        const uint32_t i2 = mesh->triVerts[t * 3 + 2];
        const Vec3f v0 = vertexAt(i0), v1 = vertexAt(i1), v2 = vertexAt(i2);
        const Vec3f normal = normalized(cross(sub(v1, v0), sub(v2, v0)));

        writeRaw(out, normal.x);
        writeRaw(out, normal.y);
        writeRaw(out, normal.z);
        writeRaw(out, v0.x);
        writeRaw(out, v0.y);
        writeRaw(out, v0.z);
        writeRaw(out, v1.x);
        writeRaw(out, v1.y);
        writeRaw(out, v1.z);
        writeRaw(out, v2.x);
        writeRaw(out, v2.y);
        writeRaw(out, v2.z);
        writeRaw(out, static_cast<uint16_t>(0));
    }
}

// An export_as() name as XML attribute or element text.
static std::string xmlEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            default: out += c;
        }
    }
    return out;
}

void writeObj(const std::string& path, const std::vector<ExportObject>& objects) {
    // OBJ carries no colour of its own: `usemtl` names an entry in a .mtl
    // sitting next to the .obj, so an OBJ export writes TWO files. A reader
    // that ignores the mtllib still gets correct geometry.
    const size_t dot = path.find_last_of('.');
    const size_t slash = path.find_last_of("/\\");
    const bool hasExt = dot != std::string::npos && (slash == std::string::npos || dot > slash);
    const std::string mtlPath = (hasExt ? path.substr(0, dot) : path) + ".mtl";
    std::string mtlName = mtlPath;
    if (slash != std::string::npos) mtlName = mtlPath.substr(slash + 1);

    // One material per distinct colour, first-seen order -- counting every
    // colour a per-triangle object uses, not just its base.
    std::vector<std::array<float, 4>> materials;
    const auto materialFor = [&](const std::array<float, 4>& c) {
        for (size_t i = 0; i < materials.size(); ++i) {
            if (materials[i] == c) return i;
        }
        materials.push_back(c);
        return materials.size() - 1;
    };
    for (const ExportObject& o : objects) {
        if (o.triColors.empty()) {
            materialFor(o.color);
        } else {
            for (const auto& c : o.triColors) materialFor(c);
        }
    }

    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    if (!materials.empty()) out << "mtllib " << mtlName << "\n\n";

    size_t offset = 1; // OBJ vertex indices are 1-based and file-global
    size_t objIndex = 0;
    for (const ExportObject& o : objects) {
        ++objIndex;
        if (o.name.empty()) {
            out << "o object_" << objIndex << "\n";
        } else {
            // An OBJ name runs to the end of the line, and readers split it
            // at whitespace.
            std::string name = o.name;
            for (char& c : name)
                if (std::isspace(static_cast<unsigned char>(c))) c = '_';
            out << "o " << name << "\n";
        }
        const size_t vertCount = o.verts.size() / 3;
        for (size_t v = 0; v < vertCount; ++v) {
            out << "v " << formatG6(o.verts[v * 3]) << " " << formatG6(o.verts[v * 3 + 1]) << " "
                << formatG6(o.verts[v * 3 + 2]) << "\n";
        }
        const size_t triCount = o.tris.size() / 3;
        if (o.triColors.empty()) {
            out << "usemtl color_" << (materialFor(o.color) + 1) << "\n";
            for (size_t t = 0; t < triCount; ++t) {
                out << "f " << (o.tris[t * 3] + offset) << " " << (o.tris[t * 3 + 1] + offset) << " "
                    << (o.tris[t * 3 + 2] + offset) << "\n";
            }
        } else {
            // A multi-coloured surface becomes runs of faces with a usemtl
            // between them, emitted in triangle order and only when the
            // colour actually changes, so the face order still matches
            // every other format's.
            size_t current = static_cast<size_t>(-1);
            for (size_t t = 0; t < triCount; ++t) {
                const size_t m = materialFor(o.triColors[t]);
                if (m != current) {
                    out << "usemtl color_" << (m + 1) << "\n";
                    current = m;
                }
                out << "f " << (o.tris[t * 3] + offset) << " " << (o.tris[t * 3 + 1] + offset) << " "
                    << (o.tris[t * 3 + 2] + offset) << "\n";
            }
        }
        out << "\n";
        offset += vertCount;
    }
    out.close();

    if (materials.empty()) return;
    std::ofstream mtl(oscad::pathFromUtf8(mtlPath));
    if (!mtl) throw std::runtime_error("Could not open '" + mtlPath + "' for writing");
    for (size_t i = 0; i < materials.size(); ++i) {
        const auto& c = materials[i];
        mtl << "newmtl color_" << (i + 1) << "\n";
        mtl << "Kd " << formatG6(std::clamp(c[0], 0.0f, 1.0f)) << " " << formatG6(std::clamp(c[1], 0.0f, 1.0f)) << " "
            << formatG6(std::clamp(c[2], 0.0f, 1.0f)) << "\n";
        // d is opacity, not transparency -- 1 is solid.
        if (c[3] < 1.0f) mtl << "d " << formatG6(std::clamp(c[3], 0.0f, 1.0f)) << "\n";
        mtl << "\n";
    }
}

namespace {

std::string hexColor(const std::array<float, 4>& rgba) {
    const auto clamp255 = [](float c) {
        const int v = static_cast<int>(std::lround(c * 255.0f));
        return static_cast<uint8_t>(std::clamp(v, 0, 255));
    };
    char buf[16];
    std::snprintf(buf, sizeof(buf), "#%02X%02X%02X%02X", clamp255(rgba[0]), clamp255(rgba[1]), clamp255(rgba[2]),
                  clamp255(rgba[3]));
    return std::string(buf);
}

std::vector<uint8_t> toBytes(const std::string& s) { return std::vector<uint8_t>(s.begin(), s.end()); }

} // namespace

void writeThreeMf(const std::string& path, const std::vector<ExportObject>& objects) {
    std::string resources;
    std::string build;
    int nextId = 1;
    bool any = false;
    // Nested export_as() parts: each owner path's component object ids, and
    // the paths in first-seen order (every prefix is a group too).
    std::map<std::vector<std::string>, std::vector<int>> components;
    std::vector<std::vector<std::string>> groups;
    // Each nested mesh: its top-level part, object id and name, for the
    // slicer part names below.
    struct PartName {
        std::string top;
        int id;
        std::string name;
    };
    std::vector<PartName> partNames;
    std::string settings;

    for (const ExportObject& o : objects) {
        const size_t triCount = o.tris.size() / 3;
        if (triCount == 0) continue;

        const int colorGroupId = nextId++;
        std::vector<std::string> palette;      // distinct colours, first-seen
        std::vector<size_t> triPalette;        // one palette index per triangle
        if (o.triColors.empty()) {
            palette.push_back(hexColor(o.color));
        } else {
            // 3MF's own model is per-triangle SURFACE colour -- the spec is
            // explicit that colour describes the surface, not the
            // distribution of material through the volume -- so a body whose
            // surface came out of a multi-colour CSG merge needs no volume
            // split to be written faithfully.
            triPalette.reserve(triCount);
            for (const auto& c : o.triColors) {
                const std::string h = hexColor(c);
                auto it = std::find(palette.begin(), palette.end(), h);
                if (it == palette.end()) {
                    triPalette.push_back(palette.size());
                    palette.push_back(h);
                } else {
                    triPalette.push_back(static_cast<size_t>(it - palette.begin()));
                }
            }
        }

        resources += "<m:colorgroup id=\"" + std::to_string(colorGroupId) + "\">";
        for (const std::string& h : palette) resources += "<m:color color=\"" + h + "\"/>";
        resources += "</m:colorgroup>";

        const int objectId = nextId++;
        resources += "<object id=\"" + std::to_string(objectId) + "\" type=\"model\"";
        if (!o.name.empty()) resources += " name=\"" + xmlEscape(o.name) + "\"";
        resources += " pid=\"" +
                     std::to_string(colorGroupId) + "\" pindex=\"0\"><mesh><vertices>";
        const size_t vertCount = o.verts.size() / 3;
        for (size_t v = 0; v < vertCount; ++v) {
            resources += "<vertex x=\"" + formatG6(o.verts[v * 3]) + "\" y=\"" + formatG6(o.verts[v * 3 + 1]) +
                         "\" z=\"" + formatG6(o.verts[v * 3 + 2]) + "\"/>";
        }
        resources += "</vertices><triangles>";
        for (size_t t = 0; t < triCount; ++t) {
            resources += "<triangle v1=\"" + std::to_string(o.tris[t * 3 + 0]) + "\" v2=\"" +
                         std::to_string(o.tris[t * 3 + 1]) + "\" v3=\"" + std::to_string(o.tris[t * 3 + 2]) + "\"";
            // p1 alone applies to the whole triangle -- the spec requires
            // p2/p3 to be either absent or equal to it, so the shorter form
            // is the correct one for a flat-shaded face.
            if (!triPalette.empty()) {
                resources += " pid=\"" + std::to_string(colorGroupId) + "\" p1=\"" + std::to_string(triPalette[t]) + "\"";
            }
            resources += "/>";
        }
        resources += "</triangles></mesh></object>";

        any = true;
        if (o.owners.empty()) {
            build += "<item objectid=\"" + std::to_string(objectId) + "\"/>";
            continue;
        }
        components[o.owners].push_back(objectId);
        partNames.push_back({o.owners[0], objectId, o.name});
        for (size_t n = 1; n <= o.owners.size(); ++n) {
            std::vector<std::string> g(o.owners.begin(), o.owners.begin() + n);
            if (std::find(groups.begin(), groups.end(), g) == groups.end()) groups.push_back(std::move(g));
        }
    }

    // Deepest first, so a group's components are all written (3MF wants an
    // object defined before it is referenced) and known before it is. The
    // identity transform is right: every mesh is already in world space.
    std::stable_sort(groups.begin(), groups.end(),
                     [](const auto& a, const auto& b) { return a.size() > b.size(); });
    for (const std::vector<std::string>& g : groups) {
        const int objectId = nextId++;
        resources += "<object id=\"" + std::to_string(objectId) + "\" type=\"model\" name=\"" +
                     xmlEscape(g.back()) + "\"><components>";
        for (int id : components[g]) resources += "<component objectid=\"" + std::to_string(id) + "\"/>";
        resources += "</components></object>";
        if (g.size() == 1) {
            build += "<item objectid=\"" + std::to_string(objectId) + "\"/>";
            // OrcaSlicer / Bambu Studio flatten a componented object into one
            // object of parts and name the parts from this file only (they
            // ignore the component objects' own names): the object by its
            // build item's id, each part by its mesh's object id, however
            // deep. Names only; the rest of their settings keep defaults.
            settings += "  <object id=\"" + std::to_string(objectId) + "\">\n    <metadata key=\"name\" value=\"" +
                        xmlEscape(g[0]) + "\"/>\n";
            for (const PartName& p : partNames)
                if (p.top == g[0])
                    settings += "    <part id=\"" + std::to_string(p.id) +
                                "\" subtype=\"normal_part\">\n      <metadata key=\"name\" value=\"" + xmlEscape(p.name) +
                                "\"/>\n    </part>\n";
            settings += "  </object>\n";
        } else components[std::vector<std::string>(g.begin(), g.end() - 1)].push_back(objectId);
    }

    if (!any) throw std::runtime_error("No geometry to export");

    const std::string model = "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>\n"
                               "<model unit=\"millimeter\" xml:lang=\"en-US\" "
                               "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\" "
                               "xmlns:m=\"http://schemas.microsoft.com/3dmanufacturing/material/2015/02\">"
                               "<resources>" +
                               resources + "</resources><build>" + build + "</build></model>";

    static const std::string kContentTypes =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
        "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
        "<Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>"
        "</Types>";
    static const std::string kRels = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                                      "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
                                      "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" "
                                      "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/>"
                                      "</Relationships>";

    std::vector<ZipEntry> entries = {
        {"[Content_Types].xml", toBytes(kContentTypes)},
        {"_rels/.rels", toBytes(kRels)},
        {"3D/3dmodel.model", toBytes(model)},
    };
    // Only a file with nested parts has one, so an unnested file is unchanged.
    if (!settings.empty())
        entries.push_back({"Metadata/model_settings.config",
                           toBytes("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<config>\n" + settings + "</config>\n")});
    writeDeflateZip(path, entries);
}

std::vector<std::string> checkExportBodies(const std::vector<ColoredBody>& bodies) {
    std::vector<std::string> out;
    size_t n = 0;
    for (const auto& b : bodies) {
        ++n;
        if (!b.body || b.body->IsEmpty()) continue;
        const MeshDiagnosis d = checkMesh(b.body->GetMeshGL());
        if (OSCAD_ALWAYS(d.ok())) continue;  // Manifold keeps every solid closed; one it cannot is empty
        out.push_back("part " + std::to_string(n) + " is not a closed manifold solid -- "
                      + d.summary());
    }
    return out;
}


// -- the object split -----------------------------------------------------

// Ported from BelfrySCAD's exporters.py, which was where the colour and
// mesh-repair rules had been worked out; that module is now a shim over
// this. Behaviour is meant to be identical, including the parts that look
// like details but are not -- see the bounding-box skip below.

namespace {

bool isExportable(const ColoredBody& b) {
    // `%` is scenery: drawn so other things can be lined up against it, and
    // excluded from booleans upstream, so letting it reach a file would put
    // geometry there that no boolean ever accounted for.
    // A HighlightGhost is the drawing-only copy of a `#` operand that an
    // operation already merged; exporting it would add the operand twice.
    return b.role != BodyRole::Background && b.role != BodyRole::HighlightGhost;
}

void meshToArrays(const manifold::MeshGL& mesh, std::vector<float>& verts, std::vector<uint32_t>& tris) {
    const size_t numProp = mesh.numProp ? mesh.numProp : 3;
    const size_t vertCount = mesh.vertProperties.size() / numProp;
    verts.clear();
    verts.reserve(vertCount * 3);
    for (size_t v = 0; v < vertCount; ++v) {
        const size_t base = v * numProp;
        verts.push_back(mesh.vertProperties[base]);
        verts.push_back(mesh.vertProperties[base + 1]);
        verts.push_back(mesh.vertProperties[base + 2]);
    }
    tris = mesh.triVerts;
}

bool boxesOverlap(const manifold::Box& ba, const manifold::Box& bb) {
    return !(ba.max.x < bb.min.x || bb.max.x < ba.min.x || ba.max.y < bb.min.y || bb.max.y < ba.min.y ||
             ba.max.z < bb.min.z || bb.max.z < ba.min.z);
}

// A colour key that keeps per-triangle-coloured bodies apart from
// everything, including each other. Their colours index their own triangle
// list, and a union would rewrite that list and lose them.
//
// An export_as() name keys too: a named part is its own object whatever
// the colour options say. With colours not split (`byColor` false), the
// name is all that keys.
struct ColorKey {
    bool perTriangle = false;
    size_t index = 0; // position in `solids`, for the per-triangle case
    bool hasColor = false;
    std::array<float, 4> color{};
    std::optional<std::string> name;
    std::vector<std::string> owners; // export_as() nesting, outermost first
    bool byColor = true;

    bool operator==(const ColorKey& o) const {
        if (name != o.name || owners != o.owners) return false;
        if (!byColor) return true;
        if (perTriangle != o.perTriangle) return false;
        if (perTriangle) return index == o.index;
        if (hasColor != o.hasColor) return false;
        return !hasColor || color == o.color;
    }
};

struct Claimed {
    manifold::Manifold man;
    std::vector<manifold::Manifold> more;   // same key, welded to `man` once all are in
    std::optional<std::array<float, 4>> color;
    // Per-triangle colour by run provenance (see runColors); empty for a
    // body in one colour.
    std::map<uint32_t, std::array<float, 4>> idColor;
    ColorKey key;
};

manifold::Manifold addAll(const std::vector<manifold::Manifold>& parts) {
    if (parts.size() == 1) return parts[0];
    return manifold::Manifold::BatchBoolean(parts, manifold::OpType::Add);
}

} // namespace

// The dimension a render of these top-level bodies has: that of the first
// one with any geometry, as OpenSCAD's root union decides it (isValidDim).
// 0 for nothing at all.
int topLevelDimension(const std::vector<ColoredBody>& bodies) {
    for (const ColoredBody& cb : bodies) {
        if (!isExportable(cb)) continue;
        if (cb.section && !cb.section->IsEmpty()) return 2;
        if (cb.flatPreview) continue;  // an extruded empty section
        if (cb.isDisplayOnly() && !cb.rawMesh->triVerts.empty()) return 3;
        if (cb.body && !cb.body->IsEmpty()) return 3;
    }
    return 0;
}

// OpenSCAD's render warnings for a top level that mixes 2D and 3D, once for
// the mix and once per object it drops. The viewport shows both silently
// (as OpenSCAD's preview does); a file holds only the first object's
// dimension, and these say so.
std::vector<std::string> mixedDimensionWarnings(const std::vector<ColoredBody>& bodies) {
    std::vector<std::string> out;
    const int dim = topLevelDimension(bodies);
    if (dim == 0) return out;
    for (const ColoredBody& cb : bodies) {
        if (!isExportable(cb)) continue;
        int d = 0;
        if (cb.section && !cb.section->IsEmpty()) d = 2;
        else if (!cb.flatPreview && ((cb.isDisplayOnly() && !cb.rawMesh->triVerts.empty()) ||
                                     (cb.body && !cb.body->IsEmpty())))
            d = 3;
        if (d == 0 || d == dim) continue;
        if (out.empty()) out.push_back("Mixing 2D and 3D objects is not supported");
        out.push_back(std::string("Ignoring ") + (d == 3 ? "3D" : "2D") + " child object for " +
                      (dim == 3 ? "3D" : "2D") + " operation");
    }
    return out;
}

// A file has no theme: the stand-ins a renderer draws in its theme's colours
// are written as the colours they stand in for (colored_body.hpp).
static std::vector<std::array<float, 4>> resolveThemeColors(std::vector<std::array<float, 4>> colors) {
    for (auto& c : colors) {
        if (c == kThemeBodyColor) c = kDefaultGeometryColor;
        else if (c == kThemeCutColor) c = kCutFaceColor;
    }
    return colors;
}

// `m` with its triangles regrouped into one run per colour, each run under a
// fresh original ID recorded in `idColor`, so a boolean can scramble the
// triangles and Manifold's run provenance still says what colour each is.
static manifold::Manifold tagRunsByColor(const manifold::Manifold& m,
                                         const std::vector<std::array<float, 4>>& triColors,
                                         const std::array<float, 4>& base,
                                         std::map<uint32_t, std::array<float, 4>>& idColor) {
    // MeshGL64: rebuilt below, and float32 would move every vertex.
    manifold::MeshGL64 mesh = m.GetMeshGL64();
    const size_t n = mesh.triVerts.size() / 3;
    std::vector<std::array<float, 4>> colors;
    std::vector<std::vector<size_t>> groups;
    for (size_t t = 0; t < n; ++t) {
        const std::array<float, 4>& c = triColors.size() == n ? triColors[t] : base;
        auto it = std::find(colors.begin(), colors.end(), c);
        if (it == colors.end()) {
            colors.push_back(c);
            groups.emplace_back();
            it = colors.end() - 1;
        }
        groups[it - colors.begin()].push_back(t);
    }
    std::vector<uint64_t> tris, runIndex, faceID;
    std::vector<uint32_t> runIds;
    tris.reserve(mesh.triVerts.size());
    for (size_t g = 0; g < groups.size(); ++g) {
        runIndex.push_back(tris.size());
        const uint32_t id = manifold::Manifold::ReserveIDs(1);
        idColor[id] = colors[g];
        runIds.push_back(id);
        for (size_t t : groups[g]) {
            for (int k = 0; k < 3; ++k) tris.push_back(mesh.triVerts[3 * t + k]);
            faceID.push_back(mesh.faceID[t]);
        }
    }
    runIndex.push_back(tris.size());
    mesh.triVerts = std::move(tris);
    mesh.runIndex = std::move(runIndex);
    mesh.runOriginalID = std::move(runIds);
    mesh.runTransform.clear();
    mesh.faceID = std::move(faceID);
    mesh.halfedgeTangent.clear();
    return manifold::Manifold(mesh);
}

// Each triangle's colour by Manifold's run provenance: its run's original
// ID in `idColor` (see tagRunsByColor), else `fallback`, which a face a cut
// exposed takes, as it would on a body in one colour. Unlike matching
// triangle lists, this survives any boolean or Decompose: a body cut by an
// overlapping later one used to lose every colour it had.
static std::vector<std::array<float, 4>> runColors(const manifold::MeshGL& mesh,
                                                   const std::map<uint32_t, std::array<float, 4>>& idColor,
                                                   const std::array<float, 4>& fallback) {
    const size_t numTris = mesh.triVerts.size() / 3;
    std::vector<std::array<float, 4>> colors(numTris, fallback);
    for (size_t r = 0; r + 1 < mesh.runIndex.size(); ++r) {
        const auto found = idColor.find(mesh.runOriginalID[r]);
        if (found == idColor.end()) continue;
        for (size_t t = mesh.runIndex[r] / 3; t < std::min<size_t>(mesh.runIndex[r + 1] / 3, numTris); ++t)
            colors[t] = found->second;
    }
    return colors;
}

// What is left of a body cut by a near-copy of itself -- BOSL2's zrot(360)
// is not quite the identity -- is a closed sheet with no volume, which was
// written as an object of its own. Judged by mean thickness rather than
// volume, so a real part however small survives.
// ponytail: a fixed 1e-6 model units; such slivers measure ~1e-10, and the
// thinnest printable wall is ~0.1 mm.
static bool isSliver(const manifold::Manifold& m) {
    return 2 * std::abs(m.Volume()) < 1e-6 * m.SurfaceArea();
}

std::vector<ExportObject> splitBodiesForExport(const std::vector<ColoredBody>& bodies, std::vector<int>* openParts,
                                                bool splitComponents, bool splitColors) {
    struct Solid {
        manifold::Manifold man;
        std::optional<std::array<float, 4>> color;
        std::vector<std::array<float, 4>> triColors;
        std::map<uint32_t, std::array<float, 4>> idColor;   // set from triColors below
        std::vector<uint32_t> tris;
        std::optional<std::string> name;
        std::vector<std::string> owners;
    };

    std::vector<Solid> solids;
    std::vector<ExportObject> loose;

    // A `flatPreview` body is a top-level 2D shape thin-extruded so it can be
    // SEEN (toRenderableBodies). The viewport keeps 2D and 3D side by side,
    // but a file holds what OpenSCAD's render holds: the FIRST object
    // decides the dimension, and a model whose first object is 2D -- or a
    // 2D-only one, which used to be written as a 1-unit slab -- is not a 3D
    // object at all.
    if (topLevelDimension(bodies) == 2) throw std::runtime_error("Current top level object is not a 3D object.");

    int index = 0;
    for (const ColoredBody& cb : bodies) {
        ++index;
        if (!isExportable(cb)) continue;
        if (cb.flatPreview) continue;
        if (cb.isDisplayOnly()) {
            // Manifold rejected this one -- an open shell is not a solid --
            // so it can join no boolean. Its triangles are real geometry the
            // user can see, so they are written as-is and reported.
            ExportObject obj;
            meshToArrays(*cb.rawMesh, obj.verts, obj.tris);
            if (obj.tris.empty()) continue;
            obj.color = cb.color.value_or(kDefaultExportColor);
            if (cb.triColors) obj.triColors = resolveThemeColors(*cb.triColors);
            obj.name = cb.exportName.value_or("");
            obj.owners = cb.exportOwners;
            loose.push_back(std::move(obj));
            if (openParts) openParts->push_back(index);
            continue;
        }
        if (!cb.body || cb.body->IsEmpty()) continue;
        Solid s;
        s.man = *cb.body;
        s.color = cb.color;
        s.name = cb.exportName;
        s.owners = cb.exportOwners;
        if (cb.triColors) s.triColors = resolveThemeColors(*cb.triColors);
        s.tris = s.man.GetMeshGL().triVerts;
        solids.push_back(std::move(s));
    }

    // A named part is one object when any of its bodies carries per-triangle
    // colour (a difference()'s cut faces, a multi-colour union()): the key
    // below gives such a body an object of its own, so the part came out
    // numbered in pieces unless the script wrapped it in union() (#1211).
    // Merged here as union() would, each triangle keeping its colour through
    // Manifold's run provenance. Parts in plain colours still split by colour.
    // ponytail: the merged part takes its first body's place in the painter's
    // order, so a differently-keyed body between its members no longer cuts
    // the later ones.
    {
        std::vector<Solid> merged;
        std::vector<bool> taken(solids.size(), false);
        for (size_t i = 0; i < solids.size(); ++i) {
            if (taken[i]) continue;
            std::vector<size_t> members{i};
            if (solids[i].name)
                for (size_t j = i + 1; j < solids.size(); ++j)
                    if (!taken[j] && solids[j].name == solids[i].name && solids[j].owners == solids[i].owners)
                        members.push_back(j);
            const bool perTri = std::any_of(members.begin(), members.end(),
                                            [&](size_t j) { return !solids[j].triColors.empty(); });
            if (members.size() == 1 || !perTri) {
                taken[i] = true;
                merged.push_back(std::move(solids[i]));
                continue;
            }
            std::map<uint32_t, std::array<float, 4>> idColor;
            std::vector<manifold::Manifold> tagged;
            for (size_t j : members) {
                taken[j] = true;
                tagged.push_back(tagRunsByColor(solids[j].man, solids[j].triColors,
                                                solids[j].color.value_or(kDefaultGeometryColor), idColor));
            }
            Solid s;
            s.man = addAll(tagged);
            s.color = solids[i].color;
            s.name = solids[i].name;
            s.owners = solids[i].owners;
            const manifold::MeshGL mesh = s.man.GetMeshGL();
            s.tris = mesh.triVerts;
            std::vector<std::array<float, 4>> colors = runColors(mesh, idColor, kDefaultGeometryColor);
            if (std::all_of(colors.begin(), colors.end(), [&](const auto& c) { return c == colors.front(); }))
                s.color = colors.empty() ? s.color : std::optional(colors.front());
            else
                s.triColors = std::move(colors);
            if (!s.tris.empty()) merged.push_back(std::move(s));
        }
        solids = std::move(merged);
    }

    // From here on per-triangle colour rides on run provenance, so the cuts
    // and the split into pieces below cannot scramble it.
    if (splitColors)
        for (Solid& s : solids)
            if (!s.triColors.empty())
                s.man = tagRunsByColor(s.man, s.triColors, s.color.value_or(kDefaultGeometryColor), s.idColor);

    std::vector<Claimed> claimedGroups;
    if (!solids.empty()) {
        std::vector<ColorKey> keys;
        keys.reserve(solids.size());
        for (size_t i = 0; i < solids.size(); ++i) {
            ColorKey k;
            k.perTriangle = !solids[i].triColors.empty();
            k.index = i;
            k.hasColor = solids[i].color.has_value();
            if (k.hasColor) k.color = *solids[i].color;
            k.name = solids[i].name;
            k.owners = solids[i].owners;
            k.byColor = splitColors;
            keys.push_back(k);
        }
        // Splitting by colour is for a MULTI-MATERIAL print, where each
        // colour becomes an object the slicer assigns to a filament. A
        // single-material print wants the opposite: one welded solid, with
        // no seams between colour regions for the slicer to treat as
        // separate walls. Unioning everything here (rather than
        // concatenating the per-colour objects afterwards) is what makes
        // touching regions weld instead of leaving coincident faces.
        const bool allSame =
            std::all_of(keys.begin(), keys.end(), [&](const ColorKey& k) { return k == keys[0]; });

        if (allSame) {
            // The common case by far, and it needs no per-body subtraction
            // at all: one colour cannot overlap itself into a different
            // answer.
            std::vector<manifold::Manifold> parts;
            parts.reserve(solids.size());
            for (const Solid& s : solids) parts.push_back(s.man);
            Claimed c;
            c.man = unionWelded(std::move(parts));   // one colour: no wall between its parts
            c.color = solids[0].color;
            // Per-triangle colour cannot survive a weld across colours --
            // the union rebuilds the surface -- and a single-material
            // print has no use for it anyway.
            if (splitColors) c.idColor = solids[0].idColor;
            c.key = keys[0];
            claimedGroups.push_back(std::move(c));
        } else {
            // Reverse order is what makes the LATER body win: by the time
            // an earlier one is reached, everything after it has already
            // taken its volume.
            //
            // Each body is cut by the later ones that actually REACH it, not
            // by a running union of all of them. The running union was
            // quadratic -- it grows to span the whole model, so every one of
            // n subtractions faced O(n) geometry however little the parts
            // really touched, and a 100-body 3MF spent 6.6s on it (#177).
            //
            // The result is identical: a later body whose bounding box is
            // disjoint from this one cannot intersect it, and subtracting a
            // disjoint solid removes no volume. Bounding boxes settle that in
            // nanoseconds, so what is left is proportional to how much the
            // model overlaps rather than to how many parts it has.
            //
            // Skipping the subtraction entirely when nothing overlaps is not
            // just a shortcut: `A - disjoint B` returns A's volume but
            // REORDERS its triangle list, which throws away any per-triangle
            // colours A carried. Most models are mostly disjoint parts, so
            // without this a two-tone body lost its colours the moment any
            // other differently-coloured body existed.
            std::vector<manifold::Box> boxes;
            boxes.reserve(solids.size());
            for (const Solid& s : solids) boxes.push_back(s.man.BoundingBox());

            std::vector<Claimed> owned;
            std::vector<manifold::Manifold> blockers;
            for (size_t n = solids.size(); n-- > 0;) {
                Solid& s = solids[n];
                blockers.clear();
                // A later body of the SAME key is not a blocker: both end up
                // in one object, and (A - B) + B == A + B. Cutting anyway
                // and re-adding leaves zero-width seams where the pieces
                // touch along a line, which a slicer sees as non-manifold
                // edges (open contours).
                for (size_t m = n + 1; m < solids.size(); ++m) {
                    if (keys[m] == keys[n]) continue;
                    if (boxesOverlap(boxes[n], boxes[m])) blockers.push_back(solids[m].man);
                }
                manifold::Manifold piece = s.man;
                if (!blockers.empty()) piece = s.man - addAll(blockers);
                if (piece.IsEmpty() || isSliver(piece)) continue;
                Claimed c;
                c.man = std::move(piece);
                c.color = s.color;
                if (splitColors) c.idColor = s.idColor;
                c.key = keys[n];
                owned.push_back(std::move(c));
            }
            std::reverse(owned.begin(), owned.end());

            // Same-coloured pieces merge into one object; distinct colours
            // stay apart. Insertion-ordered so object order still follows
            // the source.
            for (Claimed& c : owned) {
                auto it = std::find_if(claimedGroups.begin(), claimedGroups.end(),
                                        [&](const Claimed& g) { return g.key == c.key; });
                if (it == claimedGroups.end()) {
                    claimedGroups.push_back(std::move(c));
                } else {
                    it->more.push_back(std::move(c.man));
                }
            }
        }
    }

    std::vector<ExportObject> out;
    for (Claimed& g : claimedGroups) {
        if (!g.more.empty()) {
            g.more.insert(g.more.begin(), std::move(g.man));
            g.man = unionWelded(std::move(g.more));
        }
        // Decompose() is the rule-3 split, and it is opt-in: without it this
        // colour group stays one object however many disjoint pieces it is
        // in, which is what OpenSCAD writes. A named part follows the same
        // option (BelfrySCAD D#1186): split, its pieces are numbered below,
        // so they stay one part by name. A single-component solid comes back
        // as a one-element list either way, so there is no special case.
        std::vector<manifold::Manifold> parts;
        if (splitComponents) parts = g.man.Decompose();
        if (parts.empty()) parts.push_back(g.man);
        for (const manifold::Manifold& part : parts) {
            if (part.IsEmpty() || isSliver(part)) continue;
            ExportObject obj;
            const manifold::MeshGL mesh = part.GetMeshGL();
            meshToArrays(mesh, obj.verts, obj.tris);
            obj.color = g.color.value_or(kDefaultExportColor);
            if (!g.idColor.empty()) {
                std::vector<std::array<float, 4>> colors =
                    runColors(mesh, g.idColor, g.color.value_or(kDefaultGeometryColor));
                if (std::all_of(colors.begin(), colors.end(), [&](const auto& c) { return c == colors.front(); }))
                    obj.color = colors.front();
                else
                    obj.triColors = std::move(colors);
            }
            obj.name = g.key.name.value_or("");
            obj.owners = g.key.owners;
            out.push_back(std::move(obj));
        }
    }
    out.insert(out.end(), std::make_move_iterator(loose.begin()), std::make_move_iterator(loose.end()));

    // A part with nested parts is a group (a 3MF object of components), and
    // its own geometry -- export_as("P") { cube(1); export_as("C") ...; },
    // the cube -- becomes one of its components rather than a sibling,
    // since 3MF forbids a mesh and components in one object.
    std::set<std::vector<std::string>> groups;
    for (const ExportObject& o : out)
        for (size_t n = 1; n <= o.owners.size(); ++n) groups.emplace(o.owners.begin(), o.owners.begin() + n);
    const auto pathOf = [](const ExportObject& o) {
        std::vector<std::string> p = o.owners;
        p.push_back(o.name);
        return p;
    };
    for (ExportObject& o : out)
        if (!o.name.empty() && groups.count(pathOf(o))) o.owners.push_back(o.name);

    // A name that came out as several objects -- disconnected pieces,
    // colours, an open shell beside a solid -- is numbered, so every object
    // in the file is still told apart by name. Counted per part: the same
    // name under two different parents is two parts, not one numbered.
    std::map<std::vector<std::string>, int> total, seen;
    for (const ExportObject& o : out)
        if (!o.name.empty()) ++total[pathOf(o)];
    for (ExportObject& o : out) {
        if (o.name.empty()) continue;
        const std::vector<std::string> p = pathOf(o);
        if (total[p] > 1) o.name += "_" + std::to_string(++seen[p]);
    }
    return out;
}


// -- PLY, VRML, X3D ------------------------------------------------------

void writePly(const std::string& path, const std::vector<ExportObject>& objects) {
    // Flatten first so the header can state the counts up front.
    std::vector<float> verts;
    std::vector<uint8_t> colors;
    std::vector<int32_t> faces;
    for (const ExportObject& o : objects) {
        const size_t vertCount = o.verts.size() / 3;
        const size_t triCount = o.tris.size() / 3;
        const int32_t base = static_cast<int32_t>(verts.size() / 3);
        const auto rgb = [](const std::array<float, 4>& c, int i) {
            return static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(c[i] * 255.0f)), 0, 255));
        };
        if (o.triColors.empty()) {
            verts.insert(verts.end(), o.verts.begin(), o.verts.end());
            for (size_t v = 0; v < vertCount; ++v) {
                colors.push_back(rgb(o.color, 0));
                colors.push_back(rgb(o.color, 1));
                colors.push_back(rgb(o.color, 2));
            }
            for (uint32_t idx : o.tris) faces.push_back(base + static_cast<int32_t>(idx));
        } else {
            // PLY puts colour on vertices, and a vertex shared by two
            // differently-coloured triangles has no single answer -- so an
            // object with per-triangle colour is unwelded: three vertices
            // per triangle, each carrying that triangle's colour. Only the
            // objects that need it pay for it.
            for (size_t t = 0; t < triCount; ++t) {
                for (int k = 0; k < 3; ++k) {
                    const uint32_t vi = o.tris[t * 3 + k];
                    verts.push_back(o.verts[vi * 3]);
                    verts.push_back(o.verts[vi * 3 + 1]);
                    verts.push_back(o.verts[vi * 3 + 2]);
                    colors.push_back(rgb(o.triColors[t], 0));
                    colors.push_back(rgb(o.triColors[t], 1));
                    colors.push_back(rgb(o.triColors[t], 2));
                    // The vertex just pushed. Not faces.size() + base: faces
                    // already holds every earlier object's entries, so that
                    // counted `base` twice and pointed past the vertex list
                    // on any object after the first.
                    faces.push_back(static_cast<int32_t>(verts.size() / 3) - 1);
                }
            }
        }
    }

    std::ofstream out(oscad::pathFromUtf8(path), std::ios::binary);
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out << "ply\n"
        << "format binary_little_endian 1.0\n"
        << "comment Written by BelfrySCAD\n"
        << "element vertex " << (verts.size() / 3) << "\n"
        << "property float x\nproperty float y\nproperty float z\n"
        << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        << "element face " << (faces.size() / 3) << "\n"
        << "property list uchar int vertex_indices\n"
        << "end_header\n";
    for (size_t v = 0; v < verts.size() / 3; ++v) {
        writeRaw(out, verts[v * 3]);
        writeRaw(out, verts[v * 3 + 1]);
        writeRaw(out, verts[v * 3 + 2]);
        out.put(static_cast<char>(colors[v * 3]));
        out.put(static_cast<char>(colors[v * 3 + 1]));
        out.put(static_cast<char>(colors[v * 3 + 2]));
    }
    for (size_t t = 0; t < faces.size() / 3; ++t) {
        out.put(static_cast<char>(3));
        writeRaw(out, faces[t * 3]);
        writeRaw(out, faces[t * 3 + 1]);
        writeRaw(out, faces[t * 3 + 2]);
    }
}

namespace {

// (palette, one index per face) -- empty palette when the object is a
// single flat colour. Shared by VRML and X3D, which are the same scene
// graph in different syntax.
struct FaceColors {
    std::vector<std::array<float, 4>> palette;
    std::vector<size_t> index;
};

FaceColors faceColors(const ExportObject& o) {
    FaceColors fc;
    if (o.triColors.empty()) return fc;
    for (const auto& c : o.triColors) {
        auto it = std::find_if(fc.palette.begin(), fc.palette.end(), [&](const std::array<float, 4>& p) {
            return p[0] == c[0] && p[1] == c[1] && p[2] == c[2];
        });
        if (it == fc.palette.end()) {
            fc.index.push_back(fc.palette.size());
            fc.palette.push_back(c);
        } else {
            fc.index.push_back(static_cast<size_t>(it - fc.palette.begin()));
        }
    }
    return fc;
}

} // namespace

void writeVrml(const std::string& path, const std::vector<ExportObject>& objects) {
    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out << "#VRML V2.0 utf8\n# Written by BelfrySCAD\n\n";
    for (const ExportObject& o : objects) {
        const FaceColors fc = faceColors(o);
        const float transparency = 1.0f - o.color[3];
        out << "Shape {\n  appearance Appearance {\n    material Material {\n";
        out << "      diffuseColor " << formatG6(o.color[0]) << " " << formatG6(o.color[1]) << " "
            << formatG6(o.color[2]) << "\n";
        // Neither VRML nor X3D can carry per-triangle alpha -- a Color node
        // is RGB only -- so the object's base alpha applies to the shape.
        if (transparency > 0.0f) out << "      transparency " << formatG6(transparency) << "\n";
        out << "    }\n  }\n  geometry IndexedFaceSet {\n    solid TRUE\n";
        out << "    coord Coordinate {\n      point [\n";
        for (size_t v = 0; v < o.verts.size() / 3; ++v) {
            out << "        " << formatG6(o.verts[v * 3]) << " " << formatG6(o.verts[v * 3 + 1]) << " "
                << formatG6(o.verts[v * 3 + 2]) << ",\n";
        }
        out << "      ]\n    }\n";
        if (!fc.palette.empty()) {
            out << "    colorPerVertex FALSE\n    color Color {\n      color [\n";
            for (const auto& c : fc.palette) {
                out << "        " << formatG6(c[0]) << " " << formatG6(c[1]) << " " << formatG6(c[2]) << ",\n";
            }
            out << "      ]\n    }\n    colorIndex [\n";
            // colorIndex, unlike coordIndex, may contain no negative
            // entries: -1 terminates a face there and means nothing here.
            for (size_t i : fc.index) out << "      " << i << ",\n";
            out << "    ]\n";
        }
        out << "    coordIndex [\n";
        for (size_t t = 0; t < o.tris.size() / 3; ++t) {
            out << "      " << o.tris[t * 3] << " " << o.tris[t * 3 + 1] << " " << o.tris[t * 3 + 2] << " -1,\n";
        }
        out << "    ]\n  }\n}\n\n";
    }
}

void writeX3d(const std::string& path, const std::vector<ExportObject>& objects) {
    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<!DOCTYPE X3D PUBLIC \"ISO//Web3D//DTD X3D 3.3//EN\" "
           "\"https://www.web3d.org/specifications/x3d-3.3.dtd\">\n";
    out << "<X3D profile=\"Interchange\" version=\"3.3\">\n";
    out << "  <head>\n    <meta name=\"generator\" content=\"BelfrySCAD\" />\n  </head>\n";
    out << "  <Scene>\n";
    for (const ExportObject& o : objects) {
        const FaceColors fc = faceColors(o);
        const float transparency = 1.0f - o.color[3];
        out << "    <Shape>\n      <Appearance>\n        <Material diffuseColor=\"" << formatG6(o.color[0]) << " "
            << formatG6(o.color[1]) << " " << formatG6(o.color[2]) << "\"";
        if (transparency > 0.0f) out << " transparency=\"" << formatG6(transparency) << "\"";
        out << " />\n      </Appearance>\n";
        out << "      <IndexedFaceSet solid=\"true\"";
        if (!fc.palette.empty()) {
            out << " colorPerVertex=\"false\" colorIndex=\"";
            for (size_t i = 0; i < fc.index.size(); ++i) out << (i ? " " : "") << fc.index[i];
            out << "\"";
        }
        out << " coordIndex=\"";
        for (size_t t = 0; t < o.tris.size() / 3; ++t) {
            out << (t ? " " : "") << o.tris[t * 3] << " " << o.tris[t * 3 + 1] << " " << o.tris[t * 3 + 2] << " -1";
        }
        out << "\">\n        <Coordinate point=\"";
        for (size_t v = 0; v < o.verts.size() / 3; ++v) {
            out << (v ? " " : "") << formatG6(o.verts[v * 3]) << " " << formatG6(o.verts[v * 3 + 1]) << " "
                << formatG6(o.verts[v * 3 + 2]);
        }
        out << "\" />\n";
        if (!fc.palette.empty()) {
            out << "        <Color color=\"";
            for (size_t i = 0; i < fc.palette.size(); ++i) {
                out << (i ? " " : "") << formatG6(fc.palette[i][0]) << " " << formatG6(fc.palette[i][1]) << " "
                    << formatG6(fc.palette[i][2]);
            }
            out << "\" />\n";
        }
        out << "      </IndexedFaceSet>\n    </Shape>\n";
    }
    out << "  </Scene>\n</X3D>\n";
}

// AMF is XML like X3D, but its colour model is per-VOLUME rather than
// per-face: a mesh carries one <vertices> list and any number of <volume>
// blocks, each naming a material. So an object whose triangles are not all
// one colour is written as one volume per distinct colour -- <color> on an
// individual <triangle> is legal but far less widely read, and slicers are
// the audience here.
//
// Material and object ids start at 1; id 0 is reserved by the spec.
// The material table is global, so two objects sharing a colour share one
// material entry rather than each declaring its own.
void writeAmf(const std::string& path, const std::vector<ExportObject>& objects) {
    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");

    std::vector<std::array<float, 4>> materials;
    const auto materialFor = [&](const std::array<float, 4>& c) -> size_t {
        for (size_t i = 0; i < materials.size(); ++i) {
            if (materials[i] == c) return i + 1;
        }
        materials.push_back(c);
        return materials.size();
    };

    struct Volume {
        size_t material = 1;
        std::vector<uint32_t> tris;
    };
    std::vector<std::vector<Volume>> perObject;
    perObject.reserve(objects.size());
    for (const ExportObject& o : objects) {
        const FaceColors fc = faceColors(o);
        std::vector<Volume> vols;
        if (fc.palette.empty()) {
            Volume v;
            v.material = materialFor(o.color);
            v.tris = o.tris;
            vols.push_back(std::move(v));
        } else {
            vols.resize(fc.palette.size());
            for (size_t i = 0; i < fc.palette.size(); ++i) vols[i].material = materialFor(fc.palette[i]);
            for (size_t t = 0; t < o.tris.size() / 3; ++t) {
                std::vector<uint32_t>& dst = vols[fc.index[t]].tris;
                dst.push_back(o.tris[t * 3]);
                dst.push_back(o.tris[t * 3 + 1]);
                dst.push_back(o.tris[t * 3 + 2]);
            }
        }
        perObject.push_back(std::move(vols));
    }

    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
    out << "<amf unit=\"millimeter\" version=\"1.1\">\n";
    out << "  <metadata type=\"cad\">BelfrySCAD</metadata>\n";
    for (size_t i = 0; i < materials.size(); ++i) {
        const std::array<float, 4>& c = materials[i];
        out << "  <material id=\"" << (i + 1) << "\">\n";
        out << "    <color><r>" << formatG6(c[0]) << "</r><g>" << formatG6(c[1]) << "</g><b>"
            << formatG6(c[2]) << "</b>";
        if (c[3] < 1.0f) out << "<a>" << formatG6(c[3]) << "</a>";
        out << "</color>\n";
        out << "  </material>\n";
    }
    for (size_t oi = 0; oi < objects.size(); ++oi) {
        const ExportObject& o = objects[oi];
        out << "  <object id=\"" << (oi + 1) << "\">\n";
        if (!o.name.empty()) out << "    <metadata type=\"name\">" << xmlEscape(o.name) << "</metadata>\n";
        out << "    <mesh>\n      <vertices>\n";
        for (size_t v = 0; v < o.verts.size() / 3; ++v) {
            out << "        <vertex><coordinates><x>" << formatG6(o.verts[v * 3]) << "</x><y>"
                << formatG6(o.verts[v * 3 + 1]) << "</y><z>" << formatG6(o.verts[v * 3 + 2])
                << "</z></coordinates></vertex>\n";
        }
        out << "      </vertices>\n";
        for (const Volume& vol : perObject[oi]) {
            if (vol.tris.empty()) continue;
            out << "      <volume materialid=\"" << vol.material << "\">\n";
            for (size_t t = 0; t < vol.tris.size() / 3; ++t) {
                out << "        <triangle><v1>" << vol.tris[t * 3] << "</v1><v2>" << vol.tris[t * 3 + 1]
                    << "</v2><v3>" << vol.tris[t * 3 + 2] << "</v3></triangle>\n";
            }
            out << "      </volume>\n";
        }
        out << "    </mesh>\n  </object>\n";
    }
    out << "</amf>\n";
}


// -- one entry point ------------------------------------------------------

namespace {

std::string lowerExtension(const std::string& path) {
    const size_t dot = path.find_last_of('.');
    const size_t slash = path.find_last_of("/\\");
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) return "";
    std::string ext = path.substr(dot);
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return std::tolower(c); });
    return ext;
}

bool isMultiObject(const std::string& ext) {
    return ext == ".3mf" || ext == ".amf" || ext == ".obj" || ext == ".ply" || ext == ".pov" || ext == ".wrl" ||
           ext == ".x3d";
}

// The merged single mesh STL/OFF write, with the open shells kept.
//
// A union, not a concatenation: concatenating is right only while the bodies
// are disjoint -- where two touch, each writes its own copy of the shared
// face, and the file ends up with coincident duplicate faces and edges used
// by four triangles. A Menger sponge is 400 abutting cubes at level 2 and
// came out with 1784 non-manifold edges that way: valid-looking in a viewer,
// rejected or silently "repaired" by a slicer.
//
// Bodies Manifold rejected (an open shell is not a solid) cannot join the
// union, but their triangles are real geometry the user can see, so they are
// concatenated on rather than dropped and their index is reported.
manifold::MeshGL mergeBodies(const std::vector<ColoredBody>& bodies, std::vector<int>& openParts) {
    std::vector<manifold::Manifold> solids;
    std::vector<const manifold::MeshGL*> loose;
    int index = 0;
    for (const ColoredBody& b : bodies) {
        ++index;
        if (b.role == BodyRole::Background || b.role == BodyRole::HighlightGhost) continue;
        if (b.isDisplayOnly()) {
            if (!b.rawMesh->triVerts.empty()) {
                loose.push_back(&*b.rawMesh);
                openParts.push_back(index);
            }
            continue;
        }
        // A section's display slab is not a solid; see topLevelDimension.
        if (b.flatPreview || b.section) continue;
        if (b.body && !b.body->IsEmpty()) solids.push_back(*b.body);
    }

    manifold::MeshGL out;
    out.numProp = 3;
    uint32_t offset = 0;
    const auto append = [&](const manifold::MeshGL& m) {
        const size_t np = m.numProp ? m.numProp : 3;
        const size_t vertCount = m.vertProperties.size() / np;
        for (size_t v = 0; v < vertCount; ++v) {
            out.vertProperties.push_back(m.vertProperties[v * np]);
            out.vertProperties.push_back(m.vertProperties[v * np + 1]);
            out.vertProperties.push_back(m.vertProperties[v * np + 2]);
        }
        for (uint32_t i : m.triVerts) out.triVerts.push_back(i + offset);
        offset += static_cast<uint32_t>(vertCount);
    };
    if (!solids.empty()) {
        append(unionWelded(std::move(solids)).GetMeshGL());
    }
    for (const manifold::MeshGL* m : loose) append(*m);
    return out;
}

void writeStlMesh(const std::string& path, const manifold::MeshGL& mesh, bool ascii) {
    const auto vertexAt = [&](uint32_t vertIndex) -> Vec3f {
        const size_t base = static_cast<size_t>(vertIndex) * mesh.numProp;
        return {mesh.vertProperties[base], mesh.vertProperties[base + 1], mesh.vertProperties[base + 2]};
    };
    const size_t triCount = mesh.triVerts.size() / 3;

    if (ascii) {
        std::ofstream out(oscad::pathFromUtf8(path));
        if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
        const auto fmt = [](const Vec3f& v) { return formatG6(v.x) + " " + formatG6(v.y) + " " + formatG6(v.z); };
        out << "solid OpenSCAD_Model\n";
        for (size_t t = 0; t < triCount; ++t) {
            const Vec3f v0 = vertexAt(mesh.triVerts[t * 3 + 0]);
            const Vec3f v1 = vertexAt(mesh.triVerts[t * 3 + 1]);
            const Vec3f v2 = vertexAt(mesh.triVerts[t * 3 + 2]);
            out << "  facet normal " << fmt(normalized(cross(sub(v1, v0), sub(v2, v0)))) << "\n";
            out << "    outer loop\n";
            out << "      vertex " << fmt(v0) << "\n      vertex " << fmt(v1) << "\n      vertex " << fmt(v2) << "\n";
            out << "    endloop\n  endfacet\n";
        }
        out << "endsolid OpenSCAD_Model\n";
        return;
    }

    std::ofstream out(oscad::pathFromUtf8(path), std::ios::binary);
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    char header[80] = {};
    out.write(header, sizeof(header));
    writeRaw(out, static_cast<uint32_t>(triCount));
    for (size_t t = 0; t < triCount; ++t) {
        const Vec3f v0 = vertexAt(mesh.triVerts[t * 3 + 0]);
        const Vec3f v1 = vertexAt(mesh.triVerts[t * 3 + 1]);
        const Vec3f v2 = vertexAt(mesh.triVerts[t * 3 + 2]);
        const Vec3f n = normalized(cross(sub(v1, v0), sub(v2, v0)));
        writeRaw(out, n.x); writeRaw(out, n.y); writeRaw(out, n.z);
        writeRaw(out, v0.x); writeRaw(out, v0.y); writeRaw(out, v0.z);
        writeRaw(out, v1.x); writeRaw(out, v1.y); writeRaw(out, v1.z);
        writeRaw(out, v2.x); writeRaw(out, v2.y); writeRaw(out, v2.z);
        writeRaw(out, static_cast<uint16_t>(0));
    }
}

void writeOffMesh(const std::string& path, const manifold::MeshGL& mesh) {
    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    const size_t vertCount = mesh.vertProperties.size() / mesh.numProp;
    const size_t triCount = mesh.triVerts.size() / 3;
    out << "OFF\n" << vertCount << " " << triCount << " 0\n";
    for (size_t v = 0; v < vertCount; ++v) {
        const size_t base = v * mesh.numProp;
        out << formatG6(mesh.vertProperties[base]) << " " << formatG6(mesh.vertProperties[base + 1]) << " "
            << formatG6(mesh.vertProperties[base + 2]) << "\n";
    }
    for (size_t t = 0; t < triCount; ++t) {
        out << "3 " << mesh.triVerts[t * 3 + 0] << " " << mesh.triVerts[t * 3 + 1] << " " << mesh.triVerts[t * 3 + 2]
            << "\n";
    }
}

} // namespace

namespace {

// The contours of one 2D body, projected to XY.
//
// A section can carry a transform a CrossSection itself cannot hold -- a Z
// offset, a rotation out of the plane (ColoredBody::sectionXform). Applying
// it and keeping x/y is the top view, which is the only thing a flat page
// can show; for the overwhelmingly common case (no such transform) it is
// the identity and the points pass through untouched.
manifold::Polygons sectionContours(const ColoredBody& cb) {
    manifold::Polygons polys = cb.section->ToPolygons();
    const manifold::mat3x4& m = cb.sectionXform;
    for (manifold::SimplePolygon& contour : polys) {
        for (manifold::vec2& p : contour) {
            const double x = m[0].x * p.x + m[1].x * p.y + m[3].x;
            const double y = m[0].y * p.x + m[1].y * p.y + m[3].y;
            p = manifold::vec2(x, y);
        }
    }
    return polys;
}

// Every 2D writer's input: the contours of an all-2D model, plus their
// bounding box. Shared so the 2D rule -- and its refusal -- has ONE
// implementation: SVG and PDF must agree about what they will draw.
struct Flat2d {
    std::vector<manifold::Polygons> perBody;
    double minx = 0, miny = 0, maxx = 0, maxy = 0;
};

Flat2d collect2d(const std::vector<ColoredBody>& bodies) {
    // OpenSCAD's own wording, and its rule: 2D export needs an all-2D top
    // level. There is no sane projection to fall back on -- a silhouette
    // would be a different model from the one the script describes -- so
    // refusing is the honest answer.
    const char* kNot2d = "Current top level object is not a 2D object.";

    Flat2d out;
    bool any = false;
    const int firstDim = topLevelDimension(bodies);
    if (firstDim == 3) throw std::runtime_error(kNot2d);
    for (const ColoredBody& cb : bodies) {
        if (!isExportable(cb)) continue;
        // The section decides, not the Manifold: a body that has been
        // through toRenderableBodies() carries BOTH -- a 1-unit slab
        // extruded so a 2D script has something to show, and the contours
        // it came from. Those contours are the real geometry, and the
        // binding hands export that same converted list, so reading `body`
        // first would make 2D export unreachable for every 2D script.
        if (!cb.section) {
            // A 3D object after a 2D first one is dropped, as OpenSCAD's
            // render drops it (with the warnings generation already gave);
            // a 3D one first makes the whole model 3D.
            if (firstDim == 2) continue;
            if (cb.isDisplayOnly()) throw std::runtime_error(kNot2d);
            continue;
        }
        manifold::Polygons polys = sectionContours(cb);
        for (const manifold::SimplePolygon& contour : polys) {
            for (const manifold::vec2& p : contour) {
                if (!any) {
                    out.minx = out.maxx = p.x;
                    out.miny = out.maxy = p.y;
                    any = true;
                } else {
                    out.minx = std::min(out.minx, p.x);
                    out.maxx = std::max(out.maxx, p.x);
                    out.miny = std::min(out.miny, p.y);
                    out.maxy = std::max(out.maxy, p.y);
                }
            }
        }
        out.perBody.push_back(std::move(polys));
    }
    if (!any) throw std::runtime_error("No geometry to export");
    return out;
}

} // namespace

void writeSvg(const std::string& path, const std::vector<ColoredBody>& bodies, const ExportSvgOptions& opts) {
    const Flat2d flat = collect2d(bodies);
    const std::vector<manifold::Polygons>& perBody = flat.perBody;
    const double minx = flat.minx, miny = flat.miny, maxx = flat.maxx, maxy = flat.maxy;

    // Page = bounding box, padded by half the stroke (the stroke straddles
    // the contour, so half of it lies outside), rounded outward to whole
    // millimetres. Note the Y terms use -maxy/-miny: the negation below
    // turns the TOP of the model into the most negative coordinate.
    const double pad = opts.stroke ? opts.strokeWidth / 2.0 : 0.0;
    const long left = static_cast<long>(std::floor(minx - pad));
    const long top = static_cast<long>(std::floor(-maxy - pad));
    const long right = static_cast<long>(std::ceil(maxx + pad));
    const long bottom = static_cast<long>(std::ceil(-miny + pad));
    const long width = right - left;
    const long height = bottom - top;

    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");

    const std::string stroke = opts.stroke ? opts.strokeColor : "none";
    const std::string fill = opts.fill ? opts.fillColor : "none";

    out << "<?xml version=\"1.0\" standalone=\"no\"?>\n"
        << "<!DOCTYPE svg PUBLIC \"-//W3C//DTD SVG 1.1//EN\" "
            "\"http://www.w3.org/Graphics/SVG/1.1/DTD/svg11.dtd\">\n"
        << "<svg width=\"" << width << "mm\" height=\"" << height << "mm\" viewBox=\"" << left << " " << top
        << " " << width << " " << height << "\" xmlns=\"http://www.w3.org/2000/svg\" version=\"1.1\">\n"
        << "<title>OpenSCAD Model</title>\n";

    for (const manifold::Polygons& polys : perBody) {
        out << "<path d=\"\n";
        for (const manifold::SimplePolygon& contour : polys) {
            if (contour.empty()) continue;
            out << "M " << contour[0].x << "," << -contour[0].y;
            for (size_t i = 1; i < contour.size(); ++i) {
                out << " L " << contour[i].x << "," << -contour[i].y;
                if ((i % 6) == 5) out << "\n";
            }
            out << " z\n";
        }
        out << "\" stroke=\"" << stroke << "\" fill=\"" << fill << "\" stroke-width=\"" << opts.strokeWidth
            << "\"/>\n";
    }
    out << "</svg>\n";
}

namespace {

// The shortest decimal that reads back as exactly `v`, in the classic
// locale (Qt sets the process locale from the environment, so printf could
// write "1,5" on a German system and no DXF reader would take it). -0 is
// written as 0, and a non-finite value -- which no contour should hold --
// as 0 rather than as text a reader would choke on.
std::string dxfNum(double v) {
    if (!std::isfinite(v) || v == 0.0) return "0";
    for (int digits = 6; digits < 17; ++digits) {
        std::ostringstream o;
        o.imbue(std::locale::classic());
        o.precision(digits);
        o << v;
        std::istringstream in(o.str());
        in.imbue(std::locale::classic());
        double back = 0.0;
        in >> back;
        if (back == v) return o.str();
    }
    std::ostringstream o;  // 17 digits always round-trip a double
    o.imbue(std::locale::classic());
    o.precision(17);
    o << v;
    return o.str();
}

// The header, tables and (empty) blocks sections, byte-compatible with
// OpenSCAD's DXF output (needed by Inkscape, LibreCAD, Illustrator,
// sharecad.org and generic cutters).
void writeDxfHeader(std::ostream& out, double xMin, double yMin, double xMax, double yMax) {
    out << "999\nDXF from OpenSCAD\n"
        << "  0\nSECTION\n  2\nHEADER\n"
        << "  9\n$ACADVER\n  1\nAC1006\n"
        << "  9\n$INSBASE\n 10\n0.0\n 20\n0.0\n 30\n0.0\n";
    for (const char* name : {"$EXTMIN", "$EXTMAX", "$LINMIN", "$LINMAX"}) {
        const bool isMin = std::string(name).find("MIN") != std::string::npos;
        out << "  9\n" << name << "\n 10\n" << dxfNum(isMin ? xMin : xMax) << "\n 20\n"
            << dxfNum(isMin ? yMin : yMax) << "\n";
    }
    out << "  0\nENDSEC\n"
        << "  0\nSECTION\n  2\nTABLES\n"
        << "  0\nTABLE\n  2\nLTYPE\n 70\n1\n"
        << "  0\nLTYPE\n  2\nCONTINUOUS\n 70\n64\n  3\nSolid line\n 72\n65\n 73\n0\n 40\n0.000000\n"
        << "  0\nENDTAB\n"
        << "  0\nTABLE\n  2\nLAYER\n 70\n6\n"
        << "  0\nLAYER\n  2\n0\n 70\n64\n 62\n7\n  6\nCONTINUOUS\n"
        << "  0\nENDTAB\n"
        << "  0\nTABLE\n  2\nSTYLE\n 70\n0\n  0\nENDTAB\n"
        << "  0\nENDSEC\n"
        << "  0\nSECTION\n  2\nBLOCKS\n  0\nENDSEC\n";
}

} // namespace

void writeDxf(const std::string& path, const std::vector<ColoredBody>& bodies) {
    const Flat2d flat = collect2d(bodies);

    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    // The vertex counts go through the stream itself, which otherwise takes
    // the global C++ locale -- one with digit grouping writes 1500 as "1.500".
    out.imbue(std::locale::classic());

    // Extents from collect2d's own bounding box. OpenSCAD starts its maxima
    // at numeric_limits<double>::min() -- the smallest POSITIVE double, not
    // the most negative -- so a model lying entirely at negative x or y gets
    // a wrong $EXTMAX there. That is a bug, not a format rule.
    writeDxfHeader(out, flat.minx, flat.miny, flat.maxx, flat.maxy);

    out << "  0\nSECTION\n  2\nENTITIES\n";
    for (const manifold::Polygons& polys : flat.perBody) {
        for (const manifold::SimplePolygon& contour : polys) {
            const auto xy = [&](const char* xCode, const char* yCode, const manifold::vec2& p) {
                out << xCode << "\n" << dxfNum(p.x) << "\n" << yCode << "\n" << dxfNum(p.y) << "\n";
            };
            switch (contour.size()) {
            case 0:
                break;
            case 2:
                // [X1 Y1 X2 Y2]: the order ezdxf and dxfgrabber can read.
                out << "  0\nLINE\n100\nAcDbEntity\n  8\n0\n100\nAcDbLine\n";
                xy(" 10", " 20", contour[0]);
                xy(" 11", " 21", contour[1]);
                break;
            default:
                out << "  0\nLWPOLYLINE\n100\nAcDbEntity\n  8\n0\n100\nAcDbPolyline\n"
                    << " 90\n" << contour.size() << "\n 70\n1\n";  // 70 = 1: closed
                for (const manifold::vec2& p : contour) xy(" 10", " 20", p);
            }
        }
    }
    out << "  0\nENDSEC\n  0\nEOF\n";
}

namespace {

// dxfNum's rule for a float: the shortest text that reads back as the same
// float. Mesh vertices and colours are floats, and printing them as doubles
// would turn 0.1f into 0.100000001490116.
std::string floatNum(float v) {
    if (!std::isfinite(v) || v == 0.0f) return "0";
    for (int digits = 6; digits < 9; ++digits) {
        std::ostringstream o;
        o.imbue(std::locale::classic());
        o.precision(digits);
        o << v;
        std::istringstream in(o.str());
        in.imbue(std::locale::classic());
        float back = 0.0f;
        in >> back;
        if (back == v) return o.str();
    }
    std::ostringstream o;  // 9 digits always round-trip a float
    o.imbue(std::locale::classic());
    o.precision(9);
    o << v;
    return o.str();
}

std::string povVec(double x, double y, double z) {
    return "<" + dxfNum(x) + ", " + dxfNum(y) + ", " + dxfNum(z) + ">";
}

// The scene around the meshes: everything but the mesh2 objects and a
// camera from the viewport. Each mesh's textures use `finish { MATERIAL }`
// and its interior `interior { MATERIAL_INT }`, so the preamble declares
// both. `lo`/`hi` are the bounding box of all the meshes.
//
// The look is a neutral studio: a soft light-grey backdrop, a warm key light
// high and to the front left, a cool fill from the right, a rim light from
// behind, and radiosity to soften the shadows.
void writePovPreamble(std::ostream& out) {
    out << "// Generated by BelfrySCAD (openscad_cpp_evaluator)\n"
        << "#version 3.7;\n"
        << "global_settings { assumed_gamma 1.0 max_trace_level 8 }\n"
        << "#declare MATERIAL = finish { ambient 0 diffuse 0.7 specular 0.3 roughness 0.02 }\n"
        << "#declare MATERIAL_INT = interior { ior 1.45 }\n"
        << "background { color rgb <0.86, 0.87, 0.9> }\n";
}

// The middle of the box and its half-diagonal, never zero, so a flat or
// single-point model still gets a scene of some size.
void povBounds(const double lo[3], const double hi[3], double centre[3], double& radius) {
    double sq = 0;
    for (int k = 0; k < 3; ++k) {
        centre[k] = (lo[k] + hi[k]) / 2;
        sq += (hi[k] - lo[k]) * (hi[k] - lo[k]);
    }
    radius = std::max(std::sqrt(sq) / 2, 1e-3);
}

void writePovLights(std::ostream& out, const double lo[3], const double hi[3]) {
    double c[3], r;
    povBounds(lo, hi, c, r);
    // Direction from the centre (in bounding radii) and colour of each light.
    struct Light {
        double dir[3];
        const char* colour;
        bool shadows;
    };
    const Light lights[] = {
        {{-3, -4, 5}, "<1, 0.97, 0.92>", true},      // key
        {{5, -2, 1.5}, "<0.32, 0.34, 0.4>", false},  // fill
        {{1, 5, 3}, "<0.35, 0.35, 0.35>", false},    // rim
        {{0, 0, -6}, "<0.1, 0.1, 0.1>", false},      // a little from below
    };
    for (const Light& l : lights) {
        out << "light_source { " << povVec(c[0] + l.dir[0] * r, c[1] + l.dir[1] * r, c[2] + l.dir[2] * r)
            << " color rgb " << l.colour << (l.shadows ? "" : " shadowless") << " }\n";
    }
}

// A three-quarter view from the front left and above, far enough back that
// the box's bounding sphere fits both across and up the image whatever its
// aspect ratio.
void writePovDefaultCamera(std::ostream& out, const double lo[3], const double hi[3]) {
    double c[3], r;
    povBounds(lo, hi, c, r);
    out << "#declare BB_CENTER = " << povVec(c[0], c[1], c[2]) << ";\n"
        << "#declare BB_RADIUS = " << dxfNum(r) << ";\n"
        << "#declare VIEW_ASPECT = image_width / image_height;\n"
        << "#declare HALF_FOV_V = radians(17.5);\n"
        << "#declare HALF_FOV_H = atan(tan(HALF_FOV_V) * VIEW_ASPECT);\n"
        << "#declare VIEW_DISTANCE = 1.05 * BB_RADIUS / sin(min(HALF_FOV_V, HALF_FOV_H));\n"
        << "camera {\n"
        << "  perspective\n"
        << "  location BB_CENTER + VIEW_DISTANCE * vnormalize(<-1, -1.6, 1.1>)\n"
        << "  sky <0, 0, 1>\n"
        << "  up <0, 1, 0>\n"
        << "  right <-VIEW_ASPECT, 0, 0>\n"
        << "  angle degrees(2 * HALF_FOV_H)\n"
        << "  look_at BB_CENTER\n"
        << "}\n";
}

void writePovEnding(std::ostream& out) {
    out << "#include \"rad_def.inc\"\n"
        << "global_settings { radiosity { Rad_Settings(Radiosity_Normal, off, off) } }\n";
}

}  // namespace

void writePov(const std::string& path, const std::vector<ExportObject>& objects, const ExportPovOptions& opts) {
    std::ofstream out(oscad::pathFromUtf8(path));
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out.imbue(std::locale::classic());

    writePovPreamble(out);

    const auto rgbf = [](const std::array<float, 4>& c) {
        return "<" + floatNum(c[0]) + ", " + floatNum(c[1]) + ", " + floatNum(c[2]) + ", " +
               floatNum(1.0f - c[3]) + ">";
    };

    bool any = false;
    double lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0};
    for (const ExportObject& o : objects) {
        const size_t vertCount = o.verts.size() / 3;
        const size_t triCount = o.tris.size() / 3;
        if (vertCount == 0 || triCount == 0) continue;
        for (size_t v = 0; v < vertCount; ++v) {
            for (int k = 0; k < 3; ++k) {
                const double c = o.verts[v * 3 + k];
                if (!any) {
                    lo[k] = hi[k] = c;
                } else {
                    lo[k] = std::min(lo[k], c);
                    hi[k] = std::max(hi[k], c);
                }
            }
            any = true;
        }

        // One texture per distinct colour, in order of first use.
        std::vector<std::array<float, 4>> palette;
        std::vector<size_t> triTexture(triCount, 0);
        const auto textureOf = [&](const std::array<float, 4>& c) {
            for (size_t i = 0; i < palette.size(); ++i) {
                if (palette[i] == c) return i;
            }
            palette.push_back(c);
            return palette.size() - 1;
        };
        for (size_t t = 0; t < triCount; ++t) {
            triTexture[t] = textureOf(o.triColors.empty() ? o.color : o.triColors[t]);
        }

        out << "mesh2 {\n  vertex_vectors { " << vertCount;
        for (size_t v = 0; v < vertCount; ++v) {
            out << ",\n    <" << floatNum(o.verts[v * 3]) << ", " << floatNum(o.verts[v * 3 + 1]) << ", "
                << floatNum(o.verts[v * 3 + 2]) << ">";
        }
        out << "\n  }\n  texture_list { " << palette.size();
        for (const std::array<float, 4>& c : palette) {
            out << "\n    texture { pigment { color rgbf " << rgbf(c) << " } finish { MATERIAL } }";
        }
        out << "\n  }\n  face_indices { " << triCount;
        for (size_t t = 0; t < triCount; ++t) {
            out << ",\n    <" << o.tris[t * 3] << ", " << o.tris[t * 3 + 1] << ", " << o.tris[t * 3 + 2] << ">, "
                << triTexture[t];
        }
        // inside_vector: without it POV-Ray treats a mesh as a bare surface,
        // with no inside for the interior (and its ior) or CSG to act on.
        out << "\n  }\n  inside_vector <0, 0, 1>\n  interior { MATERIAL_INT }\n}\n";
    }
    if (!any) throw std::runtime_error("No geometry to export");

    writePovLights(out, lo, hi);

    if (opts.camera) {
        // The viewport's camera. Checked by rendering in POV-Ray against
        // BelfrySCAD's own image of the same camera:
        //  - rotate BEFORE translate: the eye orbits $vpt, so it is rotated
        //    about the origin and then moved.
        //  - the field of view is VERTICAL in the viewport and HORIZONTAL to
        //    POV-Ray's `angle`, so the horizontal angle is left to POV-Ray to
        //    work out from the image it is asked for, and any size frames the
        //    same.
        const ExportPovCamera& c = *opts.camera;
        out << "camera { look_at <0, 0, 0>\n"
            << " location <0, 0, " << dxfNum(c.distance) << ">\n"
            << " angle degrees(2 * atan(tan(radians(" << dxfNum(c.fov) << " / 2)) * image_width / image_height))"
            << " up <0, 1, 0> right <1, 0, 0> sky <0, 1, 0> right -x*image_width/image_height\n"
            << "rotate <" << dxfNum(c.vpr[0]) << ", " << dxfNum(c.vpr[1]) << " + clock * 3, " << dxfNum(c.vpr[2])
            << " + clock>\n"
            << "translate " << povVec(c.vpt[0], c.vpt[1], c.vpt[2]) << "\n"
            << "}\n";
    } else {
        writePovDefaultCamera(out, lo, hi);
    }
    writePovEnding(out);
}

namespace {

// PDF's own unit is 1/72 inch; models are millimetres.
constexpr double kPtPerMm = 72.0 / 25.4;
// Page margin the ruler is drawn on, in points. OpenSCAD's own MARGIN.
constexpr double kPdfMargin = 30.0;
// Ruler tick length, in millimetres of model space.
constexpr double kTickMm = 5.0;
// Ticks every 10mm, labels on every second one. Hard-coded in OpenSCAD
// too: `grid-size` drives the optional grid, not the ruler.
constexpr double kTickStepMm = 10.0;
constexpr int kLabelEveryNTicks = 2;

// Width x height in points, indexed by ExportPdfOptions::Paper.
constexpr int kPaperDims[7][2] = {
    {298, 420},   // A6
    {420, 595},   // A5
    {595, 842},   // A4
    {842, 1190},  // A3
    {612, 792},   // Letter
    {612, 1008},  // Legal
    {792, 1224},  // Tabloid
};

std::string lowerCopy(const std::string& s) {
    std::string out = s;
    std::transform(out.begin(), out.end(), out.begin(), [](unsigned char c) { return std::tolower(c); });
    return out;
}

// Numbers in a content stream: short, locale-independent, no exponent.
// PDF has no "1e-05" -- a writer that emits one produces a file readers
// silently mis-draw.
std::string pdfNum(double v) {
    if (!std::isfinite(v)) v = 0.0;
    char buf[320];  // the largest double has 309 digits before the point
    std::string s(buf, std::to_chars(buf, buf + sizeof buf, v, std::chars_format::fixed, 4).ptr);
    const size_t last = s.find_last_not_of('0');
    s.erase(s[last] == '.' ? last : last + 1);
    if (s == "-0") s = "0";
    return s;
}

// Escapes a PDF literal string's three special bytes. Anything non-ASCII
// is dropped rather than guessed at: the base-14 fonts are single-byte,
// and a mangled byte would draw a wrong glyph instead of nothing.
std::string pdfString(const std::string& text) {
    std::string out = "(";
    for (unsigned char c : text) {
        if (c == '(' || c == ')' || c == '\\') {
            out += '\\';
            out += static_cast<char>(c);
        } else if (c >= 0x20 && c < 0x7f) {
            out += static_cast<char>(c);
        }
    }
    out += ')';
    return out;
}

// "D:YYYYMMDDHHmmSS+00'00'", the only date syntax PDF defines.
std::string pdfDateNow() {
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
#ifdef _WIN32
    gmtime_s(&utc, &now);
#else
    gmtime_r(&now, &utc);
#endif
    char buf[64];
    std::strftime(buf, sizeof(buf), "D:%Y%m%d%H%M%S+00'00'", &utc);
    return buf;
}

// Grey level that reads like OpenSCAD's translucent black on white paper.
// Cairo strokes its ruler at alpha 0.6 and its caption at 0.48; on a white
// page those are indistinguishable from these greys, and a grey needs no
// ExtGState -- so the file stays one content stream with no transparency
// group. Over anything but white they would differ, which no page here has.
constexpr double kAxisGrey = 0.4;   // 1 - 0.6
constexpr double kTextGrey = 0.52;  // 1 - 0.48
constexpr double kGridLightGrey = 0.6;

struct PdfText {
    double x, y, size;
    std::string text;
};

void appendMoveLine(std::string& out, double x0, double y0, double x1, double y1) {
    out += pdfNum(x0) + " " + pdfNum(y0) + " m " + pdfNum(x1) + " " + pdfNum(y1) + " l S\n";
}

void appendText(std::string& out, const PdfText& t) {
    out += "BT /F1 " + pdfNum(t.size) + " Tf 1 0 0 1 " + pdfNum(t.x) + " " + pdfNum(t.y) + " Tm " +
            pdfString(t.text) + " Tj ET\n";
}

// zlib stream for /FlateDecode -- exactly what stbi_zlib_compress emits
// (RFC 1950: 2-byte header, DEFLATE data, Adler-32), already vendored for
// surface()'s PNG writing. Empty on failure, and the caller then writes the
// stream raw: an uncompressed content stream is just as valid, only bigger.
std::vector<uint8_t> zlibStream(const std::string& data) {
    return zlibCompress(reinterpret_cast<const uint8_t*>(data.data()), data.size());
}

} // namespace

bool paperFromName(const std::string& name, ExportPdfOptions::Paper& out) {
    const std::string n = lowerCopy(name);
    if (n == "a6") out = ExportPdfOptions::Paper::A6;
    else if (n == "a5") out = ExportPdfOptions::Paper::A5;
    else if (n == "a4") out = ExportPdfOptions::Paper::A4;
    else if (n == "a3") out = ExportPdfOptions::Paper::A3;
    else if (n == "letter") out = ExportPdfOptions::Paper::Letter;
    else if (n == "legal") out = ExportPdfOptions::Paper::Legal;
    else if (n == "tabloid") out = ExportPdfOptions::Paper::Tabloid;
    else return false;
    return true;
}

bool orientationFromName(const std::string& name, ExportPdfOptions::Orientation& out) {
    const std::string n = lowerCopy(name);
    if (n == "portrait") out = ExportPdfOptions::Orientation::Portrait;
    else if (n == "landscape") out = ExportPdfOptions::Orientation::Landscape;
    else if (n == "auto") out = ExportPdfOptions::Orientation::Auto;
    else return false;
    return true;
}

std::vector<std::string> writePdf(const std::string& path, const std::vector<ColoredBody>& bodies,
                                   const ExportPdfOptions& opts) {
    const Flat2d flat = collect2d(bodies);
    std::vector<std::string> warnings;

    // -- page ------------------------------------------------------------
    const int paperIdx = static_cast<int>(opts.paper);
    const double spanXpt = (flat.maxx - flat.minx) * kPtPerMm;
    const double spanYpt = (flat.maxy - flat.miny) * kPtPerMm;
    const bool landscape = opts.orientation == ExportPdfOptions::Orientation::Landscape ||
                            (opts.orientation == ExportPdfOptions::Orientation::Auto && spanXpt > spanYpt);
    const double pageW = kPaperDims[paperIdx][landscape ? 1 : 0];
    const double pageH = kPaperDims[paperIdx][landscape ? 0 : 1];

    if (spanXpt > pageW - 2 * kPdfMargin || spanYpt > pageH - 2 * kPdfMargin) {
        warnings.push_back("geometry is larger than the printable area of the selected paper size; "
                            "it is drawn anyway and will run off the page.");
    }

    // Model mm -> page pt. PDF is Y-up like model space, so this is a
    // scale and a translation in BOTH axes -- no negation anywhere, unlike
    // the SVG writer. The model is centred exactly; OpenSCAD's own centring
    // is off by a fraction of a point because it truncates the span to an
    // int on the way, which is a bug rather than something to reproduce.
    const double tx = pageW / 2.0 - (flat.minx + flat.maxx) / 2.0 * kPtPerMm;
    const double ty = pageH / 2.0 - (flat.miny + flat.maxy) / 2.0 * kPtPerMm;
    const auto X = [&](double mm) { return mm * kPtPerMm + tx; };
    const auto Y = [&](double mm) { return mm * kPtPerMm + ty; };
    // ... and back, for turning a page margin into the model coordinate
    // the ruler has to label there.
    const auto mmAtX = [&](double pt) { return (pt - tx) / kPtPerMm; };
    const auto mmAtY = [&](double pt) { return (pt - ty) / kPtPerMm; };

    const double ml = kPdfMargin, mr = pageW - kPdfMargin;
    const double mb = kPdfMargin, mt = pageH - kPdfMargin;

    // -- content ----------------------------------------------------------
    std::string cs;
    cs.reserve(4096);

    // The model itself.
    for (const manifold::Polygons& polys : flat.perBody) {
        std::string path_;
        for (const manifold::SimplePolygon& contour : polys) {
            if (contour.empty()) continue;
            path_ += pdfNum(X(contour[0].x)) + " " + pdfNum(Y(contour[0].y)) + " m\n";
            for (size_t i = 1; i < contour.size(); ++i) {
                path_ += pdfNum(X(contour[i].x)) + " " + pdfNum(Y(contour[i].y)) + " l\n";
            }
            path_ += "h\n";
        }
        if (path_.empty()) continue;
        cs += "q\n";
        if (opts.fill) {
            const std::array<double, 4> c = cssColor(opts.fillColor);
            cs += pdfNum(c[0]) + " " + pdfNum(c[1]) + " " + pdfNum(c[2]) + " rg\n";
        }
        if (opts.stroke) {
            const std::array<double, 4> c = cssColor(opts.strokeColor);
            cs += pdfNum(c[0]) + " " + pdfNum(c[1]) + " " + pdfNum(c[2]) + " RG\n";
            cs += pdfNum(opts.strokeWidth * kPtPerMm) + " w\n";
        }
        cs += path_;
        // Holes come out right under the nonzero winding rule because
        // Manifold hands back outer contours and holes wound oppositely.
        if (opts.fill && opts.stroke) cs += "B\n";
        else if (opts.fill) cs += "f\n";
        else if (opts.stroke) cs += "S\n";
        else cs += "n\n";
        cs += "Q\n";
    }

    std::vector<PdfText> texts;

    if (opts.showScale) {
        cs += "q\n";
        cs += pdfNum(kAxisGrey) + " G\n0.36 w\n";
        // Two axes, not a frame: the left edge and the bottom edge of the
        // margin box, which is what OpenSCAD draws.
        appendMoveLine(cs, ml, mb, ml, mt);
        appendMoveLine(cs, ml, mb, mr, mb);

        const double tick = kTickMm * kPtPerMm;
        // Ticks land on model multiples of 10mm, NOT on page divisions --
        // that is what makes the printed ruler measure the model. The `0`
        // tick therefore sits exactly on the model origin, and labels run
        // negative wherever the page extends past it.
        const long xFirst = static_cast<long>(std::ceil(mmAtX(ml) / kTickStepMm));
        const long xLast = static_cast<long>(std::floor(mmAtX(mr) / kTickStepMm));
        for (long i = xFirst; i <= xLast; ++i) {
            const double px = X(i * kTickStepMm);
            appendMoveLine(cs, px, mb, px, mb - tick);
            if (i % kLabelEveryNTicks == 0) {
                texts.push_back({px + 1.0, mb - tick + 2.0, 6.0, std::to_string(i * (long)kTickStepMm)});
            }
        }
        const long yFirst = static_cast<long>(std::ceil(mmAtY(mb) / kTickStepMm));
        const long yLast = static_cast<long>(std::floor(mmAtY(mt) / kTickStepMm));
        for (long i = yFirst; i <= yLast; ++i) {
            const double py = Y(i * kTickStepMm);
            appendMoveLine(cs, ml, py, ml - tick, py);
            if (i % kLabelEveryNTicks == 0) {
                texts.push_back({ml - tick, py + 3.0, 6.0, std::to_string(i * (long)kTickStepMm)});
            }
        }

        if (opts.showGrid) {
            // The one place gridSize is used. OpenSCAD's own clamp, and its
            // "major line" rule, which is deliberately asymmetric: below
            // 10mm every (10/gridSize)th line is heavier, above it every
            // gridSize'th.
            const double g = opts.gridSize >= 1.0 ? opts.gridSize : 2.0;  // so `major` is 1 or more
            const long major = static_cast<long>(g > 10.0 ? g : static_cast<long>(10.0 / g));
            const long gx0 = static_cast<long>(std::ceil(mmAtX(ml) / g));
            const long gx1 = static_cast<long>(std::floor(mmAtX(mr) / g));
            for (long i = gx0; i <= gx1; ++i) {
                const bool heavy = (i % major) == 0;
                cs += pdfNum(heavy ? kAxisGrey : kGridLightGrey) + " G\n" + (heavy ? "0.36" : "0.24") + " w\n";
                appendMoveLine(cs, X(i * g), mb, X(i * g), mt);
            }
            const long gy0 = static_cast<long>(std::ceil(mmAtY(mb) / g));
            const long gy1 = static_cast<long>(std::floor(mmAtY(mt) / g));
            for (long i = gy0; i <= gy1; ++i) {
                const bool heavy = (i % major) == 0;
                cs += pdfNum(heavy ? kAxisGrey : kGridLightGrey) + " G\n" + (heavy ? "0.36" : "0.24") + " w\n";
                appendMoveLine(cs, ml, Y(i * g), mr, Y(i * g));
            }
        }
        cs += "Q\n";

        if (opts.showScaleMsg) {
            // Without this the ruler is a mystery. It is the instruction
            // for the job the format exists to do.
            texts.push_back({ml + 1.0, mb + 2.0, 5.0,
                              "Scale is to calibrate actual printed dimension. Check both X and Y. "
                              "Measure between tick 0 and last tick"});
        }
    }

    if (opts.showFilename && !opts.designFilename.empty()) {
        texts.push_back({ml, mb - kTickMm * kPtPerMm - 10.0, 10.0, opts.designFilename});
    }

    if (!texts.empty()) {
        cs += "q\n" + pdfNum(kTextGrey) + " g\n";
        for (const PdfText& t : texts) appendText(cs, t);
        cs += "Q\n";
    }

    // -- objects ----------------------------------------------------------
    std::vector<uint8_t> stream = zlibStream(cs);
    const bool deflated = !stream.empty() && stream.size() < cs.size();
    if (!deflated) stream.assign(cs.begin(), cs.end());

    std::string info;
    if (opts.addMetaData) {
        info = "<< /Producer " + pdfString("BelfrySCAD (openscad_cpp_evaluator)") + " /CreationDate " +
                pdfString(pdfDateNow());
        if (!opts.metaTitle.empty()) info += " /Title " + pdfString(opts.metaTitle);
        if (!opts.metaAuthor.empty()) info += " /Author " + pdfString(opts.metaAuthor);
        if (!opts.metaSubject.empty()) info += " /Subject " + pdfString(opts.metaSubject);
        if (!opts.metaKeywords.empty()) info += " /Keywords " + pdfString(opts.metaKeywords);
        info += " >>";
    }

    std::vector<std::string> objects;
    objects.push_back("<< /Type /Catalog /Pages 2 0 R >>");
    objects.push_back("<< /Type /Pages /Kids [3 0 R] /Count 1 >>");
    objects.push_back("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 " + pdfNum(pageW) + " " + pdfNum(pageH) +
                       "] /Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>");
    objects.push_back("");  // 4: the content stream, assembled below
    // Base-14 Helvetica: supplied by every PDF reader, so nothing is
    // embedded and no font metrics are needed to place left-aligned text.
    objects.push_back("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>");
    if (!info.empty()) objects.push_back(info);

    std::string body = "%PDF-1.4\n%\xE2\xE3\xCF\xD3\n";
    std::vector<size_t> offsets(objects.size(), 0);
    for (size_t i = 0; i < objects.size(); ++i) {
        offsets[i] = body.size();
        body += std::to_string(i + 1) + " 0 obj\n";
        if (i == 3) {
            body += "<< /Length " + std::to_string(stream.size()) +
                     (deflated ? " /Filter /FlateDecode" : "") + " >>\nstream\n";
            body.append(reinterpret_cast<const char*>(stream.data()), stream.size());
            body += "\nendstream\n";
        } else {
            body += objects[i] + "\n";
        }
        body += "endobj\n";
    }

    const size_t xrefAt = body.size();
    body += "xref\n0 " + std::to_string(objects.size() + 1) + "\n0000000000 65535 f \n";
    for (size_t off : offsets) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%010zu 00000 n \n", off);
        body += buf;
    }
    body += "trailer\n<< /Size " + std::to_string(objects.size() + 1) + " /Root 1 0 R";
    if (!info.empty()) body += " /Info " + std::to_string(objects.size()) + " 0 R";
    body += " >>\nstartxref\n" + std::to_string(xrefAt) + "\n%%EOF\n";

    std::ofstream out(oscad::pathFromUtf8(path), std::ios::binary);
    if (!out) throw std::runtime_error("Could not open '" + path + "' for writing");
    out.write(body.data(), static_cast<std::streamsize>(body.size()));
    return warnings;
}

const std::vector<std::string>& exportExtensions() {
    static const std::vector<std::string> exts = {".3mf", ".amf", ".csg", ".dxf", ".pdf", ".stl", ".obj",
                                                  ".off", ".ply", ".pov", ".svg", ".wrl", ".x3d"};
    return exts;
}

// A mesh file holds single precision, where a larger coordinate is infinite.
static void refuseInfinite(const std::vector<float>& coords) {
    if (!std::all_of(coords.begin(), coords.end(), [](float c) { return std::isfinite(c); }))
        throw std::runtime_error("The model is too large to export: a coordinate is past 3.4e38");
}

std::vector<std::string> exportModel(const std::string& path, const std::vector<ColoredBody>& bodies,
                                      const ExportOptions& opts) {
    std::string ext = opts.format.empty() ? lowerExtension(path) : opts.format;
    if (!ext.empty() && ext[0] != '.') ext = "." + ext;
    const std::vector<std::string>& known = exportExtensions();
    if (std::find(known.begin(), known.end(), ext) == known.end()) {
        throw std::runtime_error("Unsupported export format '" + ext + "'");
    }

    // Nothing to write, in OpenSCAD's words: a 2D format calls an empty
    // model "not a 2D object", every other format calls it empty.
    if (topLevelDimension(bodies) == 0) {
        const bool twoD = ext == ".svg" || ext == ".pdf" || ext == ".dxf";
        throw std::runtime_error(twoD ? "Current top level object is not a 2D object."
                                      : "Current top level object is empty.");
    }

    if (ext == ".csg") {
        // The calls, not the bodies: 2D, 3D or both, and no mesh to check.
        if (!opts.csgTree) throw std::runtime_error("A .csg export needs the CSG tree the model was built from");
        return writeCsg(path, *opts.csgTree);
    }

    std::vector<std::string> warnings = mixedDimensionWarnings(bodies);
    const auto reportOpen = [&](const std::vector<int>& openParts) {
        for (int n : openParts) {
            warnings.push_back("part " + std::to_string(n) +
                                " is not a closed solid; its surface is written as-is, and most slicers will reject it.");
        }
    };

    if (ext == ".pdf") {
        // 2D like SVG, and equally outside the mesh pipeline.
        for (std::string& w : writePdf(path, bodies, opts.pdf)) warnings.push_back(std::move(w));
        return warnings;
    }

    if (ext == ".dxf") {
        // 2D, outside the mesh pipeline like SVG and PDF.
        writeDxf(path, bodies);
        return warnings;
    }

    if (ext == ".svg") {
        // 2D, and nothing the mesh pipeline below does applies: no merge,
        // no sliver strip, no manifoldness check. Contours are what they
        // are.
        writeSvg(path, bodies, opts.svg);
        return warnings;
    }

    // Every mesh format below: a model whose first object is 2D (or that is
    // 2D only) is not a 3D object, exactly as OpenSCAD says.
    if (topLevelDimension(bodies) == 2) throw std::runtime_error("Current top level object is not a 3D object.");

    if (isMultiObject(ext)) {
        // These keep the parts as separate objects, so each is checked on
        // its own -- that is what the file contains.
        const std::vector<std::string> bad = checkExportBodies(bodies);
        if (OSCAD_NEVER(!bad.empty())) warnings.insert(warnings.end(), bad.begin(), bad.end());  // see there
        std::vector<int> openParts;
        const std::vector<ExportObject> objects =
            splitBodiesForExport(bodies, &openParts, opts.splitComponents, opts.splitColors);
        reportOpen(openParts);
        if (objects.empty()) throw std::runtime_error("No geometry to export");
        for (const ExportObject& o : objects) refuseInfinite(o.verts);
        if (ext == ".3mf") {
            writeThreeMf(path, objects);
        } else if (ext == ".amf") {
            writeAmf(path, objects);
        } else if (ext == ".obj") {
            writeObj(path, objects);
        } else if (ext == ".ply") {
            writePly(path, objects);
        } else if (ext == ".pov") {
            writePov(path, objects, opts.pov);
        } else if (ext == ".wrl") {
            writeVrml(path, objects);
        } else {
            writeX3d(path, objects);
        }
        return warnings;
    }

    std::vector<int> openParts;
    manifold::MeshGL mesh = mergeBodies(bodies, openParts);
    refuseInfinite(mesh.vertProperties);
    reportOpen(openParts);

    if (opts.stripSlivers) {
        SliverStripReport report;
        manifold::MeshGL stripped = stripSlivers(mesh, report);
        if (report.removed > 0) {
            warnings.push_back("removed " + std::to_string(report.removed) +
                                " zero-area face(s) before writing.");
            mesh = std::move(stripped);
        }
    }

    if (mesh.triVerts.empty()) throw std::runtime_error("No geometry to export");
    // Checked AFTER merging and stripping, because that is what gets
    // written. Checking the parts instead passed a Menger sponge whose
    // 160,000 cubes were each fine and whose file was riddled with
    // duplicate faces.
    const MeshDiagnosis d = checkMesh(mesh);
    if (!d.ok()) warnings.push_back("exported mesh " + d.summary());

    if (ext == ".off") {
        writeOffMesh(path, mesh);
    } else {
        writeStlMesh(path, mesh, opts.asciiStl);
    }
    return warnings;
}

} // namespace oscadeval
