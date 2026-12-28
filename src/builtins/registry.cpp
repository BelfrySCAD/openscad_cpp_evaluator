#include "builtins.hpp"

#include "openscad_cpp_evaluator/always.hpp"
#include "openscad_cpp_evaluator/dispatch.hpp"
#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/eval_error.hpp"

namespace oscadeval {

const std::unordered_map<std::string_view, ResolveFn>& resolveDispatch() {
    static const std::unordered_map<std::string_view, ResolveFn> table = {
        {"cube", &resolveCube},
        {"sphere", &resolveSphere},
        {"cylinder", &resolveCylinder},
        {"polyhedron", &resolvePolyhedron},
        {"circle", &resolve2d},
        {"square", &resolve2d},
        {"polygon", &resolve2d},
        {"translate", &resolveTransform},
        {"rotate", &resolveTransform},
        {"scale", &resolveTransform},
        {"mirror", &resolveTransform},
        {"multmatrix", &resolveTransform},
        {"resize", &resolveTransform},
        {"color", &resolveColor},
        {"union", &resolveCsg},
        {"difference", &resolveCsg},
        {"intersection", &resolveCsg},
        {"children", &resolveChildren},
        {"render", &resolveRender},
        {"profile_time", &resolveProfileTime},
        {"breakpoint", &resolveBreakpoint},
        {"import", &resolveImport},
        {"hull", &resolveHull},
        {"minkowski", &resolveMinkowski},
        {"linear_extrude", &resolveLinearExtrude},
        {"rotate_extrude", &resolveRotateExtrude},
        {"projection", &resolveProjection},
        {"roof", &resolveRoof},
        {"fill", &resolveFill},
        {"minkowski_difference", &resolveMinkowskiDifference},
        {"simplify", &resolveSimplify},
        {"mesh_repair", &resolveMeshRepair},
        {"alpha_wrap", &resolveAlphaWrap},
        {"export_as", &resolveExportAs},
        {"levelset", &resolveLevelSet},
        {"offset", &resolveOffset},
        {"surface", &resolveSurface},
        {"text", &resolveText},
    };
    return table;
}

const std::unordered_map<std::string_view, GenerateFn>& generateDispatch() {
    static const std::unordered_map<std::string_view, GenerateFn> table = {
        {"cube", &generateCube},
        {"sphere", &generateSphere},
        {"cylinder", &generateCylinder},
        {"polyhedron", &generatePolyhedron},
        {"circle", &generate2d},
        {"square", &generate2d},
        {"polygon", &generate2d},
        {"translate", &generateTransform},
        {"rotate", &generateTransform},
        {"scale", &generateTransform},
        {"mirror", &generateTransform},
        {"multmatrix", &generateTransform},
        {"resize", &generateTransform},
        {"color", &generateColor},
        {"union", &generateCsg},
        {"difference", &generateCsg},
        {"intersection", &generateCsg},
        {"highlight", &generateHighlight},
        {"background", &generateBackground},
        {"show_only", &generateShowOnly},
        {"children", &generateChildren},
        {"intersection_for", &generateIntersectionFor},
        {"import", &generateImport},
        {"hull", &generateHull},
        {"minkowski", &generateMinkowski},
        {"linear_extrude", &generateLinearExtrude},
        {"rotate_extrude", &generateRotateExtrude},
        {"projection", &generateProjection},
        {"roof", &generateRoof},
        {"fill", &generateFill},
        {"minkowski_difference", &generateMinkowskiDifference},
        {"simplify", &generateSimplify},
        {"mesh_repair", &generateMeshRepair},
        {"alpha_wrap", &generateAlphaWrap},
        {"export_as", &generateExportAs},
        {"levelset", &generateLevelSet},
        {"offset", &generateOffset},
        {"surface", &generateSurface},
        {"text", &generateText},
    };
    return table;
}

const std::vector<std::string>* builtinParamNames(const std::string& name) {
    // Deliberately absent: the builtin *functions* other than the three
    // below. Real OpenSCAD's builtin functions read their arguments
    // positionally without going through Parameters::parse, so `sin(bogus=30)`
    // warns about nothing upstream -- verified against 2022.08.22 -- and
    // warning here would be a divergence, not a fix.
    static const std::unordered_map<std::string, std::vector<std::string>> table = {
        // -- builtin modules ---------------------------------------------
        {"cube", {"size", "center"}},
        {"sphere", {"r", "d", "style"}},
        {"cylinder", {"h", "r1", "r2", "center", "r", "d", "d1", "d2"}},
        {"polyhedron", {"points", "faces", "convexity", "triangles"}},
        {"square", {"size", "center"}},
        {"circle", {"r", "d"}},
        {"polygon", {"points", "paths", "convexity"}},
        {"translate", {"v"}},
        {"rotate", {"a", "v"}},
        {"scale", {"v"}},
        {"mirror", {"v"}},
        {"multmatrix", {"m"}},
        {"resize", {"newsize", "auto", "convexity"}},
        {"color", {"c", "alpha"}},
        {"union", {}},
        {"difference", {}},
        {"intersection", {}},
        {"hull", {}},
        {"minkowski", {"convexity"}},
        {"children", {"index", "separate"}},
        {"render", {"convexity"}},
        {"profile_time", {"label"}},
        // "repair" and "class" are this port's own additions, not upstream
        // parameters. ("id" IS upstream's, and was declared here long before
        // anything read it -- so a script filtering by id was accepted in
        // full and quietly given the whole drawing.)
        {"import",
          {"file", "layer", "convexity", "origin", "scale", "width", "height", "filename", "layername", "center", "dpi",
           "id", "class", "repair", "tolerance", "privates"}},
        {"linear_extrude", {"height", "h", "v", "scale", "center", "twist", "slices", "segments", "convexity"}},
        {"rotate_extrude", {"angle", "a", "start", "convexity"}},
        {"projection", {"cut", "convexity"}},
        {"roof", {"method", "convexity"}},
        {"fill", {}},
        {"minkowski_difference", {}},
        {"simplify", {"tolerance"}},
        {"mesh_repair", {"tolerance"}},
        {"alpha_wrap", {"alpha", "offset", "points"}},
        {"export_as", {"name"}},
        {"levelset", {"field", "bounds", "isovalue", "invert", "edge"}},
        {"offset", {"r", "delta", "chamfer"}},
        {"surface", {"file", "center", "convexity", "invert"}},
        {"text", {"text", "size", "font", "direction", "language", "script", "halign", "valign", "spacing", "em"}},
        // breakpoint() is this port's own debugger extension, no upstream
        // equivalent to mirror.
        {"breakpoint", {"condition"}},

        // -- the three builtin FUNCTIONS that do use Parameters::parse ----
        {"textmetrics", {"text", "size", "font", "direction", "language", "script", "halign", "valign", "spacing", "em"}},
        {"fontmetrics", {"size", "font", "em"}},
    };
    auto it = table.find(name);
    return it == table.end() ? nullptr : &it->second;
}

const std::vector<std::string>* builtinPositionalParams(const std::string& name) {
    // Upstream's lists are its Parameters::parse calls' first argument
    // (checked against openscad/openscad master). Only consulted when a
    // named argument comes before a positional one.
    static const std::unordered_map<std::string, std::vector<std::string>> table = {
        {"cube", {"size", "center"}},
        {"sphere", {"r"}},
        {"cylinder", {"h", "r1", "r2", "center"}},
        {"polyhedron", {"points", "faces", "convexity"}},
        {"square", {"size", "center"}},
        {"circle", {"r"}},
        {"polygon", {"points", "paths", "convexity"}},
        {"translate", {"v"}},
        {"rotate", {"a", "v"}},
        {"scale", {"v"}},
        {"mirror", {"v"}},
        {"multmatrix", {"m"}},
        {"resize", {"newsize", "auto", "convexity"}},
        {"color", {"c", "alpha"}},
        {"minkowski", {"convexity"}},
        {"children", {"index"}},
        {"render", {"convexity"}},
        {"import", {"file", "layer", "convexity", "origin", "scale"}},
        {"linear_extrude", {"height", "v", "scale", "center", "twist", "slices", "segments"}},
        {"rotate_extrude", {"angle", "start"}},
        {"projection", {"cut"}},
        {"roof", {"method"}},
        {"offset", {"r"}},
        {"surface", {"file", "center", "convexity"}},
        {"text", {"text", "size", "font"}},
        // This port's own.
        {"profile_time", {"label"}},
        {"breakpoint", {"condition"}},
        {"export_as", {"name"}},
        {"alpha_wrap", {"alpha", "offset"}},
        {"simplify", {"tolerance"}},
        {"mesh_repair", {"tolerance"}},
        {"levelset", {"field", "bounds", "isovalue", "invert", "edge"}},
    };
    auto it = table.find(name);
    return it == table.end() ? nullptr : &it->second;
}

void warnUnexpectedBuiltinArgs(Evaluator& ev, const oscad::ModularCall& call) {
    // Every builtin module has an entry; a new one without it goes unchecked.
    const std::vector<std::string>* declared = builtinParamNames(ev.callName(call));
    if (OSCAD_ALWAYS(declared)) {
        warnUnexpectedArgs(ev, *declared, call.arguments, builtinPositionalParams(call.name->name));
    }
}

} // namespace oscadeval
