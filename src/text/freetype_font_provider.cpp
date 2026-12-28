#include "openscad_cpp_evaluator/freetype_font_provider.hpp"

#include <algorithm>

#include "openscad_cpp_evaluator/always.hpp"
#include "openscad_cpp_evaluator/bundled_font_data.hpp"
#include "openscad_cpp_evaluator/font_match.hpp"

#include <ft2build.h>
#include FT_FREETYPE_H
#include FT_OUTLINE_H
#include FT_TRUETYPE_TABLES_H

#include <hb.h>
#include <hb-ot.h>

#include "openscad_cpp_parser/utf8_path.hpp"

#include <cstdio>

#include <cctype>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace oscadeval {

namespace {

// Everything crossing the FreeType/HarfBuzz boundary is in font units, so
// HarfBuzz is scaled to the em rather than to pixels: hb_font_set_scale's
// 16.16-ish "units per em" convention means positions come back in exactly
// the same space FT_LOAD_NO_SCALE reports outlines in, and the single
// `scale` factor in text_metrics.cpp converts to OpenSCAD units once, at
// the end.
void scaleHbFontToEm(hb_font_t* font, unsigned int unitsPerEm) {
    hb_font_set_scale(font, static_cast<int>(unitsPerEm), static_cast<int>(unitsPerEm));
}

// Vertical metrics come from FreeType, as they do in OpenSCAD (which shapes
// through hb-ft). For a font with no vmtx -- nearly every Latin font,
// Liberation Sans included -- the two disagree: hb-ot falls back to hhea
// ascender-descender, FreeType to OS/2 typo ascender-descender, so a ttb
// run of "abc" was 46.5 tall here and 39.1 there. Mirrors hb-ft's own
// callbacks; font units in and out, since the hb font is scaled to the em.
hb_position_t ftVAdvance(hb_font_t*, void* data, hb_codepoint_t glyph, void*) {
    FT_Face ft = static_cast<FT_Face>(data);
    if (FT_Load_Glyph(ft, glyph, FT_LOAD_NO_SCALE | FT_LOAD_NO_HINTING | FT_LOAD_VERTICAL_LAYOUT) != 0) return 0;
    return static_cast<hb_position_t>(-ft->glyph->metrics.vertAdvance);  // FreeType's vertical grows downward
}

hb_bool_t ftVOrigin(hb_font_t*, void* data, hb_codepoint_t glyph, hb_position_t* x, hb_position_t* y, void*) {
    FT_Face ft = static_cast<FT_Face>(data);
    if (FT_Load_Glyph(ft, glyph, FT_LOAD_NO_SCALE | FT_LOAD_NO_HINTING | FT_LOAD_VERTICAL_LAYOUT) != 0) return false;
    const FT_Glyph_Metrics& m = ft->glyph->metrics;
    *x = static_cast<hb_position_t>(m.horiBearingX - m.vertBearingX);
    *y = static_cast<hb_position_t>(m.horiBearingY + m.vertBearingY);
    return true;
}

// hb-ot for everything, with the vertical metrics overridden by FreeType.
// FT_New_Face opens its path with fopen(), which reads a narrow string in
// the ANSI code page on Windows, so a font under a non-ASCII folder name
// was never found there (BelfrySCAD #1185). There the file is opened with
// _wfopen and handed to FreeType as a stream, which closes it with the face
// (or at once, if the face fails to open).
FT_Error openFace(FT_Library lib, const std::string& path, FT_Long index, FT_Face* face) {
#if defined(_WIN32)
    FILE* fp = _wfopen(oscad::pathFromUtf8(path).c_str(), L"rb");
    if (!fp) return FT_Err_Cannot_Open_Resource;
    auto* stream = new FT_StreamRec{};
    _fseeki64(fp, 0, SEEK_END);
    stream->size = static_cast<unsigned long>(_ftelli64(fp));
    stream->descriptor.pointer = fp;
    // A count of 0 is a seek, which returns 0 on success.
    stream->read = [](FT_Stream s, unsigned long offset, unsigned char* buf, unsigned long count) -> unsigned long {
        FILE* f = static_cast<FILE*>(s->descriptor.pointer);
        if (_fseeki64(f, static_cast<long long>(offset), SEEK_SET) != 0) return count ? 0 : 1;
        return count ? static_cast<unsigned long>(std::fread(buf, 1, count, f)) : 0;
    };
    stream->close = [](FT_Stream s) {
        std::fclose(static_cast<FILE*>(s->descriptor.pointer));
        delete s;
    };
    FT_Open_Args args{};
    args.flags = FT_OPEN_STREAM;
    args.stream = stream;
    return FT_Open_Face(lib, &args, index, face);
#else
    return FT_New_Face(lib, path.c_str(), index, face);
#endif
}

hb_font_t* makeHbFont(hb_face_t* face, FT_Face ft, unsigned int unitsPerEm) {
    static hb_font_funcs_t* vfuncs = [] {
        hb_font_funcs_t* f = hb_font_funcs_create();
        hb_font_funcs_set_glyph_v_advance_func(f, ftVAdvance, nullptr, nullptr);
        hb_font_funcs_set_glyph_v_origin_func(f, ftVOrigin, nullptr, nullptr);
        hb_font_funcs_make_immutable(f);
        return f;
    }();
    hb_font_t* parent = hb_font_create(face);
    hb_ot_font_set_funcs(parent);
    scaleHbFontToEm(parent, unitsPerEm);
    hb_font_t* font = hb_font_create_sub_font(parent);  // everything unset delegates to parent
    hb_font_destroy(parent);
    hb_font_set_funcs(font, vfuncs, ft, nullptr);
    return font;
}

struct OutlineSink {
    GlyphContours contours;
    std::vector<std::array<double, 2>> current;
    std::array<double, 2> pen{0, 0};
    int segsPerCurve = 8;

    void flush() {
        if (current.size() >= 3) contours.push_back(current);
        current.clear();
    }
};

std::array<double, 2> pt(const FT_Vector* v) {
    return {static_cast<double>(v->x), static_cast<double>(v->y)};
}

int moveToFn(const FT_Vector* to, void* user) {
    auto* s = static_cast<OutlineSink*>(user);
    s->flush();
    s->pen = pt(to);
    s->current.push_back(s->pen);
    return 0;
}

int lineToFn(const FT_Vector* to, void* user) {
    auto* s = static_cast<OutlineSink*>(user);
    s->pen = pt(to);
    s->current.push_back(s->pen);
    return 0;
}

// Uniform in t, not in arc length -- the same approximation real OpenSCAD
// makes (DrawingCallback::curve_to, which notes that a chord-length
// iteration would be "a lot of work, little gain"). Matching it keeps
// glyph vertex counts comparable with the reference.
int conicToFn(const FT_Vector* c, const FT_Vector* to, void* user) {
    auto* s = static_cast<OutlineSink*>(user);
    const std::array<double, 2> p0 = s->pen, p1 = pt(c), p2 = pt(to);
    for (int i = 1; i <= s->segsPerCurve; ++i) {
        const double t = static_cast<double>(i) / s->segsPerCurve;
        const double u = 1.0 - t;
        s->current.push_back({u * u * p0[0] + 2 * u * t * p1[0] + t * t * p2[0],
                              u * u * p0[1] + 2 * u * t * p1[1] + t * t * p2[1]});
    }
    s->pen = p2;
    return 0;
}

int cubicToFn(const FT_Vector* c1, const FT_Vector* c2, const FT_Vector* to, void* user) {
    auto* s = static_cast<OutlineSink*>(user);
    const std::array<double, 2> p0 = s->pen, p1 = pt(c1), p2 = pt(c2), p3 = pt(to);
    for (int i = 1; i <= s->segsPerCurve; ++i) {
        const double t = static_cast<double>(i) / s->segsPerCurve;
        const double u = 1.0 - t;
        s->current.push_back(
            {u * u * u * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t * t * t * p3[0],
             u * u * u * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t * t * t * p3[1]});
    }
    s->pen = p3;
    return 0;
}

} // namespace

struct FreetypeFontProvider::Impl {
    FT_Library lib = nullptr;

    struct Face {
        FT_Face ft = nullptr;
        hb_blob_t* blob = nullptr;
        hb_face_t* hbFace = nullptr;
        hb_font_t* hbFont = nullptr;
        FontMetrics metrics;
        // A spec's fontfeatures= (#1161). A face with features is an alias
        // of an open one, sharing its FreeType/HarfBuzz objects.
        std::vector<hb_feature_t> features;
        bool alias = false;
    };

    //: A FontFace whose `path` is this is already open: its faceIndex IS
    //: the handle. Real paths cannot collide with it -- no filesystem
    //: yields a name in angle brackets from findFontFiles().
    static constexpr const char* kBundledPath = "<bundled>";

    std::vector<Face> faces;                                 // handle == index
    std::unordered_map<std::string, FontHandle> bySpec;      // resolved spec -> handle
    std::vector<FontFace> installed;                         // system font index
    bool scanned = false;

    ~Impl() {
        for (Face& f : faces) {
            if (f.alias) continue;
            hb_font_destroy(f.hbFont);
            hb_face_destroy(f.hbFace);
            hb_blob_destroy(f.blob);
            FT_Done_Face(f.ft);
        }
        FT_Done_FreeType(lib);  // refuses a null one, if FreeType never started
    }

    // `ft` is scalable, and FreeType opens no such face without an em size.
    static FontMetrics readMetrics(FT_Face ft) {
        FontMetrics m;
        m.unitsPerEm = ft->units_per_EM;
        m.ascent = ft->ascender;
        m.descent = ft->descender;
        // FreeType's `height` is the full baseline-to-baseline distance,
        // i.e. ascent - descent + lineGap, so the gap is what's left over.
        // fontmetrics() adds them back up for `interline`; going through
        // lineGap keeps FontProvider's contract (hhea-style fields) the
        // same for any other implementation.
        m.lineGap = ft->height - (ft->ascender - ft->descender);
        m.yMax = ft->bbox.yMax;
        m.yMin = ft->bbox.yMin;
        m.family = ft->family_name ? ft->family_name : "";
        m.style = ft->style_name ? ft->style_name : "";
        return m;
    }

    // Returns the handle, or nullopt if the file/face can't be used --
    // callers fall back to the bundled font rather than failing the render.
    std::optional<FontHandle> openFile(const std::string& path, int index) {
        Face f;
        if (openFace(lib, path, index, &f.ft) != 0) return std::nullopt;
        if (!FT_IS_SCALABLE(f.ft)) {
            FT_Done_Face(f.ft);
            return std::nullopt;
        }
        f.blob = hb_blob_create_from_file_or_fail(path.c_str());
        if (OSCAD_NEVER(!f.blob)) {  // the file FreeType has just opened, gone
            FT_Done_Face(f.ft);
            return std::nullopt;
        }
        f.hbFace = hb_face_create(f.blob, static_cast<unsigned>(index));
        f.metrics = readMetrics(f.ft);
        f.hbFont = makeHbFont(f.hbFace, f.ft, static_cast<unsigned>(f.metrics.unitsPerEm));
        faces.push_back(f);
        return faces.size() - 1;
    }

    // Every bundled face, in order -- handle 0 is Liberation Sans Regular,
    // the default and the last-resort fallback. The rest are its other
    // styles, then Liberation Serif and Mono (#1161). Without the styles,
    // a `style=` request that nothing installed can satisfy used to fall
    // silently back to regular, which is what made
    // fontmetrics("Liberation Sans:style=bold") report Regular's numbers
    // (BelfrySCAD #381). Face i is kBundledFonts[i], so none may be missing.
    void openBundled() {
        for (std::size_t i = 0; i < kBundledFontCount; ++i) {
            const BundledFont& src = kBundledFonts[i];
            Face f;
            // Fonts of our own, compiled in: only a lack of memory stops them.
            [[maybe_unused]] const FT_Error error = FT_New_Memory_Face(
                lib, reinterpret_cast<const FT_Byte*>(src.data), static_cast<FT_Long>(src.size), 0, &f.ft);
            if (OSCAD_NEVER(error != 0)) throw std::runtime_error("FreetypeFontProvider: bundled font failed to load");
            f.blob = hb_blob_create(reinterpret_cast<const char*>(src.data),
                                    static_cast<unsigned>(src.size), HB_MEMORY_MODE_READONLY, nullptr, nullptr);
            f.hbFace = hb_face_create(f.blob, 0);
            f.metrics = readMetrics(f.ft);
            f.hbFont = makeHbFont(f.hbFace, f.ft, static_cast<unsigned>(f.metrics.unitsPerEm));
            faces.push_back(f);
        }
    }

    // A face as the matcher sees it: family, style, and its weight and
    // slant on fontconfig's scale (#1161). The OS/2 weight when there is
    // one, else FreeType's bold flag. `f` has a family name.
    static FontFace describe(FT_Face f, std::string path, int index) {
        FontFace out{std::move(path), index, f->family_name,
                     f->style_name ? f->style_name : ""};
        const auto* os2 = static_cast<const TT_OS2*>(FT_Get_Sfnt_Table(f, FT_SFNT_OS2));
        out.weight = os2 && os2->usWeightClass ? fontconfigWeight(os2->usWeightClass)
                                               : (f->style_flags & FT_STYLE_FLAG_BOLD) ? 200 : 80;
        if (os2) out.width = fontconfigWidth(os2->usWidthClass);
        if (f->style_flags & FT_STYLE_FLAG_ITALIC) {
            std::string st = out.style;
            for (char& ch : st) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            out.slant = st.find("oblique") != std::string::npos ? 110 : 100;
        }
        return out;
    }

    // Reads family/style out of every face of every installed font file.
    // Deferred until a spec actually names a font: the common case (no
    // font=, or font= for a family already resolved once) never pays for
    // it, and on a machine with a few hundred fonts it is the only part of
    // this provider that costs real time.
    void scanInstalled() {
        if (scanned) return;
        scanned = true;
        // The bundled faces go in FIRST, so what a given family+style
        // resolves to does not depend on what the machine happens to have
        // installed -- the same script draws the same shapes everywhere.
        // Their "path" is the sentinel below and their faceIndex is the
        // already-open handle, so resolveFont skips opening a file at all.
        for (std::size_t i = 0; i < kBundledFontCount; ++i) {
            installed.push_back(describe(faces[i].ft, kBundledPath, static_cast<int>(i)));
        }
        for (const std::string& path : findFontFiles()) {
            FT_Face probe = nullptr;
            if (openFace(lib, path, -1, &probe) != 0) continue;
            const long count = probe->num_faces;
            FT_Done_Face(probe);
            for (long i = 0; i < count; ++i) {
                FT_Face f = nullptr;
                if (openFace(lib, path, i, &f) != 0) continue;
                if (FT_IS_SCALABLE(f) && f->family_name) {
                    installed.push_back(describe(f, path, static_cast<int>(i)));
                }
                FT_Done_Face(f);
            }
        }
    }
};

FreetypeFontProvider::FreetypeFontProvider() : impl_(std::make_unique<Impl>()) {
    [[maybe_unused]] const FT_Error error = FT_Init_FreeType(&impl_->lib);
    if (OSCAD_NEVER(error != 0)) {  // out of memory
        throw std::runtime_error("FreetypeFontProvider: FreeType failed to initialize");
    }
    impl_->openBundled(); // handle 0, the default and the last-resort fallback
}

FreetypeFontProvider::~FreetypeFontProvider() = default;

FontHandle FreetypeFontProvider::resolveFont(const std::string& spec) {
    FontSpec parsed = parseFontSpec(spec);
    if (parsed.families.empty()) {
        // font=":style=bold" -- a style with no family names the DEFAULT
        // family in that style, which is what fontconfig does with it and
        // what BOSL2's text3d() example relies on (BelfrySCAD #405).
        // Returning handle 0 here silently drew Regular.
        if (parsed.styles.empty() && parsed.weights.empty() && parsed.slants.empty() && parsed.widths.empty() &&
            parsed.features.empty())
            return 0;
        parsed.families.push_back(impl_->faces[0].metrics.family);
    }

    const auto cached = impl_->bySpec.find(spec);
    if (cached != impl_->bySpec.end()) return cached->second;

    impl_->scanInstalled();
    FontHandle handle = 0;
    std::optional<FontFace> hit = matchFace(parsed, impl_->installed);
    if (!hit && (!parsed.styles.empty() || !parsed.weights.empty() || !parsed.slants.empty() || !parsed.widths.empty() ||
                 !parsed.features.empty())) {
        // No such family: the default family, in the face asked for, as
        // fontconfig falls back ("slant=italic:weight=black" reads its
        // first part as a family name, and still comes out bold).
        parsed.families = {impl_->faces[0].metrics.family};
        hit = matchFace(parsed, impl_->installed);
    }
    if (hit) {
        handle = hit->path == Impl::kBundledPath ? static_cast<FontHandle>(hit->faceIndex)
                                                  : impl_->openFile(hit->path, hit->faceIndex).value_or(0);
    }
    std::vector<hb_feature_t> features;
    for (const std::string& f : parsed.features) {
        hb_feature_t feature;
        if (hb_feature_from_string(f.c_str(), -1, &feature)) features.push_back(feature);  // junk is skipped
    }
    if (!features.empty()) {
        Impl::Face alias = impl_->faces[handle];
        alias.features = std::move(features);
        alias.alias = true;
        impl_->faces.push_back(alias);
        handle = impl_->faces.size() - 1;
    }
    impl_->bySpec[spec] = handle;
    return handle;
}

std::vector<FontFace> FreetypeFontProvider::listFonts() {
    impl_->scanInstalled();
    std::vector<FontFace> out = impl_->installed;
    // A family installed in several files, or listed both bundled and
    // installed, should appear once per STYLE, not once per file.
    std::sort(out.begin(), out.end(), [](const FontFace& a, const FontFace& b) {
        if (a.family != b.family) return a.family < b.family;
        return a.style < b.style;
    });
    out.erase(std::unique(out.begin(), out.end(),
                           [](const FontFace& a, const FontFace& b) {
                               return a.family == b.family && a.style == b.style;
                           }),
              out.end());
    return out;
}

FontMetrics FreetypeFontProvider::metrics(FontHandle handle) {
    if (handle >= impl_->faces.size()) return impl_->faces[0].metrics;
    return impl_->faces[handle].metrics;
}

std::vector<ShapedGlyph> FreetypeFontProvider::shapeText(FontHandle handle, const std::string& utf8,
                                                         const ShapeOptions& opts) {
    if (handle >= impl_->faces.size()) handle = 0;
    hb_font_t* font = impl_->faces[handle].hbFont;

    hb_buffer_t* buf = hb_buffer_create();
    hb_buffer_add_utf8(buf, utf8.c_str(), static_cast<int>(utf8.size()), 0, static_cast<int>(utf8.size()));
    if (!opts.direction.empty()) {
        hb_buffer_set_direction(buf, hb_direction_from_string(opts.direction.c_str(), -1));
    }
    if (!opts.script.empty()) {
        hb_buffer_set_script(buf, hb_script_from_string(opts.script.c_str(), -1));
    }
    if (!opts.language.empty()) {
        hb_buffer_set_language(buf, hb_language_from_string(opts.language.c_str(), -1));
    }
    // Fills in only what wasn't set above, from the text itself -- the
    // same job real OpenSCAD's detect_properties()/detect_script() does by
    // hand before shaping.
    hb_buffer_guess_segment_properties(buf);
    const std::vector<hb_feature_t>& features = impl_->faces[handle].features;
    hb_shape(font, buf, features.data(), static_cast<unsigned>(features.size()));

    unsigned int count = 0;
    const hb_glyph_info_t* info = hb_buffer_get_glyph_infos(buf, &count);
    const hb_glyph_position_t* pos = hb_buffer_get_glyph_positions(buf, &count);

    std::vector<ShapedGlyph> out;
    out.reserve(count);
    for (unsigned int i = 0; i < count; ++i) {
        out.push_back(ShapedGlyph{info[i].codepoint, static_cast<double>(pos[i].x_offset),
                                  static_cast<double>(pos[i].y_offset), static_cast<double>(pos[i].x_advance),
                                  static_cast<double>(pos[i].y_advance)});
    }
    hb_buffer_destroy(buf);
    return out;
}

std::optional<std::array<double, 4>> FreetypeFontProvider::glyphInkBounds(FontHandle handle, GlyphId glyph) {
    if (handle >= impl_->faces.size()) handle = 0;
    FT_Face ft = impl_->faces[handle].ft;
    // Measured exactly as OpenSCAD measures it: the glyph loaded hinted
    // (FT_LOAD_DEFAULT) at FT_Set_Char_Size(1e5, 100 dpi), and its box
    // grid-fitted -- grown outward to whole 64ths, as FT_Glyph_Get_CBox's
    // FT_GLYPH_BBOX_GRIDFIT does. Every textmetrics() box value, and so
    // halign/valign, lands on that grid (size * 0.00064). Every other load
    // here is FT_LOAD_NO_SCALE, which ignores the char size, so setting it
    // once on the shared face disturbs nothing.
    constexpr FT_F26Dot6 kCharSize = 100000;
    if (ft->size->metrics.y_ppem == 0) {
        // A scalable face refuses only a size of 0 or over 65,535 pixels an em; this is 2,170.
        [[maybe_unused]] const FT_Error error = FT_Set_Char_Size(ft, 0, kCharSize, 100, 100);
        if (OSCAD_NEVER(error != 0)) return std::nullopt;
    }
    if (FT_Load_Glyph(ft, glyph, FT_LOAD_DEFAULT) != 0) return std::nullopt;
    if (ft->glyph->outline.n_contours == 0) return std::nullopt;

    FT_BBox box;
    FT_Outline_Get_CBox(&ft->glyph->outline, &box);
    box.xMin &= ~63;
    box.yMin &= ~63;
    box.xMax = (box.xMax + 63) & ~63;
    box.yMax = (box.yMax + 63) & ~63;
    // A contour that encloses nothing draws nothing; real OpenSCAD applies
    // the same xMax>xMin && yMax>yMin test before letting a glyph
    // contribute to the text bounding box.
    if (box.xMax <= box.xMin || box.yMax <= box.yMin) return std::nullopt;
    // Back to font units, which measureText scales by size*(100/72)/em.
    const double toFontUnits = ft->units_per_EM * 0.72 / kCharSize;
    return std::array<double, 4>{box.xMin * toFontUnits, box.yMin * toFontUnits, box.xMax * toFontUnits,
                                 box.yMax * toFontUnits};
}

GlyphContours FreetypeFontProvider::glyphOutline(FontHandle handle, GlyphId glyph, int segsPerCurve) {
    if (handle >= impl_->faces.size()) handle = 0;
    FT_Face ft = impl_->faces[handle].ft;
    if (FT_Load_Glyph(ft, glyph, FT_LOAD_NO_SCALE | FT_LOAD_NO_HINTING) != 0) return {};

    OutlineSink sink;
    sink.segsPerCurve = segsPerCurve < 1 ? 1 : segsPerCurve;

    FT_Outline_Funcs funcs;
    funcs.move_to = moveToFn;
    funcs.line_to = lineToFn;
    funcs.conic_to = conicToFn;
    funcs.cubic_to = cubicToFn;
    funcs.shift = 0;
    funcs.delta = 0;

    // FT_Load_Glyph checks the outline it gives, and none of the functions above fails.
    [[maybe_unused]] const FT_Error error = FT_Outline_Decompose(&ft->glyph->outline, &funcs, &sink);
    if (OSCAD_NEVER(error != 0)) return {};
    sink.flush();
    return sink.contours;
}

} // namespace oscadeval
