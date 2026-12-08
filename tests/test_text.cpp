#include "openscad_cpp_evaluator/evaluator.hpp"
#include "openscad_cpp_evaluator/freetype_font_provider.hpp"

#include <algorithm>
#include <array>
#include "openscad_cpp_evaluator/font_match.hpp"
#include "openscad_cpp_evaluator/text_metrics.hpp"

#include "test_helpers.hpp"

#include <gtest/gtest.h>

using namespace oscadeval;
using namespace oscadeval::test;

namespace {

using V = std::vector<double>;

Value asExpr(const std::string& code, Evaluator& ev) {
    std::vector<std::unique_ptr<oscad::ASTNode>> ast;
    const oscad::Expression* expr = exprSrc(code, ast);
    auto scope = oscad::buildScopes(ast);
    EvalContext ctx = EvalContext::makeRoot(scope.get());
    return ev.evalExprMaybeCompiled(*expr, ctx);
}

double asNum(const Value& v) { return std::get<double>(v); }

Value objGet(const Value& obj, const std::string& key) {
    for (const auto& [k, v] : std::get<ObjectPtr>(obj)->items) {
        if (k == key) return v;
    }
    return Value{};
}

} // namespace

// -- text() -----------------------------------------------------------

TEST(Text, ProducesNonEmptyCrossSectionForNonEmptyString) {
    Evaluated e = evalSrc("text(\"Hi\", size=10, $fn=32);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_GT(e.bodies[0].section->Area(), 0.0);
}

TEST(Text, EmptyStringProducesEmptySection) {
    Evaluated e = evalSrc("text(\"\", size=10);");
    ASSERT_EQ(e.bodies.size(), 1u);
    ASSERT_TRUE(e.bodies[0].section.has_value());
    EXPECT_TRUE(e.bodies[0].section->IsEmpty());
}

TEST(Text, LargerSizeProducesLargerBoundingBox) {
    Evaluated small = evalSrc("text(\"A\", size=5, $fn=32);");
    Evaluated large = evalSrc("text(\"A\", size=20, $fn=32);");
    ASSERT_TRUE(small.bodies[0].section.has_value());
    ASSERT_TRUE(large.bodies[0].section.has_value());
    EXPECT_GT(large.bodies[0].section->Area(), small.bodies[0].section->Area() * 2.0);
}

TEST(Text, HalignCenterShiftsBoundingBoxLeftOfLeftAlign) {
    Evaluated left = evalSrc("text(\"AAA\", size=10, halign=\"left\", $fn=16);");
    Evaluated center = evalSrc("text(\"AAA\", size=10, halign=\"center\", $fn=16);");
    manifold::Rect leftBounds = left.bodies[0].section->Bounds();
    manifold::Rect centerBounds = center.bodies[0].section->Bounds();
    EXPECT_LT(centerBounds.min.x, leftBounds.min.x);
}

TEST(Text, SpacingIncreasesAdvanceWithoutChangingGlyphCount) {
    Evaluated normal = evalSrc("text(\"AB\", size=10, spacing=1, $fn=16);");
    Evaluated wide = evalSrc("text(\"AB\", size=10, spacing=3, $fn=16);");
    manifold::Rect normalBounds = normal.bodies[0].section->Bounds();
    manifold::Rect wideBounds = wide.bodies[0].section->Bounds();
    EXPECT_GT(wideBounds.max.x - wideBounds.min.x, normalBounds.max.x - normalBounds.min.x);
}

// -- textmetrics() --------------------------------------------------------

TEST(Textmetrics, ReturnsAllExpectedKeysInOrder) {
    Evaluator ev;
    Value v = asExpr("textmetrics(text=\"Hi\", size=10)", ev);
    const auto& items = std::get<ObjectPtr>(v)->items;
    ASSERT_EQ(items.size(), 6u);
    EXPECT_EQ(items[0].first, "position");
    EXPECT_EQ(items[1].first, "size");
    EXPECT_EQ(items[2].first, "ascent");
    EXPECT_EQ(items[3].first, "descent");
    EXPECT_EQ(items[4].first, "offset");
    EXPECT_EQ(items[5].first, "advance");
}

TEST(Textmetrics, AdvanceXIsPositiveForNonEmptyText) {
    Evaluator ev;
    Value v = asExpr("textmetrics(text=\"Hi\", size=10)", ev);
    Value advance = objGet(v, "advance");
    const auto& items = std::get<ListPtr>(advance)->items;
    EXPECT_GT(asNum(items[0]), 0.0);
    EXPECT_DOUBLE_EQ(asNum(items[1]), 0.0);
}

// Vertical runs, against OpenSCAD 2026.02.01 (it hints, so ~0.01 apart).
// Its vertical metrics are FreeType's -- OS/2 typo ascender-descender for a
// font without vmtx -- not hb-ot's hhea fallback, which gave 46.5 here.
namespace {
double vec(const Value& obj, const std::string& key, int i) {
    return asNum(std::get<ListPtr>(objGet(obj, key))->items[i]);
}
} // namespace

TEST(Textmetrics, VerticalRunMatchesOpenscad) {
    Evaluator ev;
    Value v = asExpr("textmetrics(\"abc\", size=10, direction=\"ttb\")", ev);
    EXPECT_NEAR(vec(v, "advance", 1), -39.1032, 1e-3);
    EXPECT_NEAR(vec(v, "position", 0), -3.2733, 0.01);
    EXPECT_NEAR(vec(v, "position", 1), -36.3957, 0.01);
    EXPECT_NEAR(vec(v, "size", 1), 33.6848, 0.01);
    EXPECT_NEAR(asNum(objGet(v, "ascent")), 10.0672, 0.01);  // the glyphs' own, not their placement
}

TEST(Textmetrics, VerticalRunAlignsByItsOwnRules) {
    Evaluator ev;
    Value lc = asExpr("textmetrics(\"abc\", size=10, direction=\"ttb\", halign=\"left\", valign=\"center\")", ev);
    EXPECT_NEAR(vec(lc, "offset", 0), 3.2733, 0.01);
    EXPECT_NEAR(vec(lc, "offset", 1), 19.5516, 1e-3);
    Value rb = asExpr("textmetrics(\"abc\", size=10, direction=\"ttb\", halign=\"right\", valign=\"bottom\")", ev);
    EXPECT_NEAR(vec(rb, "offset", 0), -3.8627, 0.01);
    EXPECT_NEAR(vec(rb, "offset", 1), 39.1032, 1e-3);
}

// OpenSCAD 2026.02.01's warnings, verbatim. Inkless text never reaches
// its alignment code there, so it does not warn.
TEST(Text, UnknownAlignmentWarnsAsOpenscadDoes) {
    const std::pair<const char*, std::vector<std::string>> cases[] = {
        {"m = textmetrics(\"ab\", halign=\"middle\");",
         {"Unknown value for the halign parameter (use \"left\", \"right\" or \"center\"): 'middle'"}},
        {"m = textmetrics(\"ab\", valign=\"mid\");",
         {"Unknown value for the valign parameter (use \"baseline\", \"bottom\", \"top\" or \"center\"): 'mid'"}},
        {"m = textmetrics(\"ab\", direction=\"ttb\", valign=\"baseline\");",
         {"Don't use valign=\"baseline\" with vertical layouts"}},
        {"text(\"ab\", direction=\"ttb\", halign=\"x\", valign=\"y\");",
         {"Unknown value for the halign parameter (use \"left\", \"right\" or \"center\"): 'x'",
          "Unknown value for the valign parameter (use \"baseline\", \"bottom\", \"top\" or \"center\"): 'y'"}},
        {"m = textmetrics(\"  \", halign=\"bogus\");", {}},
        {"m = textmetrics(\"ab\", halign=\"default\", valign=\"default\");", {}},
        {"m = textmetrics(\"ab\", direction=\"ttb\", valign=\"top\");", {}},
    };
    for (const auto& [src, want] : cases) {
        std::vector<std::string> log;
        evalSrc(src, [&](const std::string& m) { log.push_back(m); });
        ASSERT_EQ(log.size(), want.size()) << src;
        for (size_t i = 0; i < want.size(); ++i) {
            EXPECT_EQ(log[i], "WARNING: " + want[i] + " in file <string>, line 1") << src;
        }
    }
}

TEST(Textmetrics, InklessTextIsNotAligned) {
    Evaluator ev;
    Value v = asExpr("textmetrics(\"  \", size=10, halign=\"right\")", ev);
    EXPECT_EQ(vec(v, "offset", 0), 0.0);
    EXPECT_GT(vec(v, "advance", 0), 7.0);
}

TEST(Textmetrics, AscentIsPositiveDescentIsNonPositive) {
    Evaluator ev;
    Value v = asExpr("textmetrics(text=\"Hi\", size=10)", ev);
    EXPECT_GT(asNum(objGet(v, "ascent")), 0.0);
    EXPECT_LE(asNum(objGet(v, "descent")), 0.0);
}

TEST(Textmetrics, LargerSizeScalesAdvanceProportionally) {
    Evaluator ev;
    Value v10 = asExpr("textmetrics(text=\"Hi\", size=10)", ev);
    Value v20 = asExpr("textmetrics(text=\"Hi\", size=20)", ev);
    const double adv10 = asNum(std::get<ListPtr>(objGet(v10, "advance"))->items[0]);
    const double adv20 = asNum(std::get<ListPtr>(objGet(v20, "advance"))->items[0]);
    EXPECT_NEAR(adv20, adv10 * 2.0, 1e-6);
}

TEST(Textmetrics, MultiByteUtf8CodepointsDecodeWithoutCrashing) {
    // utf8DecodeAll's own 2-byte/3-byte/4-byte continuation-sequence
    // branches -- every other text()/textmetrics() test in this file uses
    // plain ASCII, which only ever exercises the single-byte fallback.
    // Whether the bundled font actually maps each codepoint to a glyph
    // doesn't matter here (an unmapped codepoint is simply skipped per
    // measureText's own documented rule) -- decoding itself must not
    // corrupt the byte stream or crash regardless.
    Evaluator ev;
    // U+00E9 (2-byte, "é"), U+20AC (3-byte, "€"), U+1F600 (4-byte, an emoji).
    Value v = asExpr("textmetrics(text=\"a\xC3\xA9\xE2\x82\xACz\xF0\x9F\x98\x80\", size=10)", ev);
    Value advance = objGet(v, "advance");
    const auto& items = std::get<ListPtr>(advance)->items;
    EXPECT_GT(asNum(items[0]), 0.0);
}

// em (upstream 2026-03, openscad #4304): `em` sets the em square, i.e.
// size = em * 72/100, and wins over `size` with a warning. Positional at
// index 9 in textmetrics and 2 in fontmetrics, as upstream's parameter
// lists put it; text() takes it by name only, like its other options.
TEST(Text, EmIsSizeTimes72Over100) {
    const std::pair<const char*, std::vector<std::string>> cases[] = {
        {"echo(str(textmetrics(\"Hi\", em=10)) == str(textmetrics(\"Hi\", size=7.2)));", {"ECHO: true"}},
        {"echo(str(textmetrics(\"Hi\", 3, \"\", \"ltr\", \"en\", \"latin\", \"left\", \"baseline\", 1, 10))"
         " == str(textmetrics(\"Hi\", size=7.2)));",
         {"WARNING: textmetrics: \"size\" ignored when \"em\" is set in file <string>, line 1", "ECHO: true"}},
        {"echo(str(fontmetrics(em=10)) == str(fontmetrics(size=7.2)));", {"ECHO: true"}},
        // Inside a function, so the compiled (VM) call path is covered too.
        {"function f() = textmetrics(\"Hi\", em=10); echo(str(f()) == str(textmetrics(\"Hi\", size=7.2)));",
         {"ECHO: true"}},
        {"echo(str(fontmetrics(undef, \"\", 10)) == str(fontmetrics(size=7.2)));", {"ECHO: true"}},
        {"m = fontmetrics(size=3, em=10);",
         {"WARNING: fontmetrics: \"size\" ignored when \"em\" is set in file <string>, line 1"}},
        {"text(\"Hi\", size=3, em=10);",
         {"WARNING: text: \"size\" ignored when \"em\" is set in file <string>, line 1"}},
    };
    for (const auto& [src, want] : cases) {
        std::vector<std::string> log;
        evalSrc(src, [&](const std::string& m) { log.push_back(m); });
        EXPECT_EQ(log, want) << src;
    }
    Evaluated em = evalSrc("text(\"A\", em=10, $fn=32);");
    Evaluated size = evalSrc("text(\"A\", size=7.2, $fn=32);");
    EXPECT_NEAR(em.bodies[0].section->Area(), size.bodies[0].section->Area(), 1e-9);
}

// -- fontmetrics() --------------------------------------------------------

TEST(Fontmetrics, ReturnsAllExpectedKeysInOrder) {
    Evaluator ev;
    Value v = asExpr("fontmetrics(size=10)", ev);
    const auto& items = std::get<ObjectPtr>(v)->items;
    ASSERT_EQ(items.size(), 4u);
    EXPECT_EQ(items[0].first, "nominal");
    EXPECT_EQ(items[1].first, "max");
    EXPECT_EQ(items[2].first, "interline");
    EXPECT_EQ(items[3].first, "font");
}

TEST(Fontmetrics, BundledFontFamilyIsLiberationSans) {
    Evaluator ev;
    Value v = asExpr("fontmetrics(size=10)", ev);
    Value font = objGet(v, "font");
    EXPECT_EQ(std::get<SharedString>(objGet(font, "family")), "Liberation Sans");
}

TEST(Fontmetrics, NominalAscentIsPositive) {
    Evaluator ev;
    Value v = asExpr("fontmetrics(size=10)", ev);
    Value nominal = objGet(v, "nominal");
    EXPECT_GT(asNum(objGet(nominal, "ascent")), 0.0);
}

TEST(Fontmetrics, UnmatchedFontFallsBackToTheBundledOne) {
    // fontconfig-style matching never fails -- an unavailable font
    // silently becomes the nearest available one, which for this provider
    // is always the bundled font. A model asking for a font the machine
    // doesn't have must still render, not error.
    Evaluator ev;
    Value v = asExpr("fontmetrics(size=10, font=\"No Such Font Exists Anywhere\")", ev);
    EXPECT_EQ(std::get<SharedString>(objGet(objGet(v, "font"), "family")), "Liberation Sans");
}

// -- shaping ---------------------------------------------------------------

TEST(TextShaping, KerningPullsAPairTighterThanItsGlyphsMeasuredApart) {
    // The whole reason layout goes through a shaper: "AV" is a kern pair
    // in Liberation Sans, so shaping the run must produce a shorter
    // advance than adding up the two glyphs' own advance widths. Measuring
    // per character, as a naive layout does, cannot see this.
    Evaluator ev;
    const auto advanceOf = [&](const std::string& s) {
        Value v = asExpr("textmetrics(text=\"" + s + "\", size=10)", ev);
        return asNum(std::get<ListPtr>(objGet(v, "advance"))->items[0]);
    };
    const double apart = advanceOf("A") + advanceOf("V");
    const double shaped = advanceOf("AV");
    EXPECT_LT(shaped, apart);
    // A kern, not a collapse: the pair is still nearly as wide as its parts.
    EXPECT_GT(shaped, apart * 0.9);
}

TEST(TextShaping, DirectionAndScriptAreAcceptedAndMeasured) {
    // Explicit direction/script are passed to the shaper rather than
    // ignored. Whether the bundled font covers the script doesn't matter
    // here -- what matters is that the options reach it and a run comes
    // back measurable.
    Evaluator ev;
    Value v = asExpr("textmetrics(text=\"abc\", size=10, direction=\"rtl\", script=\"Latn\", language=\"en\")", ev);
    EXPECT_GT(asNum(std::get<ListPtr>(objGet(v, "advance"))->items[0]), 0.0);
}

TEST(TextShaping, TrailingSpaceAdvancesThePenWithoutGrowingTheInkBox) {
    Evaluator ev;
    Value bare = asExpr("textmetrics(text=\"Hi\", size=10)", ev);
    Value spaced = asExpr("textmetrics(text=\"Hi \", size=10)", ev);
    const auto width = [&](const Value& v) { return asNum(std::get<ListPtr>(objGet(v, "size"))->items[0]); };
    const auto advance = [&](const Value& v) { return asNum(std::get<ListPtr>(objGet(v, "advance"))->items[0]); };
    EXPECT_NEAR(width(spaced), width(bare), 1e-9);
    EXPECT_GT(advance(spaced), advance(bare));
}

TEST(Text, CounterOfAnOIsAHoleNotAFilledBlob) {
    // Glyph contours are wound so that inner contours run opposite the
    // outer one; building the CrossSection with the NonZero fill rule is
    // what turns that into a hole. If the rule or the winding were wrong,
    // the 'o' would come out solid and its area would match its bounds.
    Evaluated e = evalSrc("text(\"o\", size=20, $fn=32);");
    ASSERT_TRUE(e.bodies[0].section.has_value());
    const manifold::Rect b = e.bodies[0].section->Bounds();
    const double boxArea = (b.max.x - b.min.x) * (b.max.y - b.min.y);
    EXPECT_GT(e.bodies[0].section->Area(), 0.0);
    EXPECT_LT(e.bodies[0].section->Area(), boxArea * 0.75);
}

// -- font matching (pure, no system fonts involved) ------------------------

TEST(FontMatch, ParsesFamilyListAndStyle) {
    const FontSpec s = parseFontSpec("Helvetica, Arial ,sans-serif:style=Bold Italic");
    ASSERT_EQ(s.families.size(), 3u);
    EXPECT_EQ(s.families[0], "Helvetica");
    EXPECT_EQ(s.families[1], "Arial");
    EXPECT_EQ(s.families[2], "sans-serif");
    EXPECT_EQ(s.styles, std::vector<std::string>{"Bold Italic"});
}

TEST(FontMatch, ParsesStyleWeightAndSlant) {
    // A bare constant is its own property, as in fontconfig (#1161).
    EXPECT_EQ(parseFontSpec("Courier New:Bold").weights, V{200});
    EXPECT_EQ(parseFontSpec("Courier New:Italic").slants, V{100});
    EXPECT_TRUE(parseFontSpec("Courier New:Bold").styles.empty());
    EXPECT_TRUE(parseFontSpec("Courier New:Foo").weights.empty());       // other bare words: ignored
    EXPECT_EQ(parseFontSpec("Courier New:size=12:style=Oblique").styles, std::vector<std::string>{"Oblique"});
    EXPECT_EQ(parseFontSpec("Courier New:weight=200").weights, V{200});
    EXPECT_EQ(parseFontSpec("Courier New:weight=Black").weights, V{210});
    EXPECT_EQ(parseFontSpec("Courier New:slant=oblique").slants, V{110});
    EXPECT_EQ(parseFontSpec("Courier New:weight=bold:weight=thin").weights, (V{200, 0}));   // a list, in order
    EXPECT_EQ(parseFontSpec("Courier New:slant=sideways").slants, V{0});  // an integer: junk is 0
    EXPECT_TRUE(parseFontSpec("Courier New:lang=fr:size=3").valid);
}

TEST(FontMatch, AnUnparseableSpecIsInvalid) {
    // fontconfig refuses these, and OpenSCAD then draws nothing (#1161).
    EXPECT_FALSE(parseFontSpec("Liberation Sans:bogus=3").valid);
    EXPECT_FALSE(parseFontSpec("Liberation Sans:SLANT=italic").valid);   // names are case-sensitive
    EXPECT_FALSE(parseFontSpec("Liberation Sans:weight=heavyish").valid);
    EXPECT_TRUE(parseFontSpec("Liberation Sans:weight=").valid);
    // A double property takes only ITS constants; an integer one reads junk as 0.
    EXPECT_FALSE(parseFontSpec("Helvetica Neue:weight=italic").valid);
    EXPECT_FALSE(parseFontSpec("Helvetica Neue:width=bold").valid);
    EXPECT_FALSE(parseFontSpec("Helvetica Neue:width=junk:bold").valid);
    EXPECT_TRUE(parseFontSpec("Helvetica Neue:slant=bold").valid);
    EXPECT_TRUE(parseFontSpec(":spacing=junk").valid);
}

TEST(FontMatch, ParsesWidthSpacingAndFeatures) {
    EXPECT_EQ(parseFontSpec("A:condensed").widths, V{75});
    EXPECT_EQ(parseFontSpec("A:width=normal").widths, V{100});
    EXPECT_EQ(parseFontSpec("A:normal").weights, V{80});   // a bare word takes the first: weight
    EXPECT_TRUE(parseFontSpec("A:normal").widths.empty());
    EXPECT_EQ(parseFontSpec("A:width=63:width=200").widths, (V{63, 200}));
    // spacing=mono puts monospace first, even over a named family; any 100 counts.
    EXPECT_EQ(parseFontSpec("A:spacing=mono").families, (std::vector<std::string>{"monospace", "A"}));
    EXPECT_EQ(parseFontSpec(":mono").families, (std::vector<std::string>{"monospace"}));
    EXPECT_EQ(parseFontSpec(":spacing=100.5").families, (std::vector<std::string>{"monospace"}));
    EXPECT_EQ(parseFontSpec(":spacing=proportional:spacing=mono").families.size(), 1u);
    EXPECT_TRUE(parseFontSpec(":spacing=99").families.empty());
    EXPECT_TRUE(parseFontSpec(":spacing=charcell").families.empty());
    // The first fontfeatures= wins, up to a ',', split on ';'.
    EXPECT_EQ(parseFontSpec("A:fontfeatures=-liga ; +smcp").features, (std::vector<std::string>{"-liga", "+smcp"}));
    EXPECT_EQ(parseFontSpec("A:fontfeatures=-liga,+smcp").features, (std::vector<std::string>{"-liga"}));
    EXPECT_EQ(parseFontSpec("A:fontfeatures=-liga:fontfeatures=+smcp").features, (std::vector<std::string>{"-liga"}));
}

TEST(FontMatch, WidthBreaksTiesAfterWeight) {
    // Helvetica Neue's shape: condensed only in Bold and Black. Each expected
    // face is what OpenSCAD 2026.11-RC0 picks from the real Helvetica Neue.
    std::vector<FontFace> faces = {
        {"/f", 0, "H", "Regular"}, {"/f", 1, "H", "Bold"}, {"/f", 2, "H", "Condensed Bold"}, {"/f", 3, "H", "Condensed Black"}};
    faces[1].weight = faces[2].weight = 200;
    faces[3].weight = 210;
    faces[2].width = faces[3].width = 75;
    const std::vector<std::pair<std::string, std::string>> want = {{
        {"H:width=condensed", "Regular"},
        {"H:width=75", "Regular"},
        {"H:bold:width=condensed", "Condensed Bold"},
        {"H:condensed:bold", "Condensed Bold"},
        {"H:width=condensed:weight=black", "Condensed Black"},
        {"H:width=50:bold", "Condensed Bold"},
        {"H:width=81.26:bold", "Condensed Bold"},
        {"H:width=87.5:weight=200", "Bold"},         // a tie goes to the wider face
        {"H:expanded:bold", "Bold"},
        {"H:width=normal:bold", "Bold"},
        {"H:style=Bold:condensed", "Bold"},          // style= wins
    }};
    for (const auto& [spec, style] : want) EXPECT_EQ(matchFace(parseFontSpec(spec), faces)->style, style) << spec;
}

TEST(FontMatch, ARepeatedPropertyIsAListOfCandidates) {
    // Helvetica Neue's weights, OS/2 as fontconfig reads them. Every expected
    // face is what OpenSCAD 2026.11-RC0 picks from the real family (#1161).
    std::vector<FontFace> faces = {{"/f", 0, "H", "UltraLight"}, {"/f", 1, "H", "Light"}, {"/f", 2, "H", "Regular"},
                                   {"/f", 3, "H", "Bold"}};
    faces[0].weight = 0;
    faces[1].weight = 50;
    faces[3].weight = 200;
    const std::vector<std::pair<std::string, std::string>> want = {{
        {"H:weight=light:weight=bold", "Light"},     // both exact: the earlier
        {"H:weight=bold:weight=light", "Bold"},
        {"H:weight=thin:weight=bold", "UltraLight"},
        {"H:weight=55:weight=200", "Bold"},          // the nearer of the two
        {"H:weight=200:weight=55", "Bold"},
        {"H:style=Nonesuch:style=Bold", "Bold"},
        {"H:style=Bold:style=Light", "Bold"},
    }};
    for (const auto& [spec, style] : want) EXPECT_EQ(matchFace(parseFontSpec(spec), faces)->style, style) << spec;
}

TEST(BundledFonts, ARepeatedPropertyIsAListOfCandidates) {
    // Each expected face is what OpenSCAD 2026.11-RC0 picks (#1161).
    FreetypeFontProvider p;
    const std::vector<std::pair<std::string, std::string>> want = {{
        {"Liberation Sans:weight=bold:weight=thin", "Bold"},
        {"Liberation Sans:weight=thin:weight=bold", "Bold"},
        {"Liberation Sans:weight=light:weight=bold", "Bold"},
        {"Liberation Sans:thin:bold", "Bold"},
        {"Liberation Sans:slant=roman:slant=italic", "Regular"},
        {"Liberation Sans:slant=italic:slant=roman", "Italic"},
        {"Liberation Sans:style=Regular:style=Bold", "Regular"},
        {"Liberation Sans:style=Bold:style=Regular", "Bold"},
        {"Liberation Sans:style=Nonesuch:style=Bold", "Bold"},
    }};
    for (const auto& [spec, style] : want) EXPECT_EQ(p.metrics(p.resolveFont(spec)).style, style) << spec;
}

TEST(BundledFonts, SerifAndMonoAreBundled) {
    // Each expected face is what OpenSCAD 2026.11-RC0 picks (#1161).
    FreetypeFontProvider p;
    const std::vector<std::array<std::string, 3>> want = {{
        {"Liberation Mono", "Liberation Mono", "Regular"},
        {"Liberation Mono:bold", "Liberation Mono", "Bold"},
        {"Liberation Serif", "Liberation Serif", "Regular"},
        {"Liberation Serif:bold:italic", "Liberation Serif", "Bold Italic"},
        {"monospace", "Liberation Mono", "Regular"},
        {"monospace:bold:italic", "Liberation Mono", "Bold Italic"},
        {"serif", "Liberation Serif", "Regular"},
        {":spacing=mono", "Liberation Mono", "Regular"},
        {":mono", "Liberation Mono", "Regular"},
        {":spacing=100", "Liberation Mono", "Regular"},
        {"Liberation Sans:spacing=mono", "Liberation Mono", "Regular"},
        {":spacing=mono:style=Bold", "Liberation Mono", "Bold"},
        {":spacing=mono:italic", "Liberation Mono", "Italic"},
        {":spacing=99", "Liberation Sans", "Regular"},
        {":spacing=charcell", "Liberation Sans", "Regular"},
        {"Liberation Mono:spacing=proportional", "Liberation Mono", "Regular"},
    }};
    for (const auto& [spec, family, style] : want) {
        const FontMetrics m = p.metrics(p.resolveFont(spec));
        EXPECT_EQ(m.family, family) << spec;
        EXPECT_EQ(m.style, style) << spec;
    }
}

TEST(BundledFonts, FontFeaturesReachTheShaper) {
    // Advances OpenSCAD 2026.11-RC0 gives for "AVAWAY To" at size 10 (#1161).
    FreetypeFontProvider p;
    const std::vector<std::pair<std::string, double>> want = {{
        {"Liberation Sans", 73.3306},
        {"Liberation Sans:fontfeatures=-kern", 79.495},
        {"Liberation Sans:fontfeatures=kern=0", 79.495},
        {"Liberation Sans:fontfeatures=-kern,+liga", 79.495},
        {":fontfeatures=-kern", 79.495},
        {"Liberation Sans:fontfeatures=junk;-kern", 79.495},
        {"Liberation Serif", 72.9166},
        {"Liberation Serif:fontfeatures=-kern", 82.1601},
        {"Liberation Mono:fontfeatures=-kern", 75.0123},
    }};
    for (const auto& [spec, advance] : want) {
        EXPECT_NEAR(measureText(p, p.resolveFont(spec), "AVAWAY To", 10, 1).advanceX, advance, 1e-3) << spec;
    }
}

TEST(BundledFonts, WeightAndSlantPickTheNearestFace) {
    // Every expected face is what OpenSCAD-dev 2026.02.01 picks (#1161).
    FreetypeFontProvider p;
    const std::vector<std::pair<std::string, std::string>> want = {{
        {"Liberation Sans:slant=Italic", "Italic"},
        {"Liberation Sans:slant=italic:weight=black", "Bold Italic"},
        {"Liberation Sans:weight=bold", "Bold"},
        {"Liberation Sans:weight=demibold", "Bold"},
        {"Liberation Sans:weight=140", "Bold"},
        {"Liberation Sans:weight=100", "Regular"},
        {"Liberation Sans:weight=thin", "Regular"},
        {"Liberation Sans:slant=50", "Italic"},
        {"Liberation Sans:slant=oblique", "Italic"},
        {"Liberation Sans:Bold:Italic", "Bold Italic"},
        {"Liberation Sans:Bold Italic", "Regular"},
        {"Liberation Sans:weight=bold:style=Italic", "Italic"},
        {"Liberation Sans:style=Bold:slant=italic", "Bold"},
        {"slant=italic:weight=black", "Bold"},
        {"No Such Font:slant=italic", "Italic"},
    }};
    for (const auto& [spec, style] : want) {
        const FontMetrics m = p.metrics(p.resolveFont(spec));
        EXPECT_EQ(m.family, "Liberation Sans") << spec;
        EXPECT_EQ(m.style, style) << spec;
    }
}

TEST(FontMatch, EmptySpecHasNoFamilyToMatch) {
    EXPECT_TRUE(parseFontSpec("").families.empty());
    EXPECT_TRUE(parseFontSpec(":style=Bold").families.empty());
}

TEST(FontMatch, GenericFamiliesExpandToConcreteOnes) {
    EXPECT_FALSE(expandGenericFamily("sans-serif").empty());
    EXPECT_EQ(expandGenericFamily("monospace")[0], "Liberation Mono");
    EXPECT_TRUE(expandGenericFamily("Liberation Sans").empty());
}

TEST(FontMatch, PrefersExactStyleThenSubstringThenRegular) {
    const std::vector<FontFace> faces = {
        {"/f/sans.ttf", 0, "Test Sans", "Regular"},
        {"/f/sans.ttf", 1, "Test Sans", "Bold"},
        {"/f/sans.ttf", 2, "Test Sans", "Bold Italic"},
    };
    EXPECT_EQ(matchFace(parseFontSpec("Test Sans:style=Bold"), faces)->faceIndex, 1);
    EXPECT_EQ(matchFace(parseFontSpec("Test Sans:style=Italic"), faces)->faceIndex, 2);
    EXPECT_EQ(matchFace(parseFontSpec("Test Sans"), faces)->faceIndex, 0);
}

TEST(FontMatch, FamilyMatchIsCaseInsensitiveAndFallsThroughTheList) {
    const std::vector<FontFace> faces = {{"/f/a.ttf", 0, "Test Sans", "Regular"}};
    EXPECT_TRUE(matchFace(parseFontSpec("TEST SANS"), faces).has_value());
    EXPECT_TRUE(matchFace(parseFontSpec("Missing One,Test Sans"), faces).has_value());
    EXPECT_FALSE(matchFace(parseFontSpec("Missing One"), faces).has_value());
}

TEST(FontMatch, StyleIsAPreferenceNotAFilter) {
    // A family that exists but not in the requested style still matches --
    // dropping to Regular beats falling through to a different family
    // entirely, which is how fontconfig behaves too.
    const std::vector<FontFace> faces = {{"/f/a.ttf", 0, "Test Sans", "Regular"}};
    const std::optional<FontFace> hit = matchFace(parseFontSpec("Test Sans:style=Black"), faces);
    ASSERT_TRUE(hit.has_value());
    EXPECT_EQ(hit->style, "Regular");
}

// -- bundled family + font list (BelfrySCAD #381, #379) -------------------

TEST(BundledFonts, EveryStyleOfTheFamilyResolves) {
    // Only Regular used to be bundled, so `style=Bold` on a machine
    // without Liberation installed fell silently back to Regular --
    // fontmetrics() then reported Regular's numbers under the name the
    // script asked for, which is what #381 saw.
    FreetypeFontProvider p;
    const std::array<std::pair<const char*, const char*>, 4> want{{
        {"Liberation Sans", "Regular"},
        {"Liberation Sans:style=Bold", "Bold"},
        {"Liberation Sans:style=Italic", "Italic"},
        {"Liberation Sans:style=Bold Italic", "Bold Italic"},
    }};
    for (const auto& [spec, style] : want) {
        const FontMetrics m = p.metrics(p.resolveFont(spec));
        EXPECT_EQ(m.family, "Liberation Sans") << spec;
        EXPECT_EQ(m.style, style) << spec;
    }
}

TEST(BundledFonts, StyleMatchingIsCaseInsensitive) {
    // The report used lowercase "bold", as fontconfig accepts.
    FreetypeFontProvider p;
    EXPECT_EQ(p.metrics(p.resolveFont("Liberation Sans:style=bold")).style, "Bold");
    EXPECT_EQ(p.metrics(p.resolveFont("Liberation Sans:style=BOLD")).style, "Bold");
}

TEST(BundledFonts, EachStyleHasItsOwnMetrics) {
    // The visible half of #381: `max` ascent/descent came back identical
    // for bold and regular, because they were the same face.
    FreetypeFontProvider p;
    const FontMetrics reg = p.metrics(p.resolveFont("Liberation Sans"));
    const FontMetrics bold = p.metrics(p.resolveFont("Liberation Sans:style=Bold"));
    EXPECT_NE(reg.yMax, bold.yMax);
    EXPECT_NE(reg.yMin, bold.yMin);
}

TEST(BundledFonts, AnUnknownFamilyStillFallsBackRatherThanFailing) {
    // A render must not die because a font is missing.
    FreetypeFontProvider p;
    const FontMetrics m = p.metrics(p.resolveFont("No Such Font At All"));
    EXPECT_EQ(m.family, "Liberation Sans");
}

TEST(ListFonts, ReportsTheBundledFamilyWithEveryStyle) {
    FreetypeFontProvider p;
    const std::vector<FontFace> faces = p.listFonts();
    std::vector<std::string> styles;
    for (const FontFace& f : faces) {
        if (f.family == "Liberation Sans") styles.push_back(f.style);
    }
    for (const char* want : {"Regular", "Bold", "Italic", "Bold Italic"}) {
        EXPECT_NE(std::find(styles.begin(), styles.end(), want), styles.end()) << want;
    }
}

TEST(ListFonts, IsSortedAndHasNoDuplicateFamilyStylePairs) {
    // A family installed in several files, or bundled AND installed, must
    // appear once per style -- the list is for reading.
    FreetypeFontProvider p;
    const std::vector<FontFace> faces = p.listFonts();
    ASSERT_FALSE(faces.empty());
    for (size_t i = 1; i < faces.size(); ++i) {
        const bool ordered = faces[i - 1].family < faces[i].family ||
                              (faces[i - 1].family == faces[i].family && faces[i - 1].style < faces[i].style);
        EXPECT_TRUE(ordered) << faces[i - 1].family << "/" << faces[i - 1].style << " then "
                              << faces[i].family << "/" << faces[i].style;
    }
}

TEST(FontArgs, FontIsPositionalInBothMetricsFunctions) {
    // fontmetrics(size, font) and
    // textmetrics(text, size, font, direction, language, script, halign,
    // valign, spacing) -- every one positional, verified against OpenSCAD
    // 2026.02.01 itself. `font` used to be name-only, so the spec in the
    // bug report was read as no font at all and the default face measured
    // instead (BelfrySCAD #381).
    std::vector<std::string> echoes;
    Evaluated e = evalSrc(
        "a = fontmetrics(10, \"Liberation Sans:style=Bold\").font;\n"
        "b = fontmetrics(size=10, font=\"Liberation Sans:style=Bold\").font;\n"
        "c = textmetrics(\"Hi\", 10, \"Liberation Sans:style=Bold\").size;\n"
        "d = textmetrics(text=\"Hi\", size=10, font=\"Liberation Sans:style=Bold\").size;\n"
        "e = textmetrics(\"Hi\", 10).size;\n"
        "echo(a.style, b.style, c == d, c == e);\n", [&](const std::string& m) { echoes.push_back(m); });
    ASSERT_EQ(echoes.size(), 1u);
    // Bold both ways, and the positional form measures the same as the
    // named one -- while differing from the default face.
    EXPECT_EQ(echoes[0], "ECHO: \"Bold\", \"Bold\", true, false");
}

TEST(FontArgs, TheLaterPositionalsLineUpToo) {
    // halign at 6 rather than "wherever": a positional font that shifted
    // everything after it would be a new bug in place of the old one.
    std::vector<std::string> echoes;
    Evaluated e = evalSrc(
        "p = textmetrics(\"Hi\", 10, \"Liberation Sans\", \"ltr\", \"en\", \"latin\", \"center\").position;\n"
        "n = textmetrics(\"Hi\", 10, \"Liberation Sans\", halign=\"center\").position;\n"
        "s = textmetrics(\"Hi\", 10, \"Liberation Sans\", \"ltr\", \"en\", \"latin\", \"left\", \"baseline\", 2).size;\n"
        "sn = textmetrics(\"Hi\", 10, \"Liberation Sans\", spacing=2).size;\n"
        "echo(p == n, s == sn);\n", [&](const std::string& m) { echoes.push_back(m); });
    ASSERT_EQ(echoes.size(), 1u);
    EXPECT_EQ(echoes[0], "ECHO: true, true");
}

TEST(TextArgs, StyleWithoutFamilyStylesTheDefaultFace) {
    // font=":style=bold" -- BOSL2's text3d() example 2 -- drew Regular:
    // no family, so resolveFont handed back the default handle and never
    // looked at the style (BelfrySCAD #405). It means the default family
    // in bold, the same face "Liberation Sans:style=Bold" names.
    std::vector<std::string> echoes;
    evalSrc(
        "b = render() { linear_extrude(1) text(\"Hi\", 10, font=\":style=bold\"); };\n"
        "n = render() { linear_extrude(1) text(\"Hi\", 10, font=\"Liberation Sans:style=Bold\"); };\n"
        "d = render() { linear_extrude(1) text(\"Hi\", 10); };\n"
        "echo(b.volume == n.volume, b.volume == d.volume);\n",
        [&](const std::string& m) { echoes.push_back(m); });
    ASSERT_EQ(echoes.size(), 1u);
    EXPECT_EQ(echoes[0], "ECHO: true, false");
}

TEST(TextArgs, FontIsPositionalButTheRestAreNot) {
    // text("Hi", 10, "Liberation Sans:style=Bold") silently drew the
    // DEFAULT face: `font` was name-only, so the third argument went
    // nowhere. Same defect as BelfrySCAD #381's, in the module people
    // actually use.
    //
    // And only `font`: the reference accepts nothing after it
    // positionally, which was measured rather than assumed --
    // `text("Hi", 10, "F", "center")` is not centred in OpenSCAD
    // 2026.02.01, while halign="center" is. textmetrics() differs from
    // text() here, taking all nine positionally.
    std::vector<std::string> echoes;
    Evaluated e = evalSrc(
        "p = render() { linear_extrude(1) text(\"Hi\", 10, \"Liberation Sans:style=Bold\"); };\n"
        "n = render() { linear_extrude(1) text(\"Hi\", 10, font=\"Liberation Sans:style=Bold\"); };\n"
        "d = render() { linear_extrude(1) text(\"Hi\", 10); };\n"
        "h = render() { linear_extrude(1) text(\"Hi\", 10, \"Liberation Sans\", \"center\"); };\n"
        "hn = render() { linear_extrude(1) text(\"Hi\", 10, \"Liberation Sans\", halign=\"center\"); };\n"
        "echo(p.volume == n.volume, p.volume == d.volume, h.boundingbox == d.boundingbox,"
        " hn.boundingbox == d.boundingbox);\n",
        [&](const std::string& m) { echoes.push_back(m); });
    ASSERT_EQ(echoes.size(), 1u);
    // positional == named, positional != default, a 4th positional does
    // NOTHING, and halign by name does move it.
    EXPECT_EQ(echoes[0], "ECHO: true, false, true, false");
}

namespace oscadeval {

// Why text() must put the font SPEC in its CSG params and not just the
// handle: a handle numbers faces WITHIN one provider, and every Evaluator
// makes its own. Two evaluators sharing a ManifoldCache -- two GUI tabs --
// hand the cache the same number for different fonts (BelfrySCAD#434).
TEST(FontHandles, AreOnlyMeaningfulWithinOneProvider) {
    FreetypeFontProvider a, b;
    const FontHandle aReg = a.resolveFont("Arial:style=Regular");
    const FontHandle aBold = a.resolveFont("Arial:style=Bold");
    if (aReg == aBold) {
        GTEST_SKIP() << "this machine resolves both specs to one face";
    }
    EXPECT_NE(aReg, aBold) << "within one provider, two fonts get two handles";
    // What a second provider numbers them is NOT asserted: it depends on
    // which faces that machine has and the order they are opened in. On
    // macOS a fresh provider resolving Bold first returns 4 -- the same
    // number the first provider gave REGULAR, which is the collision this
    // whole change is about. On a Linux runner with only the bundled faces
    // the numbering happens to line up instead (0 and 1 either way). That
    // it CAN collide is the point, and it is not a property to pin to a
    // number here; the end-to-end regression test lives in BelfrySCAD,
    // where the collision reproduces in both directions.
}

} // namespace oscadeval

// A face asked for with no family, or with a family nothing provides, is
// the default family in that face, as fontconfig falls back.
TEST(BundledFonts, NoOrUnknownFamilyMeansTheDefaultFamilyInTheFaceAskedFor) {
    FreetypeFontProvider p;
    const std::vector<std::pair<std::string, std::string>> want = {{
        {":weight=bold", "Bold"},
        {":slant=italic", "Italic"},
        {":width=condensed", "Regular"},
        {"No Such Family:style=Bold", "Bold"},
        {"No Such Family:weight=bold", "Bold"},
        {"No Such Family:slant=italic", "Italic"},
        {"No Such Family:width=condensed", "Regular"},
        {"No Such Family:fontfeatures=-kern", "Regular"},
    }};
    for (const auto& [spec, style] : want) {
        const FontMetrics m = p.metrics(p.resolveFont(spec));
        EXPECT_EQ(m.family, "Liberation Sans") << spec;
        EXPECT_EQ(m.style, style) << spec;
    }
}

// A handle the provider never gave out is the default font, never a crash;
// a glyph with no ink has no ink bounds; fewer than one segment per curve
// is one.
TEST(BundledFonts, StrayHandlesInklessGlyphsAndSegmentCountsAreSafe) {
    FreetypeFontProvider p;
    const FontHandle stray = 9999;
    EXPECT_EQ(p.metrics(stray).family, p.metrics(0).family);
    const std::vector<ShapedGlyph> shaped = p.shapeText(stray, "O ", {});
    ASSERT_EQ(shaped.size(), 2u);
    EXPECT_EQ(shaped[0].glyph, p.shapeText(0, "O", {})[0].glyph);
    EXPECT_EQ(p.glyphInkBounds(stray, shaped[0].glyph), p.glyphInkBounds(0, shaped[0].glyph));
    EXPECT_FALSE(p.glyphInkBounds(0, shaped[1].glyph).has_value()) << "a space has no ink";
    EXPECT_EQ(p.glyphOutline(stray, shaped[0].glyph, 4), p.glyphOutline(0, shaped[0].glyph, 4));
    EXPECT_EQ(p.glyphOutline(0, shaped[0].glyph, 0), p.glyphOutline(0, shaped[0].glyph, 1));
    EXPECT_LT(p.glyphOutline(0, shaped[0].glyph, 1)[0].size(), p.glyphOutline(0, shaped[0].glyph, 4)[0].size());
}
