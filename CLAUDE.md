# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

A C++20 port of `openscad_evaluator` (Python): an AST-walking geometry engine that takes a parsed
OpenSCAD AST and produces Manifold CSG geometry. This port builds on two dependencies:

- `openscad_cpp_parser` (git submodule, `external/openscad_cpp_parser`) for lexing/parsing/AST/scope
- Manifold (https://github.com/elalish/manifold) v3.5.2, pulled in via CMake `FetchContent` (pinned
  tag, not vendored) — wired in as of Phase 2. **Patched at fetch time** by
  `cmake/patch_manifold.cmake`: it deletes the `combined.RemoveDegenerates()` call in
  `CsgLeafNode::Compose`, which on some inputs leaves the face data inconsistent so the sort after
  it reads past an array (heap-buffer-overflow under ASan, reached by
  `MinkowskiDifference.ShrinksANonConvexBodyOnEverySide`). Bisected with a Manifold-only repro to
  upstream #1789 (969b1417), which fixes it by deleting the same call; unreleased as of 3.5.4.
  The script fails the configure if the source around the call has changed, so **drop the patch
  when bumping past #1789** rather than letting it rot
- Clipper2, Manifold's own download, always the pinned copy (`MANIFOLD_USE_BUILTIN_CLIPPER2`).
  **Patched at configure time** by `cmake/patch_clipper2.cmake`: `DoSplitOp()` threw away a small
  hole whose crossings had rounded to one point, so a 2D union filled it (a triangle of BOSL2's
  `sparse_wall()`; `Union2d.AHoleClosedByRoundingIsKept`). It is the open AngusJohnson/Clipper2#1109;
  **drop the patch when Manifold's pin is past it**
- Boost.Polygon (`boostorg/polygon` + `boostorg/config`, fetched individually — not the full Boost
  superproject) for `roof()`'s Voronoi-diagram construction — wired in as of Phase 6, see below
- `nothings/stb` (`stb_image.h`; header-only, no build step) for `surface()`'s PNG loader — wired
  in as of Phase 7
- FreeType (`VER-2-14-3`) and HarfBuzz (`14.3.1`), both via `FetchContent` — the font backend:
  HarfBuzz shapes, FreeType supplies outlines and face metrics. Deliberately NOT fontconfig, the
  third leg of real OpenSCAD's font stack: it is meson-only (no CMake build at all), needs expat,
  and wants a runtime `fonts.conf` plus a cache directory, none of which survives contact with six
  cibuildwheel targets. `src/text/font_match.cpp` reimplements the part of it that `font=` actually
  uses — spec syntax and directory scanning — so name matching behaves identically everywhere
  rather than only where a fontconfig build exists. The two libraries are also kept independent of
  *each other* (`HB_HAVE_FREETYPE=OFF`): HarfBuzz reads the font through its own hb-ot tables
  reader, so no `find_package(Freetype)` has to resolve against a FetchContent target that is
  installed nowhere. Both address glyphs by the same font-internal index and both work in font
  units (`hb_font_set_scale` to unitsPerEm on one side, `FT_LOAD_NO_SCALE` on the other), so the
  split costs nothing to bridge.

The full design and phase-by-phase build order live in the plan this repo is being built from:
`/Users/gminette/.claude/plans/please-plan-out-a-twinkly-anchor.md`. Read it before starting a new
phase — it has the rationale for every non-obvious choice (value model, `EvalContext` lifetime,
the `FontProvider` abstraction (whose built-in backend has since become
FreeType/HarfBuzz rather than the stb_truetype single-font default the plan describes), why Manifold's
own vendored `linalg.h` types and not GLM/Eigen, etc.) and the exit criterion each phase needs to
hit before the next one starts. §6a was corrected during Phase 2 after checking Manifold's real
source (it no longer uses GLM) — a live example of why the plan says to verify API assumptions
against real headers rather than trust general knowledge.

**Current status**: All phases (0–9) complete. Value model; EvalContext/error formatting/expression eval;
Manifold wired in + the resolve/generate CSG-tree pipeline; full primitive/transform/boolean/modifier
coverage + `color()`; STL/OBJ/OFF export; full control flow (`for`/`if`/`if-else`/`let`
statement+expression forms/`echo`/`assert` statement+expression forms/`intersection_for`), all 6 list
comprehension clause kinds, user function calls (recursion, defaults, `FunctionLiteral` values),
user module calls (`children()`/`children(N)`, closure detection via `callCtxFor`), list
indexing/swizzle member access; the full math/string/list/type-check builtin *function* dispatch
(`sin`/`cos`/`pow`/`search`/`lookup`/`chr`/`ord`/`is_*`/`object`/`has_key`/etc, ~43 names — a
same precedence rule as the builtin *modules* in `registry.cpp`: a user-defined function
**shadows** a same-named builtin, looked up *before* the builtin table. This was backwards until
0.47.0 — the port copied the old Python evaluator's `_eval_function_call` order, which had it
wrong; OpenSCAD 2026.02.01 echoes 999 for `function abs(x)=999; abs(-3)` and we echoed 3. Fixing
it needed **both** resolution sites, the interpreter's `evalFunctionCall` (since deleted) and the
compiler's call-site resolution (`bytecode_compiler.cpp`), which bakes builtin-vs-user in at compile time,
plus gating the silent `is_undef` probe on the call actually resolving to the builtin), STL/OBJ/OFF/3MF `import()` in both module (geometry) and expression
(VNF/JSON) contexts, and 3MF read/write; (Phase 6) `hull()`/`minkowski()` (transparent-splice
CSG-tree shape like union/difference/intersection, role-split via the shared `splitByRole`),
`linear_extrude()`/`rotate_extrude()`/`projection(cut=)`, and `roof()`; and (Phase 7) `offset()`,
`surface()` (`.dat` text + PNG/JPEG/BMP/GIF via `stb_image`), hand-rolled DXF (`LWPOLYLINE`/2D
`POLYLINE`) and SVG (a port of upstream's libsvg: shapes, strokes, `<use>`, layers, nested
`transform=`, all path commands including elliptical arcs) 2D contour import in both module
(Region geometry) and expression (Region value) contexts, and the `FontProvider` abstraction
(`font_provider.hpp`) + built-in FreeType/HarfBuzz backend + `text()`/`textmetrics()`/
`fontmetrics()`; and (Phase 8) `ManifoldCache` — an opt-in, thread-safe content-hash cache of
already-generated CSGNode subtrees (`manifold_cache.hpp`/`.cpp`), plus `rands()`-taint tracking
(`Evaluator::noteRandsCall()`/`CSGNode::uncacheable`) so a subtree whose resolved content isn't a
pure function of its own params (anything that called `rands()` while resolving) is never served
from or written to the cache; and (Phase 9, the last phase) per-call-site profiling
(`profile.hpp`/`CallSiteProfile`/`ProfileResult`, `Evaluator::profileEnter`/`profileExit` around
every user module/function call, self-vs-cumulative time with a recursion guard) plus a debugging
seam (`debug_hooks.hpp`'s `DebugHookFn`/`ErrorBreakFn`/`ReturnHookFn`, `Evaluator::checkDebug()`
called once per top-level statement via `evalChildren` — a deliberate, documented scope reduction
from the reference's many expr-level call sites, see `DebugHookFn`'s own doc comment) and a
gdb-style REPL built on that seam (`debug_repl.hpp`/`.cpp`, wired into the CLI's `--debug` flag) —
`break`/`delete`/`list`/`run`/`quit`/`help` before running, `continue`/`step`/`next`/`finish`/
`child`/`print`/`backtrace`/`set`/`break`/`delete`/`list`/`quit`/`help` while paused. Cross-checked against
the Python reference CLI for a union/difference/sphere/cylinder/cube script (Phase 3), a
recursion+nested-closure+`children()`+`for`-heavy script (Phase 4), a math-builtin-driven
sizing/import-round-trip script (Phase 5, including a Python→C++ and C++→Python 3MF cross-read), a
hull/minkowski/linear_extrude/rotate_extrude/roof/projection-combined script (Phase 6), a
text()/linear_extrude(text())/DXF-import/SVG-import-combined script (Phase 7, including a
`.dat`/PNG `surface()` round-trip and direct `textmetrics()`/`fontmetrics()` value comparison), and
(Phase 9) an interactive `--debug` session run against both this port's own CLI and the Python
reference's own `openscad-evaluator --debug` side by side on the identical script/breakpoint/command
sequence: byte-for-byte identical REPL transcripts (including a real discrepancy from the *Python
project's own README* — its worked example's transcript turns out to be simplified/idealized
documentation, omitting an incidental break-on-first pause the real implementation, on both sides,
actually shows — see the "debugger" entry below for the full story). Every other cross-check:
identical triangle count and bounding box (or, for `textmetrics()`/`fontmetrics()`, identical
numeric field values) in every case *except* `roof()` on hole-bearing input, a deliberate, verified
improvement over the Python reference — see the `roof()` entry below. Phase 8's own exit criterion
(identical output cache-on vs. cache-off, measurable reuse on an unchanged subtree) is covered
in-repo by `tests/test_manifold_cache.cpp` rather than a CLI cross-check, since `ManifoldCache` is a
library-level feature a long-lived host (not this repo's single-shot CLI) opts into — see below.

**Test-suite parity review, post-Phase-9**: comparing this repo's `ctest` suite against the Python
reference's own `pytest` suite class-by-class (not just a raw test-count comparison, which is
misleading either direction given the two frameworks' different granularity) surfaced four real gaps,
all now closed:
1. Multi-color CSG merge (`attachTriColors`, see the `booleans.cpp` entry below) — a real missing
   *feature*, not just missing tests; ported alongside its tests from the reference's own
   `TestMultiColorCSGMerge`.
2. `Evaluator::evaluate()`'s `viewportParams` parameter (see the CSG-pipeline entry below) — same
   story, ported alongside tests from `TestDynExplicit`.
3. No CLI-level test suite. Closed by extracting the CLI's actual logic out of `main()` into
   `tools/cli/cli_lib.hpp`/`.cpp`'s `runCli(args, in, out, err)` — an in-process testable function
   taking injectable streams, mirroring the reference's own `cli.main(argv)` (testable directly, no
   subprocess, `capsys`/monkeypatched `input()` for output/input capture) — `main.cpp` is now a
   3-line wrapper calling it with `std::cin`/`std::cout`/`std::cerr`. `debug_repl.hpp`/`.cpp` needed
   the same treatment: `DebugRepl`'s constructor now takes `std::istream&`/`std::ostream&` (defaulted
   to `std::cin`/`std::cout` for real use), so a test can drive an entire `--debug` session with an
   `istringstream` of canned commands and assert against an `ostringstream`, exactly like the
   reference's own `_feed_input` pytest fixture. `tests/test_cli.cpp` ports every case from the
   reference's `test_cli.py` this way, including the exact `--debug` breakpoint/step/print/set/
   error-break scenarios previously verified only by hand.
4. No C++ port of `examples/manifold_cache_reuse.py`, and no `ctest` case running the compiled
   `examples/` binaries. Closed: `examples/manifold_cache_reuse.cpp` (registered in `examples/
   CMakeLists.txt`) demonstrates a real ~60x speedup (`minkowski()` of two dense spheres, identical
   subtree reused across a `translate()`-only edit) with the same self-checking-`assert()`/nonzero-
   exit design `minimal_debugger.cpp` already used; both are now registered as plain `add_test()`
   `ctest` cases (not a gtest subprocess wrapper — a bare `add_test(COMMAND <binary>)` is the
   idiomatic CMake shape for "run this self-checking binary, fail if it exits nonzero," matching the
   reference's own `test_examples.py` intent without the flakiness a spawned-subprocess *gtest* case
   would risk).

**Post-Phase-9 unimplemented-surface audit**: a from-scratch audit (complete builtin-*module*-name
cross-check against the reference's `_RESOLVE_DISPATCH`, complete builtin-*function*-name cross-check
against `_math_fns`/`_BUILTIN_FN_NAMES` — both 100% match, no gaps — plus a grep of this port's own
source for "not yet implemented"/TODO/stub markers, since an external API-surface comparison alone
can't find an internal behavioral divergence) surfaced two real gaps, both closed, plus one
doc-only issue:
1. **Unknown module names threw instead of warning-and-continuing.** `evalModularCall`
   (`csg_resolve.cpp`) used to `throw std::logic_error` for any module name that's neither a
   registered builtin nor a user-defined module — verified against the Python reference directly
   (`sphere_typo(1); cube(2);` returns 1 body there, with just a
   `WARNING: Ignoring unknown module 'sphere_typo'...` echo) that real OpenSCAD instead issues a
   WARNING (with TRACE lines walking the call stack, exactly like an error would, when called from
   inside an active user-module/function call — verified with a nested case too) and simply produces
   no geometry for that call, continuing to evaluate everything else. This meant any script
   referencing a typo'd module name, or a builtin genuinely missing from this port's registry (there
   are none currently, but the *language feature* of tolerating one is real), crashed the whole
   evaluation instead of degrading gracefully like real OpenSCAD. Fixed to warn-and-continue,
   matching `_eval_builtin`'s fallback exactly; `tests/test_csg_tree.cpp`'s
   `CsgTree.UnknownModuleWarnsAndContinues`/`UnknownModuleInsideUserModuleWarnsWithTrace` replace the
   old (now-wrong) `UnknownBuiltinThrows` test.
2. **Bitwise operators threw instead of evaluating.** `openscad_cpp_parser`'s grammar accepts
   `|`/`&`/`~`/`<<`/`>>` (5 `NodeKind::Bitwise*Op` kinds); `evalExpr`'s `default:` case threw for
   these. Originally believed to be a vestigial/unused grammar superset (the Python reference had no
   handler at all, confirmed via a zero-hit grep for "Bitwise" in `evaluator.py`) — **corrected**:
   real OpenSCAD actually shipped these in PR #4833 (`openscad/openscad`, merged 2025-03-14, "Fixes
   #3345"), just after this repo's Python reference was last synced with upstream. Implemented for
   real in both places once this came to light — see the "Bitwise/shift operators" entry below for
   the full spec and both ports' details. `function_builtins.hpp`'s header comment claimed
   `textmetrics`/`fontmetrics`/`object()` were "named-only stubs returning undef" pending Phase 7 —
   stale since Phase 7 actually implemented all three; corrected as a doc-only fix alongside this.

**Bitwise/shift operators (`| & ~ << >>`), added after the above audit**: real OpenSCAD's PR #4833
(`openscad/openscad`, merged 2025-03-14) added these as a thin layer over ordinary OpenSCAD
numbers — no new integer type. Full spec pulled directly from the PR's own diff (`Value.cc`) and its
regression test (`tests/data/scad/functions/bitwise-operators.scad`), not re-derived: both operands
truncate-to-int64 (`trunc()` toward zero, cast to `int64_t`; bool is a distinct type, never coerced,
same as every other numeric builtin in this codebase — a bool/string/etc. operand is an "undefined
operation (X op Y)" warning + undef, exactly like the existing comparison operators), operate in
int64 two's-complement arithmetic, then cast back to a plain `double`. `<<`/`>>`'s shift amount must
be `0 <= rhs < 64` or the result is undef with a `"negative shift"`/`"shift too large"` warning (no
operand-type names in *that* particular message, unlike the generic undefined-operation one — ported
verbatim from the PR's own warning text). Right shift of a negative left-hand side is arithmetic
(sign-propagating): in the C++ port this falls out of `int64_t operator>>`, well-defined as
arithmetic shift by the C++20 standard — the same underlying operation real OpenSCAD's own compiled
C++ produces, so no separate sign-fixup was needed to match it; the Python port masks/re-signs into
the 64-bit two's-complement domain explicitly (`Evaluator._to_bitwise_int64`, `evaluator.py`), since
Python ints are arbitrary-precision and don't overflow/wrap on their own — needed specifically to
reproduce int64's *bounded* overflow behavior (e.g. `1 << 32 << 32 == 0`, verified against the real
PR's own test case) that Python's native arbitrary-precision `<<` wouldn't otherwise produce. Real
OpenSCAD's own grammar also gained hex literals (`0xFF`) in the same PR — **not implemented here**:
out of scope for this fix (the user's ask was specifically bitwise operators), and moot besides,
since `openscad_cpp_parser`'s lexer already accepts `0xFF`-style literals independently (confirmed:
`x = 0xff;` already parses to `NumberLiteral{val: 255.0}`) and Python's own float literal parsing
handles `0x` today too. Operator *precedence* needed no grammar changes on the C++ side —
`openscad_cpp_parser`'s existing `%left`/`%right` declarations for these 5 tokens were verified
(via the parser CLI's `-j` JSON-AST-dump mode, checking real parse-tree shape for the PR's own
precedence test cases: shift-over-and, and-over-or, or-over-comparison, add-over-shift) to already
exactly match real OpenSCAD's own grammar, including the deliberate C-divergence that puts binary-
and/binary-or *above* comparison (avoiding `x & 1 == 0` parsing as `x & (1 == 0)`) — a pre-existing,
independently-correct choice by whoever built `openscad_cpp_parser`, not something this fix touched.
Cross-checked directly against the real PR's own regression test
(`tests/data/scad/functions/bitwise-operators.scad`, ported into both `tests/test_expr_eval.cpp`'s
`ExprEvalBitwiseOps` suite here and `openscad_evaluator/tests/test_evaluator.py`'s `TestBitwiseOps`
suite on the Python side) — basic operations, all four precedence orderings, negative-number/
fraction-truncation cases, the `1 << 32 << 32 == 0` overflow-wraparound case, and every undef/warning
case (out-of-range shift, non-numeric operand). All pass on both ports.

**`roof()`'s real algorithm, corrected mid-Phase-6**: this was originally ported from the Python
reference's own simplified approach (a self-rolled single-contour straight-skeleton "Tier 1" +
an SDF/`Manifold::LevelSet` approximation "Tier 2" fallback for anything else), which itself
deliberately avoids CGAL. Prompted by the user pointing at real OpenSCAD's own source
(`openscad/src/geometry/roof_ss.cc`/`roof_vd.cc`), it turned out real OpenSCAD's **default**
`method="voronoi"` isn't a straight skeleton at all — it's a `boost::polygon::voronoi_diagram`
(Fortune's sweep line) segment-Voronoi-diagram construction, which handles holes/multi-contour input
natively and exactly; only the *non-default* `method="straight"` uses CGAL. Given the user wanted to
avoid CGAL, and research confirmed hand-rolling a general straight skeleton is a well-documented hard
problem (the original Felkel & Obdržálek paper CGAL's own implementation is based on was itself
flawed and needed years of fixes — see the SoCG 2020 paper "On Implementing Straight Skeletons:
Challenges and Experiences"), `roof.cpp` was rewritten from scratch as a close port of
`roof_vd.cc`'s `voronoi_diagram_roof`/`vd_inner_faces`/`discretize_arc` (CGAL/Eigen/Clipper2Lib
swapped for `manifold::vec2` arithmetic and `manifold::Triangulate`), on top of Boost.Polygon's
Voronoi builder (fetched as just `boostorg/polygon` + `boostorg/config`, confirmed to need nothing
else from Boost). **`method="straight"` is its own construction** (`StraightSkeletonRoof` in
`roof.cpp`), a true straight-skeleton roof written from the literature (Aichholzer et al. 1995;
Felkel & Obdržálek 1998's event-driven wavefront) and the reference binary's black-box output --
no CGAL, and no OpenSCAD roof source read. It simulates the shrinking wavefront event by event
(edge, split and vertex events; a vertex event reconnects every wavefront edge at the meeting point
by angle), O(n^2 log n): 5000 vertices in ~0.5 s. Its input is welded first (`weldContours`: corners
within 2^-19 of the extent snapped together or onto edges, then a Clipper2 union, again until nothing
moves), because a 2D union often hands back pieces sharing an edge as separate outlines a hairline
apart, and spikes are cut away (`dropSpikes`). Where the outline then touches itself at a corner, its
contours are joined up afresh by angle (`partAtTouchingCorners`), so a hole touching the outline is part
of it and no collision waits at height 0; the Voronoi roof keeps such a corner even on a straight side,
as Boost allows no edge to run through the end of another. **Neither method is trusted**:
`RoofMesh::build` gives an empty solid unless the facets close and cover the floor just once seen from
above (and, for `straight`, have the area of 45-degree planes), and `roofOver` then tries the outline
again turned by 37 degrees, up to nine times. Boost's builder goes wrong where edges are a hair off one
line (their common vertex is 10^5 times as far off as the outline is wide), the wavefront where events
all but coincide: without the retry, 1 in 200 random outlines with steps near 2^-20 of their size
(`straight`: 1 in 5000). About 1 in 40,000 (`straight` only) still fails, which **warns and draws
nothing**, as does an outline thinner than the grid. A curve is cut into at most 2^12 pieces: `$fs` on a
huge outline asked for all of memory. It matches OpenSCAD 2026.02.01 (`--enable=roof`) in volume, height and
vertex set on every shape compared that the reference does not crash on -- the reference segfaults
on many unions of rectangles/triangles that touch along edges, so those were checked only for being
valid 45-degree roofs (roof area = floor area x sqrt 2). Until this landed both methods built the
Voronoi roof, wrong for any concave outline. **Warnings**: `$fs`/`$fa` clamping (via the shared
`Discretizer::fromCtx`) and `Unknown roof method '...'` (a non-string shown as str() shows it) are
printed BEFORE the children run, as the reference does -- `computeRoofParams` therefore runs at
`Op::PushBuiltinWrap` time like every other wrap kind (it used to be deferred to Pop on the belief
that the warning followed the children). **Verified independently**, not just "it compiles": a brute-force
distance-transform grid search over a square-frame-with-a-hole test case found the same ridge height
(≈1.756) this implementation produces — the Python reference's own SDF fallback gets this case
measurably wrong (≈1.5, ~15% low) since it was never more than a documented approximation for
exactly this shape of input. See `roof.cpp`'s own file header comment for the full rationale.

**Known gap closed in Phase 6, worth remembering going forward**: the CLI (`tools/cli/main.cpp`) had
silently written STL bytes to *any* output path regardless of its extension since Phase 2 — passing
`-o foo.3mf` produced a mislabeled STL file, undetected because every prior phase's manual
cross-checks happened to only ever pass `-o *.stl`. Caught by this phase's own 3MF cross-check (the
"3MF" the CLI had just written wouldn't parse as a ZIP at all). Fixed by adding real extension/
`--format`-based dispatch (mirroring the Python CLI's own `format_for_path`). Lesson: a manual
cross-check only exercises the exact path it's given — vary the output format/extension across
phases' smoke tests, don't reuse the same `-o out.stl` every time.

**Known gap closed in Phase 6, also worth remembering**: top-level 2D-only results (a bare
`circle();`, or Phase 6's own `projection()`) couldn't be mesh-exported at all —
`writeStl`/`writeObj`/`writeOff`/`writeThreeMf` only ever look at `ColoredBody::body` (3D), and a
2D-only result only ever sets `.section`. The reference's CLI calls `to_renderable_bodies()` right
before export specifically to paper over this (thin-extrudes any 2D-only top-level body to a
1e-3-unit-tall Manifold, tagged `flat_preview`); this port hadn't ported that step at all, so *any*
top-level 2D primitive/projection() script had been silently unexportable via the CLI since Phase 3
-- caught only now via this phase's cross-check on a `projection()`-containing combined script.
Fixed by porting `toRenderableBodies()` (`colored_body.hpp`/`.cpp`) and calling it from the CLI right
before export, matching the reference's own call site exactly.

`ColoredBody::sectionXform` rides alongside for the same reason. A `manifold::CrossSection` is
purely 2D, so `down(1) square(10)` had nowhere to put the `-1` and `rotate([55,0,25]) text("Foo")`
had nowhere to put the rotation — both were silently dropped, and neither is cosmetic: BOSL2 layers
2D overlays by pushing one down (isosurface's `contour()` Example 1 puts a blue backdrop below a
green contour, and the two slabs became exactly coplanar and z-fought), and turns 2D labels to face
the camera with `rotate($vpr)` (skin's style figure, which came out lying flat and reading as a blob
once the preview slab became a full unit tall). `generateTransform` accumulates whatever the
CrossSection cannot hold into that matrix and `toRenderableBodies()` applies it to the extruded
slab.

Two rules keep the ordering honest. A transform the CrossSection *can* hold still goes into it, so
2D booleans and `offset()` keep operating on real 2D geometry — but only while the carried matrix is
still identity, since applying an outer transform to the section after an out-of-plane one would
silently reorder them. A pure `translate` is the one exception: while nothing has yet rotated or
scaled the section, its x/y goes into the section and only its z rides along, because translations
commute and that keeps `down(1) square(10)` a real 2D shape. `resize()` is carried by neither — the
reference passes 2D children through it unchanged.

The same "geometry Manifold cannot hold" problem applies to `ColoredBody::rawMesh`, the raw triangles
of a mesh Manifold rejected (an open surface — a height field, a partial `vnf_vertex_array`). Those
were left where they were built, so `grid_copies(...) vnf_polyhedron(<open surface>)` stacked every
copy at the origin and BOSL2's skin() style figure showed one shape where the reference shows seven.
`transformMatrix3d` (transforms.cpp) gives the affine matrix for a transform and
`generateTransform` applies it to those vertices too; `resize` returns nullopt there, being a
function of a bounding box a display-only body does not have.

**Font support**: a `FontProvider` abstract interface (`font_provider.hpp`: `resolveFont`/
`metrics`/`shapeText`/`glyphInkBounds`/`glyphOutline`) with `FreetypeFontProvider` as the built-in
implementation everything here actually uses. `Evaluator`'s constructor takes an optional
`shared_ptr<FontProvider>`; if unset, `Evaluator::fontProvider()` constructs the built-in one
lazily on first use (not eagerly in the constructor, so a script that never calls `text()`/
`textmetrics()`/`fontmetrics()` never pays for font parsing). Laziness runs one level deeper too:
the system font directories are only scanned once a `font=` spec actually names a family, so the
common case — the default font, or a family already resolved once — never walks the filesystem.

The interface is shaped around shaping: `shapeText()` takes a whole string, because kerning,
ligatures, mark positioning and bidi reordering are properties of the run and not of any character
in it, and returns positioned *glyph indices* rather than codepoints (the mapping is neither 1:1
nor stable across fonts). `direction`/`language`/`script` are honoured rather than merely accepted;
whichever is left empty is filled in by `hb_buffer_guess_segment_properties`, the same job real
OpenSCAD's `detect_properties()`/`detect_script()` does by hand.

`resolveFont()` never fails. An unmatched family falls back to the bundled Liberation Sans
(`resources/fonts/`, embedded into the binary by `cmake/embed_font.cmake`, byte-identical to the
Python reference's own bundled font), which is both the default and the last-resort fallback — so
`text()` draws something even on a machine with no fonts installed at all.
**All four styles are bundled** (Regular, Bold, Italic, Bold Italic), **and so are Liberation Serif
and Liberation Mono in all four** — the twelve files OpenSCAD itself bundles, byte-identical 2.00.1,
Sans first so handle 0 stays Sans Regular. They are seeded into the face index ahead of anything
installed, so `style=`, `serif`, `monospace` and `spacing=mono` resolve the same way on every
machine (Serif and Mono were missing until BelfrySCAD #1161: `"Liberation Mono"` drew Sans).
Bundling only Regular meant a `style=Bold` nothing installed could satisfy fell silently back to
Regular — `fontmetrics(10, "Liberation Sans:style=bold")` then reported Regular's numbers under
the name the script asked for (BelfrySCAD #381). A bundled entry's `path` is the sentinel
`"<bundled>"` and its `faceIndex` is the already-open handle, so `resolveFont` opens no file for it.
`FreetypeFontProvider::listFonts()` returns every resolvable face (family, style, path), sorted and
deduplicated by family+style — reached from Python as `list_fonts()`, which adds the exact `font=`
spec for each. It is the only call here that forces the system scan the rest of the class defers. That mirrors
fontconfig's own never-fails matching, and so real OpenSCAD's: a missing font silently becomes the
nearest available one rather than an error.

`font_match.cpp` is the part of fontconfig that `font=` actually needs, reimplemented: comma-
separated family lists, `:style=Bold Italic`, `:weight=`/`:slant=` on fontconfig's own scale
(weight 80 regular, 200 bold, 210 black; slant 0/100/110) or its constant names, `:width=` (75
condensed, 100 normal; a face's from OS/2 `usWidthClass`), `:spacing=` and `:fontfeatures=`, a bare
`:Bold`/`:Italic`/`:condensed`/`:mono` as that constant (any other bare word ignored), other known properties ignored, generic `sans-serif`/`serif`/`monospace` aliases expanded to concrete families, and
a recursive scan of the platform font directories plus `OPENSCAD_FONT_PATH` (the same environment
variable real OpenSCAD reads). Family match is case-insensitive and required; style is a
*preference* — exact, then substring, then Regular, then the family's first face — because
dropping to Regular beats falling through to an unrelated family, which is what fontconfig does
too. A `style=` some face has wins; failing that, `weight=`/`slant=`/`width=` pick the **nearest**
face: slant, then weight, then width, each unset one defaulting to roman/regular/normal, ties to the
more slanted, heavier or wider face (so `Helvetica Neue:condensed` is still Regular: there is no
condensed Regular, and weight outranks width). **A repeated property is a list of candidates**, as in
fontconfig: each is scored by its nearest value, an earlier value winning a tie, so
`weight=thin:weight=bold` is Bold where there is no thin face and `style=Nonesuch:style=Bold` is Bold
(1.55.5 kept only the first value, which agreed with RC0 only when the first was also the nearest);
each face's weight is its OS/2 `usWeightClass` mapped as `FcWeightFromOpenType` maps it. An unknown
family with any of them falls back to the default family in that face. **`spacing=mono` is not a
match criterion**: it puts `monospace` *in front of* the family list, as OpenSCAD's bundled
`48-spacing.conf` does when any `spacing` value is 100, so `Liberation Sans:spacing=mono` is Liberation
Mono, and no other spacing value changes anything. **`fontfeatures=`** (the first one; up to a `,`,
split on `;`, as OpenSCAD splits it; the one property where only the first counts, since OpenSCAD reads only value 0) goes to `hb_shape` through a face *alias* — a `Face` sharing an
open face's FreeType/HarfBuzz objects plus its own features, so text and the metrics functions both
see it; a string HarfBuzz cannot parse is skipped. **An unknown property name (case-sensitive:
`SLANT=` is unknown), or a `weight=`/`width=` that is neither a number nor that property's own
constant (`weight=italic` included), invalidates the spec**; `slant=`/`spacing=` are integers and
read junk as 0, as
fontconfig refuses to parse it: `text()` draws nothing and `textmetrics()`/`fontmetrics()` return
undef, each warning `Can't get font SPEC`, as OpenSCAD does. All of it was checked face by face
against OpenSCAD-dev 2026.02.01 and 2026.11-RC0, bundled Liberation and installed families alike
(BelfrySCAD #1161: `weight=`/`slant=`/`width=`/`spacing=`/`fontfeatures=` used to be ignored and a
bogus property silently accepted). `lang=` and `foundry=` change nothing there either.

**`text()` takes `font` positionally too — and NOTHING after it.** `text(text, size, font)` is the
positional set; `halign`/`valign`/`spacing`/`direction`/`language`/`script` are name-only, because
that is what the 2026.02.01 binary does: `text("Hi", 10, "F", "center")` is not centred there while
`halign="center"` is, measured by bounding box. So **`text()` and `textmetrics()` genuinely differ**
— the latter takes all nine positionally — and neither can be assumed from the other. `font` being
name-only made `text("Hi", 10, "Liberation Sans:style=Bold")` silently draw the default face.

**`font` is a POSITIONAL argument in both metrics functions**, and so is everything after it:
`fontmetrics(size, font)` and `textmetrics(text, size, font, direction, language, script, halign,
valign, spacing)`. Verified against the 2026.02.01 binary rather than read off a doc page. Having
`font` name-only meant `fontmetrics(10, "Liberation Sans:style=Bold")` — how the bug report was
written, and how real OpenSCAD reads it — was taken as *no font at all*, so the default face was
measured and reported under the requested name. That was the visible half of BelfrySCAD #381; the
bundled-styles gap above was the other.

`text_metrics.hpp`/`.cpp` holds the shared layout math (`measureText`/`textAlignOffset`) used by
both `text()` (`builtins/text.cpp`) and `textmetrics()`/`fontmetrics()` (`function_builtins.cpp`).
Sharing it is the point: the numbers a script positions against cannot disagree with what it
draws. The `size * (100/72) / unitsPerEm` scale factor reproduces real OpenSCAD's own long-standing
`text()` size bug (its issue #4304 — `FT_Set_Char_Size` given 100 dpi where 72 is correct, making
glyphs ~1.39x nominal) deliberately: a decade of models are drawn to it, and OpenSCAD itself chose
to keep it and add an `em=` parameter rather than fix it.

**Debugger/profiler, Phase 9 (the last phase)**: `checkDebug()` originally fired at **full parity
with the reference's `_check_debug` call sites**, statement- and expression-level, from the AST
interpreter. An earlier revision of this file argued the sub-statement sites were unnecessary
because no REPL steps at that granularity; that was wrong (BelfrySCAD's debugger UI consumes them,
and a C-style `for` inside a list comprehension once got no check at all, so a breakpoint on it
never fired). The interpreter has since been deleted (December 2026, #381), and with it the
expression-level stops.

**The debugger runs compiled code.** The compiler marks the instruction where each statement-level
stop begins (`Instruction::stopSite`, chained through `CompiledChunk::stopSites` when several
nested statements begin at one instruction), and `driveVm` calls `checkDebug` there, per frame, only
when the line differs from that frame's last stop or the pc did not move forward (a loop came
round). A call or a ternary on the line its statement has just stopped on is not a stop either.
So the stops are the reference's statement-level ones with repeats on one line collapsed;
the only expr-level stops left are module-level if/for branch markers, which both front ends ignore
except for Pause and forced stops. `DebugHooksParity` in `tests/test_debug_hooks.cpp` keeps the
reference-captured `(line, expr_level, forced)` sequences the VM still matches; the ones that
recorded interpreter-only expression stops were deleted with it.
Locals come from the slots: `slotNames` and per-slot live `slotRanges` let `buildDebugFrames`
overlay them (`overlayVmSlots`) and a debugger edit write back into them (`setVmSlot`);
`VmFrame::callStackIndex` ties a VM frame to its `callStack_` entry. `DebugHooksVm` in
`tests/test_debug_hooks.cpp` checks both. Step over/out pass the depth they wait at to
`setFastContinueBreakpoints`, so a deeper stop with no breakpoint never calls the hook.

The port was also verified end to end by running an *identical*
`--debug` session (same script, same `break`/`run`/`print`/`continue`/`step`/`backtrace`/`set`
sequence) against both this port's CLI and the real Python reference's own `openscad-evaluator
--debug` side by side: transcripts matched exactly, **including** an unexpected extra pause neither
transcript "should" have had per the Python project's own README worked example (which shows `run`
landing directly on a `break 12` breakpoint with no earlier stop) — turns out `_break_on_first`
unconditionally pauses at the very first statement reached in the main file regardless of any
already-set breakpoint, so a real run always shows *two* pauses (first-statement, then the
breakpoint) unless they happen to coincide. The README's transcript is simplified documentation, not
literal output — confirmed by actually running the real Python CLI, not just reading its source.
This port's `debug_repl.cpp` reproduces the exact same two-pause behavior, proving the port is
faithful to real behavior rather than to an idealized transcript. `Evaluator::lastCtx_` (updated
in `evalChildren` and at user-call entry, `enterUserCall`) is `error()`'s only way to reach a locals snapshot for its own `errorBreak` hook call, since `error()`
itself — called from dozens of builtin resolve functions — doesn't take an `EvalContext` parameter;
mirrors the reference's own `self._last_ctx` fallback, including the same "only as fresh as the last
statement boundary" caveat. Profiling's `ProfileSiteKey` is a `std::tuple` used as a `std::map` key
(free `operator<` from comparable fields) rather than requiring a custom `unordered_map` hash
function — a table that's never more than a few thousand entries doesn't need hashing to stay fast.

**Known gap closed (post-audit, three gaps fixed together)**: three previously-documented gaps —
`object()`'s argument merge order, 3MF DEFLATE reading, and `use <file>` resolution — were all
closed in one pass after a fresh "anything still unimplemented?" audit. Each below:

1. **`object()`'s argument merge order.** The reference applies positional/named arguments to the
   result dict in their exact call-site interleaved order (its single `_resolve_args` dict mixes
   int/str keys); `builtinObject` used to apply every positional merge first, then every named
   override, via the shared `CallArgs` (which splits positional/named into two separate containers
   and can't represent that interleaving). Fixed by `mergeObjectArgs` (`function_builtins.hpp`),
   which takes the already-evaluated `(name, value)` pairs in call order: the compiled call site
   dispatches `object()` to it (`bytecode_vm.cpp`) instead of `evalBuiltinFunction`, so arguments
   are evaluated exactly once (resolving into a `CallArgs` and then re-evaluating from the raw list
   would double-evaluate every argument, corrupting anything with a side effect, e.g. `rands()`) — see
   `tests/test_function_builtins.cpp`'s `ObjectBuiltin.ArgumentsEvaluatedExactlyOnce` for the
   regression test that specifically guards this. `PositionalAfterNamedOverridesInCallSiteOrder`/
   `NamedAfterPositionalOverridesInCallSiteOrder` cover the actual interleaving fix.
2. **3MF DEFLATE reading, later extended to writing too.** `zip_stored.cpp`'s `extractEntry` used
   to throw for any non-STORED entry. Fixed by reusing `stb_image.h`'s own raw-inflate decoder
   (`stbi_zlib_decode_noheader_buffer`, already a project dependency for `surface()`'s PNG loader —
   ZIP's "method 8" stream is exactly the same raw-DEFLATE-no-wrapper format PNG's IDAT chunks use,
   so no new dependency was needed) rather than linking `miniz` as the plan's §9 table originally
   assumed. `tests/test_zip_stored.cpp` covers the raw ZIP-level round trip (a hand-built DEFLATE
   entry with precomputed compressed bytes, since at the time no DEFLATE-capable ZIP *writer*
   existed in this project to generate a fixture from); manually cross-checked end-to-end too,
   importing a real `zipfile.ZIP_DEFLATED`-written 3MF (Python stdlib) through the full CLI
   pipeline. **Writing followed shortly after** (a separate, later ask): `writeDeflateZip()`
   (`zip_stored.hpp`/`.cpp`), reusing `stb_image_write.h`'s `stbi_zlib_compress()` (already vendored
   for surface()'s own PNG-writing test fixture, so again zero new dependency) — its output is a
   full zlib stream (2-byte header + raw DEFLATE + 4-byte Adler-32 trailer), so `deflateRaw()` just
   strips both ends to get the raw DEFLATE bytes ZIP's method 8 wants, mirroring the exact inverse
   trick `stbi_zlib_decode_noheader_*` already uses on the read side. Falls back to STORED per-entry
   when compression doesn't actually shrink the entry (tiny/incompressible data), matching what any
   real ZIP writer does. `writeStoredZip`/`writeDeflateZip` now share one `writeZipEntries()` header/
   central-directory/EOCD writer, parameterized by a `PlacedEntry` (method + already-compressed-or-
   not data + crc + uncompressed size) rather than duplicating that ~70-line body.
   `writeThreeMf` (`export.cpp`) switched from `writeStoredZip` to `writeDeflateZip`, bringing 3MF
   output to parity with the Python reference (whose own `export.py` already used
   `zipfile.ZIP_DEFLATED` — this had been a C++-port-only gap, not a real behavioral divergence from
   the reference). `STB_IMAGE_WRITE_IMPLEMENTATION` needed relocating: previously only defined in
   `tests/test_surface.cpp` (for a PNG test fixture), now defined once in `zip_stored.cpp` instead
   (part of the actual library, needed by `writeDeflateZip` itself) with `test_surface.cpp` reduced
   to a plain `#include` of the header — two translation units both defining
   `STB_IMAGE_WRITE_IMPLEMENTATION` in the same link target would have been an ODR violation.
   `tests/test_zip_stored.cpp` gained `WriteDeflateRoundTrip`/`WriteDeflateActuallyShrinksCompressibleData`/
   `WriteDeflateFallsBackToStoredForTinyEntry`/`WriteDeflateMultipleEntries`; manually cross-checked
   a real exported 3MF's compressed entries read back correctly (and are meaningfully smaller) via
   Python's stdlib `zipfile` too, not just this project's own reader.
3. **`use <file>` statement resolution.** Needed genuinely new infrastructure, not just a bug fix:
   `include/openscad_cpp_evaluator/eval_use.hpp`+`src/eval_use.cpp`'s `resolveUseScopes()`, a
   line-by-line port of the reference's `resolve_use_scopes` (each top-level `UseStatement` is
   replaced by the used file's own module/function declarations only — not its top-level
   geometry/variables, keeping the current file's variable namespace isolated from the used file's
   globals; nested `use`s aren't re-exported; a missing `use` target is silently skipped exactly
   like real OpenSCAD, while any other failure, e.g. a syntax error in the used file, is logged and
   evaluation continues). The real design problem was ownership, not logic: Python's dynamic typing
   lets injected declaration nodes be shared by reference across an unbounded `use`-chain for free;
   C++'s `unique_ptr`-owned AST can't represent that without either cloning nodes (a large surface
   this port doesn't have -- no `clone()` exists for any of the 66 AST node kinds) or tracking
   ownership explicitly. Solved with `ResolvedUseScopes`: a struct that owns every used file's AST
   and its own root `Scope` in flat pools (recursively absorbing a nested `use`'s own pools), while
   `.processedNodes`/`.ownNodesFiltered` are plain non-owning `const ASTNode*` lists over those pools
   plus the caller's own already-owned AST — the caller keeps `ResolvedUseScopes` alive for as long
   as it evaluates against `.rootScope`/`.processedNodes`, mirroring Python's GC-backed reference
   lifetime with an explicit ownership pool instead. This needed two small, purely-additive raw-
   pointer overloads added to the `openscad_cpp_parser` submodule itself (`buildScopes`/
   `collectHoistedDeclarations`, `scope_builder.hpp`/`.cpp` + `api.hpp`/`scope.cpp` — existing
   `unique_ptr`-vector overloads untouched, both call a shared raw-pointer core) since scope-building
   there is hard-wired to `vector<unique_ptr<ASTNode>>` ownership throughout; verified with the
   parser's own standalone `ctest` suite (extra `ScopeBuilderBasics.RawPointerOverloadCombinesTwoOwningVectors`
   case) before touching the evaluator side. `Evaluator::evaluate()`/`resolveTree()` similarly
   gained raw-pointer overloads (mirroring `evalChildren`'s existing dual-overload shape exactly,
   sharing one body via a private `resolveTreeImpl`/`evaluateImpl` template so the ~40-line
   `evaluate()` body isn't duplicated) so a caller can evaluate `ResolvedUseScopes::processedNodes`
   directly. Wired into the CLI (`tools/cli/cli_lib.cpp`): `getASTFromFile()` → `resolveUseScopes()`
   → `evaluate(used.processedNodes, ctx)`, `use`-error messages routed through the same `out` stream
   as `echo_fn`, matching the reference's `cli.py` (`resolve_use_scopes(nodes, args.input, print)`)
   exactly. Cross-checked byte-for-byte against the Python reference on real fixture files (isolation,
   nested-non-reexport, missing-file-silent-skip, syntax-error-logs-and-continues) before writing
   `tests/test_use.cpp`'s permanent versions — no existing Python test suite covered this feature at
   all (`resolve_use_scopes`/`UseStatement` had zero hits in `openscad_evaluator`'s own `tests/`), so
   these were verified against real reference *behavior*, not ported from an existing test.

   **File-level globals are evaluated ONCE per run (v1.16.0).** The main file's and every
   `include`'s are, by the top-level statement pass, into the root `let_` level; a `use`d file's
   are not -- `use` injects only declarations -- so `Evaluator::fileGlobal` evaluates ALL of that
   file's top-level assignments, in source order, into a context of its own the first time anything
   in the file reads one, and keeps it for the run. `ResolvedUseScopes::usedFileGlobals` carries
   the per-file assignment lists and every entry point hands them over with
   `Evaluator::setUsedFileGlobals` (CLI, both binding paths, the tests); a caller that skips that
   has the expression evaluated on each read. Before this, `evalIdentifier` re-evaluated the
   assignment's expression on EVERY read from inside a function -- `callCtx()` isolates `let_` so the
   root level was invisible -- which made `r = rands(0,1,1); function g() = r;` give `g() != g()`
   (OpenSCAD: equal) and a 20K-element global list read 2000 times from a function cost 9.7s
   (now 0.02s). Two deliberate divergences from OpenSCAD 2026.02.01, both verified against it:
   a used file's globals are evaluated once, not once per call into the file (upstream's per-call
   re-evaluation is a long-standing bug there, so its forward-read warning prints once here, not
   per call); and a global read from a function BEFORE its assignment has run is `undef` with an
   "Ignoring unknown variable" warning, exactly as upstream, where the old fallback had quietly
   computed the not-yet-assigned value.
   **A module's, block's or let()'s variable read before its assignment has run** is not computed
   early either: `module m() { a = f(); v = 3; function f() = v; }` gives `a` the `v` outside `m`, or
   `undef` and the warning. Nothing but a global is ever looked up in the static scope: whatever else
   has a value is in `let_`, a slot or a capture. The one case that needs help is a literal in an
   expression `let()` list that names a variable of the list with no slot yet, `let(a = [function(n)
   n == 0 ? 0 : a[0](n - 1)]) a[0](9)`: `CompileScope::expect`/`bindLateNames` find it, and that list
   then also binds those names in a `let_` level of its own, which the literal captures
   (`CompiledChunk::LateLetSite`). Function literals one after another in a list still go through
   `Op::PatchClosureCapture`.
**Each name's stack stays ascending by level.** `lookup()` is a merge walk that depends on it, so
every write goes through `bindAtLevel` (`scope_trail.hpp`), which inserts in order rather than
pushing. They differ when an older level sets a name after a newer one that is still alive: an
imported library's globals, a used file's, or a module literal's captures, against the main
script's own later `wall = 9;`. Pushing hid the newer entry, so the library read its own `wall` as
undef (1.73.0 and 1.74.0, `ImportLibrary.TheCallersVariablesNeverHideTheLibrarys`).

**Scope-trail level table shrinks (v1.18.0).** `ScopeTrailStorage::parent_` and its indexed twin
map level -> parent level in a vector indexed by level. Levels came from `++nextLevel_` and were
never reused, so the vector grew 4 bytes per level for the whole run -- 3 x 64MB on a 13M-call
script, plus the copy at every doubling -- and was 192MB of fractal_tree.scad's peak. A popped
level is now marked -1 (0 still means "live, no parent": an isolated root), and when the NEWEST
level dies `markDead` pops the vector back past every dead level above the newest live one, whose
numbers `openLevel` then hands out again. Every invariant `lookup()`'s sorted-merge walk relies on
holds: a reused number is greater than every level still holding an entry (all higher levels were
dead and `popLevel` had already removed their entries), so a name's push-stack stays ascending,
and a live level's number never changes -- an escaping closure that keeps a level alive simply
stops the shrink at it (`tests/test_scope_trail.cpp` covers both). The indexed twin (`dyn`), whose
chains run through every call still open, also keeps a jump per level (`Level::jump`), so a read of a
`$`-variable bound far out takes O(log depth) steps and a deep recursion that reads one is not
quadratic. The ancestry walk now stops at
`ancestor > 0` rather than `!= 0`. Same PR: driveVm's completion branch no longer copies the finished frame's name. Anklet
74 -> 63MB, a 4M-call synthetic 380 -> 258MB, fractal_tree -3.4% wall.

**Known gap closed in Phase 3, worth remembering for Phase 5+**: every builtin resolve function must
call `resolveCallArgs` (call_args.hpp), never bare `resolveArgs`, or a `$`-prefixed named call
argument (`circle(r=2, $fn=64)`) silently fails to reach `ctx.dyn`. Caught by a geometric-correctness
test (actual triangle/area/volume, not just "does it throw"); a tree-shape-only test would not have.
Keep writing that kind of test.

## Build & Test

```bash
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Requires the same toolchain as `openscad_cpp_parser`: CMake ≥3.24, a C++20 compiler, Bison ≥3.5
(macOS: `brew install bison`, the submodule's own CMakeLists auto-detects Homebrew's), Flex.
GoogleTest is fetched automatically via `FetchContent`.

### Building offline (Flathub)

Every dependency is a `FetchContent` download pinned to a tag, commit or checksummed tarball --
**keep it that way**: an unpinned `master` makes two builds of one tag differ and rules out a
build that lists its sources by checksum. A build with no network (Flathub's) hands each one in as
a source directory and forbids downloading:

```bash
cmake -S . -B build -DFETCHCONTENT_FULLY_DISCONNECTED=ON -DBUILD_TESTING=OFF \
  -DFETCHCONTENT_SOURCE_DIR_MANIFOLD=...      -DFETCHCONTENT_SOURCE_DIR_CLIPPER2=... \
  -DFETCHCONTENT_SOURCE_DIR_BOOST_CONFIG=...  -DFETCHCONTENT_SOURCE_DIR_BOOST_POLYGON=... \
  -DFETCHCONTENT_SOURCE_DIR_FREETYPE=...      -DFETCHCONTENT_SOURCE_DIR_HARFBUZZ=... \
  -DFETCHCONTENT_SOURCE_DIR_STB=...           -DFETCHCONTENT_SOURCE_DIR_CPP_LINENOISE=... \
  -DFETCHCONTENT_SOURCE_DIR_NLOHMANN_JSON=... -DFETCHCONTENT_SOURCE_DIR_TBB=...
```

That is the whole list for a wheel build (tests off; GoogleTest is the only other download).
Clipper2 and oneTBB (v2022.3.0, for `MANIFOLD_PAR`, which the root `CMakeLists.txt` forces on
with Manifold's builtin static TBB) are Manifold's own downloads, pinned in Manifold's
`cmake/manifoldDeps.cmake`; nlohmann_json is the parser's. FetchContent skips `PATCH_COMMAND` for a
supplied source, so the root `CMakeLists.txt` runs `cmake/patch_manifold.cmake` itself when
`FETCHCONTENT_SOURCE_DIR_MANIFOLD` is set -- otherwise an offline build would quietly ship the heap
overflow that patch fixes. `cmake/patch_clipper2.cmake` always runs that way. Verified 2026-10-06: a fully disconnected configure + build produced the
Python module and CLI, and rendered text (freetype + harfbuzz).

Run a single test binary or filter:

```bash
build/tests/oscad_eval_tests
build/tests/oscad_eval_tests --gtest_filter='FormatNumber.*'
```

### WebAssembly (`wasm/`, #362)

`emcmake cmake -S . -B build-wasm -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF`, then the
`openscad_evaluator_wasm` target (the JS binding) and/or `openscad-cpp-evaluator` (the CLI, run
with `node`); `node --test wasm/test_api.mjs` runs the Python binding tests, ported. CI builds and
tests it on Emscripten 7.0.5. Every build difference is under `if(EMSCRIPTEN)`, so a native build
is untouched:

- **`-fwasm-exceptions`, everywhere.** Emscripten turns C++ exception catching off by default, which
  made every script error an abort. Compile and link flag, set before any dependency is added.
- **`MANIFOLD_PAR` off**: no threads. offset3d's `parallelFor` already runs inline when
  `hardware_concurrency()` is 1, which it is here.
- **`-include iterator`** for C++: Clipper2 (Manifold's) uses `std::back_inserter` without
  including `<iterator>`, which Emscripten's libc++ no longer pulls in transitively.
- **Bison**: the parser's Homebrew-bison lookup is `if(APPLE)`, and a cross build is not APPLE.

The binding is `wasm/api.cpp` (bindings/module.cpp over embind) plus `wasm/api.js` (the Python
facade, linked with `--post-js`). Names are camelCase, **data shapes keep Python's keys**, so the
facade's docstrings describe both. `bindings/ast_to_py.cpp` is compiled unchanged against
`wasm/nb_shim/` (nanobind's dict/list/None over `emscripten::val`), so `parse_ast` has one
converter; if it starts using more of nanobind, the wasm build fails rather than drifting. No C++
exception reaches JS: entry points throw JS `EvalError`/`ParseError`, and a JS callback's throw is
carried through C++ as `JsCallbackError` (so destructors run) and rethrown as itself. A cancel
request lands only from inside a callback -- there is no other thread. Measured: 2-3x slower than
native, identical triangle counts/volumes/areas.

## Repo-specific CMake note

`openscad_cpp_parser/src/CMakeLists.txt` exposes its public headers via
`${CMAKE_SOURCE_DIR}/include`. `CMAKE_SOURCE_DIR` is fixed to the *outermost* project's root for
the whole build — once that submodule is vendored as our subdirectory, the expression resolves to
**this** repo's `include/`, not the submodule's own. Don't "fix" this by editing the submodule;
the root `CMakeLists.txt` here already works around it by appending the correct path to the
`openscad_cpp_parser` target's `PUBLIC` include directories after `add_subdirectory()`.

## Architecture

Every C++ file under `src/`/`include/openscad_cpp_evaluator/` is a port of a well-delimited region
of the Python reference's `evaluator.py` — see the plan file's §6 (Project layout) for the mapping,
and `/Users/gminette/dev/git-repos/openscad_evaluator/docs/evaluator.md` for the authoritative
behavior reference (scope rules, the two-pass resolve/generate CSG-tree design, every builtin's
exact semantics, error-message formats). When porting a function, check whether it's meant to
mirror the Python reference exactly — most of the fiddlier logic (number formatting, nan/inf/bool
handling in arithmetic, the closure-detection rule for `call_ctx` vs `child_ctx`) is a deliberate
verbatim port, not an independent design. Deliberate divergences are called out in code comments —
grep for `ponytail:`.

- **Feature detection** — `$_SUPPORTED_FEATURE` (just `true`; names the CAPABILITY rather than the
  vendor, so any evaluator adding `supported_feature()` is meant to set it, and checking it first
  solves the bootstrapping problem of calling a function you don't know exists. Written
  `!is_undef($_SUPPORTED_FEATURE) && supported_feature(...)` the guard is **silent** in OpenSCAD --
  `is_undef()` is the one way to read an unknown variable there without a warning, and `&&`
  short-circuits past the unknown call; verified against the reference), `$_BELFRYSCAD` (seeded in `EvalContext::makeRoot`, `src/eval_context.cpp`, as
  `[major, minor, patch]` from `OSCAD_EVAL_VERSION_*` compile definitions that the top-level
  `CMakeLists.txt` parses out of `pyproject.toml`, so wheel and local builds cannot disagree and a
  bump needs one edit) and `supported_feature("name")` (`featureLevels()` in
  `src/builtins/function_builtins.cpp`, returning a LEVEL so a feature whose semantics change can
  be told from its earlier self; 0 for unknown names and non-string arguments, deliberately
  silent so probing for a future feature is safe). Both exist because OpenSCAD **ignores**
  unknown arguments -- `children(separate=true)` renders the wrong shape there, with only a
  `variable "separate" not specified as parameter` warning that does not stop it (2022.08 and
  2026.11-RC1 both) -- and both read as `undef` in OpenSCAD, so a guard written against them works in both.

- **`levelset(field, bounds, isovalue)`** (`src/builtins/topology.cpp`, feature name `levelset`) —
  a solid (or a section) from an implicit surface. **2D or 3D is decided by `bounds`**, not guessed
  from the field: a 2-vector corner means a section, a 3-vector means a solid. `field` is an array
  (`field[i][j]` or `field[i][j][k]`, i,j,k → x,y,z) or a `function(x,y)`/`function(x,y,z)`.
  The array is **not parsed until `bounds` has been read** — parsing it as 3D up front rejected
  every 2D grid before the 2D path could run.
  **`isovalue` is a band**: a scalar `v` is `[-INF, v]` ("at or below", the distance-field
  reading), a range means *between*, and `[lo, INF]` is BOSL2's "at or above" idiom — so code
  forwarding BOSL2's own isovalue gets BOSL2's semantics with no translation and no `invert`.
  One `LevelSet` pass either way; a bounded range *could* be
  `difference(levelset(hi), levelset(lo))` but that meshes twice and then booleans.
  3D wraps `Manifold::LevelSet` with a C++ sampling lambda; no new Manifold API.
  **`edge` may be a vector**, one spacing per axis (`[ex,ey,ez]`, or `[ex,ey]` in 2D), as BOSL2's
  `isosurface()` takes `voxel_size`. `LevelSet` takes one edge length, so the 3D path meshes the
  field squashed to unit spacing and `Scale`s the result back -- exact, since with tolerance -1 a
  vertex is a linear interpolation along a lattice edge, which commutes with an axis scale. A plain
  number takes the old path unchanged. `supported_feature("levelset")` is **2** from this change.
  **A field array needs `bounds` OR `edge`**: given only `edge` (number or vector), the samples sit
  `edge` apart **centred on the origin**, as BOSL2's `isosurface()` places an array given
  `voxel_size`, and the array's depth (`field[i][j]` vs `field[i][j][k]`) decides 2D or 3D
  (`boundsFromEdge`, #749 on BelfrySCAD). Both given: `edge` re-samples the field inside `bounds`
  (trilinear in 3D, bilinear in 2D -- 2D used to ignore `edge` here) unless it equals the grid's own spacing. A function field still needs `bounds`.
  `supported_feature("levelset")` is **3** from this change.
  **The field is a grid OR a `function(x,y,z)`, and the two trade off against each other** —
  neither is simply better:

  | | sampling | parallel | accuracy | ceiling |
  |---|---|---|---|---|
  | grid `field[i][j][k]` | 0.41 µs | **yes** | capped by the grid | ~550 MB at 200³ |
  | `function(x,y,z)` | 0.96 µs | **no** | Manifold snaps toward the true surface | none |

  Measured at matched resolution against the analytic sphere: **50³ grid 0.23 s (−0.244%) vs
  function 0.32 s (−0.103%); 100³ grid 1.06 s (−0.059%) vs function 1.91 s (−0.025%)**. So the
  function form is ~1.5× slower and ~2.4× more accurate. Both still beat BOSL2.
  `canParallel` is the crux and is **not a tuning knob**: true for a grid because the lambda is
  pure C++, false for a function because Manifold warns that parallel policies "will crash
  language runtimes with runtime locks that expect to not be called back by unregistered threads".
  The function form also needs `edge=` explicitly — there is no grid to infer spacing from and the
  cost is cubic in it, so guessing would silently produce either a useless mesh or a ten-minute
  one.
  Measured against BOSL2's `isosurface.scad` (217 KB of marching cubes in script), same field:
  **50³ 0.26 s vs 2.07 s (8.0×), 100³ 1.15 s vs 14.59 s (12.7×)**.
  The trade is **memory**: ~67 bytes/cell, so 200³ ≈ 550 MB is the practical ceiling. A callback
  samples lazily and has none.
  **Accuracy is bounded by the grid, not by Manifold.** It samples on a body-centred cubic lattice
  (`sdf.cpp:440-446`) so a plain cubic grid does not line up and the lambda interpolates — same
  accuracy as grid-based marching cubes in script, worse than `LevelSet` given a true SDF. Hence
  `tolerance = -1` is forced: a positive value makes Manifold do extra evaluations per vertex that
  would only re-interpolate data already used. `edgeLength` defaults to the grid spacing for the
  same reason.
  Calling the field function from the generate pass has no live `EvalContext`, so a root is built
  from the closure's own scope — `$`-variables sit at their defaults inside it.
  **An explicitly-undef optional argument counts as ABSENT**, not as a bad one — the same rule in
  `linear_solve` (`b`) and `levelset` (`isovalue`). BOSL2 reaches a builtin it also defines by
  wrapping it in `builtins.scad`, which `use <>`s nothing, so the names there bind to the builtins:
  `function _linear_solve(A, b) = linear_solve(A, b);`. That wrapper has a fixed signature and so
  forwards `b` even when the caller passed none, so treating undef as a *bad* argument warned on
  every `determinant()`-style call. Passing undef is idiomatically the same as not passing in
  OpenSCAD, which is how BOSL2 threads optional arguments through wrappers throughout.
  Verified against OpenSCAD 2026.02.01: the wrapper pattern resolves identically there.
  **2D is marching squares here** — `CrossSection` has no contour extraction, only construction
  from polygons. Three details carry the correctness: saddles (cases 5/10) resolved by the
  cell-centre average, or the topology is a coin flip; vertices keyed on **edge identity** so
  loops close exactly rather than nearly; and the field padded with an outside ring so no contour
  runs off the box.
  **The padding then has to be clipped back off.** Measured: a half-plane came out **0.9 × spacing
  too large along every side it touched** — an O(h) error where a closed contour is O(h²) — because
  the contour landed out in the pad. `clipToBounds` intersects with the `bounds` rectangle and the
  answer becomes exact and resolution-independent (`LevelSet2d.AContourRunningOffTheBoxIsClippedExactly`).
  Do not remove it, and do not "fix" it by moving the pad closer instead.
  Sign convention: Manifold takes positive as inside; a distance field is the other way round, so
  the default flips it and `invert=true` flips back.
  Two behaviours that look alike and are opposite: an isovalue **nothing reaches** gives empty
  geometry; one **everything satisfies** gives the whole bounding box. Both are tested.

- **`linear_solve(A, b)`** (`src/builtins/function_builtins.cpp`, feature name `linear-solve`) —
  returns `.x` (solution), `.det`, `.singular`. Dispatches on shape:

  | shape | method | `.x` | `.det` |
  |---|---|---|---|
  | m = n | pivoted **LU** | the solution | product of U's diagonal, signed by row swaps |
  | m > n | **Householder QR** | least squares | `undef` |
  | m < n | **QR of Aᵀ** | minimum norm | `undef` |

  Q is never formed. The reflectors are stored below the diagonal (v[0]
  normalised to 1, scale in `taus`) and applied in forward order for `Qᵀb`,
  reverse order for `Qy` — which is why this is far smaller and quicker than
  BOSL2, whose QR materialises an m×m Q *and* an n×n permutation matrix and
  then multiplies by it. **Minimum norm** comes from padding `y` with zeros to
  length n before applying Q; a residual check alone will NOT catch getting
  that wrong, since any solution passes it — assert the norm.
  Rank deficiency without column pivoting cannot distinguish rank-deficient
  from very ill-conditioned. It is a relative-tolerance heuristic on the
  diagonal; say so rather than implying it is exact.

  **Named to collide, deliberately.** BOSL2 defines `linear_solve()`, and since
  0.47.0 a user function *shadows* a builtin — so this is unreachable from any
  script that includes BOSL2 until BOSL2 drops its own. That is the intended
  path (BelfrySCAD's author maintains BOSL2); callers then gain a `.x`, since
  BOSL2's returns the bare solution and `[]` for singular. **Do not "fix" the
  shadowing to make this reachable** — the shadowing is the correct, reference-
  matching behaviour, and was itself a bug fix.

  Measured per call, BOSL2 load subtracted, enough repetitions to clear noise
  (harness checked: 200/2000/20000 reps at n=64 give 43/45/43 µs):

  | n | BOSL2 `linear_solve` | ours | | n | BOSL2 `determinant` | ours |
  |---:|---:|---:|---:|---:|---:|---:|
  | 4 | 280 µs | 1.5 µs | 187× | 10 | 3.17 s | 0.33 s |
  | 16 | 2.58 ms | 4.0 µs | 644× | 11 | 31.49 s | 0.33 s |
  | 64 | 42.5 ms | 43 µs | 988× | | *cofactor expansion, O(n!)* | |

  **Do not repeat the claim this replaces**: that BOSL2's solve "is not the
  problem (128×128 in ~0.18s)". That was one-shot, with the solve lost inside
  BOSL2's own load time. Keep the comparison fair though — BOSL2 does QR where
  the square path here does LU, and it validates arguments every call.
  Also correctness, not only speed: BOSL2's singularity test is a fixed
  **absolute** `1e-9` on R's diagonal, unscaled by ‖A‖, so `2*I` scaled by
  1e-10 is called singular there and solves correctly here.

  **Profiling that shaped the scope** (don't redo it): NURBS *evaluation* is
  0.6% linear algebra — basis eval 44%, type checks 25%. NURBS *interpolation*
  is 35% at n=400, and every hot solve is **square**, so the QR paths are a
  capability, not a measured win. `plane_intersection` (2×3, underdetermined)
  is 0.1% of a `rounded_prism` model. The recurring cost across every workload
  profiled is BOSL2's **argument type-checking**: 25–45%, millions of
  `is_finite`/`is_num`/`is_nan` calls.

- **Degree trigonometry is a direct port of OpenSCAD's `src/utils/degree_trig.cc`**
  (`sinDegrees`/`cosDegrees`/`tanDegrees` and the inverses, `builtins/function_builtins.cpp`), not
  `std::sin(x * pi / 180)`. The structure is load-bearing: exact values at 30/45/60, the >45 range
  computed through the COMPLEMENT function, and OpenSCAD's own literal `M_DEG2RAD` constant rather
  than `pi / 180.0` (which rounds differently). That is what makes `sin(45) == cos(45)` and
  `cos(30) == sqrt(3)/2` hold EXACTLY, and the exactness matters to real libraries: BOSL2's
  `rect(rounding=...)` filters corner intersections with an exact `isect != seg[0]`, so one ULP of
  drift made a shared vertex compare unequal, kept two corner points instead of one, and killed
  `rect()` on its own `assert(len(cornerpt)==1, "Cannot find corner point to anchor")`. The
  inverses also snap to a whole number of degrees when the forward function reproduces the input
  exactly, so `asin(sin(30))` is `30`. Pinned by `DegreeTrig.*` in `tests/test_function_builtins.cpp`.
- `include/openscad_cpp_evaluator/value.hpp`, `src/value.cpp` — the `Value` variant (OpenSCAD's
  dynamic value type) and its free-function arithmetic/comparison helpers. See the plan's §1 for
  the type-mapping table and why there's no numpy-equivalent library.
- `include/openscad_cpp_evaluator/eval_context.hpp`, `src/eval_context.cpp` — `EvalContext`, the
  mutable state threaded through recursive evaluation. `dyn`/`let_`/`dynExplicit`
  are `shared_ptr`-wrapped, not plain value members — `withScope()` relies on that aliasing to
  give sibling statements in the same block correct assignment visibility (see the header comment
  before reworking this; it's not an arbitrary choice). **An `if`/`else` branch body is its own
  scope**: assignments (including `$`-var assignments) inside it are visible for the rest of the
  branch but must not survive the closing brace, so the compiler brackets each branch with
  `Op::OpenLetScope`/`Op::CloseExprScope`. `let_`/`dyn` open a non-isolated child (the branch
  reads everything outside, writes only inside); two assignments to the same name *within* one
  branch still warn, when the statement list is merged. Getting this wrong is not
  just a spurious warning: before the fix a branch's writes escaped and silently changed later
  geometry (BOSL2's `half_of()` reassigns `v` inside an `else if`, clobbering the outer `v`).
  **A builtin operator's braced child block (`translate() { a = 1; }`) is its own scope by the
  same rule.** Each builtin resolve function derives one `Evaluator::blockScope()` context for its
  children (`booleans.cpp` derives ONE spanning both of `resolveCsg`'s passes, since the assignment
  pass writes what the geometry pass reads); `emitBuiltinWrap`/`emitCsgWrap` bracket their inline
  children with `Op::OpenLetScope`/`Op::CloseExprScope`. The bracket goes *inside* Push/Pop, because
  `Op::PopBuiltinWrap` re-resolves the call's arguments and those must still see the OUTER ctx — an
  assignment in the block must never feed back into the operator's own arguments.
  **Do not "simplify" this into `resolveCallArgs`** by having it always return a child ctx, however
  tempting — every builtin's child context does come from there, but so does every *user*-module
  call's and every pure argument resolution, and the extra dyn level breaks BOSL2's `$`-var
  propagation outright (`$tags_shown`/`$attach_to`/`$transform`/`$anchor_override` stop resolving).
  That was tried: the whole unit suite passed and 130 of ~390 BOSL2 doc examples failed. Scope the
  CHILDREN, not the call. `for`/`let`/`intersection_for` bodies, and a *user* module's child block (evaluated
  through `childrenCallerCtx`), were already correct. `tests/test_control_flow.cpp`'s
  `IfBranchScope.*` and `OperatorBlockScope.*` pin every case. One older test
  (`RenderExpr.MeasuredSubtreeUsesItsOwnCoordinates`) had encoded the leak by reading a block's
  variable from outside it, and was corrected.
- `include/openscad_cpp_evaluator/eval_error.hpp`, `src/eval_error.cpp` — `EvalError` and the
  exact ERROR/TRACE string formatting real OpenSCAD produces. Also the **unexpected-argument
  warnings** (`warnUnexpectedNamedArg`/`warnTooManyPositionalArgs`/`warnUnexpectedArgs`), the port
  of real OpenSCAD's `Parameters.cc` `parse_without_defaults`: `variable X not specified as
  parameter` for a named argument the callee doesn't declare, and `Too many unnamed arguments
  supplied` once per call for positional arguments past the last parameter. `$`-prefixed names
  other than `$children` are exempt (`isConfigVariable`, mirroring
  `ContextFrame::is_config_variable` — a `$`-name is a dynamic-scope override, never a parameter).
  The check has to be repeated at **every** argument-binding path, since none of them share a
  choke point: `bindArgs` (user modules, `user_calls.cpp`), `buildBoundArgs` (user functions,
  `bytecode_vm.cpp`) and `resolveCallArgs` (every builtin module, `builtins/call_args.cpp`). Each
  evaluates **every** argument first, the ones it then warns about included, and warns afterwards,
  in argument order, as the reference does.
  `tests/test_unexpected_args.cpp` covers each. Builtin
  parameter names live in `builtinParamNames` (`registry.cpp`): each list is the union of real
  OpenSCAD's own `Parameters::parse` declaration and any extra name this port reads via `getArg`,
  so the port never warns about an argument it goes on to honour — **add to it whenever a builtin
  gains a parameter**, or that parameter starts warning. **An argument given as `undef` is not given**: `getArg`
  returns the default for it, as every upstream builtin does (`if (v.isDefined())`). Wrappers
  forward their own optional parameters as undef -- BOSL2's `rotate_extrude` override passes
  `angle=angle`, and reading that as 0 degrees flattened every plain `rotate_extrude()` (#680).
  Checked argument by argument against OpenSCAD 2026.02 (47 cases, `tests/test_undef_args.cpp`).
  Aliases (`linear_extrude`'s `h`, `rotate_extrude`'s `a`) go through `getArgOrAlias`, which
  warns `Specified both "height" and "h"` as upstream and lets the primary name win.
  `linear_extrude`'s default height is 100, upstream's (it was 1). Builtin *functions* deliberately have no
  entries beyond `textmetrics`/`fontmetrics`: upstream reads their arguments positionally without
  `Parameters::parse`, so `sin(bogus=30)` warns about nothing there (verified against 2022.08.22)
  and warning here would be a divergence. Not ported: the reference's `argument X supplied more
  than once` / `argument X overrides positional argument`, separate conditions this port's simpler
  positional-matching rule doesn't track.
- `include/openscad_cpp_evaluator/evaluator.hpp`, `src/expr_eval.cpp`, `src/stmt_eval.cpp`,
  `src/user_calls.cpp` — the `Evaluator` class. **All script code runs compiled**: the bytecode
  compiler (`bytecode_compiler.cpp`) turns every expression and statement list into a chunk and
  `driveVm` (`bytecode_vm.cpp`) runs it. The AST interpreter (`evalExpr`/`evalStatement`) was
  deleted in December 2026 (#381); a compile the VM cannot do is an internal error
  (`cannotCompile`), never a fallback. `evalChildren` runs a statement list as one chunk;
  `evalExprMaybeCompiled` runs one expression (a builtin's argument, a parameter default).
  `user_calls.cpp` holds the function/module call machinery: `bindArgs`, `applyDefaults`,
  `callCtxFor` (which variables a body sees: those around its DECLARATION, never the caller's. A
  module call's `let_` level is marked with its body's scope, and a function or module declared in
  that body runs under the marked level found by walking up from the call, `TrailView::bodyLevel`,
  so each activation of a recursive module has its own; parameter defaults read the same level.
  Read its doc comment before touching it), `evalUserFunctionFromBound`/`runUserModuleBody`, and
  `builtinChildren` (children()/children(N), deferred evaluation).
  **A function literal declared in a MODULE body captures that body's bindings**, its own
  parameters included, and keeps them when it escapes (passed to another module and called there).
  The VM snapshots only the
  names it can resolve, and inside a module body it can resolve only a `let`'s or a
  comprehension's around the literal: module parameters and variables are bound
  natively into `ctx.let_` rather than slot-addressed. So such a literal used to be frozen as a captureless constant whose free names
  resolved against whatever ctx CALLED it — silently `undef`, which is how BOSL2's
  `attachable(override=function(anchor) ...)` broke. `ClosureSite::captureDefiningLet` (set
  when the literal reads, calls or `is_undef()`-probes a name that is no global, calls or refers to a
  declaration of a module, or has a `render()`'s statements) makes `Op::MakeClosure` root the
  captured trail at the DEFINING `ctx.let_`. Pinned by `EscapingClosure.*`.
  **`children(..., separate=true)`** is a BelfrySCAD extension handled *before* any of that, by
  `expandChildStatements`: a block is read with each separating forward replaced by one synthetic
  `children(k)` statement per child it selects (`makeChildrenIndexCall`, owned by
  `syntheticNodes_` and cleared with `idToNode` at `resolveTreeImpl` entry). Everything the
  feature does follows from their being real statements -- `$children` counts them,
  `children(i)` indexes them, and `union`/`difference`/`intersection` give each its own operand
  group -- with no flag on `CSGNode` and nothing to leak. Called from `buildModuleChildCtx`,
  `resolveCsg`, and the VM's `Op::CsgGroupChildren`, which exists because the compiler fixes group
  boundaries long before `$children` (and so the expansion size) is knowable; both use
  `expandSeparatingChildren`. Synthetic calls carry the author's own `Position` and no scope, so
  they resolve in the evaluating context. A function call resolves (at compile time,
  `bytecode_compiler.cpp`'s `PrimaryCall` case) in this exact sequence: `import` (special-cased,
  its own module/expression-context split) → user function lookup (a user function shadows a
  builtin) → `isBuiltinFunctionName` (function_builtins.hpp) → otherwise `Op::CallDynamic`,
  which at run time tries a function-literal *value* and else warns "unknown function".
- `include/openscad_cpp_evaluator/{colored_body,csg_node,dispatch}.hpp`, `src/csg_resolve.cpp`,
  `src/csg_generate.cpp` — the two-pass CSG pipeline. `Evaluator::resolveTree()` walks the AST with
  zero Manifold calls, building a persistent `CSGNode` tree via a push/call/pop stack
  (`Evaluator::treeStack_`, mirroring the reference's `self._tree_stack` exactly: pushed by
  `callBuiltinModule` and the VM's module-call and wrap ops — read their comments before touching
  the mechanism, it's the trickiest part of this pipeline);
  `Evaluator::generateTree()` then walks that tree bottom-up doing the actual Manifold work,
  consulting `ManifoldCache` (`manifold_cache.hpp`/`.cpp`, Phase 8) first when one is attached: a
  cache hit reuses `CSGNode::bodies` without recursing into that node's children at all (no wasted
  Manifold work re-deriving results that would just be discarded), a miss generates normally and
  stores the result keyed by `cacheKey()` — a self-delimiting, length-prefixed string encoding of
  `kind`/`isBuiltin`/canonicalized `params`/recursively-hashed `children` (deliberately excluding
  the AST pointer, so the same script re-parsed into a brand-new AST still hits). `CSGNode::
  uncacheable` (set during *resolve*, in `callBuiltinModule` and the VM's wrap ops — a before/after
  comparison of `Evaluator::noteRandsCall()`'s counter, which covers the children too, the wrap ops
  adding `any(child.uncacheable)`, and, for a spliced children()/user-module call, explicitly onto every spliced
  sibling if the taint came from the splicing node's own resolve rather than a child's) forces a
  permanent cache miss for any subtree that called `rands()` while resolving, since such a
  subtree's resolved params aren't a pure function of its own content anymore (the actual `rands()`
  output also depends on every earlier `rands()` call's position in the whole evaluation's order).
  A second, separate taint — `CSGNode::keyHasClosure`, set by `cacheKey()` itself rather than at
  resolve time — does the same for any subtree holding a **function literal** in its params (the
  `levelset(function (x,y,z) ..., ...)` shape). `canonValue()` can only key a closure by its AST
  node's raw address, which is meaningful for exactly one parse: the next render frees that AST and
  a fresh closure over *different* captured values can be allocated at the very same address, so
  the key silently hits the previous render's geometry — the GUI symptom was an edited script
  rendering its **old** shape until saved a second time. (The address also ignores the captured
  values themselves, so two closures over one literal collide within a single render, which is what
  `tests/test_manifold_cache.cpp` pins down deterministically.) Keying a closure honestly means
  canonicalizing its captured `let_` trail, which is type-erased (`Closure::capturedLet` is a
  `shared_ptr<void>`); until that exists such a subtree simply does not participate in the cache.
  Builtins are registered in `src/builtins/registry.cpp` as `(name string) -> (ResolveFn,
  GenerateFn)` pairs — `dispatch.hpp` has the exact reasoning for `GenerateFn`'s `Evaluator&`
  parameter (provenance-table writes only, no `EvalContext`/dynamic-scope access, so the
  content-hash cache above stays sound: a generate call's output depends only on its own
  arguments/children, never on ambient evaluation state a cache key wouldn't capture).
  `Evaluator::evaluate()` also takes an optional `viewportParams` map (added after a test-suite
  parity review found it missing entirely): seeds arbitrary `$`-prefixed entries into `ctx.dyn`
  (e.g. `$vpt`/`$vpr`/`$vpd`/`$vpf` from a GUI host's current camera, or `$t` for animation time)
  — note `EvalContext::makeRoot` also seeds `$preview` to **`false`**, always: there is no preview
  mode here, and leaving it undef made the common `$preview ? cheap : real` idiom take the cheap
  branch by accident while warning about an unknown variable
  before evaluation starts, via a direct `ctx.dyn` write that deliberately never touches
  `ctx.dynExplicit` — lets a caller tell "the script itself assigned this `$`-var"
  (`dynExplicit`) apart from "merely present because the caller seeded it" after `evaluate()`
  returns. Unlike the reference (whose own `ctx` is constructed *inside* `evaluate()`, forcing it to
  expose a separate `_root_ctx` attribute purely so callers/tests can inspect this after the fact),
  this port's `ctx` is always caller-owned already, so no equivalent escape hatch is needed — a
  caller just inspects the same `ctx.dyn`/`ctx.dynExplicit` it passed in.
- `include/openscad_cpp_evaluator/call_args.hpp`, `src/builtins/call_args.cpp` — shared
  positional/named argument resolution for builtins. **Every builtin resolve function must call
  `resolveCallArgs` (not bare `resolveArgs`)** and use its returned `.ctx` for anything evaluated
  afterward (children, `$fn` lookups) — that's what applies a `$`-prefixed named call argument
  (`sphere(r=2, $fn=64)`) to `ctx.dyn`. See the header comment; this was a real bug caught by a
  geometric-correctness test in Phase 3, not a hypothetical.
- `include/openscad_cpp_evaluator/segments.hpp`, `src/builtins/segments.cpp` — `$fn`/`$fa`/`$fs` ->
  circular-shape segment count (`fnSegments`/`fnSegmentsFromCtx`), used by sphere/cylinder/circle.
- `include/openscad_cpp_evaluator/css_colors.hpp`, `src/css_colors.cpp`, `src/xkcd_colors.{hpp,cpp}` —
  `parseColor`, OpenSCAD's `parse_color` (ColorUtil.cc): CSS Color Level 4 names (148, with
  `rebeccapurple`) plus `transparent` (alpha 0), `"xkcd:<name>"` over the 949 xkcd survey names
  (generated from OpenSCAD's `XkcdColors.h`, CC0), all case-insensitive, then strict `#rgb` /
  `#rgba` / `#rrggbb` / `#rrggbbaa`. `color()` (`src/builtins/color.cpp`) follows `builtin_color`:
  an unreadable string warns `Unable to parse color "…"` and sets NO colour (children keep their
  own, or the outer one) -- it used to draw white; a list fills missing channels with 1 and warns
  outside 0..1; a numeric `alpha` replaces any alpha, a 4-list's included (checked on the 2026.02.01
  binary's 3MF export). `cssColor` (white fallback) is only for SVG/PDF export options.
- `src/builtins/{primitives_2d,primitives_3d,transforms,color,booleans,modifiers,control}.cpp` —
  one file per builtin group, each a `ResolveFn`/`GenerateFn` pair (or a few, where several builtin
  names share one pair — circle/square/polygon, translate/rotate/scale/mirror/multmatrix/resize,
  union/difference/intersection — matching the reference's own name-dispatch-inside-one-function
  shape). `transforms.cpp` decides 2D vs. 3D dispatch per-body at *generate* time (a transform's
  child type isn't known until then), carrying raw arguments through `CSGParams` via
  `callArgsToValue`/`valueToCallArgs` rather than resolving them early. `control.cpp` holds
  `children()`/`render()`/`breakpoint()` (thin wrappers around `Evaluator` methods) and
  `intersection_for` (the one control-flow-shaped construct that is *not* transparent in the CSG
  tree — its iterations combine via `^`, so it needs a real resolve/generate pair like a boolean
  op, unlike `for`/`if`/`let`/`echo`/`assert`, which `stmt_eval.cpp` handles directly since they
  never need their own `CSGNode`). `booleans.cpp` also hosts two small helpers shared well beyond
  boolean ops — `splitByRole`/`RoleSplit` (background/highlight/show_only splitting, declared in
  `builtins.hpp`, used by `topology.cpp`'s hull/minkowski too) and `toCrossSection` (unions every 2D
  child into one `CrossSection`, used by `extrude.cpp`/`roof.cpp`); `control.cpp` hosts
  `combineBodies` (3D-union-else-2D-union, `intersection_for`'s own per-iteration combine
  step, reused by `extrude.cpp`'s `projection()`). `booleans.cpp`'s `generateCsg` also calls
  `attachTriColors` (a local helper, same file) on a real 3D boolean-merge result before returning:
  recovers each triangle's real originating color from `Evaluator::idToColor` (populated by
  `tagGenerated()` when each child was first generated, before being merged away) via Manifold's own
  per-triangle `runOriginalID`/`runIndex` provenance, filling `ColoredBody::triColors` only when the
  merged children's colors actually differ (the common single-color case stays a no-op, so it costs
  nothing and keeps following live color-theme changes the way an unset `.color` always has) — added
  after a test-suite parity review found this feature (the reference's `_attach_tri_colors`) had been
  missed entirely: `union()`-ing an opaque and a translucent body was silently collapsing to one flat
  color instead of preserving each part's own, matching real OpenSCAD's actual behavior once fixed
  (cross-checked triangle-color-count-and-values against the Python reference directly, not just
  “does it run”).
  Two things that pipeline depends on, both learned from BelfrySCAD #372 (`union() { color("red")
  stroke(...); text(); }` came out entirely red):
  **`color()` records its colour against the body's RUN IDS**, not only in `cb.color`
  (`recordRunColors`, `color.cpp`). `tagGenerated()` covers a body coloured at birth — the colour
  reaches a primitive through the context — but not one that already existed when colour was applied
  to it, which is every module that wraps FORWARDED children: `module setcolor(clr) { color(clr)
  children(); }` (BOSL2's `stroke()` has exactly that) generates the children in the caller's
  colourless context, so nothing recorded them as red and after the merge every run looked
  uncoloured. Uses `Manifold::OriginalID()` where the body is still one original, so the common case
  costs no mesh build.
  **An unknown run falls back to `nullopt`, never `cb.color`** — `cb.color` is the *first* child's
  colour, so falling back to it made an uncoloured sibling look identically coloured, `allSame` came
  out true, and nothing was tagged at all.
  And the invariant behind both: **`triColors` must index the body's CURRENT mesh**. The renderer
  masks its vertex arrays with it, so a stale length is an `IndexError` and a blank viewport rather
  than a wrong colour. Anything that re-meshes clears it — `simplify()`, `minkowski_difference()`,
  and `bodyToDict` drops a mismatched array as a backstop for whichever one gets missed next. The
  ID-retag rebuild on a cache hit (`restampCachedIds`) used to clear it too when the triangle count
  moved; it now **rebuilds it from the runs**, which survive the rebuild, and **re-records every
  run's colour against the fresh IDs** from the cached body itself (its `color`, or per run what its
  `triColors` carry) — this render's `idToColor` has never heard of an ID an earlier render minted,
  and without it every cached operand looked uncoloured to the next merge: an edited three-colour
  `difference()` lost the unchanged subtrahend's colour on the first re-render and went flat on the
  next (BelfrySCAD #412).
  **An uncoloured subtrahend paints the faces it exposes the cut green** (`kCutFaceColor`,
  `colored_body.hpp`: #9DCB51, the reference's CGAL back-face green, which its preview shows and its
  colour-preserving render keeps — measured in a 3MF export from 2026.02.01), recorded against the
  tool's runs before the merge, and the merge is forced to look even when every operand's own colour
  agrees. It used to fall to the default geometry colour, so a cut through an uncoloured part could
  not be seen as a cut. A coloured tool still paints its cut with its own colour, as the reference
  does.
  **`Evaluator::keepMinuendColor`** (bindings: `Evaluator(keep_minuend_color=True)`) is the viewer
  option the reference cannot offer (openscad/openscad#4798 — OpenCSG preview is pixels in a frame
  buffer): `difference()` paints its cut faces with the **minuend's** colour instead. Since
  (A ∪ B) − S = (A − S) ∪ (B − S), each minuend part is differenced on its own and its cut-face runs
  are re-minted under fresh IDs carrying that part's colour (`finishKeepMinuend`, `booleans.cpp`; the
  source node stays the tool's, so a click on a cut face still finds it), then the parts are unioned.
  A `union()` built in this mode remembers what it merged (`ColoredBody::mergedFrom`, unmerged and
  carried through `generateTransform`/`generateColor`/`restampCachedIds`), so `difference() {
  union() { red; blue; } tool }` cuts red on the red side and blue on the blue side; any op that builds
  a new body drops the record and that body is one part. Off by default — a viewer option, not a
  language feature, so it is honest for every existing script — and cache keys are prefixed per
  mode so the two never serve each other's bodies. Costs one boolean per minuend part.
  **2D cannot use any of that, and keeps colour geometrically instead** (`Part2d`, same file): a
  `CrossSection` is contours, not a mesh, so nothing in it remembers which child an edge came from
  and there is no provenance for `attachTriColors` to read back. So the 2D accumulator holds **one
  part per colour** rather than one merged section — same-coloured children still merge into one
  part, a later statement notches what it covers out of the earlier parts (painter's order, the
  rule `splitBodiesForExport` applies to overlapping 3D solids), `difference`/`intersection` apply
  to every part, and a part cut away entirely is dropped. `generateCsg` then returns one
  `ColoredBody` per surviving part, so **a 2D `union()` of differently-coloured children returns
  several bodies where it used to return one**. Reported as a user bug: `union() { color("red")
  square(10); color("blue") translate([12,0]) square(10); }` drew both squares red, where OpenSCAD
  draws red and blue (verified by pixel-sampling both binaries' PNG output). `linear_extrude` of
  such a union still drops colour entirely — checked against the real binary, which does the same.
- `src/builtins/primitives_3d.cpp` — `sphere(style=)` is a BelfrySCAD extension naming the
  tessellation, using BOSL2's five `spheroid()` style names and constructions: `"orig"` (the default,
  and what OpenSCAD's own sphere() builds — rings offset half a step from the poles, no pole vertex),
  `"aligned"` (a vertex at each pole, so an `$fn` divisible by 4 also lands vertices exactly on ±X
  and ±Y), `"stagger"` (aligned with alternate rings rotated half a face), `"octa"` and `"icosa"`.
  Only `"orig"` renders the same in real OpenSCAD.

  `"octa"` is `Manifold::Sphere`, which already *is* a subdivided octahedron (`Shape::Octahedron`
  then `Subdivide`). Same 146/288 topology as BOSL2's at `$fn=24`, ~0.05% apart in volume because
  Manifold distributes the subdivision differently. `"icosa"` samples each icosahedral face against
  its own corners rather than rotating copies of one sampled face the way BOSL2 does — the sampling
  is affine in those corners, so it is the same points with far less machinery — and welds the
  shared edges itself so the mesh reaches Manifold already manifold.

  **BOSL2's VNF winding is the opposite of Manifold's**, so `buildAligned` emits every triangle with
  its last two indices swapped. Without it the solid is inside-out, which `Manifold::Volume()`
  reports as a NEGATIVE volume — and which comparing `|volume|` (as an STL-based check naturally
  does) hides completely. Two of the tests assert a positive volume specifically to catch this.

  Note when checking any of this against BOSL2: **BOSL2 shadows `sphere()`** with its own module, so
  a file that includes BOSL2 to "compare against the reference" is comparing BOSL2 with itself. Call
  `spheroid()` from a BOSL2-including file and `sphere()` from one without.

- `simplify()` (also `topology.cpp`) — mesh decimation within a tolerance, wrapping
  `Manifold::Simplify` and `CrossSection::Simplify`, so it works on sections as well as solids.
  Another BelfrySCAD extension: nothing in the OpenSCAD language can reduce a triangle count, and
  library-generated or imported geometry is routinely far denser than the model needs.

  **The default tolerance is 0.1% of the body's own bounding-box diagonal**, not zero.
  `Manifold::Simplify(0)` falls back to the mesh epsilon and changes nothing, so defaulting to zero
  would make a bare `simplify()` silently do nothing — the worst possible outcome. It has to be
  scale-relative, too: an absolute default sensible in millimetres is catastrophic in metres.
  Measured on a drilled sphere (4764 triangles): the default takes it to 3732 for well under 0.1%
  volume error, an explicit 0.25 halves it for 0.8%.

  Two properties worth keeping, both covered by tests. Provenance survives — the original-ID runs
  come through simplification intact, so selection and drag-to-edit still work through a
  `simplify()`. So does topology: a drilled part keeps its genus rather than having holes welded
  shut. Note the reduction is NOT monotonic in the tolerance (1.0 gave *more* triangles than 0.5 on
  the test model, since simplification can force re-triangulation), so don't read a jump as a bug.

- `polyhedron()` faces are split by **libtess2, as OpenSCAD splits them** (`triangulateFace`,
  `primitives_3d.cpp`; vendored at `third_party/libtess2`, upstream c655ece plus OpenSCAD's two
  patches, see its README). A face that is not flat has no right split -- the split decides how it
  folds -- so only the reference's own tessellator cannot drift from it: the earlier
  best-shaped-ear rule folded a BOSL2 `skin()` cap across its middle where OpenSCAD runs it along an
  edge, and flipped as a parameter moved by 0.005 (BelfrySCAD #1127). Same settings as
  `GeometryUtils::tessellatePolygonWithHoles`: odd winding, constrained Delaunay, float input,
  libtess2 picks the plane, a triangle running an input edge backwards is flipped. A triangle
  passes straight through; a face libtess2 does not cover whole falls back to the ear clipper.
  A face with a coordinate past 1e15 is handed over scaled by a power of two: libtess2 multiplies
  coordinates in floats, and an overflow there made it crash or flip one edge forever.
  Flat regions may still be split differently from OpenSCAD's STL (Manifold re-splits coplanar
  triangles), which changes nothing: the dovetail matches it to 7e-8.
- `mesh_repair()` (also `topology.cpp`) — makes a broken mesh watertight, so geometry that was
  merely *almost* closed can take part in CSG. Another BelfrySCAD extension: nothing in the language
  could repair geometry, and a mesh from a library generator or an import is routinely a few
  boundary edges short of a solid. The work is `repairMesh()`'s, already used by
  `import(..., repair=true)`; this exposes the same six steps to any geometry — weld, drop
  degenerate/duplicate, orient, fill holes, flip outward, strip zero-area faces.

  **It reads `ColoredBody::rawMesh`, not `body`.** An open `polyhedron()` cannot build a Manifold,
  so it keeps the raw triangle soup there and leaves `body` set but EMPTY. Repairing the empty
  Manifold finds nothing to do and reports success at having done nothing, which is how the first
  version of this failed silently. On success the soup is cleared, or `splitByRole()` keeps pulling
  the body aside as un-CSG-able — the very thing the repair just fixed.

  **The default tolerance is `GRID_FINE` (2⁻²⁰ ≈ 9.54e-7)**, OpenSCAD's own constant for deciding
  two points are one, so a mesh that welds there welds here; it is exact in binary, so the
  multiply-and-round in `weldMap()` adds no error. Deliberately tight, unlike `simplify()`'s
  scale-relative default, because welding DISCARDS vertices: a default that quietly merged real
  detail would be worse than one that leaves a mesh open, and hole filling closes what welding
  declines to. `import(..., repair=true)` takes the same `tolerance=` argument for the same reason.

  **Watertight is not the same as clean**, and the tolerance chooses. A gap whose rim is two
  vertices that should be one closes either by welding (the duplicate disappears, no new geometry)
  or by filling (the pair survives and step 4 stitches a triangle across). The filled patch is a
  *needle* — two corners a hair apart — and step 6 will not remove it, because it strips
  genuinely zero-area faces and a needle across a 2e-5 gap with its third corner 0.25 away has an
  area around 2.5e-6. Thin, not degenerate. So a repaired-but-ugly mesh means the tolerance was too
  small; the `polyhedron()` warning names a boundary edge's endpoints, so measure the gap and pass
  a little more. A hole whose rim runs into an edge with three faces, such as the open side of a
  fin, has no loop to fan and is reported as left open: no tolerance closes that.

  Not a substitute for a generator that emits a closed mesh: repair costs a full pass over the
  geometry every render. Prompted by BelfrySCAD #521, where BOSL2's `isosurface()` computed a shared
  voxel corner once per voxel and let the results drift 2e-5 apart.

- `src/builtins/dxf_dim.cpp` — `dxf_dim()`/`dxf_cross()`, which read a measurement out of a DXF file
  rather than out of the model. Ported from the reference's `io/dxfdim.cc` plus the DIMENSION/LINE
  half of `io/DxfData.cc`: `dxf_dim()` returns the first matching DIMENSION's value by its type
  (`70 & 7` — 0 rotated, 1 aligned, 2 angular, 3/4 diameter/radius, 6 ordinate; type 5 is
  unsupported there too), `dxf_cross()` intersects the first two 2-point paths. Note the reference's
  own coordinate quirk, reproduced here: groups 11/12/16 (and 21/22/26) are scaled but NOT
  origin-shifted, being extents rather than positions.

  Deliberately its own group-code walk rather than sharing `src/import/dxf_import.cpp`'s: that one
  produces closed contours, and these need the DIMENSION entities' seven coordinate slots and the
  raw LINE endpoints, neither of which a contour list keeps. A 2-point path is a LINE sharing
  neither end with another LINE or an ARC (an ARC's ends read from its centre, radius and 50/51
  angles): one that does belongs to an outline. Taking the first two LINEs outright found a "cross"
  in example009.dxf's `fan_top` outline where the reference warns `Can't find cross`.

- `src/csg_generate.cpp` — `Evaluator::applyDimensionRules`, run centrally just before every node's
  `GenerateFn` (and once more over the top-level list, which is an implicit union). Mirrors the
  reference's `isValidDim` + `collectChildren2D`/`collectChildren3D`: a node's dimension is fixed by
  its first non-background, non-empty child, and every child of the other dimension is dropped with
  `Mixing 2D and 3D objects is not supported` followed by `Ignoring {N}D child object for {M}D
  operation`. `linear_extrude`/`rotate_extrude` are always-2D and `projection` always-3D, so
  they skip the "mixing" line and emit only the second; `roof()` emits neither, matching the
  reference. `offset()` takes either dimension (the solid offset of `offset3d.cpp`), so it follows
  the boolean rule: the first real child decides. Background (`%`) children are exempt.
  **The emptiness test is cached on the body (`ColoredBody::knownEmpty`, v1.17.0).** It used to
  call `Manifold::NumTri()` on every child at every level, and every Manifold accessor goes through
  `GetImpl()`, which materialises a lazy transform (a full mesh + collider copy) and runs a lazy
  boolean -- so each leaf was copied once per ancestor transform, and because every node kept its
  `bodies` until the tree died, all those copies stayed alive: fractal_tree.scad held 72,929
  transformed copies of 1024 leaves (3.1GB). Now a body is asked once, the flag rides along on the
  struct copies transform/colour/flatten make (emptiness is transform-invariant, and every generate
  function that builds a new body starts from a fresh `ColoredBody`), and `generateTreeImpl` clears
  each child's `bodies` once the parent has consumed them (move-assigning a fresh vector: `clear()`
  and `= {}` both keep the capacity, and 35K nodes x 592-byte slots was 230MB) -- only top-level
  bodies leave, a cache hit re-fills from the cache, and the bindings' `csg_tree` facade no longer
  converts per-node bodies (it used to `GetMeshGL()` every node into numpy on every evaluate(), for
  a dump that never read them). Three more forcing points had to go for the chain to stay lazy: the
  booleans' `Status()` operand filter (now `bodyStatus()`, same cache), the boolean RESULT's own
  emptiness (derived from the operands' flags -- a union is non-empty if any operand is -- rather
  than asked), and `attachTriColors`, which `GetMeshGL()`'d every boolean result and now runs only
  when the operands could actually disagree on colour. `Evaluator::generatedNodeCount` replaced
  "does the child have bodies" as the cache-hit proxy in tests. Transforms compose lazily inside
  Manifold and each leaf is transformed once, at the boolean that needs it. fractal_tree 3.1GB ->
  0.67GB, Dalek 370 -> 277MB, snappy-reprap full_assembly 1.6GB -> 0.87GB; wall time neutral to
  -3% interleaved. The output is geometrically identical (triangle count, area, volume) but not
  byte-identical: Manifold evaluates one flat batch union instead of our old level-by-level order.

  Doing this centrally is also what keeps `generateCsg` safe: it builds ONE result and switches on
  whether it holds a `body` or a `section`, so a group that changed dimension part-way dereferenced
  the empty optional -- `union() { cube(1); square(4); }` took the process down with "mutex lock
  failed: Invalid argument". Filtering before dispatch means no `GenerateFn` ever sees a mixed group.
  All 25 module/shape combinations were diffed against OpenSCAD 2026.02.01 warning for warning, with
  the surviving geometry compared by STL volume.

- `src/builtins/topology.cpp` — `hull()`/`minkowski()`/`minkowski_difference()`/`fill()`. All four splice their children transparently in
  the CSG tree exactly like union/difference/intersection (resolve just evaluates them for the
  side effect); `hull()` picks an all-3D (`Manifold::Hull`) or all-2D (`CrossSection::Hull`) hull of
  the *foreground* (role-split) children, falling back to sections only when no child has a body;
  `minkowski()` only ever operates on 3D bodies (a 2D sibling among the foreground children is
  silently ignored, matching the reference exactly — no 2D `minkowski_sum` fallback the way hull
  has one). All pass background/highlight/show_only bodies through untouched. `fill()` is 2D-only
  (a 3D foreground child draws the reference's own `fill() not yet implemented for 3D` warning and
  contributes nothing): it unions the foreground sections, keeps only the outlines with positive
  signed area — outer boundaries, since Manifold winds a hole clockwise — and re-unions those,
  which matters because two outers can overlap once the holes between them are gone. Ported from
  the reference's `applyFill2D`, and checked shape-for-shape against OpenSCAD 2026.02.01 by
  extruding and comparing STL volumes.

  `minkowski_difference()` is erosion, and a deliberate BelfrySCAD extension: OpenSCAD has no such
  module and no way to spell the operation in the language, since `minkowski()` only ever sums.
  Reads the same way — first child is the body, every child after it is a tool eroded away in turn
  (`Manifold::MinkowskiDifference`). 3D only, matching `minkowski()`'s own 3D-wins dispatch, since
  Manifold has no CrossSection erosion and 2D already has one in `offset(r=-N)`.

  It predates the 3D `offset()` (see `## offset() in 3D`), which now erodes a solid too, and is kept
  because it erodes by any tool, not only a ball, cube or octahedron. Eroding a cube by a cube is exact (no curved tool to
  tessellate), which is what the tests assert on; a sphere tool lands a little large, and that gap
  is the sphere's tessellation rather than an error in the erosion.
- `src/builtins/extrude.cpp` — `linear_extrude()`/`rotate_extrude()`/`projection(cut=)`. All three
  union every 2D child into one `CrossSection` via `toCrossSection` first. `rotate_extrude`'s
  segment count can't be resolved until generate time (it depends on the merged children's bounds,
  unknown at resolve) — resolve only caches `$fn`/`$fa`/`$fs` for generate to call `fnSegments()`
  with once the real max-x bound exists, mirroring the reference's own resolve/generate split here.
  `projection`'s non-cut path re-fills `Manifold::Project()`'s output with `FillRule::Positive` to
  clean up self-intersections Manifold's own projection can produce; the cut path uses
  `Manifold::Slice(0.0)` instead. `offset(r=)`/`offset(delta=, chamfer=)` (`resolveOffset`/
  `generateOffset`, also in this file) is the other CrossSection-transform-shaped builtin sharing
  `toCrossSection`; no children/generate-time-bounds dependency, so its resolve/generate split is
  the simple kind (segment count for `r=` IS resolvable early here, unlike `rotate_extrude`'s,
  since `offset`'s own radius argument is already known at resolve time). A 3D child takes
  `offset3d()` instead (`## offset() in 3D`): the foreground solids are unioned and offset as one,
  `join` round/miter/square selecting r/delta/chamfer, and the result tagged as generated.
- `src/builtins/roof.cpp` — `roof()`: the default `method="voronoi"` built on Boost.Polygon's
  segment Voronoi diagram (see the `roof()` note above for the full story of why this replaced an
  earlier straight-skeleton approximation mid-Phase-6), and `method="straight"`'s straight-skeleton
  wavefront simulation (`StraightSkeletonRoof`, same note). `voronoiRoof` scales the merged cross-section's polygons into signed
  32-bit integer coordinates (`chooseScale`, headroom below 2^31 for Boost.Polygon's own internal
  robustness margin), constructs the Voronoi diagram over the resulting segments, walks it
  (`vdInnerFaces`, discretizing parabolic point-vs-segment bisector edges via `discretizeArc`) to get
  the roof surface as small polygon faces with a per-vertex height, then triangulates both those
  faces and the flat floor via `manifold::Triangulate` (handles holes/multi-contour natively — no
  hand-rolled ear-clipping in this file). The floor and every roof face are built from the *same*
  scaled-then-divided-back-by-`scale` coordinates specifically so their shared boundary vertices land
  on bit-identical doubles (a real subtlety ported faithfully from `roof_vd.cc`'s own comment on this
  — skip it and the mesh comes out non-manifold at the seam). Self-contained 2D geometry math here
  (`dot2`/`len2`/`norm2`, the parabola-canonical-frame rotation in `discretizeArc`) exists nowhere
  else in this codebase.
- `include/openscad_cpp_evaluator/export.hpp`, `src/export.cpp` — the writers for all thirteen
  formats `exportExtensions()` lists: 3MF, AMF, CSG (`src/export_csg.cpp`), DXF, PDF, STL, OBJ, OFF, PLY, POV, SVG, VRML, X3D (3MF via
  `zip_stored.hpp`'s `writeDeflateZip`). **`exportExtensions()` is the one source of truth for
  which formats exist** — the Python facade and BelfrySCAD's dialog/CLI all ask it rather than
  restating the list, because three hand-written copies had already drifted far enough that `.off`
  could be written by neither the GUI nor the CLI while every test passed.
  Colour is carried by 3MF, AMF, OBJ (companion `.mtl`), PLY, VRML and X3D; STL and OFF compose
  every body into one solid and store geometry only.
  **`ExportOptions::splitColors` picks what the file is FOR**, and is the axis worth asking a user
  about rather than "should parts be separate": on (the default) writes one object per colour, which
  is what a **multi-material** print wants — each colour is something the slicer assigns to a
  filament. Off is a **single-material** print: everything unions into one welded solid, so touching
  colour regions lose the coincident faces that stacking per-colour objects would leave, and the
  per-triangle colour is dropped because such a print has no use for it. Implemented by forcing
  `splitBodiesForExport`'s `allSame` branch, which already unions rather than concatenates —
  concatenating the per-colour objects instead would have left the seam.
  **A body's per-triangle colour survives the cuts and the split into pieces** because it rides on
  Manifold's run provenance (`tagRunsByColor` once per such body, then `runColors` per output
  object), not on its triangle list. It used to be carried only when the triangles came out
  unchanged, so a two-tone body cut by any overlapping later body went all one colour: a user's
  assembled panels, each inlaid with green lines, kept the green on only the last one. A face a
  cut exposes takes the body's own base colour. **A piece thinner than 1e-6 on average**
  (`isSliver`: 2·volume / area) is dropped, after a cut and per output object: cutting a body by a
  near-copy of itself (BOSL2's `zrot(360)` is not quite the identity) left zero-volume sheets that
  were written as objects of their own.
  **Every same-colour union an export makes goes through `unionWelded`** (colored_body.cpp) —
  `splitBodiesForExport`'s colour groups, `mergeBodies` (STL/OFF), and `render()`'s measurement —
  because a plain union is not enough: Manifold's booleans have **no tolerance**, so two parts
  touching on a face that is coplanar only to rounding (each tilted by its own `rotate()`, or a part
  sitting on a sloped face as BOSL2's `attach()` places it) keep that face twice, as a zero-volume
  wall or a second shell. `unionWelded` grows each part whose box reaches an earlier one's by 1e-9
  of the model's size along its vertex normals (`Warp`, not a mesh rebuild), **only inside the two
  boxes' overlap**, unions,
  then puts every grown vertex still on the surface back where it was, snaps the points the union
  cut within 100 eps of one onto it (else float32 turns them into needles and the writer warns
  "removed N zero-area faces"), and `AsOriginal().Simplify(10 eps)` removes what restoring
  flattened — `AsOriginal` first, as Simplify never collapses across two originals' runs, which
  is exactly where those steps are. No `MinGap` test of which parts really touch: it filtered
  almost nothing and was most of the cost (1.6 s of fractal_tree's export). Restoring edits a
  `MeshGL64` with the union and grown parts already released, since every Manifold copy of a big
  model is hundreds of MB; even so peak memory at export is ~20-40% over a plain union (ntest4
  2.6 vs 2.1 GB), from the grown copies living beside the caller's originals and Simplify's copy. Different colours are separate objects and keep their own faces. The welds it
  cannot do: a wall INSIDE one body, made by the script's own `union()` (nothing reaches it until
  export, when it is already one body).
  **rotate_extrude places its vertices with Manifold's `cosd`/`sind` of `step * ring`**, as
  `Cylinder` and `circle()` do, so a ring meets a cylinder of the same radius and `$fn` on
  identical points; its own `sin(theta*pi/180)` differed by an ulp and left the shared wall.
  **AMF** puts colour on the `<volume>` rather
  than the face, so an object whose triangles are not all one colour is written as one volume per
  colour — per-triangle `<color>` is legal in the spec but poorly supported by the slicers that are
  the audience for it.
  **`writeSvg` is the one 2D writer**, and the only one that reads `ColoredBody::section` rather
  than `.body`: SVG 1.1, millimetres at 1:1, every contour of a body (holes included) a
  `M .. L .. z` subpath of that body's single `<path>`. Model space is Y-up and SVG's is Y-down, so
  the whole point transform is a Y negation; the page is the bounding box padded by **half the
  stroke width** and rounded outward to whole millimetres, which is why the margin is not a
  constant and why `stroke=false` shrinks the document. Both rules are OpenSCAD's, read from its
  `export_svg.cc` — `ExportSvg.MatchesRealOpenscadByteForByte` pins the output against the real
  binary's, vertex order and 6-vertex line wrap included. A 3D body in the list throws
  ("Current top level object is not a 2D object"), as OpenSCAD refuses too: there is no projection
  to fall back on. `ExportOptions::svg` carries OpenSCAD's five `-O export-svg/...` settings.
  **`writePov` writes POV-Ray, as `mesh2`** — one per object `splitBodiesForExport` produces, with
  a welded vertex list, a `texture_list` of the object's colours and a texture index per triangle
  (so per-triangle colour needs no unwelding, unlike PLY), and `inside_vector` so POV-Ray treats it
  as a SOLID (the `ior 1.32` interior refracts; CSG works). OpenSCAD's `export_pov.cc` writes every
  face as its own flat `polygon` object instead. The rest of the scene is OpenSCAD's: header,
  MATERIAL finish, 27 lights around the bounding box, radiosity from `rad_def.inc`, colour as
  `rgbf` with filter = 1 − alpha. `ExportPovOptions::camera` ($vpt, $vpr, distance, fov; Python
  `pov_camera`, 8 numbers) writes OpenSCAD's camera block with **two fixes, both found by rendering
  in POV-Ray 3.7 and comparing with BelfrySCAD's PNG of the same camera** (they now agree to a
  pixel): `rotate` comes before `translate`, since the eye orbits `$vpt` (OpenSCAD translates first
  and frames the wrong place when a view both pans and turns); and the viewport's **vertical** fov
  becomes POV-Ray's **horizontal** `angle` through an expression on `image_width/image_height`
  (OpenSCAD writes it across unchanged, zooming its renders in by the aspect ratio). No camera frames
  the bounding box, as OpenSCAD does without one.
  **`writeDxf` is the third 2D writer**, also on `collect2d()`: OpenSCAD's own `export_dxf.cc`
  layout verbatim (AC1006 header with the extents, one CONTINUOUS linetype, layer 0, every contour
  a closed `LWPOLYLINE` on layer 0 with holes as ordinary contours; a 2-vertex contour, a hull of
  points in a line, as a `LINE`), pinned byte-for-byte by `ExportDxf.MatchesRealOpenscadByteForByte`. Two
  deliberate differences: coordinates are the **shortest text that round-trips the double**
  (`dxfNum`), not OpenSCAD's 6 significant digits -- a DXF feeds a cutter, and its circles do not
  survive a re-import otherwise; and `$EXTMAX` is right for a model below zero (OpenSCAD seeds its
  maxima with `numeric_limits<double>::min()`, the smallest POSITIVE double). Every number goes
  through the classic locale, the file stream included: Qt sets the process locale, and a grouping
  locale writes a 1500-vertex count as `1.500`.
  **`writeCsg` is the odd one out: it writes the CSG tree, not the bodies**, as OpenSCAD source in
  the layout of OpenSCAD's own `.csg`, so shapes stay exact and FreeCAD, which reads `.csg`, builds
  true cylinders and can save STEP. It needs `ExportOptions::csgTree` and refuses without it; the
  Python and wasm `Geometry` handles carry the tree past the run, cut down by `trimCsgTree` (the
  nodes' AST pointers dangle by then, and the writer never follows them). What neither program could
  rebuild from arguments -- our extensions, `text()`, `import()`, `surface()`, `roof()`, a solid's
  `offset()`, `$fe` on a curved extrude -- is written as its finished mesh or outline with one
  warning naming the kinds: `keepsBodiesForCsg` is the list, and the generate pass leaves those
  nodes their bodies, refilling them from the cache when a hit skips the subtree. A new builtin that
  OpenSCAD lacks belongs in that list. `$fn`/`$fa`/`$fs` as written ride on primitives as param
  `"$disc"`; **a `$` param is kept out of the cache key**, since `segs` already decides the geometry.
  Departures from OpenSCAD's layout are for FreeCAD 26.3's importer, which stops at an empty group,
  at an `intersection()` of any number but two, and reads one path per `polygon()`: so parts that
  draw nothing are left out, do-nothing wrappers and identity matrices collapse, intersections nest
  in pairs, and holes are cut with `difference()`. Groups are `union()`, since `group()` is not a
  module here. It still fails, on OpenSCAD's files too, for an extrusion or nested boolean inside a
  two-part `union()`/`intersection()`: `checkObjShape` there recomputes the object and not what it
  depends on. Polyhedron faces come out as triangles.
  **`writePdf` is the other 2D writer**, and shares `collect2d()` with `writeSvg` so the all-2D
  rule and its refusal have one implementation. Everything else differs from SVG: the drawing is
  **centred on a fixed paper size** rather than the page being cut to fit, and **PDF user space is
  Y-up like the model's, so there is NO Y negation** — `pt = mm * 72/25.4` plus a centring offset,
  symmetric in both axes. (OpenSCAD's own file negates Y only because Cairo draws Y-down and then
  flips the whole page; its centring is also a fraction of a point off, because it truncates the
  span to an `int` — a bug, not a spec, so ours centres exactly.) With `showScale` it draws
  OpenSCAD's ruler: two axes at a 30pt margin, ticks every **10mm of model space** (hard-coded —
  `gridSize` drives only the optional grid), labels on every second tick, and the caption telling
  you what to measure. That ruler is the point of the format: it is what lets a printed page reveal
  a printer's scaling error. Text is the **base-14 `/Helvetica`** every reader supplies, so nothing
  is embedded and no font metrics are needed — Cairo's subset-embedded font is a Cairo habit, not a
  PDF requirement, and skipping it is what turned this from a project into a writer. The content
  stream is Flate-compressed through `zip_stored.hpp`'s `zlibCompress` (PDF's `/FlateDecode` *is* a
  zlib stream), falling back to raw when that would not shrink it. `writePdf` returns warnings
  rather than `void`: a model too big for the page is drawn anyway and said so.
  `colored_body.hpp`/`.cpp`'s `toRenderableBodies()` (thin-extrudes any top-level 2D-only result to
  a 1-unit-tall `flatPreview` Manifold) must run on a body list before handing it to any of the
  MESH writers — none of them look at `ColoredBody::section` at all, only `.body`. Not before
  `writeSvg`, which needs the sections that step throws away, and which says so rather than writing
  the slab's outline. `tools/cli/cli_lib.cpp` is the only current caller; a future GUI/renderer
  caller needs the same call before passing results to its own mesh consumer.
  **The slab height is a parameter** (`flatHeight`, default `kTopLevel2dHeight` = 1.0, the
  reference's measured preview height that docs images and `--viewall` framing depend on). Python
  reaches it as `Evaluator(flat_preview_height=...)`, which thins only the DISPLAYED bodies:
  `evaluate()` converts the raw list a second time at 1.0 for `geometry`, because a 2D-only script
  exports its slab and that must not become whatever a viewer found easiest to look at. BelfrySCAD's
  viewport asks for 0.01 so a 2D shape reads as the flat contour it is.
- `include/openscad_cpp_evaluator/function_builtins.hpp`, `src/builtins/function_builtins.cpp` —
  the math/string/list/type-check builtin *function* dispatch (`isBuiltinFunctionName`/
  `evalBuiltinFunction`), a completely separate namespace/table from `dispatch.hpp`'s builtin
  *modules*. One `NUMERIC_ONLY` bool-rejection guard shared by every function that needs it
  (`abs`/`sin`/`max`/`norm`/`cross`/... — bool is a distinct type from number, never silently
  coerced, unlike Python's bool-is-int); `object()` (an ordered-map constructor, needing no font
  support unlike its two `_BUILTIN_FN_NAMES` neighbors) and (Phase 7) `textmetrics()`/
  `fontmetrics()` (`builtinTextmetrics`/`builtinFontmetrics`, both thin wrappers over
  `text_metrics.hpp`'s `measureText`/`textAlignOffset` plus `Evaluator::fontProvider()`) are
  implemented here too.
- `include/openscad_cpp_evaluator/mesh_import.hpp`, `src/import/mesh_import.cpp` — STL (ASCII +
  binary)/OBJ/OFF/3MF mesh loaders, returning plain `(verts, tris)` — no `Evaluator`/`Value`
  dependency, so these are reusable from both `import()` contexts below. **Every mesh loader welds
  vertices at exactly the same position** (`weldVertices`, or `appendWelded` for one object of
  many), so a closed solid written as a triangle soup or with a duplicated vertex list imports
  closed. The granularity is OpenSCAD 2026.02.01's, checked by running it: the **whole file** for
  STL, OBJ (across `o`/`g` groups -- two cube halves in separate `o` groups with their own vertex
  copies import as one closed cube) and OFF (one mesh); **each object** for 3MF and AMF (two open
  halves in separate objects stay open; OpenSCAD reports each not closed). OpenSCAD welds OBJ at
  import, but OFF and single-object 3MF only when the mesh becomes a solid (a lone import exported
  there keeps the raw soup) -- welding at import gives the same solid. Exact positions only: the
  near-coincident soups (1e-9, 1e-7) OpenSCAD closes through its "repair and reconstruct" fallback
  stay open here without `repair=true`. `weldVertices` also rejects a face index past the vertex
  list (OBJ/3MF used to hand one to Manifold unchecked). The 3MF reader skips `<triangles>`, which
  its `<triangle` search used to read as one degenerate triangle per mesh.
- `src/import/scene_import.cpp` — AMF, X3D and VRML97 import, the three multi-object formats export
  writes that nothing could read back (current upstream OpenSCAD removed its AMF importer, so all
  three go beyond it). Geometry only, like the loaders above, but each format's scene structure is
  honoured: X3D/VRML `Transform`s nest and apply in full (`T·C·R·SR·S·SR⁻¹·C⁻¹`), `DEF`/`USE`
  resolves, `ccw FALSE` flips winding, `IndexedFaceSet` polygons fan-triangulate (a last polygon
  without `-1` counts), and X3D's `IndexedTriangleSet`/`TriangleSet` are read. X3D goes through a
  small real XML parser (comments, CDATA, DOCTYPE, entities); VRML through a tokenizer + generic
  node parser that steps over `PROTO`/`EXTERNPROTO` declarations and `ROUTE` (VRML 1.0 is refused by
  name). AMF's
  `unit` is ignored (OpenSCAD reads millimetres whatever it says), a zipped AMF (`PK` header) is read
  through `readStoredZipEntryBySuffix`, and each AMF object's vertices are welded by exact position
  (`appendWelded`), so a closed object written as a triangle soup imports closed, as in
  OpenSCAD -- per object, never across objects, and never near-coincident vertices. X3D and VRML,
  which OpenSCAD cannot import, weld each Shape's geometry node the same way (in
  `emitIndexedFaces`), matching AMF/3MF's per-object rule; a `USE`d Shape is a separate mesh.
  `Switch` imports only its `whichChoice` child (VRML `choice[k]`, X3D's k-th child element;
  nothing at -1, the spec default, or out of range) and `LOD` only its first level (VRML `level[0]`,
  X3D's first child). Prototypes are **not expanded**, but no longer silently: X3D does not walk
  `ProtoDeclare`/`ExternProtoDeclare` (a declaration's body is a template -- it used to be imported
  once as plain geometry with `IS` ignored) and counts those and `ProtoInstance` as skipped; VRML
  records every `PROTO`/`EXTERNPROTO` name and counts an instance of one as `PROTO instance`, without
  walking its fields. Both reach the user as the usual `skipped what is not a mesh: ...` warning.
  Expanding them (substituting `IS` fields into a copy of the body per instance) is still to do.
  What is not imported — primitives (Box, Sphere, ...), `Inline`, prototypes, AMF constellations — lands in
  `LoadedMesh::warnings`, which both `import()` faces emit as `import: '<file>': ...`.
- `include/openscad_cpp_evaluator/import_builtin.hpp`, `include/openscad_cpp_evaluator/
  zip_stored.hpp` (+ `src/zip_stored.cpp`), `src/builtins/import.cpp` — `import()`'s two faces:
  `resolveImport`/`generateImport` (registered in `registry.cpp` like any other builtin *module* —
  a geometry statement, STL/OBJ/OFF/3MF/AMF/X3D/VRML/DXF/SVG) and `importAsValue` (called directly from
  `user_calls.cpp`'s `evalFunctionCall`, special-cased *before* the `isBuiltinFunctionName` gate
  since `import` isn't in that table — returns a VNF `[[verts],[faces]]` for a mesh file, a Region
  `[[[x,y],...],...]` for DXF/SVG, or the JSON file's content as native values).
  **SVG filtering**: `id=` selects one element by its `id` (upstream's own parameter, and
  matching a `<g>` takes everything under it); `class=` selects by one entry of an element's
  space-separated `class` list, which is **this port's addition** (`supported_feature("svg-class")`)
  because a class is how a drawing marks "every cut line" without naming each one. Both apply in
  the module *and* expression forms, enclosing transforms still apply to a selected element (it
  has to land where it does in the drawing), and **a filter that matches nothing imports nothing
  and warns** rather than falling back to the whole file — a cut layer that quietly became every
  layer is the worst answer available. `layer=` (and deprecated `layername=`) also selects in
  SVG, as upstream does: an Inkscape layer (`inkscape:groupmode="layer"` with an
  `inkscape:label`). Alone it takes that layer's own group; with `id=`/`class=` it restricts them
  to elements inside the named layer at any depth. The selection rules were read off the binary:
  the nearest selected or `display:none` ancestor-or-self decides whether a shape is drawn, so an
  id selects an element even under a hidden layer, while `layer=` alone does not reach into a
  hidden sublayer. The miss warning names `id`, `layer`, `class` in that order. `id` had been in
  `registry.cpp`'s declared parameter list since long before anything read it, so a script
  filtering by id was accepted in full and silently handed the whole drawing.
  `resolveFilePath()` (also declared here, defined in import.cpp) — resolves a file argument
  relative to the *source .scad file's own directory* — is shared by every file-reading builtin,
  not just import() (`surface.cpp` uses it too). `zip_stored.hpp` is a hand-rolled, dependency-free
  ZIP reader/writer (CRC32 + central-directory parsing) supporting both STORED and DEFLATE in both
  directions — `writeStoredZip`/`writeDeflateZip` (writing) and `extractEntry`'s method-0/method-8
  branches (reading) all via `stb_image.h`/`stb_image_write.h`'s own raw-inflate/deflate, no new
  dependency needed for either — see the "3MF DEFLATE reading, later extended to writing too" fix
  above for the full story.
- `include/openscad_cpp_evaluator/eval_use.hpp`, `src/eval_use.cpp` — `resolveUseScopes()`, `use
  <file>` statement resolution. A free function (not an `Evaluator` method), called by a caller
  (the CLI) *before* building an `EvalContext`/calling `evaluate()` — mirrors the reference's own
  `resolve_use_scopes` being outside the `Evaluator` class entirely, for the same reason: it
  operates on the raw AST/scope-building step, not evaluation. Returns a `ResolvedUseScopes` the
  caller must keep alive for the whole evaluation (owns every used file's AST + own root `Scope` in
  flat pools; `.processedNodes`/`.rootScope` are what the caller actually evaluates against). See
  the "`use <file>` statement resolution" entry above for the full design story (why this needed
  two small additive raw-pointer overloads in the `openscad_cpp_parser` submodule itself, and
  matching raw-pointer overloads of `Evaluator::evaluate()`/`resolveTree()`).
- `include/openscad_cpp_evaluator/surface_load.hpp`, `src/import/surface_load.cpp`,
  `src/builtins/surface.cpp` — `surface()`. `loadSurface()` goes by the file's content: the PNG
  signature under any name, or a JPEG/BMP/GIF named and beginning as one (an extension of ours), is
  read by `stb_image.h`; anything else, a text file named `a.png` too, is a text grid
  (whitespace-separated numbers, `#` comments, first line at y = 0, as in OpenSCAD). An image's
  heights are its luminance mapped to 0-100, negated by `invert=`; `resolveSurface`/`generateSurface`
  (`builtins/surface.cpp`) build the terrain solid (grid of top vertices at each height + a flat
  bottom cap + side walls) with vertex/triangle indexing kept identical to the reference's own for
  triangle-count parity.
- `include/openscad_cpp_evaluator/dxf_svg_import.hpp`, `src/import/dxf_import.cpp`,
  `src/import/svg_import.cpp` — hand-rolled, dependency-free 2D-contour loaders (no XML/DXF library
  pulled in, matching the plan's §9 dependency table). `loadDxf()` reads DXF's group-code
  text format directly and matches OpenSCAD 2026.02.01's import, established black-box (its DXF
  source is GPL; do not read or port it): `LINE`/`CIRCLE`/`ARC`/`ELLIPSE`/`LWPOLYLINE`/`INSERT`
  become segments (arcs by the circle fragment rules), points snap to a 1/1024 grid, segments chain
  into paths that are ALL closed (an open chain gets a straight closing edge), filled even-odd;
  which segments join where three or more meet follows `joinSegments`' rules, read off 2026.11-RC1's
  output (a second-pass path that does not close loses its first or last point, by its turn at its
  leftmost point) and agreeing with it on every one of thousands of random networks. One known
  difference: in RC1 a line of a BLOCK's definition that touches, in raw coordinates, an open
  chain's end keeps that end from counting as loose;
  `origin=`/`scale=`/`layer=` and its warnings ("Illegal value" -- for a number out of a double's
  range too, by `parse_number.hpp`, which `dxf_dim()` and a `surface()` grid share --, "Not enough input values",
  "Unsupported DXF Entity") as OpenSCAD has them. The notes atop `dxf_import.cpp` list the rules,
  the two ellipse bugs deliberately not copied, and the `POLYLINE` extension.
  `loadSvgContours()` pairs a minimal recursive-descent XML tree parser (open/close/self-closing
  tags, quoted attributes, comments/CDATA/prolog skipping, character references, attribute
  whitespace normalisation, and a DOCTYPE's internal subset, whose entities expand through each
  other for at most 16 MiB of text a file and 256 levels; anything not well-formed, before, in or
  after the root, throws `Malformed` and fails the file, while XML that is not SVG draws nothing; a tag keeps its `prefix:`, as libxml2 reports it,
  so `<svg:rect>` is not a rect -- in OpenSCAD either) with **a port of upstream's MIT-licensed
  `src/libsvg`** (its copyright notice is in the file): its `d` tokenizer with every quirk (a `-`
  is a token, `1.5.5` is two numbers, a number with trailing junk is 0), Beziers in `$fn`
  segments (20 to 100,000), arcs and circles/ellipses through `Discretizer::circular` (circles at least 40),
  rounded `rect`s rebuilt as path data printed at 6 digits, `transform` with `skewX`/`skewY` and
  libsvg's argument-count checks, `<use>` of a shape in an earlier `<defs>` only, unknown
  elements (`<a>`, `<symbol>`, `<switch>`) see-through with their transform ignored, and
  **strokes**: an open subpath, `<line>` and `<polyline>` become their stroke's outline via
  Clipper2's `ClipperOffset` at 2^27 per user unit (measured), with `stroke-width` (below 0.01 is
  1), `stroke-linecap` and `stroke-linejoin` (`bevel` maps to Clipper's Square, as libsvg has it).
  Each element then fills even-odd on its own and the elements union (`fill()`), which is what
  the reference does: separate overlapping rects union, one path's overlapping subpaths cancel.
  Two departures: an arc with a zero radius or coincident endpoints is a line or nothing, as the
  SVG spec says, where libsvg divides by zero and draws NaN vertices at the origin; and
  OpenSCAD's 2D pipeline drops vertices within ~1.1e-8 mm of collinear, which ours (any 2D
  shape, not just SVG) does not -- spec `paths-cubic02` keeps two such vertices at an S-curve's
  inflection. **Placement is `pageMap()`, matching the reference's `import_svg.cc` by its
  output**: the page's `width`/`height` to mm (a unitless length at `dpi=`,
  72 by default; `px` at 96; a `dpi` below 0.001 warns and is 72), the `viewBox` scaled onto the
  page under `preserveAspectRatio`
  (default `xMidYMid meet`), and Y flipped about the page HEIGHT -- or about the drawing's centre
  with `center=true`. Negating Y alone, as this did before, put a unitless 100-unit drawing in 2.8x
  too large and below the X axis. Bounds match OpenSCAD 2026.02.01 (`SvgPlacement` tests).
- `include/openscad_cpp_evaluator/font_provider.hpp` — the `FontProvider` abstract interface
  (`resolveFont`/`metrics`/`shapeText`/`glyphInkBounds`/`glyphOutline`), the seam that keeps
  `text()`/`textmetrics()`/`fontmetrics()` decoupled from any specific font backend. `Evaluator`'s
  constructor takes an optional injected `shared_ptr<FontProvider>`; `Evaluator::fontProvider()`
  lazily constructs the built-in one (below) on first use otherwise. The seam stays because a host
  that already owns a font stack (a Qt app with `QRawFont`) may prefer to answer these five
  questions itself rather than run a second font engine in the same process.
- `include/openscad_cpp_evaluator/freetype_font_provider.hpp`,
  `src/text/freetype_font_provider.cpp` — the built-in implementation. HarfBuzz shapes
  (`hb_blob_create_from_file_or_fail` → `hb_face_create` → `hb_font_create` +
  `hb_ot_font_set_funcs`, scaled to unitsPerEm so positions come back in font units); FreeType
  supplies outlines (`FT_LOAD_NO_SCALE` + `FT_Outline_Decompose`, curves flattened uniformly in
  `t` — the same approximation real OpenSCAD's `DrawingCallback` makes) and face metrics
  (`lineGap` derived as `height - (ascender - descender)`, since FreeType reports the summed line
  height). Faces are cached per resolved spec; handle 0 is always the bundled font.
- `include/openscad_cpp_evaluator/font_match.hpp`, `src/text/font_match.cpp` — the fontconfig
  replacement: `parseFontSpec()` (family list + `:style=`), `expandGenericFamily()`
  (sans-serif/serif/monospace → concrete families), `systemFontDirs()`/`findFontFiles()` (platform
  font directories + `OPENSCAD_FONT_PATH`, `.ttf`/`.otf`/`.ttc`/`.otc`, permission errors skipped
  rather than thrown — a font directory with odd permissions must not take down a render), and
  `matchFace()` (case-insensitive family match required, style preferred). All pure functions over
  plain data, so their tests need no system fonts.
- `include/openscad_cpp_evaluator/text_metrics.hpp`, `src/text/text_metrics.cpp` — the
  backend-agnostic text-layout math shared by `text()` and `textmetrics()`/`fontmetrics()`:
  `measureText()` (shapes the run, then aggregates ink-bbox/advance over the positioned glyphs —
  an inkless glyph like a space still advances the pen while contributing nothing to the ink box)
  and `textAlignOffset()` (halign/valign → translation offset).
- `src/builtins/text.cpp` — `text()` itself: resolves the font and lays the run out via
  `text_metrics.hpp` at resolve time (so `resolveText`'s params carry only plain data — per-glyph
  index + pen x/y, scale, segment count, alignment offset — no `FontProvider`/`EvalContext`
  reference crossing into generate), then at generate time calls `FontProvider::glyphOutline()`
  per glyph, builds each `CrossSection` with the `NonZero` fill rule (what turns a counter wound
  against its outer contour into a hole rather than a second filled blob), unions them, and
  applies the alignment offset.
- `include/openscad_cpp_evaluator/debug_hooks.hpp`, `include/openscad_cpp_evaluator/profile.hpp`,
  `src/debug_profile.cpp` — the debugging/profiling injection seam. `DebugHookFn`/`ErrorBreakFn`/
  `ReturnHookFn` (bundled into one `DebugHooks` constructor parameter) mirror the reference's
  `debug_hook`/`error_break_fn`/`return_hook` callback contract; `Evaluator::checkDebug()` (called
  from `evalChildren`, `evalUserFunction`/`evalFunctionLiteral` body entry, and `breakpoint()`'s
  resolve) is the single choke point that invokes `debugHook` — see the "debugger" note above for
  why this port needs far fewer call sites than the reference's own dozens. `CallSiteProfile`/
  `ProfileResult` (`profile.hpp`) and `Evaluator::profileEnter`/`profileExit` (wrapped around every
  user module/function/function-literal call in `user_calls.cpp`) implement per-call-site
  self/cumulative timing with the recursion guard (`profileActive_`) and child-time propagation
  (`profileChildTime_`) that keep self-time slices disjoint and cumulative-time from ballooning past
  total wall time on a self-recursive call site.
- `include/openscad_cpp_evaluator/debug_repl.hpp`, `src/debug/debug_repl.cpp` — `DebugRepl`, a
  gdb-style REPL built entirely on the `DebugHooks` seam above (no special access to `Evaluator`
  internals): `break`/`delete`/`info breakpoints`/`list`/`run`/`quit`/`help` before running,
  `continue`/`step`/`next`/`finish`/`child`/`print`/`backtrace`/`list`/`break`/`delete`/`set`/`quit`/
  `help` while paused — a close, line-by-line port of the reference's own `_debug_repl.py`, not
  re-derived, since its step-into/step-over/step-out semantics already went through several rounds
  of real-world fixes there. Blocks synchronously on its own `std::istream&` from inside the hook
  itself (no worker thread) since the CLI's `evaluate()` call and the prompt are on the same thread.
  Its constructor takes `std::istream&`/`std::ostream&` (defaulted to `std::cin`/`std::cout` for
  real interactive use, stored as `in_`/`out_` member references) specifically so
  `tests/test_cli.cpp` can drive a whole `--debug` session with an `istringstream` of canned
  commands and assert against an `ostringstream` — no subprocess, no real terminal.
  `sourceLinesByOrigin_` (`mutable`, lazily populated via `linesFor()`) caches source lines per
  origin file, not just `sourcePath_` — a breakpoint/step landing inside a `use <file>`-injected
  function/module's own body is paused in a *different* file, and `listSource()` (the automatic
  display on a pause, and the explicit `list` command) must read *that* file's lines. Was a real
  bug (`listSource()` used to always read `sourcePath_`'s own lines regardless of where the
  debugger was actually paused) found during a fresh audit, and confirmed to be an identical bug in
  the Python reference's own `_debug_repl.py` — fixed in both places the same way; see
  `tests/test_cli.cpp`'s `CliDebugRepl.ListShowsSourceFromUseInjectedFileWhenPausedThere` and the
  reference's own `tests/test_cli.py`'s
  `test_list_shows_source_from_use_injected_file_when_paused_there`. Manually cross-checked byte-
  for-byte identical `--debug` transcripts between both CLIs on the same fixture afterward, same as
  every other debugger-behavior claim in this file.

**`child` (step-to-child), added after Phase 9**: neither this port's own `_debug_repl.py`-derived
REPL nor the Python reference's `_debug_repl.py` itself originally had this command — it turned out
to exist only one layer further upstream, in BelfrySCAD's own GUI debugger
(`src/belfryscad/window/debugger.py`'s `DebugSession`, "Step to Child" button/`⌃F11`), which
`_debug_repl.py`'s own module docstring already cites as the source its into/over/out semantics are
ported from, but `_debug_repl.py` had never picked up this one. Confirmed via the Python
reference's own `evaluator.py` first: `Evaluator._child_statement_positions`/
`_last_children_positions` (the evaluator-side plumbing `to_child`'s hit-test needs — "(origin,
line) for each top-level, non-declaration child of the currently-checked node") already existed
there, docstring-labeled for exactly this command, just never wired to a REPL command. Added to
both `_debug_repl.py` and this port the same way: pauses the first time control reaches one of the
paused call's own `{ ... }` children (wherever `children()`/`children(N)` forwards to them), or —
if the call never invokes `children()` at all — falls back to the same "call returned" depth-drop
safety net `finish`/step-out already uses, so it can never hang. This port's own equivalent plumbing
is `Evaluator::lastChildrenPositions()` (`evaluator.hpp`, computed by `checkDebug()`,
`debug_profile.cpp`, on every check — mirrors `_last_children_positions` being recomputed
unconditionally, not just when a debugger happens to be attached) and
`DebugRepl::attachEvaluator()` (`debug_repl.hpp`/`.cpp` — `DebugRepl` is constructed, and its
pre-run prompt run, *before* the `Evaluator` it'll be wired into exists, so this can't happen at
construction time the way the other hooks do; `cli_lib.cpp` calls it right after constructing the
`Evaluator`). Both ports needed the same non-obvious fix once actually tested end to end: the
snapshotted target positions must be run through the same origin-normalization
(`_resolve`/`resolveOrigin`, i.e. realpath) the hit-test's own `resolved` already goes through — a
raw, un-normalized origin (as `_last_children_positions` naturally stores it) can disagree with the
realpath'd form purely from a symlink (e.g. macOS's `/var` → `/private/var`) even for the
objectively same file, which silently broke the very first end-to-end test of this on both sides
before the fix. See `tests/test_cli.cpp`'s `CliDebugRepl.ChildStepsToChildrenCallForwardedStatement`/
`ChildFallsBackToCallReturnWhenChildrenNeverInvoked` and the reference's own `tests/test_cli.py`'s
`test_child_steps_to_children_call_forwarded_statement`/
`test_child_falls_back_to_call_return_when_children_never_invoked`.

**Ctrl+C-interrupts-a-running-eval, added right after `child`**: neither port had ANY SIGINT
handling before this — Ctrl+C during a running `evaluate()` just killed the process (C++'s
default `SIGINT` disposition) or raised an unhandled `KeyboardInterrupt` mid-AST-walk (Python's
own default), in both cases with no chance to inspect state. BelfrySCAD's own `DebugSession` has
the analogous "pause a running eval" feature already, but triggered by a GUI button (F5), not
Ctrl+C — its `_pause_requested`/`pause()` is the proven precedent this ports: a plain flag,
read-and-cleared inside the same hook, folded into the exact same `should_pause`/`shouldPause`
OR-chain breakpoints/steps already use (so the result behaves identically to hitting a
breakpoint — `print`/`backtrace`/`continue`/`step`/`child` all just work once paused this way).
This port's own piece: `DebugRepl::installInterruptHandler()` (`debug_repl.hpp`/`.cpp`) installs a
process-wide `std::signal(SIGINT, ...)` whose handler does nothing but
`pauseRequested_.store(true, ...)` on an `std::atomic<bool>` -- the async-signal-safe minimum,
since a signal handler can't safely do anything else (no I/O, no locks, no throwing) and can't
capture `this` either (a single "currently active `DebugRepl`" pointer bridges the free-function
handler back to the real instance; fine for this CLI's own single-`--debug`-session-per-process
usage, not something a hypothetical multi-instance embedder could rely on as-is).
`DebugRepl::requestPause()` is the same flag-setter, exposed directly and separately so
`tests/test_cli.cpp` can simulate "the user just pressed Ctrl+C" without a real OS signal (the
existing in-process istream/ostream test harness has no subprocess to deliver one to) — see
`CliDebugRepl.RequestPauseCausesNextDebugHookCallToPauseLikeABreakpoint`, which constructs a
`DebugRepl` directly and drives `debugHook()` by hand, isolated from `breakOnFirst_`/
`breakpoints_`/`stepHit` via a deliberately different origin, to prove specifically that
`requestPause()`'s own contribution to the OR-chain is what causes the pause. Manually verified
end to end with a *real* `SIGINT` (`kill -INT <pid>` against a running `--debug` session, both
this port's CLI and the Python reference's own) — both correctly print `"Interrupted at
<file>:<line>"` (a distinct message from `"Breakpoint hit at ..."`, so the user can tell an
unprompted interrupt apart from a breakpoint they set themselves) and the REPL keeps working
normally afterward. One accepted, documented quirk: a `SIGINT` that arrives while already blocked
on stdin at a prompt (not mid-`evaluate()`) still sets the flag, which then gets consumed on the
very next statement check once the user resumes, causing an immediate re-pause — harmless, not a
hang or crash, and not worth a more elaborate "only listen while genuinely running" state machine
for.

**Arrow-key command history in the debug REPL, added after Ctrl+C**: neither port's `DebugRepl`
had any line-editing before this — `std::getline`/`input()` on a raw terminal means the up/down
arrow keys just insert their own ANSI escape bytes into the line instead of recalling a previous
command. The Python reference's fix is a one-liner: `import readline` at the top of
`_debug_repl.py` hooks stdlib `input()` into GNU readline (or libedit, what Python's own `readline`
module actually links against on macOS) for arrow-key history/editing for the rest of the process,
wrapped in `try`/`except ImportError` since the module doesn't exist on Windows. This port has no
stdlib equivalent, so it vendors `yhirose/cpp-linenoise` (`linenoise.hpp`, header-only, BSD-2-
Clause, fetched via `CMakeLists.txt`'s existing `FetchContent` pattern) — a C++ port of
`antirez/linenoise` with *native* Windows console support (no ANSI-emulation layer needed, unlike
GNU readline's own Windows story), matching this project's three-platform CI matrix. Its own
`CMakeLists.txt` already guards its test/example targets behind
`CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR`, so `FetchContent_MakeAvailable` here only
exposes its `linenoise` INTERFACE target, no override needed (unlike Manifold's `MANIFOLD_TEST`).
`DebugRepl::readCommandLine()` (`debug_repl.cpp`) is the one seam both `runPrompt()`/`interact()`
now share: when `enableLineEditing()` was called, it uses `linenoise::Readline()` (note: returns
`true` on *quit* — Ctrl-C/Ctrl-D/EOF — inverted from `std::getline`'s own "true means got a line"
convention, so `readCommandLine()` flips it right there rather than leaking that surprise to
callers) plus `linenoise::AddHistory()` for non-empty lines; otherwise it falls back to the
existing `out_`/`std::getline(in_, ...)` path unchanged. `enableLineEditing()` is opt-in, called
only by `cli_lib.cpp` and only when `&in == &std::cin && &out == &std::cout` — linenoise reads/
writes the real process stdin/stdout file descriptors directly, not the injected `in_`/`out_`
themselves, so it would silently do nothing useful (or worse, fight over the real terminal while a
test expects a scripted istringstream) if ever turned on for `tests/test_cli.cpp`'s injected-stream
harness; that harness is untouched, still exercising the plain `getline` path exclusively. Verified
with a real interactive session, not just "it compiles": since neither port's own in-process test
harness can simulate real keystrokes/arrow-key bytes hitting an actual raw terminal, both were
checked end to end with a Python `pty.openpty()`-driven harness (writes raw bytes to a real pty
master/slave pair, not a piped file) sending `print width`, an up-arrow (`\x1b[A`), and Enter,
confirming the recalled line actually re-submits (`$1 = 10` then `$2 = 10` on the Python side,
matching `print width` re-echoed on this port's side before Enter). One real pitfall the
verification harness itself hit, worth remembering for any future terminal-facing test: `pty.
openpty()` leaves the pty's window size zeroed, which sends linenoise's own `get_columns()` down
its `ioctl(TIOCGWINSZ)`-failed fallback path (querying the terminal with a cursor-position escape
sequence and blocking on the response) — a real terminal always reports a nonzero size so never
takes this path, but the synthetic pty hung indefinitely until the harness explicitly set a window
size via `TIOCSWINSZ`. Not a bug in this port or in the vendored library, purely an artifact of
under-specifying a fake terminal.

**`--profile FILENAME`, added after arrow-key history**: `Evaluator`'s `profiling`/`profileResult`
instrumentation (Phase 9) had no CLI surface at all before this — neither port's CLI ever
constructed `Evaluator` with profiling on, nor printed anything from the result. `cli_lib.cpp` now
parses `--profile FILENAME` the same space-separated way as `-o`/`--format` (not `--profile=X` --
this hand-rolled parser doesn't support `=`-embedded values for any flag, so adding one just for
this flag would be inconsistent with every other flag here; Python's `argparse` accepts both forms
for free, a harmless cross-CLI syntax asymmetry that falls out of each side's own pre-existing
parser, not a deliberate design choice). Passing `--profile` sets `Evaluator`'s `profiling` ctor
argument to `true` and, once `evaluate()` returns, writes a plain-text report to `FILENAME` via
`formatProfileReport()` (a local helper in `cli_lib.cpp`'s anonymous namespace) — a summary
(`resolveTime`/`generateTime`/`totalTime`/`unattributedTime`) followed by one row per call site,
sorted by `selfTime` descending with a deterministic tie-break (`callOrigin`, then `callLine`, then
`name` — `ProfileResult::callSites`' own storage order isn't self-time order, so this needs an
explicit sort). Ported identically, same column layout and tie-break rule, to the Python
reference's own `_format_profile_report()` in `cli.py`, so a report generated by either CLI on the
same script has the same shape (the actual timing numbers naturally differ run to run — real
wall-clock measurement, not something either port tries to make deterministic). Opening the output
path for writing can fail (bad directory, permissions); this returns exit code 1 with an
`error: ...` message on `err`, matching every other file-write failure this CLI already handles
(mesh export's own `ValueError`/`ImportError` catch).

**Sort/filter/CSV options for `--profile`, added right after**: the original `--profile` always
sorted by self time and always emitted plain text — no way to sort by cumulative time or call
count, no way to cut a large (Anklet.scad's own real-world script produces 800+ call-site rows)
report down to just the rows that matter, and no machine-readable output for further processing.
`--profile-sort {self,cumulative,calls,name}` (default `self`, matching the original behavior
exactly) and `--profile-min-self SECONDS`/`--profile-min-calls N` (both default `0`, so omitting
them reproduces the original unfiltered behavior) are threaded through a new `ProfileOptions`
struct; `formatProfileReport()` split into `selectAndSortCallSites()` (filter, then sort by the
chosen key — every non-`name` order keeps the original tie-break rule) and two renderers,
`renderProfileReportText()` (the original layout, unchanged) and `renderProfileReportCsv()` (new;
`--profile-format {text,csv}`, default `text`). CSV's summary lives in `#`-prefixed comment lines
ahead of the real header/data rows (skippable via `pandas.read_csv(..., comment="#")` or a plain
`grep -v '^#'`) since it isn't itself tabular data; the header/data rows are properly RFC-4180
quoted (`csvField()`) even though no real OpenSCAD identifier or BOSL2 library path is likely to
ever need it. Invalid `--profile-sort`/`--profile-format` values are rejected with exit code 1 and
an `error: ...` message *before* evaluation ever starts (unlike `--format`'s own pre-existing
looser handling, which silently falls through to 3MF for an unrecognized value — a latent quirk
this change didn't touch, since fixing it wasn't in scope). Ported identically (same option names,
same defaults, same CSV column names, same comment-line convention) to the Python reference's own
`_select_and_sort_call_sites()`/`_render_profile_report_text()`/`_render_profile_report_csv()` in
`cli.py` — its CSV writer uses stdlib `csv.writer` (gets RFC-4180 quoting for free, no hand-rolled
equivalent of `csvField()` needed there) and its `--profile-sort`/`--profile-format` validation is
`argparse`'s own `choices=` mechanism (exit code 2, not 1 — already the established precedent for
`--format`'s own `choices=` validation, not a new inconsistency this change introduces). Manually
cross-checked against Anklet.scad (the real-world BOSL2 benchmark script — see this repo's own
perf-tracking memory): `--profile-format csv --profile-sort cumulative --profile-min-calls 100`
cuts an 873-line unfiltered report down to 107 lines of just the call sites that actually matter.

**Stop/Restart/`info variables|modules|functions`/blank-line-repeat, added right after**: a
meaningfully bigger debug-REPL change than any prior one this phase — the first to touch
`runCli()`'s/`cli.main()`'s own control flow rather than just `DebugRepl` internals. Before this,
the CLI ran `evaluate()` exactly once per process; "quit" was the only way to abort, and it always
exited the whole CLI (exit 1, no export). Confirmed with the user up front (a real design decision,
not an obvious one): **`stop`** aborts the current evaluation but — unlike `quit` — returns to the
*pre-run* prompt instead of exiting, mirroring gdb's `kill` vs `quit` distinction; **`restart`**
(while paused) aborts and immediately re-runs from the top with no intervening prompt, and is *also*
accepted at the pre-run prompt itself (behaving exactly like `run` there) so a user who just typed
`stop` can reflexively type `restart` again without hitting "Undefined command". `runCli()` is now a
loop (`for (;;) { ... }`) around one `Evaluator`+`EvalContext`+`evaluate()` attempt per iteration —
without `--debug` this loop still runs exactly once (every `repl`-related branch is `if (debug)`-
guarded), so it's the identical single-pass behavior as before, not a new code path for the common
case. `PostRunAction` (`debug_hooks.hpp`: `None`/`Stopped`/`Restart`/`Quit`) is how `DebugRepl`
tells `runCli()` *why* `evaluate()` unwound: all three commands (plus `quit`) raise the exact same
`EvalError(kDebuggingStoppedMessage)` `checkDebug()` already threw for plain `quit` — a new shared
constant (`kDebuggingStoppedMessage`, `debug_hooks.hpp`) rather than a re-typed string literal,
specifically because `runCli()`'s catch block must distinguish "the debugger itself asked to abort"
from a genuine script error by comparing `e.what()` against it. This mattered concretely: `errorBreak()`
discards its own `interact()`'s return value entirely (evaluation aborts regardless, since the
*real* error is what's about to throw), so if a user typed `stop` while inspecting a genuine
`assert()` failure, `DebugRepl`'s own `postRunAction_` member would still get set to `Stopped` as a
side effect — checking only the exception's *message* (not the mutated member alone) means a real
error's own text never matches the sentinel, so it can never be misreported as a clean "Evaluation
stopped." Verified this exact scenario deliberately, not just assumed safe by inspection.
`DebugRepl::prepareForRun()` resets exactly what a fresh run needs (`breakOnFirst_`/`stepCmd_`/
`stepToChildTargets_`/`pendingMods_`) — breakpoints, print-counter, and declared-function/module
names all carry over, matching gdb's own `run`-after-`kill` behavior.

`info variables`/`info modules`/`info functions` extend the existing `info breakpoints` dispatch.
`info variables` is paused-only (reuses the exact `visibleVars` map `print` already reads — zero
new plumbing) and reports "No variables to show before \"run\"." at the pre-run prompt rather than
silently doing nothing. `info functions`/`info modules` are static (available in both prompts):
`collectDeclaredLines()` (`cli_lib.cpp`) scans the fully use-resolved top-level node list
(`ResolvedUseScopes::processedNodes`, already available in `runCli()`) for `FunctionDeclaration`/
`ModuleDeclaration` nodes directly — **deliberately not** a `Scope`-enumeration API added to the
`openscad_cpp_parser` submodule (the first idea considered): the CLI already owns the exact node
list it needs, so reaching into a third repository for read access it doesn't actually need would
have been the wrong lazy call, not the right one, once the actual data dependency was traced through.
Only *top-level* declarations are listed (matching what's realistically ever declared — nested
module/function declarations inside another module's body are legal OpenSCAD but vanishingly rare
in real scripts, including BOSL2) — `DebugRepl::setDeclaredNames()` receives already-sorted
`DeclInfo{name, params, origin, line}` structs (`debug_repl.hpp`) computed once by `cli_lib.cpp`
(which has direct AST access), keeping `DebugRepl` itself fully decoupled from parser types beyond
this one struct.

Blank-Enter-repeats-last-command (`step`/`next`/`child`/`restart`/`continue`/`finish`/`list`, plus
`restart`/`list` specifically at the pre-run prompt too) mirrors gdb's own convention exactly.
`lastRepeatableCmd_`/`lastRepeatableArg_` are set at each relevant dispatch branch (not looked up
via a separate command-name set, so alias handling — `c`/`s`/`n`/`fin`/`sc`/`r`/`l` — falls out of
each branch's own existing alias check rather than needing a second, easy-to-drift-out-of-sync
enumeration) and persist across the whole debug session (not reset per pause, matching gdb's own
single persistent "last command" register) — a blank line before any repeatable command has ever
been issued is an unchanged no-op, exactly like before this feature existed.

Manually verified every one of these end to end (not just via the test suite): a script with a
recursive function, a module using `children()`, and a breakpoint mid-script — `info functions`/
`info modules` pre-run, `break`+`run`+`info variables` while paused, `stop` (prints "Evaluation
stopped.", back to the pre-run prompt, `info functions` still works there), `restart` (same
breakpoint hit again, proving a genuine fresh run), `continue` to completion; separately, `next`
followed by two blank lines advancing one statement each; separately, `exit` behaving identically to
`quit` both before and during a run. Same exact script, same exact command sequence, run against
both this port's CLI and the Python reference's `cli.py` side by side — outputs matched. Ported
identically (same command names/aliases, same `PostRunAction`-equivalent string values `"stopped"`/
`"restart"`/`"quit"`, same `DEBUGGING_STOPPED_MESSAGE` shared constant in `evaluator.py`, same
`_collect_declarations()` scan of the use-resolved node list) to the Python reference — see that
repo's own `CLAUDE.md` for its side of the writeup.

**`list <name>`, added right after**: the user's own follow-up question ("Can you do a `list
funcname`?") surfaced a real gap — `listSource()` only ever accepted a line number, silently
falling back to the current/start line for anything else (including a function name — not an
error, just quietly wrong). Fixed with a `[line|name]` argument: an unparsable-as-int `arg` is now
looked up by name in `declaredFunctions_`/`declaredModules_` (the same `DeclInfo` data `info
functions`/`info modules` already has) and jumps to *that declaration's own* file:line — which may
be a completely different file than wherever the debugger happens to be paused right now (e.g. a
`use <file>`-injected declaration), so `listOrigin` is set from `decl->origin`, not the caller's own
`origin` parameter. The one real design question, flagged by the user up front: OpenSCAD's function
and module namespaces are genuinely separate (`function foo(x)=x;` and `module foo(){}` can
coexist), so an unqualified `list foo` must handle real ambiguity, not just pick one arbitrarily.
Solved with `function:name`/`module:name` qualifiers — reusing this REPL's own existing
`[file:]line` colon convention (`break`/`delete` already parse a `prefix:rest` this exact way) rather
than inventing a new syntax — and an explicit "Both a function and a module are named ..." error
(listing nothing) when `list foo` is ambiguous and unqualified. No `"->"` marker is drawn for a
name-based jump (`currentLine` is cleared) since it's not the paused line. An unrecognized, non-
numeric `arg` (name matches neither namespace) now prints `No symbol "..." in current context.`
instead of the old silent current/start-line fallback — a small, deliberate behavior change on an
edge case with no prior test depending on its output. Manually verified all five cases (unambiguous
name, ambiguous name error, `function:`-qualified, `module:`-qualified, unknown name) plus that this
still works identically while paused (jumping to a declaration in a completely different location
than the current pause point). Ported identically (same qualifier syntax, same error messages,
`DeclInfo` as a `@dataclass` in `_debug_repl.py`) to the Python reference — see that repo's own
`CLAUDE.md` for its side of the writeup.
- `examples/minimal_debugger.cpp` — a self-checking, runnable demonstration of the `DebugHookFn`
  seam alone (trace every statement, stop at a chosen line, override a variable via the hook's
  returned `mods`), a close port of the reference's own `examples/minimal_debugger.py`.
  `examples/manifold_cache_reuse.cpp` similarly ports `examples/manifold_cache_reuse.py`: two
  `evaluate()` calls sharing one `ManifoldCache`, `minkowski()` of two dense spheres wrapped in a
  `translate()` whose own offset is the only thing that changes between them, asserting the second
  (cache-warm) call is faster — measured ~60x on this machine, since the whole expensive `minkowski`
  subtree is served from cache untouched. Both built by default (`BUILD_EXAMPLES` CMake option) and
  registered as plain `add_test(COMMAND <binary>)` `ctest` cases (self-checking via `assert()`/
  nonzero exit, no gtest wrapper needed) — `build/examples/minimal_debugger`,
  `build/examples/manifold_cache_reuse`.
- `tools/cli/cli_lib.hpp`, `tools/cli/cli_lib.cpp` — `runCli(args, in, out, err)`, the CLI's actual
  argument-parsing/evaluate/export/`--debug`-wiring logic, extracted out of `main()` into an
  in-process testable function (injectable streams, `args` excludes argv[0]) so
  `tests/test_cli.cpp` can call it directly — mirrors the reference's own `cli.main(argv)` shape
  (a plain function pytest calls directly with `capsys`/monkeypatched `input()`, not a
  subprocess-spawning test). Built as its own small static lib (`tools/cli/CMakeLists.txt`'s
  `oscad_cli_lib` target) specifically so the test binary can link it without pulling in `main()`
  itself. `openscad-cpp-evaluator <file.scad> -o <file.{stl,obj,off,3mf}> [--format ...]
  [--debug]`, format inferred from the output extension (or `--format`) like the Python reference's
  own CLI. `--debug` constructs a `DebugRepl` (above) over the same `in`/`out` streams `runCli`
  itself was given, runs its pre-run prompt, and (if the user didn't quit before `run`) wires its
  three methods into `Evaluator`'s `DebugHooks`. Uses `Evaluator::evaluate()` (not a direct
  `resolveTree()`+`generateTree()` call, a fix made alongside Phase 9 — the direct-call form the
  CLI used through Phase 8 skipped `evaluate()`'s own top-level `!`/show_only filter) so
  profiling/debugging's own bookkeeping resets happen at the right point too.
- `tools/cli/main.cpp` — a 3-line wrapper: builds `args` from `argv`, calls `runCli(args)` with the
  real `std::cin`/`std::cout`/`std::cerr`, returns its exit code.

## Curve discretization: `$fn`/`$fe`/`$fa`/`$fs` (`Discretizer`, segments.hpp)

A port of upstream's `CurveDiscretizer` (src/core/CurveDiscretizer.cc): circle/arc segment counts,
`linear_extrude` slice counts (helix, conical helix, diagonal) and outline splitting. Every count was
checked against the 2026.02.01 binary (`--enable=discretization-by-error`), including volumes, since
the side-quad diagonal choice changes a twisted solid without changing its triangle count.

- **`$fe`** (max radial error): `n = pi/acos(1 - fe/r)`, 5 once `fe/r >= 0.1909830056`, capped at the
  `$fa`/`$fs`=0.01 count; replaces `$fa`/`$fs` entirely; arcs scale the UNceiled n. Upstream gates it
  behind `--enable=discretization-by-error`; here it is always on (`supported_feature
  ("discretization-by-error")`). Not predefined in the root ctx, as upstream: a bare read warns.
- **Bugs this fixed**, all pre-existing and all silent:
  - `linear_extrude(twist=)` without `slices` was ONE slice: 180 degrees collapsed to a straight prism.
  - `slices=N` gave N+1 slices (Manifold's `nDivisions` is the copies between the ends).
  - Twisted and non-uniformly-scaled extrusions never split their outline edges.
  - Partial `rotate_extrude(angle=)` packed the full circle's count into the arc (Manifold's
    `Revolve` takes the count for the arc it is given).
  - Text curves used `$fn` at radius 0, halved, instead of `circular(size)/8 + 1`.
  - A fractional `$fn` truncated instead of rounding up.
- **Twisted/non-uniform extrusions are built by hand** (`extrudeTwisted`, extrude.cpp), not by
  `Manifold::Extrude`: their side quads are not planar and upstream splits each along its SHORTER
  diagonal (`sgn_vdiff`, ties broken by twist direction and hole-ness). `Manifold::Extrude` always picks
  the same diagonal: same triangle count, different volume (241 vs 254 for a 180-degree twist).
  Planar cases (no twist, uniform scale) and a top scaled to zero stay on `Manifold::Extrude`.
- **1-2 section arcs** (short `rotate_extrude` angles at coarse settings): `Revolve` substitutes its own
  default below 3, so these are an extrude warped round Z. The warp inverts the solid for a positive
  angle, hence the mirror-in-Y dance.
- `$fa`/`$fs` <= 0 clamp to 0.01 with a warning, as upstream does.
- Not ported: DXF import arcs don't read the discretizer.

## Cancel and the module recursion limit (#554)

- **`Evaluator::setCancelFlag(shared_ptr<atomic<bool>>)`** -- bound as `CancelSignal` /
  `Evaluator(cancel_signal=...)`. Once the flag is set, from any thread, evaluate() throws
  `EvalError("Render cancelled")` at its next check: the top of `checkDebug` (every statement
  stop calls it, hooks or not), `pollCancel()` every 1,024 VM
  instructions in `driveVm`, and each top-level node in `generateTreeImpl`. A single Manifold op
  already under way still finishes. Sticky, unlike `setFastContinueInterruptFlag`'s test-and-clear.
  A host's echo callback was the only way in before, so a script that printed nothing could not
  be stopped at all.
- **`kMaxModuleCallDepth = 16384`** nested user module calls, checked in `enterUserCall` against
  `moduleCallDepth_` -- "Recursion detected calling module 'm'", OpenSCAD's wording. Functions
  keep `kMaxVmCallStackDepth` (1e6). `module m() { m(); }` went from 4.2 s / 3.3 GB to stopping
  at once; OpenSCAD 2026.02.01 stops the same script near 14,000.

## Branch coverage of the C++ code (`tools/coverage.py`)

Not to be confused with `Evaluator(coverage=true)` below, which measures *scripts*. Configure a
build with `-DOSCAD_COVERAGE=ON` (Clang only), build `oscad_eval_tests`, run
`tools/coverage.py BUILD [PATH_PART...]`: it lists every branch outcome no test takes and exits 1
if there is one. The aim is 100%, which rests on `OSCAD_ALWAYS(x)`/`OSCAD_NEVER(x)`
(`always.hpp`), as SQLite's does on its `ALWAYS()`/`NEVER()`: a guard no caller can trip is
marked with its reason, is a constant in a coverage build, and an `assert` in a build without
`NDEBUG`. **A mark is a claim, and only the assertion build tests it**: after adding one, run the
suite in a build configured with `-DCMAKE_CXX_FLAGS_RELEASE=-O1`. Dead checks that guard nothing
are deleted, not marked, and an outcome that is merely hard to reach gets a test.

## Coverage

`Evaluator(coverage=true)` records which parts of a run's source actually executed and
fills `coverageResult`: `spans` (one per coverable node), `files` (one `CoverageFileSummary`
per origin, sorted: statements/branches/bodies/spans, each with a hit count and a percent;
`branches` counts Branch spans plus arm Statements, `percent` is over every span) and `total`
(the same over every file). `summarizeCoverage()` is public so an aggregated span list can be
re-summarised. Bindings: `Evaluator(coverage=True)` → `ev.coverage_result`, a dict
`{spans, files, total}` of plain dicts. The vocabulary is fixed in one place,
`coverage.hpp`/`coverage.cpp`, and used by both the recorder and the universe walk, so
"covered" and "uncovered" never disagree about what counts:

- **statement** — every node in a statement list (top level, module/if/for/let bodies,
  `render()` children). A modifier (`%`/`#`/`!`/`*`) is the statement; the call it wraps is
  not one of its own. The first statement of an if/else arm carries `arm=true`.
- **branch** — a ternary arm, a comprehension if/else arm, the right operand of `&&`/`||`.
- **body** — a function or module declaration, or a literal of either: was it ever entered?

Hits are recorded at deliberate points, once per execution: `Op::Cover` (emitted per
statement by `compileOneStatement` and at every arm, only when the Evaluator was built with
coverage — chunks are per-Evaluator), `enterUserCall` for bodies, and a used file's globals
(`expr_eval.cpp`, which never pass through a statement list). **Not** from `checkDebug`: the
debugger checkpoints an if-arm's first statement twice and the `if` itself never, so
piggybacking on it gave wrong counts. The hit table is indexed by the node's `(treeId, slot)`
numbering, so a hit is an array increment. Used-file globals are in the universe via
`usedFileGlobals_`; everything else comes from the processed node list with each node's own
`origin`, so includes and `use`d files report under their own paths. Let-bindings and plain
comprehension elements are not in the vocabulary; hits on them are simply not reported.

## OpenSCAD 2026.11 parity (from RC1)

- **Object format**: `echo()`/`str()` print `{ a : 1, b : [2] }` (OEP8, upstream #7200),
  `{ }` when empty, a non-identifier key quoted. Was `{ a = 1; b = [2]; }`. RC1 has **no**
  object-literal expression syntax; only the printing changed.
- **Object `==`** ignores key order (#7176).
- **`fragments(r|d)`** (#6890): circle()'s side count under the caller's `$fn`/`$fa`/`$fs`.
  Needs the call's context, so it is routed outside `evalBuiltinFunction`
  (`CallSite::isFragmentsBuiltin`; `callFunctionRef` for a reference), as `object()` is.
- **Inside-out closed meshes are flipped** (#7209), in `polyhedron()` and `import()`
  (`flipIfInsideOut`), with a warning so the bad winding is still reported. `render()`'s
  `volume` therefore no longer comes out negative for one.
- The r/d warning now says "Ignoring radius **argument**" (was "variable"), as RC1 does.

## `render()` in expression position

`render()` has two jobs, decided by where it is written:

```openscad
render() cube(1);                       // STATEMENT -- draws, as always
obj = render() { cube(1); };            // EXPRESSION -- measures, draws NOTHING
```

The expression form builds its children's geometry, measures it, extracts the
mesh, and **discards the geometry**. It is the only way OpenSCAD can inspect its
own geometry — volume, surface area, genus, bounding box, and the mesh itself.

```openscad
obj = render() difference() { cube(100); sphere(20); };
echo(obj.volume, obj.genus, obj.boundingbox);
polyhedron(obj);                        // straight back in
```

Keys — ordered, and the order is part of the API (`ValueObject` is an ordered
vector; `oscEqual` ignores key order, as OpenSCAD 2026.11 does (upstream #7176), but
iteration and `echo()` follow it):

| dim | keys |
|---|---|
| 3 | `_type`, `vertices`, `faces`, `volume`, `area`, `genus`, `boundingbox`, `dim`, `vnf` |
| 2 | `_type`, `vertices`, `paths`, `area`, `perimeter`, `boundingbox`, `dim` |
| 0 | the 3D key set, all zero, `boundingbox = undef` |

`_type` is always `"geom"`, so a script can tell a measurement from any other
object without probing for its keys. `supported_feature("render-expr")` is
**2** from the version that added it (1 before).

`vertices`/`faces` are VNF-shaped — `[x,y,z]` points, 0-based N-gon index lists,
**clockwise seen from outside** — so they feed `polyhedron()` and BOSL2 unchanged.
`vnf` is the `[vertices, faces]` 2-list BOSL2 functions actually take.
`polyhedron()` and `polygon()` also accept the object directly, and will accept
*any* object carrying the right keys, not just one `render()` produced.
`polyhedron()` additionally accepts the bare `[vertices, faces]` 2-list, so a
BOSL2 VNF goes straight in — all four of these are the same call:

```openscad
polyhedron(obj);                        // the object
polyhedron(obj.vnf);                    // the 2-list
polyhedron(obj.vertices, obj.faces);    // the halves
polyhedron(spheroid(d=30));             // any BOSL2 VNF
```

The 2-list form is only considered when `faces` was not given separately, so the
two-argument call can never be reinterpreted. The discriminator is BOSL2's own
`is_vnf` test — a VNF's second element is a list of *lists*, where a plain points
list has a point (bare numbers) there.

### Things that will bite

- **`render` is a reserved keyword.** It cannot be a variable, module, function,
  argument, or member name. Required: LALR(1) cannot otherwise tell `render(` in
  expression position from a function call, and bison's shift-over-reduce would
  silently turn every function call in an expression into a module instantiation.
- **`obj = render() cube(1);` does not parse.** A bare call's `child_statement`
  swallows the `;`, leaving the assignment unterminated. Use
  `render() { cube(1); }` or a form ending in `}`. Inherent to OpenSCAD's grammar.
- **`genus` is Manifold's, for the whole result.** A cube with a sealed internal
  cavity reports `-1`, not `0` — its boundary has two components. Correct, but
  surprising.
- **Nothing is drawn from any context** — top level, module body, function body,
  list comprehension, ternary. That is what preserves function purity, and why no
  context needs a special case.

### Implementation notes

`Evaluator::measureCsgSubtree` (`src/measure_geometry.cpp`) is the *only*
implementation of "CSG subtree → `object()`"; the VM calls it from `Op::PopBuiltinWrap`'s
`Kind::Measure` branch.

**`idToCallChain` is what a picker should actually walk.** `idToNode` names the
node that *produced* the geometry, and for anything a library builds that is a
node inside the library — a plain `cube(10)` maps into BOSL2's `builtins.scad`
the moment BOSL2 is included, because BOSL2 overrides the primitives with its
own modules. Pointing an editor at that span means pointing it at another file,
or (if the consumer forgets to check `origin`) splicing a library's byte offsets
into the user's buffer, which is how BelfrySCAD #450 appended a `translate()` to
the end of a 59-character script.

`idToCallChain` maps each `originalID` to its **whole call chain**, innermost
frame first. Deliberately unfiltered: a single `cuboid()` is 24 frames, most of
them BOSL2's own `attachable`/`_attach_transform` layers, and someone debugging
the library wants to step into exactly those. Which frames are reachable depends
on what the front end has open, which the evaluator has no business guessing —
so it records all of them and a consumer picks its level (BelfrySCAD defaults to
the last frame in the running script).

It is stored as a **cactus stack**, not a list per node. Chains nest, so the
distinct chains over a run form a tree: `callChains_` holds `{site, parent,
isModule}` and a `CSGNode` holds one `uint32` into it. Memory tracks distinct
call *paths* — tens on a real model; Dalek's 139 bodies share 13 innermost sites
— rather than CSG nodes, and nothing allocates per node. That is what makes this
affordable where "the full frame list a TRACE would need" (`csg_node.hpp`) was
not.

`isModule` separates a module frame, which has geometry behind it, from a
function frame like `_find_anchor`, which does not: both are worth showing, only
the former is worth dragging.

A cache hit restamps to the chain reaching the geometry *now*, not the one that
first produced it: a module called twice genuinely is two call chains.

**A 2D shape is picked by `ColoredBody::sectionId`.** A `CrossSection` is contours
with no run IDs, so a top-level 2D shape had no `idToNode` entry at all: its preview
slab got fresh IDs from `Manifold::Extrude` in `toRenderableBodies`, after the table
was built, and a click on it mapped to no source (it blocked BelfrySCAD's extrude
gizmo, which exists to act on exactly those). Now the generate loop calls
`tagSections` after every builtin's `GenerateFn`: any 2D body without an ID gets one
reserved from Manifold's counter, attributed to that node. A transform keeps the ID
it was given (it edits the body in place), so a 2D shape stays its primitive, as a
solid's runs do; an op that builds a *new* section -- a 2D `union()`, `offset()`,
`hull()` -- claims it, so the whole union is one pick. `restampCachedIds` restamps it
by the solid rule (across renders, to the reused node), `recordRunColors` records its
colour, and `toRenderableBodies` rebuilds the slab from a `MeshGL` whose one run
carries it. Tested in `tests/test_python_bindings.py` (`_picked_text`).

No stored script path is needed to tell the user's file from a library:
`callStack_.front()` is by construction the call made from top level.

Exposed to Python as `node.call_sites` (innermost-first `_CallFrame`s, each a
`_Position` plus `is_module`), with `node.call_site` as the innermost.

`Evaluator::measuring_` is set for the whole generate. It suppresses `checkDebug`, which
would otherwise inject stops at the paused statement's own `callStack_` depth, and, with no
cache (`measuring()`), what exists solely to describe *drawn* geometry —
`idToNode`/`idToColor`/`idToCallChain` in `tagGenerated`, `tagDisplayOnly` and `tagSections`,
and the colours of a merge. The **geometry cache stays on**: `cacheKey` is content-addressed,
so an entry a measurement stores is genuinely reusable by the real render. Such an entry must
be as complete as a drawn one (attribution, colours, 2D ids), so with a cache all of that is
recorded, but in tables `measureCsgSubtree` swaps in and throws away: the drawing's own are
cleared once per pass, so a leak is permanent and surfaces later as wrong click-to-source.

Two details in the mesh conversion are load-bearing and silent when wrong: the
winding is **reversed** on the way out (Manifold's `triVerts` is CCW), and
vertices are welded by exact position (Manifold splits property-vertices, so
without the weld the round-tripped `polyhedron()` is an *open* mesh). A reversed
mesh still builds — `Status() == NoError` — but comes back with **negative
volume**, so tests assert a positive volume and must never use `abs()`.

On the VM side, `Kind::Measure` captures `(name, slot)` for every visible local
at compile time and republishes them into the children's `EvalContext` at Push.
A compiled function keeps its parameters in frame slots, which no `EvalContext`
can see, and the children are statement opcodes that resolve names through the
context — without this, `function f(w) = render() { cube(w); }.volume;` finds no
`w` and silently measures nothing.

## `render_module()`

`render_module("name", args...)` runs the user module `name` with the remaining
arguments and returns what `render() { name(args...); }` would, without drawing
anything. It exists because `render() { ... }` in an expression is new syntax that
OpenSCAD cannot parse, so a library that must also load there could never contain
it. This is an ordinary function call, which OpenSCAD parses, and a
`supported_feature("render-module")` guard keeps OpenSCAD from ever running it
(BelfrySCAD #1188; checked on 2026.11-RC1, silent).

- **A module value** works in place of the name (BelfrySCAD #1190, feature level 2):
  `render_module(lib.mod.plate, 5)`, a `module_ref()` or a module literal, which
  runs with the variables it captured and is `<module literal>` in a trace. This is
  how an imported library's module is measured; a dotted string, `"lib.plate"`,
  is not a name and is refused.
- **Same measurement:** `evalRenderModule` (`measure_geometry.cpp`) builds the
  subtree with a module call where the literal child block would be, and ends in
  the same `measureCsgSubtree`.
- **Lookup:** the module is looked up from the call site's scope, as `name();`
  written there would be. In the VM the compiled frame's runtime context does not
  carry the call's block scope, so the call site records the compiler's own
  (`CallSite::moduleLookupScope`, the scope `Op::CallModule` resolves against).
  Without it, a module declared inside the calling module was not found by the VM.
- **Binding:** `bindValueArgs` is `bindArgs` over values already evaluated, kept
  in call order with their names, so a positional argument after a named one takes
  the next unbound parameter as in a real call, and an undeclared one warns the
  same way. `$` arguments reach the module's dynamic scope.
- **Running the body:** `runUserModuleBody` runs the module's compiled body after
  binding. The module gets no children (`$children` is 0); a wrapper module covers that.
- **Dispatch:** `CallSite::isRenderModuleBuiltin` in `Op::CallFn`.
- **Refused, with a warning, returning `undef`:** a first argument that is not a
  string or module value (or is named), no user module of that name (built-in modules are not
  supported yet), or a call outside a resolve pass.
- Tests in `tests/test_render_module.cpp`.

## `function NAME` and `function_ref()`

`function cos` (syntax, BelfrySCAD-only) and `function_ref("cos")` (a plain
call, portable) make the same value. The syntax form is the parser's
`FunctionReference` node; like a literal it is only ever the whole of an
expression, so `(function cos) == c` needs its parentheses. The compiler
resolves it once, at compile time, to a `PushConst` (an unknown name warns
`Ignoring unknown function`). Both forms go through
`functionReference()` (`function_builtins.hpp`). A reference to a function or
module declared **in a module** keeps that module's variables, as a literal
written there does, wherever it is called: `Evaluator::bindReference` sets its
`capturedLet`, at `Op::BindReference` for the syntax forms.

`function_ref("name")` returns the function `name` as a function value: a user
function found from the call site's scope as a call there would find it (so a
user function shadows a same-named builtin), else a builtin. BelfrySCAD #1190.
It is a plain function call, so a library that must also load in OpenSCAD can
guard it: `!is_undef($_SUPPORTED_FEATURE) && supported_feature("function-ref") ?
function_ref("cos") : function(x) cos(x)` is silent in OpenSCAD 2026.11-RC1.

- **Representation:** a `Closure` whose `node` is null and whose `decl` (user)
  or `builtin` (name) is set. `is_function()` is true; `str()` prints
  `function NAME`; two references are equal when they name the same function.
- **Calling one:** every closure call path checks `node` first and sends a
  reference to `Evaluator::callFunctionRef` with the arguments in call order,
  names kept: the VM's `CallDynamic` and `CallDynamicTail`. A user function binds through `bindValueArgs` and runs
  through `evalUserFunctionFromBound`; a builtin through `evalBuiltinFunction`,
  with `object`, `render_module`, `fragments` and `function_ref` dispatched as
  their direct calls are.
- **Not referable:** `import`, which is special-cased on the call's AST. And
  `levelset()` rejects a reference as its field, since it reads the literal's
  parameter list; wrap it in a literal.
- **VM:** shares `render_module()`'s call-site flag and lookup scope
  (`CallSite::isRenderModuleBuiltin`, `moduleLookupScope`), for the same reason.
- `supported_feature("function-ref")` is 1. Tests: `tests/test_function_ref.cpp`.

## Modules as values: `module NAME`, `module_ref()`, `module(...) { ... }`

`m = module box;` (syntax) and `m = module_ref("box");` (a plain call, so it
parses in OpenSCAD) make a reference to a module, user or builtin, found from
where it is written as a call there would find it. `m = module(s) { cube(s);
children(); };` is a module literal. BelfrySCAD #1190.
`supported_feature("module-ref")` is 1. Tests: `tests/test_module_ref.cpp`.

- **Parser:** `ModuleReference` (a name) and `ModuleLiteral`, which owns an
  ordinary **nameless `ModuleDeclaration`** so calling one is calling a module.
  Never hoisted (it sits in an expression). Both are only ever the whole of an
  expression, like their function counterparts; the literal's body must be
  braced, as `render()`'s must.
- **Representation:** a `Closure` with `moduleDecl` (a user module, or the
  literal's declaration) or `builtinModule` set, and `isModule()` true. A
  literal also sets `moduleLiteral` (for `str()`, which prints its source) and
  captures `capturedLet`/`scope` exactly as a function literal does.
  `is_function()` is false for one, `is_module()` true; `str()` prints
  `module NAME`. `children` is not referable (it means nothing outside the
  module whose children it forwards).
- **Calling one:** a module call whose name is **neither a user module nor a
  builtin** compiles to `Op::CallModuleValue`, which looks the name up as a
  variable. Modules always win, so this reaches only calls that used to be
  `Ignoring unknown module`, and no script that ran before changes. A user
  module or literal then runs as `Op::CallModule` does, pushing a VM frame (so
  **recursion through a module value is as deep as through a named one**), a
  literal's `capturedLet` passed down to `callCtxFor`. A builtin runs under its own
  name: `callName(node)` pushes an override for that call node, and the
  resolvers that switch on the name (`computeTransformParams`, `resolve2d`,
  `resolveCsg`, `resolveCallArgs`) read `ev.callName(node)`, never
  `node.name`. A literal's call-stack frame takes the name it was called
  through, so traces read `call of 'm()'` and `parent_module(0)` is `"m"`.
  (`callBuiltinModuleValue`); an unknown name warns `Ignoring unknown module`.
  `RecursesAsDeepAsANamedModuleOnTheVm` guards the depth.
- **Compiled code:** `module NAME` compiles
  to a `PushConst`. A literal compiles to `Op::MakeModuleClosure`: its trail
  is a child of the defining `ctx.let_` (where module bodies keep their
  variables) plus **every local the compiler can see there**, the frame's
  slots and each enclosing level's (`CompileScope::flatten`, as `render()`'s
  Measure does), since a function keeps its parameters and lets in slots no
  EvalContext can see. Over-capturing is harmless: all are in lexical scope.
  A function literal around it captures the same of the levels outside itself
  (`bubbleEscapingCaptures`), since their frames may be gone when it runs.
  The literal's own body compiles as any module body does when it is called.
  `CapturesSlotLocalsOnTheVm` fails without the slot capture.
- **Calling one as a function** (`m(1)` in an expression) warns `A module
  cannot be called as a function` and gives undef (`callFunctionRef`).
- **Caching:** a user module or literal splices its geometry into the caller,
  so ManifoldCache keys the builtin nodes it builds, never the module value.
  `EachLiteralDrawsItsOwnBody` guards it.

## Libraries as objects: `lib = import("lib.scad")`, and `self`

`b = import("BOSL2/std.scad");` is `object(_type="lib", val=..., fn=..., mod=...)`:
the library's variables, function references and module references, so
BOSL2's 226 names that are both a function and a module never collide.
`b.cuboid(10);` and `b.cyl(h=1, r=1)` pick the namespace by position.
BelfrySCAD #1190. `supported_feature("import-library")` and
`supported_feature("self")` are 1. Tests: `tests/test_import_library.cpp`
(`ImportLibrary`, `LibraryShortcuts`, `Self`); the parser's
`MemberModularCall` tests cover the syntax.

- **Parser:** a statement `NAME ("." NAME)+ "(" args ")" child_statement` is a
  `ModularCall` whose `receiver` is the dotted chain as Identifier/PrimaryMember
  nodes and whose `name` is the member key. Names only (`f().g();` does not
  parse). **Anything that reads `ModularCall::name` as a module name must
  check `receiver` first**: `isSeparatingChildrenCall`,
  `childStatementPositions`, coverage and the parse-warning walker do.
- **Loading:** `import()` of a `.scad` (`Evaluator::importLibrary`) loads the
  file **during the run** with `getProgramFromFile` (the shared parse cache)
  and `resolveLibraryScopes`, which runs `resolveUseGraph` for it into the
  **run's own ScopeTable** (`scopeTable_`), so the library's bodies resolve
  names in their own file. No pre-pass: the table is writable and nothing
  looks a library node's scope up before the import runs. A path not found
  beside the script is looked up as `use` finds one (`findLibraryFile`).
  `importedLibraries_` owns the parses and scopes, `libraryGlobals_` lists
  them (a deque: an initializer can import while `fileGlobal` holds a
  reference), both cleared with `usedFileCtx_` at the next run's start.
  **The shared parse is used only when none of its nodes is scoped yet** in
  this run's table: when the main program includes the same file, or is this
  file, those are the very same nodes, and scoping them again moved main's
  own code into the library (and left table slots pointing at scopes freed
  with the next run). Such a library is parsed again, owned
  (`ImportedLibrary::owned`), so importing the main file gives a copy of it.
  Files the library `use`s that this run has already loaded are shared, not
  re-parsed (`resolveUseGraph`'s `preloaded`), so their globals are one value.
  A path already loaded this run by `use` or an import
  (`UsedFileGlobals::path`) is not loaded again, so globals are evaluated once
  by `fileGlobal` and two imports are equal.
- **Exports:** `UsedFileGlobals::own`, the file's top level after includes,
  never what it `use`s; `$`-names never, `_`-names only with `privates=true`.
  Duplicates keep their first place and last definition.
- **`$`-variables:** a `$`-name the caller never set, read by an imported
  library's own code, falls back to the library's top-level value
  (`libraryDollarDefault`, from `Op::LoadDyn` and `evalIdentifier`): BOSL2
  asserts on `$tags_shown` otherwise. The library is the root of `ctx.scope`,
  checked against `libraryRoots_` (the files import() was called on, however
  they were loaded): not files a library merely `use`s. The caller's value
  always wins.
- **Shortcuts:** `applyMemberAccess(obj, key, MemberUse)`. `Value` (a plain
  read, `Op::Member` b=0): own key, then `val`. `Function` (`Op::Member` b=1,
  emitted for the callee of `obj.f(...)`): a function at the own key, then
  `fn`, then a function in `val`, else the own value so calling a module as a
  function still says so. `Module` (`Op::CallModuleValue` b=1, the receiver
  compiled into the module chunk and left on the stack, so a parameter or loop
  variable works): the same through `mod`. Structural, not keyed on `_type`.
  `obj["k"]` is `Op::Index`, untouched. A call that misses names the dotted
  member (`site.calleeName` is the member's source text). A plain read warns
  `Ignoring unknown variable "L.NOPE"` only on an object with sections, or
  from a section (`L.val.NOPE`, `Op::Member` b=2); `c` names the member.
  Plain objects stay silent, as before.
- **`self`:** `bindSelf`, applied to whatever `applyMemberAccess` returns. An
  unbound function or module **literal** whose body mentions `self`
  (`mentionsName`, the parse-warning walker, cached per node in `usesSelf_`)
  comes back as a copy with `Closure::self` set and a child level of its
  `capturedLet` binding `self` to the object read from. The body reads it as
  any free name; a parameter or local named `self` shadows it; a literal made
  inside the method captures it lexically, and is **not** rebound when read
  off another object: the level `bindSelf` opens is flagged
  (`TrailView::bindsSelf`), and a closure is "made inside a method" when a
  parent view of its captured trail carries the flag -- a walk of its lexical
  nesting. A name lookup for `self` there was quadratic: it steps past every
  other live binding. `object()` copies the
  raw stored literal, so a copy rebinds; a bound method is never rebound.
  `Closure::operator==` compares `self` by pointer. Named declarations and
  references are never bound. An unbound read warns with the standard
  unknown-variable text plus a reason. A global named `self` is hidden inside
  a literal read off an object, as any outer name is by a parameter.

## `profile_time()`

`profile_time([label]) { ... }` prints `PROFILE: label: T ms (script S ms, geometry G ms)`;
`x = profile_time([label]) expr;` prints `PROFILE: label: T ms` and evaluates to `expr`'s value.
`supported_feature("profile-time")` is 1. The label is optional (default `line N of file`), and
is evaluated before the clock starts. Times under 1 ms print in microseconds (`fmtMs`), so a fast part never reads `0.00 ms`.

### Implementation notes

- **Parser:** `profile_time` is a reserved keyword (`KW_PROFILE_TIME`) for the same reason as
  `render`. The statement form is a plain `ModularCall` named `profile_time`; the expression form
  is a `ProfileTimeOp` node shaped like `EchoOp`, with a required body.
- **Script time** is taken around the resolve function's call in `Evaluator::evalModularCall`
  (csg_resolve.cpp), not inside `resolveProfileTime`, so argument evaluation and every child
  count. It is stored on `CSGNode::profileScriptMs`, which is deliberately not in `cacheKey()` --
  a timing in the key would make every profiled subtree a permanent miss.
- **Geometry time** is taken in `generateTreeImpl`, from *before* the cache lookup, and printed
  when the node finishes, so a hit reports `geometry cached` rather than vanishing. A hit on an
  **ancestor** never visits the profile_time() node at all; `reportCachedProfiles` walks the hit
  subtree for them, but only when the run resolved any (`profileNodeCount_`), so a model without
  profile_time() pays nothing on its hits.
- **Resolve-only runs** (`evaluate(..., generate=false)`) print `script S ms (no geometry built)`
  at resolve time instead (`generateRequested_`).
- **Expression form** compiles to `Op::ProfileTimeStart`/`ProfileTimeEnd` around the body;
  the body is never a tail position -- the clock must stop after it, which a tail call would not
  wait for.
- `PROFILE:` lines go straight to `echoFn_`, not through `emitWarning`, so the ManifoldCache never
  stores or replays them (a replay would print a stale time as if it were current).

## `alpha_wrap()`

`alpha_wrap(alpha, offset) { ... }` shrink-wraps its children in a closed, manifold skin
(BelfrySCAD #941; `supported_feature("alpha-wrap")` is 1, and 2 once `points=` exists -- below). The skin follows any concavity a ball
of radius `alpha` can enter and bridges any gap or hole that ball cannot pass, i.e. narrower than about
`2*alpha` (not a sharp cut-off: from ~1.5x alpha to 2x alpha + offset a gap may be bridged only
partly, leaving strands, which CGAL's own Alpha_wrap_3 does too -- BelfrySCAD #941); every point of it lies
`offset` outside the input. Defaults are CGAL's: alpha 1/20 of the bounding-box diagonal, offset
alpha/30. All Normal 3D children are wrapped together into one body taking the first one's colour,
**including an open `polyhedron()`'s raw triangles** (`ColoredBody::rawMesh`) -- wrapping geometry
too broken for Manifold is half the point. 2D children and `%`/`#` bodies pass through (2D with a
warning). A non-positive or non-numeric `alpha`/`offset` warns and leaves the children as they were.
Where the offset is larger than the diagonal, alpha is 1/20 of the offset instead: an input of next to no
size (one point, or several in one place) becomes a ball of the offset. With neither given and no size, a
warning and nothing drawn. An `alpha`/`offset` too small for the coordinates' precision, or for 5M points,
warns too.

**`alpha_wrap(alpha, offset, points=[...])`** wraps a point cloud instead (BelfrySCAD #1037;
`supported_feature("alpha-wrap")` is **2** from this version): a list of `[x, y, z]` points, with no
faces, as a scanner or photogrammetry gives them, becomes one closed solid. **`points=` and children
together is an error**, not a union: wrapping a cloud makes a solid where there was none and wrapping
children skins solids that exist, and nobody found a use for both at once (decided on the issue);
refusing now means allowing it later breaks no script. A list that is not all `[x, y, z]` numbers
warns and wraps nothing; an empty one wraps nothing silently. The default alpha for a cloud is the
larger of the solids' default (1/20 of the diagonal) and **1.5x the median nearest-neighbour
distance**: below the spacing the ball passes between the points and wraps each alone -- 40 points
5.3 apart on a sphere came out as 40 specks at diag/20, and 1x the median already closed even
samplings, so 1.5x leaves room for a real scan's uneven spacing. Points enter the oracle as
degenerate triangles `{p, p, p}`: `closestOnTri` and the separating-axis tet test are exact for
those, so there is no separate point oracle; `Oracle::nearestOther` skips distance 0 to measure the
spacing. A 20,000-point cloud wraps in 0.16 s, all in.

### Implementation notes

- `src/builtins/alpha_wrap.cpp`, written **from the paper** (Portaneri et al., "Alpha Wrapping with
  an Offset", SIGGRAPH 2022) and CGAL's user manual -- **not** from CGAL's `Alpha_wrap_3` source,
  which is GPL and cannot be carried into this MIT project. Keep it that way: do not paste from CGAL.
- Delaunay is our own Bowyer-Watson insertion over **Shewchuk's exact predicates**
  (`third_party/predicates/`, public domain, the original file minus its `random()` test helpers,
  which MSVC lacks). They are K&R C, so the project enables `C`; `predicates.c` is compiled with
  warnings off and must never see fast-math. `exactinit()` runs once (`std::call_once`).
- Four far "super" vertices stand in for the infinite vertex; a cell using one is outside and never
  entered. The loose box's 8 corners are jittered by up to 1e-6 of the diagonal so no four are
  cospherical, but by no more than a tenth of the box's margin, or a corner cuts off part of the input;
  Steiner points are not jittered, and a tie (`insphere == 0`) counts as no conflict.
- **What ends the loop**: every Steiner point is at least min(alpha, offset) from every other vertex (the
  proof is at the top of the file; measured over 500 clouds, never under 1.00004 of it), so only finitely
  many fit. That needs circumcentres right to well within the offset, hence the correction step in
  `setGeometry()`: a cell between specks 2e-5 wide and 50 apart was off by more than that, and most such
  clouds failed or never ended. Rounding still breaks it from an offset of about 1e-7 of the coordinates down, and coincident
  points would then be added for ever (or, by luck of rounding, until the 5M guard); `insert()` refuses a
  point nearer than 1/100 of it, and the wrap stops with a warning. An offset under 1e-11 of the largest
  coordinate is refused outright: below that the points are placed by rounding alone and it could take 10 s
  and 500,000 of them to find out. Check such cases with `-ffp-contract=off` too.
- **All of it works in a unit just above the largest coordinate** (a power of two, so no digit changes):
  sizes from 1e-150 to 1e150 wrap alike, and `kPrecision` can be a constant.
- **Slivers**: Ericson's nearest-point formula divides by the squared area, so for a triangle 1e-7 as wide as
  long, or with its corners in line, it answers with rounding noise. `tidied()` puts the longest side first
  and turns a triangle in line but for `float` rounding into that side (`{a, b, a}`; `{a, a, b}` divides by
  zero); `closestOnTri()` measures the place along a sliver afresh.
- Gates are ordered by the smallest empty sphere through the face (its centre on the dual Voronoi
  edge, nearest the face's circumcentre). Rule 1 finds where the Voronoi edge first meets the offset
  surface by **sphere tracing** -- the distance to the input is 1-Lipschitz, so stepping by
  `distance - offset` cannot overshoot. Rule 2 projects the circumcentre of a cell that overlaps the
  input (separating-axis tet/triangle test over a BVH) onto the offset surface.
- The skin is built as `MeshGL64`: rounding Steiner points to float can fold the thin triangles a
  small offset produces. Input is read from each body's float `MeshGL`.
- The finished skin is `Simplify(offset / 100)`ed: its points all lie on the offset surface, so its
  flat sides are many coplanar triangles. Measured 1.05-3.3x fewer triangles (two cubes 7,284 ->
  2,238; bracket at alpha 0.5 11,858 -> 4,134), volume within 0.001%, no measurable time (#941).
- `checkCancel()` every 256 gates; a 5M-Steiner-point runaway guard warns and returns the children. Where
  the largest triangle or a ball of the offset alone needs that many faces of radius alpha, it stops at the
  first point. An open sheet needs about 0.25 area/(alpha*offset) points, a wire 1.2 length/sqrt(alpha*offset).
- The walk to a new point starts at the cell that asked for it: from the last insertion it crossed the whole
  model, as gates go widest first.
- Measured: a 242-triangle bracket wraps in 5 ms at alpha 3 (362 faces) and 137 ms at alpha 0.5
  (11.9k faces); extruded text, 2,468 triangles, 0.7 s at alpha 0.5 and 4 s at alpha 0.2 (102k
  faces). Time follows OUTPUT size. Not done: CGAL's manifold post-pass for very thin features
  (no failure seen yet), and the same input scaled can differ by a near-tie or two (same shape,
  volume within 0.2%), which is why `DefaultsScaleWithTheModel` compares within tolerances.

## `export_as()`

`export_as("name") { ... }` names its children's geometry as one object in a file that holds several
(BelfrySCAD #918; `supported_feature("export-as")` is 1). In 3MF it is the `<object name="...">`
attribute, in OBJ the `o` line (whitespace becomes `_`), in AMF `<metadata type="name">`; the other
formats have no object names and ignore it. Geometry outside any `export_as()` is named as before.

- **The name rides on the body** (`ColoredBody::exportName`), so everything that copies its
  children's bodies carries it: transforms, `color()`, the modifiers, `render()`, `profile_time()`,
  user modules. An op that **builds** a new body (any boolean, hull, extrude, ...) drops it, and
  `checkExportNames` warns about an `export_as()` inside one, read off the resolved tree so a
  ManifoldCache hit warns the same. An inner `export_as()` keeps its name and becomes a **part** of
  the outer one, to any depth (BelfrySCAD #1193): the outer name goes on the body's
  `exportOwners` (outermost first), copied wherever `exportName` is.
- **Nested parts in 3MF**: every mesh is an `<object>` as before, but one inside a part gets no
  `<build><item>`; each part that has nested parts is an `<object>` of `<components>` (identity
  transform -- the meshes are already in world space), written deepest first, and only a top-level
  one is placed. A part's own geometry (`export_as("P") { cube(1); export_as("C") ...; }`, the
  cube) is a mesh component of P, since 3MF forbids mesh and components in one object
  (`splitBodiesForExport` moves it under P via `ExportObject::owners`). Unnested files are
  byte-for-byte unchanged. OBJ and AMF ignore `owners` and write leaf names, so one name under two
  parents appears twice there.
- **Slicer part names**: OrcaSlicer 2.4.2 (and Bambu Studio, same format) loads a top-level part as
  ONE object whose meshes are its parts, deeper levels flattened into it, but ignores the component
  objects' names. So a file with nested parts also gets `Metadata/model_settings.config`, names
  only: `<object id=TOP>` (the build item's object) with `<metadata key="name">`, and one
  `<part id=MESH subtype="normal_part">` per mesh under it, however deep, keyed by that mesh's own
  object id (Orca matches by id, not order; checked) and named with its leaf name (`jar`, `lid`,
  `legs_1`, the part's own geometry by the part's name) -- leaf rather than `jar/lid`, to match the
  3MF object names, OBJ and AMF. Orca round-trips it with no warning and the same objects, parts
  and placement as without it. A file with no nesting writes no config and stays byte-identical.
- **Export** (`splitBodiesForExport`): the name is part of the object key, so a named part is its own
  object whatever the colour options say, and two touching same-coloured parts no longer weld. With
  colours split, colour still keys inside a name -- unless any of the part's bodies has
  per-triangle colour (a `difference()`'s cut faces), when the whole part is merged into one object
  first, as `union()` would, each triangle keeping its colour through run provenance
  (`tagRunsByColor`; BelfrySCAD#1211: such a body otherwise stood alone and the part came out
  numbered unless the script wrapped it in `union()`). A named part is split into its connected pieces
  only when `splitComponents` is on, like unnamed geometry (BelfrySCAD D#1186; it used to split
  always), and a name that ends up as several objects (pieces, colours, an open shell beside a
  solid) is numbered `name_1`, `name_2`, ... so every object stays told apart (counted per full
  nesting path). The same path on two `export_as()` calls warns and merges them into one part (one
  name under two different parents does not): touching uses weld, and disjoint ones are
  one object, or numbered pieces when split.
- A missing or empty name warns and leaves the children unnamed. Not upstream: OpenSCAD has no
  `export_as()` and drops an unknown module's children, so a portable script guards on
  `supported_feature("export-as")`.
- `src/builtins/export_as.cpp`; tests in `tests/test_export_as.cpp`.

## `offset()` in 3D

`offset(r=)`, `offset(delta=)` and `offset(delta=, chamfer=true)` of a solid, outward and inward
(`src/builtins/offset3d.cpp`, entry `offset3d()` in `include/openscad_cpp_evaluator/offset3d.hpp`;
`supported_feature("offset-3d")` is 1). Upstream OpenSCAD's `offset()` is 2D only and drops a 3D
child, so a portable script guards it. The modes mean what they mean in 2D: every face moves `d`
along its normal; `delta=` keeps edges and corners sharp (**no miter limit**, as Clipper's 1e6 is
none, so a sharp edge's miter reaches `d/sin(half its angle)`); `chamfer=true` cuts them flat
(exactly `minkowski()` with an octahedron on an axis-aligned part); `r=` rounds them with a faceted
ball **inscribed** in the true sphere (every vertex on it), `$fn`/`$fa`/`$fs` counted from `|r|` as
in 2D -- so the default gives `r=1` five sides, and `$fn` is usually wanted. No published method
covers all three modes (Cao 2024's mitered offset needs exact rationals; Zint 2023 and PCO round
only), so the construction is our own, worked out in a Python prototype and checked by suites of
exact volumes, topology, fuzzing, refine invariance and pathological meshes before the port.

**Construction.** Outward is `A ∪ pieces`: a slab per triangle (the face swept by `d`), a wedge per
convex edge (hull of the two faces' offset points; plus the miter points for `delta=`; a capsule
for `r=`) and a cap per vertex (the same at a corner). Inward builds the same pieces on A with
every triangle flipped and subtracts their union from A -- no bounding box, and a feature thinner
than `2d` vanishes by construction. Outward `r=` is Manifold's `MinkowskiSum` with the inscribed
ball, which is this construction and faster. Each piece is convex, made by `hullChecked` (hull in a
PCA-whitened frame, since Manifold's hull dropped corners of long thin point sets, then every input
point verified against the hull's planes). Mitered pieces are trimmed by the shifted half-spaces
of the faces at their end vertices -- the ends of the whole straight edge (`chainEnds`), not of the
triangle edge, or `refine()`'s midpoints left a 0.6 spike -- and by far faces only within their
own convex patch (faces joined through convex or flat edges), which keeps separate parts apart.
A straight convex edge made of several triangle edges gets **one** wedge: refine()'s halves each
had their own, which met face to face at the midpoint and left a zero-width crack (genus 1 for 0),
and Manifold later collapsed it with 0.27 of the volume.

**Robustness rules, each from a failure:**
- Pieces start `e = min(d, max(1e-5·d, 1e-9·scale))` behind the surface, so none shares a plane
  with A (coincident faces left a rounding-thin skin); slabs widen by `e` past concave and flat
  edges (otherwise zero-thickness fins, genus -87); wedges reach `1e-3·d` into both slabs and caps
  along their edges, as absolute distances (fractions of an edge made `refine(2)` change the result).
- Every piece is grown by `1e-9·scale`, so offsets meeting exactly overlap rather than touch
  (touching counts as joined, as in Minkowski). Expect volumes ~1e-9 relative off exact.
- The work runs at the origin (Manifold's union lost 0.35 of a chamfered cube at 1e5 from it), and
  the result is moved back as a bare mesh: `Translate()` of a lazy CSG result re-runs its booleans
  out there.
- **`bare()` everywhere**: pieces and intermediate leaves are rebuilt from vertices and triangles
  alone. A Manifold rebuilt from `GetMeshGL64()` keeps face IDs and the like, and unions of such
  pieces lost whole wedges (adding six pieces once made the volume smaller). Manifold 3.5.4 does
  the same, so a bump does not help.
- **`lostPieces()` checks the union against its pieces.** Manifold's union is order- and
  thread-dependent (TBB lost 0.045 of one piece where the single-threaded build did not). Pieces are
  coloured so that no two of a colour have overlapping boxes, each colour `Compose`d (exact for
  disjoint pieces) and tested with one boolean against the bare result -- against a lazy one,
  Manifold flattened `G - (A + pieces)` into `G - A - pieces` and hid every loss. A remnant thicker
  than `10e` (`2V/A`) marks its pieces lost; they are added again onto the bare result, up to 3 rounds.
- `Simplify()` is not shape-safe (it moved 0.063 of a volume at 9e-12): each simplify is kept only
  if the volume and the count and genus of non-empty shells are unchanged. The last one, at
  `1e-9·scale` before moving back, collapses Manifold's own boolean slivers (vertices 1e-12 apart)
  while that is safe -- off the origin, Manifold collapsed them itself and once lost 0.114.
- `cleanShells`: zero-volume shells are dropped, and each remaining shell is probed against the
  definition (in A, in a piece) so a spurious solid or void goes and a real one stays. A void is
  never `Compose`d back (Compose ignores an inside-out shell): solids minus voids turned right side
  out, from the outside in, so that a solid inside a void is added after that void is taken out.
- **Lengths are told apart against a size of at least 1**, so a smaller part is scaled up by a power
  of two (no digit changes) and back; one past 1e15 is scaled down, as squares of lengths overflow
  from 1e154. `|d|` below `1e-7` of the part's size returns the input:
  double precision cannot place it.
- **A face narrower than the hair has no normal worth the name.** Outward, `Simplify` takes such
  steps out of the input first (`hasHairline`): a miter on a 2e-11 nick reached 1e10. It tries 1e-9,
  1e-8 and 1e-7 of the size and keeps the first that leaves nothing up to 30 times as wide;
  collapsing only some of a cluster of steps leaves worse normals than leaving all of them.
- **Flat means flat to `kFlat`'s angle, everywhere.** A side made of several squares, each off by
  rounding, is one side: `corners2D` finds the exact hull first and drops points on a side after
  (dropping them in the walk lost real corners), and a neighbour in front of a face by less than
  that angle does not make a corner a saddle.

**Exact contact.** Where parts meet at precisely the offset distance, every contact joins (the
growth by `1e-9·scale` above), so the result is the one just past contact. Do not check that
against Manifold's own `MinkowskiSum`/`MinkowskiDifference` at the same distance: there it joins
only some of the contacts (two meeting in two places came out genus 0, not 1) or leaves a
zero-volume shell. Compare topology against the reference at `d + 1e-7` instead.

**Speed.**
- Pieces are planned serially, since the wedge bookkeeping feeds the caps, and built as jobs on
  every core (`parallelFor`, plain `std::thread`s; Manifold's TBB nests inside them).
- A convex flat face gets one slab, not one per triangle.
- The lost check runs its colours in parallel.
- **Outward `delta=` of a convex solid skips the union.** Its offset is convex, so it is the hull
  of the pieces. Only the corners go into the hull: vertices on three or more shifted planes
  whose normals span 3D. Manifold's hull of every piece vertex (11k-24k points) came out with two
  shells. The hull is used only if it has one shell, lies inside every shifted plane, and contains
  every piece vertex; otherwise the union runs.
- Not for `chamfer=`: a convex solid's chamfered offset is not always convex (the hull was up to
  2% larger).
- Union chunking (parallel sub-unions) was tried and gained nothing: `BatchBoolean` already runs
  in parallel.

Against 1.52.0, same machine and load (load average 7-10):

| Case | 1.52.0 | Now |
|---|---|---|
| sphere(10,32) `delta=1` | 2.2 s | 0.42 s |
| cone256 `delta=1` | 5.1 s | 0.28 s |
| sphere(5,48) `delta=1` | 4.9 s | 1.25 s |
| sphere(10,32) `r=-1` | 1.57 s | 0.90 s |
| sphere(10,32) `chamfer=1` | 0.74 s | 0.59 s |
| sphere(10,32) `delta=-1` | 0.38 s | 0.36 s |

The union of a non-convex part's pieces is now the main cost. It is a tool for parts, not for
dense scans. `OFFSET3D_TIMING=1` prints each phase's
wall time to stderr. `_offset3d(verts, tris, d, mode, segs)` in the Python facade is the test hook
the prototype's suites run against; not public API. Tests: `tests/test_offset3d.cpp`.
