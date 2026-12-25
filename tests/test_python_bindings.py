"""Tests for the Python-binding surface added on top of the already-tested
C++ engine (ManifoldCache/csg_tree, profiling, return_hook, dyn/dyn_explicit
readback -- see bindings/module.cpp). The underlying algorithms have full
gtest coverage (tests/test_manifold_cache.cpp, test_profiling.cpp,
test_debug_hooks.cpp, test_viewport_params.cpp); this file only exercises the
nanobind plumbing that exposes them to Python, which has no coverage of its
own otherwise.

Run with `python tests/test_python_bindings.py` (what wheels.yml's
CIBW_TEST_COMMAND does on every release platform) or pytest directly; the
entry point hands the file to pytest. It started as plain functions with a
hand-rolled runner, but the file outgrew that: most tests now take tmp_path
or use pytest.raises, and the runner, sitting part-way down, never reached
them in a wheel build at all.
"""
import os
import sys
import tempfile
from pathlib import Path

from openscad_cpp_evaluator import Evaluator, ManifoldCache, format_csg_tree

import pytest


@pytest.fixture(autouse=True)
def _scripts_are_utf8_with_lf(monkeypatch):
    """Every .scad these tests write is UTF-8 with \\n line endings, as any
    editor saves one. Path.write_text's own defaults are the platform's:
    cp1252 and CRLF on Windows, which made "aé—z" undecodable and shifted
    every source span after a line break by one character per line against
    the test's own string -- failures of the test, not of the evaluator. An
    explicit encoding or newline still wins."""
    orig = Path.write_text

    def write_text(self, data, encoding=None, errors=None, newline=None):
        return orig(self, data, encoding=encoding or "utf-8", errors=errors,
                    newline="\n" if newline is None else newline)

    monkeypatch.setattr(Path, "write_text", write_text)


def _write(src: str) -> str:
    f = tempfile.NamedTemporaryFile(suffix=".scad", mode="w", encoding="utf-8", delete=False)
    f.write(src)
    f.close()
    return f.name


def test_manifold_cache_reuse_across_evaluates():
    path = _write("cube([10, 20, 30]);")
    cache = ManifoldCache()
    ev1 = Evaluator(manifold_cache=cache)
    bodies1, _ = ev1.evaluate(path)
    ev2 = Evaluator(manifold_cache=cache)
    bodies2, _ = ev2.evaluate(path)
    assert len(bodies1) == len(bodies2) == 1
    m1, m2 = bodies1[0].body.to_mesh(), bodies2[0].body.to_mesh()
    assert m1.vert_properties.shape == m2.vert_properties.shape
    assert m1.tri_verts.shape == m2.tri_verts.shape
    cache.clear()  # must not raise


def test_manifold_cache_keep_renders_bounds_an_animation():
    """BelfrySCAD #1117: every frame's keys are new, so an unbounded cache
    grew by a frame per frame. keep_renders drops what recent renders did
    not use, and keeps what every render reuses."""
    moving = _write("rotate($t*360) cube([1, 2, 3]);")
    def run(cache, path, frames):
        for f in range(frames):
            Evaluator(manifold_cache=cache).evaluate(path, {"$t": f / 100})
    unbounded, bounded = ManifoldCache(), ManifoldCache(keep_renders=2)
    run(unbounded, moving, 20)
    run(bounded, moving, 20)
    assert unbounded.size() >= 20
    assert bounded.size() <= 2 * 2 + 2
    # A part used by every render is never dropped.
    static = _write("translate([5, 0, 0]) sphere(2);")
    kept = ManifoldCache(keep_renders=1)
    run(kept, static, 1)
    n = kept.size()
    run(kept, static, 10)
    assert n > 0 and kept.size() == n


def test_csg_tree_shape_and_format():
    path = _write("""
        difference() {
            union() { square(100); circle(100); }
            union() { square(50); circle(50); }
        }
    """)
    ev = Evaluator()
    ev.evaluate(path)
    assert len(ev.csg_tree) == 1
    root = ev.csg_tree[0]
    assert root.kind == "difference"
    assert len(root.children) == 2
    assert root.children[0].kind == "union"
    assert {c.kind for c in root.children[0].children} == {"square", "circle"}

    dump = format_csg_tree(ev.csg_tree)
    assert dump.startswith("difference()")
    assert "square(" in dump and "circle(" in dump
    assert "union()" in dump


def test_csg_tree_long_params_cross_as_their_length():
    # A list longer than format_csg_tree prints comes over as its length only;
    # the dump reads the same.
    path = _write("polyhedron([[0,0,0],[1,0,0],[0,1,0],[0,0,1]], [[0,1,2],[0,3,1],[0,2,3],[1,3,2]]);")
    ev = Evaluator()
    ev.evaluate(path)
    verts = ev.csg_tree[0].params["verts"]
    assert not isinstance(verts, list) and len(verts) == 12
    assert "verts=<list of 12>" in format_csg_tree(ev.csg_tree)


def test_csg_tree_empty_for_direct_evaluate_bypass_is_not_applicable():
    # evaluate() always populates csg_tree (it's resolveTree()+generateTree()
    # internally) -- a fresh Evaluator() starts with an empty csg_tree before
    # any evaluate() call, mirroring the reference's own "populated only
    # after evaluate() runs" contract.
    ev = Evaluator()
    assert ev.csg_tree == []


def test_profiling_records_user_function_call_site():
    path = _write("function double(x) = x * 2; y = double(21); cube(y);")
    ev = Evaluator(profile=True)
    ev.evaluate(path)
    assert ev.profile_result is not None
    sites = {s.name: s for s in ev.profile_result.call_sites}
    assert "double" in sites
    assert sites["double"].call_count == 1
    assert sites["double"].kind == "function"
    assert ev.profile_result.resolve_time >= 0.0
    assert ev.profile_result.total_time >= ev.profile_result.resolve_time


def test_profiling_off_by_default():
    path = _write("cube(1);")
    ev = Evaluator()
    ev.evaluate(path)
    assert ev.profile_result is None


def test_return_hook_fires_for_user_function():
    path = _write("function double(x) = x * 2; y = double(21); cube(y);")
    returns = []

    def debug_hook(line, depth, forced=False, expr_level=False, expr_depth=0, origin=None, get_frames=None,
                   generate_partial=None, get_children_positions=None, set_fast_continue=None):
        return ("continue", {})

    def return_hook(name, value, depth):
        returns.append((name, value, depth))

    ev = Evaluator(debug_hook=debug_hook, return_hook=return_hook)
    ev.evaluate(path)
    assert returns == [("double", 42.0, 1)]


def test_generate_partial_during_a_live_pause():
    # Two statements: by the time the hook fires on line 2 (forced=True,
    # the breakpoint() call), cube(1) has already fully resolved and
    # generated once via the normal resolve pass -- but sphere(5) on the
    # next line hasn't been reached yet. generate_partial() should return
    # geometry from whatever's ALREADY been resolved at that exact moment
    # (just the cube), proving it reads live in-progress state, not a
    # snapshot from a completed evaluate().
    path = _write("cube(1);\nbreakpoint();\nsphere(5);")
    seen_partial_counts = []

    def debug_hook(line, depth, forced=False, expr_level=False, expr_depth=0, origin=None, get_frames=None,
                   generate_partial=None, get_children_positions=None, set_fast_continue=None):
        if forced:
            bodies = generate_partial()
            seen_partial_counts.append(len(bodies))
        return ("continue", {})

    ev = Evaluator(debug_hook=debug_hook)
    bodies, _ = ev.evaluate(path)
    assert seen_partial_counts == [1]  # only the cube, at the moment breakpoint() paused
    assert len(bodies) == 2  # both cube and sphere in the final, complete result


def test_generate_partial_on_an_empty_tree_returns_empty_not_an_error():
    # At the very first statement's forced pause, nothing has resolved yet --
    # generate_partial() must handle an empty tree gracefully (empty list),
    # not raise. (A genuine GenerateFn exception mid-partial-render is real
    # error-propagation behavior too -- see generatePartialTrampoline's own
    # doc comment in module.cpp -- but isn't exercised here: this backend's
    # builtins are permissive about invalid dimensions, same as real OpenSCAD,
    # so there's no reliable way to force one from a script.)
    path = _write("breakpoint();\ncube(1);")
    seen = []

    def debug_hook(line, depth, forced=False, expr_level=False, expr_depth=0, origin=None, get_frames=None,
                   generate_partial=None, get_children_positions=None, set_fast_continue=None):
        if forced:
            seen.append(generate_partial())
        return ("continue", {})

    ev = Evaluator(debug_hook=debug_hook)
    ev.evaluate(path)
    assert seen == [[]]


def test_get_children_positions_reports_module_call_block_children():
    # wrapper()'s own { cube(1); } block is what children() inside wrapper's
    # body would forward control to -- get_children_positions() should
    # report that block's own child statement's (origin, line) the moment
    # the debug hook checks the wrapper() call node itself (forced=False,
    # first hook call at line 4 -- the top-level ModularCall).
    path = _write("module wrapper() { children(); }\nwrapper() {\n  cube(1);\n}")
    seen = []

    def debug_hook(line, depth, forced=False, expr_level=False, expr_depth=0, origin=None, get_frames=None,
                   generate_partial=None, get_children_positions=None, set_fast_continue=None):
        positions = get_children_positions()
        if positions:
            seen.append((line, positions))
        return ("continue", {})

    ev = Evaluator(debug_hook=debug_hook)
    ev.evaluate(path)
    assert seen, "expected at least one hook call where get_children_positions() was non-empty"
    line, positions = seen[0]
    assert line == 2  # the wrapper() call itself
    assert any(p[1] == 3 for p in positions)  # cube(1)'s own line inside the block


def test_dyn_explicit_distinguishes_seeded_from_script_assigned():
    path = _write("$fn = 72; cube(1);")
    ev = Evaluator()
    ev.evaluate(path, {"$vpt": [1.0, 2.0, 3.0]})
    assert ev.dyn["$fn"] == 72.0
    assert "$fn" in ev.dyn_explicit
    # $vpt was seeded via viewport_params, not assigned by the script itself.
    assert ev.dyn.get("$vpt") == [1.0, 2.0, 3.0]
    assert "$vpt" not in ev.dyn_explicit
    # $fa was never touched at all -- still present (default-seeded), still not explicit.
    assert "$fa" in ev.dyn
    assert "$fa" not in ev.dyn_explicit


def test_tri_colors_populated_for_a_real_multicolor_csg_merge():
    # Found via BelfrySCAD's own renderer crashing on ColoredBody.tri_colors
    # missing entirely -- the C++ core (Evaluator::attachTriColors,
    # booleans.cpp) already computes this, bodyToDict() just never exposed
    # it. union()-ing an opaque cube with a translucent sphere forces a real
    # merge with two distinct triangle colors.
    path = _write("union() { color([1,0,0,1]) cube(10); "
                   "color([0,1,0,0.5]) translate([5,5,5]) sphere(8); }")
    ev = Evaluator()
    bodies, _ = ev.evaluate(path)
    assert len(bodies) == 1
    tri_colors = bodies[0].tri_colors
    assert tri_colors is not None
    num_tris = bodies[0].body.to_mesh().tri_verts.shape[0]
    assert tri_colors.shape == (num_tris, 4)
    # Two distinct colors actually present, not e.g. all-default filler.
    assert len({tuple(row) for row in tri_colors}) >= 2


def test_tri_colors_is_none_for_an_ordinary_single_color_body():
    path = _write("cube(1);")
    ev = Evaluator()
    bodies, _ = ev.evaluate(path)
    assert len(bodies) == 1
    assert bodies[0].tri_colors is None


def test_role_defaults_to_normal_and_reflects_modifiers():
    # Found in the same pass as tri_colors: bodyToDict() never exposed
    # ColoredBody.role either, crashing the renderer on any real render
    # (it reads cb.role for every body, not just modified ones).
    # Without a `!` anywhere, every role passes through.
    path = _write("cube(1);\n#sphere(1);\n%cylinder(h=1,r=1);\n")
    bodies, _ = Evaluator().evaluate(path)
    assert sorted(b.role for b in bodies) == ["background", "highlight", "normal"]

    # With one, its subtree IS the model: the siblings go, highlighted ones
    # included (see rerootAtShowOnly in csg_resolve.cpp).
    path = _write("cube(1);\n#sphere(1);\n%cylinder(h=1,r=1);\n!cube(2);\n")
    bodies, _ = Evaluator().evaluate(path)
    assert [b.role for b in bodies] == ["show_only"]


# -- parse_ast: AST snapshot ---------------------------------------------


def test_parse_ast_spans_recover_original_number_text():
    # The whole point of exposing spans: a parsed NumberLiteral is a double,
    # so the source spelling is gone from `val` -- but the span still points
    # at it, letting a rewriter reuse the author's own text verbatim.
    from openscad_cpp_evaluator import parse_ast_string
    src = "translate([1.500, 2.250, 1e3]) cube(2);"
    vec = parse_ast_string(src)[0]["arguments"][0]["expr"]
    spellings = [src[e["position"]["start_offset"]:e["position"]["end_offset"]] for e in vec["elements"]]
    assert spellings == ["1.500", "2.250", "1e3"], spellings
    assert [e["val"] for e in vec["elements"]] == [1.5, 2.25, 1000.0]


def test_parse_ast_node_shapes():
    from openscad_cpp_evaluator import parse_ast_string
    ast = parse_ast_string("module m(a, b=2) { cube(a); } m(1, b=3) sphere(2);")
    decl, call = ast
    assert decl["kind"] == "ModuleDeclaration"
    assert decl["name"]["name"] == "m"
    assert [p["name"]["name"] for p in decl["parameters"]] == ["a", "b"]
    # An absent optional child is None, not a missing key.
    assert decl["parameters"][0]["default_value"] is None
    assert decl["parameters"][1]["default_value"]["val"] == 2.0
    assert call["kind"] == "ModularCall"
    assert [a["kind"] for a in call["arguments"]] == ["PositionalArgument", "NamedArgument"]
    assert call["arguments"][1]["name"]["name"] == "b"
    assert [c["kind"] for c in call["children"]] == ["ModularCall"]


def test_parse_ast_covers_every_node_kind_reachable_from_source():
    # Guards the exhaustive switch in ast_to_py.cpp: a node kind added to
    # the parser without a case here would produce a dict with only
    # kind/position, silently losing its fields.
    from openscad_cpp_evaluator import parse_ast_string
    src = """
    include <x.scad>
    use <y.scad>
    A = 1; B = "s"; C = true; D = undef; E = [0:2:10]; F = -A; G = !C; H = ~1;
    I = A+1-2*3/4%5^2; J = A<1 && A>2 || A<=3 && A>=4 && A==5 && A!=6;
    K = A&1 | 2 << 3 >> 4;
    L = C ? A : B; M = [1,2,3][0]; N = let(x=1) x; O = echo("e") 1;
    P = assert(true) 2; Q = function(a) a; R = [for (i=[0:3]) i*2];
    S = [for (i=[0:3]) if (i%2==0) i else -i];
    S2 = [for (i=[0:3]) if (i%2==0) i];              // bare if -> ListCompIf
    T = [for (i=0; i<3; i=i+1) i]; U = [for (v=[[1,2]]) each v];
    V = [let(z=2) for (i=[0:1]) z*i]; W = object(a=1).a;
    function fn(p) = p; module mod(m) { cube(m); children(); }
    mod(1) { sphere(2); }
    for (i=[0:1]) cube(1);
    intersection_for (i=[0:1]) cube(2);
    let (t=1) cube(t); echo("hi") cube(1); assert(true) cube(1);
    if (A>0) cube(1); else sphere(1);
    if (A>0) cube(1);                                 // bare if -> ModularIf
    !cube(1); #cube(1); %cube(1); *cube(1);
    """
    seen = set()

    def walk(n):
        if isinstance(n, dict) and "kind" in n:
            seen.add(n["kind"])
            pos = n["position"]
            assert pos["end_offset"] >= pos["start_offset"], n["kind"]
            for k, v in n.items():
                if k not in ("kind", "position"):
                    walk(v)
        elif isinstance(n, list):
            for x in n:
                walk(x)

    for node in parse_ast_string(src, True):
        walk(node)
    # Every kind above, minus the three only produced by comment
    # preservation on a file with comments in the right places.
    expected = {
        "IncludeStatement", "UseStatement", "Assignment", "Identifier", "NumberLiteral", "StringLiteral",
        "BooleanLiteral", "UndefinedLiteral", "RangeLiteral", "UnaryMinusOp", "LogicalNotOp", "BitwiseNotOp",
        "AdditionOp", "SubtractionOp", "MultiplicationOp", "DivisionOp", "ModuloOp", "ExponentOp",
        "BitwiseAndOp", "BitwiseOrOp", "BitwiseShiftLeftOp", "BitwiseShiftRightOp", "LogicalAndOp",
        "LogicalOrOp", "EqualityOp", "InequalityOp", "GreaterThanOp", "GreaterThanOrEqualOp", "LessThanOp",
        "LessThanOrEqualOp", "TernaryOp", "PrimaryCall", "PrimaryIndex", "PrimaryMember", "LetOp", "EchoOp",
        "AssertOp", "FunctionLiteral", "ListComprehension", "ListCompFor", "ListCompIf", "ListCompIfElse",
        "ListCompCFor", "ListCompEach", "ListCompLet", "FunctionDeclaration", "ModuleDeclaration",
        "ParameterDeclaration", "PositionalArgument", "NamedArgument", "ModularCall", "ModularFor",
        "ModularIntersectionFor", "ModularLet", "ModularEcho", "ModularAssert", "ModularIf", "ModularIfElse",
        "ModularModifierShowOnly", "ModularModifierHighlight", "ModularModifierBackground",
        "ModularModifierDisable",
    }
    missing = expected - seen
    assert not missing, f"node kinds not emitted: {sorted(missing)}"


def test_parse_ast_snapshot_outlives_the_parse():
    # It is a copy, not a view into parser memory -- the point of the
    # snapshot design. Holding it after many further parses (which reuse
    # and free the same arenas) must not corrupt it.
    from openscad_cpp_evaluator import parse_ast_string
    held = parse_ast_string("a = 1.500;")
    for i in range(200):
        parse_ast_string(f"b{i} = [for (j=[0:20]) j*{i}];")
    assert held[0]["expr"]["val"] == 1.5
    assert held[0]["name"]["name"] == "a"
    held[0]["expr"]["val"] = 99.0  # plain dicts: mutable, owned by the caller
    assert held[0]["expr"]["val"] == 99.0


def test_parse_ast_raises_parse_error_on_bad_syntax():
    from openscad_cpp_evaluator import ParseError, parse_ast_string
    try:
        parse_ast_string("cube(")
    except ParseError:
        return
    raise AssertionError("expected ParseError")


def test_format_source_round_trips_and_is_idempotent():
    from openscad_cpp_evaluator import format_source

    out = format_source("module thing(a=1,b=[1,2,3]){translate([0,0,1])cube([a,a,a]);}\n")
    assert "module thing(a=1, b=[1, 2, 3])" in out, out
    # A modifier's children go on their own indented line.
    assert "translate([0, 0, 1])\n        cube([a, a, a]);" in out, out
    # Formatting formatted source changes nothing: the printer is the
    # parser's own, so its output parses back to the same tree.
    assert format_source(out) == out


def test_format_source_keeps_comments():
    from openscad_cpp_evaluator import format_source

    out = format_source("// keep me\ncube(1);\n")
    assert "// keep me" in out, out
    # ...and can be told not to.
    assert "// keep me" not in format_source("// keep me\ncube(1);\n", include_comments=False)


def test_format_source_honours_the_indent_width():
    from openscad_cpp_evaluator import format_source

    two = format_source("module m(){cube(1);}\n", indent=2)
    assert "\n  cube(1);" in two, two


def test_format_source_raises_parse_error_on_bad_input():
    from openscad_cpp_evaluator import ParseError, format_source
    try:
        format_source("module {{{")
    except ParseError:
        return
    raise AssertionError("expected ParseError")


def test_evaluate_generate_false_skips_geometry(tmp_path):
    """generate=False runs the script but builds no Manifold geometry.

    The point of the flag is a docs/smoke check that answers "does this
    script run?" without paying for the solids, matching what the reference
    does for `openscad -o out.term`.
    """
    from openscad_cpp_evaluator import Evaluator

    src = tmp_path / "m.scad"
    src.write_text("echo(\"ran\");\ndifference() { cube(10, center=true); sphere(6.4); }\n")

    echoes = []
    ev = Evaluator(echo_fn=echoes.append)
    bodies, _ids = ev.evaluate(str(src), {}, generate=False)

    # The language ran: the echo came out.
    assert any("ran" in e for e in echoes)
    # The geometry did not.
    assert list(bodies) == []
    assert ev.csg_tree == []

    # And the same file with generate left alone still produces geometry,
    # so the flag is what made the difference, not the script.
    echoes2 = []
    ev2 = Evaluator(echo_fn=echoes2.append)
    bodies2, _ids2 = ev2.evaluate(str(src), {})
    assert any("ran" in e for e in echoes2)
    assert len(list(bodies2)) > 0
    assert ev2.csg_tree != []


def test_echo_fn_is_called_during_the_run_and_can_stop_it(tmp_path):
    """echo_fn gets messages while the run is going, not replayed after it,
    so raising from it stops the run there. A host's "stop after N
    warnings" relies on it. The two echoes come back to back, so the
    second is only handed over early if a checkpoint during the slow
    geometry flushes it. Timed against the same run left to finish, since
    stopping at the end would see the same two messages."""
    import time
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError

    src = tmp_path / "two.scad"
    src.write_text('echo("first");\necho("second");\nfor (i = [0:300]) translate([i, 0, 0]) sphere(1, $fn = 64);\n'
                   'echo("third");\n')

    t0 = time.perf_counter()
    Evaluator(echo_fn=lambda m: None).evaluate(str(src), {})
    full = time.perf_counter() - t0

    seen = []

    def echo(msg):
        seen.append(msg)
        if len(seen) == 2:
            raise RuntimeError("stop here")

    ev = Evaluator(echo_fn=echo)
    t0 = time.perf_counter()
    with pytest.raises(EvalError, match="stop here"):
        ev.evaluate(str(src), {})
    stopped = time.perf_counter() - t0
    assert seen == ['ECHO: "first"', 'ECHO: "second"']
    assert stopped < full / 2, (stopped, full)


def test_evaluate_generate_false_still_reports_script_errors(tmp_path):
    """Resolve-only is still a real check: a script that fails, fails."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError

    src = tmp_path / "bad.scad"
    src.write_text("assert(false, \"nope\");\ncube(1);\n")

    with pytest.raises(EvalError):
        Evaluator(echo_fn=lambda _m: None).evaluate(str(src), {}, generate=False)


def test_str_of_a_function_literal_is_its_source(tmp_path):
    """The reference prints a function literal as its own source, with every
    binary operator and ternary parenthesised. BOSL2's fnliterals tests
    compare these strings exactly, so each case here is a shape whose
    expected text was copied from the reference's own echo output.
    """
    from openscad_cpp_evaluator import Evaluator

    cases = [
        ("function(x) x",                          "function(x) x"),
        ("function(x, y) x + y",                   "function(x, y) (x + y)"),
        ("function() 42",                          "function() 42"),
        ("function(x) x + 1 * 2",                  "function(x) (x + (1 * 2))"),
        ("function(x) (x + 1) * 2",                "function(x) ((x + 1) * 2)"),
        # Unary is never wrapped, though its operand still is.
        ("function(x) -x",                         "function(x) -x"),
        ("function(a, b) -(a + b)",                "function(a, b) -(a + b)"),
        # Even as a call argument.
        ("function(a, b) f(a + b)",                "function(a, b) f((a + b))"),
        ("function(x) x[0]",                       "function(x) x[0]"),
        ("function(x) x.y",                        "function(x) x.y"),
        ("function(x) [1, 2, x]",                  "function(x) [1, 2, x]"),
        ("function(x) x ? 1 : 2",                  "function(x) (x ? 1 : 2)"),
        ("function(x, y = 3) x",                   "function(x, y = 3) x"),
        ("function(x) f(x, y = 2)",                "function(x) f(x, y = 2)"),
        ("function(x) let(a = 1) a + x",           "function(x) let(a = 1) (a + x)"),
        # A written step prints; an implicit one does not.
        ("function(x) [1:2:9]",                    "function(x) [1 : 2 : 9]"),
        ("function(a) [0:a]",                      "function(a) [0 : a]"),
        # A comprehension body is wrapped; a plain vector element is not.
        ("function(a) [for (i = [0:a]) i + 1]",    "function(a) [for(i = [0 : a]) ((i + 1))]"),
        ("function(a) [1, 2 + 3, a]",              "function(a) [1, (2 + 3), a]"),
        ("function(a) [each [a, 1]]",              "function(a) [each ([a, 1])]"),
        ("function(a) [for (i = [0:a]) if (i > 1) i else -i]",
         "function(a) [for(i = [0 : a]) (if((i > 1)) (i) else (-i))]"),
        # The C-style for is the odd one out: no space after the semicolons,
        # and its body is NOT wrapped.
        ("function(a) [for (i = 0; i < a; i = i + 1) i]",
         "function(a) [for(i = 0;(i < a);i = (i + 1)) i]"),
        ("function(a) assert(a > 0) a",            "function(a) assert((a > 0)) a"),
        ("function(a) echo(a) a",                  "function(a) echo(a) a"),
    ]
    src = tmp_path / "f.scad"
    src.write_text("\n".join(f"echo(str({expr}));" for expr, _ in cases) + "\n")

    echoes = []
    Evaluator(echo_fn=echoes.append).evaluate(str(src), {})
    got = [e[len("ECHO: "):] if e.startswith("ECHO: ") else e for e in echoes]

    assert len(got) == len(cases)
    for (expr, want), actual in zip(cases, got):
        assert actual == f'"{want}"', f"{expr}\n  want {want!r}\n  got  {actual!r}"


def _echoes(tmp_path, script):
    from openscad_cpp_evaluator import Evaluator
    src = tmp_path / "s.scad"
    src.write_text(script)
    out = []
    Evaluator(echo_fn=out.append).evaluate(str(src), {})
    return [e[len("ECHO: "):] if e.startswith("ECHO: ") else e for e in out]


def test_search_uses_the_documented_parameter_names(tmp_path):
    """BOSL2's in_list() passes num_returns_per_match and index_col_num --
    the names the manual documents. These used to be num_returns/index_col,
    which nothing binds, so both silently took their defaults."""
    got = _echoes(tmp_path, '''
        t = [[2,"foo"],[4,"bar"],[3,"baz"]];
        echo(search(["bar"], t, num_returns_per_match=1, index_col_num=1));
        echo(search(["bar"], t, 1, 1));
    ''')
    assert got == ["[1]", "[1]"], got


def test_two_empty_ranges_are_equal(tmp_path):
    """The reference compares element counts first, so any two empty ranges
    are equal whatever their bounds, and a NaN-stepped range counts as
    empty. BOSL2 defines is_nan(x) = (x != x), so a range that was not equal
    to itself made typeof() answer "nan" instead of "invalid".

    NaN itself is untouched: it is still unequal to itself, bare or in a
    list, exactly as the reference has it.
    """
    got = _echoes(tmp_path, '''
        n = 0/0;
        echo([5:1:0] == [10:1:0]);
        echo([0:n:1/0] == [5:1:0]);
        echo([0:1:5] == [0:1:5]);
        echo([0:1:5] == [0:1:6]);
        echo([5:1:0] == [0:1:5]);
        echo(n == n);
        echo([n] == [n]);
    ''')
    assert got == ["true", "true", "true", "false", "false", "false", "false"], got


def test_each_expands_strings_and_ranges(tmp_path):
    """`for` already expanded both; `each` handed them back whole. BOSL2's
    str_strip() tests `in_list(s[i], [each c])`, which never matched."""
    got = _echoes(tmp_path, '''
        echo([each "12"]);
        echo([each [0:2]]);
        echo([each [1,[2,3]]]);
        echo([each 5]);
        echo([each true]);
        echo([each undef]);
    ''')
    assert got == ['["1", "2"]', "[0, 1, 2]", "[1, [2, 3]]", "[5]", "[true]", "[]"], got


def test_strings_are_characters_not_bytes(tmp_path):
    """A string is a sequence of characters to a script. "aé—z" is 8 bytes
    and 4 characters, and the reference reports 4 everywhere -- len, index,
    for, each and search. Indexing used to hand back half of a multi-byte
    character, which then failed to decode: an error, not a wrong answer.
    """
    got = _echoes(tmp_path, '''
        s = "aé—z";
        echo(len(s));
        echo([s[0], s[1], s[2], s[3]]);
        echo([for (c = s) c]);
        echo([each s]);
        echo(ord(s[1]));
        echo(search("é", s));
        echo(s[4]);
        echo(len("plain ascii"));
    ''')
    assert got == [
        "4",
        '["a", "é", "—", "z"]',
        '["a", "é", "—", "z"]',
        '["a", "é", "—", "z"]',
        "233",
        "[1]",
        "undef",
        "11",
    ], got


def test_chr_of_a_multibyte_codepoint_has_length_one(tmp_path):
    """chr(8199) is a figure space -- three bytes, one character. BOSL2's
    echo_matrix pads with it and asserts len(char) == 1."""
    got = _echoes(tmp_path, '''
        echo(len(chr(8199)));
        echo(len(chr(0x2014)));
        echo(len(chr(65)));
    ''')
    assert got == ["1", "1", "1"], got


def test_degenerate_ranges_do_not_overflow_the_element_count(tmp_path):
    """A NaN range yields nothing, silently. An unbounded one is rejected with
    the reference's own count.

    Both used to go through a cast of an out-of-range double to size_t, which
    is undefined and which the platforms disagreed about: x86_64 wrapped to
    2^63 and warned "too many elements (9223372036854775809)", while arm64
    produced a small enough number that an infinite range iterated forever.
    BOSL2 reaches the NaN case through list_rotate() on an empty list, where
    ((n % 0) + 0) % 0 is NaN -- so this failed on Linux CI while passing on a
    developer's Mac.
    """
    from openscad_cpp_evaluator import Evaluator
    src = tmp_path / "r.scad"
    src.write_text('''
        n = 0/0;
        echo([for (i = [n : 1 : -1]) i]);
        echo([for (i = [0 : 1 : n]) i]);
        echo([for (i = [0 : 1 : 1/0]) 1]);
        echo([for (i = [0 : 1 : 1e300]) 1]);
        echo([for (i = [0 : 1 : 3]) i]);
    ''')
    msgs = []
    Evaluator(echo_fn=msgs.append).evaluate(str(src), {})
    echoes = [m[len("ECHO: "):] for m in msgs if m.startswith("ECHO: ")]
    warnings = [m for m in msgs if m.startswith("WARNING:")]

    assert echoes == ["[]", "[]", "[]", "[]", "[0, 1, 2, 3]"], echoes
    # Silent for NaN; the unbounded pair warn, with the reference's number.
    assert len(warnings) == 2, warnings
    assert all("too many elements (4294967295)" in w for w in warnings), warnings


def test_export_model_facade_accepts_split_components(tmp_path):
    """The Python facade's signature must track the nanobind binding's.

    They are two hand-written parameter lists for one call, and adding
    `split_components` to the binding alone left the facade dropping it --
    a TypeError the C++ suite cannot see, because it never goes through
    Python. Caught in practice, hence this.
    """
    from openscad_cpp_evaluator import Evaluator, export_model

    src = tmp_path / "pieces.scad"
    src.write_text("cube(10); translate([20,0,0]) cube(10); translate([40,0,0]) cube(10);")
    ev = Evaluator()
    ev.evaluate(str(src), {})

    def objects_in(path, **kwargs):
        export_model(str(path), ev.geometry, **kwargs)
        import zipfile
        with zipfile.ZipFile(path) as z:
            return z.read("3D/3dmodel.model").decode().count("<object ")

    # Default matches OpenSCAD: one object however many pieces.
    assert objects_in(tmp_path / "joined.3mf") == 1
    assert objects_in(tmp_path / "split.3mf", split_components=True) == 3


def test_export_model_writes_svg_and_takes_its_options(tmp_path):
    """.svg through the facade, options included -- the same two-parameter-list
    trap as test_export_model_facade_accepts_split_components."""
    from openscad_cpp_evaluator import Evaluator, EvalError, export_extensions, export_model

    assert ".svg" in export_extensions()

    src = tmp_path / "flat.scad"
    src.write_text("square([70.4, 25.3]);")
    ev = Evaluator()
    ev.evaluate(str(src), {})

    out = tmp_path / "flat.svg"
    assert export_model(str(out), ev.geometry) == []
    text = out.read_text()
    # Page = bounds + half the stroke, rounded outward; matches OpenSCAD's.
    assert 'width="72mm" height="27mm" viewBox="-1 -26 72 27"' in text
    assert 'stroke="black" fill="none" stroke-width="0.35"' in text

    styled = tmp_path / "styled.svg"
    export_model(str(styled), ev.geometry, svg_stroke=False, svg_fill=True, svg_fill_color="red")
    styled_text = styled.read_text()
    assert 'stroke="none" fill="red"' in styled_text
    # No stroke, no stroke padding -- so the page shrinks.
    assert 'width="71mm" height="26mm"' in styled_text


def test_export_model_svg_refuses_a_3d_model(tmp_path):
    """OpenSCAD's rule, and ours: 2D export needs an all-2D top level."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError, export_model

    src = tmp_path / "solid.scad"
    src.write_text("cube(10);")
    ev = Evaluator()
    ev.evaluate(str(src), {})
    with pytest.raises(EvalError, match="not a 2D object"):
        export_model(str(tmp_path / "solid.svg"), ev.geometry)


def test_export_model_writes_dxf_that_imports_back_unchanged(tmp_path):
    """.dxf through the facade, then back in through import(): exporting what
    was imported must give the same file, which only holds if every
    coordinate survived at full precision (OpenSCAD's own writer keeps 6
    significant digits, so its circles do not round-trip)."""
    from openscad_cpp_evaluator import Evaluator, export_extensions, export_model

    assert ".dxf" in export_extensions()

    def export(script, name):
        src = tmp_path / (name + ".scad")
        src.write_text(script)
        ev = Evaluator()
        ev.evaluate(str(src), {})
        out = tmp_path / (name + ".dxf")
        assert export_model(str(out), ev.geometry) == []
        return out

    first = export("difference() { square([40,25]); translate([20,12]) circle(5, $fn=16); }", "first")
    text = first.read_text()
    assert text.startswith("999\nDXF from OpenSCAD\n") and text.endswith("  0\nEOF\n")
    assert text.count("LWPOLYLINE") == 2
    # The circle's vertices carry more than 6 significant digits -- the ones
    # OpenSCAD's writer would cut them to. (Their exact values are whatever
    # Manifold's 2D kernel rounded them to, so no literal is pinned here.)
    lines = text.split("\n")
    coords = [lines[i + 1] for i, code in enumerate(lines[:-1]) if code in (" 10", " 20")]
    assert max(len(c.lstrip("-").replace(".", "").lstrip("0")) for c in coords) > 6

    # Importing it back gives the same outlines. Not byte-identical: DXF
    # import snaps every point to a 1/1024 grid, as OpenSCAD's does.
    second = export(f'import("{first.as_posix()}");', "second")
    lines2 = second.read_text().split("\n")
    coords2 = [lines2[i + 1] for i, code in enumerate(lines2[:-1]) if code in (" 10", " 20")]
    assert second.read_text().count("LWPOLYLINE") == 2 and len(coords2) == len(coords)
    # ...and an outline may start at a different corner, so compare the points.
    def points(cs):
        return sorted(zip(map(float, cs[0::2]), map(float, cs[1::2])))
    assert all(abs(p[0] - q[0]) <= 1 / 1024 and abs(p[1] - q[1]) <= 1 / 1024
               for p, q in zip(points(coords), points(coords2)))


def test_export_model_dxf_refuses_a_3d_model(tmp_path):
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError, export_model

    src = tmp_path / "solid.scad"
    src.write_text("cube(10);")
    ev = Evaluator()
    ev.evaluate(str(src), {})
    with pytest.raises(EvalError, match="not a 2D object"):
        export_model(str(tmp_path / "solid.dxf"), ev.geometry)


def test_export_model_writes_pov_mesh2_with_the_viewport_camera(tmp_path):
    """.pov through the facade: one solid mesh2 per object, and pov_camera
    ($vpt, $vpr, distance, fov) reaching the camera block."""
    from openscad_cpp_evaluator import Evaluator, export_extensions, export_model

    assert ".pov" in export_extensions()
    src = tmp_path / "scene.scad"
    src.write_text('color("red") cube(10); color("green") translate([20, 0, 0]) cube(10);')
    ev = Evaluator()
    ev.evaluate(str(src), {})

    out = tmp_path / "scene.pov"
    assert export_model(str(out), ev.geometry, pov_camera=[1, 2, 3, 55, 0, 25, 140, 22.5]) == []
    text = out.read_text()
    assert text.count("mesh2 {") == 2 and text.count("inside_vector <0, 0, 1>") == 2
    assert "rotate <55, 0 + clock * 3, 25 + clock>\ntranslate <1, 2, 3>" in text
    assert "location <0, 0, 140>" in text

    # Without a camera the scene frames the models' bounding box: 0..30 x 0..10 x 0..10.
    bare = tmp_path / "bare.pov"
    export_model(str(bare), ev.geometry)
    text = bare.read_text()
    assert "#declare BB_CENTER = <15, 5, 5>;" in text
    assert "look_at BB_CENTER" in text and "sky <0, 0, 1>" in text


def test_export_model_pov_camera_needs_eight_numbers(tmp_path):
    from openscad_cpp_evaluator import Evaluator, EvalError, export_model

    src = tmp_path / "c.scad"
    src.write_text("cube(1);")
    ev = Evaluator()
    ev.evaluate(str(src), {})
    with pytest.raises(EvalError, match="8 numbers"):
        export_model(str(tmp_path / "c.pov"), ev.geometry, pov_camera=[0, 0, 0])


def test_export_model_writes_csg_from_the_tree(tmp_path):
    """.csg is written from the CSG tree, which the geometry handle carries
    past the run -- and past the AST its nodes point into. A second run off
    the cache skips every subtree, and must write the same file."""
    import gc
    from openscad_cpp_evaluator import Evaluator, ManifoldCache, export_extensions, export_model

    assert ".csg" in export_extensions()
    src = tmp_path / "post.scad"
    src.write_text("cylinder(h=5, r=3); union() { alpha_wrap(2, 0.2) cube(5); "
                   "levelset(function(x,y,z) 3 - norm([x,y,z]), [[-4,-4,-4],[4,4,4]], edge=1); }")
    cache = ManifoldCache()
    texts = []
    for _ in range(2):
        ev = Evaluator(manifold_cache=cache)
        ev.evaluate(str(src), {})
        geometry = ev.geometry
        del ev
        gc.collect()
        out = tmp_path / "post.csg"
        warnings = export_model(str(out), geometry)
        assert warnings == ["written as finished shapes, not editable steps: alpha_wrap(), levelset()."]
        texts.append(out.read_text())
    assert texts[0].startswith(
        "cylinder($fn = 0, $fa = 12, $fs = 2, h = 5, r1 = 3, r2 = 3, center = false);\n")
    assert texts[0].count("polyhedron(points = ") == 2
    assert texts[0] == texts[1]


def test_export_model_writes_pdf_and_takes_its_options(tmp_path):
    """.pdf through the facade, plus the option dict. Same
    two-parameter-list trap as split_components and the svg_* set."""
    from openscad_cpp_evaluator import Evaluator, export_extensions, export_model

    assert ".pdf" in export_extensions()

    src = tmp_path / "flat.scad"
    src.write_text("square([70, 25]);")
    ev = Evaluator()
    ev.evaluate(str(src), {})

    out = tmp_path / "flat.pdf"
    assert export_model(str(out), ev.geometry) == []
    data = out.read_bytes()
    assert data.startswith(b"%PDF-1.4")
    assert b"/MediaBox [0 0 595 842]" in data       # A4 portrait default
    assert b"/BaseFont /Helvetica" in data          # base-14, nothing embedded
    assert b"/FontFile" not in data

    letter = tmp_path / "letter.pdf"
    export_model(str(letter), ev.geometry,
                 pdf_options={"paper-size": "letter", "orientation": "landscape",
                              "show-scale": False})
    assert b"/MediaBox [0 0 792 612]" in letter.read_bytes()


def test_export_model_rejects_an_unknown_pdf_option(tmp_path):
    """Silently ignoring one would print the wrong page with nothing to
    explain it -- which is exactly how OpenSCAD's own `children(separate=)`
    trap works."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError, export_model

    src = tmp_path / "flat.scad"
    src.write_text("square(10);")
    ev = Evaluator()
    ev.evaluate(str(src), {})
    with pytest.raises(EvalError, match="unknown pdf option"):
        export_model(str(tmp_path / "x.pdf"), ev.geometry, pdf_options={"papersize": "a4"})
    with pytest.raises(EvalError, match="unknown paper-size"):
        export_model(str(tmp_path / "x.pdf"), ev.geometry, pdf_options={"paper-size": "a2"})


def test_list_fonts_reports_specs_that_actually_resolve(tmp_path):
    """The list exists so a name can be pasted into font=.

    Read from the evaluator's own FreeType index, not the windowing
    toolkit's -- a system font database names faces differently, which is
    the whole reason BelfrySCAD #379 asked for a list.
    """
    from openscad_cpp_evaluator import Evaluator, list_fonts

    fonts = list_fonts()
    assert fonts, "no fonts at all, not even the bundled ones"
    for f in fonts:
        assert set(f) == {"family", "style", "spec", "path"}

    bundled = {f["style"]: f for f in fonts if f["family"] == "Liberation Sans"}
    assert {"Regular", "Bold", "Italic", "Bold Italic"} <= set(bundled)
    # Regular is written as the bare family: printing the longer form for
    # it would teach the wrong habit.
    assert bundled["Regular"]["spec"] == "Liberation Sans"
    assert bundled["Bold"]["spec"] == "Liberation Sans:style=Bold"

    # ... and every spec resolves to the face it names.
    src = tmp_path / "fonts.scad"
    src.write_text("".join(
        f'echo(fontmetrics(10, "{bundled[style]["spec"]}").font.style);\n'
        for style in ("Regular", "Bold", "Italic", "Bold Italic")))
    echoes = []
    Evaluator(echo_fn=echoes.append).evaluate(str(src), {})
    assert echoes == ['ECHO: "Regular"', 'ECHO: "Bold"', 'ECHO: "Italic"', 'ECHO: "Bold Italic"']


def test_split_colors_chooses_single_or_multi_material(tmp_path):
    """Same two-hand-written-parameter-lists trap as split_components."""
    from openscad_cpp_evaluator import Evaluator, export_model

    src = tmp_path / "two.scad"
    src.write_text('color("red") cube(10); color("blue") translate([12,0,0]) cube(10);')
    ev = Evaluator()
    ev.evaluate(str(src), {})

    def objects_in(path, **kwargs):
        import zipfile
        export_model(str(path), ev.geometry, **kwargs)
        with zipfile.ZipFile(path) as z:
            return z.read("3D/3dmodel.model").decode().count("<object ")

    # Multi-material (the default): one object per colour for the slicer.
    assert objects_in(tmp_path / "multi.3mf") == 2
    # Single-material: one solid, colours irrelevant.
    assert objects_in(tmp_path / "single.3mf", split_colors=False) == 1


def test_strict_commas_reaches_the_parser(tmp_path):
    """Evaluator.evaluate(strict_commas=True) must survive both hand-written
    parameter lists -- the facade's and the nanobind binding's. The last
    argument added this way was dropped by the facade and no C++ test could
    see it (see test_export_model_facade_accepts_split_components)."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError

    rejected = tmp_path / "call.scad"
    rejected.write_text("cube(1,);\n")
    accepted = tmp_path / "list.scad"
    accepted.write_text("a = [2, 4,];\ncube(a[0]);\n")

    # Off by default: both parse, as they do in current OpenSCAD.
    Evaluator(echo_fn=lambda _m: None).evaluate(str(rejected), {})
    Evaluator(echo_fn=lambda _m: None).evaluate(str(accepted), {})

    # On: a call's trailing comma is a syntax error, a list literal's is not
    # -- 2021.01 accepted the list.
    with pytest.raises(EvalError):
        Evaluator(echo_fn=lambda _m: None).evaluate(str(rejected), {}, strict_commas=True)
    Evaluator(echo_fn=lambda _m: None).evaluate(str(accepted), {}, strict_commas=True)


def test_strict_commas_does_not_leak_between_evaluations(tmp_path):
    """The parser mode is a scope object; a strict parse must not leave it on
    for the next caller."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError

    src = tmp_path / "call.scad"
    src.write_text("cube(1,);\n")
    with pytest.raises(EvalError):
        Evaluator(echo_fn=lambda _m: None).evaluate(str(src), {}, strict_commas=True)
    Evaluator(echo_fn=lambda _m: None).evaluate(str(src), {})   # must not raise


def test_coverage_reports_statements_arms_and_bodies():
    path = _write("""
        function f(x) = x > 0 ? 1 : 2;
        module used() { cube(1); }
        module unused() { sphere(1); }
        a = f(1);
        used();
    """)
    ev = Evaluator(coverage=True)
    ev.evaluate(path, generate=False)
    result = ev.coverage_result
    assert set(result) == {"spans", "files", "total"}
    spans = result["spans"]
    assert isinstance(spans, list) and spans
    (summary,) = result["files"]
    assert summary["bodies"] == 3 and summary["bodies_hit"] == 2
    assert summary["branches"] == 2 and summary["branches_hit"] == 1
    assert summary["branch_percent"] == 50.0
    assert summary["spans"] == summary["statements"] + summary["bodies"] + 2
    assert 0 < summary["percent"] < 100
    assert result["total"]["spans"] == summary["spans"]
    assert {s["kind"] for s in spans} == {"statement", "branch", "body"}
    by = {(s["line"], s["kind"], s["column"]): s["hits"] for s in spans}
    bodies = {line: hits for (line, kind, _), hits in by.items() if kind == "body"}
    assert bodies[2] == 1 and bodies[3] == 1 and bodies[4] == 0
    branches = sorted(hits for (_, kind, _), hits in by.items() if kind == "branch")
    assert branches == [0, 1]          # the false arm never, the true arm once
    assert all(k in spans[0] for k in ("origin", "line", "column", "start", "end", "kind", "arm", "hits"))
    assert Evaluator().coverage_result is None
    off = Evaluator(); off.evaluate(path, generate=False)
    assert off.coverage_result is None


def test_keep_minuend_color_paints_cut_faces_with_the_minuend(tmp_path):
    src = tmp_path / "keep.scad"
    src.write_text('difference() { color("orange") cube(20, center=true);'
                   ' color("cyan") cylinder(30, r=8, center=true, $fn=24); }')
    plain, _ = Evaluator().evaluate(str(src), {})
    assert plain[0].tri_colors is not None            # orange faces and cyan cut faces
    kept, _ = Evaluator(keep_minuend_color=True).evaluate(str(src), {})
    assert kept[0].tri_colors is None                 # one colour: the minuend's
    assert all(abs(a - b) < 1e-3 for a, b in zip(kept[0].color[:3], (1.0, 0.647, 0.0)))


def _innermost_in(chain, path):
    """What a front end does: the deepest frame it can actually show."""
    for f in chain:
        if os.path.realpath(f.origin) == os.path.realpath(path):
            return f
    return None


def test_call_sites_is_the_whole_chain_library_frames_included(tmp_path):
    """The chain is NOT filtered to the running script.

    Someone debugging the library wants to step into it, so the evaluator
    records every frame and leaves the choice of level to the caller.
    """
    import openscad_cpp_evaluator as E

    lib = tmp_path / "MYLIB"
    lib.mkdir()
    (lib / "std.scad").write_text(
        "module boxy(s) { cube(s); }\n"
        "module wrapped(s) { boxy(s); }\n"
    )
    script = tmp_path / "m.scad"
    src = 'include <MYLIB/std.scad>\nwrapped(10);\n'
    script.write_text(src)

    old = os.environ.get("OPENSCADPATH")
    os.environ["OPENSCADPATH"] = str(tmp_path)
    try:
        ev = E.Evaluator()
        _bodies, id_to_node = ev.evaluate(str(script), {})
    finally:
        if old is None:
            os.environ.pop("OPENSCADPATH", None)
        else:
            os.environ["OPENSCADPATH"] = old

    assert id_to_node, "the script builds geometry"
    for node in id_to_node.values():
        chain = node.call_sites
        assert chain, "library-built geometry has a chain"
        origins = [os.path.realpath(f.origin) for f in chain]
        # Both layers of the library are present...
        assert os.path.realpath(str(lib / "std.scad")) in origins
        # ...and so is the user's own call, further out.
        assert os.path.realpath(str(script)) in origins
        # innermost-first: the library frame comes before the script's
        assert origins.index(os.path.realpath(str(lib / "std.scad"))) < \
               origins.index(os.path.realpath(str(script)))
        # node.call_site is just the innermost, for a caller that does not care
        assert node.call_site is chain[0]


def test_a_front_end_picks_the_last_frame_in_the_running_script(tmp_path):
    """The default a picker wants: the deepest frame the user wrote."""
    import openscad_cpp_evaluator as E

    lib = tmp_path / "MYLIB"
    lib.mkdir()
    (lib / "std.scad").write_text("module boxy(s) { cube(s); }\n")
    script = tmp_path / "n.scad"
    src = ("include <MYLIB/std.scad>\n"
            "module inner() { boxy(8); }\n"
            "module outer() { inner(); }\n"
            "outer();\n")
    script.write_text(src)

    old = os.environ.get("OPENSCADPATH")
    os.environ["OPENSCADPATH"] = str(tmp_path)
    try:
        ev = E.Evaluator()
        _bodies, id_to_node = ev.evaluate(str(script), {})
    finally:
        if old is None:
            os.environ.pop("OPENSCADPATH", None)
        else:
            os.environ["OPENSCADPATH"] = old

    assert id_to_node
    for node in id_to_node.values():
        frame = _innermost_in(node.call_sites, str(script))
        assert frame is not None
        text = src[frame.start_offset:frame.end_offset]
        assert text.startswith("boxy(8)"), f"got {text!r}, wanted the innermost user call"


def test_module_and_function_frames_are_distinguished(tmp_path):
    """A function frame has no geometry of its own, so a gizmo declines it."""
    import openscad_cpp_evaluator as E

    script = tmp_path / "f.scad"
    script.write_text("function dbl(x) = x * 2;\n"
                      "module boxy(s) { cube(dbl(s)); }\n"
                      "boxy(4);\n")
    ev = E.Evaluator()
    _bodies, id_to_node = ev.evaluate(str(script), {})
    assert id_to_node
    for node in id_to_node.values():
        assert all(isinstance(f.is_module, bool) for f in node.call_sites)
        assert any(f.is_module for f in node.call_sites), "boxy() is a module frame"

def test_top_level_geometry_has_no_call_site():
    """Nothing to redirect to: `position` is already the user's own node."""
    import openscad_cpp_evaluator as E
    p = os.path.join(tempfile.gettempdir(), "toplevel_call_site.scad")
    with open(p, "w") as f:
        f.write("cube(10);\n")
    ev = E.Evaluator()
    _bodies, id_to_node = ev.evaluate(p, {})
    assert id_to_node
    for node in id_to_node.values():
        assert node.call_site is None
        assert os.path.realpath(node.position.origin) == os.path.realpath(p)


SVG_FILTER = """<svg xmlns="http://www.w3.org/2000/svg" width="100" height="100" viewBox="0 0 100 100">
  <g id="grp" transform="translate(10,0)">
    <rect id="inner" class="cut outline" x="0" y="0" width="20" height="10"/>
  </g>
  <rect id="other" class="outline" x="50" y="50" width="10" height="10"/>
</svg>"""


def _svg_counts(tmp_path, args):
    """(count, messages) for the region import() returns.

    echo_fn receives warnings as well as echoes, so the ECHO line has to be
    picked out rather than assumed to be first -- a filter that misses warns
    before it echoes."""
    svg = tmp_path / "f.svg"
    svg.write_text(SVG_FILTER)
    scad = tmp_path / "f.scad"
    # as_posix: a Windows path's backslashes would be escapes in a .scad string.
    scad.write_text(f'echo(n = len(import("{svg.as_posix()}"{args})));\n')
    msgs = []
    Evaluator(echo_fn=msgs.append).evaluate(str(scad), generate=False)
    echoes = [m for m in msgs if m.startswith("ECHO:")]
    assert len(echoes) == 1, msgs
    return int(echoes[0].split("=")[1]), msgs


def test_svg_import_filters_by_id(tmp_path):
    assert _svg_counts(tmp_path, "")[0] == 2
    assert _svg_counts(tmp_path, ', id = "inner"')[0] == 1
    assert _svg_counts(tmp_path, ', id = "grp"')[0] == 1


def test_svg_import_filters_by_class(tmp_path):
    """A class is a space-separated list, so this is membership."""
    assert _svg_counts(tmp_path, ', class = "cut"')[0] == 1
    assert _svg_counts(tmp_path, ', class = "outline"')[0] == 2
    assert _svg_counts(tmp_path, ', class = "out"')[0] == 0


def test_svg_filter_miss_imports_nothing_and_warns(tmp_path):
    """Not a fall-back to the whole drawing -- that would be wrong geometry
    with nothing said about it."""
    count, msgs = _svg_counts(tmp_path, ', id = "nosuch"')
    assert count == 0
    assert any("did not match anything" in m for m in msgs), msgs


def test_svg_class_is_feature_detectable(tmp_path):
    scad = tmp_path / "f.scad"
    scad.write_text('echo(v = supported_feature("svg-class"));\n')
    out = []
    Evaluator(echo_fn=out.append).evaluate(str(scad), generate=False)
    assert "1" in out[0], out


def _picked_text(tmp_path, src, cache=None, name="s.scad"):
    """What a click on each body would select: the source text its run IDs
    map to, per body, in body order."""
    script = tmp_path / name
    script.write_text(src)
    ev = Evaluator(manifold_cache=cache) if cache else Evaluator()
    bodies, id_to_node = ev.evaluate(str(script), {})
    out = []
    for b in bodies:
        ids = [int(i) for i in b.body.to_mesh().run_original_id]
        out.append([src[id_to_node[i].position.start_offset:id_to_node[i].position.end_offset]
                    if i in id_to_node else None for i in ids])
    return out


def test_a_2d_shape_can_be_picked_back_to_its_source(tmp_path):
    """A CrossSection carries no run IDs, so a 2D shape's preview slab used
    to map to no node at all and could not be selected (BelfrySCAD's
    extrude gizmo needs exactly that)."""
    picked = _picked_text(tmp_path, "square(3);\ncircle(4);\n")
    assert picked == [["square(3);"], ["circle(4);"]]


def test_a_transform_keeps_the_2d_shape_it_moved(tmp_path):
    picked = _picked_text(tmp_path, "translate([10, 0]) circle(4);\n")
    assert len(picked) == 1 and picked[0][0] is not None
    assert picked[0][0].startswith("circle(4)") or picked[0][0].startswith("translate")


def test_a_2d_union_is_its_own_shape(tmp_path):
    src = "union() { square(3); circle(4); }\n"
    assert _picked_text(tmp_path, src) == [[src.strip()]]


def test_a_cached_2d_shape_is_picked_as_a_solid_would_be(tmp_path):
    """A cache hit restamps IDs; a 2D shape's must follow, or the second
    render of an unchanged script loses every 2D selection. It follows the
    same rule a solid's runs do: the node inside the reused subtree that
    made it, as an uncached render would say (BelfrySCAD #1123) -- not the
    whole translate() statement, which is what it used to fall back to."""
    def two_renders(src):
        cache = ManifoldCache()
        return _picked_text(tmp_path, src, cache), _picked_text(tmp_path, src, cache)

    flat = two_renders("square(3);\ntranslate([10, 0]) circle(4);\n")
    solid = two_renders("cube(3);\ntranslate([10, 0, 0]) sphere(4);\n")
    assert all(t is not None for render in flat for body in render for t in body)
    assert flat[1] == [["square(3);"], ["circle(4);"]]
    assert solid[1] == [["cube(3);"], ["sphere(4);"]]


def test_a_viewer_can_ask_for_a_thin_2d_slab_and_export_keeps_1(tmp_path):
    """flat_preview_height thins the DISPLAYED slab only: a 2D-only script
    exports that slab, and it has to stay the reference's 1 unit."""
    import openscad_cpp_evaluator as E
    script = tmp_path / "flat.scad"
    script.write_text("square(10);\n")

    def z_extent(bodies):
        verts = bodies[0].body.to_mesh().vert_properties
        return float(verts[:, 2].max() - verts[:, 2].min())

    default = E.Evaluator()
    assert abs(z_extent(default.evaluate(str(script), {})[0]) - 1.0) < 1e-9
    thin = E.Evaluator(flat_preview_height=0.01)
    bodies, id_to_node = thin.evaluate(str(script), {})
    assert abs(z_extent(bodies) - 0.01) < 1e-9
    assert id_to_node, "still pickable"
    # The slab is for display only. A 2D-only model is not a 3D object to a
    # mesh export -- OpenSCAD refuses it, and so does this -- while a 2D
    # format writes its real contours.
    import pytest
    with pytest.raises(Exception, match="not a 3D object"):
        E.export_model(str(tmp_path / "flat.off"), thin.geometry)
    svg = tmp_path / "flat.svg"
    E.export_model(str(svg), thin.geometry)
    assert "<path" in svg.read_text()


def test_parsing_from_two_threads_at_once_is_safe(tmp_path):
    """BelfrySCAD's render worker parses its file (`parse`) while the UI
    thread parses the buffer for the Customizer (`parse_ast_string`); the
    parser's flex scanner is global state, and the two used to collide --
    an intermittent 0xC0000005 on Windows. The parser now serialises it
    (openscad_cpp_parser #12). Run in a subprocess, since the failure mode
    is a crash, not an exception."""
    import subprocess
    code = r'''
import sys, threading
from openscad_cpp_evaluator import parse, parse_ast_string
path = sys.argv[1]
errors = []
def by_path():
    try:
        for _ in range(300): parse(path)
    except Exception as e: errors.append(repr(e))
def by_string():
    try:
        for i in range(300):
            ast = parse_ast_string("a%d = [1, 2, 3];\nb = a%d;\n" % (i, i))
            assert len(ast) == 2, ast
    except Exception as e: errors.append(repr(e))
threads = [threading.Thread(target=f) for f in (by_path, by_string, by_path, by_string)]
for t in threads: t.start()
for t in threads: t.join()
print("errors:", errors); sys.exit(1 if errors else 0)
'''
    src = tmp_path / "m.scad"
    src.write_text("".join(f"x{i} = [{i}, {i} + 1, \"s{i}\"];\n" for i in range(200)))
    r = subprocess.run([sys.executable, "-c", code, str(src)], capture_output=True, text=True, timeout=300)
    assert r.returncode == 0, (r.returncode, r.stdout[-500:], r.stderr[-1500:])


def test_a_cancel_signal_stops_a_silent_script_from_another_thread(tmp_path):
    """#554: a script that prints nothing never reaches a host's echo
    callback, the only place Cancel could act before. CancelSignal.request()
    reaches the evaluator directly; evaluate() releases the GIL, so the
    requesting thread gets to run while it works."""
    import threading
    import time
    from openscad_cpp_evaluator import CancelSignal, EvalError
    src = tmp_path / "silent.scad"
    src.write_text("function f(n) = n <= 0 ? 0 : 1 + f(n - 1);\n"
                   "x = [for (i = [0:99999], j = [0:9999]) f(20)];\n")
    signal = CancelSignal()
    threading.Timer(0.1, signal.request).start()
    t0 = time.perf_counter()
    try:
        Evaluator(cancel_signal=signal).evaluate(str(src))
        raise AssertionError("expected EvalError")
    except EvalError as e:
        assert "Render cancelled" in str(e), e
    assert time.perf_counter() - t0 < 5


def test_no_break_space_in_code_is_whitespace_and_errors_stay_decodable(tmp_path):
    """U+00A0 and U+FEFF in code are whitespace, as in OpenSCAD (BelfrySCAD#679),
    and a parse error naming a non-ASCII character reaches Python as a
    readable EvalError -- it was `nanobind::str(): conversion error`, since
    the message quoted the character's first byte alone."""
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError

    ok = tmp_path / "nbsp.scad"
    ok.write_bytes(b"\xef\xbb\xbfcube(1);\xc2\xa0\nsphere(\xc2\xa02);\n")
    Evaluator(echo_fn=lambda _m: None).evaluate(str(ok), {})

    bad = tmp_path / "bad.scad"
    bad.write_bytes("cube(1) \u00e9;\n".encode("utf-8"))
    with pytest.raises(EvalError, match="unexpected character '\u00e9'"):
        Evaluator(echo_fn=lambda _m: None).evaluate(str(bad), {})


def main():
    """`python tests/test_python_bindings.py` -- how cibuildwheel runs this
    file -- runs the whole file under pytest. It used to loop over the test_
    functions itself, from a main() placed part-way down: every test defined
    below that point (37 of them, every export test included) never ran in a
    wheel build, and the ones that take tmp_path could not have."""
    import pytest

    sys.exit(pytest.main([__file__, "-q"]))


if __name__ == "__main__":
    main()


def test_export_of_an_empty_model_uses_openscads_words(tmp_path):
    import pytest
    from openscad_cpp_evaluator import Evaluator, EvalError, export_model

    src = tmp_path / "empty.scad"
    src.write_text("x = 1;")
    ev = Evaluator()
    ev.evaluate(str(src), {})
    with pytest.raises(EvalError, match=r"Current top level object is empty\."):
        export_model(str(tmp_path / "empty.stl"), ev.geometry)
    with pytest.raises(EvalError, match=r"Current top level object is not a 2D object\."):
        export_model(str(tmp_path / "empty.svg"), ev.geometry)


def test_profile_time_microseconds_reach_python_as_utf8(tmp_path):
    """MSVC without /utf-8 wrote the µ as a lone cp1252 byte, and the echo
    failed to decode, aborting the script (BelfrySCAD #883's CI)."""
    out = _echoes(tmp_path, 'x = profile_time("t") 1;\n')
    assert any("µs" in e or " ms" in e for e in out), out


def test_offset3d_hook_offsets_a_cube():
    # The 3D offset's test hook (flat lists in and out), as its suites use it.
    from openscad_cpp_evaluator import _offset3d
    V = [x for i in range(8) for x in ((i & 1) * 10.0, (i >> 1 & 1) * 10.0, (i >> 2 & 1) * 10.0)]
    T = [0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4,
         2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5]
    for mode, d, want in (("delta", 1, 1728), ("chamfer", 1, 1661 + 1 / 3), ("delta", -1, 512)):
        verts, tris = _offset3d(V, T, d, mode)
        P = [verts[i:i + 3] for i in range(0, len(verts), 3)]
        vol = sum(a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                  + a[2] * (b[0] * c[1] - b[1] * c[0])
                  for a, b, c in ((P[tris[i]], P[tris[i + 1]], P[tris[i + 2]])
                                  for i in range(0, len(tris), 3))) / 6
        assert abs(vol - want) < 1e-5 * want, (mode, d, vol)


def test_a_cache_hit_keeps_each_part_of_a_module_on_its_own_line(tmp_path):
    """BelfrySCAD #1123: a module's parts keep their own lines and call
    chains when the module comes back from the cache.

    The second render's `part2()` is a whole-subtree cache hit. It used to
    attribute every body to the hit node itself -- the `part2();` call --
    with no chain, so from the second render on nothing inside a module
    could be selected and the call trace held a single line.
    """
    script = tmp_path / "m.scad"
    script.write_text(
        "module part2() {\n"                   # 1
        "    cube([10, 10, 60]);\n"            # 2
        "    translate([10, 5, 2]) cube(5);\n" # 3
        "}\n"                                  # 4
        "cube([50, 50, 2]);\n"                 # 5
        "part2();\n"                           # 6
        "part2();\n"                           # 7: a hit within the render too
    )

    def attribution(id_to_node):
        return sorted((n.position.line, tuple(f.line for f in n.call_sites))
                      for n in id_to_node.values())

    cache = ManifoldCache()
    _, first = Evaluator(manifold_cache=cache).evaluate(str(script), {})
    _, second = Evaluator(manifold_cache=cache).evaluate(str(script), {})
    _, uncached = Evaluator().evaluate(str(script), {})
    want = [(2, (6,)), (2, (7,)), (3, (6,)), (3, (7,)), (5, ())]
    assert attribution(uncached) == want
    assert attribution(first) == want
    assert attribution(second) == want


def test_include_and_use_are_names_unless_a_file_follows(tmp_path):
    """BelfrySCAD #1138: as in OpenSCAD, `include`/`use` are keywords only
    before a `<`, so a parameter may be named either. A failed parse also
    used to leave the next one reading `<...>` in a comment as a file name."""
    bad = tmp_path / "bad.scad"
    bad.write_text("include")
    with pytest.raises(Exception):
        Evaluator().evaluate(str(bad), {})
    script = tmp_path / "m.scad"
    script.write_text(
        "// Author <someone@example.com>\n"
        "module m(include = undef, use = 2) if (include) cube(use);\n"
        "m(include = true);\n"
    )
    _, id_to_node = Evaluator().evaluate(str(script), {})
    assert [n.position.line for n in id_to_node.values()] == [2]


def test_mesh_functions_refuse_a_triangle_past_the_vertices():
    # They index vertices by each triangle's entries with no checks of their
    # own: an index past the vertices read out of bounds (audit F-bc15446abb).
    import pytest
    from openscad_cpp_evaluator import _offset3d, check_mesh, strip_slivers
    V = [0, 0, 0, 1, 0, 0, 0, 1, 0]
    for call in (lambda: check_mesh(V, [0, 1, 1_000_000]),
                 lambda: strip_slivers(V, [0, 1, 3]),
                 lambda: _offset3d(V, [0, 1, 3], 1.0, "delta"),
                 lambda: check_mesh(V, [0, 1])):
        with pytest.raises(ValueError):
            call()
