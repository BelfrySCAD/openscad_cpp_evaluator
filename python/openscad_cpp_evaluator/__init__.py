"""Python facade for the C++ OpenSCAD evaluator.

Mirrors the surface of BelfrySCAD's vendored `belfryscad.engine.evaluator`
so it can be swapped in with minimal call-site changes: `Evaluator`,
`ColoredBody`, `EvalError`, `to_renderable_bodies`.

The mesh boundary is arrays-only: each body carries a `_BodyShim` that quacks
like a manifold3d body (`.is_empty()` / `.to_mesh()`), so the renderer reads
`cb.body.to_mesh().vert_properties/tri_verts/run_original_id/run_index`
exactly as before -- no cross-module Manifold objects are ever exchanged.
"""
from dataclasses import dataclass, field
from typing import Optional

from . import _openscad_cpp_evaluator as _ext
from ._openscad_cpp_evaluator import CancelSignal, FastContinueSignal, ManifoldCache

__all__ = [
    "Evaluator", "ColoredBody", "EvalError", "ParseError", "OscObject", "parse", "to_renderable_bodies",
    "ManifoldCache", "CallSiteProfile", "ProfileResult", "format_csg_tree", "bodies_from_dicts",
    "CancelSignal", "FastContinueSignal", "parse_ast", "parse_ast_string", "format_source",
    "check_mesh", "strip_slivers",
    "export_model", "export_extensions", "list_fonts",
]


class EvalError(Exception):
    """Raised for an OpenSCAD evaluation error (assert, type error, etc.)."""


class ParseError(Exception):
    """Raised for a syntax error. `str()` is the caret-pointing diagnostic
    ("Syntax error in {origin} at line L, column C:\\n..."), matching the
    format the editor's error-marking already parses."""


class _Position:
    """Duck-types the parser's node.position for completion / go-to-def."""
    __slots__ = ("line", "column", "origin", "start_offset", "end_offset")

    def __init__(self, line, column, origin, start_offset, end_offset):
        self.line = line
        self.column = column
        self.origin = origin
        self.start_offset = start_offset
        self.end_offset = end_offset


class _DeclNode:
    __slots__ = ("name", "position", "call_sites")

    def __init__(self, name, position, call_sites=()):
        self.name = name
        self.position = position
        #: For a geometry node: the whole call chain behind it, INNERMOST
        #: frame first, each a `_CallFrame`. Empty for geometry written at
        #: top level, where `position` is already the user's own source.
        #:
        #: `position` names the node that PRODUCED the geometry, which for
        #: anything a library builds is inside that library -- a plain
        #: `cube(10)` lands in BOSL2's builtins.scad once BOSL2 is included.
        #: A caller that wants a line to show the user walks this and picks
        #: the level it can display: the last frame in the running script
        #: for an ordinary pick, a deeper one for someone reading the
        #: library itself. Library frames are included deliberately.
        self.call_sites = tuple(call_sites)

    @property
    def call_site(self):
        """The innermost frame, or None. Convenience for a caller that does
        not care about the chain."""
        return self.call_sites[0] if self.call_sites else None


class _CallFrame(_Position):
    """One call in a chain: a position, plus whether it is a MODULE call.

    A function frame (`_find_anchor`, an `assert`) has no geometry of its
    own to drag, so a gizmo should decline it even though it is worth
    showing.
    """
    __slots__ = ("is_module",)

    def __init__(self, line, column, origin, start_offset, end_offset, is_module):
        super().__init__(line, column, origin, start_offset, end_offset)
        self.is_module = is_module


class OscObject:
    """OpenSCAD ``object()`` value: an ordered string-keyed map. Interface-
    compatible with BelfrySCAD's own OscObject (`.data` / `.items()` / `.get`
    / iteration), so the debugger's value formatters and viewers accept it."""
    __slots__ = ("data",)

    def __init__(self, data):
        self.data = dict(data)

    def __iter__(self):
        return iter(self.data)  # keys, insertion order

    def __len__(self):
        return len(self.data)

    def get(self, key):
        return self.data.get(key)

    def items(self):
        return self.data.items()

    def keys(self):
        return self.data.keys()

    def __repr__(self):
        return f"OscObject({self.data!r})"


class _ScadValue:
    """Display wrapper for values with no direct Python analog (ranges,
    function literals): carries the OpenSCAD source text so the debugger's
    ``_fmt`` shows it cleanly via ``str()``."""
    __slots__ = ("text",)

    def __init__(self, text):
        self.text = text

    def __str__(self):
        return self.text

    def __repr__(self):
        return self.text


class RootScope:
    """Mirrors the parser's root Scope surface the editor uses: `.variables`/
    `.functions`/`.modules` name dicts (for completion) and `lookup_*`
    (for go-to-definition, returning a node with `.position`)."""

    def __init__(self, decls):
        self.variables = {}
        self.functions = {}
        self.modules = {}
        tables = {"variable": self.variables, "function": self.functions, "module": self.modules}
        for ns, name, start, end, line, column, origin in decls:
            tables[ns][name] = _DeclNode(name, _Position(line, column, origin, start, end))

    def lookup_variable(self, name):
        return self.variables.get(name)

    def lookup_function(self, name):
        return self.functions.get(name)

    def lookup_module(self, name):
        return self.modules.get(name)


class _CSGNode:
    """One resolved (and, after evaluate(), generated) node in the CSG tree --
    mirrors the reference's CSGNode dataclass. `bodies` is always empty since
    v1.17.0: an inner node's bodies are released as soon as its parent has
    consumed them, and converting every node's mesh to numpy on every
    evaluate() was work nothing read (format_csg_tree() prints structure,
    not geometry; the rendered bodies come back separately). `params` is
    plain Python data (numbers/strings/bools/lists/dicts/OscObject; a list too
    long for format_csg_tree to print is an _ElidedList of its length), never an
    AST pointer -- eagerly converted, no lifetime tie to the Evaluator that
    produced it. Used by format_csg_tree(); not otherwise part of the public
    API surface (no generate_tree()-on-a-subset support yet -- see the
    reference's own "Phase 3" partial-render note, not implemented here)."""
    __slots__ = ("kind", "params", "bodies", "is_builtin", "children")

    def __init__(self, kind, params, bodies, is_builtin, children):
        self.kind = kind
        self.params = params
        self.bodies = bodies_from_dicts(bodies)
        self.is_builtin = is_builtin
        self.children = children


@dataclass
class CallSiteProfile:
    """Aggregated profiling data for one call site. Mirrors the reference's
    CallSiteProfile -- see ProfileResult's own docstring."""
    kind: str            # "module" | "child" | "function"
    name: str
    caller_name: str
    call_origin: str
    call_line: int
    call_column: int
    decl_origin: str
    decl_line: int
    call_count: int = 0
    self_time: float = 0.0
    cumulative_time: float = 0.0


@dataclass
class ProfileResult:
    """Whole-evaluate() profiling summary, populated when Evaluator(profile=True).
    `resolve_time` always equals sum(s.self_time for s in call_sites) +
    `unattributed_time`, so a UI's percentages honestly sum to 100%. Mirrors
    the reference's ProfileResult."""
    call_sites: list
    resolve_time: float
    generate_time: float
    total_time: float
    unattributed_time: float
    # Calling-context tree: a flat list of dicts, paths[0] the <toplevel>
    # root, linked by `parent`/`children` INDICES into this same list.
    #
    # Where call_sites aggregates a site over every path that reached it,
    # each node here is one call site on ONE path -- so `cuboid` called
    # from `bracket` and from `rail` are separate nodes with their own
    # times, and a report can say what a particular path cost rather than
    # only what a name cost in total.
    #
    # Keys: parent, children, kind, name, call_origin, call_line,
    # decl_origin, decl_line, call_count, self_time, cumulative_time.
    #
    # Recursion is folded: re-entering a site already on the path reuses
    # that node (call_count rises) instead of unrolling a node per level.
    # Defaults to empty so a ProfileResult built by older code still
    # constructs.
    paths: list = field(default_factory=list)


class _ElidedList:
    """A _CSGNode.params list longer than _summarize_param shows, kept as its
    length only (see paramToPy, bindings/module.cpp)."""
    __slots__ = ("n",)

    def __init__(self, n):
        self.n = n

    def __len__(self):
        return self.n


def _summarize_param(value, max_items: int = 6, max_len: int = 40) -> str:
    """Compact one-line repr for a _CSGNode.params value, used by
    format_csg_tree -- collapses long lists/dicts (e.g. polyhedron points,
    imported STL verts, surface() height grids) to "<... of N>" instead of
    dumping them in full. Mirrors the reference's _summarize_param."""
    import numpy as np
    if isinstance(value, np.ndarray):
        value = value.tolist()
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, _ElidedList):
        return f"<list of {len(value)}>"
    if isinstance(value, (list, tuple)):
        if len(value) > max_items:
            kind = "tuple" if isinstance(value, tuple) else "list"
            return f"<{kind} of {len(value)}>"
        return "[" + ", ".join(_summarize_param(v) for v in value) + "]"
    if isinstance(value, dict):
        if len(value) > max_items:
            return f"<dict of {len(value)}>"
        return "{" + ", ".join(f"{k!r}: {_summarize_param(v)}" for k, v in value.items()) + "}"
    text = repr(value)
    return text if len(text) <= max_len else text[:max_len - 1] + "…"


# Params keys never shown in format_csg_tree's per-node summary, regardless
# of kind -- pure internal bookkeeping or already represented structurally
# elsewhere in the tree. Mirrors the reference's _DUMP_HIDDEN_PARAM_KEYS.
_DUMP_HIDDEN_PARAM_KEYS = frozenset(
    {"color", "op", "name", "group_sizes", "empty_is_a_group", "background_stmt",
     "m", "remove", "$disc"})

# Auto-generated tessellation data (not user-authored) for every kind except
# polyhedron, where the equivalent data *is* the user's own points/faces.
# Mirrors the reference's _DUMP_TESSELLATION_KEYS.
_DUMP_TESSELLATION_KEYS = frozenset({"verts", "tris", "tri_arr"})

# Display-only key renames. Mirrors the reference's _DUMP_KEY_RENAMES.
_DUMP_KEY_RENAMES = {"segs": "$fn"}


def _format_call_args(args: dict) -> str:
    """Render a resolved-args-shaped dict ({0: v0, 1: v1, 'name': v, ...} --
    positional args keyed by index, named args keyed by name) as OpenSCAD
    call-argument syntax. Mirrors the reference's _format_call_args."""
    parts = []
    for k, v in args.items():
        if isinstance(k, int):
            parts.append(_summarize_param(v))
        else:
            parts.append(f"{k}={_summarize_param(v)}")
    return ", ".join(parts)


def format_csg_tree(tree: list, indent: int = 0) -> str:
    """Human-readable recursive dump of a resolved CSG tree (list of
    _CSGNode) -- kind and a compact params summary. Used by a "Dump CSG Tree
    to Console" command. Mirrors the reference's format_csg_tree, including
    its indent-offset convention (+1 unit for every non-root line) and its
    deliberate omission of a generated-body count (a ManifoldCache hit skips
    recursing into that ancestor's children entirely -- see
    _DUMP_HIDDEN_PARAM_KEYS's neighboring reference doc comment for the full
    rationale)."""
    lines = []
    pad = "  " * (indent + 1) if indent > 0 else ""
    for node in tree:
        shown = {
            k: v for k, v in node.params.items()
            if k not in _DUMP_HIDDEN_PARAM_KEYS
            and not (k in _DUMP_TESSELLATION_KEYS and node.kind != "polyhedron")
        }
        parts = [
            _format_call_args(v) if k == "args" and isinstance(v, dict)
            else f"{_DUMP_KEY_RENAMES.get(k, k)}={_summarize_param(v)}"
            for k, v in shown.items()
        ]
        params_str = ", ".join(parts)
        lines.append(f"{pad}{node.kind}({params_str})")
        if node.children:
            lines.append(format_csg_tree(node.children, indent + 1))
    return "\n".join(lines)


def parse(path: str) -> RootScope:
    """Parse a .scad file with the C++ parser; return its root scope (top-level
    declarations) for the editor. Raises ParseError on a syntax error."""
    try:
        decls = _ext.parse_decls(path)
    except Exception as e:
        raise ParseError(str(e)) from e
    return RootScope(decls)


def strip_slivers(verts, tris):
    """Remove zero-area faces and repair the T-joints removal exposes.

    A sliver's three vertices are collinear, so one lies between the other
    two. Dropping the face leaves that middle vertex on the interior of the
    neighbour's edge, and the two sides no longer share an edge -- which
    reads as a hole. Splitting the neighbour there restores the match
    without moving any geometry.

    Returns (verts, tris, report).
    """
    return _ext.strip_slivers([float(v) for v in verts], [int(t) for t in tris])


def export_model(path: str, geometry, format: str = "", ascii_stl: bool = False,
                 strip_slivers: bool = True, split_components: bool = False,
                 split_colors: bool = True,
                 svg_fill: bool = False, svg_fill_color: str = "white",
                 svg_stroke: bool = True, svg_stroke_color: str = "black",
                 svg_stroke_width: float = 0.35, pdf_options: dict | None = None,
                 pov_camera=None) -> list:
    """Write `geometry` to `path`. Returns the warnings to surface.

    `geometry` is the handle an Evaluator stashes on itself as
    `.geometry` -- the evaluated bodies, still on the C++ side. Export has
    to do real CSG (the implicit top-level union, the per-colour volume
    claim), and going through the flattened
    arrays the renderer gets would mean rebuilding every Manifold first:
    ~146ms on a 224k-triangle model, and Manifold's own provenance lost
    along the way.

    Format comes from the extension unless `format` overrides it. Warnings
    -- open shells, mesh problems, slivers removed -- are returned rather
    than logged so each front end can present them its own way. Nothing
    here refuses to write: a deliberately open surface is a legitimate
    export. Raises EvalError when there is no geometry, the format is
    unknown, or the file cannot be opened.

    `split_components` gives every disconnected piece its own object in the
    multi-object formats. Off by default, which is what OpenSCAD writes.

    `split_colors` (on by default) writes one object per colour -- what a
    MULTI-MATERIAL print wants, each colour being something the slicer
    assigns to a filament. Turn it off for a single-material print:
    everything welds into one solid, with no seams between colour regions
    and no per-triangle colour it has no use for.

    `.csg` writes the calls rather than the mesh, as OpenSCAD's own .csg
    does: OpenSCAD and FreeCAD both open it, and shapes stay exact.

    The `svg_*` arguments are OpenSCAD's `-O export-svg/...` set and apply
    to `.svg` only, which writes a 2D model at 1:1 in millimetres.
    `svg_stroke`/`svg_stroke_width` also pad the page, so they are not
    purely cosmetic. An `.svg` export of anything 3D raises, as OpenSCAD's
    does -- there is no projection to fall back on.

    `pdf_options` is a dict keyed the way OpenSCAD names its own
    `-O export-pdf/...` settings: `paper-size`, `orientation`,
    `show-scale`, `show-scale-message`, `show-grid`, `grid-size`,
    `show-filename`, `design-filename`, `fill`, `fill-color`, `stroke`,
    `stroke-color`, `stroke-width`, `add-meta-data`, `title`, `author`,
    `subject`, `keywords`. An unknown key raises rather than being
    ignored -- a silently dropped `paper-size` would print the wrong page
    size with nothing to explain it. `.pdf` is 2D-only like `.svg`, and
    centres the drawing on a fixed paper size instead of cutting the page
    to fit.

    `pov_camera` is `.pov`'s camera as eight numbers -- `$vpt` x, y, z,
    `$vpr` x, y, z, distance, field of view -- so a POV-Ray render frames
    what the viewport showed. None frames the model from its bounding box,
    as OpenSCAD does when it has no camera to pass.
    """
    try:
        return list(_ext.export_model(path, geometry, format, ascii_stl, strip_slivers,
                                       split_components, split_colors, svg_fill, svg_fill_color,
                                       svg_stroke, svg_stroke_color, svg_stroke_width,
                                       pdf_options, pov_camera))
    except Exception as e:
        raise EvalError(str(e)) from e


def list_fonts() -> list:
    """Every font `text()`/`textmetrics()`/`fontmetrics()` can resolve.

    A list of dicts with `family`, `style`, `spec` and `path`. `spec` is
    the exact string to put in `font=`, which is the point of asking:
    the name a system font dialog shows is often not the name OpenSCAD
    takes, and this list comes from the same FreeType index the text
    functions match against. `path` is `"<bundled>"` for the faces
    shipped with this package.

    Scans the system font directories, so it costs real time on a machine
    with many fonts -- call it when someone asks to see the list, not on
    a hot path.
    """
    return list(_ext.list_fonts())


def export_extensions() -> list:
    """The file extensions export_model understands, dot-prefixed.

    Asked of the extension rather than restated here. The hardcoded copy
    this replaces had already drifted: it was missing formats the C++
    writer table had gained, and nothing failed -- callers simply could
    not reach them.
    """
    return list(_ext.export_extensions())


def _offset3d(verts, tris, d, mode="delta", segs=24):
    """3D offset of one closed mesh, as offset() does it for a solid: flat
    vertex/triangle lists in, flat lists out. mode is "r", "delta" or
    "chamfer". A test hook for the offset's suites, not public API."""
    return _ext.offset3d([float(v) for v in verts], [int(t) for t in tris], float(d), mode, int(segs))


def check_mesh(verts, tris) -> dict:
    """Diagnose a triangle mesh against the manifoldness conditions.

    `verts` is a flat [x, y, z, ...] sequence, `tris` a flat index sequence.
    Returns a count per condition -- boundary_edges, non_manifold_edges,
    pinched_vertices, inconsistent_edges, degenerate_faces, duplicate_faces,
    unwelded_vertices -- plus watertight/manifold/orientable/ok and a
    one-line `summary`.

    The conditions are separate because they fail separately: a mesh can be
    watertight and still non-manifold, and one that is both can still be
    wound inconsistently.
    """
    return _ext.check_mesh([float(v) for v in verts], [int(t) for t in tris])


def parse_ast(path: str, include_comments: bool = False) -> list:
    """Parse a .scad file; return its AST as a list of plain nested dicts.

    Each node is `{"kind": str, "position": {...}, **fields}`, where fields
    are that kind's own (e.g. NumberLiteral has "val"; ModularCall has
    "name"/"arguments"/"children"). Child nodes nest as dicts, child lists
    as lists, and an absent optional child is None.

    `position` carries `start_offset`/`end_offset`, which is the point of
    this API: they let a caller slice the ORIGINAL source text of any
    subexpression and reuse it verbatim, instead of re-serialising a parsed
    value and losing how it was written (`1.500` -> `1.5`, `1e3` -> `1000`).

    This is a SNAPSHOT, not a view of live parser memory: it is safe to
    keep, mutate, share across threads, and outlive the parse. That costs
    one walk per call, which is why it is a separate entry point rather
    than something evaluate() always pays for.

    Raises ParseError on a syntax error.
    """
    try:
        return _ext.parse_ast(path, include_comments)
    except Exception as e:
        raise ParseError(str(e)) from e


def parse_ast_string(code: str, include_comments: bool = False) -> list:
    """As `parse_ast`, but parses a source string. `position.origin` is
    "<string>" for every node. Raises ParseError on a syntax error."""
    try:
        return _ext.parse_ast_string(code, include_comments)
    except Exception as e:
        raise ParseError(str(e)) from e


def format_source(code: str, indent: int = 4, include_comments: bool = True) -> str:
    """Reformat OpenSCAD source: parse it and print the AST back out.

    Wraps over-long argument lists and vector literals, puts a modifier's
    children on their own indented line, and preserves comments. Idempotent
    -- formatting already-formatted source returns it unchanged. Raises
    ParseError on a syntax error.

    This is the parser's own printer (`oscad::toOpenscad`), so an editor
    reformatting a selection does not need a second implementation guessing
    at the same grammar from a token stream.
    """
    try:
        return _ext.format_source(code, indent, include_comments)
    except Exception as e:
        raise ParseError(str(e)) from e


class _MeshShim:
    """Duck-types a manifold3d mesh: the four arrays the renderer reads."""
    __slots__ = ("vert_properties", "tri_verts", "run_original_id", "run_index", "num_prop")

    def __init__(self, d):
        self.vert_properties = d["vert_properties"]
        self.tri_verts = d["tri_verts"]
        self.run_original_id = d["run_original_id"]
        self.run_index = d["run_index"]
        self.num_prop = d["num_prop"]


class _BodyShim:
    """Duck-types a manifold3d Manifold for the renderer's read path."""
    __slots__ = ("_mesh",)

    def __init__(self, d):
        self._mesh = _MeshShim(d)

    def is_empty(self) -> bool:
        return self._mesh.tri_verts.shape[0] == 0

    def to_mesh(self) -> _MeshShim:
        return self._mesh


@dataclass
class ColoredBody:
    body: object                       # _BodyShim (3D mesh); C++ already extrudes 2D sections
    color: Optional[tuple]             # RGBA 0-1, or None to follow the theme
    section: object = None             # kept for API parity (always None here)
    flat_preview: bool = False
    tri_colors: Optional[object] = None  # (numTri, 4) float32 ndarray, real multi-color CSG merges only
    role: str = "normal"               # "normal" | "highlight" | "highlight_ghost" | "background" | "show_only"


def bodies_from_dicts(body_dicts) -> list:
    """Convert raw body-dicts (the shape both evaluate()/debug_evaluate() and
    a debug hook's `generate_partial()` callable return) to ColoredBody
    instances. Shared by Evaluator.evaluate() and a debug session's own live
    partial-render (see debug_evaluate()'s `generate_partial` hook kwarg,
    module.cpp) so both paths convert identically."""
    return [ColoredBody(_BodyShim(d), d["color"], None, d["flat_preview"], d.get("tri_colors"),
                         d.get("role", "normal")) for d in body_dicts]


class Evaluator:
    """Drop-in for belfryscad.engine.evaluator.Evaluator, backed by C++.

    Unlike the Python evaluator (which took a pre-parsed AST), `evaluate`
    takes a source file PATH -- the C++ backend parses internally. echo/
    warning output goes to `echo_fn` as it happens; raising from it stops
    the run, and evaluate() raises EvalError with that exception's text.

    `manifold_cache`: opt-in ManifoldCache (see manifold_cache.hpp), shared
    across evaluate() calls on possibly-different Evaluator instances --
    construct one and pass the same instance into every render/debug
    Evaluator() a host creates.
    `profile`: opt-in per-call-site timing; after evaluate() returns,
    `self.profile_result` is a ProfileResult, or None if profile=False.
    `return_hook`: fires after a user function/function-literal call
    computes its result, before returning -- (name, value, depth). Only
    meaningful with debug_hook set (the plain evaluate() path never calls it).
    `fast_continue_signal`: an optional FastContinueSignal the caller keeps
    across the whole debug session and calls `.request()` on (e.g. from
    DebugSession.pause()/set_breakpoints(), BelfrySCAD's own debugger.py)
    any time a checkDebug() checkpoint skipped via hook-skippable fast-
    continue mode (see debug_hook's own `set_fast_continue(breakpoints,
    hook_skippable)` kwarg) needs to stop skipping and consult Python
    again -- there is no other way to reach a running debug_evaluate() call
    from outside a hook invocation, since it runs as one single blocking
    call with the GIL released for its duration. Only meaningful with
    debug_hook set; ignored otherwise.

    After evaluate() returns, `self.csg_tree` (list of _CSGNode, see
    format_csg_tree), `self.dyn` (dict of every currently-visible
    $-prefixed variable), and `self.dyn_explicit` (the subset the script
    itself assigned, vs. merely seeded via viewport_params) are also set.
    Unlike the reference (whose root EvalContext is constructed inside its
    own evaluate(), needing a separate `_root_ctx` escape hatch), this
    port's `dyn`/`dyn_explicit` are exposed directly -- no such indirection.
    """

    def __init__(self, echo_fn=None, debug_hook=None, error_break_fn=None, return_hook=None,
                 manifold_cache=None, profile=False, fast_continue_signal=None, coverage=False,
                 keep_minuend_color=False, flat_preview_height=1.0, cancel_signal=None):
        self._echo_fn = echo_fn
        self._debug_hook = debug_hook
        self._error_break_fn = error_break_fn
        self._return_hook = return_hook
        self._manifold_cache = manifold_cache
        self._profile = profile
        self._fast_continue_signal = fast_continue_signal
        self._coverage = coverage
        # A CancelSignal: request() it from any thread and a running
        # evaluate() raises EvalError("Render cancelled") -- the only way to
        # stop a script that prints nothing. Plain path only; the debugger
        # has its own stop.
        self._cancel_signal = cancel_signal
        # keep_minuend_color=True: difference() paints the faces a
        # subtrahend exposes with the MINUEND's colour rather than the
        # subtrahend's (or the cut green). A viewer option; see
        # Evaluator::keepMinuendColor in evaluator.hpp.
        self._keep_minuend_color = keep_minuend_color
        # How thick a top-level 2D shape's preview slab is in the returned
        # bodies. 1.0 is OpenSCAD's preview height, which docs images and
        # --viewall framing depend on; a viewer can pass something thin so
        # a 2D shape reads as a flat contour. Export (`geometry`) always
        # keeps 1.0: a 2D-only script exports its slab.
        self._flat_preview_height = float(flat_preview_height)
        self.csg_tree = []
        self.profile_result = None
        # coverage=True: after evaluate(), {"spans": [...], "files": [...],
        # "total": {...}}. spans: one dict (origin, line, column, start, end,
        # kind, arm, hits) per coverable node -- statement, branch arm, or
        # function/module body -- of every file the run touched. files: one
        # summary per origin, sorted, with counts and percentages per kind
        # and overall; total: the same over every file. None when off. See
        # coverage.hpp.
        self.coverage_result = None
        self.dyn = {}
        self.dyn_explicit = set()

    def evaluate(self, source_path: str, viewport_params: Optional[dict] = None,
                 generate: bool = True, strict_commas: bool = False):
        """Run `source_path` and return (bodies, id_to_node).

        `generate=False` stops after the resolve pass. The script still runs
        in full, so everything it echoes, warns or errors about is reported
        exactly as usual -- but no Manifold geometry is built, and `bodies`
        and `csg_tree` both come back empty. For a caller that only wants to
        know whether a script RUNS (a docs check, a smoke test) that skips
        the geometry without skipping the language.

        Ignored on the debugger path, which has no geometry handle anyway.

        `strict_commas=True` makes a trailing comma in a call argument list
        or a let/for assignment list a syntax error, as OpenSCAD 2021.01 did
        -- `cube(1,)` and `let(x = 1,)`, but NOT `[2, 4,]` or
        `module m(a, b,)`, which 2021.01 accepted. For checking a script
        against that version; off, and no divergence from current OpenSCAD,
        otherwise. Also ignored on the debugger path.
        """
        vp = viewport_params or {}
        try:
            if self._debug_hook is not None:
                # Debugger path: callbacks fire live under the GIL; echo is
                # delivered through echo_fn, not batched.
                body_dicts, echoes, id_spans, dyn, dyn_explicit = _ext.debug_evaluate(
                    source_path, vp, self._debug_hook,
                    self._error_break_fn or (lambda *a, **k: None),
                    self._echo_fn or (lambda _m: None),
                    self._manifold_cache, self._return_hook, self._fast_continue_signal,
                    self._flat_preview_height)
                self.csg_tree = []
                self.profile_result = None
                # The debugger path has no geometry handle: debug_evaluate
                # returns bodies for display only, and a paused session is
                # not something to export from.
                self.geometry = None
            else:
                (body_dicts, echoes, id_spans, csg_tree, profile_result, dyn,
                 dyn_explicit, geometry, coverage_result) = _ext.evaluate(
                    source_path, vp, self._manifold_cache, self._profile, generate,
                    strict_commas, self._coverage, self._keep_minuend_color,
                    self._flat_preview_height, self._cancel_signal, self._echo_fn)
                # The evaluated bodies, still on the C++ side. Stashed like
                # csg_tree/profile_result rather than returned, so
                # evaluate()'s own 2-tuple result is unchanged -- callers
                # that only render never need to know this exists. Hand it
                # to export_model(); see its docstring for why export does
                # not just rebuild from the arrays the renderer gets.
                self.geometry = geometry
                self.csg_tree = csg_tree
                self.profile_result = profile_result
                self.coverage_result = coverage_result
            self.dyn = dyn
            self.dyn_explicit = dyn_explicit
        except EvalError:
            raise
        except Exception as e:  # ParseError/EvalError from C++ arrive as RuntimeError
            # The binding attaches what the script echoed before it failed as
            # args[1]; echo_fn, when there is one, has had it already.
            args = getattr(e, "args", ())
            if len(args) == 2 and isinstance(args[1], list):
                raise EvalError(str(args[0])) from e
            raise EvalError(str(e)) from e
        bodies = bodies_from_dicts(body_dicts)
        # originalID -> a node with `.position` (start/end offsets) for WYSIWYG
        # picking and gizmo write-back.
        id_to_node = {
            oid: _DeclNode(
                None,
                _Position(line, column, origin, start, end),
                [_CallFrame(cl, cc, co, cs, ce, mod)
                 for (cs, ce, cl, cc, co, mod) in chain],
            )
            for oid, (start, end, line, column, origin, chain) in id_spans.items()
        }
        return bodies, id_to_node


def to_renderable_bodies(bodies):
    """Identity: the C++ backend already extrudes 2D sections to thin 3D."""
    return bodies
