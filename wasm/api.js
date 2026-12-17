// The JavaScript facade: python/openscad_cpp_evaluator/__init__.py's surface,
// over api.cpp's low-level functions. Linked with --post-js, so it runs inside
// the module factory with `Module` in scope.
//
// Naming: functions, classes, methods and options are camelCase; every DATA
// shape (bodies, AST, coverage, profile, id_to_node, check_mesh, list_fonts)
// keeps Python's keys exactly. Files live in Module.FS (Emscripten's
// in-memory file system): write scripts and libraries in, read exports out.

class EvalError extends Error {
  constructor(message) { super(message); this.name = 'EvalError'; }
}
class ParseError extends Error {
  constructor(message) { super(message); this.name = 'ParseError'; }
}

// OpenSCAD object(): an ordered string-keyed map, as Python's OscObject.
class OscObject extends Map {}

// A range or function literal, carried as its OpenSCAD text (Python's _ScadValue).
class ScadValue {
  constructor(text) { this.text = text; }
  toString() { return this.text; }
}

Module.EvalError = EvalError;
Module.ParseError = ParseError;
Module.OscObject = OscObject;
Module.ScadValue = ScadValue;

// api.cpp's callJs: a throw becomes data, so C++ unwinds properly.
Module._guard = (f, ...args) => {
  try { return { ok: true, v: f(...args) }; } catch (e) { return { ok: false, e }; }
};

// A debug hook gets Python's arguments: (line, depth, {forced, exprLevel,
// exprDepth, origin, getFrames, generatePartial, getChildrenPositions,
// setFastContinue}) and returns [cmd, mods] -- cmd "stop" or anything else.
Module._callDebugHook = (hook, stop, line, depth, forced, exprLevel, origin) => hook(line, depth, {
  forced, exprLevel, exprDepth: 0, origin,
  getFrames: () => stop.getFrames(),
  generatePartial: () => stop.generatePartial(),
  getChildrenPositions: () => stop.getChildrenPositions(),
  setFastContinue: (breakpoints, hookSkippable = false, stepDepth = null) =>
    stop.setFastContinue(breakpoints, hookSkippable, stepDepth),
});

// errorBreak(line, header, allFrameLocals, callStack, {origin, generatePartial}).
Module._callErrorBreak = (errorBreak, stop, line, header, origin) =>
  errorBreak(line, header, stop.allFrames(), stop.callStack(), {
    origin, generatePartial: () => stop.generatePartial(),
  });

// Python's Evaluator. Options: echoFn, debugHook, errorBreakFn, returnHook,
// manifoldCache, profile, fastContinueSignal, coverage, keepMinuendColor,
// flatPreviewHeight, cancelSignal. evaluate() returns [bodies, idToNode] and
// sets csgTree, profileResult, coverageResult, dyn, dynExplicit and geometry.
// geometry is a C++ handle: dispose() frees the last one (each evaluate()
// frees the one before).
class Evaluator {
  constructor(options = {}) {
    this.options = { flatPreviewHeight: 1.0, ...options };
    this.csgTree = [];
    this.profileResult = null;
    this.coverageResult = null;
    this.dyn = {};
    this.dynExplicit = new Set();
    this.geometry = null;
  }

  evaluate(sourcePath, viewportParams = {}, { generate = true, strictCommas = false } = {}) {
    const o = this.options;
    let r;
    try {
      if (o.debugHook) {
        r = Module._debugEvaluate(sourcePath, {
          viewportParams, debugHook: o.debugHook, errorBreak: o.errorBreakFn, echoFn: o.echoFn,
          manifoldCache: o.manifoldCache, returnHook: o.returnHook,
          fastContinueSignal: o.fastContinueSignal, flatPreviewHeight: o.flatPreviewHeight,
        });
        r.csg_tree = [];
        r.profile_result = null;
        r.coverage_result = this.coverageResult;
      } else {
        r = Module._evaluate(sourcePath, {
          viewportParams, manifoldCache: o.manifoldCache, profile: o.profile, generate, strictCommas,
          coverage: o.coverage, keepMinuendColor: o.keepMinuendColor,
          flatPreviewHeight: o.flatPreviewHeight, cancelSignal: o.cancelSignal, echoFn: o.echoFn,
        });
      }
    } catch (e) {
      if (e instanceof EvalError) throw e;
      // A throw from echoFn or a hook, or a syntax error: EvalError, as Python.
      const err = new EvalError(e?.message ?? String(e));
      err.cause = e;
      throw err;
    }
    this.dispose();
    this.geometry = r.geometry ?? null;
    this.csgTree = r.csg_tree;
    this.profileResult = r.profile_result;
    this.coverageResult = r.coverage_result;
    this.dyn = r.dyn;
    this.dynExplicit = r.dyn_explicit;
    return [r.bodies, r.id_to_node];
  }

  dispose() {
    this.geometry?.delete();
    this.geometry = null;
  }
}

// Python's RootScope: name -> {name, position} tables plus lookups.
class RootScope {
  constructor(decls) {
    this.variables = new Map();
    this.functions = new Map();
    this.modules = new Map();
    const tables = { variable: this.variables, function: this.functions, module: this.modules };
    for (const [ns, name, start, end, line, column, origin] of decls) {
      tables[ns].set(name, {
        name, position: { line, column, origin, start_offset: start, end_offset: end },
        call_sites: [], call_site: null,
      });
    }
  }
  lookupVariable(name) { return this.variables.get(name) ?? null; }
  lookupFunction(name) { return this.functions.get(name) ?? null; }
  lookupModule(name) { return this.modules.get(name) ?? null; }
}

function parse(path) { return new RootScope(Module._parseDecls(path)); }

// Options as Python's keyword arguments, camelCased (asciiStl, splitColors,
// svgStrokeWidth, pdfOptions, povCamera, ...). pdfOptions keeps OpenSCAD's
// own hyphenated keys. Returns the warnings.
function exportModel(path, geometry, options = {}) {
  return Module._exportModel(path, geometry, options);
}

function checkMesh(verts, tris) { return Module._checkMesh(Array.from(verts), Array.from(tris)); }
function stripSlivers(verts, tris) { return Module._stripSlivers(Array.from(verts), Array.from(tris)); }
function parseAst(path, includeComments = false) { return Module._parseAst(path, includeComments); }
function parseAstString(code, includeComments = false) { return Module._parseAstString(code, includeComments); }
function formatSource(code, indent = 4, includeComments = true) {
  return Module._formatSource(code, indent, includeComments);
}
// Python's private _offset3d test hook, for the 3D offset's suites.
function _offset3d(verts, tris, d, mode = 'delta', segs = 24) {
  return Module._offset3dImpl(Array.from(verts), Array.from(tris), d, mode, segs);
}
function toRenderableBodies(bodies) { return bodies; } // C++ already extrudes 2D, as in Python

// format_csg_tree and its helpers, ported line for line.
const DUMP_HIDDEN_PARAM_KEYS = new Set(['color', 'op', 'name', 'group_sizes', 'empty_is_a_group',
  'background_stmt', 'm', 'remove']);
const DUMP_TESSELLATION_KEYS = new Set(['verts', 'tris', 'tri_arr']);
const DUMP_KEY_RENAMES = { segs: '$fn' };

function summarizeParam(value, maxItems = 6, maxLen = 40) {
  if (typeof value === 'boolean') return value ? 'true' : 'false';
  if (Array.isArray(value) || ArrayBuffer.isView(value)) {
    if (value.length > maxItems) return `<list of ${value.length}>`;
    return '[' + Array.from(value, (v) => summarizeParam(v)).join(', ') + ']';
  }
  if (value instanceof Map) {
    if (value.size > maxItems) return `<dict of ${value.size}>`;
    return '{' + Array.from(value, ([k, v]) => `${JSON.stringify(k)}: ${summarizeParam(v)}`).join(', ') + '}';
  }
  const text = value === null ? 'None' : typeof value === 'string' ? JSON.stringify(value) : String(value);
  return text.length <= maxLen ? text : text.slice(0, maxLen - 1) + '…';
}

function formatCallArgs(args) {
  return Array.from(args, ([k, v]) => (/^\d+$/.test(k) ? summarizeParam(v) : `${k}=${summarizeParam(v)}`))
    .join(', ');
}

function formatCsgTree(tree, indent = 0) {
  const lines = [];
  const pad = indent > 0 ? '  '.repeat(indent + 1) : '';
  for (const node of tree) {
    const parts = Object.entries(node.params)
      .filter(([k]) => !DUMP_HIDDEN_PARAM_KEYS.has(k)
        && !(DUMP_TESSELLATION_KEYS.has(k) && node.kind !== 'polyhedron'))
      .map(([k, v]) => (k === 'args' && v instanceof Map
        ? formatCallArgs(v) : `${DUMP_KEY_RENAMES[k] ?? k}=${summarizeParam(v)}`));
    lines.push(`${pad}${node.kind}(${parts.join(', ')})`);
    if (node.children.length) lines.push(formatCsgTree(node.children, indent + 1));
  }
  return lines.join('\n');
}

Object.assign(Module, {
  Evaluator, RootScope, parse, exportModel, checkMesh, stripSlivers, parseAst, parseAstString,
  formatSource, toRenderableBodies, formatCsgTree, _offset3d,
});
