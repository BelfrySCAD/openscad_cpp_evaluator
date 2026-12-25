// tests/test_python_bindings.py, ported to the JavaScript binding: one test per
// Python test, same names, same assertions. Run: node --test wasm/test_api.mjs
// (module from $OSCAD_WASM_JS, default ../build-wasm/wasm/openscad_evaluator.js).
import { test, before } from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import zlib from 'node:zlib';

const here = path.dirname(fileURLToPath(import.meta.url));
const require = createRequire(import.meta.url);
const jsPath = process.env.OSCAD_WASM_JS ?? path.join(here, '../build-wasm/wasm/openscad_evaluator.js');

let M;
before(async () => { M = await require(jsPath)(); });

// ---- helpers: Python's tmp_path and _write, over Module.FS -----------------

let nDirs = 0;
function tmpDir() {
  const d = `/tmp/t${++nDirs}`;
  M.FS.mkdir(d);
  return d;
}
function writeText(p, s) { M.FS.writeFile(p, s); return p; }
function readText(p) { return M.FS.readFile(p, { encoding: 'utf8' }); }
function readBytes(p) { return Buffer.from(M.FS.readFile(p)); }
function write(src) { return writeText(`${tmpDir()}/t.scad`, src); }

function raises(fn, cls, re) {
  assert.throws(fn, (e) => {
    if (cls) assert.ok(e instanceof cls, `expected ${cls.name}, got ${e?.constructor?.name}: ${e?.message}`);
    if (re) assert.match(e.message, re);
    return true;
  });
}

function echoesOf(script) {
  const src = writeText(`${tmpDir()}/s.scad`, script);
  const out = [];
  new M.Evaluator({ echoFn: (m) => out.push(m) }).evaluate(src, {});
  return out.map((e) => (e.startsWith('ECHO: ') ? e.slice(6) : e));
}

const numTris = (b) => b.tri_verts.length / 3;

// One member of a zip (a 3MF), from its central directory.
function zipRead(buf, name) {
  let eocd = buf.length - 22;
  while (buf.readUInt32LE(eocd) !== 0x06054b50) eocd--;
  let p = buf.readUInt32LE(eocd + 16);
  for (let i = 0, n = buf.readUInt16LE(eocd + 10); i < n; i++) {
    const method = buf.readUInt16LE(p + 10), csize = buf.readUInt32LE(p + 20);
    const nlen = buf.readUInt16LE(p + 28), xlen = buf.readUInt16LE(p + 30), clen = buf.readUInt16LE(p + 32);
    const local = buf.readUInt32LE(p + 42);
    if (buf.toString('utf8', p + 46, p + 46 + nlen) === name) {
      const data = local + 30 + buf.readUInt16LE(local + 26) + buf.readUInt16LE(local + 28);
      const raw = buf.subarray(data, data + csize);
      return method === 0 ? raw : zlib.inflateRawSync(raw);
    }
    p += 46 + nlen + xlen + clen;
  }
  throw new Error(`${name} not in zip`);
}

// ---- tests -----------------------------------------------------------------

test('manifold_cache_reuse_across_evaluates', () => {
  const p = write('cube([10, 20, 30]);');
  const cache = new M.ManifoldCache();
  const [b1] = new M.Evaluator({ manifoldCache: cache }).evaluate(p);
  const [b2] = new M.Evaluator({ manifoldCache: cache }).evaluate(p);
  assert.equal(b1.length, 1);
  assert.equal(b2.length, 1);
  assert.equal(b1[0].vert_properties.length, b2[0].vert_properties.length);
  assert.equal(b1[0].tri_verts.length, b2[0].tri_verts.length);
  cache.clear();
});

test('manifold_cache_keep_renders_bounds_an_animation', () => {
  const moving = write('rotate($t*360) cube([1, 2, 3]);');
  const run = (cache, p, frames) => {
    for (let f = 0; f < frames; f++) new M.Evaluator({ manifoldCache: cache }).evaluate(p, { $t: f / 100 });
  };
  const unbounded = new M.ManifoldCache(), bounded = new M.ManifoldCache(2);
  run(unbounded, moving, 20);
  run(bounded, moving, 20);
  assert.ok(unbounded.size() >= 20);
  assert.ok(bounded.size() <= 2 * 2 + 2);
  const stat = write('translate([5, 0, 0]) sphere(2);');
  const kept = new M.ManifoldCache(1);
  run(kept, stat, 1);
  const n = kept.size();
  run(kept, stat, 10);
  assert.ok(n > 0 && kept.size() === n);
});

test('csg_tree_shape_and_format', () => {
  const p = write(`
        difference() {
            union() { square(100); circle(100); }
            union() { square(50); circle(50); }
        }
    `);
  const ev = new M.Evaluator();
  ev.evaluate(p);
  assert.equal(ev.csgTree.length, 1);
  const root = ev.csgTree[0];
  assert.equal(root.kind, 'difference');
  assert.equal(root.children.length, 2);
  assert.equal(root.children[0].kind, 'union');
  assert.deepEqual(new Set(root.children[0].children.map((c) => c.kind)), new Set(['square', 'circle']));
  const dump = M.formatCsgTree(ev.csgTree);
  assert.ok(dump.startsWith('difference()'), dump);
  assert.ok(dump.includes('square(') && dump.includes('circle('));
  assert.ok(dump.includes('union()'));
});

test('csg_tree_empty_for_direct_evaluate_bypass_is_not_applicable', () => {
  assert.deepEqual(new M.Evaluator().csgTree, []);
});

test('profiling_records_user_function_call_site', () => {
  const p = write('function double(x) = x * 2; y = double(21); cube(y);');
  const ev = new M.Evaluator({ profile: true });
  ev.evaluate(p);
  assert.notEqual(ev.profileResult, null);
  const sites = Object.fromEntries(ev.profileResult.call_sites.map((s) => [s.name, s]));
  assert.ok('double' in sites);
  assert.equal(sites.double.call_count, 1);
  assert.equal(sites.double.kind, 'function');
  assert.ok(ev.profileResult.resolve_time >= 0);
  assert.ok(ev.profileResult.total_time >= ev.profileResult.resolve_time);
});

test('profiling_off_by_default', () => {
  const ev = new M.Evaluator();
  ev.evaluate(write('cube(1);'));
  assert.equal(ev.profileResult, null);
});

test('return_hook_fires_for_user_function', () => {
  const p = write('function double(x) = x * 2; y = double(21); cube(y);');
  const returns = [];
  const ev = new M.Evaluator({
    debugHook: () => ['continue', {}],
    returnHook: (name, value, depth) => returns.push([name, value, depth]),
  });
  ev.evaluate(p);
  assert.deepEqual(returns, [['double', 42, 1]]);
});

test('generate_partial_during_a_live_pause', () => {
  const p = write('cube(1);\nbreakpoint();\nsphere(5);');
  const seen = [];
  const ev = new M.Evaluator({
    debugHook: (line, depth, { forced, generatePartial }) => {
      if (forced) seen.push(generatePartial().length);
      return ['continue', {}];
    },
  });
  const [bodies] = ev.evaluate(p);
  assert.deepEqual(seen, [1]);
  assert.equal(bodies.length, 2);
});

test('generate_partial_on_an_empty_tree_returns_empty_not_an_error', () => {
  const p = write('breakpoint();\ncube(1);');
  const seen = [];
  const ev = new M.Evaluator({
    debugHook: (line, depth, { forced, generatePartial }) => {
      if (forced) seen.push(generatePartial());
      return ['continue', {}];
    },
  });
  ev.evaluate(p);
  assert.deepEqual(seen, [[]]);
});

test('get_children_positions_reports_module_call_block_children', () => {
  const p = write('module wrapper() { children(); }\nwrapper() {\n  cube(1);\n}');
  const seen = [];
  const ev = new M.Evaluator({
    debugHook: (line, depth, { getChildrenPositions }) => {
      const positions = getChildrenPositions();
      if (positions && positions.length) seen.push([line, positions]);
      return ['continue', {}];
    },
  });
  ev.evaluate(p);
  assert.ok(seen.length, 'expected at least one hook call where getChildrenPositions() was non-empty');
  const [line, positions] = seen[0];
  assert.equal(line, 2);
  assert.ok(positions.some((q) => q[1] === 3));
});

test('dyn_explicit_distinguishes_seeded_from_script_assigned', () => {
  const p = write('$fn = 72; cube(1);');
  const ev = new M.Evaluator();
  ev.evaluate(p, { $vpt: [1.0, 2.0, 3.0] });
  assert.equal(ev.dyn.$fn, 72);
  assert.ok(ev.dynExplicit.has('$fn'));
  assert.deepEqual(ev.dyn.$vpt, [1, 2, 3]);
  assert.ok(!ev.dynExplicit.has('$vpt'));
  assert.ok('$fa' in ev.dyn);
  assert.ok(!ev.dynExplicit.has('$fa'));
});

test('tri_colors_populated_for_a_real_multicolor_csg_merge', () => {
  const p = write('union() { color([1,0,0,1]) cube(10); color([0,1,0,0.5]) translate([5,5,5]) sphere(8); }');
  const [bodies] = new M.Evaluator().evaluate(p);
  assert.equal(bodies.length, 1);
  const tc = bodies[0].tri_colors;
  assert.notEqual(tc, null);
  assert.equal(tc.length, numTris(bodies[0]) * 4); // flat: no numpy shape
  const rows = new Set();
  for (let i = 0; i < tc.length; i += 4) rows.add(Array.from(tc.subarray(i, i + 4)).join(','));
  assert.ok(rows.size >= 2);
});

test('tri_colors_is_none_for_an_ordinary_single_color_body', () => {
  const [bodies] = new M.Evaluator().evaluate(write('cube(1);'));
  assert.equal(bodies.length, 1);
  assert.equal(bodies[0].tri_colors, null);
});

test('role_defaults_to_normal_and_reflects_modifiers', () => {
  let [bodies] = new M.Evaluator().evaluate(write('cube(1);\n#sphere(1);\n%cylinder(h=1,r=1);\n'));
  assert.deepEqual(bodies.map((b) => b.role).sort(), ['background', 'highlight', 'normal']);
  [bodies] = new M.Evaluator().evaluate(write('cube(1);\n#sphere(1);\n%cylinder(h=1,r=1);\n!cube(2);\n'));
  assert.deepEqual(bodies.map((b) => b.role), ['show_only']);
});

// -- parseAst: AST snapshot --

test('parse_ast_spans_recover_original_number_text', () => {
  const src = 'translate([1.500, 2.250, 1e3]) cube(2);';
  const vec = M.parseAstString(src)[0].arguments[0].expr;
  const spellings = vec.elements.map((e) => src.slice(e.position.start_offset, e.position.end_offset));
  assert.deepEqual(spellings, ['1.500', '2.250', '1e3']);
  assert.deepEqual(vec.elements.map((e) => e.val), [1.5, 2.25, 1000]);
});

test('parse_ast_node_shapes', () => {
  const [decl, call] = M.parseAstString('module m(a, b=2) { cube(a); } m(1, b=3) sphere(2);');
  assert.equal(decl.kind, 'ModuleDeclaration');
  assert.equal(decl.name.name, 'm');
  assert.deepEqual(decl.parameters.map((q) => q.name.name), ['a', 'b']);
  assert.equal(decl.parameters[0].default_value, null);
  assert.equal(decl.parameters[1].default_value.val, 2);
  assert.equal(call.kind, 'ModularCall');
  assert.deepEqual(call.arguments.map((a) => a.kind), ['PositionalArgument', 'NamedArgument']);
  assert.equal(call.arguments[1].name.name, 'b');
  assert.deepEqual(call.children.map((c) => c.kind), ['ModularCall']);
});

test('parse_ast_covers_every_node_kind_reachable_from_source', () => {
  const src = `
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
    `;
  const seen = new Set();
  const walk = (n) => {
    if (Array.isArray(n)) n.forEach(walk);
    else if (n && typeof n === 'object' && 'kind' in n) {
      seen.add(n.kind);
      assert.ok(n.position.end_offset >= n.position.start_offset, n.kind);
      for (const [k, v] of Object.entries(n)) if (k !== 'kind' && k !== 'position') walk(v);
    }
  };
  for (const node of M.parseAstString(src, true)) walk(node);
  const expected = [
    'IncludeStatement', 'UseStatement', 'Assignment', 'Identifier', 'NumberLiteral', 'StringLiteral',
    'BooleanLiteral', 'UndefinedLiteral', 'RangeLiteral', 'UnaryMinusOp', 'LogicalNotOp', 'BitwiseNotOp',
    'AdditionOp', 'SubtractionOp', 'MultiplicationOp', 'DivisionOp', 'ModuloOp', 'ExponentOp',
    'BitwiseAndOp', 'BitwiseOrOp', 'BitwiseShiftLeftOp', 'BitwiseShiftRightOp', 'LogicalAndOp',
    'LogicalOrOp', 'EqualityOp', 'InequalityOp', 'GreaterThanOp', 'GreaterThanOrEqualOp', 'LessThanOp',
    'LessThanOrEqualOp', 'TernaryOp', 'PrimaryCall', 'PrimaryIndex', 'PrimaryMember', 'LetOp', 'EchoOp',
    'AssertOp', 'FunctionLiteral', 'ListComprehension', 'ListCompFor', 'ListCompIf', 'ListCompIfElse',
    'ListCompCFor', 'ListCompEach', 'ListCompLet', 'FunctionDeclaration', 'ModuleDeclaration',
    'ParameterDeclaration', 'PositionalArgument', 'NamedArgument', 'ModularCall', 'ModularFor',
    'ModularIntersectionFor', 'ModularLet', 'ModularEcho', 'ModularAssert', 'ModularIf', 'ModularIfElse',
    'ModularModifierShowOnly', 'ModularModifierHighlight', 'ModularModifierBackground',
    'ModularModifierDisable',
  ];
  assert.deepEqual(expected.filter((k) => !seen.has(k)), []);
});

test('parse_ast_snapshot_outlives_the_parse', () => {
  const held = M.parseAstString('a = 1.500;');
  for (let i = 0; i < 200; i++) M.parseAstString(`b${i} = [for (j=[0:20]) j*${i}];`);
  assert.equal(held[0].expr.val, 1.5);
  assert.equal(held[0].name.name, 'a');
  held[0].expr.val = 99;
  assert.equal(held[0].expr.val, 99);
});

test('parse_ast_raises_parse_error_on_bad_syntax', () => {
  raises(() => M.parseAstString('cube('), M.ParseError);
});

test('format_source_round_trips_and_is_idempotent', () => {
  const out = M.formatSource('module thing(a=1,b=[1,2,3]){translate([0,0,1])cube([a,a,a]);}\n');
  assert.ok(out.includes('module thing(a=1, b=[1, 2, 3])'), out);
  assert.ok(out.includes('translate([0, 0, 1])\n        cube([a, a, a]);'), out);
  assert.equal(M.formatSource(out), out);
});

test('format_source_keeps_comments', () => {
  const out = M.formatSource('// keep me\ncube(1);\n');
  assert.ok(out.includes('// keep me'), out);
  assert.ok(!M.formatSource('// keep me\ncube(1);\n', 4, false).includes('// keep me'));
});

test('format_source_honours_the_indent_width', () => {
  const two = M.formatSource('module m(){cube(1);}\n', 2);
  assert.ok(two.includes('\n  cube(1);'), two);
});

test('format_source_raises_parse_error_on_bad_input', () => {
  raises(() => M.formatSource('module {{{'), M.ParseError);
});

test('evaluate_generate_false_skips_geometry', () => {
  const src = writeText(`${tmpDir()}/m.scad`,
    'echo("ran");\ndifference() { cube(10, center=true); sphere(6.4); }\n');
  const echoes = [];
  const ev = new M.Evaluator({ echoFn: (m) => echoes.push(m) });
  const [bodies] = ev.evaluate(src, {}, { generate: false });
  assert.ok(echoes.some((e) => e.includes('ran')));
  assert.deepEqual(bodies, []);
  assert.deepEqual(ev.csgTree, []);

  const echoes2 = [];
  const ev2 = new M.Evaluator({ echoFn: (m) => echoes2.push(m) });
  const [bodies2] = ev2.evaluate(src, {});
  assert.ok(echoes2.some((e) => e.includes('ran')));
  assert.ok(bodies2.length > 0);
  assert.notDeepEqual(ev2.csgTree, []);
});

test('echo_fn_is_called_during_the_run_and_can_stop_it', () => {
  const src = writeText(`${tmpDir()}/two.scad`,
    'echo("first");\necho("second");\nfor (i = [0:300]) translate([i, 0, 0]) sphere(1, $fn = 64);\n'
    + 'echo("third");\n');
  let t0 = performance.now();
  new M.Evaluator({ echoFn: () => {} }).evaluate(src, {});
  const full = performance.now() - t0;

  const seen = [];
  const ev = new M.Evaluator({
    echoFn: (m) => {
      seen.push(m);
      if (seen.length === 2) throw new Error('stop here');
    },
  });
  t0 = performance.now();
  raises(() => ev.evaluate(src, {}), M.EvalError, /stop here/);
  const stopped = performance.now() - t0;
  assert.deepEqual(seen, ['ECHO: "first"', 'ECHO: "second"']);
  assert.ok(stopped < full / 2, `${stopped} vs ${full}`);
});

test('evaluate_generate_false_still_reports_script_errors', () => {
  const src = writeText(`${tmpDir()}/bad.scad`, 'assert(false, "nope");\ncube(1);\n');
  raises(() => new M.Evaluator({ echoFn: () => {} }).evaluate(src, {}, { generate: false }), M.EvalError);
});

test('str_of_a_function_literal_is_its_source', () => {
  const cases = [
    ['function(x) x', 'function(x) x'],
    ['function(x, y) x + y', 'function(x, y) (x + y)'],
    ['function() 42', 'function() 42'],
    ['function(x) x + 1 * 2', 'function(x) (x + (1 * 2))'],
    ['function(x) (x + 1) * 2', 'function(x) ((x + 1) * 2)'],
    ['function(x) -x', 'function(x) -x'],
    ['function(a, b) -(a + b)', 'function(a, b) -(a + b)'],
    ['function(a, b) f(a + b)', 'function(a, b) f((a + b))'],
    ['function(x) x[0]', 'function(x) x[0]'],
    ['function(x) x.y', 'function(x) x.y'],
    ['function(x) [1, 2, x]', 'function(x) [1, 2, x]'],
    ['function(x) x ? 1 : 2', 'function(x) (x ? 1 : 2)'],
    ['function(x, y = 3) x', 'function(x, y = 3) x'],
    ['function(x) f(x, y = 2)', 'function(x) f(x, y = 2)'],
    ['function(x) let(a = 1) a + x', 'function(x) let(a = 1) (a + x)'],
    ['function(x) [1:2:9]', 'function(x) [1 : 2 : 9]'],
    ['function(a) [0:a]', 'function(a) [0 : a]'],
    ['function(a) [for (i = [0:a]) i + 1]', 'function(a) [for(i = [0 : a]) ((i + 1))]'],
    ['function(a) [1, 2 + 3, a]', 'function(a) [1, (2 + 3), a]'],
    ['function(a) [each [a, 1]]', 'function(a) [each ([a, 1])]'],
    ['function(a) [for (i = [0:a]) if (i > 1) i else -i]',
      'function(a) [for(i = [0 : a]) (if((i > 1)) (i) else (-i))]'],
    ['function(a) [for (i = 0; i < a; i = i + 1) i]',
      'function(a) [for(i = 0;(i < a);i = (i + 1)) i]'],
    ['function(a) assert(a > 0) a', 'function(a) assert((a > 0)) a'],
    ['function(a) echo(a) a', 'function(a) echo(a) a'],
  ];
  const got = echoesOf(cases.map(([expr]) => `echo(str(${expr}));`).join('\n') + '\n');
  assert.equal(got.length, cases.length);
  cases.forEach(([expr, want], i) => assert.equal(got[i], `"${want}"`, expr));
});

test('search_uses_the_documented_parameter_names', () => {
  const got = echoesOf(`
        t = [[2,"foo"],[4,"bar"],[3,"baz"]];
        echo(search(["bar"], t, num_returns_per_match=1, index_col_num=1));
        echo(search(["bar"], t, 1, 1));
    `);
  assert.deepEqual(got, ['[1]', '[1]']);
});

test('two_empty_ranges_are_equal', () => {
  const got = echoesOf(`
        n = 0/0;
        echo([5:1:0] == [10:1:0]);
        echo([0:n:1/0] == [5:1:0]);
        echo([0:1:5] == [0:1:5]);
        echo([0:1:5] == [0:1:6]);
        echo([5:1:0] == [0:1:5]);
        echo(n == n);
        echo([n] == [n]);
    `);
  assert.deepEqual(got, ['true', 'true', 'true', 'false', 'false', 'false', 'false']);
});

test('each_expands_strings_and_ranges', () => {
  const got = echoesOf(`
        echo([each "12"]);
        echo([each [0:2]]);
        echo([each [1,[2,3]]]);
        echo([each 5]);
        echo([each true]);
        echo([each undef]);
    `);
  assert.deepEqual(got, ['["1", "2"]', '[0, 1, 2]', '[1, [2, 3]]', '[5]', '[true]', '[]']);
});

test('strings_are_characters_not_bytes', () => {
  const got = echoesOf(`
        s = "aé—z";
        echo(len(s));
        echo([s[0], s[1], s[2], s[3]]);
        echo([for (c = s) c]);
        echo([each s]);
        echo(ord(s[1]));
        echo(search("é", s));
        echo(s[4]);
        echo(len("plain ascii"));
    `);
  assert.deepEqual(got, ['4', '["a", "é", "—", "z"]', '["a", "é", "—", "z"]', '["a", "é", "—", "z"]',
    '233', '[1]', 'undef', '11']);
});

test('chr_of_a_multibyte_codepoint_has_length_one', () => {
  const got = echoesOf(`
        echo(len(chr(8199)));
        echo(len(chr(0x2014)));
        echo(len(chr(65)));
    `);
  assert.deepEqual(got, ['1', '1', '1']);
});

test('degenerate_ranges_do_not_overflow_the_element_count', () => {
  const src = writeText(`${tmpDir()}/r.scad`, `
        n = 0/0;
        echo([for (i = [n : 1 : -1]) i]);
        echo([for (i = [0 : 1 : n]) i]);
        echo([for (i = [0 : 1 : 1/0]) 1]);
        echo([for (i = [0 : 1 : 1e300]) 1]);
        echo([for (i = [0 : 1 : 3]) i]);
    `);
  const msgs = [];
  new M.Evaluator({ echoFn: (m) => msgs.push(m) }).evaluate(src, {});
  const echoes = msgs.filter((m) => m.startsWith('ECHO: ')).map((m) => m.slice(6));
  const warnings = msgs.filter((m) => m.startsWith('WARNING:'));
  assert.deepEqual(echoes, ['[]', '[]', '[]', '[]', '[0, 1, 2, 3]']);
  assert.equal(warnings.length, 2, warnings.join('\n'));
  assert.ok(warnings.every((w) => w.includes('too many elements (4294967295)')), warnings.join('\n'));
});

function objectsIn3mf(file, geometry, opts) {
  M.exportModel(file, geometry, opts);
  return (zipRead(readBytes(file), '3D/3dmodel.model').toString('utf8').match(/<object /g) ?? []).length;
}

test('export_model_facade_accepts_split_components', () => {
  const d = tmpDir();
  const src = writeText(`${d}/pieces.scad`,
    'cube(10); translate([20,0,0]) cube(10); translate([40,0,0]) cube(10);');
  const ev = new M.Evaluator();
  ev.evaluate(src, {});
  assert.equal(objectsIn3mf(`${d}/joined.3mf`, ev.geometry), 1);
  assert.equal(objectsIn3mf(`${d}/split.3mf`, ev.geometry, { splitComponents: true }), 3);
});

test('export_model_writes_svg_and_takes_its_options', () => {
  assert.ok(M.exportExtensions().includes('.svg'));
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/flat.scad`, 'square([70.4, 25.3]);'), {});
  assert.deepEqual(M.exportModel(`${d}/flat.svg`, ev.geometry), []);
  const text = readText(`${d}/flat.svg`);
  assert.ok(text.includes('width="72mm" height="27mm" viewBox="-1 -26 72 27"'), text);
  assert.ok(text.includes('stroke="black" fill="none" stroke-width="0.35"'), text);
  M.exportModel(`${d}/styled.svg`, ev.geometry, { svgStroke: false, svgFill: true, svgFillColor: 'red' });
  const styled = readText(`${d}/styled.svg`);
  assert.ok(styled.includes('stroke="none" fill="red"'), styled);
  assert.ok(styled.includes('width="71mm" height="26mm"'), styled);
});

test('export_model_svg_refuses_a_3d_model', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/solid.scad`, 'cube(10);'), {});
  raises(() => M.exportModel(`${d}/solid.svg`, ev.geometry), M.EvalError, /not a 2D object/);
});

test('export_model_writes_dxf_that_imports_back_unchanged', () => {
  assert.ok(M.exportExtensions().includes('.dxf'));
  const d = tmpDir();
  const exp = (script, name) => {
    const ev = new M.Evaluator();
    ev.evaluate(writeText(`${d}/${name}.scad`, script), {});
    const out = `${d}/${name}.dxf`;
    assert.deepEqual(M.exportModel(out, ev.geometry), []);
    return out;
  };
  const coordsOf = (text) => {
    const lines = text.split('\n');
    return lines.slice(0, -1).flatMap((code, i) => (code === ' 10' || code === ' 20' ? [lines[i + 1]] : []));
  };
  const first = exp('difference() { square([40,25]); translate([20,12]) circle(5, $fn=16); }', 'first');
  const text = readText(first);
  assert.ok(text.startsWith('999\nDXF from OpenSCAD\n') && text.endsWith('  0\nEOF\n'));
  assert.equal(text.split('LWPOLYLINE').length - 1, 2);
  const coords = coordsOf(text);
  assert.ok(Math.max(...coords.map((c) => c.replace(/^-/, '').replace('.', '').replace(/^0+/, '').length)) > 6);

  const second = exp(`import("${first}");`, 'second');
  const text2 = readText(second);
  const coords2 = coordsOf(text2);
  assert.ok(text2.split('LWPOLYLINE').length - 1 === 2 && coords2.length === coords.length);
  const points = (cs) => {
    const out = [];
    for (let i = 0; i + 1 < cs.length; i += 2) out.push([Number(cs[i]), Number(cs[i + 1])]);
    return out.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  };
  const p1 = points(coords), p2 = points(coords2);
  assert.ok(p1.every((p, i) => Math.abs(p[0] - p2[i][0]) <= 1 / 1024 && Math.abs(p[1] - p2[i][1]) <= 1 / 1024));
});

test('export_model_dxf_refuses_a_3d_model', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/solid.scad`, 'cube(10);'), {});
  raises(() => M.exportModel(`${d}/solid.dxf`, ev.geometry), M.EvalError, /not a 2D object/);
});

test('export_model_writes_pov_mesh2_with_the_viewport_camera', () => {
  assert.ok(M.exportExtensions().includes('.pov'));
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/scene.scad`,
    'color("red") cube(10); color("green") translate([20, 0, 0]) cube(10);'), {});
  assert.deepEqual(M.exportModel(`${d}/scene.pov`, ev.geometry, { povCamera: [1, 2, 3, 55, 0, 25, 140, 22.5] }), []);
  let text = readText(`${d}/scene.pov`);
  assert.equal(text.split('mesh2 {').length - 1, 2);
  assert.equal(text.split('inside_vector <0, 0, 1>').length - 1, 2);
  assert.ok(text.includes('rotate <55, 0 + clock * 3, 25 + clock>\ntranslate <1, 2, 3>'), text);
  assert.ok(text.includes('location <0, 0, 140>'));
  M.exportModel(`${d}/bare.pov`, ev.geometry);
  text = readText(`${d}/bare.pov`);
  assert.ok(text.includes('#declare BB_CENTER = <15, 5, 5>;'));
  assert.ok(text.includes('look_at BB_CENTER') && text.includes('sky <0, 0, 1>'));
});

test('export_model_writes_csg_from_the_tree', () => {
  assert.ok(M.exportExtensions().includes('.csg'));
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/post.scad`, 'cylinder(h=5, r=3); translate([9,0,0]) alpha_wrap(2, 0.2) cube(5);'), {});
  const warnings = M.exportModel(`${d}/post.csg`, ev.geometry);
  assert.deepEqual(warnings, ['written as finished shapes, not editable steps: alpha_wrap().']);
  const text = readText(`${d}/post.csg`);
  assert.ok(text.startsWith('cylinder($fn = 0, $fa = 12, $fs = 2, h = 5, r1 = 3, r2 = 3, center = false);\n'), text);
  assert.ok(text.includes('polyhedron(points = '));
});

test('export_model_pov_camera_needs_eight_numbers', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/c.scad`, 'cube(1);'), {});
  raises(() => M.exportModel(`${d}/c.pov`, ev.geometry, { povCamera: [0, 0, 0] }), M.EvalError, /8 numbers/);
});

test('export_model_writes_pdf_and_takes_its_options', () => {
  assert.ok(M.exportExtensions().includes('.pdf'));
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/flat.scad`, 'square([70, 25]);'), {});
  assert.deepEqual(M.exportModel(`${d}/flat.pdf`, ev.geometry), []);
  const data = readBytes(`${d}/flat.pdf`);
  assert.ok(data.subarray(0, 8).toString('latin1') === '%PDF-1.4');
  assert.ok(data.includes('/MediaBox [0 0 595 842]'));
  assert.ok(data.includes('/BaseFont /Helvetica'));
  assert.ok(!data.includes('/FontFile'));
  M.exportModel(`${d}/letter.pdf`, ev.geometry,
    { pdfOptions: { 'paper-size': 'letter', orientation: 'landscape', 'show-scale': false } });
  assert.ok(readBytes(`${d}/letter.pdf`).includes('/MediaBox [0 0 792 612]'));
});

test('export_model_rejects_an_unknown_pdf_option', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/flat.scad`, 'square(10);'), {});
  raises(() => M.exportModel(`${d}/x.pdf`, ev.geometry, { pdfOptions: { papersize: 'a4' } }),
    M.EvalError, /unknown pdf option/);
  raises(() => M.exportModel(`${d}/x.pdf`, ev.geometry, { pdfOptions: { 'paper-size': 'a2' } }),
    M.EvalError, /unknown paper-size/);
});

test('list_fonts_reports_specs_that_actually_resolve', () => {
  const fonts = M.listFonts();
  assert.ok(fonts.length, 'no fonts at all, not even the bundled ones');
  for (const f of fonts) assert.deepEqual(Object.keys(f).sort(), ['family', 'path', 'spec', 'style']);
  const bundled = Object.fromEntries(fonts.filter((f) => f.family === 'Liberation Sans').map((f) => [f.style, f]));
  for (const s of ['Regular', 'Bold', 'Italic', 'Bold Italic']) assert.ok(s in bundled, s);
  assert.equal(bundled.Regular.spec, 'Liberation Sans');
  assert.equal(bundled.Bold.spec, 'Liberation Sans:style=Bold');
  const src = writeText(`${tmpDir()}/fonts.scad`, ['Regular', 'Bold', 'Italic', 'Bold Italic']
    .map((s) => `echo(fontmetrics(10, "${bundled[s].spec}").font.style);\n`).join(''));
  const echoes = [];
  new M.Evaluator({ echoFn: (m) => echoes.push(m) }).evaluate(src, {});
  assert.deepEqual(echoes, ['ECHO: "Regular"', 'ECHO: "Bold"', 'ECHO: "Italic"', 'ECHO: "Bold Italic"']);
});

test('split_colors_chooses_single_or_multi_material', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/two.scad`, 'color("red") cube(10); color("blue") translate([12,0,0]) cube(10);'), {});
  assert.equal(objectsIn3mf(`${d}/multi.3mf`, ev.geometry), 2);
  assert.equal(objectsIn3mf(`${d}/single.3mf`, ev.geometry, { splitColors: false }), 1);
});

test('strict_commas_reaches_the_parser', () => {
  const d = tmpDir();
  const rejected = writeText(`${d}/call.scad`, 'cube(1,);\n');
  const accepted = writeText(`${d}/list.scad`, 'a = [2, 4,];\ncube(a[0]);\n');
  const ev = () => new M.Evaluator({ echoFn: () => {} });
  ev().evaluate(rejected, {});
  ev().evaluate(accepted, {});
  raises(() => ev().evaluate(rejected, {}, { strictCommas: true }), M.EvalError);
  ev().evaluate(accepted, {}, { strictCommas: true });
});

test('strict_commas_does_not_leak_between_evaluations', () => {
  const src = writeText(`${tmpDir()}/call.scad`, 'cube(1,);\n');
  raises(() => new M.Evaluator({ echoFn: () => {} }).evaluate(src, {}, { strictCommas: true }), M.EvalError);
  new M.Evaluator({ echoFn: () => {} }).evaluate(src, {});
});

test('coverage_reports_statements_arms_and_bodies', () => {
  const p = write(`
        function f(x) = x > 0 ? 1 : 2;
        module used() { cube(1); }
        module unused() { sphere(1); }
        a = f(1);
        used();
    `);
  const ev = new M.Evaluator({ coverage: true });
  ev.evaluate(p, {}, { generate: false });
  const result = ev.coverageResult;
  assert.deepEqual(new Set(Object.keys(result)), new Set(['spans', 'files', 'total']));
  const spans = result.spans;
  assert.ok(Array.isArray(spans) && spans.length);
  assert.equal(result.files.length, 1);
  const [summary] = result.files;
  assert.ok(summary.bodies === 3 && summary.bodies_hit === 2);
  assert.ok(summary.branches === 2 && summary.branches_hit === 1);
  assert.equal(summary.branch_percent, 50);
  assert.equal(summary.spans, summary.statements + summary.bodies + 2);
  assert.ok(summary.percent > 0 && summary.percent < 100);
  assert.equal(result.total.spans, summary.spans);
  assert.deepEqual(new Set(spans.map((s) => s.kind)), new Set(['statement', 'branch', 'body']));
  const bodies = {}, branches = [];
  for (const s of spans) {
    if (s.kind === 'body') bodies[s.line] = s.hits;
    if (s.kind === 'branch') branches.push(s.hits);
  }
  assert.ok(bodies[2] === 1 && bodies[3] === 1 && bodies[4] === 0);
  assert.deepEqual(branches.sort(), [0, 1]);
  for (const k of ['origin', 'line', 'column', 'start', 'end', 'kind', 'arm', 'hits']) assert.ok(k in spans[0], k);
  assert.equal(new M.Evaluator().coverageResult, null);
  const off = new M.Evaluator();
  off.evaluate(p, {}, { generate: false });
  assert.equal(off.coverageResult, null);
});

test('keep_minuend_color_paints_cut_faces_with_the_minuend', () => {
  const src = writeText(`${tmpDir()}/keep.scad`, 'difference() { color("orange") cube(20, center=true);'
    + ' color("cyan") cylinder(30, r=8, center=true, $fn=24); }');
  const [plain] = new M.Evaluator().evaluate(src, {});
  assert.notEqual(plain[0].tri_colors, null);
  const [kept] = new M.Evaluator({ keepMinuendColor: true }).evaluate(src, {});
  assert.equal(kept[0].tri_colors, null);
  [1.0, 0.647, 0.0].forEach((b, i) => assert.ok(Math.abs(kept[0].color[i] - b) < 1e-3));
});

// The library is found beside the script (include resolves relative to the
// including file first), so no OPENSCADPATH is needed: Module.FS has no
// process environment to set it in.
function evaluateWithLib(libSrc, scriptName, src) {
  const d = tmpDir();
  M.FS.mkdir(`${d}/MYLIB`);
  writeText(`${d}/MYLIB/std.scad`, libSrc);
  const script = writeText(`${d}/${scriptName}`, src);
  const [, idToNode] = new M.Evaluator().evaluate(script, {});
  return { lib: `${d}/MYLIB/std.scad`, script, idToNode };
}

test('call_sites_is_the_whole_chain_library_frames_included', () => {
  const { lib, script, idToNode } = evaluateWithLib(
    'module boxy(s) { cube(s); }\nmodule wrapped(s) { boxy(s); }\n', 'm.scad', 'include <MYLIB/std.scad>\nwrapped(10);\n');
  assert.ok(idToNode.size, 'the script builds geometry');
  for (const node of idToNode.values()) {
    const chain = node.call_sites;
    assert.ok(chain.length, 'library-built geometry has a chain');
    const origins = chain.map((f) => f.origin);
    assert.ok(origins.includes(lib), origins.join());
    assert.ok(origins.includes(script), origins.join());
    assert.ok(origins.indexOf(lib) < origins.indexOf(script));
    assert.equal(node.call_site, chain[0]);
  }
});

test('a_front_end_picks_the_last_frame_in_the_running_script', () => {
  const src = 'include <MYLIB/std.scad>\nmodule inner() { boxy(8); }\nmodule outer() { inner(); }\nouter();\n';
  const { script, idToNode } = evaluateWithLib('module boxy(s) { cube(s); }\n', 'n.scad', src);
  assert.ok(idToNode.size);
  for (const node of idToNode.values()) {
    const frame = node.call_sites.find((f) => f.origin === script);
    assert.ok(frame);
    const text = src.slice(frame.start_offset, frame.end_offset);
    assert.ok(text.startsWith('boxy(8)'), `got ${text}, wanted the innermost user call`);
  }
});

test('module_and_function_frames_are_distinguished', () => {
  const script = writeText(`${tmpDir()}/f.scad`,
    'function dbl(x) = x * 2;\nmodule boxy(s) { cube(dbl(s)); }\nboxy(4);\n');
  const [, idToNode] = new M.Evaluator().evaluate(script, {});
  assert.ok(idToNode.size);
  for (const node of idToNode.values()) {
    assert.ok(node.call_sites.every((f) => typeof f.is_module === 'boolean'));
    assert.ok(node.call_sites.some((f) => f.is_module), 'boxy() is a module frame');
  }
});

test('top_level_geometry_has_no_call_site', () => {
  const p = writeText('/tmp/toplevel_call_site.scad', 'cube(10);\n');
  const [, idToNode] = new M.Evaluator().evaluate(p, {});
  assert.ok(idToNode.size);
  for (const node of idToNode.values()) {
    assert.equal(node.call_site, null);
    assert.equal(node.position.origin, p);
  }
});

const SVG_FILTER = `<svg xmlns="http://www.w3.org/2000/svg" width="100" height="100" viewBox="0 0 100 100">
  <g id="grp" transform="translate(10,0)">
    <rect id="inner" class="cut outline" x="0" y="0" width="20" height="10"/>
  </g>
  <rect id="other" class="outline" x="50" y="50" width="10" height="10"/>
</svg>`;

function svgCounts(args) {
  const d = tmpDir();
  writeText(`${d}/f.svg`, SVG_FILTER);
  const scad = writeText(`${d}/f.scad`, `echo(n = len(import("${d}/f.svg"${args})));\n`);
  const msgs = [];
  new M.Evaluator({ echoFn: (m) => msgs.push(m) }).evaluate(scad, {}, { generate: false });
  const echoes = msgs.filter((m) => m.startsWith('ECHO:'));
  assert.equal(echoes.length, 1, msgs.join('\n'));
  return [Number(echoes[0].split('=')[1]), msgs];
}

test('svg_import_filters_by_id', () => {
  assert.equal(svgCounts('')[0], 2);
  assert.equal(svgCounts(', id = "inner"')[0], 1);
  assert.equal(svgCounts(', id = "grp"')[0], 1);
});

test('svg_import_filters_by_class', () => {
  assert.equal(svgCounts(', class = "cut"')[0], 1);
  assert.equal(svgCounts(', class = "outline"')[0], 2);
  assert.equal(svgCounts(', class = "out"')[0], 0);
});

test('svg_filter_miss_imports_nothing_and_warns', () => {
  const [count, msgs] = svgCounts(', id = "nosuch"');
  assert.equal(count, 0);
  assert.ok(msgs.some((m) => m.includes('did not match anything')), msgs.join('\n'));
});

test('svg_class_is_feature_detectable', () => {
  const scad = writeText(`${tmpDir()}/f.scad`, 'echo(v = supported_feature("svg-class"));\n');
  const out = [];
  new M.Evaluator({ echoFn: (m) => out.push(m) }).evaluate(scad, {}, { generate: false });
  assert.ok(out[0].includes('1'), out.join('\n'));
});

function pickedText(src, cache = null, name = 's.scad') {
  const script = writeText(`${tmpDir()}/${name}`, src);
  const ev = cache ? new M.Evaluator({ manifoldCache: cache }) : new M.Evaluator();
  const [bodies, idToNode] = ev.evaluate(script, {});
  return bodies.map((b) => Array.from(b.run_original_id, (i) => {
    const n = idToNode.get(i);
    return n ? src.slice(n.position.start_offset, n.position.end_offset) : null;
  }));
}

test('a_2d_shape_can_be_picked_back_to_its_source', () => {
  assert.deepEqual(pickedText('square(3);\ncircle(4);\n'), [['square(3);'], ['circle(4);']]);
});

test('a_transform_keeps_the_2d_shape_it_moved', () => {
  const picked = pickedText('translate([10, 0]) circle(4);\n');
  assert.ok(picked.length === 1 && picked[0][0] !== null);
  assert.ok(picked[0][0].startsWith('circle(4)') || picked[0][0].startsWith('translate'));
});

test('a_2d_union_is_its_own_shape', () => {
  const src = 'union() { square(3); circle(4); }\n';
  assert.deepEqual(pickedText(src), [[src.trim()]]);
});

test('a_cached_2d_shape_is_picked_as_a_solid_would_be', () => {
  const twoRenders = (src) => {
    const cache = new M.ManifoldCache();
    return [pickedText(src, cache), pickedText(src, cache)];
  };
  const flat = twoRenders('square(3);\ntranslate([10, 0]) circle(4);\n');
  const solid = twoRenders('cube(3);\ntranslate([10, 0, 0]) sphere(4);\n');
  assert.ok(flat.flat(2).every((t) => t !== null));
  assert.deepEqual(flat[1], [['square(3);'], ['circle(4);']]);
  assert.deepEqual(solid[1], [['cube(3);'], ['sphere(4);']]);
});

test('a_viewer_can_ask_for_a_thin_2d_slab_and_export_keeps_1', () => {
  const d = tmpDir();
  const script = writeText(`${d}/flat.scad`, 'square(10);\n');
  const zExtent = (bodies) => {
    const { vert_properties: v, num_prop: np } = bodies[0];
    let lo = Infinity, hi = -Infinity;
    for (let i = 2; i < v.length; i += np) { lo = Math.min(lo, v[i]); hi = Math.max(hi, v[i]); }
    return hi - lo;
  };
  assert.ok(Math.abs(zExtent(new M.Evaluator().evaluate(script, {})[0]) - 1.0) < 1e-9);
  const thin = new M.Evaluator({ flatPreviewHeight: 0.01 });
  const [bodies, idToNode] = thin.evaluate(script, {});
  assert.ok(Math.abs(zExtent(bodies) - 0.01) < 1e-9, String(zExtent(bodies)));
  assert.ok(idToNode.size, 'still pickable');
  raises(() => M.exportModel(`${d}/flat.off`, thin.geometry), null, /not a 3D object/);
  M.exportModel(`${d}/flat.svg`, thin.geometry);
  assert.ok(readText(`${d}/flat.svg`).includes('<path'));
});

// Needs two threads parsing at once; this build has no threads.
test('parsing_from_two_threads_at_once_is_safe', { skip: 'single-threaded build: no threads to race' }, () => {});

// Adapted: no other thread can call request() while evaluate() runs, so it is
// requested from the only callback the run makes -- an echo() expression
// leading the assignment (a top-level echo() statement would run after it)
// -- and the long silent stretch after it must be cut short by the signal.
test('a_cancel_signal_stops_a_silent_script_from_another_thread', () => {
  const src = writeText(`${tmpDir()}/silent.scad`, 'function f(n) = n <= 0 ? 0 : 1 + f(n - 1);\n'
    + 'x = echo("go") [for (i = [0:99999], j = [0:9999]) f(20)];\n');
  const signal = new M.CancelSignal();
  const t0 = performance.now();
  raises(() => new M.Evaluator({ cancelSignal: signal, echoFn: () => signal.request() }).evaluate(src),
    M.EvalError, /Render cancelled/);
  assert.ok(performance.now() - t0 < 5000);
});

test('no_break_space_in_code_is_whitespace_and_errors_stay_decodable', () => {
  const d = tmpDir();
  const ok = `${d}/nbsp.scad`;
  M.FS.writeFile(ok, Buffer.from('efbbbf637562652831293bc2a00a73706865726528c2a032293b0a', 'hex'));
  new M.Evaluator({ echoFn: () => {} }).evaluate(ok, {});
  const bad = writeText(`${d}/bad.scad`, 'cube(1) \u00e9;\n');
  raises(() => new M.Evaluator({ echoFn: () => {} }).evaluate(bad, {}), M.EvalError, /unexpected character 'é'/);
});

test('export_of_an_empty_model_uses_openscads_words', () => {
  const d = tmpDir();
  const ev = new M.Evaluator();
  ev.evaluate(writeText(`${d}/empty.scad`, 'x = 1;'), {});
  raises(() => M.exportModel(`${d}/empty.stl`, ev.geometry), M.EvalError, /Current top level object is empty\./);
  raises(() => M.exportModel(`${d}/empty.svg`, ev.geometry), M.EvalError,
    /Current top level object is not a 2D object\./);
});

test('profile_time_microseconds_reach_python_as_utf8', () => {
  const out = echoesOf('x = profile_time("t") 1;\n');
  assert.ok(out.some((e) => e.includes('µs') || e.includes(' ms')), out.join('\n'));
});

test('offset3d_hook_offsets_a_cube', () => {
  // The 3D offset's test hook (flat arrays in and out), as its suites use it.
  const V = [];
  for (let i = 0; i < 8; i++) V.push((i & 1) * 10, (i >> 1 & 1) * 10, (i >> 2 & 1) * 10);
  const T = [0, 2, 1, 1, 2, 3, 4, 5, 6, 5, 7, 6, 0, 1, 4, 1, 5, 4,
    2, 6, 3, 3, 6, 7, 0, 4, 2, 2, 4, 6, 1, 3, 5, 3, 7, 5];
  for (const [mode, d, want] of [['delta', 1, 1728], ['chamfer', 1, 1661 + 1 / 3], ['delta', -1, 512]]) {
    const [verts, tris] = M._offset3d(V, T, d, mode);
    const P = (i) => [verts[i * 3], verts[i * 3 + 1], verts[i * 3 + 2]];
    let vol = 0;
    for (let i = 0; i < tris.length; i += 3) {
      const [a, b, c] = [P(tris[i]), P(tris[i + 1]), P(tris[i + 2])];
      vol += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
    }
    vol /= 6;
    assert.ok(Math.abs(vol - want) < 1e-5 * want, `${mode} ${d} ${vol}`);
  }
});

test('a_cache_hit_keeps_each_part_of_a_module_on_its_own_line', () => {
  const script = writeText(`${tmpDir()}/m.scad`,
    'module part2() {\n    cube([10, 10, 60]);\n    translate([10, 5, 2]) cube(5);\n}\n'
    + 'cube([50, 50, 2]);\npart2();\npart2();\n');
  const attribution = (idToNode) => Array.from(idToNode.values(),
    (n) => [n.position.line, n.call_sites.map((f) => f.line)])
    .sort((a, b) => a[0] - b[0] || String(a[1]).localeCompare(String(b[1])));
  const cache = new M.ManifoldCache();
  const [, first] = new M.Evaluator({ manifoldCache: cache }).evaluate(script, {});
  const [, second] = new M.Evaluator({ manifoldCache: cache }).evaluate(script, {});
  const [, uncached] = new M.Evaluator().evaluate(script, {});
  const want = [[2, [6]], [2, [7]], [3, [6]], [3, [7]], [5, []]];
  assert.deepEqual(attribution(uncached), want);
  assert.deepEqual(attribution(first), want);
  assert.deepEqual(attribution(second), want);
});

test('include_and_use_are_names_unless_a_file_follows', () => {
  const d = tmpDir();
  const bad = writeText(`${d}/bad.scad`, 'include');
  assert.throws(() => new M.Evaluator().evaluate(bad, {}));
  const script = writeText(`${d}/m.scad`,
    '// Author <someone@example.com>\nmodule m(include = undef, use = 2) if (include) cube(use);\nm(include = true);\n');
  const [, idToNode] = new M.Evaluator().evaluate(script, {});
  assert.deepEqual(Array.from(idToNode.values(), (n) => n.position.line), [2]);
});
