# WebAssembly build

The evaluator compiled with Emscripten, for browsers and Node.

## Build

```sh
emcmake cmake -S . -B build-wasm -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF
cmake --build build-wasm --target openscad_evaluator_wasm   # the JS binding
cmake --build build-wasm --target openscad-cpp-evaluator    # the CLI, run with node
```

`build-wasm/wasm/openscad_evaluator.js` + `.wasm` (~9 MB). The CLI is
`node build-wasm/tools/cli/openscad-cpp-evaluator.js in.scad -o out.stl`, with
the real file system.

## Using it

```js
const M = await OpenSCADEvaluator();            // the .js is a factory
M.FS.writeFile('/main.scad', 'cube(10);');      // files live in Emscripten's FS
const ev = new M.Evaluator({ echoFn: console.log });
const [bodies, idToNode] = ev.evaluate('/main.scad', { $preview: true });
const warnings = M.exportModel('/out.3mf', ev.geometry);
const bytes = M.FS.readFile('/out.3mf');
```

The API is the Python package's (`python/openscad_cpp_evaluator`), function for
function: `Evaluator`, `ManifoldCache`, `CancelSignal`, `FastContinueSignal`,
`exportModel`, `exportExtensions`, `listFonts`, `parse`, `parseAst`,
`parseAstString`, `formatSource`, `formatCsgTree`, `checkMesh`, `stripSlivers`,
`EvalError`, `ParseError`, `OscObject`. Names of functions, classes and options
are camelCase; every data shape (bodies, AST, coverage, profile, id_to_node)
keeps Python's keys, so the Python docstrings describe it. Body arrays are flat
typed arrays (`vert_properties` with `num_prop` per vertex). `wasm/api.js` and
`wasm/api.cpp` document the rest.

`parse_ast` has one implementation: `bindings/ast_to_py.cpp` is built here
unchanged, against `nb_shim/` (a few lines of nanobind over `emscripten::val`).

Libraries: write them under `/home/web_user/.local/share/OpenSCAD/libraries/`,
the default library folder of this (Linux-like) platform, and
`include <BOSL2/std.scad>` finds them.

## Differences from the native build

- **No threads.** Manifold runs serially, about 2-3x slower than the native
  build overall. `CancelSignal.request()` only lands when called from inside a
  callback (echoFn, a debug hook); to stop a render from outside, run it in a
  Worker and terminate the Worker.
- **Debugger hooks are synchronous.** To pause, a hook blocks until the host
  answers -- `Atomics.wait` in a Worker, with the page cross-origin isolated.
- **4 GB of memory at most** (wasm32).
- **Geometry handles need freeing**: `Evaluator.dispose()` frees the last one;
  each `evaluate()` frees the one before.
- The first render in a fresh page is slow while the browser optimises the
  code (seconds, then the steady speed).

## Demo

`wasm/demo/`: an editor, a Three.js viewport, the console, Preview/Render
(F5/F6), export to every format, and "Add library folder..." for BOSL2 and
friends. The evaluator runs in a Worker. Serve the repository root and open
`/wasm/demo/`:

```sh
python3 -m http.server 8000   # then http://localhost:8000/wasm/demo/
```

## Tests

```sh
node --test wasm/test_api.mjs   # tests/test_python_bindings.py, ported
```
