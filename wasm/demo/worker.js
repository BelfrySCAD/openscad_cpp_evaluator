// Runs the evaluator off the page's thread, so a long render never freezes it.
// Messages in: {type: 'render', source, preview} | {type: 'export', ext} |
// {type: 'addFiles', files: [{path, data}]}. Out: 'ready', 'echo', 'result',
// 'exported', 'error'.
const EVALUATOR_JS = new URL('../../build-wasm/wasm/openscad_evaluator.js', self.location).href;
importScripts(EVALUATOR_JS);

// OpenSCAD's default library folder on Linux, which is what this build is:
// a library put here is found by include <NAME/...> with no setup.
const LIBRARIES = '/home/web_user/.local/share/OpenSCAD/libraries';
let M;
let evaluator;

// The .wasm sits beside the .js, not beside this worker.
OpenSCADEvaluator({ locateFile: (f) => new URL(f, EVALUATOR_JS).href }).then((mod) => {
  M = mod;
  evaluator = new M.Evaluator({
    echoFn: (msg) => postMessage({ type: 'echo', msg }),
    manifoldCache: new M.ManifoldCache(0),
  });
  postMessage({ type: 'ready', formats: M.exportExtensions() });
}).catch((e) => postMessage({ type: 'error', msg: `Could not start the evaluator: ${e.message ?? e}` }));

function mkdirs(path) {
  let dir = '';
  for (const part of path.split('/').slice(1, -1)) {
    dir += '/' + part;
    if (!M.FS.analyzePath(dir).exists) M.FS.mkdir(dir);
  }
}

onmessage = ({ data }) => {
  try {
    if (data.type === 'render') {
      M.FS.writeFile('/main.scad', data.source);
      const t0 = performance.now();
      const [bodies] = evaluator.evaluate('/main.scad', { $preview: data.preview });
      const ms = performance.now() - t0;
      const transfer = bodies.flatMap((b) => [b.vert_properties.buffer, b.tri_verts.buffer]);
      postMessage({ type: 'result', bodies, ms, preview: data.preview }, transfer);
    } else if (data.type === 'export') {
      if (!evaluator.geometry) throw new Error('Nothing rendered yet.');
      const path = '/export' + data.ext;
      const warnings = M.exportModel(path, evaluator.geometry);
      const bytes = M.FS.readFile(path);
      M.FS.unlink(path);
      postMessage({ type: 'exported', ext: data.ext, bytes, warnings }, [bytes.buffer]);
    } else if (data.type === 'addFiles') {
      for (const f of data.files) {
        const path = `${LIBRARIES}/${f.path}`;
        mkdirs(path);
        M.FS.writeFile(path, new Uint8Array(f.data));
      }
      postMessage({ type: 'echo', msg: `Added ${data.files.length} library files.` });
    }
  } catch (e) {
    postMessage({ type: 'error', msg: e.message ?? String(e) });
  }
};
