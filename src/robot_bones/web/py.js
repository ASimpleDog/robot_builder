// The generator in the page. A copy of the viewer that has no server behind it runs the same Python here, in
// Pyodide, when a dimension or a motor changes. MuJoCo has no Pyodide build, so the package's stand-in for the
// `mujoco` module (mujoco_web.py) writes each model as MJCF and hands it to the MuJoCo WebAssembly build that the
// page already uses for physics. This file is a module worker: the page posts {id, dir, path, body} and gets
// {id, text} back, the JSON the server would have sent. The first message starts Python (about 16 MB of files,
// fetched once and then cached by the browser).

const PACKAGES = ['numpy', 'pyyaml', 'ruamel.yaml'];
const BOOT = `
import importlib.util, sys
sys.path.insert(0, "/bones")
spec = importlib.util.spec_from_file_location("mujoco", "/bones/robot_bones/mujoco_web.py")
mujoco = importlib.util.module_from_spec(spec)
sys.modules["mujoco"] = mujoco          # before the package is imported: its modules ask for "mujoco"
spec.loader.exec_module(mujoco)
import bones_page
mujoco.use(mujoco.JsBackend(bones_page.mj))
from robot_bones import server

def answer(path, body):
    try:
        return server.answer_text(path, body)
    finally:
        mujoco.release()
`;

// `dir` is the folder with the Pyodide runtime, the wheels and robot_bones.zip. Returns answer(path, bodyText).
export async function startPython(dir, { loadPyodide, mujoco, read } = {}) {
  loadPyodide ||= (await import(/* webpackIgnore: true */ `${dir}pyodide.mjs`)).loadPyodide;
  mujoco ||= (await import('./lib/mujoco/mujoco.js')).default;
  read ||= (file) => fetch(dir + file).then((r) => { if (!r.ok) throw new Error(`${file}: ${r.status}`); return r.arrayBuffer(); });
  const [py, mj, zip] = await Promise.all([loadPyodide({ indexURL: dir }), mujoco(), read('robot_bones.zip')]);
  await py.loadPackage(PACKAGES);
  py.unpackArchive(zip, 'zip', { extractDir: '/bones' });
  py.registerJsModule('bones_page', { mj });
  py.runPython(BOOT);
  const answer = py.globals.get('answer');
  return (path, body) => answer(path, body);
}

if (typeof WorkerGlobalScope !== 'undefined' && self instanceof WorkerGlobalScope) {
  let python = null;
  self.onmessage = async ({ data: { id, dir, path, body } }) => {
    try {
      python ||= startPython(dir);
      const answer = await python;
      self.postMessage({ id, text: path ? answer(path, body) : '{}' });   // no path: only start Python
    } catch (e) {
      python = null;
      self.postMessage({ id, text: JSON.stringify({ error: String(e?.message || e) }) });
    }
  };
}
