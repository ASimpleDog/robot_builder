// The generator of a static copy, run in Node as the page runs it: Pyodide, the package zip and MuJoCo in
// WebAssembly, started by the copy's own py.js.
//   node tools/py_check.mjs <static copy>
// The copy is what `bones static <dir> --python <runtime>` or tools/build_site.py (site/build/builder) writes.
// For each robot of the copy: builds it, compares the scene with the baked one (numbers to 1e-9), exports MJCF and
// loads it. Then one changed robot, a robot file, a URDF, a failing request, and the memory after 200 more builds.
// Prints the time of each build and the number of checks that failed.
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

const dir = process.argv[2];
if (!dir) { console.error('usage: node tools/py_check.mjs <static copy>'); process.exit(2); }
const at = (...p) => resolve(dir, ...p);
const { startPython } = await import(pathToFileURL(at('py.js')).href);
const { loadPyodide } = await import(pathToFileURL(at('py', 'pyodide.mjs')).href);
const mujoco = (await import(pathToFileURL(at('lib', 'mujoco', 'mujoco.js')).href)).default;
const quiet = { stdout: () => {}, stderr: (t) => console.error(t) };
const t0 = performance.now();
const mj = await mujoco();
const answer = await startPython(`${at('py')}/`, {
  loadPyodide: (o) => loadPyodide({ ...o, ...quiet }), mujoco: async () => mj, read: async (f) => new Uint8Array(readFileSync(at('py', f))),
});
console.log(`start ${Math.round(performance.now() - t0)} ms`);
const ask = (path, body) => { const t = performance.now(); const out = JSON.parse(answer(path, JSON.stringify(body))); return [out, performance.now() - t]; };

// Equal but for the last digits of a number: WebAssembly and the native build round a few sums differently.
const alike = (a, b) => {
  if (typeof a === 'number' && typeof b === 'number') return Math.abs(a - b) <= 1e-9;
  if (!a || !b || typeof a !== 'object' || typeof b !== 'object') return a === b;
  const keys = Object.keys(a);
  return Array.isArray(a) === Array.isArray(b) && keys.length === Object.keys(b).length && keys.every((k) => alike(a[k], b[k]));
};
let bad = 0;
const { robots } = JSON.parse(readFileSync(at('data', 'robots.json'), 'utf8'));
for (const { name } of robots) {
  const [scene] = ask('/api/build', { name });
  const times = [1, 2, 3].map(() => ask('/api/build', { name })[1]);
  const same = !scene.error && alike(scene, JSON.parse(readFileSync(at('data', `scene_${name}.json`), 'utf8')));
  const [x, ms] = ask('/api/export', { name, format: 'mjcf' });
  let loads = false;
  if (!x.error) { const m = mj.MjModel.from_xml_string(x.text); loads = m.nbody > 1; m.delete(); }
  if (!same || !loads) bad++;
  console.log(`${name.padEnd(13)} scene ${same ? 'as baked' : `DIFFERS ${scene.error || ''}`}; build ${Math.round(Math.min(...times))} ms; MJCF ${Math.round(ms)} ms, ${loads ? 'loads' : `FAILS ${x.error || ''}`}`);
}
const first = robots[0].name;
const [base] = ask('/api/build', { name: first });
const p = base.params.find((q) => q.independent && q.value > 0 && !/kg/.test(q.unit || ''));
if (p) {
  const [changed] = ask('/api/build', { name: first, overrides: { [p.name]: p.value * 1.1 } });
  const got = changed.params?.find((q) => q.name === p.name)?.value;
  if (Math.abs(got - p.value * 1.1) > 1e-6) bad++;
  console.log(`${first}: ${p.name} ${p.value} -> ${got}, mass ${base.info.mass.toFixed(3)} -> ${changed.info?.mass.toFixed(3)} kg`);
  const [y] = ask('/api/export', { name: first, overrides: { [p.name]: p.value * 1.1 }, format: 'yaml', rename: { label: 'Mine', name: 'mine' } });
  if (!/^name: mine$/m.test(y.text || '')) bad++;
  console.log(`robot file: ${(y.text || y.error).length} characters, ${/^name: mine$/m.test(y.text || '') ? 'renamed' : 'NOT renamed'}`);
}
const [u] = ask('/api/export', { name: first, format: 'urdf' });
console.log(`URDF: ${u.text ? `${u.text.length} characters` : u.error}`);
const [e] = ask('/api/build', { name: 'no_such_robot' });
if (!e.error || u.error) bad++;
console.log(`a request for a robot that is not there: ${e.error ? 'reported' : 'NOT reported'}`);
const before = process.memoryUsage().rss;
for (let i = 0; i < 200; i++) ask('/api/build', { name: first, overrides: p ? { [p.name]: p.value * (1 + i / 1000) } : {} });
console.log(`200 more builds: memory ${Math.round(before / 1e6)} -> ${Math.round(process.memoryUsage().rss / 1e6)} MB`);
console.log(`${bad} failed`);
process.exit(bad ? 1 : 0);
