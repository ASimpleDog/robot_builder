// Design map in Node, on the same web/sim.js as the page:
//   python -m robot_bones designmap asimpledog --out build/designmap/asimpledog.json
//   node tools/design_map.mjs build/designmap/asimpledog.json [speed m/s] [seconds] [terrain.json]
// Every cell of the grid (two size parameters stepped, the rest as in the spec) gets its own MuJoCo model and trots
// straight ahead with the servo stiffness chosen for the current design. Prints one table per measure, y upwards,
// and the results as one line of JSON at the end. terrain.json is a file written by `python -m robot_bones static`.
import { readFileSync } from 'node:fs';
import { loadMujoco, flatStiffness, trotTrial } from '../src/robot_bones/web/sim.js';

const [file, speed = '0.4', seconds = '8', terrainFile = ''] = process.argv.slice(2);
if (!file) { console.error('usage: node tools/design_map.mjs <grid.json> [speed m/s] [seconds] [terrain.json]'); process.exit(2); }
const G = JSON.parse(readFileSync(file, 'utf8')), nx = G.x.values.length, ny = G.y.values.length;
const terrain = terrainFile ? JSON.parse(readFileSync(terrainFile, 'utf8')) : null;
const mj = await loadMujoco();
const home = G.cells[G.y.at * nx + G.x.at];
const k = (home.xml && flatStiffness(mj, home.xml)) ?? 2;
const res = G.cells.map((c) => (c.xml ? trotTrial(mj, c.xml, { v: +speed, T: +seconds, k, terrain }) : { ok: false }));
const table = (title, f) => {
  console.log(`\n${title}`);
  for (let j = ny - 1; j >= 0; j--) console.log(String(G.y.values[j]).padStart(8), res.slice(j * nx, j * nx + nx).map((r) => String(r.ok ? f(r) : 'x').padStart(7)).join(''));
  console.log(' '.repeat(8), G.x.values.map((v) => String(v).padStart(7)).join(''));
};
console.log(`${G.name}: ${G.x.name} (across) by ${G.y.name} (up), ${speed} m/s for ${seconds} s${terrain ? ` on ${terrainFile.replace(/^.*[\\/]/, '')}` : ''}, stiffness ${k}x`);
table('cost of transport', (r) => (r.fell ? 'fell' : r.cot === null ? '-' : r.cot.toFixed(2)));
table('share of peak torque in use', (r) => r.use.toFixed(2));
table('body sway, deg', (r) => r.sway.toFixed(2));
table('distance, m', (r) => r.dist.toFixed(2));
const round = (r) => Object.fromEntries(Object.entries(r).map(([key, v]) => [key, typeof v === 'number' ? +v.toFixed(4) : v]));
console.log(JSON.stringify({ k, x: G.x, y: G.y, results: res.map(round) }));
process.exit(0);
