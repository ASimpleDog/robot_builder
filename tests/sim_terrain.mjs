// Trots a four-footed model over a generated terrain in Node, on the same web/sim.js the page uses:
//   node tests/sim_terrain.mjs <model.xml> <terrain.json> [speed m/s] [seconds]
// Prints one JSON line: where the robot got to, the ground height there, the largest body tilt on the way, whether
// it fell, and how far ground() is from the terrain payload at its grid points.
import { readFileSync } from 'node:fs';
import { loadMujoco, Sim, Gait, withTerrain, flatStiffness } from '../src/robot_bones/web/sim.js';

const [model, terrain, speed = '0.3', seconds = '10'] = process.argv.slice(2);
const xml = readFileSync(model, 'utf8'), t = JSON.parse(readFileSync(terrain, 'utf8'));
const mj = await loadMujoco();
const stiffness = flatStiffness(mj, xml) ?? 2;
const sim = new Sim(mj, withTerrain(xml, t));
const gait = new Gait(sim);
sim.gait = gait;
sim.setStiffness(stiffness);
sim.reset();

const hts = new Int16Array(Uint8Array.from(atob(t.heights), (c) => c.charCodeAt(0)).buffer);
let lookup = 0;
for (let iy = 0; iy < t.nrow; iy += 7) for (let ix = 0; ix < t.ncol; ix += 5) {
  const x = t.origin[0] - t.size[0] / 2 + t.size[0] * ix / (t.ncol - 1), y = t.origin[1] - t.size[1] / 2 + t.size[1] * iy / (t.nrow - 1);
  lookup = Math.max(lookup, Math.abs(sim.ground(x, y) - hts[iy * t.ncol + ix] / 1000));
}

sim.step(Math.round(1.5 / sim.dt));
const z0 = sim.basePos()[2] - sim.ground(0, 0);
Object.assign(gait.cmd, { on: true, vx: +speed, vy: 0, wz: 0 });
const edge = Math.min(t.size[0], t.size[1]) / 2 - 0.5;
let tilt = 0, fell = null;
for (let s = 0; s < +seconds && fell === null; s += 0.02) {
  sim.step(Math.round(0.02 / sim.dt));
  tilt = Math.max(tilt, sim.tilt);
  if (sim.fallen) fell = s;
  const p = sim.basePos();
  if (Math.abs(p[0]) > edge || Math.abs(p[1]) > edge) break;       // stop short of the terrain's rim
}
const p = sim.basePos();
console.log(JSON.stringify({ stiffness, z0, base: p, ground: sim.ground(p[0], p[1]), tilt, fell, lookup }));
sim.dispose();
