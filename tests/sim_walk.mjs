// Runs the browser physics module in Node (same MuJoCo WebAssembly build, same sim.js):
//   node tests/sim_walk.mjs <model.xml> [terrain.json] [injected-out.xml]
// Prints one JSON line: the chosen servo stiffness, then the state after standing, trotting forward, turning on
// the spot, backing up and stopping, and after standing at 1x stiffness.
import { readFileSync, writeFileSync } from 'node:fs';
import { loadMujoco, Sim, Gait, withTerrain, flatStiffness } from '../src/robot_bones/web/sim.js';

const [model, terrain, out] = process.argv.slice(2);
const flat = readFileSync(model, 'utf8');
let xml = flat;
if (terrain) { xml = withTerrain(xml, JSON.parse(readFileSync(terrain, 'utf8'))); if (out) writeFileSync(out, xml); }
const mj = await loadMujoco();
const sim = new Sim(mj, xml);
const gait = new Gait(sim);
sim.gait = gait.ok ? gait : null;
const stiffness = terrain && gait.ok ? flatStiffness(mj, flat) : sim.autoStiffness();   // the stiffness is chosen on flat ground
if (terrain && stiffness) { sim.setStiffness(stiffness); sim.reset(); }
const yaw = () => { const q = sim.data.qpos, a = sim.free.qadr; return Math.atan2(2 * (q[a + 3] * q[a + 6] + q[a + 4] * q[a + 5]), 1 - 2 * (q[a + 5] ** 2 + q[a + 6] ** 2)); };
const snap = () => { const r = sim.readout(); return { t: r.time, base: r.base, yaw: sim.free ? yaw() : 0, tilt: r.tilt, fallen: r.fallen, load: r.feet.reduce((a, f) => a + f.force, 0) / r.weight, use: Math.max(0, ...r.torque.map((x) => x.hold)) }; };
const run = (sec) => { sim.step(Math.round(sec / sim.dt)); return snap(); };
const res = { stiffness, feet: sim.feet.length, gait: gait.ok, z0: sim.z0, stand: run(3) };
if (gait.ok) {
  const c = gait.cmd;
  Object.assign(c, { on: true, vx: 0.3, vy: 0, wz: 0 });
  res.walk = run(5);
  Object.assign(c, { vx: 0, wz: 0.6 });
  res.turn = run(3);
  Object.assign(c, { vx: -0.18, wz: 0 });
  res.back = run(3);
  c.on = false;
  res.stop = run(1.5);
  sim.setStiffness(1);                       // the gains as exported: the weight feedforward alone has to hold the pose
  sim.reset();
  res.soft = run(3);
}
sim.dispose();
console.log(JSON.stringify(res));
