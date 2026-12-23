// Motion sweep for the browser gait, run in Node on the same web/sim.js:
//   node tools/sim_sweep.mjs <dir with MJCF files> [name pattern]
// For every four-footed model in the directory: forward at 0.3 and 0.6 m/s (0.9 too under 25 kg), backward,
// sideways, turning on the spot, walking an arc, and a sideways shove while standing. Prints one line per model
// and the number of failed cases. `python -m robot_bones static <dir>` writes such files as <dir>/data/sim_*.xml.
import { readFileSync, readdirSync } from 'node:fs';
import { join } from 'node:path';
import { loadMujoco, Sim, Gait } from '../src/robot_bones/web/sim.js';

const [dir, pattern = '.'] = process.argv.slice(2);
if (!dir) { console.error('usage: node tools/sim_sweep.mjs <dir with MJCF files> [name pattern]'); process.exit(2); }
const only = new RegExp(pattern);
const mj = await loadMujoco();
const SEC = 8;
const cases = [['fwd', 0.3, 0, 0], ['fwd', 0.6, 0, 0], ['fwd', 0.9, 0, 0], ['back', -0.18, 0, 0], ['side', 0, 0.2, 0], ['turn', 0, 0, 0.61], ['arc', 0.3, 0, 0.61]];
let bad = 0, total = 0;
for (const f of readdirSync(dir).filter((x) => x.endsWith('.xml') && only.test(x)).sort()) {
  const sim = new Sim(mj, readFileSync(join(dir, f), 'utf8'));
  const g = new Gait(sim);
  if (!g.ok) { sim.dispose(); continue; }
  sim.gait = g;
  const k = sim.autoStiffness() ?? 2;
  sim.setStiffness(k);
  const out = [];
  for (const [name, vx, vy, wz] of cases) {
    if (vx > 0.7 && sim.mass > 25) continue;
    sim.reset();
    Object.assign(g.cmd, { on: true, vx, vy, wz });
    let fell = null;
    for (let t = 0; t < SEC && fell === null; t += 0.02) { sim.step(Math.round(0.02 / sim.dt)); if (sim.fallen) fell = t; }
    const p = sim.basePos(), went = Math.hypot(p[0], p[1]), want = wz ? null : Math.hypot(vx, vy) * SEC;
    const ok = fell === null && (want === null || went > 0.8 * want);
    total++; if (!ok) bad++;
    out.push(`${name} ${vx || vy || wz}: ${fell !== null ? `fell at ${fell.toFixed(1)} s` : want === null ? 'ok' : `${went.toFixed(1)}/${want.toFixed(1)} m`}${ok ? '' : ' !'}`);
  }
  sim.reset(); g.cmd.on = false;
  sim.step(Math.round(1 / sim.dt));
  sim.push([0, 1, 0], 0.5 * sim.mass);                       // 0.5 N·s per kg, sideways
  sim.step(Math.round(2.5 / sim.dt));
  total++; if (sim.fallen) bad++;
  out.push(`shove: ${sim.fallen ? 'fell !' : `tilt ${(sim.tilt * 57.3).toFixed(1)} deg`}`);
  console.log(`${f.replace(/\.xml$/, '').padEnd(36)} ${k}x  ${out.join('  |  ')}`);
  sim.dispose();
}
console.log(`${total} cases, ${bad} failed`);
process.exit(bad ? 1 : 0);
