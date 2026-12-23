// Terrain sweep for the browser gait, run in Node on the same web/sim.js:
//   node tools/terrain_sweep.mjs <static site data dir> [robots] [terrains] [speed m/s] [seconds]
// Every four-footed model (sim_<robot>.xml) trots straight ahead over every terrain (terrain_<type>.json) from the
// flat patch in the middle. Prints one line per robot and the number of falls; a run ends early when the robot gets
// within 0.5 m of the terrain's rim. `python -m robot_bones static <dir>` writes both kinds of file to <dir>/data.
import { readFileSync, existsSync } from 'node:fs';
import { join } from 'node:path';
import { loadMujoco, Sim, Gait, withTerrain, flatStiffness } from '../src/robot_bones/web/sim.js';

const [dir, robots = 'asimpledog,go2,b2,anymal_b,anymal_c,mini_cheetah,spot', types = 'rough,wave,slope_up,slope_down,stairs_up,stairs_down,boxes', speed = '0.3', seconds = '14'] = process.argv.slice(2);
if (!dir) { console.error('usage: node tools/terrain_sweep.mjs <static site data dir> [robots] [terrains] [speed m/s] [seconds]'); process.exit(2); }
const mj = await loadMujoco();
let total = 0, bad = 0;
for (const r of robots.split(',')) {
  const f = join(dir, `sim_${r}.xml`);
  if (!existsSync(f)) { console.log(`${r}: no ${f}`); continue; }
  const xml = readFileSync(f, 'utf8'), k = flatStiffness(mj, xml) ?? 2, out = [];
  for (const ty of types.split(',')) {
    const t = JSON.parse(readFileSync(join(dir, `terrain_${ty}.json`), 'utf8'));
    const sim = new Sim(mj, withTerrain(xml, t)), g = new Gait(sim);
    if (!g.ok) { sim.dispose(); continue; }
    sim.gait = g; sim.setStiffness(k); sim.reset();
    sim.step(Math.round(1.5 / sim.dt));
    Object.assign(g.cmd, { on: true, vx: +speed, vy: 0, wz: 0 });
    const edge = Math.min(t.size[0], t.size[1]) / 2 - 0.5;
    let fell = null;
    for (let s = 0; s < +seconds && fell === null; s += 0.02) {
      sim.step(Math.round(0.02 / sim.dt));
      if (sim.fallen) fell = s;
      const p = sim.basePos();
      if (Math.abs(p[0]) > edge || Math.abs(p[1]) > edge) break;
    }
    const p = sim.basePos();
    total++; if (fell !== null) bad++;
    out.push(`${ty}: ${fell !== null ? `fell at ${fell.toFixed(1)} s (x ${p[0].toFixed(2)}) !` : `x ${p[0].toFixed(2)} z ${p[2].toFixed(2)}`}`);
    sim.dispose();
  }
  console.log(`${r.padEnd(13)} ${k}x  ${out.join('  |  ')}`);
}
console.log(`${total} cases, ${bad} falls`);
process.exit(0);
