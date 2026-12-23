// Trot one robot and record its joints, in Node on the same web/sim.js as the page:
//   bones build asimpledog -o out/asimpledog.xml
//   node tools/trot_log.mjs out/asimpledog.xml [out.csv] [speed m/s] [seconds] [terrain.json]
// The robot trots straight ahead with the servo stiffness the page would choose. The CSV has 100 rows a second:
// torque, angle and speed of every joint, the normal force on every foot and the position of the trunk. Prints one
// line per joint: largest and root-mean-square torque, the largest as a share of the motor's peak torque, and the
// work. terrain.json is a file written by `bones static`.
import { readFileSync, writeFileSync } from 'node:fs';
import { loadMujoco, flatStiffness, trotTrial, logCsv, logSummary } from '../src/robot_bones/web/sim.js';

const [file, out = '', speed = '0.4', seconds = '8', terrainFile = ''] = process.argv.slice(2);
if (!file) { console.error('usage: node tools/trot_log.mjs <model.xml> [out.csv] [speed m/s] [seconds] [terrain.json]'); process.exit(2); }
const xml = readFileSync(file, 'utf8');
const terrain = terrainFile ? JSON.parse(readFileSync(terrainFile, 'utf8')) : null;
const mj = await loadMujoco();
const k = flatStiffness(mj, xml) ?? 2;
const r = trotTrial(mj, xml, { v: +speed, T: +seconds, k, terrain, log: 100 });
if (!r.ok) { console.error('this model has no four feet to trot on'); process.exit(1); }
const csv = out || file.replace(/\.xml$/, '') + '_joints.csv';
writeFileSync(csv, logCsv(r.log));
console.log(`${speed} m/s for ${r.t.toFixed(1)} s, stiffness ${k}x, ${r.dist.toFixed(2)} m${r.fell ? ', fell' : ''}; ${r.log.rows} rows in ${csv}`);
console.log(`${'joint'.padEnd(14)}${'max N·m'.padStart(9)}${'rms N·m'.padStart(9)}${'of peak'.padStart(9)}${'work J'.padStart(9)}`);
for (const j of logSummary(r.log)) console.log(`${j.name.padEnd(14)}${j.max.toFixed(2).padStart(9)}${j.rms.toFixed(2).padStart(9)}${`${Math.round(j.use * 100)} %`.padStart(9)}${j.work.toFixed(1).padStart(9)}`);
process.exit(0);
