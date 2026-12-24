// Run the script of the homepage (site/home.js) in Node with a stand-in for the page and for the 3D view.
//   node tests/site_home.mjs FOLDER [reduce]
// FOLDER holds home.js, blend.js, data/hero.json, the models data/hero_sim_<motor>.json, and builder/viewer.js and
// builder/sim.js (the stand-ins, written by tests/test_site.py).
// "reduce" runs it the way a reader who asked for reduced motion gets it. Prints one line of JSON.
import { readFileSync } from 'node:fs';
import { fileURLToPath, pathToFileURL } from 'node:url';
import path from 'node:path';

const folder = path.resolve(process.argv[2]);
const reduce = process.argv[3] === 'reduce';

const els = {};
// the texts that the page keeps on its elements name themselves here
const dataset = { src: 'data/hero.json', sim: 'data/hero_sim_', run: 'run', loading: 'loading', stop: 'stop', still: 'still', drive: 'drive', fell: 'fell', failed: 'failed' };
function element(id) {
  const listeners = {}, inner = {};
  return {
    id, value: '', textContent: '', hidden: false, dataset, style: {}, attributes: {}, clientWidth: 1200, clientHeight: 800,
    classList: { add() {}, toggle() {} },
    setAttribute(name, value) { this.attributes[name] = value; },
    addEventListener(kind, fn) { (listeners[kind] ||= []).push(fn); },
    fire(kind, event = {}) { for (const fn of listeners[kind] || []) fn({ target: this, preventDefault() {}, ...event }); },
    querySelector: (selector) => (inner[selector] ||= element(`${id} ${selector}`)),
    querySelectorAll: () => [],
    contains: () => false,
    getBoundingClientRect: () => ({ left: 0, right: 0, top: 0, bottom: 0 }),
  };
}
const frames = [], keys = {};
Object.assign(globalThis, {
  document: { getElementById: (id) => (els[id] ||= element(id)), activeElement: null },
  addEventListener: (kind, fn) => { (keys[kind] ||= []).push(fn); },
  matchMedia: () => ({ matches: reduce }),
  location: { href: pathToFileURL(path.join(folder, 'index.html')).href },
  fetch: async (url) => ({ json: async () => JSON.parse(readFileSync(fileURLToPath(url), 'utf8')) }),
  requestAnimationFrame: (fn) => frames.push(fn),
  ResizeObserver: class { observe() {} },
  IntersectionObserver: class { observe() {} },
});
// run the queued frames, each one second after the last, until the page asks for no more
function settle() {
  let now = performance.now();
  for (let i = 0; frames.length && i < 100; i++) frames.shift()(now += 1000);
  if (frames.length) throw new Error('the page keeps asking for frames');
}

const errors = [];
const log = console.error;
console.error = (...a) => errors.push(a.map(String).join(' '));
await import(pathToFileURL(path.join(folder, 'home.js')).href);
await new Promise((r) => setTimeout(r, 50));    // start() is async
console.error = log;
const viewer = globalThis.__viewer;
if (!viewer) throw new Error(`the page did not start: ${errors.join('; ')}`);

const stator = () => viewer.last.geoms.find((g) => g.role === 'stator').size[0];
const data = JSON.parse(readFileSync(path.join(folder, 'data', 'hero.json'), 'utf8'));
const out = { start: { stator: stator(), mass: viewer.last.info.mass, tau: els['r-tau'].textContent }, motors: {} };

for (const m of data.motors) {
  els.dims.fire('change', { target: { name: 'motor', value: m.name } });
  settle();
  out.motors[m.name] = { stator: stator(), mass: viewer.last.info.mass, tau: els['r-tau'].textContent };
}
els['dim-x'].value = String(data.x.values.at(-1));
els['dim-x'].fire('input');
settle();
out.long = { mass: viewer.last.info.mass, shown: els['dim-x-v'].textContent };

// ---- the physics: start it, drive forward, move a slider, stop
const wait = (ms) => new Promise((r) => setTimeout(r, ms));
const key = (kind, code) => { for (const fn of keys[kind] || []) fn({ code, preventDefault() {} }); };
const run = els['sim-run'], label = () => run.querySelector('span').textContent;
for (const id of ['dim-x', 'dim-y']) { els[id].value = String(data[id.at(-1)].values.at(-1)); els[id].fire('input'); }
settle();
run.fire('click');
await wait(60);
const sims = globalThis.__sims, first = sims.at(-1);     // builder/sim.js was loaded by the click
out.sim = { label: label(), pressed: run.attributes['aria-pressed'], pad: !els.pad.hidden, caption: els.caption.textContent, corner: first.xml, stiffness: first.k };
key('keydown', 'KeyW');
out.sim.forward = { ...first.gait.cmd };
for (let i = 0; i < 50; i++) viewer.onFrame(0.02);                  // one second
out.sim.walked = { steps: first.steps, robot: first.pos[0], camera: viewer.camera.position.x, target: viewer.controls.target.x, drawn: first.applied === viewer.view };
key('keyup', 'KeyW');
out.sim.released = { ...first.gait.cmd };
first.fallen = true;
viewer.onFrame(0.02);
out.sim.fell = els.caption.textContent;
key('keydown', 'KeyR');
out.sim.reset = { caption: els.caption.textContent, camera: viewer.camera.position.x, resets: first.resets };
// a slider in the middle of the grid: the simulation of the old robot ends, and one of the new robot starts
els['dim-x'].value = String((data.x.values[0] + data.x.values.at(-1)) / 2);
els['dim-x'].fire('input');
out.sim.edited = { disposed: first.disposed === true, label: label() };
els['dim-x'].fire('change');
settle();
await wait(320);
out.sim.middle = { count: sims.length, xml: sims.at(-1).xml, label: label() };
run.fire('click');
out.sim.stopped = { disposed: sims.at(-1).disposed === true, label: label(), pad: !els.pad.hidden, caption: els.caption.textContent };
out.errors = errors;
console.log(JSON.stringify(out));
