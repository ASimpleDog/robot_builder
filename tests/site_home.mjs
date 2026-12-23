// Run the script of the homepage (site/home.js) in Node with a stand-in for the page and for the 3D view.
//   node tests/site_home.mjs FOLDER [reduce]
// FOLDER holds home.js, data/hero.json and builder/viewer.js (the stand-in, written by tests/test_site.py).
// "reduce" runs it the way a reader who asked for reduced motion gets it. Prints one line of JSON.
import { readFileSync } from 'node:fs';
import { fileURLToPath, pathToFileURL } from 'node:url';
import path from 'node:path';

const folder = path.resolve(process.argv[2]);
const reduce = process.argv[3] === 'reduce';

const els = {};
function element(id) {
  const listeners = {};
  return {
    id, value: '', textContent: '', dataset: { src: 'data/hero.json' }, style: {}, clientWidth: 1200, clientHeight: 800,
    classList: { add() {} },
    addEventListener(kind, fn) { (listeners[kind] ||= []).push(fn); },
    fire(kind, event = {}) { for (const fn of listeners[kind] || []) fn({ target: this, preventDefault() {}, ...event }); },
    querySelector: () => element('inner'),
    getBoundingClientRect: () => ({ left: 0, right: 0, top: 0, bottom: 0 }),
  };
}
const frames = [];
Object.assign(globalThis, {
  document: { getElementById: (id) => (els[id] ||= element(id)) },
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
out.errors = errors;
console.log(JSON.stringify(out));
