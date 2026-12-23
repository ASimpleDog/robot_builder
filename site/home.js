// The small builder on the homepage: one robot, two lengths and the motor type.
// A static page cannot build a robot, so data/hero.json holds the robot at the nodes of a grid of the two lengths,
// for each motor. All of these scenes have the same structure, and the page interpolates between the four nodes
// around the slider position. The drawing is the builder's own 3D view.
import { Viewer } from './builder/viewer.js';

const $ = (id) => document.getElementById(id);
const hero = $('hero'), stage = $('stage');
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;

// a scene stored as its difference from the first one (static_site._delta)
const open = (base, d) => {
  const sc = { ...base };
  for (const [k, v] of Object.entries(d)) sc[k] = 'all' in v ? v.all : base[k].map((x, i) => (i in v.at ? v.at[i] : x));
  return sc;
};

// a + (b - a) k for every number of two values of the same structure; a quaternion is made unit length again
function mix(a, b, k, key) {
  if (typeof a === 'number') return a + (b - a) * k;
  if (Array.isArray(a)) {
    const out = a.map((x, i) => mix(x, b[i], k));
    if (key === 'quat') { const n = Math.hypot(...out) || 1; return out.map((x) => x / n); }
    return out;
  }
  if (a && typeof a === 'object') { const out = {}; for (const key2 of Object.keys(a)) out[key2] = mix(a[key2], b[key2], k, key2); return out; }
  return a;
}

async function start() {
  const data = await (await fetch(new URL(hero.dataset.src, location.href))).json();
  const xs = data.x.values, ys = data.y.values;
  // the first scene of a motor differs from data.base, the others from that first scene
  const cells = data.cells.map((grid) => { const first = open(data.base, grid[0]); return grid.map((d, i) => (i ? open(first, d) : first)); });
  const state = { x: data.x.start, y: data.y.start, m: data.motors.findIndex((m) => m.name === data.start_motor), from: null, t: 1 };

  const node = (vs, v) => { let i = 0; while (i < vs.length - 2 && v > vs[i + 1]) i++; return [i, Math.min(1, Math.max(0, (v - vs[i]) / (vs[i + 1] - vs[i])))]; };
  function sceneOf(m) {
    const [i, u] = node(xs, state.x), [j, v] = node(ys, state.y), g = cells[m], n = xs.length;
    return mix(mix(g[j * n + i], g[j * n + i + 1], u), mix(g[(j + 1) * n + i], g[(j + 1) * n + i + 1], u), v);
  }

  const viewer = new Viewer(stage);
  viewer.controls.enableZoom = false;       // the wheel scrolls the page
  viewer.controls.enablePan = false;
  viewer.renderer.domElement.style.touchAction = 'pan-y';

  // the title block covers the left of the stage, so the picture moves to the middle of what is left
  function offset() {
    const w = stage.clientWidth, h = stage.clientHeight, sheet = hero.querySelector('.sheet').getBoundingClientRect(), box = stage.getBoundingClientRect();
    const over = sheet.top < box.bottom && sheet.bottom > box.top ? Math.max(0, sheet.right - box.left) : 0;
    if (over > 0 && over < w * 0.6) viewer.camera.setViewOffset(w, h, -over / 2, 0, w, h); else viewer.camera.clearViewOffset();
    viewer.dirty = true;
  }
  new ResizeObserver(offset).observe(stage);

  let queued = false;
  function draw() {
    queued = false;
    let sc = sceneOf(state.m);
    if (state.from != null && state.t < 1) sc = mix(sceneOf(state.from), sc, 1 - (1 - state.t) ** 3);
    viewer.clear();
    const view = viewer.add(sc);
    view.vis.sites = false;                 // the key points belong to the full builder
    view.refresh();
    $('r-mass').textContent = sc.info.mass.toFixed(2);
    $('r-height').textContent = Math.round(sc.info.base_height * 1000);
    $('r-tau').textContent = data.motors[state.m].tau_peak;
  }
  const ask = () => { if (!queued) { queued = true; requestAnimationFrame(draw); } };

  draw();
  offset();
  // frame the tallest robot of the range, so the view holds every slider position
  { const keep = [state.x, state.y]; state.x = xs.at(-1); state.y = ys.at(-1); draw(); viewer.fit({ immediate: true, pad: 1.02 }); [state.x, state.y] = keep; draw(); }
  hero.classList.add('live');

  // the robot turns slowly until the reader takes over
  let touched = still;
  viewer.controls.autoRotate = !touched;
  viewer.controls.autoRotateSpeed = 0.7;
  const take = () => { touched = true; viewer.controls.autoRotate = false; };
  stage.addEventListener('pointerdown', take);
  new IntersectionObserver(([e]) => { viewer.controls.autoRotate = e.isIntersecting && !touched; }).observe(stage);

  const fmt = (v) => `${(+v).toFixed(1).replace(/\.0$/, '')} mm`;
  for (const [id, key] of [['dim-x', 'x'], ['dim-y', 'y']]) {
    const el = $(id);
    el.addEventListener('input', () => { take(); state[key] = +el.value; $(`${id}-v`).textContent = fmt(el.value); ask(); });
  }
  $('dims').addEventListener('change', (e) => {
    if (e.target.name !== 'motor') return;
    take();
    state.from = state.m;
    state.m = data.motors.findIndex((m) => m.name === e.target.value);
    if (still) { state.t = 1; ask(); return; }
    const t0 = performance.now();
    const step = (now) => { state.t = Math.min(1, (now - t0) / 320); draw(); if (state.t < 1) requestAnimationFrame(step); };
    requestAnimationFrame(step);
  });
  $('dims').addEventListener('submit', (e) => e.preventDefault());
}

start().catch((e) => console.error('The builder on this page did not start:', e));
