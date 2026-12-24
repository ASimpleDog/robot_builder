// The small builder on the homepage: one robot, two lengths and the motor type, and its physics when the reader
// starts it. A static page cannot build a robot, so data/hero.json holds the robot at the nodes of a grid of the two
// lengths, for each motor. All of these scenes have the same structure, and the page mixes the four nodes around the
// slider position (blend.js). The drawing is the builder's own 3D view. The physics is the builder's simulation
// (builder/sim.js, MuJoCo in WebAssembly, about 6 MB), fetched with the model of the chosen motor on the first start.
import { Viewer, T } from './builder/viewer.js';
import { open, mix, node, corners, modelXml } from './blend.js';

const $ = (id) => document.getElementById(id);
const hero = $('hero'), stage = $('stage');
const still = matchMedia('(prefers-reduced-motion: reduce)').matches;

// The clip of the build in Fusion is fetched and played once it comes into view, and pauses when it leaves.
// A reader who asked for less motion starts it with its own controls.
const clip = $('fusion-clip');
if (clip && !still && typeof IntersectionObserver !== 'undefined') {
  new IntersectionObserver(([entry]) => {
    if (entry.isIntersecting) clip.play().catch(() => {});
    else clip.pause();
  }, { threshold: 0.35 }).observe(clip);
}

async function start() {
  const data = await (await fetch(new URL(hero.dataset.src, location.href))).json();
  const xs = data.x.values, ys = data.y.values;
  // the first scene of a motor differs from data.base, the others from that first scene
  const cells = data.cells.map((grid) => { const first = open(data.base, grid[0]); return grid.map((d, i) => (i ? open(first, d) : first)); });
  const state = { x: data.x.start, y: data.y.start, m: data.motors.findIndex((m) => m.name === data.start_motor), from: null, t: 1 };
  // the simulation: the running model, the keys that are down, how far the camera went with the robot
  const P = { on: false, loading: false, failed: false, seq: 0, sim: null, lib: null, packs: new Map(), acc: 0, last: null, moved: [0, 0], held: new Set(), timer: 0, seen: true, fell: false };

  // The button to the builder takes the robot along as it stands here. The builder opens it as a design of the
  // reader's own (the #my=... part of the address, read by builder/app.js).
  const toBuilder = $('open-builder');
  toBuilder?.addEventListener('click', () => {
    const o = {}, m = {};
    if (Math.abs(state.x - data.x.start) > 0.05) o[data.x.name] = +state.x.toFixed(1);
    if (Math.abs(state.y - data.y.start) > 0.05) o[data.y.name] = +state.y.toFixed(1);
    if (data.motors[state.m].name !== data.start_motor) m[data.start_motor] = { file: data.motors[state.m].name };
    const url = new URL(toBuilder.href);
    const text = JSON.stringify({ b: data.robot, o, m });
    url.hash = Object.keys(o).length + Object.keys(m).length ? `my=${btoa(text).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '')}` : '';
    toBuilder.href = url.href;
  });

  function sceneOf(m) {
    const [i, u] = node(xs, state.x), [j, v] = node(ys, state.y), g = cells[m], n = xs.length;
    return mix(mix(g[j * n + i], g[j * n + i + 1], u), mix(g[(j + 1) * n + i], g[(j + 1) * n + i + 1], u), v);
  }

  const viewer = new Viewer(stage);
  viewer.controls.enableZoom = false;       // the wheel scrolls the page
  viewer.controls.enablePan = false;
  viewer.renderer.domElement.style.touchAction = 'pan-y';

  // The title block covers the left of the stage, so the picture moves to the middle of what is left. While the
  // simulation is on, it also moves up, clear of the keys that drive the robot.
  function offset() {
    const w = stage.clientWidth, h = stage.clientHeight, sheet = hero.querySelector('.sheet').getBoundingClientRect(), box = stage.getBoundingClientRect();
    const over = sheet.top < box.bottom && sheet.bottom > box.top ? Math.max(0, sheet.right - box.left) : 0;
    const dx = over > 0 && over < w * 0.6 ? -over / 2 : 0, dy = P.on ? Math.round(h * 0.1) : 0;
    if (dx || dy) viewer.camera.setViewOffset(w, h, dx, dy, w, h); else viewer.camera.clearViewOffset();
    viewer.dirty = true;
  }
  new ResizeObserver(offset).observe(stage);

  let queued = false, view = null;
  function draw() {
    queued = false;
    let sc = sceneOf(state.m);
    if (state.from != null && state.t < 1) sc = mix(sceneOf(state.from), sc, 1 - (1 - state.t) ** 3);
    viewer.clear();
    view = viewer.add(sc);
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
  new IntersectionObserver(([e]) => { P.seen = e.isIntersecting; viewer.controls.autoRotate = P.seen && !touched; if (!P.seen) release(); }).observe(stage);

  const fmt = (v) => `${(+v).toFixed(1).replace(/\.0$/, '')} mm`;
  for (const [id, key] of [['dim-x', 'x'], ['dim-y', 'y']]) {
    const el = $(id);
    el.addEventListener('input', () => { take(); edited(900); state[key] = +el.value; $(`${id}-v`).textContent = fmt(el.value); ask(); });
    el.addEventListener('change', () => edited(200));           // the slider was let go
  }
  $('dims').addEventListener('change', (e) => {
    if (e.target.name !== 'motor') return;
    take();
    edited(380);                                                // after the change of motor was shown
    state.from = state.m;
    state.m = data.motors.findIndex((m) => m.name === e.target.value);
    if (still) { state.t = 1; ask(); return; }
    const t0 = performance.now();
    const step = (now) => { state.t = Math.min(1, (now - t0) / 320); draw(); if (state.t < 1) requestAnimationFrame(step); };
    requestAnimationFrame(step);
  });
  $('dims').addEventListener('submit', (e) => e.preventDefault());

  // ------------------------------------------------------------------ physics
  // The model is the MJCF that `bones export` writes for this robot. data/hero_sim_<motor>.json holds it at the nodes
  // of the grid, and blend.js writes the one for the slider position.
  const run = $('sim-run'), pad = $('pad'), again = $('sim-reset'), note = $('caption');
  const keys = [...pad.querySelectorAll('button')];
  const DRIVE = { KeyW: [1, 0], ArrowUp: [1, 0], KeyS: [-1, 0], ArrowDown: [-1, 0], KeyA: [0, 1], ArrowLeft: [0, 1], KeyD: [0, -1], ArrowRight: [0, -1] };
  const SPEED = 0.4, BACK = 0.24, TURN = 0.61;                  // m/s forward, m/s backward, rad/s

  function simUi() {
    run.querySelector('span').textContent = P.loading ? run.dataset.loading : P.on ? run.dataset.stop : run.dataset.run;
    run.setAttribute('aria-pressed', String(P.on));
    pad.hidden = again.hidden = !P.on;
    note.textContent = P.failed ? note.dataset.failed : !P.on ? note.dataset.still : P.fell ? note.dataset.fell : note.dataset.drive;
    offset();
  }

  // the keys and pad buttons that are down give the speed command of the trot
  function command() {
    let f = 0, t = 0;
    for (const k of P.held) { const d = DRIVE[k.replace('pad', '')]; f += d[0]; t += d[1]; }
    for (const b of keys) { const d = DRIVE[b.dataset.key]; b.classList.toggle('down', d[0] ? Math.sign(f) === d[0] : Math.sign(t) === d[1]); }
    const gait = P.sim?.gait;
    if (gait) Object.assign(gait.cmd, { on: P.held.size > 0, vx: f > 0 ? SPEED : f < 0 ? -BACK : 0, vy: 0, wz: Math.sign(t) * TURN });
  }
  function release() { if (P.held.size) { P.held.clear(); command(); } }

  // the camera followed the robot: back to where it stood
  function cameraHome() {
    for (const v of [viewer.camera.position, viewer.controls.target]) { v.x -= P.moved[0]; v.y -= P.moved[1]; }
    P.moved = [0, 0]; P.last = null;
    viewer.track(new T.Vector3(0, 0, 0.3));
    viewer.dirty = true;
  }
  function dropSim() {
    release();
    if (P.sim) { P.sim.dispose(); P.sim = null; }
    P.fell = false;
    cameraHome();
  }

  async function startSim() {
    const seq = ++P.seq;
    P.on = true; P.loading = true; P.failed = false;
    simUi();
    take();
    try {
      const motor = data.motors[state.m].name;
      P.lib ||= import('./builder/sim.js');
      if (!P.packs.has(motor)) {
        P.packs.set(motor, fetch(new URL(`${hero.dataset.sim}${motor}.json`, location.href)).then((r) => { if (r.ok === false) throw new Error(`${r.status} for the model of ${motor}`); return r.json(); }));
      }
      const [lib, pack] = await Promise.all([P.lib, P.packs.get(motor)]);
      const mj = await lib.loadMujoco();
      if (seq !== P.seq || !P.on) return;
      dropSim();
      state.from = null; state.t = 1;
      draw();                                                   // the robot as the controls stand, at the origin
      const sim = new lib.Sim(mj, modelXml(pack, corners(xs, ys, state.x, state.y)));
      const gait = new lib.Gait(sim);
      sim.gait = gait.ok ? gait : null;
      sim.setStiffness(sim.autoStiffness() ?? 2);               // the smallest servo stiffness that holds the stance
      sim.reset();
      P.sim = sim; P.acc = 0;
    } catch (e) {
      console.error('The simulation on this page did not start:', e);
      stopSim();
      P.failed = true;
    }
    P.loading = false;
    simUi();
  }

  function stopSim() {
    P.seq++;
    clearTimeout(P.timer);
    P.on = false; P.loading = false;
    dropSim();
    draw();
    simUi();
  }

  function resetSim() {
    if (!P.sim) return;
    P.sim.reset();
    P.fell = false;
    cameraHome();
    simUi();
  }

  // A change of the robot ends the running simulation, and a new one starts `wait` ms after the last change.
  function edited(wait) {
    if (!P.on) return;
    P.seq++;
    if (P.sim) { dropSim(); P.loading = true; simUi(); }
    clearTimeout(P.timer);
    P.timer = setTimeout(startSim, wait);
  }

  viewer.onFrame = (dt) => {
    const sim = P.sim;
    if (!sim || !P.seen) return;
    P.acc += dt;
    let n = Math.floor(P.acc / sim.dt);
    if (n > 40) { n = 40; P.acc = 0; } else P.acc -= n * sim.dt;
    if (n <= 0) return;
    sim.step(n);
    sim.apply(view);
    const p = sim.basePos();
    if (P.last) {                                               // the camera goes with the robot
      const dx = p[0] - P.last[0], dy = p[1] - P.last[1];
      for (const v of [viewer.camera.position, viewer.controls.target]) { v.x += dx; v.y += dy; }
      P.moved[0] += dx; P.moved[1] += dy;
    }
    P.last = [p[0], p[1]];
    viewer.track(new T.Vector3(p[0], p[1], p[2]));
    if (sim.fallen !== P.fell) { P.fell = sim.fallen; simUi(); }
    viewer.dirty = true;
  };

  run.addEventListener('click', () => { if (P.on) stopSim(); else startSim(); });
  again.addEventListener('click', resetSim);
  for (const b of keys) {
    const code = `pad${b.dataset.key}`;
    const up = () => { if (P.held.delete(code)) command(); };
    b.addEventListener('pointerdown', (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); P.held.add(code); command(); });
    for (const kind of ['pointerup', 'pointercancel', 'lostpointercapture']) b.addEventListener(kind, up);
    b.addEventListener('click', (e) => { if (e.detail === 0) { P.held.add(code); command(); setTimeout(up, 800); } });   // Enter or Space on the button: one short move
    b.addEventListener('contextmenu', (e) => e.preventDefault());                                                        // a long press on a phone
  }
  addEventListener('keydown', (e) => {
    if (!P.sim || !P.seen || e.metaKey || e.ctrlKey || e.altKey) return;
    if (DRIVE[e.code]) {
      // The arrow keys scroll the page and move a slider or the motor choice. They drive the robot once the reader
      // has clicked in the builder and the focus is on none of those controls.
      const at = document.activeElement;
      if (e.code.startsWith('Arrow') && (!hero.contains(at) || at.tagName === 'INPUT')) return;
      e.preventDefault();
      if (!P.held.has(e.code)) { P.held.add(e.code); command(); }
    } else if (e.code === 'KeyR') resetSim();
  });
  addEventListener('keyup', (e) => { if (P.held.delete(e.code)) command(); });
  addEventListener('blur', release);
}

start().catch((e) => console.error('The builder on this page did not start:', e));
