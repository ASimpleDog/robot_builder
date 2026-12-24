// Editor UI. The Python package is the generator; this page only draws what it returns. The generator is the local
// server (`bones serve`) or, in a copy hosted as plain files, the same package run in the page (py.js).
import { Viewer, parseSkin, ROLE_LABEL, T, SIGNAL } from './viewer.js';
import { loadMujoco, Sim, Gait, withTerrain, flatStiffness, trotTrial, logCsv, logSummary } from './sim.js';
import { LANG, tr, localize, setLanguage, translatePage } from './i18n.js';

const ST = window.__STATIC__ || null;
const RO = !!ST && !ST.py;   // a static copy without Python: what needs the generator cannot change
const $ = (s) => document.querySelector(s);
const deg = (r) => (r * 180) / Math.PI, rad = (d) => (d * Math.PI) / 180;
const fmt = (v, n = 2) => (Math.abs(v) >= 1000 || Number.isInteger(v) ? String(Math.round(v * 100) / 100) : (+v.toFixed(n)).toString());

function h(tag, attrs = {}, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'html') el.innerHTML = v;
    else if (k === 'class') el.className = v;
    else if (k in el && k !== 'list') el[k] = v;
    else el.setAttribute(k, v === true ? '' : v);
  }
  for (const c of kids.flat()) if (c != null && c !== false) el.append(c.nodeType ? c : document.createTextNode(c));
  return el;
}

// An explanation that stays folded behind a question mark until the reader opens it. An open one stays open
// when the panel is drawn again.
const openHints = new Set();
function hint(...kids) {
  const body = h('div', { class: 'hint-body' }, ...kids);
  const key = body.textContent;
  const d = h('details', { class: 'hint', open: openHints.has(key) }, h('summary', { title: tr('说明'), 'aria-label': tr('说明') }, '?'), body);
  d.addEventListener('toggle', () => { if (d.open) openHints.add(key); else openHints.delete(key); });
  return d;
}

const GEOM_LABEL = {
  d_body: tr('壳体直径'), h_body: tr('壳体高度'), d_back: tr('背部凸起直径'), h_back: tr('背部凸起高度'),
  d_flange: tr('输出法兰直径'), h_flange: tr('法兰凸出安装面'),
};
const ADAPTER_LABEL = { d: tr('转接盘直径'), h: tr('转接盘厚度') };
const TERRAINS = [['', tr('平地（无地形）')], ['rough', tr('碎石')], ['wave', tr('波浪')], ['slope_up', tr('上坡')], ['slope_down', tr('下坡')],
  ['stairs_up', tr('上台阶')], ['stairs_down', tr('下台阶')], ['stones', tr('梅花桩')], ['boxes', tr('方块障碍')], ['gaps', tr('沟')], ['curriculum', tr('课程网格')]];
const CAM_LABEL = { main: tr('主摄 24 mm'), ultrawide: tr('超广角 13 mm'), tele: tr('长焦 100 mm') };

const S = {
  robots: [], name: '', scene: null, overrides: {}, motors: {}, preset: '', pose: {}, sel: null,
  library: [], libFilter: { tau: '', mass: '' }, rerender: false,
  design: null,
  mode: 'edit', tab: 'params', demo: false, skinMix: 0, skins: new Map(),
  vis: { motors: true, links: true, edges: true, sites: false, frames: false, contact: false, pip: false, frustum: false },
  names: false,
  cam: 'main', terrain: { type: '', difficulty: 0.5, seed: 0 },
  variation: { n: 12, spread: 0.25, seed: 1 }, variants: null, lineup: null,
  terrainData: null,
  options: {},
  race: { v: 0.4, fr: 0.25, T: 8 }, raceResults: null, raceBusy: false, varKind: 'sample',
  dmap: { robot: '', px: '', py: '', n: 7, spread: 0.3, terrain: '', metric: 'cot', data: null, res: null, busy: false, done: 0, k: null },
  sim: { on: false, loading: false, paused: false, speed: 1, follow: true, gait: 'stand', v: 0.3, turn: 0, stiffUser: null, pinUser: null, auto: null },
};
const viewer = new Viewer($('#view'));
let view = null;
const refs = { params: {}, motors: {}, joints: {} };
const tour = { on: false, i: 0, tok: 0, paused: false, touched: false, saved: null };
if (ST) document.body.classList.add('static');
if (ST?.py) document.body.classList.add('python');
translatePage();
if (ST?.home) { // inside the project site, the name in the top bar leads to the homepage
  const brand = $('.brand'), link = document.createElement('a');
  link.className = 'brand'; link.href = ST.home[LANG] || ST.home.en;
  link.append(...brand.childNodes); brand.replaceWith(link);
}
if (ST?.docs) { // inside the project site, the documentation is one of the pages
  const a = $('#nav-docs'); a.href = `${ST.docs[LANG] || ST.docs.en}index.html`; a.hidden = false;
}
{ // the language button names the other language, in that language
  const b = $('#btn-lang'), other = LANG === 'en' ? 'zh' : 'en';
  if (other === 'zh') { b.textContent = '中文'; b.lang = 'zh-CN'; b.title = '中文'; b.setAttribute('aria-label', '中文'); }
  b.addEventListener('click', () => setLanguage(other));
}

// ---------------------------------------------------------------- server
async function api(path, body) {
  if (ST) return localize(await staticApi(path, body));
  const r = await fetch(path, body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : undefined);
  const j = await r.json();
  if (!r.ok || j.error) throw new Error(j.error || r.statusText);
  return localize(j);
}
const sfiles = new Map();
function stext(file) {
  if (!sfiles.has(file)) sfiles.set(file, fetch(ST.base + file).then((r) => { if (!r.ok) throw new Error(tr`快照里没有 ${file}`); return r.text(); }));
  return sfiles.get(file);
}
async function sget(file) { return JSON.parse(await stext(file)); }
// A request that asks for a robot as its file gives it: the baked files answer it. Any other needs the generator.
const plain = (b) => !Object.keys(b.overrides || {}).length && !Object.keys(b.motors || {}).length && !Object.keys(b.options || {}).length;
async function staticApi(path, body) {
  if (path === '/api/robots') return sget('robots.json');
  if (path === '/api/motors') return sget('motors.json');
  if (path === '/api/build') {
    if (ST.py && !plain(body)) return pyApi(path, body);
    const file = body.preset ? `preset_${body.name}_${body.preset}` : `scene_${body.name}`;
    return sget(`${file}.json`);
  }
  if (path === '/api/lineup') {
    const { robots } = await sget('robots.json');
    return { robots: await Promise.all(robots.filter((r) => r.kind !== 'demo' && r.lineup !== false).map((r) => sget(`scene_${r.name}.json`))) };
  }
  // Variants, the design map and terrain: the baked files hold one answer each, for a library robot as it is and
  // the settings the page starts with. With the generator in the page, any other request goes to it.
  if (path === '/api/variations') {
    const { robots } = await sget('robots.json');
    const has = robots.find((r) => r.name === body.name)?.variants;
    if (ST.py && !(has && plain(body) && body.n === 12 && body.spread === 0.25 && body.seed === 1)) return pyApi(path, body);
    return has ? { ...await sget(`variants_${body.name}.json`), baked: true } : { variants: [] };
  }
  if (path === '/api/designmap') {                           // each cell of the baked map is stored as its difference from the first
    const { robots } = await sget('robots.json');
    const m = robots.find((r) => r.name === body.name)?.designmap ? await sget(`designmap_${body.name}.json`) : null;
    const fits = m && plain(body) && body.nx === m.x.values.length && body.spread === 0.3 && (!body.px || body.px === m.x.name) && (!body.py || body.py === m.y.name);
    if (ST.py && !fits) return pyApi(path, body);
    if (!m) return { cells: [] };
    const open = (d) => { const sc = { ...m.base }; for (const [k, v] of Object.entries(d)) sc[k] = 'all' in v ? v.all : m.base[k].map((x, i) => (i in v.at ? v.at[i] : x)); return sc; };
    return { ...m, baked: true, cells: m.cells.map((c) => ({ overrides: c.overrides, scene: open(c.d) })) };
  }
  if (path === '/api/terrain') return ST.py && (body.difficulty !== 0.5 || body.seed) ? pyApi(path, body) : sget(`terrain_${body.type}.json`);
  if (path === '/api/export') {
    if (body.format === 'mjcf' && (!ST.py || (plain(body) && !body.terrain))) return { text: await stext(`sim_${body.name}${body.preset ? `_${body.preset}` : ''}.xml`) };
    if (ST.py) return pyApi(path, body);
  }
  throw new Error(tr('这个页面是只读快照，请在本地运行编辑器'));
}
// The generator in the page (py.js, a worker): started by the first request that the baked files cannot answer.
const py = { worker: null, calls: new Map(), n: 0, ready: false };
function pyApi(path, body) {
  if (!py.worker) {
    py.worker = new Worker(new URL('./py.js', import.meta.url), { type: 'module' });
    py.worker.onmessage = ({ data }) => { py.ready = true; const done = py.calls.get(data.id); py.calls.delete(data.id); done?.(data.text); };
    py.worker.onerror = (e) => {
      for (const done of py.calls.values()) done(JSON.stringify({ error: tr`生成器没有启动：${e.message || 'py.js'}` }));
      py.calls.clear(); py.worker = null;
    };
    toast(tr('正在加载生成器（约 10 MB，只需一次）'));
  }
  if (!py.ready && path) status(tr('加载生成器'));
  return new Promise((done, fail) => {
    const id = ++py.n;
    py.calls.set(id, (text) => { const j = JSON.parse(text); if (j.error) fail(new Error(j.error)); else done(j); });
    py.worker.postMessage({ id, dir: new URL(ST.py, location.href).href, path, body: JSON.stringify(body) });
  });
}
// A press or a keystroke in the parameter panel is a sign that a change is coming: start the generator early.
if (ST?.py) for (const ev of ['pointerdown', 'focusin']) $('.panel').addEventListener(ev, () => { if (!py.worker && S.mode === 'edit') pyApi('', {}).catch(() => {}); }, { once: true });
function skinPack(name) {   // one download for each skin, also when the robot list and the main view ask at the same time
  if (!S.skins.has(name)) {
    const url = ST ? `${ST.base}skin_${name}.bin` : `/api/skin?name=${encodeURIComponent(name)}`;
    const p = fetch(url).then((r) => { if (!r.ok) throw new Error(`${url}: ${r.status}`); return r.arrayBuffer(); }).then(parseSkin);
    p.catch(() => S.skins.delete(name));
    S.skins.set(name, p);
  }
  return S.skins.get(name);
}
const req = () => ({ name: S.name, overrides: S.overrides, motors: S.motors, preset: S.preset || null, options: S.options });

let building = false, pending = false;
function scheduleBuild(force = false) {
  if (RO && !force) return;
  pending = true;
  if (!building) runBuild();
}
async function runBuild() {
  building = true;
  while (pending) {
    pending = false;
    try {
      const sc = await api('/api/build', req());
      applyScene(sc, false);
      if (S.rerender) { S.rerender = false; renderPanel(); }
      status('');
    } catch (e) { status(tr('规格有误')); toast(e.message, true); }
  }
  building = false;
}

// ---------------------------------------------------------------- small UI pieces
function status(t) { $('#status').textContent = t; }
let toastT;
function toast(msg, err = false) {
  const el = $('#toast');
  el.textContent = msg; el.className = `toast${err ? ' err' : ''}`; el.hidden = false;
  clearTimeout(toastT);
  toastT = setTimeout(() => { el.hidden = true; }, err ? 6000 : 3200);
}
function download(name, text, type = 'text/plain') {
  const a = h('a', { href: text.startsWith('data:') ? text : URL.createObjectURL(new Blob([text], { type })), download: name });
  document.body.append(a); a.click(); a.remove();
}
function setFill(r) { r.style.setProperty('--fill', `${((r.value - r.min) / (r.max - r.min || 1)) * 100}%`); }

// One parameter row: label, number box, unit, slider. `code` is the name the value has in the robot file. It shows
// under the label once "names and formulas" is ticked, and in the tooltip otherwise; a row without a label shows it
// as the label. A derived value (`expr`) is one line without a slider.
function row({ label, code, value, unit = '', min, max, step = 0.5, expr = null, disabled = false, onInput }) {
  const num = h('input', { class: 'num', type: 'text', inputMode: 'decimal', value: fmt(value), disabled: disabled || expr != null, 'aria-label': label || code });
  let range = null;
  const el = h('div', { class: `row${expr != null ? ' derived' : ''}`, title: label && code ? (expr ? `${code} = ${expr}` : code) : null },
    h('div', { class: 'hd' }, h('label', {}, label || h('code', {}, code)), num, h('span', { class: 'unit' }, unit)));
  if (label && code) el.append(h('div', { class: 'name' }, expr ? `${code} = ${expr}` : code));
  if (expr == null) {
    range = h('input', { type: 'range', min, max, step, value, disabled, 'aria-label': label || code });
    setFill(range);
    range.addEventListener('input', () => { num.value = fmt(+range.value); setFill(range); onInput(+range.value); });
    num.addEventListener('change', () => {
      const v = parseFloat(num.value);
      if (Number.isNaN(v)) { num.value = fmt(+range.value); return; }
      if (v < +range.min) range.min = v;
      if (v > +range.max) range.max = v;
      range.value = v; setFill(range); onInput(v);
    });
    el.append(range);
  }
  return { el, num, range, set(v) { if (document.activeElement !== num) num.value = fmt(v); if (range && document.activeElement !== range) { if (v < +range.min) range.min = v; if (v > +range.max) range.max = v; range.value = v; setFill(range); } } };
}
// A group of rows that folds. The page keeps what the visitor opened or closed, per robot.
const groupOpen = new Map();
function group(key, title, open, rows) {
  const el = h('details', { class: 'group' }, h('summary', {}, h('span', {}, title), h('small', {}, String(rows.length))), ...rows);
  el.open = groupOpen.get(key) ?? open;
  el.addEventListener('toggle', () => groupOpen.set(key, el.open));
  return el;
}
function check(label, key, small, on) {
  const cb = h('input', { type: 'checkbox', checked: !!S.vis[key] });
  cb.addEventListener('change', () => { S.vis[key] = cb.checked; applyVis(); on?.(); });
  return h('label', { class: 'check' }, cb, label, small ? h('small', {}, small) : null);
}
function seg(options, current, on) {
  const el = h('div', { class: 'seg' });
  for (const [v, t] of options) el.append(h('button', { 'aria-pressed': String(v === current), onclick: () => { on(v); [...el.children].forEach((b) => b.setAttribute('aria-pressed', String(b.textContent === t))); } }, t));
  return el;
}

// ---------------------------------------------------------------- robot
// Open a robot of the library as the start of a new design, or (keep) build the current design again.
async function openRobot(name, { keep = false, look = !keep, own = false } = {}) {
  if (!keep) {
    S.overrides = {}; S.motors = {}; S.preset = ''; S.pose = {}; S.sel = null; S.skinMix = 0; Object.assign(S.sim, { stiffUser: null, pinUser: null, gait: 'stand' });
    S.design = { id: newId(), name: freshName(), named: false, own };
  }
  S.name = name;
  setAddress();
  renderShelf();
  status(tr('生成中'));
  try {
    // A design opened before the page's generator has started: show the robot it is based on until the design is built.
    if (ST?.py && !py.ready && !plain(req())) applyScene(await api('/api/build', { name, preset: S.preset || null }), true);
    const sc = await api('/api/build', req());
    if (look) S.skinMix = sc.has_skin ? 0.5 : 0;
    applyScene(sc, true);
    status('');
  } catch (e) { toast(e.message, true); status(tr('出错')); }
}

function applyScene(sc, fresh) {
  // A joint that was turned away from its home angle keeps its angle. The others take the home angle of the new
  // scene, which a parameter such as hip_rotation can change.
  const turned = view ? Object.fromEntries(view.joints.filter((j) => Math.abs(j.q - (j.init || 0)) > 1e-6).map((j) => [j.name, j.q])) : {};
  const pose = fresh ? S.pose : { ...turned, ...S.pose };
  if (S.demo && !fresh && view) Object.assign(pose, view.pose());
  S.scene = sc;
  viewer.clear();
  view = viewer.add(sc, { pose: S.mode === 'edit' ? pose : null });
  view.pinned = S.sel;
  applyVis();
  if (sc.has_skin) skinPack(sc.name).then((p) => { if (view && view.scene === sc) { view.setSkin(p); view.setSkinMix(S.skinMix); } });
  titleBlock(sc);
  setupPip();
  if (fresh) { renderPanel(); viewer.fit({ immediate: !viewer._fitted }); viewer._fitted = true; } else syncPanel(sc);
  bars = [];
  if (S.sim.on) restartSim();
  keepDesign();
}

// ---------------------------------------------------------------- my robots
// What the visitor builds is a design of their own: a robot of the library to start from, the values changed on
// it, and a name. A design with a change is kept in the browser (localStorage) and listed first in the robot list.
// The address of the page carries the current design, so a copied link opens the same robot in another browser.
const store = {
  get(k, d) { try { return JSON.parse(localStorage.getItem(k)) ?? d; } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* a private window, or the store is full: the page works without */ } },
};
const designs = store.get('bones.designs', []).filter((d) => d && d.id && d.base);
const newId = () => Math.random().toString(36).slice(2, 10);
function freshName() {
  const used = new Set(designs.map((d) => d.name));
  for (let i = 1; ; i++) { const n = i === 1 ? tr('我的机器人') : `${tr('我的机器人')} ${i}`; if (!used.has(n)) return n; }
}
const pristine = () => !S.design?.named && !Object.keys(S.overrides).length && !Object.keys(S.motors).length;
const fileName = (text) => text.trim().toLowerCase().replace(/[^a-z0-9]+/g, '_').replace(/^_+|_+$/g, '');
// The name of an exported file, and the name and label its robot file gets: the library's own while nothing changed.
const exportName = () => (pristine() ? S.name : fileName(S.design.name) || `my_${S.name}`);
const renamed = () => (pristine() ? null : { label: S.design.name, name: exportName() });
const pack = (o) => btoa(String.fromCharCode(...new TextEncoder().encode(JSON.stringify(o)))).replace(/\+/g, '-').replace(/\//g, '_').replace(/=+$/, '');
const unpack = (t) => JSON.parse(new TextDecoder().decode(Uint8Array.from(atob(t.replace(/-/g, '+').replace(/_/g, '/')), (c) => c.charCodeAt(0))));
const same = (a, b) => JSON.stringify(a || {}) === JSON.stringify(b || {});
function setAddress() {
  if (S.mode !== 'edit' || !S.design || tour.on) return;
  const d = S.design;
  const mine = d.own || designs.some((x) => x.id === d.id);
  const hash = pristine() && !mine ? S.name : `my=${pack({ i: d.id, n: d.name, b: S.name, o: S.overrides, m: S.motors, p: S.preset || undefined })}`;
  history.replaceState(null, '', `#${hash}`);
}
// Called when a build has landed: keep the design if the visitor has changed or named it, or made it with New.
let keepT = 0;
function keepDesign(now = false) {
  clearTimeout(keepT);
  const go = () => {
    const d = S.design;
    if (!d || tour.on || S.mode !== 'edit') return;
    setAddress();
    const i = designs.findIndex((x) => x.id === d.id);
    if (i < 0 && pristine() && !d.own) return;
    const rec = { id: d.id, name: d.name, named: !!d.named, base: S.name, overrides: { ...S.overrides }, motors: structuredClone(S.motors), preset: S.preset || '', pic: i < 0 ? null : designs[i].pic };
    const fresh = i < 0 || designs[i].name !== rec.name;
    const redraw = i < 0 || !same(designs[i].overrides, rec.overrides) || !same(designs[i].motors, rec.motors) || designs[i].preset !== rec.preset;
    if (i < 0) designs.unshift(rec); else designs[i] = rec;
    store.set('bones.designs', designs); store.set('bones.current', d.id);
    if (fresh) renderShelf();
    if (redraw || !rec.pic) pictureSoon();
  };
  if (now) go(); else keepT = setTimeout(go, 400);
}
// The card of a design shows the design itself, drawn from its parts a moment after the last change.
let picT = 0;
function pictureSoon() {
  clearTimeout(picT);
  picT = setTimeout(() => {
    const d = designs.find((x) => x.id === S.design?.id);
    if (!d || !S.scene || S.mode !== 'edit' || tour.on) return;
    if (building || pending) { pictureSoon(); return; }
    const host = h('div', { class: 'pvstage', 'aria-hidden': 'true' });
    document.body.append(host);
    const pv = new Viewer(host);
    try {
      pv.grid.visible = false;
      pv.add(S.scene).setVis({ sites: false, axes: false, frames: false });
      pv.fit({ immediate: true, pad: 0.97, lift: 0.02 });
      d.pic = pv.snapshot('image/webp', 0.8);
      store.set('bones.designs', designs);
      for (const img of document.querySelectorAll('.card .pv')) if (img.parentNode.dataset.design === d.id) img.src = d.pic;
    } catch (e) { console.warn('design picture', e); } finally { pv.dispose(); host.remove(); }
  }, 1200);
}
function openDesign(d) {
  S.design = { id: d.id, name: d.name, named: !!d.named };
  S.overrides = { ...d.overrides }; S.motors = structuredClone(d.motors || {}); S.preset = d.preset || '';
  S.pose = {}; S.sel = null; Object.assign(S.sim, { stiffUser: null, pinUser: null, gait: 'stand' });
  store.set('bones.current', d.id);
  return openRobot(d.base, { keep: true, look: true });
}
// The New card adds a design. The design in view stays in the list too, changed or not: New adds a card and takes
// none away.
function newDesign() {
  if (S.mode !== 'edit') setMode('edit', false);
  if (S.design && view && S.scene) { S.design.own = true; keepDesign(true); }
  return openRobot(START, { own: true });
}
function removeDesign(d) {
  const i = designs.findIndex((x) => x.id === d.id);
  if (i < 0) return;
  designs.splice(i, 1);
  store.set('bones.designs', designs);
  if (S.design?.id === d.id) openRobot(START); else renderShelf();
}
// The design a link carries. One that is already kept here opens as it is kept; one that differs from what is
// kept under its id becomes a design of its own, so that a link never overwrites the visitor's work.
function designFromLink(text) {
  let p = null;
  try { p = unpack(text); } catch { return null; }
  if (!p || !S.robots.some((r) => r.name === p.b && !r.error)) return null;
  const d = { id: String(p.i || newId()), name: String(p.n || freshName()).slice(0, 40), named: !!p.n, base: p.b, overrides: p.o || {}, motors: p.m || {}, preset: p.p || '' };
  const kept = designs.find((x) => x.id === d.id);
  if (kept && !(same(kept.overrides, d.overrides) && same(kept.motors, d.motors) && kept.base === d.base)) d.id = newId();
  return kept && d.id === kept.id ? kept : d;
}
const START = 'asimpledog';   // the robot a new design starts from

function applyVis() {
  if (!view) return;
  for (const v of viewer.views) v.setVis({ motors: S.vis.motors, links: S.vis.links, edges: S.vis.edges, sites: S.vis.sites && S.mode === 'edit', axes: true, frames: S.vis.frames && S.mode === 'edit', contact: S.vis.contact && S.mode === 'edit' });
  $('#legend').style.display = S.vis.sites && S.mode === 'edit' ? '' : 'none';
  setupPip();
}

function titleBlock(sc) {
  const i = sc.info;
  const cell = (k, v) => h('div', {}, h('small', {}, k), h('span', {}, v));
  $('#titleblock').replaceChildren(
    h('div', { class: 't' }, designName(), h('small', {}, tr`基于 ${sc.label}`)),
    h('div', { class: 'cells' }, cell(tr('质量'), `${i.mass.toFixed(2)} kg`), cell(tr('自由度'), String(i.ndof)),
      cell(tr('机身离地'), `${Math.round(i.base_height * 1000)} mm`), cell(tr('电机'), tr`${i.n_motors} 台`)));
}

function designName() {
  const d = S.design;
  const el = h('input', { class: 'dname', type: 'text', value: d.name, maxLength: 40, spellcheck: false, 'aria-label': tr('这台机器人的名字'), title: tr('点一下改名') });
  el.addEventListener('keydown', (e) => { if (e.key === 'Enter') el.blur(); if (e.key === 'Escape') { el.value = d.name; el.blur(); } });
  el.addEventListener('change', () => {
    const v = el.value.trim();
    if (!v || d !== S.design) { el.value = d.name; return; }
    d.name = v; d.named = true;
    keepDesign(true);
  });
  return el;
}

function setupPip() {
  const el = $('#pip');
  viewer.pip = null;
  const cams = view ? view.camObjs : [];
  for (const c of cams) c.frustum.visible = false;
  const c = cams.find((x) => x.def.name.endsWith(`_${S.cam}`)) || cams[0];
  if (c && S.mode === 'edit') c.frustum.visible = S.vis.frustum;
  if (S.mode !== 'edit' || !c || !S.vis.pip) { el.hidden = true; viewer.dirty = true; return; }
  el.hidden = false;
  const cr = $('#view').getBoundingClientRect(), r = el.getBoundingClientRect();
  if (r.width < 8 || r.height < 8) { viewer.dirty = true; return; }   // the frame is hidden by the layout (narrow window): draw no inset
  viewer.pip = { cam: c.cam, rect: { x: r.left - cr.left + 1, y: cr.bottom - r.bottom + 1, w: r.width - 2, h: r.height - 2 } };
  const key = c.def.name.split('_').pop(), fovy = c.def.fovy, fovx = deg(2 * Math.atan(Math.tan(rad(fovy / 2)) * (4 / 3)));
  $('#pip-cap').textContent = tr`iPhone 17 Pro ${CAM_LABEL[key] || key}，视场 ${fovx.toFixed(0)}° × ${fovy.toFixed(0)}°`;
  viewer.dirty = true;
}
new ResizeObserver(() => setupPip()).observe($('#view'));

// ---------------------------------------------------------------- shelf
// The robot list: one card per robot with a preview picture. Folded (the state it starts in) it is a rail of previews.
function renderShelf() {
  const el = $('#shelf-list');
  el.replaceChildren();
  const editing = S.mode !== 'lineup', cur = S.design;
  const mine = h('div', { class: 'cards' });
  const list = !cur || designs.some((d) => d.id === cur.id) ? designs : [{ id: cur.id, name: cur.name, base: S.name, unkept: true }, ...designs];
  for (const d of list) {
    const card = h('button', { class: 'card', 'data-design': d.id, 'data-robot': d.pic ? null : d.base, title: d.name, 'aria-current': String(editing && d.id === cur?.id),
      onclick: () => { if (S.mode !== 'edit') setMode('edit', false); if (d.id !== S.design?.id || !view) openDesign(d); } },
      h('img', { class: 'pv', alt: '', src: d.pic || previews.get(d.base) || BLANK }), h('span', { class: 'nm' }, d.name));
    if (d.unkept) { mine.append(card); continue; }
    const del = h('button', { class: 'del', title: tr`删除 ${d.name}`, 'aria-label': tr`删除 ${d.name}` }, '×');
    del.addEventListener('click', () => {                    // the second press deletes
      if (del.classList.contains('sure')) { removeDesign(d); return; }
      del.classList.add('sure'); del.textContent = tr('删除？');
      setTimeout(() => { del.classList.remove('sure'); del.textContent = '×'; }, 3000);
    });
    mine.append(h('div', { class: 'mine' }, card, del));
  }
  const startLabel = S.robots.find((r) => r.name === START)?.label || START;
  mine.append(h('button', { class: 'card new', title: tr`新建一台，从 ${startLabel} 改起`, onclick: () => newDesign() },
    h('span', { class: 'plus', 'aria-hidden': 'true' }, '+'), h('span', { class: 'nm' }, tr('新建'))));
  el.append(h('h2', { class: 'sec' }, tr('我搭的机器人')), mine, h('h2', { class: 'sec' }, tr('从已有的机器人开始')));
  const groups = [[tr('本项目'), (r) => !r.source && r.kind !== 'demo'], [tr('对标已有机器人'), (r) => !!r.source], [tr('零件演示'), (r) => r.kind === 'demo']];
  for (const [title, f] of groups) {
    const list = S.robots.filter(f);
    if (!list.length) continue;
    const cards = h('div', { class: 'cards' });
    for (const r of list) {
      const meta = r.error ? tr('规格有误') : `${r.ndof} DoF  ${r.mass} kg`;
      const pv = h('img', { class: 'pv', alt: '', src: previews.get(r.name) || BLANK });
      cards.append(h('button', { class: `card${r.name === S.name && editing ? ' base' : ''}`, 'data-robot': r.name, title: tr`${r.label}，${meta}`,
        onclick: () => { if (S.mode !== 'edit') setMode('edit', false); openRobot(r.name); } },
        pv, h('span', { class: 'nm' }, r.label), r.error ? h('span', { class: 'mt err' }, meta) : null));
    }
    el.append(h('h2', {}, title), cards);
  }
}

// One picture per robot, drawn at the values of its file by a second viewer that is thrown away afterwards.
// A robot that has a skin is shown in it, so that one tells the cards apart by the look of the robot.
// The first round draws every robot from its parts, the second one fetches the skins, one at a time.
const BLANK = 'data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==';
const previews = new Map();
let previewRun = 0;
async function makePreviews() {
  const run = ++previewRun;
  const host = h('div', { class: 'pvstage', 'aria-hidden': 'true' });
  document.body.append(host);
  const pv = new Viewer(host);
  pv.grid.visible = false;
  const pause = () => new Promise((done) => setTimeout(done, 30));   // the main view keeps its frames
  const draw = (r, sc, pack) => {
    pv.clear();
    const v = pv.add(sc);
    v.setVis({ sites: false, axes: false, frames: false });
    if (pack) { v.setSkin(pack); v.setSkinMix(1); }
    pv.fit({ immediate: true, pad: 0.97, lift: 0.02 });
    previews.set(r.name, pv.snapshot('image/webp', 0.86));
    for (const img of document.querySelectorAll('.card .pv')) if (img.parentNode.dataset.robot === r.name) img.src = previews.get(r.name);
  };
  try {
    const skinned = [];
    for (const r of S.robots) {
      if (run !== previewRun) return;
      if (r.error) continue;
      const sc = await api('/api/build', { name: r.name, overrides: {}, motors: {}, preset: null, options: {} });
      if (sc.has_skin) skinned.push([r, sc]);
      if (!sc.has_skin || !previews.has(r.name)) draw(r, sc, null);
      await pause();
    }
    if (navigator.connection?.saveData) return;
    for (const [r, sc] of skinned) {
      const pack = await skinPack(sc.name).catch(() => null);
      if (run !== previewRun) return;
      if (pack) draw(r, sc, pack);
      await pause();
    }
  } catch (e) { console.warn('previews', e); } finally { pv.dispose(); host.remove(); }
}

// ---------------------------------------------------------------- folding side panels
const fold = { shelf: false, panel: true };
function applyFold() {
  $('#app').classList.toggle('shelf-open', fold.shelf);
  $('#app').classList.toggle('panel-closed', !fold.panel);
  for (const [id, open, what] of [['#shelf-fold', fold.shelf, tr('机器人列表')], ['#panel-fold', fold.panel, tr('参数面板')]]) {
    const b = $(id), t = `${open ? tr('收起') : tr('展开')}${what}`;
    b.setAttribute('aria-expanded', String(open)); b.setAttribute('aria-label', t); b.title = t;
  }
}
$('#shelf-fold').addEventListener('click', () => { fold.shelf = !fold.shelf; applyFold(); });
$('#panel-fold').addEventListener('click', () => { fold.panel = !fold.panel; applyFold(); });
applyFold();

// ---------------------------------------------------------------- panel
const TABS = { edit: [['params', tr('参数')], ['motors', tr('电机')], ['joints', tr('关节')], ['sim', tr('仿真')], ['display', tr('场景')]], lineup: [['lineup', tr('对比')]], variations: [['variations', tr('变体')]] };
function renderPanel() {
  const tabs = TABS[S.mode];
  if (!tabs.some(([k]) => k === S.tab)) S.tab = tabs[0][0];
  refs.restore = null;
  $('#panel').classList.toggle('names', S.names);
  $('#tabs').replaceChildren(...tabs.map(([k, t]) => h('button', { role: 'tab', 'aria-selected': String(k === S.tab), onclick: () => { S.tab = k; renderPanel(); } }, t)));
  const p = $('#panel');
  const sc = S.scene;
  const build = { params: tabParams, motors: tabMotors, joints: tabJoints, sim: tabSim, display: tabDisplay, lineup: tabLineup, variations: tabVariations }[S.tab];
  p.replaceChildren(...(sc || S.mode === 'lineup' ? build(sc).flat().filter(Boolean) : []));
}
function syncPanel(sc) {
  for (const p of sc.params) { const r = refs.params[p.name]; if (r) { r.set(p.value); r.el.classList.toggle('changed', p.name in S.overrides); } }
  if (refs.restore) refs.restore.hidden = !Object.keys(S.overrides).length;
  for (const [a, m] of Object.entries(sc.motors)) {
    for (const [k, v] of Object.entries(m.geometry)) refs.motors[`${a}.${k}`]?.set(v);
    for (const [k, v] of Object.entries(m.adapter)) refs.motors[`${a}.${k}_adapter`]?.set(v);
    const svg = refs.motors[`${a}.svg`];
    if (svg) svg.innerHTML = motorSvg(m);
    const tb = refs.motors[`${a}.props`];
    if (tb) tb.replaceWith(refs.motors[`${a}.props`] = motorProps(m));
  }
  if (S.tab === 'joints' && S.sel) keypointCard();
}

function readonlyNote() {
  return RO ? h('div', { class: 'note', html: tr('这是只读快照：可以转动关节、切换预设和外观。改尺寸需要在本地运行 <code>bones serve</code>。') }) : null;
}

function tabParams(sc) {
  refs.params = {};
  const out = [readonlyNote()];
  if (sc.compare) out.push(compareCard(sc));
  if (sc.params.length) {
    const names = h('input', { type: 'checkbox', checked: S.names });
    names.addEventListener('change', () => { S.names = names.checked; $('#panel').classList.toggle('names', S.names); });
    const restore = h('button', { class: 'link', hidden: !Object.keys(S.overrides).length, onclick: () => { S.overrides = {}; restore.hidden = true; scheduleBuild(); } }, tr('恢复规格文件里的值'));
    refs.restore = restore;
    out.push(h('div', { class: 'tools' }, h('label', {}, names, tr('变量名和公式')), RO ? null : restore));
  }
  const groups = new Map();
  for (const p of sc.params) { const g = p.group || tr('尺寸'); if (!groups.has(g)) groups.set(g, []); groups.get(g).push(p); }
  let first = true;
  for (const [g, ps] of groups) {
    const rows = [];
    for (const p of ps) {
      const lo = p.min ?? (p.value > 0 ? p.value * 0.4 : p.value * 1.8 - 50), hi = p.max ?? (p.value > 0 ? p.value * 1.8 : p.value * 0.4 + 50);
      const r = row({ label: p.desc || p.name, code: p.name, value: p.value, unit: p.unit || '', min: lo, max: hi, step: p.step || (p.unit === 'kg' ? 0.05 : 0.5),
        expr: p.independent ? null : (p.expr || ''), disabled: RO, onInput: (v) => { S.overrides[p.name] = v; r.el.classList.add('changed'); refs.restore.hidden = false; scheduleBuild(); } });
      if (p.name in S.overrides) r.el.classList.add('changed');
      refs.params[p.name] = r;
      rows.push(r.el);
    }
    out.push(group(`${sc.name}/${g}`, g, first, rows));
    first = false;
  }
  if (!sc.params.length) out.push(h('div', { class: 'note' }, tr('这个规格没有定义可调参数。')));
  return out;
}

function compareCard(sc) {
  const c = sc.compare, rows = [];
  const add = (k, a, b) => rows.push(h('tr', {}, h('td', {}, k), h('td', {}, a), h('td', {}, b)));
  if (c.mass_src != null) add(tr('质量 kg'), c.mass_src.toFixed(2), sc.info.mass.toFixed(2));
  if (c.ndof_src != null) add(tr('自由度'), String(c.ndof_src), String(sc.info.ndof));
  if (c.max_joint_err_mm != null) add(tr('关节轴位置最大偏差 mm'), '0', c.max_joint_err_mm.toFixed(3));
  if (c.max_com_err_mm != null) add(tr('连杆质心最大偏差 mm'), '0', c.max_com_err_mm.toFixed(1));
  return [h('h3', {}, tr('与原模型对比')), h('table', { class: 'kv' }, h('tr', {}, h('th', {}, ''), h('th', {}, tr('原模型')), h('th', {}, tr('参数化'))), ...rows),
    c.source ? hint(tr`原模型：${c.source}。尺寸参数取自原模型零位时的关节位置，电机按峰值扭矩定尺寸，位置按原模型各连杆的质量和质心来定。`) : null];
}

function motorSvg(m) {
  const g = { ...m.geometry, d_adapter: m.adapter.d, h_adapter: m.adapter.h }, W = 324, H = 196, cy = 92;
  const total = g.h_back + g.h_body + g.h_flange + g.h_adapter, D = Math.max(g.d_body, g.d_back, g.d_flange, g.d_adapter);
  const s = Math.min(230 / Math.max(total, 1), 128 / Math.max(D, 1));
  const x0 = (W - total * s) / 2 + (g.h_back + g.h_body) * s;
  const R = (x, w, d, fill) => (w > 0 && d > 0 ? `<rect x="${x.toFixed(1)}" y="${(cy - d * s / 2).toFixed(1)}" width="${Math.max(w * s, 1).toFixed(1)}" height="${(d * s).toFixed(1)}" fill="${fill}" stroke="#131714" stroke-width="1"/>` : '');
  const xb = x0 - (g.h_body + g.h_back) * s, xo = x0 + g.h_flange * s, xa = xo + g.h_adapter * s;
  const dot = (x, c) => `<circle cx="${x.toFixed(1)}" cy="${cy}" r="3.6" fill="${c}" stroke="#fff" stroke-width="1"/>`;
  const lab = (x, y, t, anchor = 'middle') => `<text x="${x.toFixed(1)}" y="${y}" text-anchor="${anchor}">${t}</text>`;
  const yb = cy + D * s / 2 + 15;
  return `<svg class="motor-svg" viewBox="0 0 ${W} ${H}" role="img" aria-label="${tr('电机侧视图')}">
    ${R(xb, g.h_back, g.d_back, '#494f4a')}${R(x0 - g.h_body * s, g.h_body, g.d_body, '#2c2f2c')}${R(x0, g.h_flange, g.d_flange, '#ffffff')}${R(xo, g.h_adapter, g.d_adapter, '#e2e6e3')}
    <line x1="${(xb - 16).toFixed(1)}" y1="${cy}" x2="${(xa + 30).toFixed(1)}" y2="${cy}" stroke="#131714" stroke-width="0.8" stroke-dasharray="9 3 2 3"/>
    <path d="M${(xa + 30).toFixed(1)} ${cy} l-7 -3.2 v6.4 z" fill="#131714"/>${lab(xa + 30, cy - 7, 'z', 'end')}
    <line x1="${x0.toFixed(1)}" y1="${cy - D * s / 2 - 12}" x2="${x0.toFixed(1)}" y2="${cy + D * s / 2 + 4}" stroke="#356ddc" stroke-width="1.2"/>
    <text class="cjk" x="${x0.toFixed(1)}" y="${cy - D * s / 2 - 16}" text-anchor="middle" style="fill:#356ddc">${tr('安装面')}</text>
    ${dot(xb, '#7e8792')}${dot(x0, '#356ddc')}${dot(xo, '#e54728')}
    ${g.h_back > 0 && g.d_back > 0 ? lab(xb + g.h_back * s / 2, yb, `Ø${fmt(g.d_back)}×${fmt(g.h_back)}`) : ''}
    ${lab(x0 - g.h_body * s / 2, yb + 13, `Ø${fmt(g.d_body)}×${fmt(g.h_body)}`)}
    ${lab(xo + 4, yb, `Ø${fmt(g.d_flange)}×${fmt(g.h_flange)}`, 'start')}
    ${g.h_adapter > 0 ? lab(xo + 4, yb + 13, `Ø${fmt(g.d_adapter)}×${fmt(g.h_adapter)}`, 'start') : ''}
  </svg>`;
}
function motorProps(m) {
  const p = m.properties, d = m.derived;
  const r = (k, v) => h('tr', {}, h('td', {}, k), h('td', {}, v));
  return h('table', { class: 'kv' },
    r(tr('质量'), `${fmt(p.mass, 3)} kg`), r(tr('峰值扭矩'), `${fmt(p.tau_peak)} N·m`), r(tr('额定扭矩'), `${fmt(p.tau_rated)} N·m`),
    r(tr('减速比'), `${fmt(p.gear_ratio)} : 1`), r(tr('空载转速'), `${fmt(p.speed_noload)} rpm`),
    r(tr('折算到输出端的转子惯量'), `${d.armature.toExponential(2)} kg·m²`), r(tr('总长（背面到输出面）'), `${fmt(d.total_len)} mm`),
    r(tr('包络球半径'), `${fmt(d.envelope_radius)} mm`));
}
// The motor files of the library, with two filters. A click puts that motor in place of this robot's own.
function motorLibrary(alias, m) {
  if (!S.library.length) return [];
  const f = S.libFilter, num = (t) => (t === '' || Number.isNaN(+t) ? null : +t);
  const lo = num(f.tau), hi = num(f.mass);
  const list = S.library.filter((x) => (lo == null || x.properties.tau_peak >= lo) && (hi == null || x.properties.mass <= hi));
  const field = (key, label, unit) => h('label', {}, label,
    h('input', { type: 'number', min: 0, step: 'any', value: f[key], 'aria-label': `${label} ${unit}`,
      onchange: (e) => { f[key] = e.target.value; renderPanel(); } }), unit);
  const use = (x) => {
    if (RO || x.file === m.file) return;
    const kept = Object.fromEntries(Object.entries(S.motors[alias] || {}).filter(([k]) => k.endsWith('_adapter')));
    S.motors[alias] = { ...kept, file: x.file };
    S.rerender = true;
    scheduleBuild();
  };
  const size = (x) => `Ø${fmt(Math.max(x.geometry.d_body, x.geometry.d_back, x.geometry.d_flange), 1)}×${fmt(x.derived.stator_len + x.geometry.h_flange, 1)}`;
  return [
    h('h3', {}, h('span', {}, tr('电机库')), h('span', {}, tr`符合条件 ${list.length} / ${S.library.length}`)),
    h('div', { class: 'libfilter' }, field('tau', tr('峰值扭矩 ≥'), 'N·m'), field('mass', tr('质量 ≤'), 'kg')),
    h('table', { class: 'kv lib' },
      h('tr', {}, h('th', {}, tr('型号')), h('th', {}, 'N·m'), h('th', {}, 'kg'), h('th', {}, 'mm')),
      ...list.map((x) => h('tr', { class: `${RO ? '' : 'pickable'}${x.file === m.file ? ' cur' : ''}`, tabindex: RO ? null : 0,
        title: RO ? null : tr`把 ${alias} 换成 ${x.label}`,
        onclick: () => use(x), onkeydown: (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); use(x); } } },
        h('td', {}, x.label), h('td', {}, fmt(x.properties.tau_peak)), h('td', {}, fmt(x.properties.mass, 3)), h('td', {}, size(x))))),
  ];
}
function tabMotors(sc) {
  refs.motors = {};
  const out = [readonlyNote()];
  for (const [alias, m] of Object.entries(sc.motors)) {
    const n = sc.joints.filter((j) => j.motor === alias).length + sc.locked.filter((j) => j.motor === alias).length;
    out.push(h('h3', {}, h('span', {}, tr`${m.label || alias}，本机 ${n} 台`), h('code', {}, alias)));
    const svg = h('div', { html: motorSvg(m) });
    refs.motors[`${alias}.svg`] = svg;
    out.push(svg);
    for (const [k, v] of Object.entries(m.geometry)) {
      const r = row({ label: GEOM_LABEL[k] || k, code: k, value: v, unit: 'mm', min: 0, max: k[0] === 'd' ? Math.max(200, v * 1.5) : Math.max(80, v * 1.5), step: 0.5, disabled: RO,
        onInput: (val) => { (S.motors[alias] ||= {})[k] = val; scheduleBuild(); } });
      refs.motors[`${alias}.${k}`] = r;
      out.push(r.el);
    }
    out.push(refs.motors[`${alias}.props`] = motorProps(m));
    if (m.adapter.h > 0) {
      // a disc this robot bolts on the output flange: a part of the robot, listed apart from the motor's own sizes
      out.push(h('h3', {}, h('span', {}, tr('转接盘（这台机器人装在输出法兰上的零件）'))));
      for (const [k, v] of Object.entries(m.adapter)) {
        const r = row({ label: ADAPTER_LABEL[k], code: `${k}_adapter`, value: v, unit: 'mm', min: 0, max: k === 'd' ? Math.max(200, v * 1.5) : Math.max(80, v * 1.5), step: 0.5, disabled: RO,
          onInput: (val) => { (S.motors[alias] ||= {})[`${k}_adapter`] = val; scheduleBuild(); } });
        refs.motors[`${alias}.${k}_adapter`] = r;
        out.push(r.el);
      }
    }
    out.push(...motorLibrary(alias, m));
  }
  return out;
}

function keypointCard() {
  const host = refs.joints.__card;
  if (!host) return;
  host.replaceChildren();
  if (!S.sel || !view) return;
  const kp = view.keypoints(S.sel), j = S.scene.joints.find((x) => x.name === S.sel) || S.scene.locked.find((x) => x.name === S.sel);
  const m = j ? S.scene.motors[j.motor] : null;
  const r = (k, c, v) => h('tr', {}, h('td', {}, h('i', { style: `display:inline-block;width:8px;height:8px;border-radius:50%;background:${c};margin-right:6px` }), k), ...(v || ['', '', '']).map((x) => h('td', {}, typeof x === 'number' ? x.toFixed(1) : x)));
  host.append(h('h3', {}, h('span', {}, tr`选中的关节 ${S.sel}`), h('button', { onclick: () => { S.sel = null; view.pinned = null; view.highlight(null); renderPanel(); } }, tr('取消选中'))),
    h('table', { class: 'kv' }, h('tr', {}, h('th', {}, tr('关键点，世界坐标 mm')), h('th', {}, 'x'), h('th', {}, 'y'), h('th', {}, 'z')),
      r(tr('输出法兰外侧圆心'), '#e54728', kp.out), r(tr('安装面中心'), '#356ddc', kp.mount), r(tr('背面中心'), '#7e8792', kp.back)),
    m ? hint(tr`电机 ${m.label || m.name}，峰值 ${fmt(m.properties.tau_peak)} N·m。坐标原点在机身正下方的地面上。`) : null);
}

function tabJoints(sc) {
  refs.joints = {};
  const out = [];
  if (sc.presets.length) {
    const sel = h('select', { 'aria-label': tr('构型预设'), onchange: () => { S.preset = sel.value; S.pose = {}; S.sel = null; presetBuild(); } },
      h('option', { value: '' }, tr('规格默认')), ...sc.presets.map((p) => h('option', { value: p.name, selected: p.name === S.preset }, p.label)));
    out.push(h('div', { class: 'inline' }, h('label', {}, tr('构型预设')), sel));
  }
  const demoBtn = h('button', { class: 'btn small', 'aria-pressed': String(S.demo), onclick: () => { S.demo = !S.demo; viewer.demo = S.demo; demoBtn.textContent = S.demo ? tr('停止转动') : tr('转动演示'); if (!S.demo) { S.pose = view.pose(); syncJoints(); } } }, S.demo ? tr('停止转动') : tr('转动演示'));
  out.push(h('div', { class: 'inline' }, h('button', { class: 'btn small', onclick: () => { S.pose = {}; S.demo = false; viewer.demo = false; if (sim) sim.user.set(sim.home); else view.home(); renderPanel(); } }, tr('回到初始位姿')), sim ? null : demoBtn));
  if (sim) out.push(hint(tr('仿真运行中：滑块给的是位置伺服的目标角，机器人按物理去跟。')));
  const card = h('div');
  refs.joints.__card = card;
  out.push(card);
  const groups = new Map();
  const prefix = (n) => (n.includes('_') ? n.split('_')[0] : '');
  for (const j of sc.joints) { const g = prefix(j.name); if (!groups.has(g)) groups.set(g, []); groups.get(g).push(j); }
  const locked = new Map();
  for (const j of sc.locked) { const g = prefix(j.name); if (!locked.has(g)) locked.set(g, []); locked.get(g).push(j); }
  for (const g of new Set([...groups.keys(), ...locked.keys()])) {
    if (groups.size > 1 || locked.size > 1) out.push(h('h3', {}, g || tr('其他')));
    for (const j of groups.get(g) || []) {
      const lo = j.range ? deg(j.range[0]) : -180, hi = j.range ? deg(j.range[1]) : 180;
      const q = view ? view.jointByName.get(j.name).q : j.init;
      const r = row({ label: '', code: j.name, value: deg(q), unit: '°', min: lo, max: hi, step: 0.5,
        onInput: (v) => { S.pose[j.name] = rad(v); if (sim) sim.setTarget(j.name, rad(v)); else view.setJoint(j.name, rad(v)); if (S.sel === j.name) requestAnimationFrame(keypointCard); } });
      r.el.addEventListener('pointerenter', () => view.highlight(j.name));
      r.el.addEventListener('pointerleave', () => view.highlight(view.pinned || null));
      if (S.sel === j.name) r.el.classList.add('sel');
      refs.joints[j.name] = r;
      out.push(r.el);
    }
    for (const j of locked.get(g) || []) {
      out.push(h('div', { class: 'row derived' }, h('div', { class: 'hd' }, h('label', {}, h('code', {}, j.name)), h('span', { class: 'num' }, fmt(j.angle)), h('span', { class: 'unit' }, '°')), h('div', { class: 'expr' }, tr('锁定，不算自由度'))));
    }
  }
  requestAnimationFrame(() => { keypointCard(); if (S.sel) refs.joints[S.sel]?.el.scrollIntoView({ block: 'nearest' }); });
  return out;
}
function syncJoints() { if (view) for (const j of view.joints) refs.joints[j.name]?.set(deg(j.q)); }
async function presetBuild() {
  try { const sc = await api('/api/build', req()); applyScene(sc, false); view.home(); renderPanel(); } catch (e) { toast(e.message, true); }
}

function tabDisplay(sc) {
  const out = [h('h3', {}, tr('显示内容')), check(tr('电机'), 'motors'), check(tr('连杆与外壳'), 'links'), check(tr('轮廓线'), 'edges'),
    check(tr('关键点与电机中心线'), 'sites'), check(tr('电机坐标系'), 'frames', tr('x 红：出线口，z 蓝：输出方向')),
    check(tr('只看碰撞体'), 'contact', tr('玻璃球和电机上的标记只是画出来的'))];
  if (sc.has_skin) {
    const r = h('input', { type: 'range', min: 0, max: 1, step: 0.01, value: S.skinMix, 'aria-label': tr('外观混合') });
    setFill(r);
    const set = (v) => { S.skinMix = v; r.value = v; setFill(r); view.setSkinMix(v); };
    r.addEventListener('input', () => set(+r.value));
    out.push(h('h3', {}, tr('厂商外观')), h('div', { class: 'row' }, h('div', { class: 'hd' }, h('label', {}, tr('参数化基本体')), h('span', {}, tr('厂商外观'))), r),
      h('div', { class: 'inline' }, h('button', { class: 'btn small', onclick: () => set(0) }, tr('基本体')), h('button', { class: 'btn small', onclick: () => set(0.5) }, tr('叠加')), h('button', { class: 'btn small', onclick: () => set(1) }, tr('外观'))),
      hint(tr('外观网格固定在各连杆坐标系上，所以只有参数等于原机器人的尺寸时才对得上。')));
  }
  const tsel = h('select', { 'aria-label': tr('地形'), onchange: () => { S.terrain.type = tsel.value; loadTerrain(); } }, ...TERRAINS.map(([v, t]) => h('option', { value: v, selected: v === S.terrain.type }, t)));
  const diff = row({ label: tr('难度'), value: S.terrain.difficulty, min: 0, max: 1, step: 0.05, onInput: (v) => { S.terrain.difficulty = v; loadTerrain(); }, disabled: RO });
  const seed = h('input', { type: 'number', value: S.terrain.seed, min: 0, style: 'width:70px', disabled: RO, onchange: () => { S.terrain.seed = +seed.value || 0; loadTerrain(); } });
  out.push(h('h3', {}, tr('地形生成器')), h('div', { class: 'inline' }, h('label', {}, tr('类型')), tsel), diff.el, h('div', { class: 'inline' }, h('label', {}, tr('随机种子')), seed));
  if (sc.cameras?.length) {
    const csel = h('select', { 'aria-label': tr('镜头'), onchange: () => { S.cam = csel.value; setupPip(); } }, ...sc.cameras.map((c) => { const k = c.name.split('_').pop(); return h('option', { value: k, selected: k === S.cam }, CAM_LABEL[k] || k); }));
    out.push(h('h3', {}, tr('手机相机（iPhone 17 Pro）')), check(tr('画中画'), 'pip'), check(tr('视锥'), 'frustum'), h('div', { class: 'inline' }, h('label', {}, tr('镜头')), csel));
  }
  const feet = sc.sites.filter((s) => s.kind === 'foot').length, imus = sc.sites.filter((s) => s.kind === 'imu' || s.name.endsWith('_imu')).length;
  out.push(h('h3', {}, tr('模型里的传感器')), h('table', { class: 'kv' },
    h('tr', {}, h('td', {}, tr('IMU（加速度计 + 陀螺仪）')), h('td', {}, String(imus))),
    h('tr', {}, h('td', {}, tr('球形足端触觉')), h('td', {}, String(feet))),
    h('tr', {}, h('td', {}, tr('相机')), h('td', {}, String(sc.cameras?.length || 0))),
    h('tr', {}, h('td', {}, tr('位置伺服执行器')), h('td', {}, String(sc.joints.length)))));
  return out;
}

let terrainSeq = 0;
async function loadTerrain() {
  const seq = ++terrainSeq, t = S.terrain;
  if (!t.type) { viewer.setTerrain(null); S.terrainData = null; if (S.sim.on) restartSim(); return; }
  try {
    const p = await api('/api/terrain', t);
    if (seq !== terrainSeq) return;
    viewer.setTerrain(p);
    S.terrainData = p;
    if (S.sim.on) restartSim();
  } catch (e) { toast(e.message, true); }
}


// ---------------------------------------------------------------- physics (MuJoCo WebAssembly)
const GAITS = [['stand', tr('站立')], ['step', tr('原地踏步')], ['walk', tr('小跑')]];
let sim = null, simSeq = 0, simAcc = 0, simLast = null, simHudT = 0, simRtf = { t: 0, s: 0, v: 1 }, bars = [], restartT = 0;
refs.sim = {};

function disposeSim() {
  held.clear();
  if (rec) rec.on = false;                                           // the rows recorded so far stay
  if (sim) { sim.dispose(); sim = null; }
  for (const b of bars) b.removeFromParent();
  bars = []; simLast = null;
}

const DRIVE = { KeyW: [1, 0], ArrowUp: [1, 0], KeyS: [-1, 0], ArrowDown: [-1, 0], KeyA: [0, 1], ArrowLeft: [0, 1], KeyD: [0, -1], ArrowRight: [0, -1] };
const held = new Set();
function gaitCmd() {
  if (!sim || !sim.gait) return;
  const s = S.sim, c = sim.gait.cmd;
  if (held.size) {                                   // keyboard driving overrides the panel while a key is down
    let f = 0, t = 0;
    for (const k of held) { f += DRIVE[k][0]; t += DRIVE[k][1]; }
    c.on = true; c.vx = Math.sign(f) * Math.max(0.3, Math.abs(s.v)) * (f < 0 ? 0.6 : 1); c.wz = Math.sign(t) * rad(35);
    return;
  }
  c.on = s.gait !== 'stand';
  c.vx = s.gait === 'walk' ? s.v : 0;
  c.wz = s.gait === 'stand' ? 0 : rad(s.turn);
}

async function startSim() {
  if (S.mode !== 'edit' || !view) return;
  const seq = ++simSeq, s = S.sim;
  s.on = true; s.loading = true; s.paused = false;
  S.demo = false; viewer.demo = false;
  simButton();
  if (S.tab === 'sim' || !sim) { S.tab = 'sim'; renderPanel(); }
  try {
    const [mj, r] = await Promise.all([loadMujoco(), api('/api/export', { ...req(), format: 'mjcf' })]);
    if (seq !== simSeq || !s.on) return;
    disposeSim();
    sim = new Sim(mj, withTerrain(r.text, S.terrain.type ? S.terrainData : null));
    const g = new Gait(sim);
    sim.gait = g.ok ? g : null;
    const stands = sim.free && sim.feet.length >= 3;
    sim.pinned = sim.free ? (s.pinUser ?? !stands) : false;
    s.auto = sim.hf && sim.gait && !sim.pinned ? flatStiffness(mj, r.text) : sim.autoStiffness();   // with terrain, pick the stiffness on flat ground
    sim.setStiffness(s.stiffUser ?? s.auto ?? 1);
    sim.reset();
    for (const [n, q] of Object.entries(S.pose)) sim.setTarget(n, q);
    if (!sim.gait) s.gait = 'stand';
    gaitCmd();
    simAcc = 0; simRtf = { t: performance.now(), s: 0, v: 1 };
    for (const f of sim.feet) {
      const m = new T.Mesh(new T.CylinderGeometry(0.0045, 0.0045, 1, 10).rotateX(Math.PI / 2).translate(0, 0, 0.5), new T.MeshBasicMaterial({ color: SIGNAL }));
      m.visible = false;
      bars.push(viewer.addExtra(m));
    }
  } catch (e) { stopSim(); toast(tr`仿真没有启动：${e.message || e}`, true); return; }
  s.loading = false;
  simButton();
  if (S.tab === 'sim' || S.tab === 'joints') renderPanel();
  if (sim.pinned) setTimeout(fitSim, 120);
}
function fitSim() { viewer.fit(); }
function restartSim() { clearTimeout(restartT); restartT = setTimeout(() => { if (S.sim.on) startSim(); }, 180); }

function stopSim() {
  simSeq++;
  clearTimeout(restartT);
  S.sim.on = false; S.sim.loading = false;
  disposeSim();
  $('#banner').hidden = true;
  if (view) {
    view.group.position.set(0, 0, view.scene.info.base_height);
    view.group.quaternion.identity();
    view.home(); view.setPose(S.pose);
    viewer.fit();
  }
  simButton();
  status('');
  if (S.tab === 'sim' || S.tab === 'joints') renderPanel();
}

function resetSim() {
  if (!sim) return;
  sim.reset();
  for (const [n, q] of Object.entries(S.pose)) sim.setTarget(n, q);
  simLast = null;
  fitSim();
}

// shove the base: away from the camera when the robot was clicked, otherwise in a random horizontal direction
function pushSim(dir, at) {
  if (!sim || !sim.free) return;
  if (!dir) {
    if (at) { const d = new T.Vector3(); viewer.camera.getWorldDirection(d); dir = [d.x, d.y, 0]; } else { const a = Math.random() * 2 * Math.PI; dir = [Math.cos(a), Math.sin(a), 0]; }
  }
  const n = Math.hypot(dir[0], dir[1]) || 1, u = [dir[0] / n, dir[1] / n, 0];
  sim.push(u, sim.mass * 0.6);                                    // changes the base speed by about 0.6 m/s
  const p = sim.basePos();
  const arrow = viewer.addExtra(new T.ArrowHelper(new T.Vector3(...u), new T.Vector3(p[0] - 0.45 * u[0], p[1] - 0.45 * u[1], p[2]), 0.4, SIGNAL, 0.1, 0.05));
  setTimeout(() => { arrow.removeFromParent(); viewer.dirty = true; }, 450);
}

// A key belongs to the control that has the focus only if that control uses it: any key in a text field or a list,
// the arrows on a slider, the space bar on a checkbox. So W A S D still drive after a slider or a checkbox was clicked.
function keyTaken(e) {
  const t = e.target, tag = t.tagName;
  if (tag === 'SELECT' || tag === 'TEXTAREA' || t.isContentEditable) return true;
  if (tag !== 'INPUT') return false;
  if (t.type === 'range') return e.code.startsWith('Arrow');
  if (t.type === 'checkbox' || t.type === 'radio') return e.code === 'Space';
  return true;
}

window.addEventListener('keydown', (e) => {
  if (!sim || S.sim.loading || e.metaKey || e.ctrlKey || e.altKey || keyTaken(e)) return;
  if (DRIVE[e.code] && sim.gait) { e.preventDefault(); if (!held.has(e.code)) { held.add(e.code); gaitCmd(); } }
  else if (e.code === 'Space' && sim.free) { e.preventDefault(); if (!e.repeat) pushSim(); }
  else if (e.code === 'KeyR') resetSim();
});
window.addEventListener('keyup', (e) => { if (held.delete(e.code)) gaitCmd(); });
window.addEventListener('blur', () => { if (held.size) { held.clear(); gaitCmd(); } });

function simButton() {
  const b = $('#btn-sim'), s = S.sim;
  b.textContent = s.loading ? tr('正在加载 MuJoCo') : s.on ? tr('结束仿真') : tr('运行物理仿真');
  b.setAttribute('aria-pressed', String(s.on));
}
$('#btn-sim').addEventListener('click', () => { if (S.sim.on) stopSim(); else startSim(); });

viewer.onFrame = (dt) => {
  if (race) { stepRace(dt); return; }
  if (!sim || !view || S.sim.paused || S.sim.loading) return;
  simAcc += dt * S.sim.speed;
  let n = Math.floor(simAcc / sim.dt);
  if (n > 40) { n = 40; simAcc = 0; } else simAcc -= n * sim.dt;
  if (n <= 0) return;
  sim.step(n);
  sim.apply(view);
  simRtf.s += n * sim.dt;
  const p = sim.basePos();
  if (p) {
    const gz = sim.ground(p[0], p[1]);                                  // on terrain the camera rises and falls with the ground under the robot
    if (S.sim.follow && simLast) {
      const d = new T.Vector3(p[0] - simLast[0], p[1] - simLast[1], gz - simLast[3]);
      if (Math.abs(d.z) > 0.02) d.z = Math.sign(d.z) * 0.02;            // at most 2 cm a frame, so a stair edge is a glide and not a jump
      viewer.camera.position.add(d); viewer.controls.target.add(d);
      simLast = [p[0], p[1], p[2], simLast[3] + d.z];
    } else simLast = [p[0], p[1], p[2], gz];
    viewer.track(new T.Vector3(p[0], p[1], p[2]));
  }
  const r = sim.readout();
  r.feet.forEach((f, i) => {
    const b = bars[i];
    if (!b) return;
    const k = f.force / r.weight;
    b.visible = k > 0.01;
    b.position.set(f.pos[0], f.pos[1], f.pos[2]);
    b.scale.z = Math.max(0.001, k * 0.6 * (sim.z0 || 0.4));
  });
  viewer.dirty = true;
  const now = performance.now();
  if (now - simHudT > 150) {
    simHudT = now;
    if (now - simRtf.t > 600) { simRtf.v = simRtf.s / ((now - simRtf.t) / 1000); simRtf.t = now; simRtf.s = 0; }
    simHud(r);
  }
};

// The recording of the Sim tab: joint torque, angle and speed, foot forces and base position at 100 rows a second.
// `rec.log` holds the rows; it stays after the recording ends, until the next one starts.
let rec = null;
function recStart() { rec = { log: sim.startLog(100), on: true, robot: S.name }; renderPanel(); }
function recStop() { if (rec?.on) { sim?.stopLog(); rec.on = false; } renderPanel(); }
// Torque over time as a strip: one bar per column from the smallest to the largest value in it, so a short peak
// stays visible. Full height is `peak`, the middle line is zero.
function spark(values, peak) {
  const W = 96, H = 20, n = values.length, cols = Math.min(W, n), step = W / Math.max(1, cols);
  const y = (v) => H / 2 - Math.max(-1, Math.min(1, v / peak)) * (H / 2 - 1);
  let d = '';
  for (let c = 0; c < cols; c++) {
    let lo = Infinity, hi = -Infinity;
    for (let i = Math.floor(c * n / cols); i < Math.floor((c + 1) * n / cols); i++) { lo = Math.min(lo, values[i]); hi = Math.max(hi, values[i]); }
    d += `M${((c + 0.5) * step).toFixed(1)} ${y(hi).toFixed(1)}V${(y(lo) + 0.7).toFixed(1)}`;
  }
  return `<svg class="spark" viewBox="0 0 ${W} ${H}" width="${W}" height="${H}" aria-hidden="true"><line x1="0" y1="${H / 2}" x2="${W}" y2="${H / 2}"/><path d="${d}" stroke-width="${Math.max(1, step).toFixed(2)}"/></svg>`;
}
function recPanel() {
  const out = [h('h3', {}, tr('记录'))];
  const live = h('span', { class: 'live-n' }, rec?.on ? `${(rec.log.rows / rec.log.hz).toFixed(1)} s` : '');
  refs.sim.rec = live;
  out.push(h('div', { class: 'inline' },
    rec?.on ? h('button', { class: 'btn small', onclick: recStop }, tr('停止记录')) : h('button', { class: 'btn small', onclick: recStart }, tr('开始记录')), live,
    rec && !rec.on && rec.log.rows ? h('button', { class: 'btn small', onclick: () => download(`${rec.robot}_joints.csv`, logCsv(rec.log), 'text/csv') }, tr('下载 CSV')) : null));
  if (rec && !rec.on && rec.log.rows) {
    const L = rec.log, sum = logSummary(L), top = Math.max(1e-9, ...sum.map((j) => j.max));   // one scale for all rows
    out.push(h('table', { class: 'kv rec' },
      h('tr', {}, h('th', {}, tr`${(L.rows / L.hz).toFixed(1)} s，${L.rows} 行`), h('th', {}, tr('力矩')), h('th', {}, tr('最大')), h('th', {}, tr('均方根'))),
      ...sum.map((j, i) => h('tr', { title: tr`峰值 ${j.peak} N·m` }, h('td', {}, h('code', {}, j.name)), h('td', { html: spark(L.tau[i], top) }),
        h('td', { class: j.use > 0.98 ? 'sat' : '' }, j.max.toFixed(1)), h('td', {}, j.rms.toFixed(1))))),
    hint(tr('力矩单位 N·m。各行曲线用同一个比例，满高是这次记录里最大的力矩。CSV 每秒 100 行：各关节的力矩、角度、角速度，各足端的法向力，机身位置。')));
  }
  return out;
}

function simHud(r) {
  const R = refs.sim, set = (k, v) => { if (R[k]) R[k].textContent = v; };
  if (rec?.on && !sim.log) { rec.on = false; if (S.tab === 'sim') renderPanel(); }   // the recording is full
  else if (rec?.on) set('rec', `${(rec.log.rows / rec.log.hz).toFixed(1)} s`);
  status(tr`仿真 ${r.time.toFixed(1)} s，实时率 ${simRtf.v.toFixed(2)}×`);
  $('#banner').hidden = !r.fallen;
  if (r.fallen) $('#banner').textContent = tr('机器人倒了，点「重置」重新开始');
  set('time', `${r.time.toFixed(1)} s`);
  set('rtf', `${simRtf.v.toFixed(2)}×`);
  if (r.base) {
    set('height', `${Math.round((r.base[2] - sim.ground(r.base[0], r.base[1])) * 1000)} mm`);
    set('tilt', `${deg(r.tilt).toFixed(1)}°`);
    set('speed', `${Math.hypot(r.vel[0], r.vel[1]).toFixed(2)} m/s`);
  }
  if (r.feet.length) set('feet', `${(r.feet.reduce((a, f) => a + f.force, 0) / r.weight * 100).toFixed(0)} %`);
  r.torque.forEach((t, i) => {
    const el = R[`tq${i}`];
    if (!el) return;
    el.bar.style.width = `${Math.min(100, t.use * 100)}%`;
    el.bar.classList.toggle('sat', t.use > 0.98);
    el.hold.style.left = `${Math.min(100, t.hold * 100)}%`;
    el.num.textContent = t.tau.toFixed(1);
  });
}

function tabSim(sc) {
  const s = S.sim, out = [];
  refs.sim = {};
  if (!s.on) {
    out.push(h('div', { class: 'inline' }, h('button', { class: 'btn primary', onclick: startSim }, tr('运行物理仿真'))));
    return out;
  }
  if (s.loading || !sim) { out.push(h('div', { class: 'note' }, tr('正在加载 MuJoCo 并编译模型'))); return out; }
  const pause = h('button', { class: 'btn small', onclick: () => { s.paused = !s.paused; pause.textContent = s.paused ? tr('继续') : tr('暂停'); } }, s.paused ? tr('继续') : tr('暂停'));
  out.push(h('div', { class: 'inline' }, pause, h('button', { class: 'btn small', onclick: resetSim }, tr('重置')),
    sim.free ? h('button', { class: 'btn small', onclick: () => pushSim() }, tr('推一下')) : null,
    h('button', { class: 'btn small', onclick: stopSim }, tr('结束仿真'))),
  h('div', { class: 'inline' }, h('label', {}, tr('播放速度')), seg([[1, '1×'], [0.5, '0.5×'], [0.2, '0.2×']], s.speed, (v) => { s.speed = v; })));
  if (sim.gait) {
    const g = sim.gait, vmax = Math.round(0.45 * Math.sqrt(9.81 * g.height) * 20) / 20;
    out.push(h('h3', {}, tr('步态')), h('div', { class: 'inline' }, seg(GAITS, s.gait, (v) => { s.gait = v; gaitCmd(); })),
      row({ label: tr('前进速度'), value: s.v, unit: 'm/s', min: -0.3, max: Math.max(0.6, vmax), step: 0.05, onInput: (v) => { s.v = v; gaitCmd(); } }).el,
      row({ label: tr('转向'), value: s.turn, unit: '°/s', min: -40, max: 40, step: 1, onInput: (v) => { s.turn = v; gaitCmd(); } }).el,
      h('div', { class: 'note' }, tr`对角小跑，周期 ${g.period.toFixed(2)} s，抬脚 ${Math.round(g.lift * 1000)} mm。`),
      h('div', { class: 'note keys' }, h('kbd', {}, 'W'), h('kbd', {}, 'S'), tr(' 前进后退　'), h('kbd', {}, 'A'), h('kbd', {}, 'D'), tr(' 转向　'), h('kbd', {}, tr('空格')), tr(' 推一下　'), h('kbd', {}, 'R'), tr(' 重置。方向键同样可用。')));
  } else if (sim.free) {
    out.push(h('div', { class: 'note' }, sim.feet.length ? tr('步态是按四足写的。这台默认把机身悬挂起来，只做关节伺服。') : tr('这台没有足端，只做关节伺服。')));
  }
  out.push(h('h3', {}, tr('伺服与机身')));
  out.push(row({ label: tr('伺服刚度倍数'), value: sim.stiffness, unit: '×', min: 0.5, max: 8, step: 0.5, onInput: (v) => { s.stiffUser = v; sim.setStiffness(v); } }).el,
    hint(tr`导出的 MJCF 是 1×。${s.auto ? tr`站立检查选的是 ${s.auto}×，是能把初始位姿保持 2.5 s 的最小倍数。` : ''}`));
  if (sim.free) {
    const pin = h('input', { type: 'checkbox', checked: sim.pinned });
    pin.addEventListener('change', () => { s.pinUser = pin.checked; sim.pinned = pin.checked; resetSim(); });
    const fol = h('input', { type: 'checkbox', checked: s.follow });
    fol.addEventListener('change', () => { s.follow = fol.checked; });
    out.push(h('label', { class: 'check' }, pin, tr('悬挂机身'), h('small', {}, tr('机身固定在空中，腿不承重'))), h('label', { class: 'check' }, fol, tr('镜头跟随')));
  }
  const cell = (k) => (refs.sim[k] = h('td', {}, '-'));
  out.push(h('h3', {}, tr('读数')), h('table', { class: 'kv' },
    h('tr', {}, h('td', {}, tr('仿真时间')), cell('time')), h('tr', {}, h('td', {}, tr('实时率')), cell('rtf')),
    sim.free ? h('tr', {}, h('td', {}, tr('机身离地')), cell('height')) : null,
    sim.free ? h('tr', {}, h('td', {}, tr('机身倾角')), cell('tilt')) : null,
    sim.free ? h('tr', {}, h('td', {}, tr('水平速度')), cell('speed')) : null,
    sim.feet.length ? h('tr', {}, h('td', {}, tr('足端法向力合计 / 体重')), cell('feet')) : null));
  out.push(h('h3', {}, tr('关节力矩，N·m（条长是占电机峰值的比例）')));
  const list = h('div', { class: 'tqs' });
  sim.act.forEach((a, i) => {
    const bar = h('i'), hold = h('b'), num = h('span', { class: 'n' }, '0.0');
    refs.sim[`tq${i}`] = { bar, hold, num };
    list.append(h('div', { class: 'tq' }, h('code', {}, a.name), h('div', { class: 'tb', title: tr`峰值 ${a.peak} N·m` }, bar, hold), num));
  });
  out.push(list, hint(tr('竖线是最近的最大值。绿色柱从足端向上，长度是该足的法向力。')), ...recPanel());
  return out;
}

// ---------------------------------------------------------------- lineup
async function showLineup() {
  status(tr('生成中'));
  const { robots } = S.lineup || (S.lineup = await api('/api/lineup'));
  disposeRace();
  S.raceResults = null;
  viewer.clear();
  viewer.setTerrain(null);
  const items = viewer.lineup(robots, (sc) => `<b>${sc.label}</b><span class="mt">${sc.info.ndof} DoF  ${sc.info.mass.toFixed(1)} kg</span>`, { edges: S.vis.edges });
  for (const it of items) {
    it.sc.info.top = it.box.max.z - it.sc.info.base_height;          // how far the robot reaches above its base origin
    it.tag.element.addEventListener('click', () => { setMode('edit', false); openRobot(it.sc.name); });
    it.v.tag = it.tag;
    if (it.sc.has_skin) skinPack(it.sc.name).then((p) => { if (viewer.views.includes(it.v)) { it.v.setSkin(p); it.v.setSkinMix(S.lineupMix ?? 1); } });
  }
  S.lineViews = items;
  viewer.fit({ dir: [1, -0.2, 0.46], pad: 1.06, lift: 0.05 });
  status(tr`${robots.length} 台机器人`);
  renderPanel();
}
function tabLineup() {
  const robots = S.lineup?.robots || [];
  const r = h('input', { type: 'range', min: 0, max: 1, step: 0.01, value: S.lineupMix ?? 1, 'aria-label': tr('外观混合') });
  setFill(r);
  r.addEventListener('input', () => { S.lineupMix = +r.value; setFill(r); for (const v of viewer.views) v.setSkinMix(S.lineupMix); });
  return [hint(tr('所有规格按同一比例摆放，矮的在前排。左侧标尺每格 0.1 m。点机器人或下面的行进入编辑。')),
    h('h3', {}, tr('厂商外观')), h('div', { class: 'row' }, h('div', { class: 'hd' }, h('label', {}, tr('参数化基本体')), h('span', {}, tr('厂商外观'))), r),
    h('h3', {}, tr('四足同场小跑')),
    hint(tr`${robots.filter(fourFooted).length} 台四足各建一个 MuJoCo 模型，按同一个弗劳德数给速度指令（腿长的走得快），用同一套对角小跑步态。双足、人形和机械臂留在原地。`),
    ...racePanel('lineup', showLineup),
    h('h3', {}, tr('对比')),
    h('table', { class: 'kv' }, h('tr', {}, h('th', {}, tr('机器人')), h('th', {}, tr('自由度')), h('th', {}, tr('质量 kg')), h('th', {}, tr('离地 m'))),
      ...robots.map((sc) => h('tr', { class: 'pickable', onclick: () => { setMode('edit', false); openRobot(sc.name); } }, h('td', {}, sc.label), h('td', {}, String(sc.info.ndof)), h('td', {}, sc.info.mass.toFixed(1)), h('td', {}, sc.info.base_height.toFixed(2)))))];
}

// ---------------------------------------------------------------- variations
const hasPresets = () => (S.scene?.presets?.length || 0) > 1;
async function showVariations() {
  dmLeave();
  if (S.varKind === 'presets' && hasPresets()) return showPresets();
  if (S.varKind === 'map' && hasMap()) return showDesignMap();
  status(tr('生成中'));
  const t0 = performance.now();
  const { variants, baked } = await api('/api/variations', { ...req(), ...S.variation });
  S.variants = variants.filter((v) => v.scene);
  S.varBaked = !!baked;
  disposeRace();
  S.raceResults = null;
  viewer.clear();
  viewer.setTerrain(null);
  if (!S.variants.length) { status(RO ? tr('快照里没有这台机器人的变体') : tr('没有变体')); renderPanel(); return; }
  const cols = Math.ceil(Math.sqrt(S.variants.length * 1.5));
  let dx = 0, dy = 0;
  const vs = S.variants.map((v, i) => {
    const rv = viewer.add(v.scene, { data: v });
    rv.setVis({ sites: false, frames: false, edges: S.vis.edges });
    const b = new T.Box3().setFromObject(rv.group);
    dx = Math.max(dx, b.max.x - b.min.x); dy = Math.max(dy, b.max.y - b.min.y);
    return rv;
  });
  vs.forEach((rv, i) => {
    const cx = -(Math.floor(i / cols)) * (dx + 0.55), cyy = (i % cols) * (dy + 0.35);
    rv.group.position.x = cx; rv.group.position.y = cyy;
    const lab = viewer.textLabel(`<span>#${String(i + 1).padStart(2, '0')}  ${rv.scene.info.mass.toFixed(1)} kg</span>`, new T.Vector3(cx + dx / 2 + 0.12, cyy, 0), 'tag pick');
    lab.center.set(0.5, 0);
    lab.element.addEventListener('click', () => adopt(S.variants[i]));
    rv.tag = lab;
  });
  S.varViews = vs; S.varLane = dy + 0.3; S.varRow = dx + 0.9;
  viewer.fit({ dir: [1, -0.45, 0.8], pad: 1.04, lift: 0.04 });
  status(RO ? tr('只读快照') : tr`${S.variants.length} 个变体，${Math.round(performance.now() - t0)} ms`);
  renderPanel();
}
// the presets written in the spec (for asimpledog: eight hip layouts with HR locked at different angles), side by side
async function showPresets() {
  status(tr('生成中'));
  const ps = S.scene.presets;
  const scs = await Promise.all(ps.map((p) => api('/api/build', { ...req(), preset: p.name })));
  disposeRace();
  S.raceResults = null;
  viewer.clear();
  viewer.setTerrain(null);
  let dy = 0;
  const vs = scs.map((sc) => {
    const rv = viewer.add(sc, { data: sc });
    rv.setVis({ sites: false, frames: false, edges: S.vis.edges });
    const b = new T.Box3().setFromObject(rv.group);
    dy = Math.max(dy, b.max.y - b.min.y); rv.front = b.max.x;
    return rv;
  });
  S.varLane = dy + 0.3;
  vs.forEach((rv, i) => {
    const cy = (i - (vs.length - 1) / 2) * S.varLane;
    rv.group.position.y = cy;
    const lab = viewer.textLabel(`<b>${ps[i].label}</b>`, new T.Vector3(rv.front + 0.12, cy, 0), 'tag pick');
    lab.center.set(0.5, 0);
    lab.element.addEventListener('click', () => pickPreset(ps[i].name));
    rv.tag = lab;
  });
  S.presetViews = vs;
  viewer.fit({ dir: [1, -0.45, 0.8], pad: 1.04, lift: 0.04 });
  status(tr`${vs.length} 个预设构型`);
  renderPanel();
}
function pickPreset(name) {
  S.preset = name; S.pose = {};
  setMode('edit', false);
  openRobot(S.name, { keep: true });
}
function adopt(v) {
  if (RO) { toast(tr('只读快照不能改尺寸。本地运行编辑器后，点一下就把这组参数带回去')); return; }
  S.overrides = { ...v.overrides };
  setMode('edit', false);
  openRobot(S.name, { keep: true });
  toast(tr('已把这个变体的参数带回编辑器'));
}

// ---------------------------------------------------------------- several robots on one field
// Every entry gets its own MuJoCo model and the same trot gait; the table ranks them by cost of transport.
// Used for a batch of variants (same speed for all) and for the lineup (same Froude number for all).
let race = null, raceHudT = 0;
function disposeRace() { if (race) { for (const it of race.items) it.sim?.dispose(); race = null; } }
async function variantXml(i) {
  if (S.varBaked) { S.varXml = S.varXml?.name === S.name ? S.varXml : { name: S.name, list: await sget(`varsim_${S.name}.json`) }; return S.varXml.list[i]; }
  return (await api('/api/export', { ...req(), overrides: S.variants[i].overrides, format: 'mjcf' })).text;
}
const fourFooted = (sc) => sc.sites.filter((x) => x.kind === 'foot').length === 4;
function fieldEntries(kind) {
  if (kind === 'variations') {
    const vs = S.variants || [], views = S.varViews || [], per = Math.min(6, vs.length);       // rows of six, later rows start further back
    return vs.map((v, i) => {
      const rowN = Math.min(per, vs.length - per * Math.floor(i / per)), name = `#${String(i + 1).padStart(2, '0')}`;
      return { view: views[i], i, name, x: -Math.floor(i / per) * S.varRow, y: ((i % per) - (rowN - 1) / 2) * S.varLane,
        xml: () => variantXml(i), speed: () => S.race.v, tag: (t) => `<span>${name}  ${t}</span>`, pick: () => adopt(vs[i]) };
    });
  }
  if (kind === 'presets') {
    const ps = S.scene?.presets || [], views = S.presetViews || [];
    return views.map((view, i) => ({ view, i, name: ps[i].label, x: 0, y: (i - (views.length - 1) / 2) * S.varLane,
      xml: async () => (await api('/api/export', { ...req(), preset: ps[i].name, format: 'mjcf' })).text,
      speed: () => S.race.v, tag: (t) => `<b>${ps[i].label}</b><span>${t}</span>`, pick: () => pickPreset(ps[i].name) }));
  }
  const its = (S.lineViews || []).filter((it) => fourFooted(it.sc)), gap = 0.5;
  let y = -(its.reduce((t, it) => t + it.w, 0) + gap * (its.length - 1)) / 2;
  return its.map((it, i) => {
    const cy = y + it.w / 2;
    y += it.w + gap;
    return { view: it.v, i, name: it.sc.label, x: 2.6, y: cy, xml: async () => (await api('/api/export', { name: it.sc.name, format: 'mjcf' })).text,
      speed: (sim) => S.race.fr * Math.sqrt(9.81 * sim.gait.height), tag: (t) => `<b>${it.sc.label}</b><span>${t}</span>`,
      pick: () => { setMode('edit', false); openRobot(it.sc.name); } };
  });
}
async function startRace(kind) {
  const entries = fieldEntries(kind);
  if (!entries.length || S.raceBusy) return;
  S.raceBusy = true; S.raceResults = null;
  renderPanel(); status(tr('正在加载 MuJoCo'));
  const items = [];
  try {
    const mj = await loadMujoco();
    disposeRace();
    for (const e of entries) {
      const sim = new Sim(mj, await e.xml());
      const it = { ...e, sim, fell: false };
      items.push(it);
      const g = new Gait(sim);
      if (!g.ok) throw new Error(tr('只有四足机器人有步态'));
      sim.gait = g;
      it.k = sim.autoStiffness() ?? 2;
      sim.setStiffness(it.k);
      sim.reset();
      it.v = e.speed(sim);
      Object.assign(g.cmd, { on: true, vx: it.v, vy: 0, wz: 0 });
    }
    if (kind === 'presets') {                                  // one robot in different configurations: the same gains for all
      const k = Math.max(...items.map((it) => it.k));
      for (const it of items) { it.k = k; it.sim.setStiffness(k); it.sim.reset(); }
    }
    const xs = items.map((it) => it.x), ys = items.map((it) => it.y);
    race = { kind, items, t: 0, T: S.race.T, acc: 0, x0: (Math.min(...xs) + Math.max(...xs)) / 2, spread0: Math.max(...xs) - Math.min(...xs), span: Math.max(...ys) - Math.min(...ys) + 1.5, zoom: 1 };
    if (kind === 'lineup') {                                   // bipeds, the arm, the ruler and their labels step aside
      const racing = new Set(items.map((it) => it.view));
      for (const v of viewer.views) v.group.visible = racing.has(v);
      for (const o of viewer.extras || []) o.visible = false;
    }
    for (const it of items) { placeRacer(it); it.view.tag.visible = true; it.view.tag.center.set(0.5, 1); }
    viewer.fit(kind === 'variations' ? { dir: [1.5, -1.0, 0.8], pad: 1.0, lift: 0.02, immediate: true } : { dir: [1.5, -0.8, 0.95], pad: kind === 'presets' ? 1.05 : 0.95, lift: 0.02, immediate: true });
    status(tr('同场小跑'));
  } catch (e) { for (const it of items) it.sim.dispose(); race = null; toast(tr`没有跑起来：${e.message || e}`, true); status(''); }
  S.raceBusy = false;
  renderPanel();
}
function placeRacer(it) {
  it.sim.apply(it.view);
  const g = it.view.group.position;
  g.x += it.x; g.y += it.y;
  it.view.tag.position.set(g.x, g.y, g.z + 0.16 + (it.view.scene.info.top || 0));
}
function stepRace(dt) {
  const R = race, h0 = R.items[0].sim.dt;
  R.acc += dt;
  let n = Math.floor(R.acc / h0);
  if (n > 16) { n = 16; R.acc = 0; } else R.acc -= n * h0;
  if (n <= 0) return;
  let lo = Infinity, hi = -Infinity, alive = 0, settling = 0;
  for (const it of R.items) {
    if (it.fell) {                                   // a robot that fell is stepped for 1.5 s more, so it comes to rest on the ground;
      if (it.down < 1.5) {                           // what it is ranked by stays as it was when it fell
        const s = it.sim, keep = [s.work, s.tiltSum, s.useSum, s.steps];
        s.step(n); [s.work, s.tiltSum, s.useSum, s.steps] = keep;
        it.down += n * h0; settling++; placeRacer(it);
      }
      continue;
    }
    it.sim.step(n); it.fell = it.sim.fallen; placeRacer(it);
    if (it.fell) { it.down = 0; settling++; }
    if (!it.fell) { const x = it.x + it.sim.basePos()[0]; lo = Math.min(lo, x); hi = Math.max(hi, x); alive++; }
  }
  R.t += n * h0;
  if (alive) {                                       // the camera follows the middle of the field and backs off as it spreads out
    const mid = (lo + hi) / 2, tgt = viewer.controls.target, off = viewer.camera.position.clone().sub(tgt);
    const zoom = 1 + 0.7 * Math.max(0, hi - lo - R.spread0) / R.span;
    off.multiplyScalar(zoom / R.zoom); R.zoom = zoom;
    tgt.x += mid - R.x0; R.x0 = mid;
    viewer.camera.position.copy(tgt).add(off);
    viewer.track(new T.Vector3(mid, 0, 0.3));
  }
  const now = performance.now();
  if (now - raceHudT > 200 || R.t >= R.T) {
    raceHudT = now;
    for (const it of R.items) it.view.tag.element.innerHTML = it.tag(it.fell ? tr('摔倒') : `${it.sim.basePos()[0].toFixed(2)} m`);
    status(tr`同场小跑 ${R.t.toFixed(1)} / ${R.T} s`);
  }
  viewer.dirty = true;
  if (R.t >= R.T || (!alive && !settling)) finishRace();
}
function finishRace() {
  const g = 9.81;
  const rows = race.items.map((it) => {
    const p = it.sim.basePos(), m = it.sim.mass, d = p[0];
    return { i: it.i, name: it.name, pick: it.pick, mass: m, v: it.v, dist: d, drift: Math.abs(p[1]), fell: it.fell, cot: d > 0.2 && !it.fell ? it.sim.work / (m * g * d) : Infinity, use: it.sim.meanUse, sway: it.sim.meanTilt * 180 / Math.PI, k: it.k };
  }).sort((a, b) => a.cot - b.cot || b.dist - a.dist);
  S.raceResults = { kind: race.kind, rows, T: race.T };
  const best = rows[0];
  for (const it of race.items) it.view.tag.element.classList.toggle('best', !!best && it.i === best.i && Number.isFinite(best.cot));
  disposeRace();
  status(tr('同场小跑结束'));
  renderPanel();
}
// controls and the result table, shared by the variants tab and the lineup tab
function racePanel(kind, back) {
  const out = [], busy = S.raceBusy || !!race, res = S.raceResults?.kind === kind ? S.raceResults : null;
  if (kind !== 'lineup') out.push(row({ label: tr('指令速度'), value: S.race.v, unit: 'm/s', min: 0.2, max: 1.0, step: 0.05, onInput: (v) => { S.race.v = v; } }).el);
  else out.push(row({ label: tr('弗劳德数 v / √(g·h)'), value: S.race.fr, min: 0.1, max: 0.4, step: 0.01, onInput: (v) => { S.race.fr = v; } }).el);
  out.push(row({ label: tr('时长'), value: S.race.T, unit: 's', min: 4, max: 20, step: 1, onInput: (v) => { S.race.T = v; } }).el,
    h('div', { class: 'inline' }, h('button', { class: 'btn primary', disabled: busy, onclick: () => startRace(kind) }, busy ? tr('正在跑') : res ? tr('再跑一次') : tr('开始')),
      res ? h('button', { class: 'btn', onclick: () => back().catch((e) => toast(e.message, true)) }, tr('回到排列')) : null));
  if (res) {
    const lu = kind === 'lineup', pr = kind === 'presets';
    out.push(h('table', { class: 'kv rank' }, h('tr', {}, h('th', {}, lu ? tr('机器人') : pr ? tr('构型') : tr('变体')), lu ? h('th', {}, tr('指令 m/s')) : pr ? h('th', {}, tr('晃动 °')) : h('th', {}, tr('质量 kg')), h('th', {}, tr('距离 m')), h('th', {}, tr('运输成本')), h('th', {}, tr('力矩占用'))),
      ...res.rows.map((r, k) => h('tr', { class: `pick${k === 0 && Number.isFinite(r.cot) ? ' best' : ''}`, onclick: r.pick },
        h('td', {}, lu ? r.name.replace(/^(Unitree|Boston Dynamics|MIT|LimX) /, '') : r.name), h('td', {}, lu ? r.v.toFixed(2) : pr ? r.sway.toFixed(1) : r.mass.toFixed(1)), h('td', {}, r.fell ? tr('摔倒') : r.dist.toFixed(2)),
        h('td', {}, Number.isFinite(r.cot) ? r.cot.toFixed(2) : tr('无')), h('td', {}, `${Math.round(100 * r.use)}%`)))),
    hint(tr`运输成本 = 各关节 |力矩 × 角速度| 的积分 ÷（质量 × g × 前进距离），越小越省。力矩占用是每个时刻最吃力的那个关节用掉的峰值力矩比例，对 ${res.T} s 取平均。${lu ? tr('对标机器人的电机按峰值扭矩定尺寸，伺服刚度取各自能站稳并通过一段试跑的最小倍数。这张表比的是机构尺寸和质量分布。点一行进入编辑。') : pr ? tr('晃动是机身偏离水平的角度对时间的平均。步态和增益对每个构型都一样，表里看的是同一套控制器下各构型的差别。点一行用那个构型打开编辑器。') : tr('点一行把那个变体带回编辑器。')}`));
  }
  return out;
}

function tabVariations(sc) {
  const V = S.variation, out = [readonlyNote()];
  const kinds = [['sample', tr('采样变体')], hasPresets() ? ['presets', tr`${sc.presets.length} 个预设构型`] : null, hasMap() ? ['map', tr('设计空间')] : null].filter(Boolean);
  const kind = kinds.some(([k]) => k === S.varKind) ? S.varKind : 'sample';
  if (kinds.length > 1) out.push(h('div', { class: 'inline' }, seg(kinds, kind, (v) => { S.varKind = v; showVariations().catch((e) => toast(e.message, true)); })));
  if (kind === 'presets') {
    out.push(hint(tr`${sc.label} 规格里写的 ${sc.presets.length} 个构型预设并排摆放，每个用自己的站立姿态。点构型名用它打开编辑器。`),
      h('h3', {}, tr('同场小跑')),
      hint(tr('每个构型各建一个 MuJoCo 模型，用同一套对角小跑步态、同一个速度指令和同一组伺服增益在浏览器里跑。跑完按运输成本排序。')),
      ...racePanel('presets', showPresets));
    return out;
  }
  if (kind === 'map') return out.concat(tabDesignMap(sc));
  const n = row({ label: tr('数量'), value: V.n, min: 4, max: 40, step: 1, disabled: RO, onInput: (v) => { V.n = v; } });
  const sp = row({ label: tr('变化幅度'), value: V.spread * 100, unit: '%', min: 5, max: 60, step: 1, disabled: RO, onInput: (v) => { V.spread = v / 100; } });
  const sd = row({ label: tr('随机种子'), value: V.seed, min: 0, max: 99, step: 1, disabled: RO, onInput: (v) => { V.seed = v; } });
  out.push(hint(tr`在当前参数附近对每个独立尺寸均匀采样，生成 ${sc?.label || ''} 的一批变体。点某个变体下面的编号，把它的参数带回编辑器。`), n.el, sp.el, sd.el,
    h('div', { class: 'inline' }, h('button', { class: 'btn primary', disabled: RO, onclick: () => showVariations().catch((e) => toast(e.message, true)) }, tr('重新生成'))));
  const vs = S.variants || [];
  if (RO && !vs.length) out.push(h('div', { class: 'note' }, tr`只读快照里预先生成了 ${S.robots.filter((r) => r.variants).map((r) => r.label).join(tr('、'))} 的变体。${sc?.label || tr('这台机器人')} 的变体在本地运行编辑器后生成。`));
  if (vs.length && sc) {
    out.push(h('h3', {}, tr('同场小跑')));
    if (!fourFooted(sc)) out.push(h('div', { class: 'note' }, tr('这一项只对四足机器人开放：步态生成器按四条腿的对角小跑写的。')));
    else out.push(hint(tr('每个变体各建一个 MuJoCo 模型，用同一套对角小跑步态和同一个速度指令在浏览器里跑。跑完按运输成本排序。')), ...racePanel('variations', showVariations));
    const names = sc.params.filter((p) => p.independent && vs.some((v) => p.name in v.overrides));
    out.push(h('h3', {}, tr('这批变体的参数范围')), h('table', { class: 'kv' }, h('tr', {}, h('th', {}, tr('参数')), h('th', {}, tr('最小')), h('th', {}, tr('当前')), h('th', {}, tr('最大'))),
      ...names.map((p) => { const xs = vs.map((v) => v.overrides[p.name]).filter((x) => x != null); return h('tr', {}, h('td', {}, p.desc || p.name), h('td', {}, fmt(Math.min(...xs), 1)), h('td', {}, fmt(p.value, 1)), h('td', {}, fmt(Math.max(...xs), 1))); })));
    const ms = vs.map((v) => v.scene.info.mass);
    out.push(h('div', { class: 'note' }, tr`质量范围 ${Math.min(...ms).toFixed(1)} 到 ${Math.max(...ms).toFixed(1)} kg。`));
  }
  return out;
}

// ---------------------------------------------------------------- design map
// Two size parameters stepped over a grid, the rest as in the editor: one robot per cell, each on its own MuJoCo
// model, all trotted with the gains chosen for the current design. The tiles under the robots and the table in the
// panel are shaded by one measure (one hue, darker = larger); cells where the robot fell are grey.
// Seven greys with equal steps of OKLCH lightness (0.94 down to 0.40, chroma 0.012, hue 152).
const DM_RAMP = ['#e6eee7', '#c8d0ca', '#acb3ad', '#909792', '#757c77', '#5c625d', '#434a44'].map((x) => [1, 3, 5].map((i) => parseInt(x.slice(i, i + 2), 16)));
const DM_EMPTY = '#f9fbf9', DM_FELL = '#b6bcb7';
const DM_MEASURES = [['cot', tr('运输成本'), (r) => r.cot, 2, ''], ['use', tr('力矩占用'), (r) => 100 * r.use, 0, '%'], ['sway', tr('机身晃动'), (r) => r.sway, 2, '°'], ['dist', tr('前进距离'), (r) => r.dist, 2, ' m']];
const DM_TERRAINS = TERRAINS.filter(([v]) => ['', 'rough', 'wave', 'slope_up', 'slope_down', 'stairs_up', 'stairs_down', 'boxes'].includes(v));
const hasMap = () => !!S.scene && fourFooted(S.scene) && (!RO || !!S.robots.find((r) => r.name === S.name)?.designmap);
let dmRun = 0, dmRefs = null, dm3d = null;
function dmStop() { dmRun++; S.dmap.busy = false; }
function dmLeave() { dmStop(); dm3d = null; dmRefs = null; }        // the field is about to be cleared
function dmRgb(t) {
  const x = Math.min(1, Math.max(0, t)) * (DM_RAMP.length - 1), i = Math.min(DM_RAMP.length - 2, Math.floor(x)), f = x - i;
  return DM_RAMP[i].map((c, k) => Math.round(c + (DM_RAMP[i + 1][k] - c) * f));
}
const dmMeasure = () => DM_MEASURES.find((m) => m[0] === S.dmap.metric) || DM_MEASURES[0];
const dmValue = (r) => { if (!r || !r.ok || r.fell) return null; const v = dmMeasure()[2](r); return v != null && Number.isFinite(v) ? v : null; };
// colour scale over the cells that have a value: from the smallest to the largest, cut off at twice the median so that
// a few very large values do not flatten the rest
function dmScale() {
  const vals = (S.dmap.res || []).map(dmValue).filter((v) => v != null).sort((a, b) => a - b);
  if (!vals.length) return null;
  const lo = vals[0], max = vals[vals.length - 1], cap = 2 * vals[Math.floor(vals.length / 2)];
  const hi = Math.max(lo + 1e-9, S.dmap.busy ? cap : Math.min(max, cap));     // while cells are still coming in, do not stretch the first few over the whole ramp
  return { lo, hi, cut: hi < max - 1e-9 };
}
function dmBest() {
  const res = S.dmap.res || [], up = S.dmap.metric === 'dist';
  let best = -1;
  res.forEach((r, i) => { const v = dmValue(r); if (v != null && (best < 0 || (up ? v > dmValue(res[best]) : v < dmValue(res[best])))) best = i; });
  return best;
}
// The text of a parameter that an axis or a choice of the design map names: the scene's, which is in the page's language.
const dmShort = (a) => (S.scene?.params.find((p) => p.name === a.name) || a).desc || a.name;
function dmCellText(i) {
  const D = S.dmap, d = D.data, nx = d.x.values.length, r = D.res?.[i];
  const head = tr`${dmShort(d.x)} ${fmt(d.x.values[i % nx], 1)} ${d.x.unit}，${dmShort(d.y)} ${fmt(d.y.values[Math.floor(i / nx)], 1)} ${d.y.unit}`;
  if (!r) return tr`${head}：还没算`;
  if (!r.ok) return tr`${head}：这组尺寸建不出模型`;
  if (r.fell) return tr`${head}：${r.t.toFixed(1)} s 时摔倒，走了 ${r.dist.toFixed(2)} m`;
  return tr`${head}：运输成本 ${r.cot == null ? tr('无') : r.cot.toFixed(2)}，力矩占用 ${Math.round(100 * r.use)}%，晃动 ${r.sway.toFixed(2)}°，前进 ${r.dist.toFixed(2)} m，质量 ${r.mass.toFixed(1)} kg`;
}
async function showDesignMap() {
  const D = S.dmap;
  dmLeave();
  if (D.robot !== S.name) Object.assign(D, { robot: S.name, px: '', py: '' });
  status(tr('生成中'));
  const t0 = performance.now();
  const data = await api('/api/designmap', { ...req(), px: D.px, py: D.py, nx: D.n, ny: D.n, spread: D.spread });
  disposeRace();
  S.raceResults = null;
  viewer.clear();
  viewer.setTerrain(null);
  Object.assign(D, { data, res: null, k: null, done: 0 });
  if (!data.cells.length) { status(tr('快照里没有这台机器人的设计空间图')); renderPanel(); return; }
  D.px = data.x.name; D.py = data.y.name;
  const nx = data.x.values.length, ny = data.y.values.length;
  let dx = 0, dy = 0, top = 0;
  const views = data.cells.map((c) => {
    if (!c.scene) return null;
    const rv = viewer.add(c.scene, { data: c });
    rv.setVis({ sites: false, frames: false, edges: S.vis.edges });
    const b = new T.Box3().setFromObject(rv.group);
    dx = Math.max(dx, b.max.x - b.min.x); dy = Math.max(dy, b.max.y - b.min.y); top = Math.max(top, b.max.z);
    return rv;
  });
  // x parameter to the right (+y of the scene), y parameter away from the camera (-x), like the table in the panel
  const px = dx + 0.22, py = dy + 0.2, at = (i, j) => [-(j - (ny - 1) / 2) * px, (i - (nx - 1) / 2) * py];
  const plane = new T.PlaneGeometry(px - 0.05, py - 0.05), frame = new T.PlaneGeometry(px + 0.01, py + 0.01), wide = new T.PlaneGeometry(px + 0.05, py + 0.05);
  // flat on the ground, drawn before everything else and without depth, so the shadows fall on them and nothing flickers
  const flat = (geo, color, order) => { const m = new T.Mesh(geo, new T.MeshBasicMaterial({ color, depthTest: false, depthWrite: false })); m.position.z = 0.001; m.renderOrder = order; m.layers.set(1); return viewer.addExtra(m); };
  const tiles = data.cells.map((c, idx) => {
    const [x, y] = at(idx % nx, Math.floor(idx / nx));
    if (views[idx]) { views[idx].group.position.x = x; views[idx].group.position.y = y; }
    const t = flat(plane, DM_EMPTY, -5);
    t.position.x = x; t.position.y = y;
    return t;
  });
  const ring = (color, order, geo = frame) => { const m = flat(geo, color, order); m.visible = false; return m; };
  const tag = (cls) => { const o = viewer.textLabel('', new T.Vector3(), cls); o.center.set(0.5, 1); o.visible = false; return o; };
  dm3d = { nx, ny, at, tiles, views, top, cur: ring(0x131714, -8), best: ring(SIGNAL, -7), hover: ring(0x131714, -9, wide), curTag: tag('flag'), bestTag: tag('flag best'), hoverTag: tag('flag') };
  const home = data.y.at * nx + data.x.at, [hx, hy] = at(data.x.at, data.y.at);
  dm3d.cur.position.x = hx; dm3d.cur.position.y = hy; dm3d.cur.visible = true;
  dm3d.curTag.element.textContent = tr('当前设计'); dm3d.curTag.position.set(hx, hy, top + 0.06); dm3d.curTag.visible = true;
  dm3d.home = home;
  const x0 = at(0, 0)[0] + px / 2, y0 = at(0, 0)[1] - py / 2;
  data.x.values.forEach((v, i) => viewer.textLabel(fmt(v, 1), new T.Vector3(x0 + 0.05, at(i, 0)[1], 0), 'axl').center.set(0.5, 0));
  data.y.values.forEach((v, j) => viewer.textLabel(fmt(v, 1), new T.Vector3(at(0, j)[0], y0 - 0.06, 0), 'axl').center.set(1, 0.5));
  viewer.textLabel(tr`${dmShort(data.x)} <code>${data.x.name}</code>，${data.x.unit}`, new T.Vector3(x0 + 0.28, 0, 0), 'axt').center.set(0.5, 0);
  viewer.textLabel(tr`${dmShort(data.y)} <code>${data.y.name}</code>，${data.y.unit}`, new T.Vector3(-x0 - 0.12, y0 + 0.1, 0), 'axt y').center.set(1, 1);   // above the top of the y axis
  viewer.fit({ dir: [1, 0, 1.0], pad: 1.04, lift: 0.02, include: [new T.Vector3(x0 + 0.5, y0 - 0.45, 0), new T.Vector3(-x0 - 0.3, -y0 + 0.45, 0)] });
  status(RO ? tr('只读快照') : tr`${data.cells.length} 个设计，${Math.round(performance.now() - t0)} ms`);
  renderPanel();
}
async function dmXml(i) {
  if (S.dmap.data.baked) {                                     // MJCF lines, each cell stored as its difference from the first
    if (S.dmXml?.name !== S.name) { const m = await sget(`dmsim_${S.name}.json`); S.dmXml = { name: S.name, list: m.cells.map((c) => (c.all || m.base.map((l, k) => (k in c.at ? c.at[k] : l))).join('\n')) }; }
    return S.dmXml.list[i];
  }
  return (await api('/api/export', { ...req(), overrides: S.dmap.data.cells[i].overrides, format: 'mjcf' })).text;
}
async function runDesignMap() {
  const D = S.dmap, data = D.data;
  if (!data?.cells.length || D.busy) return;
  const run = ++dmRun, nx = data.x.values.length, home = data.y.at * nx + data.x.at;
  Object.assign(D, { busy: true, res: new Array(data.cells.length).fill(null), done: 0, k: null });
  renderPanel(); dmPaint(); status(tr('正在加载 MuJoCo'));
  try {
    const mj = await loadMujoco();
    const terrain = D.terrain ? await api('/api/terrain', { type: D.terrain, difficulty: 0.5, seed: 0 }) : null;
    if (run !== dmRun) return;                                 // the view was left while MuJoCo loaded
    const opts = { v: S.race.v, T: S.race.T, terrain };
    const k = flatStiffness(mj, await dmXml(home)) ?? 2;
    if (run !== dmRun) return;
    D.k = k;
    const far = (i) => Math.hypot(i % nx - data.x.at, Math.floor(i / nx) - data.y.at);
    const order = data.cells.map((_, i) => i).sort((a, b) => far(a) - far(b));      // outwards from the current design
    for (const i of order) {
      if (run !== dmRun) return;                               // left between two cells
      const xml = data.cells[i].scene ? await dmXml(i) : null;
      if (run !== dmRun) return;
      D.res[i] = xml ? trotTrial(mj, xml, { ...opts, k }) : { ok: false };
      D.done++;
      dmPaint();
      status(tr`设计空间 ${D.done} / ${order.length}`);
      await new Promise((r) => setTimeout(r, 0));                                    // let the page draw the cell
    }
    status(tr`设计空间图算完了，${order.length} 个设计`);
  } catch (e) { if (run === dmRun) { toast(tr`没有算完：${e.message || e}`, true); status(''); } }
  if (run === dmRun) { D.busy = false; renderPanel(); dmPaint(); }
}
// shade the tiles and the table from the results so far
function dmPaint() {
  const D = S.dmap, d = D.data;
  if (!d?.cells.length) return;
  const sc = dmScale(), m = dmMeasure(), best = D.busy ? -1 : dmBest(), res = D.res || [];
  const css = (r) => (!r ? DM_EMPTY : !r.ok || r.fell ? DM_FELL : (() => { const v = dmValue(r); return v == null || !sc ? DM_FELL : `rgb(${dmRgb((v - sc.lo) / (sc.hi - sc.lo)).join(',')})`; })());
  d.cells.forEach((c, i) => {
    const r = res[i], col = css(r), v = dmValue(r);
    if (dm3d) dm3d.tiles[i].material.color.set(col);
    const b = dmRefs?.cells[i];
    if (!b) return;
    const dark = v != null && sc && (v - sc.lo) / (sc.hi - sc.lo) > 0.52;
    b.style.background = r && (!r.ok || r.fell) ? '' : col;
    b.className = `${!r ? 'wait' : !r.ok || r.fell ? 'fell' : dark ? 'dark' : ''}${i === best ? ' best' : ''}${i === dm3d?.home ? ' cur' : ''}`.trim();
    b.textContent = !r ? '' : !r.ok ? tr('无') : r.fell ? tr('摔') : v == null ? tr('无') : v.toFixed(m[3]);
    b.setAttribute('aria-label', dmCellText(i));
  });
  if (dm3d) {
    dm3d.best.visible = dm3d.bestTag.visible = best >= 0;
    if (best >= 0) {
      const [x, y] = dm3d.at(best % dm3d.nx, Math.floor(best / dm3d.nx));
      dm3d.best.position.x = x; dm3d.best.position.y = y;
      dm3d.bestTag.element.textContent = `${D.metric === 'dist' ? tr('最远') : tr('最低')} ${dmValue(res[best]).toFixed(m[3])}${m[4]}`;
      dm3d.bestTag.position.set(x, y, dm3d.top + (best === dm3d.home ? 0.2 : 0.06));
    }
    viewer.dirty = true;
  }
  if (dmRefs?.legend) {
    dmRefs.legend.hidden = !sc;
    if (sc) { dmRefs.lo.textContent = `${sc.lo.toFixed(m[3])}${m[4]}`; dmRefs.hi.textContent = `${sc.cut ? '≥ ' : ''}${sc.hi.toFixed(m[3])}${m[4]}`; }
  }
  if (dmRefs?.sum) {
    const fell = res.filter((r) => r && r.ok && r.fell).length, home = res[dm3d?.home], hv = dmValue(home);
    const parts = [];
    if (best >= 0) {
      const nx = d.x.values.length;
      parts.push(tr`${m[1]}${D.metric === 'dist' ? tr('最大') : tr('最低')}的一格：${d.x.name} ${fmt(d.x.values[best % nx], 1)}、${d.y.name} ${fmt(d.y.values[Math.floor(best / nx)], 1)} ${d.y.unit}，${dmValue(res[best]).toFixed(m[3])}${m[4]}。`);
      parts.push(home ? (hv != null ? tr`当前设计 ${hv.toFixed(m[3])}${m[4]}。` : tr('当前设计在这段路上摔倒了。')) : '');
    }
    if (fell) parts.push(tr`${fell} 格摔倒。`);
    if (D.k && !D.busy) parts.push(tr`伺服刚度都用当前设计选出的 ${D.k} 倍。`);
    dmRefs.sum.textContent = parts.join('');
    dmRefs.sum.hidden = !parts.join('');
  }
}
function dmHover(i) {
  if (dmRefs?.read) dmRefs.read.textContent = i == null ? tr('把指针放到格子上看这一格的全部读数；点一下把这组尺寸带回编辑器。') : dmCellText(i);
  if (!dm3d) return;
  const r = i == null ? null : S.dmap.res?.[i], v = dmValue(r), m = dmMeasure();
  dm3d.hover.visible = i != null;
  dm3d.hoverTag.visible = i != null && !!r && i !== dm3d.home && i !== (S.dmap.busy ? -1 : dmBest());
  if (i != null) {
    const [x, y] = dm3d.at(i % dm3d.nx, Math.floor(i / dm3d.nx));
    dm3d.hover.position.x = x; dm3d.hover.position.y = y;
    dm3d.hoverTag.element.textContent = !r ? '' : !r.ok ? tr('建不出模型') : r.fell ? tr('摔倒') : v == null ? tr('无') : `${v.toFixed(m[3])}${m[4]}`;
    dm3d.hoverTag.position.set(x, y, dm3d.top + 0.06);
  }
  viewer.dirty = true;
}
function tabDesignMap(sc) {
  const D = S.dmap, d = D.data, out = [], again = () => showDesignMap().catch((e) => toast(e.message, true));
  dmRefs = null;
  if (!d?.cells.length) return [h('div', { class: 'note' }, RO ? tr('只读快照里没有这台机器人的设计空间图。') : tr('还没有生成。'))];
  const nx = d.x.values.length, ny = d.y.values.length;
  out.push(hint(tr`把两个尺寸各分成 ${nx} 档，其余参数不变，排出 ${nx * ny} 台 ${sc.label}。每台各建一个 MuJoCo 模型，用同一套对角小跑步态、同一个速度指令和同一组伺服增益跑一段，再按结果给格子上色。`));
  const tsel = h('select', { 'aria-label': tr('地形'), disabled: D.busy, onchange: () => { D.terrain = tsel.value; } }, ...DM_TERRAINS.map(([v, t]) => h('option', { value: v, selected: v === D.terrain }, v ? t : tr('平地'))));
  out.push(h('h3', {}, tr('试跑')), h('div', { class: 'inline' }, h('label', {}, tr('地形')), tsel),
    row({ label: tr('指令速度'), value: S.race.v, unit: 'm/s', min: 0.2, max: 1.0, step: 0.05, disabled: D.busy, onInput: (v) => { S.race.v = v; } }).el,
    row({ label: tr('时长'), value: S.race.T, unit: 's', min: 4, max: 20, step: 1, disabled: D.busy, onInput: (v) => { S.race.T = v; } }).el,
    h('div', { class: 'inline' }, D.busy ? h('button', { class: 'btn', onclick: () => { dmStop(); status(tr('已停止')); renderPanel(); dmPaint(); } }, tr('停止'))
      : h('button', { class: 'btn primary', onclick: () => runDesignMap() }, D.res ? tr('再算一次') : tr`开始算 ${nx * ny} 个设计`)));
  if (D.res) {
    const cells = [];
    const table = h('table', { class: `dmap n${nx}` });
    for (let j = ny - 1; j >= 0; j--) {
      const tr = h('tr', {}, h('th', { scope: 'row' }, fmt(d.y.values[j], 1)));
      for (let i = 0; i < nx; i++) {
        const idx = j * nx + i, b = h('button', { onclick: () => adopt(d.cells[idx]) });
        b.addEventListener('pointerenter', () => dmHover(idx)); b.addEventListener('focus', () => dmHover(idx));
        cells[idx] = b;
        tr.append(h('td', {}, b));
      }
      table.append(tr);
    }
    table.append(h('tr', {}, h('td', {}), ...d.x.values.map((v) => h('th', { scope: 'col' }, fmt(v, 1)))));
    table.addEventListener('pointerleave', () => dmHover(null));
    const lo = h('span', {}), hi = h('span', {}), legend = h('div', { class: 'dmlegend' }, lo, h('i', { style: `background: linear-gradient(90deg, ${DM_RAMP.map((c) => `rgb(${c.join(',')})`).join(',')})` }), hi, h('span', { class: 'fell' }, tr('摔倒')));
    const read = h('div', { class: 'note dmread' }), sum = h('div', { class: 'note' });
    dmRefs = { cells, legend, lo, hi, read, sum };
    out.push(h('h3', {}, tr('结果')), h('div', { class: 'inline' }, seg(DM_MEASURES.map((x) => [x[0], x[1]]), D.metric, (v) => { D.metric = v; dmPaint(); })),
      h('div', { class: 'dmwrap' }, h('div', { class: 'dmy' }, h('span', {}, tr`${d.y.name}，${d.y.unit}`)), table, h('div', { class: 'dmx' }, tr`${d.x.name}，${d.x.unit}`)),
      legend, read, sum,
      hint(tr('格子从浅灰到深灰，越深数值越大；摔倒的格子是灰色斜纹。黑框是当前设计，绿框是这一项最好的一格。这张图回答的是：尺寸变了以后，同一个控制器还能不能用、要花多少力气。')));
  }
  const pick = (label, cur, other, set) => { const el = h('select', { 'aria-label': label, disabled: RO || D.busy, onchange: () => { set(el.value); again(); } }, ...d.choices.filter((c) => c.name !== other).map((c) => h('option', { value: c.name, selected: c.name === cur }, tr`${dmShort(c)}（${c.name}）`))); return h('div', { class: 'inline' }, h('label', {}, label), el); };
  out.push(h('h3', {}, tr('网格')), pick(tr('横轴'), d.x.name, d.y.name, (v) => { D.px = v; }), pick(tr('纵轴'), d.y.name, d.x.name, (v) => { D.py = v; }),
    row({ label: tr('每边档数'), value: D.n, min: 3, max: 9, step: 2, disabled: RO || D.busy, onInput: (v) => { D.n = v; } }).el,
    row({ label: tr('范围：当前值上下'), value: D.spread * 100, unit: '%', min: 10, max: 50, step: 5, disabled: RO || D.busy, onInput: (v) => { D.spread = v / 100; } }).el,
    RO ? h('div', { class: 'note' }, tr('只读快照里带的是这一张图的 49 个模型。换轴、换档数要在本地运行编辑器。')) : h('div', { class: 'inline' }, h('button', { class: 'btn', disabled: D.busy, onclick: again }, tr('重新排'))));
  dmHover(null);
  return out;
}

// ---------------------------------------------------------------- modes and events
function setMode(m, run = true) {
  if (m !== 'edit' && S.sim.on) stopSim();
  disposeRace();
  dmLeave();
  S.mode = m;
  S.demo = false; viewer.demo = false;
  $('#btn-sim').hidden = m !== 'edit';
  document.querySelectorAll('.modes button').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.mode === m)));
  $('#titleblock').style.display = m === 'edit' ? '' : 'none';
  $('#legend').style.display = m === 'edit' && S.vis.sites ? '' : 'none';
  $('#pip').hidden = true; viewer.pip = null;
  S.tab = TABS[m][0][0];
  renderShelf();
  if (!run) return;
  if (m === 'lineup') showLineup().catch((e) => toast(e.message, true));
  else if (m === 'variations') showVariations().catch((e) => toast(e.message, true));
  else openRobot(S.name, { keep: true }).then(() => loadTerrain());
}
document.querySelectorAll('.modes button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));

viewer.onHover = (hit) => {
  const tip = $('#tip');
  if (S.mode === 'variations' && dm3d) { const i = hit ? dm3d.views.indexOf(hit.view) : -1; dmHover(i >= 0 ? i : null); }
  if (!hit) { tip.hidden = true; $('#view').style.cursor = ''; return; }
  tip.hidden = false;
  tip.style.left = `${hit.x + 14}px`; tip.style.top = `${hit.y + 14}px`;
  const extra = S.mode === 'lineup' ? hit.view.scene.label : '';
  tip.innerHTML = sim ? tr('点一下，朝镜头前方推它') : S.mode === 'edit' ? `<code>${hit.owner}</code>${ROLE_LABEL[hit.geom.role] || ''}` : `${extra || tr('点击带回编辑器')}`;
  $('#view').style.cursor = sim || hit.isJoint || S.mode !== 'edit' ? 'pointer' : '';
};
viewer.onPick = (hit) => {
  if (S.mode === 'lineup') { if (hit) { setMode('edit', false); openRobot(hit.view.scene.name); } return; }
  if (S.mode === 'variations') { if (hit?.view.data) adopt(hit.view.data); return; }
  if (sim) { if (hit) pushSim(null, hit.point); return; }
  if (!hit || !hit.isJoint) { if (S.sel) { S.sel = null; view.pinned = null; view.highlight(null); if (S.tab === 'joints') renderPanel(); } return; }
  S.sel = hit.owner; view.pinned = hit.owner; view.highlight(hit.owner);
  S.tab = 'joints';
  renderPanel();
};

// The export menu of the top bar: opens on its button, closes on a choice, a click elsewhere or Escape.
{
  const btn = $('#btn-export'), list = $('#export-list');
  const open = (on) => { list.hidden = !on; btn.setAttribute('aria-expanded', String(on)); };
  btn.addEventListener('click', () => open(list.hidden));
  list.addEventListener('click', () => open(false));
  document.addEventListener('pointerdown', (e) => { if (!list.hidden && !e.target.closest('#export-menu')) open(false); });
  document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && !list.hidden) { open(false); btn.focus(); } });
}
$('#btn-shot').addEventListener('click', () => download(`${S.mode === 'edit' ? exportName() : S.mode}.png`, viewer.snapshot()));
$('#btn-share').addEventListener('click', async () => {
  keepDesign(true);
  try { await navigator.clipboard.writeText(location.href); toast(tr('链接已复制，打开就是这台机器人')); } catch { toast(tr('地址栏里的地址就是这台机器人的链接')); }
});
$('#btn-mjcf').addEventListener('click', async () => {
  try { const r = await api('/api/export', { ...req(), format: 'mjcf', terrain: S.terrain.type ? S.terrain : null }); download(`${exportName()}.xml`, r.text, 'application/xml'); } catch (e) { toast(e.message, true); }
});
$('#btn-urdf').addEventListener('click', async () => {
  try { const r = await api('/api/export', { ...req(), format: 'urdf' }); download(`${exportName()}.urdf`, r.text, 'application/xml'); } catch (e) { toast(e.message, true); }
});
$('#btn-yaml').addEventListener('click', async () => {
  try {
    const r = await api('/api/export', { ...req(), format: 'yaml', rename: renamed() }); download(`${exportName()}.yaml`, r.text);
  } catch (e) { toast(e.message, true); }
});
$('#btn-save').addEventListener('click', async () => {
  const n = Object.keys(S.overrides).length + Object.keys(S.motors).length;
  if (!n) { toast(tr('没有改动需要保存')); return; }
  const as = prompt(tr('保存为哪个规格名？留原名会覆盖 robots/ 下的原文件。'), exportName());
  if (!as) return;
  try {
    const r = await api('/api/save', { ...req(), save_as: as === S.name ? null : as });
    toast(tr`已写入 ${r.saved}`);
    const list = await api('/api/robots'); S.robots = list.robots; S.lineup = null;
    S.overrides = {}; S.motors = {};
    openRobot(as.replace(/[^\w-]/g, '') || S.name).then(makePreviews);
  } catch (e) { toast(e.message, true); }
});
$('#btn-studio').addEventListener('click', async () => {
  try {
    status(tr('启动 Studio'));
    const r = await api('/api/studio', { ...req(), terrain: S.terrain.type ? S.terrain : null });
    window.open(r.url, '_blank');
    toast(tr`MuJoCo Studio 在 ${r.url}，模型文件 ${r.xml}`);
    status('');
  } catch (e) { toast(e.message, true); }
});

(async function start() {
  try {
    S.robots = (await api('/api/robots')).robots;
    api('/api/motors').then((r) => { S.library = r.motors; if (S.tab === 'motors') renderPanel(); }).catch(() => {});
    // The address says what to open: a design (#my=...), a robot of the library to start from, or a view. Without
    // one, the visitor's last design comes back, and a first visit starts a design on START.
    const want = decodeURIComponent(location.hash.slice(1));
    const asked = S.robots.find((r) => r.name === want);
    const first = asked || S.robots.find((r) => r.name === START) || S.robots[0];
    const last = designs.find((d) => d.id === store.get('bones.current', '') && S.robots.some((r) => r.name === d.base && !r.error));
    const linked = want.startsWith('my=') ? designFromLink(want.slice(3)) : null;
    document.querySelectorAll('.modes button').forEach((b) => b.setAttribute('aria-selected', String(b.dataset.mode === 'edit')));
    if (want === 'lineup' || want === 'variations') { S.name = first.name; S.design = { id: newId(), name: freshName(), named: false }; S.scene = await api('/api/build', req()); setMode(want); }
    else if (linked || (!asked && last)) await openDesign(linked || last);
    else await openRobot(first.name);
    makePreviews();
  } catch (e) { toast(tr`无法连接生成器：${e.message}`, true); }
})();
// ---------------------------------------------------------------- tour
// The page walks through its own features. Every stop sets the state it needs with the functions the controls
// call, so what is shown is the real thing and the visitor can stop the tour and carry on from any stop.
const TOUR_OFF = Symbol('tour stopped');
const tourIdle = () => !building && !pending;
function tourTools(tok) {
  const wait = (ms) => new Promise((res, rej) => {            // by the clock, not by ticks, so a slow frame does not stretch it
    let last = performance.now();
    const tick = () => {
      if (tok !== tour.tok) return rej(TOUR_OFF);
      const now = performance.now();
      if (!tour.paused) ms -= now - last;
      last = now;
      if (ms <= 0) res(); else setTimeout(tick, Math.min(50, ms));
    };
    tick();
  });
  const step = async (p) => { const v = await p; if (tok !== tour.tok) throw TOUR_OFF; return v; };   // a call of the page's own, dropped if the tour has moved on
  const until = async (test, cap) => {
    for (const t0 = performance.now(); !test() && performance.now() - t0 < cap;) await wait(60);
    await wait(0);
  };
  // move a slider a step at a time, as a hand would, and let each rebuild land before the next step
  const slide = async (r, to, n = 18) => {
    if (!r?.range || r.range.disabled || ST) return;                // a static copy shows prebuilt variants in place of live edits
    const from = +r.range.value;
    const fold = r.el.closest('details');
    if (fold) fold.open = true;
    if (!matchMedia('(max-width: 720px)').matches) r.el.scrollIntoView({ block: 'nearest' });   // on a phone the page itself scrolls: keep the view on screen
    for (let k = 1; k <= n; k++) {
      const e = k / n;
      r.range.value = from + (to - from) * e * e * (3 - 2 * e);
      r.range.dispatchEvent(new Event('input'));
      await until(tourIdle, 1500);
      await wait(35);
    }
  };
  // every stop starts from a clean slate: a stop left half way must not colour the next one
  const clear = () => {
    if (S.sim.on) stopSim();
    S.sim.gait = 'stand';
    S.demo = false; viewer.demo = false;
    Object.assign(S.vis, { sites: false, pip: false, frustum: false });
  };
  const edit = async (name, tab) => {
    clear();
    if (S.mode !== 'edit') setMode('edit', false);
    if (S.terrain.type) { S.terrain.type = ''; await step(loadTerrain()); }
    await step(openRobot(name));
    S.tab = tab; renderPanel();
  };
  const show = (mode) => {
    clear();
    Object.assign(S, { overrides: {}, motors: {}, preset: '', pose: {} });
    S.terrain.type = '';
    setMode(mode, false);
  };
  return { wait, step, until, slide, edit, show };
}
const TOUR = [
  { title: tr('电机'), text: tr('三个同轴圆柱：壳体、背部凸起、输出法兰，直径和高度都是参数。原点在安装面中心，绿杆显示转角。'),
    async run(t) {
      await t.edit('motor_demo', 'motors');
      S.vis.sites = true; applyVis();
      S.demo = true; viewer.demo = true;
      await t.wait(2200);
      const alias = Object.keys(S.scene.motors)[0], g = { ...S.scene.motors[alias].geometry };
      for (const [k, f] of [['d_body', 1.35], ['h_back', 2.4], ['d_flange', 1.7]]) {
        await t.slide(refs.motors[`${alias}.${k}`], g[k] * f); await t.wait(350);
        await t.slide(refs.motors[`${alias}.${k}`], g[k]);
      }
      S.motors = {};
      await t.wait(ST ? 3500 : 900);
    } },
  { title: tr('连杆和机身'), text: tr('大腿、小腿、机身的尺寸都是参数，改一个数，整机重新生成。'),
    textStatic: RO ? tr('大腿、小腿、机身的尺寸都是参数。只读预览页不能改尺寸，这里换着看预先生成的几个变体。') : tr('大腿、小腿、机身的尺寸都是参数，改一个数，整机重新生成。这里先看预先生成的几个变体。'),
    async run(t) {
      await t.edit('asimpledog', 'params');
      await t.wait(1300);
      if (ST) {
        const { variants } = await t.step(api('/api/variations', { ...req(), ...S.variation }));
        for (const v of variants.filter((x) => x.scene).slice(0, 6)) { await t.wait(0); applyScene(v.scene, false); await t.wait(900); }
        await t.edit('asimpledog', 'params');
      } else {
        for (const [k, f] of [['thigh_len', 1.3], ['shank_len', 0.75], ['hip_x', 1.25]]) {
          const v0 = +refs.params[k].range.value;
          await t.slide(refs.params[k], v0 * f); await t.wait(400);
          await t.slide(refs.params[k], v0);
        }
        S.overrides = {}; scheduleBuild();
        await t.until(tourIdle, 1500);
      }
      await t.wait(700);
    } },
  { title: tr('预设构型'), text: tr('asimpledog 的 8 个预设，是 HR 锁在不同角度的 8 种髋部布置。每个预设有自己的站立姿态。'),
    async run(t) {
      await t.edit('asimpledog', 'joints');
      await t.wait(900);
      for (const p of S.scene.presets.map((x) => x.name).concat('')) {
        S.preset = p; S.pose = {}; S.sel = null;
        await t.step(presetBuild());
        await t.wait(p ? 950 : 500);
      }
    } },
  { title: tr('对标机器人'), text: tr('9 台已有的机器人用同一套参数描述，按同一比例摆放，可以在参数化基本体和厂商外观之间切换。'),
    async run(t) {
      t.show('lineup');
      await t.step(showLineup());
      await t.wait(2600);                                     // the skin packs arrive a little after the scenes
      const fade = async (to) => {
        const r = $(`#panel input[aria-label="${tr('外观混合')}"]`);
        if (!r) return;
        const from = +r.value;
        for (let k = 1; k <= 24; k++) { const e = k / 24; r.value = from + (to - from) * e * e * (3 - 2 * e); r.dispatchEvent(new Event('input')); await t.wait(45); }
      };
      await fade(0); await t.wait(1500);
      await fade(1); await t.wait(1300);
    } },
  { title: tr('传感器和地形'), text: tr('机身上的 iPhone 17 Pro 有三个镜头的视场，小窗是镜头看到的画面。足端是球形触觉。地形生成器有 10 种类型。'),
    async run(t) {
      await t.edit('asimpledog', 'display');
      Object.assign(S.vis, { pip: true, frustum: true }); applyVis(); renderPanel();
      await t.wait(900);
      for (const ty of ['rough', 'stairs_up', 'stones', 'curriculum']) { S.terrain.type = ty; await t.step(loadTerrain()); renderPanel(); await t.wait(1400); }
      S.terrain.type = 'rough'; await t.step(loadTerrain());
      for (const c of ['ultrawide', 'tele', 'main']) { S.cam = c; setupPip(); renderPanel(); await t.wait(1200); }
    } },
  { title: tr('物理仿真'), text: tr('MuJoCo 4.2 直接在网页里跑。小跑步态读地形高度，这里是 asimpledog 上台阶。平时可以用 W A S D 开着走。'),
    async run(t) {
      await t.edit('asimpledog', 'sim');
      S.terrain.type = 'stairs_up'; await t.step(loadTerrain());
      await t.step(startSim());
      await t.until(() => !!sim && !S.sim.loading, 30000);
      await t.wait(1300);
      if (sim?.gait) { S.sim.gait = 'walk'; S.sim.v = 0.3; gaitCmd(); renderPanel(); }
      const until = (sim?.data.time ?? 0) + 8.5;              // by the simulation's clock, so a slow machine still sees the climb
      await t.until(() => !sim || sim.data.time >= until, 30000);
      stopSim();
      S.sim.gait = 'stand';
      S.terrain.type = ''; await t.step(loadTerrain());
    } },
  { title: tr('四足同场小跑'), text: tr('7 台四足各建一个模型，按同一个弗劳德数给速度指令，用同一套步态。跑完按运输成本排名。'),
    async run(t) {
      t.show('lineup');
      await t.step(showLineup());
      await t.wait(900);
      startRace('lineup');
      await t.until(() => S.raceResults?.kind === 'lineup', 90000);
      await t.wait(4000);
    } },
  { title: tr('设计空间图'), text: tr('大腿长 × 小腿长 49 个设计各跑 8 秒，按运输成本上色。所有格子用同一个控制器。'),
    async run(t) {
      const fresh = S.name === 'asimpledog' && S.scene?.name === 'asimpledog' && !S.preset && !Object.keys(S.overrides).length && !Object.keys(S.motors).length;
      S.varKind = 'map';
      t.show('variations');
      if (!fresh) { S.name = 'asimpledog'; S.scene = await t.step(api('/api/build', req())); renderShelf(); }
      Object.assign(S.dmap, { terrain: '', metric: 'cot' });
      await t.step(showVariations());
      await t.until(() => !!dm3d, 30000);
      await t.wait(1500);
      runDesignMap();
      await t.until(() => S.dmap.done > 0 && !S.dmap.busy, 180000);
      await t.wait(2600);
      for (const m of ['use', 'sway', 'cot']) { S.dmap.metric = m; renderPanel(); dmPaint(); await t.wait(1900); }
    } },
];
function tourBar() {
  const st = TOUR[tour.i];
  $('#tour-title').textContent = st.title;
  $('#tour-text').textContent = (ST && st.textStatic) || st.text;
  $('#tour-n').textContent = `${tour.i + 1} / ${TOUR.length}`;
  $('#tour-pause').textContent = tour.paused ? tr('继续') : tr('暂停');
  $('#tour-prev').disabled = tour.i === 0;
  $('#tourbar').classList.toggle('paused', tour.paused);
}
async function tourGo(i) {
  if (i < 0) return;
  if (i >= TOUR.length) { tourEnd(); toast(tr('导览结束。这一站的内容留在页面上，可以接着操作。')); return; }
  const tok = ++tour.tok, t = tourTools(tok);
  tour.i = i; tour.paused = false; tour.touched = false;
  tourBar();
  try {
    await TOUR[i].run(t);
    await t.wait(900);
  } catch (e) {
    if (e === TOUR_OFF) return;
    toast(tr`这一站没有演示成：${e.message || e}`, true);
    try { await t.wait(1500); } catch { return; }
  }
  tourGo(i + 1);
}
function tourStart() {
  if (tour.on) return;
  const dirty = Object.keys(S.overrides).length + Object.keys(S.motors).length > 0;
  tour.saved = { dirty, vis: { ...S.vis }, name: S.name, mode: S.mode, overrides: S.overrides, motors: S.motors, preset: S.preset, design: S.design,
    pose: S.pose, terrain: { ...S.terrain }, varKind: S.varKind, panel: fold.panel };
  fold.panel = true; applyFold();
  tour.on = true;
  document.body.classList.add('touring');
  $('#tourbar').hidden = false;
  setupPip();
  $('#btn-tour').setAttribute('aria-pressed', 'true');
  tourGo(0);
}
// Leave the view where the tour stands, without the tour's own edits. Sizes the visitor had changed before the
// tour come back with the view they were made in.
async function tourEnd() {
  if (!tour.on) return;
  const s = tour.saved;
  tour.tok++; tour.on = false; tour.paused = false; tour.saved = null;
  fold.panel = s.panel; applyFold();
  document.body.classList.remove('touring');
  $('#tourbar').hidden = true;
  setupPip();
  $('#btn-tour').setAttribute('aria-pressed', 'false');
  S.demo = false; viewer.demo = false;
  Object.assign(S.vis, s.vis); applyVis();
  if (!S.sim.on) S.sim.gait = 'stand';
  try {
    if (s.dirty) {
      if (S.sim.on) stopSim();
      Object.assign(S, { name: s.name, overrides: s.overrides, motors: s.motors, preset: s.preset, pose: s.pose, terrain: s.terrain, varKind: s.varKind, design: s.design });
      if (s.mode !== 'edit') S.scene = await api('/api/build', req());
      setMode(s.mode);
      toast(tr('已回到导览前的视图，改过的尺寸都还在。'));
    } else if (S.mode === 'edit' && !S.sim.on) {
      S.overrides = {}; S.motors = {};
      scheduleBuild(true);
    }
  } catch (e) { toast(e.message, true); }
}
$('#btn-tour').addEventListener('click', () => (tour.on ? tourEnd() : tourStart()));
$('#tour-exit').addEventListener('click', () => tourEnd());
$('#tour-next').addEventListener('click', () => tourGo(tour.i + 1));
$('#tour-prev').addEventListener('click', () => tourGo(tour.i - 1));
$('#tour-pause').addEventListener('click', () => {
  if (tour.paused && tour.touched) return tourGo(tour.i);     // the visitor changed things meanwhile: play this stop again from its start
  tour.paused = !tour.paused; tourBar();
});
// a real click on the controls means the visitor wants to drive: hold the tour until they say continue
document.addEventListener('pointerdown', (e) => {
  if (tour.on && e.isTrusted && e.target.closest('.panel, .shelf, .modes, .actions, .simbtn')) { tour.paused = true; tour.touched = true; tourBar(); }
}, true);
document.addEventListener('keydown', (e) => { if (tour.on && e.key === 'Escape') tourEnd(); });

window.__app = { S, viewer, setMode, openRobot, startSim, stopSim, gaitCmd, applyVis, tour, tourStart, tourEnd, tourGo, get sim() { return sim; }, get race() { return race; } };
