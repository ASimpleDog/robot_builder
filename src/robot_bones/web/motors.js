// The motor library as a page. Every motor file is a card with a picture drawn at one scale, the list can be filtered
// and sorted, and the selected motor gets a sheet: a view to turn, a side view with its dimensions, and its values.
import * as T from './lib/three-bundle.js';
import { LANG, localize, setLanguage, tr, translatePage } from './i18n.js';
import { BLUE, INK, ROLE_MAT, parseSkin } from './viewer.js';

const { OrbitControls, RoomEnvironment } = T;
const ST = window.__STATIC__ || null;
const $ = (s, r = document) => r.querySelector(s);
const fmt = (v, n = 2) => (Math.abs(v) >= 1000 || Number.isInteger(v) ? String(Math.round(v * 100) / 100) : (+v.toFixed(n)).toString());
const OUT = 0xe54728, BACK = 0x7e8792;            // the key point colours of the viewer's legend
const css = (c) => `#${c.toString(16).padStart(6, '0')}`;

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

translatePage();
{ // the language button names the other language, in that language
  const b = $('#btn-lang'), other = LANG === 'en' ? 'zh' : 'en';
  if (other === 'zh') { b.textContent = '中文'; b.lang = 'zh-CN'; b.title = '中文'; b.setAttribute('aria-label', '中文'); }
  b.addEventListener('click', () => setLanguage(other));
}
const DOCS = ST?.docs ? (ST.docs[LANG] || ST.docs.en) : null;   // inside the project site: the folder of the documentation
if (ST?.home) $('#brand').href = ST.home[LANG] || ST.home.en;
if (DOCS) { const a = $('#nav-docs'); a.href = `${DOCS}index.html`; a.hidden = false; }

const dia = (m) => Math.max(m.geometry.d_body, m.geometry.d_back, m.geometry.d_flange);
const len = (m) => m.geometry.h_back + m.geometry.h_body + m.geometry.h_flange;
const SORTS = [
  ['tau_peak', tr('峰值扭矩'), (m) => m.properties.tau_peak],
  ['mass', tr('质量'), (m) => m.properties.mass],
  ['density', tr('扭矩密度'), (m) => m.properties.tau_peak / m.properties.mass],
  ['diameter', tr('外径'), dia],
  ['length', tr('长度'), len],
  ['speed', tr('空载转速'), (m) => m.properties.speed_noload],
];
const GEOM = [
  ['d_body', tr('壳体直径')], ['h_body', tr('壳体高度')], ['d_back', tr('背部凸起直径')], ['h_back', tr('背部凸起高度')],
  ['d_flange', tr('输出法兰直径')], ['h_flange', tr('法兰凸出安装面')],
];
// how a motor with a mesh of the maker's model is drawn: the three cylinders, the mesh inside them, or the mesh alone
const LOOKS = [['plain', tr('简化')], ['both', tr('叠加')], ['real', tr('真实')]];
const S = { motors: [], usedBy: {}, robots: new Map(), pics: null, turner: null, sel: null, q: '', tau: '', mass: '', dia: '', vendor: '', sort: 'tau_peak', down: false,
  look: LOOKS.some((x) => x[0] === localStorage.getItem('bones-motor-look')) ? localStorage.getItem('bones-motor-look') : 'both', meshes: new Map() };

// ---------------------------------------------------------------- the motor in 3D
const material = (role) => {
  const d = ROLE_MAT[role];
  return new T.MeshStandardMaterial({ color: d.color, metalness: d.metalness ?? 0, roughness: d.roughness ?? 0.6, emissive: d.emissive ?? 0, emissiveIntensity: d.emissiveIntensity ?? 0 });
};

// The mesh of the maker's model, in the motor frame and in metres. One download for each motor; null without one.
function meshOf(m) {
  const name = m.file || m.name;
  if (!m.has_skin) return Promise.resolve(null);
  if (!S.meshes.has(name)) {
    const url = ST ? `${ST.base}motor_skin_${name}.bin` : `/api/motor_skin?name=${encodeURIComponent(name)}`;
    const p = fetch(url).then((r) => (r.ok ? r.arrayBuffer() : Promise.reject(new Error(String(r.status))))).then((buf) => {
      const pack = parseSkin(buf), c = pack.manifest.links.motor[0].rgba;
      const geo = pack.geos[0].scale(1000, 1000, 1000);
      geo.computeBoundingSphere();
      return { geo, color: new T.Color(c[0], c[1], c[2]) };
    });
    p.catch(() => S.meshes.delete(name));
    S.meshes.set(name, p);
  }
  return S.meshes.get(name).catch(() => null);
}

// A motor in its own frame, in mm: the origin is the centre of the mounting face, z is the axis towards the output and
// x points to the cable outlet. The outlet and the two marks have the sizes that shapes.py gives them.
// With `real`, the mesh of the maker's model, the look decides: the cylinders alone ('plain'), the mesh inside clear
// cylinders ('both') or the mesh alone ('real').
function motorModel(m, points = false, real = null, look = 'plain') {
  const g = m.geometry, d = g.d_body, model = new T.Group();
  if (!real) look = 'plain';
  const clear = look === 'both';
  const edge = new T.LineBasicMaterial({ color: INK, transparent: true, opacity: clear ? 0.55 : 0.4 });
  const add = (geo, role, x, z) => {
    if (look === 'real') { geo.dispose(); return; }
    const mat = material(role);
    // a clear cylinder lies on the faces of the real motor in places: the offset keeps the two from flickering
    if (clear) Object.assign(mat, { transparent: true, opacity: 0.2, depthWrite: false, roughness: 0.35, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 });
    const mesh = new T.Mesh(geo, mat);
    mesh.position.set(x, 0, z);
    mesh.renderOrder = clear ? 2 : 0;
    mesh.add(new T.LineSegments(new T.EdgesGeometry(geo, 30), edge));
    model.add(mesh);
  };
  if (real && look !== 'plain') {   // the geometry is shared by every picture of this motor: dispose() leaves it alone
    const mesh = new T.Mesh(real.geo, new T.MeshStandardMaterial({ color: real.color, metalness: 0.45, roughness: 0.5 }));
    mesh.userData.shared = true;
    model.add(mesh);
  }
  const cylinder = (dm, hgt, role, z) => { if (dm > 0 && hgt > 0) add(new T.CylinderGeometry(dm / 2, dm / 2, hgt, 72).rotateX(Math.PI / 2), role, 0, z); };
  cylinder(g.d_body, g.h_body, 'stator', -g.h_body / 2);
  cylinder(g.d_back, g.h_back, 'back', -g.h_body - g.h_back / 2);
  cylinder(g.d_flange, g.h_flange, 'flange', g.h_flange / 2);
  add(new T.BoxGeometry(0.10 * d, 0.20 * d, 0.44 * g.h_body), 'outlet', 0.53 * d, -0.62 * g.h_body);
  add(new T.BoxGeometry(0.05 * d, 0.06 * d, 0.20 * g.h_body), 'marker', d / 2, -0.10 * g.h_body);
  add(new T.BoxGeometry(0.18 * g.d_flange, 0.12 * g.d_flange, Math.max(g.h_flange, 2.4)), 'marker', g.d_flange / 2, g.h_flange / 2);
  if (points) {   // the three key points and the axis, drawn over the motor
    const back = -(g.h_body + g.h_back), L = len(m), r = Math.max(1.5, 0.02 * d);
    for (const [z, color] of [[back, BACK], [0, BLUE], [g.h_flange, OUT]]) {
      const dot = new T.Mesh(new T.SphereGeometry(r, 20, 12), new T.MeshBasicMaterial({ color, depthTest: false }));
      dot.position.z = z;
      dot.renderOrder = 5;
      model.add(dot);
    }
    const ends = [new T.Vector3(0, 0, back - 0.3 * L), new T.Vector3(0, 0, g.h_flange + 0.5 * L)];
    const axis = new T.Line(new T.BufferGeometry().setFromPoints(ends),
      new T.LineDashedMaterial({ color: INK, dashSize: 0.09 * L, gapSize: 0.04 * L, depthTest: false, transparent: true, opacity: 0.55 }));
    axis.computeLineDistances();
    axis.renderOrder = 4;
    model.add(axis);
  }
  // in the picture the axis lies along world x with the output to the front, and the cable outlet is on top
  model.quaternion.setFromRotationMatrix(new T.Matrix4().makeBasis(new T.Vector3(0, 0, 1), new T.Vector3(0, -1, 0), new T.Vector3(1, 0, 0)));
  model.position.x = (g.h_body + g.h_back - g.h_flange) / 2;   // the middle of the axis is at the origin
  return model;
}
function dispose(model) {
  model.traverse((o) => { if (!o.userData.shared) o.geometry?.dispose(); o.material?.dispose(); });
  model.removeFromParent();
}
function stage(renderer) {
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.95;
  const scene = new T.Scene();
  scene.environment = new T.PMREMGenerator(renderer).fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environmentIntensity = 0.5;
  scene.add(new T.HemisphereLight(0xffffff, 0xbcc3be, 0.6));
  const sun = new T.DirectionalLight(0xffffff, 1.9);
  sun.position.set(700, -500, 1100);
  scene.add(sun);
  return scene;
}
const EYE = (() => { const az = 0.72, el = 0.36; return new T.Vector3(Math.cos(el) * Math.cos(az), -Math.cos(el) * Math.sin(az), Math.sin(el)); })();

// The pictures of the cards, all with the same camera, so that a larger motor is larger in its card.
function painter() {
  const R = Math.max(...S.motors.map((m) => m.derived.envelope_radius)) * 1.2, w = 320, hgt = 240;   // room for the cable outlet
  const renderer = new T.WebGLRenderer({ antialias: true, alpha: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(2);
  renderer.setSize(w, hgt, false);
  const scene = stage(renderer), cam = new T.OrthographicCamera(-R * w / hgt, R * w / hgt, R, -R, 1, 6000);
  cam.up.set(0, 0, 1);
  cam.position.copy(EYE).multiplyScalar(2000);
  cam.lookAt(0, 0, 0);
  return {
    paint(m, real = null, look = 'plain') {
      const model = motorModel(m, false, real, look);
      scene.add(model);
      renderer.render(scene, cam);
      const url = renderer.domElement.toDataURL('image/webp', 0.9);
      dispose(model);
      return url;
    },
    close() { renderer.dispose(); renderer.forceContextLoss(); },
  };
}
// One picture of the three cylinders for each motor, drawn at once.
function pictures(motors) {
  const p = painter(), out = new Map(motors.map((m) => [m.name, p.paint(m)]));
  p.close();
  return out;
}
// The pictures with the maker's model come one at a time, as the meshes arrive, and replace the ones on the cards.
const REAL = { both: new Map(), real: new Map() };
const picOf = (m) => REAL[S.look]?.get(m.name) || S.pics?.get(m.name);
async function realPictures() {
  const look = S.look;
  if (!S.pics || look === 'plain') return;
  let p = null;
  for (const m of S.motors.filter((x) => x.has_skin && !REAL[look].has(x.name))) {
    const real = await meshOf(m);
    if (S.look !== look) break;
    if (!real || REAL[look].has(m.name)) continue;
    try { p ??= painter(); } catch { break; }
    REAL[look].set(m.name, p.paint(m, real, look));
    const img = document.querySelector(`.mcard[data-motor="${CSS.escape(m.name)}"] img`);
    if (img) img.src = REAL[look].get(m.name);
  }
  p?.close();
}
function setLook(look) {
  S.look = look;
  try { localStorage.setItem('bones-motor-look', look); } catch { /* private mode */ }
  renderList();
  renderSheet();
  realPictures();
}

// The view of the sheet: the selected motor, which a drag turns. It draws only when something changes.
class Turner {
  constructor(host) {
    this.host = host;
    const r = this.renderer = new T.WebGLRenderer({ antialias: true, alpha: true });
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    host.append(r.domElement);
    this.scene = stage(r);
    this.cam = new T.PerspectiveCamera(26, 4 / 3, 1, 8000);
    this.cam.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.cam, r.domElement);
    this.controls.enablePan = false;
    this.controls.addEventListener('change', () => this.draw());
    new ResizeObserver(() => this.fit()).observe(host);
  }
  // The cylinders are there at once; the maker's model joins them when it has arrived. The camera keeps its place
  // while the look of one motor changes.
  show(m, look) {
    const same = this.motor === m.name;
    this.motor = m.name;
    this.look = look;
    const put = (real) => {
      if (this.model) dispose(this.model);
      this.scene.add(this.model = motorModel(m, true, real, look));
      this.draw();
    };
    put(null);
    if (!same) {
      const far = m.derived.envelope_radius / Math.sin(T.MathUtils.degToRad(this.cam.fov / 2)) * 1.12;
      this.cam.position.copy(EYE).multiplyScalar(far);
      Object.assign(this.controls, { minDistance: far * 0.55, maxDistance: far * 2.4 });
      this.controls.target.set(0, 0, 0);
      this.controls.update();
    }
    this.fit();
    if (look !== 'plain') meshOf(m).then((real) => { if (real && this.motor === m.name && this.look === look) put(real); });
  }
  fit() {
    const w = this.host.clientWidth, hgt = this.host.clientHeight;
    if (!w || !hgt) return;
    this.renderer.setSize(w, hgt, false);
    this.cam.aspect = w / hgt;
    this.cam.updateProjectionMatrix();
    this.draw();
  }
  draw() { this.renderer.render(this.scene, this.cam); }
}

// ---------------------------------------------------------------- the motor as a drawing
// Side view with the six dimensions, the output to the right. `plain` gives the outline alone at `scale` px per mm
// (the picture of a card when the browser has no WebGL).
function drawing(m, plain = false, scale = 0) {
  const g = m.geometry, total = len(m), D = dia(m), f = (v) => v.toFixed(1);
  const W = plain ? 320 : 420, H = plain ? 240 : 300, cy = plain ? 120 : 130, room = plain ? W : 232;
  const s = scale || Math.min(room / total, 190 / D);
  const xb = (W - (plain ? 0 : 10) - total * s) / 2, x1 = xb + g.h_back * s, x0 = x1 + g.h_body * s, xo = x0 + g.h_flange * s;
  const top = cy - D * s / 2, bot = cy + D * s / 2;
  const rect = (x, w, d, cls) => (w > 0 && d > 0 ? `<rect class="solid ${cls}" x="${f(x)}" y="${f(cy - d * s / 2)}" width="${f(Math.max(w * s, 1))}" height="${f(d * s)}"/>` : '');
  const solids = rect(xb, g.h_back, g.d_back, 'back') + rect(x1, g.h_body, g.d_body, 'body') + rect(x0, g.h_flange, g.d_flange, 'flange');
  if (plain) return `<svg class="drawing" viewBox="0 0 ${W} ${H}" aria-hidden="true">${solids}</svg>`;
  const arrows = 'marker-start="url(#dim-arrow)" marker-end="url(#dim-arrow)"';
  // a length along the axis: two extension lines down from the part, the dimension line at y
  // A piece too short for arrows gets its text outside, on the side that `out` names (-1 left, 1 right).
  const along = (xa, xe, y, text, out = 1) => {
    const ext = `<path class="dim" d="M${f(xa)} ${f(bot + 3)}V${f(y + 4)}M${f(xe)} ${f(bot + 3)}V${f(y + 4)}"/>`;
    if (xe - xa >= 30) return `${ext}<path class="dim" d="M${f(xa)} ${f(y)}H${f(xe)}" ${arrows}/><text x="${f((xa + xe) / 2)}" y="${f(y - 4)}" text-anchor="middle">${text}</text>`;
    return out > 0 ? `${ext}<path class="dim" d="M${f(xa)} ${f(y)}H${f(xe + 12)}"/><text x="${f(xe + 16)}" y="${f(y + 4)}">${text}</text>`
      : `${ext}<path class="dim" d="M${f(xa - 12)} ${f(y)}H${f(xe)}"/><text x="${f(xa - 16)}" y="${f(y + 4)}" text-anchor="end">${text}</text>`;
  };
  // a diameter: two extension lines from the part to the dimension line at x. The text runs along the line on the
  // left side; on the right side, where the axis goes on, it stands above the axis.
  const across = (x, from, d, text, side) => {
    const ya = cy - d * s / 2, ye = cy + d * s / 2, over = x + 4 * side;
    return `<path class="dim" d="M${f(from)} ${f(ya)}H${f(over)}M${f(from)} ${f(ye)}H${f(over)}"/><path class="dim" d="M${f(x)} ${f(ya)}V${f(ye)}" ${arrows}/>`
      + (side < 0 ? `<text transform="translate(${f(x - 5)} ${f(cy)}) rotate(-90)" text-anchor="middle">${text}</text>` : `<text x="${f(x + 6)}" y="${f(Math.min(ya + 13, cy - 9))}">${text}</text>`);
  };
  const dot = (x, c) => `<circle cx="${f(x)}" cy="${cy}" r="3.4" fill="${css(c)}" stroke="#fff"/>`;
  const y1 = bot + 24, y2 = bot + 54, hasBack = g.h_back > 0 && g.d_back > 0;
  return `<svg class="drawing" viewBox="0 0 ${W} ${H}" role="img" aria-label="${tr('电机侧视图')}">
    <defs><marker id="dim-arrow" viewBox="0 0 8 8" refX="7.6" refY="4" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path class="arrow" d="M0 1.4 8 4 0 6.6z"/></marker></defs>
    ${solids}
    <path class="axis" d="M${f(xb - 12)} ${cy}H${f(xo + 52)}"/><path class="arrow" d="M${f(xo + 58)} ${cy}l-8 -3v6z"/><text x="${f(xo + 53)}" y="${cy + 15}" text-anchor="middle">z</text>
    <path class="face" d="M${f(x0)} ${f(top - 14)}V${f(bot + 3)}"/><text class="cjk" x="${f(x0)}" y="${f(top - 19)}" text-anchor="middle" style="fill:var(--blue)">${tr('安装面')}</text>
    ${hasBack ? across(xb - 16, xb, g.d_back, `Ø${fmt(g.d_back)}`, -1) : ''}${across(xb - (hasBack ? 42 : 16), x1, g.d_body, `Ø${fmt(g.d_body)}`, -1)}${across(xo + 20, xo, g.d_flange, `Ø${fmt(g.d_flange)}`, 1)}
    ${hasBack ? along(xb, x1, y1, fmt(g.h_back), -1) : ''}${along(x1, x0, y1, fmt(g.h_body))}${along(x0, xo, y1, fmt(g.h_flange))}${along(xb, xo, y2, fmt(total))}
    ${dot(xb, BACK)}${dot(x0, BLUE)}${dot(xo, OUT)}
  </svg>`;
}

// ---------------------------------------------------------------- the list
const matches = () => {
  const num = (t) => (t === '' || Number.isNaN(+t) ? null : +t), tau = num(S.tau), mass = num(S.mass), d = num(S.dia), q = S.q.trim().toLowerCase();
  const key = SORTS.find((x) => x[0] === S.sort)[2];
  return S.motors.filter((m) => (tau == null || m.properties.tau_peak >= tau) && (mass == null || m.properties.mass <= mass) && (d == null || dia(m) <= d)
    && (!S.vendor || m.vendor === S.vendor) && (!q || `${m.name} ${m.label} ${m.vendor}`.toLowerCase().includes(q)))
    .sort((a, b) => (key(a) - key(b)) * (S.down ? -1 : 1) || a.name.localeCompare(b.name));
};

function renderFilters() {
  const field = (label, input, unit) => h('label', {}, label, h('span', { class: 'field' }, input, unit ? h('span', { class: 'unit' }, unit) : null));
  const number = (key, label, unit) => field(label, h('input', { type: 'number', min: 0, step: 'any', value: S[key], oninput: (e) => { S[key] = e.target.value; renderList(); } }), unit);
  const pick = (key, options) => h('select', { onchange: (e) => { S[key] = e.target.value; renderList(); } },
    options.map(([value, text]) => h('option', { value, selected: S[key] === value }, text)));
  const vendors = [...new Set(S.motors.map((m) => m.vendor).filter(Boolean))].sort();
  const order = h('button', { class: 'order', type: 'button', onclick: () => { S.down = !S.down; order.textContent = S.down ? tr('从大到小') : tr('从小到大'); renderList(); } }, S.down ? tr('从大到小') : tr('从小到大'));
  $('#filters').replaceChildren(...[
    field(tr('搜索'), h('input', { type: 'search', value: S.q, placeholder: tr('型号或厂商'), oninput: (e) => { S.q = e.target.value; renderList(); } })),
    number('tau', tr('峰值扭矩 ≥'), 'N·m'), number('mass', tr('质量 ≤'), 'kg'), number('dia', tr('外径 ≤'), 'mm'),
    vendors.length > 1 ? field(tr('厂商'), pick('vendor', [['', tr('全部')], ...vendors.map((v) => [v, v])])) : null,
    field(tr('排序'), pick('sort', SORTS.map(([k, text]) => [k, text]))), order].filter(Boolean));
  $('#filters').onsubmit = (e) => e.preventDefault();
}

function renderList() {
  const list = matches(), scale = 116 / Math.max(...S.motors.map((m) => m.derived.envelope_radius));
  $('#count').textContent = `${tr`符合条件 ${list.length} / ${S.motors.length}`}${LANG === 'en' ? '. ' : '。'}${tr('图片按同一比例绘制。')}`;
  const cards = list.map((m) => {
    const p = m.properties, pic = picOf(m);
    return h('button', { class: 'mcard', type: 'button', 'data-motor': m.name, 'aria-current': String(m.name === S.sel), onclick: () => select(m.name) },
      pic ? h('span', { class: 'pic' }, h('img', { alt: '', src: pic })) : h('span', { class: 'pic', html: drawing(m, true, scale) }),
      h('span', { class: 'nm' }, m.label),
      h('span', { class: 'mt' }, h('span', {}, `${fmt(p.tau_peak)} N·m`), h('span', {}, `${fmt(p.mass, 3)} kg`)),
      h('span', { class: 'mt' }, `Ø${fmt(dia(m), 1)} × ${fmt(len(m), 1)} mm`));
  });
  const clear = () => { Object.assign(S, { q: '', tau: '', mass: '', dia: '', vendor: '' }); renderFilters(); renderList(); };
  $('#grid').replaceChildren(...(cards.length ? cards : [h('p', { class: 'empty' }, tr('没有符合条件的电机。'), h('button', { class: 'btn', type: 'button', onclick: clear }, tr('清除筛选')))]));
}

// ---------------------------------------------------------------- the sheet of one motor
function select(name) {
  S.sel = name;
  if (location.hash !== `#${name}`) history.replaceState(null, '', `#${name}`);
  for (const c of document.querySelectorAll('.mcard')) c.setAttribute('aria-current', String(c.dataset.motor === name));
  renderSheet();
}

function renderSheet() {
  const m = S.motors.find((x) => x.name === S.sel), sheet = $('#sheet');
  if (!m) { sheet.replaceChildren(); return; }
  const p = m.properties, d = m.derived, c = m.catalog || {};
  const cell = (k, v) => h('div', {}, h('small', {}, k), h('span', {}, v));
  const row = (k, v, code) => h('tr', {}, h('td', {}, k, code ? h('code', {}, code) : null), h('td', {}, v));
  const table = (...rows) => h('table', { class: 'kv' }, rows.filter(Boolean));
  const has = (k) => c[k] != null && c[k] !== '';
  const sheetRows = [
    has('voltage') ? row(tr('电压'), has('voltage_min') && has('voltage_max') ? tr`${fmt(c.voltage)} V（${fmt(c.voltage_min)} 到 ${fmt(c.voltage_max)} V）` : `${fmt(c.voltage)} V`) : null,
    has('kt') ? row(tr('转矩常数'), `${fmt(c.kt)} N·m/Arms`) : null,
    has('current_rated') ? row(tr('额定电流'), `${fmt(c.current_rated)} A`) : null,
    has('current_peak') ? row(tr('峰值电流'), `${fmt(c.current_peak)} A`) : null,
    has('poles') ? row(tr('极数'), String(c.poles)) : null,
    has('encoders') ? row(tr('编码器'), String(c.encoders)) : null,
    has('protection') ? row(tr('防护等级'), String(c.protection)) : null,
  ].filter(Boolean);
  const users = (S.usedBy[m.file || m.name] || []).map((n) => h('a', { href: `index.html#${n}` }, S.robots.get(n) || n));
  if (!S.turner && S.pics) { try { S.turner = new Turner(h('div', { class: 'view', role: 'img' })); } catch { S.pics = null; } }
  if (S.turner) S.turner.host.setAttribute('aria-label', tr`${m.label}，拖动可以转动`);
  // the three looks, for a motor that has a mesh of the maker's model
  const looks = S.turner && m.has_skin ? h('div', { class: 'looks', role: 'group', 'aria-label': tr('显示方式') },
    LOOKS.map(([key, text]) => h('button', { type: 'button', 'aria-pressed': String(S.look === key), onclick: () => setLook(key) }, text))) : null;
  sheet.replaceChildren(...[
    S.turner ? h('div', { class: 'viewbox' }, S.turner.host, looks) : null,
    h('div', { class: 'head' }, h('h2', {}, m.label), h('code', {}, m.file || m.name)),
    h('div', { class: 'cells' }, cell(tr('峰值扭矩'), `${fmt(p.tau_peak)} N·m`), cell(tr('额定扭矩'), `${fmt(p.tau_rated)} N·m`),
      cell(tr('空载转速'), `${fmt(p.speed_noload)} rpm`), cell(tr('质量'), `${fmt(p.mass, 3)} kg`)),
    h('h3', {}, tr('尺寸')),
    h('div', { html: drawing(m) }),
    h('div', { class: 'keys' }, [[BACK, tr('背面中心')], [BLUE, tr('安装面中心')], [OUT, tr('输出法兰外侧圆心')]].map(([color, text]) => h('span', {}, h('i', { style: `background:${css(color)}` }), text))),
    table(...GEOM.filter(([k]) => m.geometry[k] > 0).map(([k, text]) => row(text, `${fmt(m.geometry[k])} mm`, k)), row(tr('总长（背面到输出面）'), `${fmt(d.total_len)} mm`), row(tr('包络球半径'), `${fmt(d.envelope_radius, 1)} mm`)),
    h('h3', {}, tr('模型用到的数值')),
    table(row(tr('减速比'), `${fmt(p.gear_ratio)} : 1`), row(tr('转子惯量'), `${p.rotor_inertia.toExponential(2)} kg·m²`),
      row(tr('折算到输出端的转子惯量'), `${d.armature.toExponential(2)} kg·m²`), row(tr('阻尼'), `${fmt(p.damping, 4)} N·m·s/rad`),
      row(tr('摩擦损失'), `${fmt(p.frictionloss, 4)} N·m`), row(tr('扭矩密度'), `${fmt(p.tau_peak / p.mass, 1)} N·m/kg`)),
    sheetRows.length ? h('h3', {}, tr('数据手册')) : null,
    sheetRows.length ? table(...sheetRows) : null,
    h('h3', {}, tr('写进机器人文件')),
    h('pre', {}, `motors:\n  ${m.file || m.name}: {file: ${m.file || m.name}}`),
    users.length ? h('div', { class: 'users' }, tr('用它的机器人'), users) : h('div', { class: 'users' }),
  ].filter(Boolean));
  S.turner?.show(m, m.has_skin ? S.look : 'plain');
}

// ---------------------------------------------------------------- start
async function read(path, file) {
  const r = await fetch(ST ? `${ST.base}${file}` : path);
  if (!r.ok) throw new Error(`${path}: ${r.status}`);
  return r.json();
}
try {
  const [lib, index] = await Promise.all([read('/api/motors', 'motors.json'), read('/api/robots', 'robots.json').catch(() => ({ robots: [] }))]);
  S.motors = lib.motors;
  S.usedBy = lib.used_by || {};
  S.robots = new Map(localize(index).robots.map((r) => [r.name, r.label]));
  try { S.pics = pictures(S.motors); } catch { S.pics = null; }   // no WebGL: the cards show the side view
  const asked = decodeURIComponent(location.hash.slice(1));
  S.sel = S.motors.some((m) => m.name === asked) ? asked : null;
  renderFilters();
  renderList();
  if (!S.sel) S.sel = matches()[0]?.name ?? null;
  for (const c of document.querySelectorAll('.mcard')) c.setAttribute('aria-current', String(c.dataset.motor === S.sel));
  { // on a narrow screen the cards are a strip: bring the selected one into it
    const strip = $('#grid'), card = $('.mcard[aria-current="true"]');
    if (card && strip.scrollWidth > strip.clientWidth) strip.scrollLeft = card.offsetLeft - strip.offsetLeft - (strip.clientWidth - card.offsetWidth) / 2;
  }
  renderSheet();
  realPictures();
  window.addEventListener('hashchange', () => {   // a link to another motor of this page
    const name = decodeURIComponent(location.hash.slice(1));
    if (name !== S.sel && S.motors.some((m) => m.name === name)) select(name);
  });
  const folder = '<code>$BONES_HOME/motors/</code>', command = '<code>bones serve</code>';
  $('#adding').innerHTML = tr`自己的电机文件放进 ${folder}，用 ${command} 打开本页时会一起列出。`
    + (DOCS ? ` <a href="${DOCS}user/motors.html">${tr('电机文件怎么写')}</a>` : '');
} catch (e) {
  $('#grid').replaceChildren(h('p', { class: 'empty' }, tr`电机库没有读到：${e.message}`));
}
