// 3D view of generated robots. World frame: x forward, y left, z up (same as MuJoCo).
import * as T from './lib/three-bundle.js';
import { tr } from './i18n.js';

const { OrbitControls, RoomEnvironment, CSS2DRenderer, CSS2DObject, toCreasedNormals } = T;
T.Object3D.DEFAULT_UP.set(0, 0, 1);

// The colours are chosen in OKLCH (see style.css) and written here as sRGB, which is what three.js takes:
// ink oklch(0.20 0.010 152), paper oklch(0.965 0.005 152), green oklch(0.62 0.15 152), blue oklch(0.56 0.18 262).
export const INK = 0x131714, PAPER = 0xf1f4f2, SIGNAL = 0x259f56, BLUE = 0x356ddc;

export const ROLE_MAT = {
  stator: { color: 0x242725, metalness: 0.55, roughness: 0.48 },
  back: { color: 0x3b3e3c, metalness: 0.55, roughness: 0.5 },
  outlet: { color: 0x15161a, metalness: 0.2, roughness: 0.7 },
  flange: { color: 0xb8bcb9, metalness: 0.85, roughness: 0.28 },
  adapter: { color: 0xd1d5d2, metalness: 0.85, roughness: 0.34 },
  marker: { color: SIGNAL, emissive: SIGNAL, emissiveIntensity: 0.3, roughness: 0.5 },
  plate: { color: 0x259f56, metalness: 0.05, roughness: 0.62 },
  rod: { color: 0x259f56, metalness: 0.05, roughness: 0.62 },
  ball: { color: 0xb1dabb, roughness: 0.25, shell: true },
  body: { color: 0xe2e5e3, roughness: 0.6, shell: true },
  foot: { color: 0x1d1d20, roughness: 0.92 },
  joint: { color: 0x259f56, toon: true },
  limb: { color: 0xf5f7f6, toon: true },
  line: { color: INK, roughness: 0.8 },
  // the phone has the colours of the iMuninn model file
  phone: { color: 0x26262b, metalness: 0.5, roughness: 0.4 },
  lens: { color: 0x0d0d0f, metalness: 0.6, roughness: 0.2 },
};
export const ROLE_LABEL = {
  stator: tr('电机本体'), back: tr('背部凸起'), outlet: tr('出线口'), flange: tr('输出法兰'), adapter: tr('转接盘'), marker: tr('转动标记'),
  plate: tr('L 形板'), rod: tr('连杆'), ball: tr('包络球'), joint: tr('关节球'), limb: tr('连杆'), line: tr('连杆中心线'), body: tr('机身'), foot: tr('足端'), phone: tr('手机'), lens: tr('镜头'), skin: tr('外观'),
};
const OUTLINED = new Set(['joint', 'limb', 'line', 'foot']);     // smooth shapes that get an ink silhouette
const OUTLINE_PX = +(new URLSearchParams(location.search).get('ol') ?? 1.6);
const LOOK = new URLSearchParams(location.search).get('look') || 'toon';
let toonRamp = null;
function ramp() {
  if (!toonRamp) {
    toonRamp = new T.DataTexture(new Uint8Array([176, 176, 176, 255, 226, 226, 226, 255, 255, 255, 255, 255]), 3, 1, T.RGBAFormat);
    toonRamp.minFilter = toonRamp.magFilter = T.NearestFilter;
    toonRamp.needsUpdate = true;
  }
  return toonRamp;
}
const SITE_COLOR = { mount: BLUE, out: 0xe54728, back: 0x7e8792, foot: 0x259f56, imu: 0xd3a813, other: 0x7e8792 };
const GROUP_KEY = { 0: 'feet', 1: 'motors', 2: 'links', 3: 'skin', 4: 'accessories' };

function geoFor(g) {
  const [a, b, c] = g.size;
  if (g.type === 'sphere') return new T.SphereGeometry(a, 40, 24);
  if (g.type === 'capsule') return new T.CapsuleGeometry(a, 2 * b, 12, 32).rotateX(Math.PI / 2);
  if (g.type === 'cylinder') return new T.CylinderGeometry(a, a, 2 * b, 56, 1).rotateX(Math.PI / 2);
  if (g.type === 'ellipsoid') return new T.SphereGeometry(1, 32, 20).scale(a, b, c);
  return new T.BoxGeometry(2 * a, 2 * b, 2 * c);
}
const q4 = (q) => new T.Quaternion(q[1], q[2], q[3], q[0]);   // MuJoCo is w, x, y, z

export function parseSkin(buf) {
  const dv = new DataView(buf);
  const jl = dv.getUint32(8, true);
  const manifest = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 12, jl)).replace(/\0+$/, ''));
  const base = 12 + jl;
  const geos = manifest.meshes.map((e) => {
    const q = new Uint16Array(buf.slice(base + e.pos_off, base + e.pos_off + e.nv * 6));
    const pos = new Float32Array(e.nv * 3);
    for (let i = 0; i < e.nv * 3; i++) pos[i] = (q[i] / 65535) * e.size[i % 3] + e.min[i % 3];
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.BufferAttribute(pos, 3));
    const n = e.nf * 3;
    g.setIndex(new T.BufferAttribute(e.idx32 ? new Uint32Array(buf.slice(base + e.idx_off, base + e.idx_off + n * 4))
      : new Uint16Array(buf.slice(base + e.idx_off, base + e.idx_off + n * 2)), 1));
    return toCreasedNormals(g, Math.PI / 5);     // keep hard edges hard, smooth the rest
  });
  return { manifest, geos };
}

export class RobotView {
  constructor(scene, viewer) {
    this.scene = scene;
    this.viewer = viewer;
    this.group = new T.Group();
    this.group.position.z = scene.info.base_height;
    this.mats = new Map();
    this.hiMats = new Map();
    this.meshes = [];
    this.edges = [];
    this.skinMeshes = [];
    this.skinMix = 0;
    this.vis = { motors: true, links: true, feet: true, accessories: true, sites: true, frames: false, axes: true, edges: true, contact: false };
    this.bodies = scene.bodies.map((b) => {
      const g = new T.Group();
      g.name = b.name;
      g.userData.rest = { p: new T.Vector3(...b.pos), q: q4(b.quat) };
      return g;
    });
    scene.bodies.forEach((b, i) => (b.parent < 0 ? this.group : this.bodies[b.parent]).add(this.bodies[i]));
    this.joints = scene.joints.map((j) => ({
      ...j, axisV: new T.Vector3(...j.axis).normalize(), posV: new T.Vector3(...j.pos), q: j.init || 0,
    }));
    this.jointByName = new Map(this.joints.map((j) => [j.name, j]));
    this.jointNames = new Set([...scene.joints.map((j) => j.name), ...scene.locked.map((j) => j.name)]);
    for (const g of scene.geoms) this._addGeom(g);
    this._addHelpers();
    this.applyPose();
  }

  mat(role, rgba) {
    const key = role in ROLE_MAT ? role : `c${rgba.join(',')}`;
    if (!this.mats.has(key)) {
      const d = ROLE_MAT[role] || { color: new T.Color(rgba[0], rgba[1], rgba[2]), roughness: 0.6 };
      const { shell, toon, ...rest } = d;
      const m = toon && LOOK === 'toon' ? new T.MeshToonMaterial({ ...rest, gradientMap: ramp() })
        : new T.MeshStandardMaterial({ roughness: 0.7, metalness: 0, ...rest });
      if (role === 'ball') {            // glass: clear in the middle, denser towards the silhouette
        m.onBeforeCompile = (sh) => {
          sh.fragmentShader = sh.fragmentShader.replace('#include <opaque_fragment>',
            'diffuseColor.a *= mix(0.3, 3.2, pow(1.0 - abs(dot(normalize(normal), normalize(vViewPosition))), 2.2));\n#include <opaque_fragment>');
        };
      }
      m.userData.alpha = rgba[3] < 1 ? rgba[3] : 1;
      m.userData.shell = !!shell;
      this.mats.set(key, m);
    }
    return this.mats.get(key);
  }

  _addGeom(g) {
    if (g.type === 'plane' || g.type === 'hfield') return;
    const mesh = new T.Mesh(geoFor(g), this.mat(g.role, g.rgba));
    mesh.position.set(...g.pos);
    mesh.quaternion.copy(q4(g.quat));
    mesh.castShadow = !(g.role === 'ball' || g.role === 'body');
    mesh.receiveShadow = false;
    mesh.userData = { geom: g, view: this, kind: GROUP_KEY[g.group] || 'links' };
    if (g.role === 'ball' || g.role === 'body') mesh.renderOrder = 2;
    this.bodies[g.body].add(mesh);
    this.meshes.push(mesh);
    if (g.type === 'box' || g.type === 'cylinder') {
      const e = new T.LineSegments(new T.EdgesGeometry(mesh.geometry, 30), this.viewer.edgeMat);
      e.userData.kind = mesh.userData.kind;
      e.layers.set(1);
      mesh.add(e);
      this.edges.push(e);
    } else if (OUTLINED.has(g.role)) {
      const o = new T.Mesh(mesh.geometry, this.viewer.outlineMat);       // back faces pushed out along the normal
      o.userData.kind = mesh.userData.kind;
      o.layers.set(1);
      o.raycast = () => {};
      mesh.add(o);
      this.edges.push(o);
    }
  }

  _addHelpers() {
    const sc = this.scene;
    this.siteObjs = [];
    const sGeo = new T.SphereGeometry(1, 16, 12);
    for (const s of sc.sites) {
      if (s.kind === 'foot' || s.kind === 'other') continue;
      const m = new T.Mesh(sGeo, new T.MeshBasicMaterial({ color: SITE_COLOR[s.kind], depthTest: false, transparent: true }));
      m.scale.setScalar(s.kind === 'mount' ? 0.0052 : 0.004);
      m.position.set(...s.pos);
      m.renderOrder = 20;
      m.layers.set(1);
      m.userData.site = s;
      this.bodies[s.body].add(m);
      this.siteObjs.push(m);
    }
    // centre line through each motor (back -> output) and its frame at the mounting face
    const axPts = [], frPts = [], frCol = [];
    this.axisLines = [];
    this.frameLines = [];
    const frames = [...sc.joints.map((j) => [j.frame, j.motor]), ...sc.locked.map((j) => [j.frame, j.motor])];
    for (const [f, alias] of frames) {
      if (!f) continue;
      const mo = sc.motors[alias];
      const z = new T.Vector3(...f.z), x = new T.Vector3(...f.x), y = new T.Vector3().crossVectors(z, x);
      const p = new T.Vector3(...f.pos);
      const back = (mo.derived.stator_len + 18) * 1e-3, out = (mo.derived.out_offset + 22) * 1e-3;
      const line = new T.Line(new T.BufferGeometry().setFromPoints([p.clone().addScaledVector(z, -back), p.clone().addScaledVector(z, out)]),
        this.viewer.axisMat);
      line.computeLineDistances();
      line.layers.set(1);
      line.renderOrder = 15;
      this.bodies[f.body].add(line);
      this.axisLines.push(line);
      const L = Math.max(0.03, mo.geometry.d_body * 0.55e-3);
      const tri = new T.Group();
      [[x, 0xde3d34], [y, 0x259f56], [z, BLUE]].forEach(([d, c]) => {
        const arrow = new T.ArrowHelper(d, p, L, c, L * 0.22, L * 0.1);
        arrow.traverse((o) => { o.layers.set(1); o.renderOrder = 18; if (o.material) { o.material.depthTest = false; o.material.transparent = true; } });
        tri.add(arrow);
      });
      this.bodies[f.body].add(tri);
      this.frameLines.push(tri);
    }
    this.camObjs = (sc.cameras || []).map((c) => {
      const cam = new T.PerspectiveCamera(c.fovy, c.resolution[0] / c.resolution[1], 0.02, 60);
      cam.position.set(...c.pos);
      cam.quaternion.copy(q4(c.quat));
      this.bodies[c.body].add(cam);
      const d = 0.26, hh = Math.tan(T.MathUtils.degToRad(c.fovy / 2)) * d, hw = hh * cam.aspect;
      const o = [0, 0, 0], cs = [[-hw, -hh, -d], [hw, -hh, -d], [hw, hh, -d], [-hw, hh, -d]];
      const pts = [];
      cs.forEach((p, i) => { pts.push(...o, ...p, ...p, ...cs[(i + 1) % 4]); });
      const fr = new T.LineSegments(new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(pts, 3)),
        new T.LineBasicMaterial({ color: SIGNAL, transparent: true, opacity: 0.85 }));
      fr.layers.set(1);
      fr.visible = false;
      cam.add(fr);
      return { def: c, cam, frustum: fr };
    });
  }

  setSkin(pack) {
    for (const m of this.skinMeshes) m.removeFromParent();
    this.skinMeshes = [];
    if (!pack) return;
    const byName = new Map(this.bodies.map((b) => [b.name, b]));
    for (const [link, items] of Object.entries(pack.manifest.links)) {
      const body = byName.get(link);
      if (!body) continue;
      for (const it of items) {
        const c = it.rgba || [0.7, 0.7, 0.7, 1];
        const mat = new T.MeshStandardMaterial({ color: new T.Color(c[0], c[1], c[2]), metalness: 0.25, roughness: 0.55, transparent: true });
        const mesh = new T.Mesh(pack.geos[it.mesh], mat);
        mesh.position.set(...it.pos);
        mesh.quaternion.copy(q4(it.quat));
        mesh.castShadow = true;
        mesh.userData = { kind: 'skin', view: this, geom: { role: 'skin', owner: link, name: link } };
        body.add(mesh);
        this.skinMeshes.push(mesh);
      }
    }
    this.refresh();
  }

  // 0 = primitives only, 1 = skin only
  setSkinMix(m) { this.skinMix = this.skinMeshes.length ? m : 0; this.refresh(); }
  setVis(v) { Object.assign(this.vis, v); this.refresh(); }

  refresh() {
    const mx = this.vis.contact ? 0 : this.skinMix, prim = mx <= 0.5 ? 1 : 1 - (mx - 0.5) * 2, skin = mx <= 0.5 ? 0.9 * mx : 0.45 + (mx - 0.5) * 1.1;
    for (const m of this.mats.values()) {
      const a = m.userData.alpha * prim;
      m.opacity = a;
      m.transparent = a < 0.999;
      m.depthWrite = !m.userData.shell && a > 0.6;
      m.needsUpdate = true;
    }
    for (const m of this.hiMats.values()) { m.opacity = Math.max(0.35, m.userData.alpha * prim); }
    for (const mesh of this.meshes) {
      // vis.contact leaves only the shapes that collide: the glass balls and the marks on the motors are pictures
      mesh.visible = this.vis[mesh.userData.kind] !== false && prim > 0.02 && !(this.vis.contact && !mesh.userData.geom.contact);
      mesh.castShadow = mesh.visible && prim > 0.5 && !(mesh.userData.geom.role === 'ball' || mesh.userData.geom.role === 'body');
    }
    for (const e of this.edges) e.visible = this.vis.edges && prim > 0.3;
    for (const s of this.skinMeshes) {
      s.visible = skin > 0.02;
      s.material.opacity = skin;
      s.material.depthWrite = skin > 0.6;
      s.castShadow = skin > 0.5;
    }
    const hs = this.vis.motors !== false;
    for (const s of this.siteObjs) s.visible = this.vis.sites && (hs || s.userData.site.kind === 'imu');
    for (const l of this.axisLines) l.visible = this.vis.axes && this.vis.sites && hs;
    for (const f of this.frameLines) f.visible = this.vis.frames && hs;
    this.viewer.dirty = true;
  }

  setJoint(name, q) { const j = this.jointByName.get(name); if (j) { j.q = q; this.viewer.dirty = true; this._pose = true; } }
  pose() { return Object.fromEntries(this.joints.map((j) => [j.name, j.q])); }
  setPose(p) { for (const j of this.joints) if (p && j.name in p) j.q = clampQ(j, p[j.name]); this.applyPose(); }
  home() { for (const j of this.joints) j.q = j.init || 0; this.applyPose(); }

  applyPose() {
    const R = new T.Quaternion(), v = new T.Vector3();
    this.bodies.forEach((b) => { b.position.copy(b.userData.rest.p); b.quaternion.copy(b.userData.rest.q); });
    for (const j of this.joints) {
      const b = this.bodies[j.body], rest = b.userData.rest;
      R.setFromAxisAngle(j.axisV, j.q);
      v.copy(j.posV).sub(j.posV.clone().applyQuaternion(R)).applyQuaternion(rest.q);
      b.position.copy(rest.p).add(v);
      b.quaternion.copy(rest.q).multiply(R);
    }
    this._pose = false;
    this.viewer.dirty = true;
  }

  highlight(owner) {
    if (this._hi === owner) return;
    this._hi = owner;
    for (const mesh of this.meshes) {
      const g = mesh.userData.geom, base = this.mat(g.role, g.rgba);
      if (owner && g.owner === owner) {
        if (!this.hiMats.has(base)) {
          const m = base.clone();
          m.userData = { ...base.userData };
          m.emissive = new T.Color(SIGNAL);
          m.emissiveIntensity = g.role === 'marker' ? 0.9 : 0.42;
          this.hiMats.set(base, m);
        }
        const hm = this.hiMats.get(base);
        hm.opacity = Math.max(0.35, base.opacity); hm.transparent = base.transparent; hm.depthWrite = base.depthWrite;
        mesh.material = hm;
      } else mesh.material = base;
    }
    this.viewer.dirty = true;
  }

  // world positions (mm, relative to the robot base at z = 0 on the ground) of this joint's three key points
  keypoints(name) {
    this.group.updateMatrixWorld(true);
    const out = {};
    const inv = new T.Matrix4().makeTranslation(-this.group.position.x, -this.group.position.y, 0);
    for (const s of this.siteObjs) {
      const n = s.userData.site.name;
      if (n === `${name}_mount` || n === `${name}_out` || n === `${name}_back`) {
        const p = s.getWorldPosition(new T.Vector3()).applyMatrix4(inv);
        out[s.userData.site.kind] = [p.x * 1e3, p.y * 1e3, p.z * 1e3];
      }
    }
    return out;
  }

  dispose() {
    this.group.removeFromParent();
    this.group.traverse((o) => { if (o.geometry && !o.userData?.keepGeo && o.userData?.kind !== 'skin') o.geometry.dispose(); });
    for (const m of this.mats.values()) m.dispose();
    for (const m of this.hiMats.values()) m.dispose();
    for (const el of this.labels || []) el.removeFromParent();
  }
}

function clampQ(j, q) { return j.range ? Math.min(j.range[1], Math.max(j.range[0], q)) : q; }

export class Viewer {
  constructor(el) {
    this.el = el;
    this.views = [];
    this.dirty = true;
    this.demo = false;
    this.pip = null;
    this.onPick = () => {};
    this.onHover = () => {};
    const r = this.renderer = new T.WebGLRenderer({ antialias: true, alpha: false, preserveDrawingBuffer: true });
    r.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    r.shadowMap.enabled = true;
    // PCF: only the casters are drawn into the shadow map. With VSM every receiver is drawn too, and the ground then
    // shades itself in stripes on GPUs that cut the 16-bit float depth short (seen on a Mac, not in software rendering).
    r.shadowMap.type = T.PCFShadowMap;
    r.toneMapping = T.ACESFilmicToneMapping;
    r.toneMappingExposure = 0.95;
    r.setClearColor(PAPER);
    el.appendChild(r.domElement);
    this.labelRenderer = new CSS2DRenderer();
    this.labelRenderer.domElement.className = 'label-layer';
    el.appendChild(this.labelRenderer.domElement);

    const s = this.scene = new T.Scene();
    s.background = new T.Color(PAPER);
    const pm = new T.PMREMGenerator(r);
    s.environment = pm.fromScene(new RoomEnvironment(), 0.04).texture;
    s.environmentIntensity = 0.5;
    s.add(new T.HemisphereLight(0xffffff, 0xbcc3be, 0.6));
    const sun = this.sun = new T.DirectionalLight(0xffffff, 1.9);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.bias = -0.0002;
    sun.shadow.radius = 3;
    s.add(sun, sun.target);

    this.camera = new T.PerspectiveCamera(32, 1, 0.01, 400);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(1.6, -1.9, 1.1);
    this.camera.layers.enable(1);
    this.controls = new OrbitControls(this.camera, r.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.12;
    this.controls.maxPolarAngle = Math.PI * 0.53;
    this.controls.addEventListener('change', () => { this.dirty = true; });

    this.edgeMat = new T.LineBasicMaterial({ color: INK, transparent: true, opacity: 0.38 });
    // ink silhouette: back faces pushed out along the normal by a constant number of pixels
    this.outlineMat = new T.ShaderMaterial({
      side: T.BackSide,
      uniforms: { ink: { value: new T.Color(INK) }, k: { value: 0.002 } },
      vertexShader: 'uniform float k; void main(){ vec4 mv = modelViewMatrix * vec4(position, 1.0); mv.xyz += normalize(normalMatrix * normal) * k * -mv.z; gl_Position = projectionMatrix * mv; }',
      fragmentShader: 'uniform vec3 ink;\nvoid main(){ gl_FragColor = vec4(ink, 1.0);\n#include <colorspace_fragment>\n}',
    });
    this.axisMat = new T.LineDashedMaterial({ color: INK, dashSize: 0.012, gapSize: 0.006, transparent: true, opacity: 0.7, depthTest: false });
    this._ground();
    this.root = new T.Group();
    s.add(this.root);

    this.ray = new T.Raycaster();
    this.ray.layers.set(0);
    this.ptr = new T.Vector2();
    let down = null;
    r.domElement.addEventListener('pointermove', (e) => { this._ptrEvt = e; this._hoverPending = true; });
    r.domElement.addEventListener('pointerleave', () => { this._setHover(null); this.onHover(null); });
    r.domElement.addEventListener('pointerdown', (e) => { down = [e.clientX, e.clientY]; });
    r.domElement.addEventListener('pointerup', (e) => {
      if (down && Math.hypot(e.clientX - down[0], e.clientY - down[1]) < 4) this.onPick(this._pick(e));
      down = null;
    });
    this._ro = new ResizeObserver(() => this.resize());
    this._ro.observe(el);
    this.resize();
    this.clock = new T.Timer();
    const loop = () => { this._frame(); this._raf = requestAnimationFrame(loop); };
    loop();
  }

  // stop drawing and give the WebGL context back (a viewer that made the previews of the robot list)
  dispose() {
    cancelAnimationFrame(this._raf);
    this._ro.disconnect();
    this.clear();
    this.controls.dispose();
    this.renderer.dispose();
    this.renderer.forceContextLoss();
    this.renderer.domElement.remove();
    this.labelRenderer.domElement.remove();
  }

  _ground() {
    const mat = new T.ShaderMaterial({
      transparent: true, depthWrite: false,
      uniforms: { ink: { value: new T.Color(0x99a19b) }, centre: { value: new T.Vector3() }, radius: { value: 6 } },
      vertexShader: 'varying vec3 wp; void main(){ vec4 w = modelMatrix * vec4(position,1.0); wp = w.xyz; gl_Position = projectionMatrix * viewMatrix * w; }',
      fragmentShader: `varying vec3 wp; uniform vec3 ink; uniform vec3 centre; uniform float radius;
        float grid(vec2 p, float s){ vec2 q = p / s; vec2 w = max(fwidth(q), vec2(1e-5)); vec2 g = abs(fract(q - 0.5) - 0.5) / w;
          float l = 1.0 - min(min(g.x, g.y), 1.0); return l * (1.0 - smoothstep(0.25, 0.6, max(w.x, w.y))); }
        void main(){ float a = max(grid(wp.xy, 0.1) * 0.22, grid(wp.xy, 1.0) * 0.6);
          float f = 1.0 - smoothstep(radius * 0.45, radius, distance(wp.xy, centre.xy));
          gl_FragColor = vec4(ink, a * f); }`,
    });
    this.grid = new T.Mesh(new T.PlaneGeometry(400, 400), mat);
    this.grid.renderOrder = -2;
    this.shadowPlane = new T.Mesh(new T.PlaneGeometry(400, 400), new T.ShadowMaterial({ opacity: 0.2 }));
    this.shadowPlane.receiveShadow = true;
    this.shadowPlane.position.z = -0.0005;
    this.shadowPlane.renderOrder = -1;
    this.scene.add(this.grid, this.shadowPlane);
  }

  resize() {
    const w = this.el.clientWidth || 800, h = this.el.clientHeight || 600;
    this.renderer.setSize(w, h);
    this.labelRenderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.outlineMat.uniforms.k.value = OUTLINE_PX * 2 * Math.tan(this.camera.fov * Math.PI / 360) / h;
    this.dirty = true;
  }

  clear() {
    for (const v of this.views) v.dispose();
    this.views = [];
    for (const o of this.extras || []) { o.removeFromParent(); o.traverse?.((x) => x.element?.remove()); }
    this.extras = [];
    this.pip = null;
    this.dirty = true;
  }

  add(scene, { x = 0, y = 0, label = null, pose = null, data = null } = {}) {
    const v = new RobotView(scene, this);
    v.group.position.x = x; v.group.position.y = y;
    v.data = data;
    if (pose) v.setPose(pose);
    this.root.add(v.group);
    this.views.push(v);
    if (label) {
      const d = document.createElement('div');
      d.className = 'tag';
      d.innerHTML = label;
      const o = new CSS2DObject(d);
      o.position.set(x + (scene._tagDx || 0), y, 0);
      o.center.set(0.5, 0);
      this.scene.add(o);
      this.extras.push(o);
      v.tag = d;
    }
    this.dirty = true;
    return v;
  }

  addExtra(obj) { this.scene.add(obj); (this.extras ||= []).push(obj); this.dirty = true; return obj; }
  textLabel(html, pos, cls = 'tag') {
    const d = document.createElement('div');
    d.className = cls; d.innerHTML = html;
    const o = new CSS2DObject(d);
    o.position.copy(pos);
    return this.addExtra(o);
  }

  // vertical ruler with decimetre ticks, like the scale bar on a drawing
  ruler(x, y, height) {
    const pts = [x, y, 0, x, y, height];
    for (let i = 0; i <= Math.round(height * 10); i++) {
      const w = i % 5 === 0 ? 0.07 : 0.035;
      pts.push(x, y, i / 10, x, y + w, i / 10);
      if (i % 5 === 0) this.textLabel(`${(i / 10).toFixed(1)} m`, new T.Vector3(x, y + 0.1, i / 10), 'tick');
    }
    const l = new T.LineSegments(new T.BufferGeometry().setAttribute('position', new T.Float32BufferAttribute(pts, 3)),
      new T.LineBasicMaterial({ color: INK }));
    l.layers.set(1);
    return this.addExtra(l);
  }

  // Stand robots side by side at one scale: in two rows when there are more than four, the shorter half in front
  // and the taller half behind, with a height ruler beside them. `tag(scene)` is the HTML of the name under a robot.
  // Gives { sc, v, box, w, tag } for each scene; `box` is the robot's box before it was moved to its place.
  lineup(scenes, tag, vis = {}) {
    const items = scenes.map((sc) => {
      const v = this.add(sc, { data: sc });
      v.setVis({ sites: false, frames: false, ...vis });
      const box = new T.Box3().setFromObject(v.group);
      return { sc, v, box, w: box.max.y - box.min.y };
    });
    const byH = [...items].sort((a, b) => a.box.max.z - b.box.max.z);
    const nFront = items.length > 4 ? Math.ceil(items.length / 2) : items.length;
    const rows = [items.filter((it) => byH.indexOf(it) < nFront), items.filter((it) => byH.indexOf(it) >= nFront)];
    let maxH = 0, minY = 0;
    rows.forEach((row, ri) => {
      const gap = 0.42, x = rows[1].length ? (ri === 0 ? 1.0 : -1.25) : 0;
      const total = row.reduce((t, it) => t + it.w, 0) + gap * (row.length - 1);
      let y = -total / 2;
      minY = Math.min(minY, y);
      for (const it of row) {
        const cy = y + it.w / 2;
        it.v.group.position.set(x - (it.box.max.x + it.box.min.x) / 2, cy - (it.box.max.y + it.box.min.y) / 2, it.v.group.position.z);
        it.tag = this.textLabel(tag(it.sc), new T.Vector3(x + (it.box.max.x - it.box.min.x) / 2 + 0.1, cy, 0), 'tag pick');
        it.tag.center.set(0.5, 0);
        y += it.w + gap;
        maxH = Math.max(maxH, it.box.max.z);
      }
    });
    this.ruler(rows[1].length ? -1.25 : 0, minY - 0.45, Math.ceil(maxH * 2) / 2);
    return items;
  }

  setTerrain(t) {
    if (this.terrain) { this.terrain.geometry.dispose(); this.terrain.removeFromParent(); this.terrain = null; }
    this.grid.visible = this.shadowPlane.visible = !t;
    if (!t) { this.dirty = true; return; }
    const raw = Uint8Array.from(atob(t.heights), (c) => c.charCodeAt(0));
    const hts = new Int16Array(raw.buffer);
    const geo = new T.PlaneGeometry(t.size[0], t.size[1], t.ncol - 1, t.nrow - 1);
    const pos = geo.attributes.position;
    for (let iy = 0; iy < t.nrow; iy++) for (let ix = 0; ix < t.ncol; ix++)
      pos.setZ(iy * t.ncol + ix, hts[(t.nrow - 1 - iy) * t.ncol + ix] * 1e-3);
    geo.computeVertexNormals();
    const mat = new T.MeshStandardMaterial({ color: 0x9ca49e, roughness: 1, metalness: 0, flatShading: true, envMapIntensity: 0.25 });
    mat.onBeforeCompile = (sh) => {
      sh.vertexShader = sh.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vWp;')
        .replace('#include <begin_vertex>', '#include <begin_vertex>\nvWp = (modelMatrix * vec4(transformed, 1.0)).xyz;');
      sh.fragmentShader = sh.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vWp;')
        .replace('#include <color_fragment>', `#include <color_fragment>
          float zq = (vWp.z + 0.025) / 0.05; float zw = max(fwidth(zq), 1e-4);
          float c1 = (1.0 - min(abs(fract(zq - 0.5) - 0.5) / zw, 1.0)) * (1.0 - smoothstep(0.2, 0.55, zw));
          vec2 gq = vWp.xy; vec2 gw = max(fwidth(gq), vec2(1e-4)); vec2 gg = abs(fract(gq - 0.5) - 0.5) / gw;
          float c2 = (1.0 - min(min(gg.x, gg.y), 1.0)) * (1.0 - smoothstep(0.2, 0.55, max(gw.x, gw.y)));
          float lift = clamp(vWp.z * 0.22, -0.16, 0.10);
          diffuseColor.rgb = diffuseColor.rgb + lift;
          diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.16, 0.22, 0.30), max(c1 * 0.45, c2 * 0.6));`);
    };
    this.terrain = new T.Mesh(geo, mat);
    this.terrain.position.set(t.origin[0], t.origin[1], 0);
    this.terrain.receiveShadow = true;
    this.terrain.layers.enable(1);
    this.scene.add(this.terrain);
    this.dirty = true;
  }

  bounds() {
    const box = new T.Box3();
    this.root.updateMatrixWorld(true);
    for (const v of this.views) if (v.group.visible) for (const m of [...v.meshes, ...v.skinMeshes]) if (m.visible) box.expandByObject(m);
    if (box.isEmpty()) box.set(new T.Vector3(-0.3, -0.3, 0), new T.Vector3(0.3, 0.3, 0.5));
    return box;
  }

  // place the camera along ``dir`` so every corner of the scene's bounding box is inside the view
  // ``include``: extra points (T.Vector3) that must be in the view too, such as a target away from the robot
  fit({ dir = [1.55, -1.9, 0.95], immediate = false, pad = 1.14, lift = 0.14, include = [] } = {}) {
    const box = this.bounds();
    for (const p of include) box.expandByPoint(p);
    const c = box.getCenter(new T.Vector3()), sz = box.getSize(new T.Vector3());
    const d = new T.Vector3(...dir).normalize();
    const right = new T.Vector3().crossVectors(new T.Vector3(0, 0, 1), d).normalize(), up = new T.Vector3().crossVectors(d, right);
    const tv = Math.tan(T.MathUtils.degToRad(this.camera.fov) / 2), th = tv * this.camera.aspect;
    let dist = 0.2;
    for (const sx of [-0.5, 0.5]) for (const sy of [-0.5, 0.5]) for (const szz of [-0.5, 0.5]) {
      const r = new T.Vector3(sx * sz.x, sy * sz.y, szz * sz.z);
      const along = r.dot(d);
      dist = Math.max(dist, Math.abs(r.dot(right)) / th + along, Math.abs(r.dot(up)) / (tv * (1 - lift)) + along);
    }
    dist *= pad;
    const rad = 0.5 * sz.length();
    c.addScaledVector(up, -lift * dist * tv);
    const to = { pos: c.clone().addScaledVector(d, dist), tgt: c.clone() };
    this._light(box.getCenter(new T.Vector3()), rad);
    this.grid.material.uniforms.centre.value.copy(c);
    this.grid.material.uniforms.radius.value = Math.max(4, rad * 5);
    if (immediate || matchMedia('(prefers-reduced-motion: reduce)').matches) {
      this.camera.position.copy(to.pos); this.controls.target.copy(to.tgt); this.controls.update(); this.dirty = true;
      return;
    }
    this._tween = { t: 0, from: { pos: this.camera.position.clone(), tgt: this.controls.target.clone() }, to };
  }

  // keep the shadow frustum and the grid fade centred on a robot that moves (simulation)
  track(c) {
    if (!this._lc || this._lc.distanceTo(c) > 0.3 * this._lr) this._light(c, this._lrad ?? 0.5);
    this.grid.material.uniforms.centre.value.copy(c);
  }

  _light(c, rad) {
    const sun = this.sun, R = Math.max(0.6, rad * 1.25);
    this._lc = c.clone(); this._lrad = rad; this._lr = R;
    sun.target.position.copy(c);
    sun.position.copy(c).add(new T.Vector3(0.9, -1.4, 3.2).multiplyScalar(R));
    const cam = sun.shadow.camera;
    cam.left = cam.bottom = -R; cam.right = cam.top = R; cam.near = 0.05; cam.far = R * 8;
    cam.updateProjectionMatrix();
    sun.shadow.needsUpdate = true;
  }

  _pick(e) {
    const rc = this.renderer.domElement.getBoundingClientRect();
    this.ptr.set(((e.clientX - rc.left) / rc.width) * 2 - 1, -((e.clientY - rc.top) / rc.height) * 2 + 1);
    this.ray.setFromCamera(this.ptr, this.camera);
    const list = [];
    for (const v of this.views) for (const m of [...v.meshes, ...v.skinMeshes]) if (m.visible) list.push(m);
    const hits = this.ray.intersectObjects(list, false);
    if (!hits.length) return null;
    // look through the translucent shells when something solid is right behind them
    let h = hits[0];
    const shell = (x) => ['ball', 'body'].includes(x.object.userData.geom.role);
    if (shell(h)) { const solid = hits.find((x) => !shell(x)); if (solid && solid.distance - h.distance < 0.25) h = solid; }
    const g = h.object.userData.geom, view = h.object.userData.view;
    return { view, geom: g, owner: g.owner, isJoint: view.jointNames.has(g.owner), x: e.clientX, y: e.clientY, point: h.point.clone() };
  }

  _setHover(hit) {
    for (const v of this.views) v.highlight(hit && hit.view === v ? hit.owner : (v.pinned || null));
  }

  snapshot(type = 'image/png', quality) { this._render(); return this.renderer.domElement.toDataURL(type, quality); }

  _render() {
    const r = this.renderer, w = this.el.clientWidth, h = this.el.clientHeight;
    r.setViewport(0, 0, w, h);
    r.setScissorTest(false);
    r.render(this.scene, this.camera);
    this.labelRenderer.render(this.scene, this.camera);
    if (this.pip && this.pip.cam) {
      const { rect, cam } = this.pip;
      r.setScissorTest(true);
      r.setScissor(rect.x, rect.y, rect.w, rect.h);
      r.setViewport(rect.x, rect.y, rect.w, rect.h);
      cam.aspect = rect.w / rect.h;
      cam.updateProjectionMatrix();
      r.render(this.scene, cam);
      r.setScissorTest(false);
    }
  }

  _frame() {
    this.clock.update();
    const dt = Math.min(this.clock.getDelta(), 0.05);
    if (this._hoverPending) {
      this._hoverPending = false;
      const hit = this._pick(this._ptrEvt);
      this._setHover(hit);
      this.onHover(hit);
    }
    if (this._tween) {
      const tw = this._tween;
      tw.t = Math.min(1, tw.t + dt / 0.55);
      const k = 1 - Math.pow(1 - tw.t, 3);
      this.camera.position.lerpVectors(tw.from.pos, tw.to.pos, k);
      this.controls.target.lerpVectors(tw.from.tgt, tw.to.tgt, k);
      if (tw.t >= 1) this._tween = null;
      this.dirty = true;
    }
    if (this.demo) {
      this._demoT = (this._demoT || 0) + dt;
      for (const v of this.views) {
        v.joints.forEach((j, i) => {
          const lo = j.range ? j.range[0] : -Math.PI, hi = j.range ? j.range[1] : Math.PI;
          const amp = Math.min(0.6, (hi - lo) / 2 * 0.8), mid = Math.min(hi - amp, Math.max(lo + amp, j.init || 0));
          j.q = mid + amp * Math.sin(this._demoT * 1.6 + i * 0.7);
        });
        v.applyPose();
      }
      this.onDemo?.();
    }
    this.onFrame?.(dt);
    for (const v of this.views) if (v._pose) v.applyPose();
    if (this.controls.update() || this.dirty) {
      this.dirty = false;
      this._render();
    }
  }
}

export { T };
