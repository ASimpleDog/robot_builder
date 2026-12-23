// Physics in the browser. The official MuJoCo WebAssembly build steps the same MJCF the generator
// writes, so what stands (or falls) here behaves the same in MuJoCo on the desktop.
// The module is about 6 MB and is fetched the first time a simulation starts.

let loading = null;
export function loadMujoco() {
  loading ||= import('./lib/mujoco/mujoco.js').then((m) => m.default());
  return loading;
}

// Put the viewer's terrain payload (heights in mm, int16) into a flat-floor MJCF as a height field.
export function withTerrain(xml, t) {
  if (!t) return xml;
  const raw = Uint8Array.from(atob(t.heights), (c) => c.charCodeAt(0));
  const hts = new Int16Array(raw.buffer);
  const rows = [];
  // MJCF lists the +y row first; values are normalised by MuJoCo to 0..1 and scaled by size[2]
  for (let iy = t.nrow - 1; iy >= 0; iy--) rows.push(Array.prototype.join.call(hts.subarray(iy * t.ncol, (iy + 1) * t.ncol), ' '));
  const elev = Math.max(t.max - t.min, 1e-3);
  const asset = `<hfield name="terrain" nrow="${t.nrow}" ncol="${t.ncol}" size="${t.size[0] / 2} ${t.size[1] / 2} ${elev} 0.2" elevation="${rows.join(' ')}"/>`;
  const geom = `<geom name="terrain" type="hfield" hfield="terrain" pos="${t.origin[0]} ${t.origin[1]} ${t.min}" conaffinity="3" friction="1 0.02 0.001"/>`;
  return xml.replace('<geom name="floor"', '<geom name="floor" pos="0 0 -50"')
    .replace('</asset>', `${asset}</asset>`).replace('<worldbody>', `<worldbody>${geom}`);
}

const view = (b) => (b.GetView ? b.GetView() : b.getView());

function solve3(A, b) {                         // A: 3x3 row-major, symmetric positive definite
  const [a, b1, c, d, e, f, g, h, i] = A;
  const co0 = e * i - f * h, co1 = f * g - d * i, co2 = d * h - e * g;
  const det = a * co0 + b1 * co1 + c * co2 || 1e-12;
  return [
    (co0 * b[0] + (c * h - b1 * i) * b[1] + (b1 * f - c * e) * b[2]) / det,
    (co1 * b[0] + (a * i - c * g) * b[1] + (c * d - a * f) * b[2]) / det,
    (co2 * b[0] + (b1 * g - a * h) * b[1] + (a * e - b1 * d) * b[2]) / det,
  ];
}

export class Sim {
  constructor(mj, xml) {
    this.mj = mj;
    const m = (this.model = mj.MjModel.from_xml_string(xml));
    const d = (this.data = new mj.MjData(m));
    const O = mj.mjtObj, name = (t, i) => mj.mj_id2name(m, t.value, i);
    this.dt = m.opt.timestep;
    this.free = null;
    this.joints = [];
    const jt = m.jnt_type, qa = m.jnt_qposadr, da = m.jnt_dofadr, jb = m.jnt_bodyid, jr = m.jnt_range;
    const byJoint = new Map();
    for (let j = 0; j < m.njnt; j++) {
      if (jt[j] === 0) this.free = { qadr: qa[j], dadr: da[j], body: jb[j] };
      else if (jt[j] === 3) {
        const o = { id: j, name: name(O.mjOBJ_JOINT, j), qadr: qa[j], dadr: da[j], body: jb[j], lo: jr[2 * j], hi: jr[2 * j + 1], act: -1 };
        this.joints.push(o);
        byJoint.set(j, o);
      }
    }
    this.act = [];
    const trn = m.actuator_trnid, fr = m.actuator_forcerange;
    for (let a = 0; a < m.nu; a++) {
      const j = byJoint.get(trn[2 * a]);
      if (j) j.act = a;
      this.act.push({ name: name(O.mjOBJ_ACTUATOR, a), joint: j, peak: Math.abs(fr[2 * a + 1]) || 1 });
    }
    this.jointByName = new Map(this.joints.map((j) => [j.name, j]));
    this.feet = [];
    const st = m.sensor_type, sa = m.sensor_adr, so = m.sensor_objid, sb = m.site_bodyid;
    for (let s = 0; s < m.nsensor; s++) if (st[s] === 0) this.feet.push({ name: name(O.mjOBJ_SENSOR, s), adr: sa[s], site: so[s], body: sb[so[s]] });
    this.base = this.free ? this.free.body : 1;
    this.mass = m.body_subtreemass[this.base];
    this.user = new Float64Array(m.nu);        // targets set by hand (joint sliders)
    this.gain0 = Array.from({ length: m.nu }, (_, a) => [m.actuator_gainprm[10 * a], m.actuator_biasprm[10 * a + 2]]);
    this.stiffness = 1;
    this.pinned = false;                       // hold the base in the air (no balance needed)
    this.pushes = [];
    this.gait = null;
    this.log = null;                           // the recording that is running, if any (see startLog())
    this.hf = null;                            // terrain height field, if the model has one (see ground())
    for (let g = 0; g < m.ngeom && !this.hf; g++) {
      if (m.geom_type[g] !== mj.mjtGeom.mjGEOM_HFIELD.value) continue;
      const h = m.geom_dataid[g], nrow = m.hfield_nrow[h], ncol = m.hfield_ncol[h], adr = m.hfield_adr[h];
      this.hf = { nrow, ncol, rx: m.hfield_size[4 * h], ry: m.hfield_size[4 * h + 1], elev: m.hfield_size[4 * h + 2],
        x0: m.geom_pos[3 * g], y0: m.geom_pos[3 * g + 1], z0: m.geom_pos[3 * g + 2], data: Float32Array.from(m.hfield_data.subarray(adr, adr + nrow * ncol)) };
    }
    this.reset();
  }

  // Terrain height under a world point (0 without a height field): what a downward range scan would return.
  ground(x, y) {
    const t = this.hf;
    if (!t) return 0;
    const u = Math.max(0, Math.min(t.ncol - 1, (x - t.x0 + t.rx) / (2 * t.rx) * (t.ncol - 1)));
    const v = Math.max(0, Math.min(t.nrow - 1, (y - t.y0 + t.ry) / (2 * t.ry) * (t.nrow - 1)));
    const i = Math.min(t.ncol - 2, Math.floor(u)), j = Math.min(t.nrow - 2, Math.floor(v)), fu = u - i, fv = v - j, d = t.data, o = j * t.ncol + i;
    return t.z0 + t.elev * ((d[o] * (1 - fu) + d[o + 1] * fu) * (1 - fv) + (d[o + t.ncol] * (1 - fu) + d[o + t.ncol + 1] * fu) * fv);
  }

  reset() {
    const { mj, model: m, data: d } = this;
    if (m.nkey) mj.mj_resetDataKeyframe(m, d, 0); else mj.mj_resetData(m, d);
    mj.mj_forward(m, d);
    this.home = Float64Array.from(d.ctrl);
    if (!this.keepUser) this.user.set(this.home);
    this.z0 = this.free ? d.qpos[this.free.qadr + 2] : 0;
    this.pinLift = 0.15 * this.z0;
    this.pushes.length = 0;
    this.peakUse = new Float64Array(m.nu);
    this.maxUse = 0;                           // largest |torque| / peak torque of any actuator since the reset
    this.work = 0;                             // sum of |torque x joint speed| dt over all actuators, in joules
    this.tiltSum = 0;                          // for meanTilt: body tilt from upright, averaged over time (rad)
    this.useSum = 0; this.steps = 0;           // for meanUse: the busiest actuator's share of its peak torque, averaged over time
    this.fallen = false;
    this.gait?.reset();
  }

  // scale every position servo: kp by ``k`` and kd by sqrt(k), which keeps the damping ratio
  setStiffness(k) {
    const m = this.model, g = m.actuator_gainprm, b = m.actuator_biasprm;
    this.stiffness = k;
    this.gain0.forEach(([kp, kv], a) => { g[10 * a] = kp * k; b[10 * a + 1] = -kp * k; b[10 * a + 2] = kv * Math.sqrt(k); });
  }

  // Smallest stiffness scale at which the robot holds its home pose for ``sec`` seconds and, if it has a gait,
  // gets through a short trot (trotProbe). Falls back to the smallest scale that stands; null if none does.
  // The search starts at 2x: the gait tracks foot positions through the servos, and how stiff they must be
  // depends on how heavy the legs are, so it is found by trying.
  autoStiffness(scales = [2, 3, 4, 5, 6, 8], sec = 2.5) {
    if (!this.free || this.feet.length < 3) return null;
    const g = this.gait?.ok ? this.gait : null, cmd0 = g ? { ...g.cmd } : null;
    let stands = null, found = null;
    for (const k of scales) {
      this.setStiffness(k);
      this.reset();
      if (g) g.cmd.on = false;
      this.step(Math.round(sec / this.dt));
      const q = this.data.qpos, a = this.free.qadr, v = this.baseVel();
      if (!(this.tilt < 0.03 && Math.abs(q[a + 2] - this.z0) < 0.05 * this.z0 && Math.hypot(v[0], v[1], v[2]) < 0.02)) continue;
      stands ??= k;
      if (!g || this.pinned || this.trotProbe()) { found = k; break; }
    }
    found ??= stands;
    this.setStiffness(found ?? 1);
    if (g) Object.assign(g.cmd, cmd0);
    this.reset();
    return found;
  }

  // Test pattern for the gait: 3 s on a forward arc, then 3 s straight back, at speeds scaled to the leg length.
  // Passes if the robot stays up and its body never tilts more than 15 degrees.
  trotProbe() {
    const g = this.gait, v = Math.sqrt(9.81 * g.height), n = Math.round(0.02 / this.dt);
    let ok = true;
    for (const [sec, vx, wz] of [[3, 0.25 * v, 0.6], [3, -0.15 * v, 0]]) {
      Object.assign(g.cmd, { on: true, vx, vy: 0, wz });
      for (let t = 0; t < sec && ok; t += 0.02) { this.step(n); ok = !this.fallen && this.tilt < 0.26; }
    }
    return ok;
  }

  setTarget(name, q) {
    const j = this.jointByName.get(name);
    if (j && j.act >= 0) this.user[j.act] = q;
  }

  // a horizontal shove on the base: ``impulse`` in N·s spread over ``dur`` seconds
  push(dir, impulse, dur = 0.12) {
    const n = Math.hypot(dir[0], dir[1], dir[2]) || 1;
    this.pushes.push({ f: dir.map((x) => (x / n) * (impulse / dur)), left: dur });
  }

  step(n) {
    const { mj, model: m, data: d } = this;
    for (let i = 0; i < n; i++) {
      // once the robot is down the gait stops and the joints hold the hand targets, so it lies still on the ground
      d.ctrl.set(!this.fallen && this.gait && this.gait.update(d.time) ? this.gait.out : this.user);
      const xf = d.xfrc_applied, o = 6 * this.base;
      xf[o] = xf[o + 1] = xf[o + 2] = 0;
      for (const p of this.pushes) { xf[o] += p.f[0]; xf[o + 1] += p.f[1]; xf[o + 2] += p.f[2]; p.left -= this.dt; }
      if (this.pushes.length) this.pushes = this.pushes.filter((p) => p.left > 0);
      mj.mj_step(m, d);
      if (this.log && ++this.log.wait >= this.log.every) this.sample();
      let pw = 0, top = 0;
      const tq = d.actuator_force, qv = d.qvel;
      for (let a = 0; a < m.nu; a++) { const j = this.act[a].joint; if (j) pw += Math.abs(tq[a] * qv[j.dadr]); top = Math.max(top, Math.abs(tq[a]) / this.act[a].peak); }
      this.work += pw * this.dt;
      this.useSum += top; this.steps++;
      if (this.pinned && this.free) {
        const q = d.qpos, v = d.qvel, a = this.free.qadr, b = this.free.dadr;
        q[a] = 0; q[a + 1] = 0; q[a + 2] = this.z0 + this.pinLift; q[a + 3] = 1; q[a + 4] = q[a + 5] = q[a + 6] = 0;
        for (let k = 0; k < 6; k++) v[b + k] = 0;
      }
    }
    const af = d.actuator_force;
    for (let a = 0; a < m.nu; a++) {
      const u = Math.abs(af[a]) / this.act[a].peak;
      this.peakUse[a] = Math.max(this.peakUse[a] * 0.995, u);
      if (u > this.maxUse) this.maxUse = u;
    }
    if (this.free) {
      const q = d.qpos, a = this.free.qadr;
      const up = 1 - 2 * (q[a + 4] * q[a + 4] + q[a + 5] * q[a + 5]);       // world z component of the base z axis
      this.tilt = Math.acos(Math.max(-1, Math.min(1, up)));
      this.tiltSum += this.tilt * n;
      let zf = Infinity;
      const sx = d.site_xpos;
      for (const f of this.feet) zf = Math.min(zf, sx[3 * f.site + 2]);
      // stays true until the next reset
      this.fallen = !this.pinned && (this.fallen || this.tilt > 1.1 || (this.feet.length > 0 && q[a + 2] - zf < 0.35 * this.z0));
    }
  }

  // write the simulated state into a RobotView (three.js)
  apply(v) {
    const q = this.data.qpos;
    if (this.free) {
      const a = this.free.qadr;
      v.group.position.set(q[a], q[a + 1], q[a + 2]);
      v.group.quaternion.set(q[a + 4], q[a + 5], q[a + 6], q[a + 3]);
    }
    for (const j of this.joints) { const vj = v.jointByName.get(j.name); if (vj) vj.q = q[j.qadr]; }
    v.applyPose();
  }

  get meanUse() { return this.steps ? this.useSum / this.steps : 0; }
  get meanTilt() { return this.steps ? this.tiltSum / this.steps : 0; }

  basePos() {
    const q = this.data.qpos, a = this.free ? this.free.qadr : -1;
    return a < 0 ? null : [q[a], q[a + 1], q[a + 2]];
  }

  baseVel() {
    if (!this.free) return [0, 0, 0];
    const v = this.data.qvel, a = this.free.dadr;
    return [v[a], v[a + 1], v[a + 2]];
  }

  // Record the run: one row every 1 / `hz` seconds until stopLog(), or until `maxRows` rows are in. A row holds the
  // time, the torque of every actuator, the angle and speed of its joint, the normal force on every foot and the
  // position of the base. A reset of the simulation does not end the recording: the time column starts again.
  startLog(hz = 100, maxRows = 60000) {
    const every = Math.max(1, Math.round(1 / (hz * this.dt)));
    this.log = { every, wait: 0, hz: 1 / (every * this.dt), maxRows, rows: 0, t: [], tau: this.act.map(() => []), q: this.act.map(() => []),
      qd: this.act.map(() => []), feet: this.feet.map(() => []), base: this.free ? [[], [], []] : [],
      act: this.act.map((a) => ({ name: a.name, joint: a.joint ? a.joint.name : a.name, peak: a.peak })), footNames: this.feet.map((f) => f.name) };
    return this.log;
  }

  stopLog() {
    const log = this.log;
    this.log = null;
    return log;
  }

  sample() {
    const L = this.log, d = this.data, af = d.actuator_force, sd = d.sensordata;
    L.wait = 0;
    L.t.push(d.time);
    this.act.forEach((a, i) => { L.tau[i].push(af[i]); L.q[i].push(a.joint ? d.qpos[a.joint.qadr] : 0); L.qd[i].push(a.joint ? d.qvel[a.joint.dadr] : 0); });
    this.feet.forEach((f, i) => L.feet[i].push(sd[f.adr]));
    if (this.free) for (let k = 0; k < 3; k++) L.base[k].push(d.qpos[this.free.qadr + k]);
    if (++L.rows >= L.maxRows) this.log = null;
  }

  readout() {
    const d = this.data, sd = d.sensordata, sx = d.site_xpos, af = d.actuator_force;
    return {
      time: d.time,
      base: this.basePos(),
      vel: this.baseVel(),
      tilt: this.tilt || 0,
      fallen: this.fallen,
      feet: this.feet.map((f) => ({ name: f.name, force: sd[f.adr], pos: [sx[3 * f.site], sx[3 * f.site + 1], sx[3 * f.site + 2]] })),
      torque: this.act.map((a, i) => ({ name: a.name, tau: af[i], peak: a.peak, use: Math.abs(af[i]) / a.peak, hold: this.peakUse[i] })),
      weight: this.mass * 9.81,
    };
  }

  dispose() {
    this.gait?.dispose();
    this.data.delete();
    this.model.delete();
  }
}

// A recording (Sim.startLog) as CSV text: SI units, angles in radians, one column per joint and quantity.
export function logCsv(log) {
  const names = log.act.map((a) => a.joint);
  const head = ['time_s', ...names.map((n) => `${n}_torque_Nm`), ...names.map((n) => `${n}_angle_rad`), ...names.map((n) => `${n}_speed_rad_s`),
    ...log.footNames.map((n) => `${n}_force_N`), ...(log.base.length ? ['base_x_m', 'base_y_m', 'base_z_m'] : [])];
  const cols = [log.t, ...log.tau, ...log.q, ...log.qd, ...log.feet, ...log.base];
  const digits = [4, ...log.tau.map(() => 4), ...log.q.map(() => 5), ...log.qd.map(() => 4), ...log.feet.map(() => 3), ...log.base.map(() => 5)];
  const lines = [head.join(',')];
  for (let r = 0; r < log.t.length; r++) lines.push(cols.map((c, k) => +c[r].toFixed(digits[k])).join(','));
  return `${lines.join('\n')}\n`;
}

// Per joint of a recording: the largest and the root-mean-square torque (N·m), the largest torque as a share of the
// motor's peak torque, and the mechanical work |torque x speed| summed over the run (J).
export function logSummary(log) {
  const dt = 1 / log.hz;
  return log.act.map((a, i) => {
    let top = 0, sq = 0, work = 0;
    const tau = log.tau[i], qd = log.qd[i];
    for (let r = 0; r < tau.length; r++) { top = Math.max(top, Math.abs(tau[r])); sq += tau[r] * tau[r]; work += Math.abs(tau[r] * qd[r]) * dt; }
    return { name: a.joint, peak: a.peak, max: top, rms: Math.sqrt(sq / Math.max(1, tau.length)), use: top / a.peak, work };
  });
}

// Servo stiffness multiple for a model, chosen on flat ground (see Sim.autoStiffness). With terrain in the scene the
// test trot would run over it and measure the terrain instead of the robot, so the page asks for this first.
export function flatStiffness(mj, xml) {
  const sim = new Sim(mj, xml), g = new Gait(sim);
  sim.gait = g.ok ? g : null;
  const k = sim.autoStiffness();
  sim.dispose();                                 // frees the gait's buffers too
  return k;
}

// One design on one field: trot straight ahead at `v` m/s for `T` seconds with servo stiffness `k`, and report what a
// same-field trot ranks by. On terrain the robot first settles for 1.5 s and the run ends 0.5 m before the rim.
// The design map runs this once per cell (the page, and tools/design_map.mjs in Node).
// With `log` (rows per second) the result carries the recording of the trot (see Sim.startLog) under `log`.
export function trotTrial(mj, xml, { v = 0.4, T = 8, k = 2, terrain = null, log = 0 } = {}) {
  const sim = new Sim(mj, terrain ? withTerrain(xml, terrain) : xml), g = new Gait(sim);
  try {
    if (!g.ok) return { ok: false };
    sim.gait = g;
    sim.setStiffness(k);
    sim.reset();
    if (terrain) sim.step(Math.round(1.5 / sim.dt));
    Object.assign(g.cmd, { on: true, vx: v, vy: 0, wz: 0 });
    const rec = log ? sim.startLog(log) : null;
    const edge = terrain ? Math.min(terrain.size[0], terrain.size[1]) / 2 - 0.5 : Infinity, n = Math.round(0.02 / sim.dt);
    let t = 0, fell = false, rim = false;
    while (t < T && !fell && !rim) {
      sim.step(n); t += n * sim.dt;
      fell = sim.fallen;
      const p = sim.basePos();
      rim = Math.abs(p[0]) > edge || Math.abs(p[1]) > edge;
    }
    const p = sim.basePos(), d = p[0], m = sim.mass;
    return { ok: true, fell, rim, t, dist: d, drift: Math.abs(p[1]), cot: d > 0.2 && !fell ? sim.work / (m * 9.81 * d) : null,
      use: sim.meanUse, sway: sim.meanTilt * 180 / Math.PI, mass: m, height: g.height, ...(rec ? { log: rec } : {}) };
  } finally { sim.dispose(); }
}

// Stand and trot for four-footed robots. Feet follow a stance/swing cycle in the base frame and joint targets
// come from damped least-squares inverse kinematics on MuJoCo's own Jacobians; touchdown points shift with the
// speed error (Raibert's heuristic). The legs on the ground also get forces as an offset on their servo targets
// (tau = -J^T f, offset = tau / kp): the robot's weight, a moment that levels the body, and a horizontal
// spring/damper. The same forces hold the robot while it stands, so soft servos do not have to sag to carry it.
// With a height field in the model the gait also reads the terrain: the body keeps its height above, and leans with, a
// plane fitted to the ground under it; each foot aims at the ground height where it will land, on a flat spot away
// from edges, and lifts over what lies in between; on stairs the commanded speed is held to a walking pace.
export class Gait {
  constructor(sim) {
    const { mj, model: m } = sim;
    this.sim = sim;
    this.ok = sim.free && sim.feet.length === 4;
    if (!this.ok) return;
    this.scratch = new mj.MjData(m);
    this.jac = new mj.DoubleBuffer(3 * m.nv);
    this.legs = sim.feet.map((f) => {
      const chain = [];
      const par = m.body_parentid;
      for (let b = f.body; b !== sim.base && b !== 0; b = par[b]) for (const j of sim.joints) if (j.body === b && j.act >= 0) chain.push(j);
      return { foot: f, chain };
    });
    this.cmd = { vx: 0, vy: 0, wz: 0, on: false };
    this.kin(sim.home);
    const sx = this.scratch.site_xpos;
    for (const L of this.legs) L.p0 = [0, 1, 2].map((k) => sx[3 * L.foot.site + k]);
    const xs = this.legs.map((L) => L.p0[0]), ys = this.legs.map((L) => L.p0[1]);
    const mx = (Math.min(...xs) + Math.max(...xs)) / 2, my = (Math.min(...ys) + Math.max(...ys)) / 2;
    for (const L of this.legs) { L.front = L.p0[0] > mx; L.left = L.p0[1] > my; L.pair = L.front === L.left ? 0 : 0.5; L.tg = [0, 0, 0]; }
    this.mid = [mx, my]; this.half = [(Math.max(...xs) - Math.min(...xs)) / 2, (Math.max(...ys) - Math.min(...ys)) / 2];
    this.scan = !!sim.hf;                                            // terrain: read the ground height under the body and the feet
    this.stairFr = 0.1;                                              // top speed on stairs, as a Froude number v / sqrt(g h)
    this.cfg = new Float64Array(m.nu);
    this.height = -Math.min(...this.legs.map((L) => L.p0[2]));       // hip-to-ground distance in the home pose
    this.period = Math.max(0.36, Math.min(0.7, 0.42 * Math.sqrt(this.height / 0.3)));
    this.lift = 0.16 * this.height;
    this.duty = 0.6;                                                 // share of the cycle a foot is on the ground
    this.kp = 0.8; this.ki = 1.5; this.kh = 2;
    const G = globalThis.GAIT_TUNE || {};                            // test hook: override the gains below from a script
    this.ffGain = G.ff ?? 1;                                         // share of the weight sent as feedforward
    this.katt = G.katt ?? 4; this.datt = G.datt ?? 1;                // levelling spring and damper, in units of m g h
    this.kyi = G.kyi ?? 2;                                           // heading integral gain
    this.khor = G.khor ?? 3; this.dhor = G.dhor ?? 2;                // standing: horizontal spring (units of m g / h) and damper
    this.dtrot = G.dtrot ?? 1;                                       // trotting: horizontal damper on the speed error, as a share of dhor
    this.ff = new Float64Array(m.nu);
    this.accel = G.accel ?? 0.35;                                    // command ramp, in top speeds per second
    this.reset();
  }

  reset() {
    if (!this.ok) return;
    this.q = Float64Array.from(this.sim.home);
    this.out = Float64Array.from(this.sim.home);
    this.t0 = null;
    this.blend = 0;
    this.last = -1; this.live = false;
    this.vf = [0, 0]; this.vi = [0, 0]; this.vc = [0, 0]; this.hi = 0; this.yi = 0; this.yawRef = null;
    for (const L of this.legs) { L.off = [0, 0, 0]; L.cx = L.cy = L.fx = L.fy = 0; L.swing = false; L.w = L.wf = 0; L.g = L.g0 = 0; L.bump = 0; L.w0 = [0, 0]; L.adj = 0; }
    this.gref = null; this.rr = 0; this.pr = 0; this.stepped = 0;                      // terrain under the body: height and the roll and pitch of its plane
    this.ff?.fill(0);
  }

  // Terrain under the body, as a plane fitted to a 5 x 3 grid of height samples around the feet (the grid turns with
  // the heading). Its height becomes the reference the body keeps its distance from, its slopes the attitude the
  // body leans to, all three through a short low-pass so stair edges do not jerk the body.
  survey(dt) {
    const sim = this.sim, qp = sim.data.qpos, a = sim.free.qadr, w = qp[a + 3], x = qp[a + 4], y = qp[a + 5], z = qp[a + 6];
    const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), cy = Math.cos(yaw), sy = Math.sin(yaw);
    const [h, bx, by, s0] = this.plane(qp[a], qp[a + 1], cy, sy, 0);
    // the same fit one body length further on in the direction of travel, so the robot slows before it reaches stairs
    const lead = (this.vc[0] < 0 ? -1 : 1) * (2 * this.half[0] + 0.5 * Math.abs(this.vf[0]));
    const stepped = Math.max(s0, this.plane(qp[a], qp[a + 1], cy, sy, lead)[3]);
    const al = this.gref === null ? 1 : Math.min(1, dt / 0.12), cl = (v) => Math.max(-0.5, Math.min(0.5, v));
    if (this.gref === null) this.gref = h;
    this.gref += al * (h - this.gref);
    this.pr += al * (cl(-Math.atan(bx)) - this.pr);
    this.rr += al * (cl(Math.atan(by)) - this.rr);
    this.stepped += Math.min(1, dt / 0.3) * (stepped - this.stepped);
  }

  // Least-squares plane through a 5 x 3 grid of ground heights around the feet, moved `ahead` metres along the heading.
  // Returns the height under the base origin, the slopes along and across the heading, and how stepped the ground is:
  // 0 to 1, high only where it is steep and uneven at once (stairs, not a smooth ramp and not gravel).
  plane(bx0, by0, cy, sy, ahead) {
    const sim = this.sim, X = 0.65 * this.half[0], Y = this.half[1], P = [];
    for (let i = -2; i <= 2; i++) for (let j = -1; j <= 1; j++) {
      const px = this.mid[0] + i * X, py = this.mid[1] + j * Y;
      P.push([px, py, sim.ground(bx0 + cy * (px + ahead) - sy * py, by0 + sy * (px + ahead) + cy * py)]);
    }
    const med = P.map((q) => q[2]).sort((u, v) => u - v)[7], A = new Array(9).fill(0), r = [0, 0, 0];
    for (const [px, py, g] of P) {
      if (g < med - 0.6 * this.height) continue;                     // a hole or a trench is not ground to stand on
      const f = [1, px, py];
      for (let u = 0; u < 3; u++) { r[u] += f[u] * g; for (let v = 0; v < 3; v++) A[3 * u + v] += f[u] * f[v]; }
    }
    A[0] += 1e-9; A[4] += 1e-6; A[8] += 1e-6;
    const [h, bx, by] = solve3(A, r);
    let res = 0, n = 0;
    for (const [px, py, g] of P) if (g >= med - 0.6 * this.height) { res += (g - h - bx * px - by * py) ** 2; n++; }
    return [h, bx, by, Math.min(1, Math.hypot(bx, by) / 0.3) * Math.min(1, Math.sqrt(res / Math.max(1, n)) / (0.05 * this.height))];
  }

  // Where to put a foot near its planned touchdown (wx, wy): the nearest spot along the heading that is flat within a
  // foot's width and not far below the reference plane, preferring the side the robot is walking towards. Returns the
  // shift in metres; `prev` gets a small bonus so the choice does not flip between two equal spots during one swing.
  foothold(wx, wy, cy, sy, prev) {
    const sim = this.sim, u = 0.08 * this.height, r = 0.11 * this.height, fwd = this.vc[0] >= 0 ? 1 : -1;
    let best = 0, cost = Infinity;
    for (const k of [0, 1, -1, 2, -2, 3, -3, 4, -4, 5, -5]) {
      const d = k * u, x = wx + cy * d, y = wy + sy * d, g = sim.ground(x, y);
      let lo = g, hi = g;
      for (const [ax, ay] of [[r, 0], [-r, 0], [0, r], [0, -r]]) { const q = sim.ground(x + cy * ax - sy * ay, y + sy * ax + cy * ay); if (q < lo) lo = q; if (q > hi) hi = q; }
      // a shift against the direction of travel costs double: a foot that keeps stepping short of an edge gets left behind
      let c = Math.abs(k) * (k * fwd >= 0 ? 0.2 : 0.4) + (hi - lo) / (0.08 * this.height) - (Math.abs(d - prev) < 0.5 * u ? 0.3 : 0);
      if (lo < this.gref - 0.6 * this.height) c += 20;
      if (c < cost) { cost = c; best = d; }
    }
    return best;
  }

  // Foot target in the base frame: the nominal point plus the gait's offset, raised by the ground height under the
  // foot (gz, measured from the reference plane) and turned into the frame of a body that leans with the terrain.
  aim(L, gz) {
    const x = L.p0[0] + L.off[0], y = L.p0[1] + L.off[1], z = L.p0[2] + L.off[2] + gz;
    const cp = Math.cos(this.pr), sp = Math.sin(this.pr), cr = Math.cos(this.rr), sr = Math.sin(this.rr), z1 = x * sp + z * cp;
    L.tg[0] = x * cp - z * sp; L.tg[1] = y * cr + z1 * sr; L.tg[2] = -y * sr + z1 * cr;
  }

  kin(ctrl) {
    const { mj, model: m } = this.sim, d = this.scratch, q = d.qpos, a = this.sim.free.qadr;
    q.fill(0); q[a + 3] = 1;
    for (const j of this.sim.joints) if (j.act >= 0) q[j.qadr] = ctrl[j.act];
    mj.mj_kinematics(m, d);
    mj.mj_comPos(m, d);
  }

  update(t) {
    if (!this.ok) return false;
    const sim = this.sim, c = this.cmd;
    if (t - this.last < 0.01 && this.last >= 0) return this.live;        // the gait runs at 100 Hz; in between the last targets stay
    const dt = this.last < 0 ? 0.01 : t - this.last;
    this.last = t;
    this.blend = Math.max(0, Math.min(1, this.blend + (c.on ? dt / 0.6 : -dt / 0.4)));
    if (this.scan) this.survey(dt);
    if (this.blend <= 0) {                                             // standing: hand targets plus the weight feedforward on all four legs
      this.t0 = null; this.vi = [0, 0]; this.vc = [0, 0]; this.hi = 0; this.yi = 0; this.yawRef = null;
      if (!this.scan) this.q.set(sim.home);
      for (const L of this.legs) { L.cx = L.cy = L.fx = L.fy = 0; L.swing = false; L.w = L.wf = 1; }
      if (sim.pinned || !this.ffGain) return (this.live = false);
      if (this.scan) return this.standOnTerrain();
      const qp = sim.data.qpos, a = sim.free.qadr, qv = sim.data.qvel, b = sim.free.dadr, w = qp[a + 3], x = qp[a + 4], y = qp[a + 5], z = qp[a + 6];
      const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
      // sideways and fore-aft: a spring between the base and the middle of the four feet, and a damper on the base speed
      const sx = sim.data.site_xpos, yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)), cy = Math.cos(yaw), sy = Math.sin(yaw), v = sim.baseVel();
      let fxm = 0, fym = 0;
      for (const L of this.legs) { fxm += sx[3 * L.foot.site] - qp[a]; fym += sx[3 * L.foot.site + 1] - qp[a + 1]; }
      fxm /= this.legs.length; fym /= this.legs.length;
      this.feedforward(sim.user, [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], roll, pitch, qv[b + 3], qv[b + 4],
        { rel: [cy * fxm + sy * fym, -sy * fxm + cy * fym], dv: [-(cy * v[0] + sy * v[1]), -(-sy * v[0] + cy * v[1])] });
      for (let i = 0; i < this.out.length; i++) this.out[i] = sim.user[i] + this.ff[i];
      return (this.live = true);
    }
    if (this.t0 === null) this.t0 = t;
    const ph = ((t - this.t0) / this.period) % 1, T = this.period, B = this.blend;
    const v = sim.baseVel(), qp = sim.data.qpos, a = sim.free.qadr;
    // world velocity into the heading frame
    const w = qp[a + 3], x = qp[a + 4], y = qp[a + 5], z = qp[a + 6];
    const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const vbx = cy * v[0] + sy * v[1], vby = -sy * v[0] + cy * v[1];
    const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
    // speed loop: the stance sweep is the commanded speed plus PI feedback on the filtered base speed
    const al = Math.min(1, dt / (0.5 * T));
    this.vf[0] += al * (vbx - this.vf[0]); this.vf[1] += al * (vby - this.vf[1]);
    const vmax = 0.9 * Math.sqrt(9.81 * this.height), cl = (v2, m2) => Math.max(-m2, Math.min(m2, v2));
    // the command reaches the gait through a ramp, so a step from standing to full speed does not make the robot lunge
    const dv = this.accel * vmax * dt, vc = this.vc;
    let slow = 1;
    if (this.scan && this.stepped > 0) {                               // on stairs the command is held to a walking pace
      const want = Math.hypot(c.vx, c.vy), cap = vmax + (this.stairFr * Math.sqrt(9.81 * this.height) - vmax) * this.stepped;
      if (want > cap) slow = cap / want;
    }
    vc[0] += cl(slow * c.vx - vc[0], dv); vc[1] += cl(slow * c.vy - vc[1], dv);
    const ex = vc[0] - this.vf[0], ey = vc[1] - this.vf[1];
    this.vi[0] = cl(this.vi[0] + this.ki * ex * dt, 0.25 * vmax); this.vi[1] = cl(this.vi[1] + this.ki * ey * dt, 0.25 * vmax);
    const vsx = cl(vc[0] + this.kp * ex + this.vi[0], vmax), vsy = cl(vc[1] + this.kp * ey + this.vi[1], vmax);
    const kr = Math.sqrt(this.height / 9.81), D = this.duty, lim = 0.45 * this.height;
    const tdx = cl(vsx * D * T / 2 + kr * (vbx - vc[0]), lim), tdy = cl(vsy * D * T / 2 + kr * (vby - vc[1]), lim);
    // height: servo gains are soft, so the loaded legs sag. An integrator lengthens the stance legs until the
    // base is back at its home height above the stance feet.
    {
      const fx = sim.data.site_xpos;
      let zs = 0, ns = 0;
      for (const L of this.legs) if (!L.swing) { zs += this.scan ? fx[3 * L.foot.site + 2] - (L.g - this.gref) : fx[3 * L.foot.site + 2]; ns++; }
      if (ns) this.hi = cl(this.hi + this.kh * (this.height - (qp[a + 2] - zs / ns)) * dt, 0.2 * this.height);
    }
    // heading: hold the yaw the gait started with (plus any commanded turning) by adding a rotation to the sweep
    if (this.yawRef === null) this.yawRef = yaw;
    this.yawRef += c.wz * dt;
    let eyaw = this.yawRef - yaw;
    eyaw = Math.atan2(Math.sin(eyaw), Math.cos(eyaw));
    this.yi = cl(this.yi + this.kyi * eyaw * dt, 0.5);                // integral term: removes the steady heading offset that makes a robot drift sideways
    const wz = cl(c.wz + 2.0 * eyaw + this.yi, 1.2);
    for (const L of this.legs) {
      const p = (ph + L.pair) % 1;
      const lx = vsx - wz * L.p0[1], ly = vsy + wz * L.p0[0];           // sweep speed of this foot
      let dz = 0, gz = 0;
      if (p < D) {                                                     // stance: sweep the foot back under the body
        if (this.scan) {
          if (L.swing) { const o = 3 * L.foot.site, fx = sim.data.site_xpos; L.g = sim.ground(fx[o], fx[o + 1]); }   // touchdown: the ground it stands on
          gz = L.g - this.gref;
        }
        L.swing = false;
        L.w = Math.min(1, p / (0.15 * D), (D - p) / (0.15 * D));      // share of the weight: ramps in after touchdown, out before lift-off
        dz = -this.hi;
        L.cx = cl(L.cx - lx * dt, lim); L.cy = cl(L.cy - ly * dt, lim);
        L.fx = L.cx; L.fy = L.cy;
      } else {                                                         // swing: lift and carry to the next touchdown
        const s2 = (p - D) / (1 - D), e = 0.5 - 0.5 * Math.cos(Math.PI * s2);
        const tx = cl(tdx - wz * L.p0[1] * D * T / 2, lim), ty = cl(tdy + wz * L.p0[0] * D * T / 2, lim);
        let lift = this.lift;
        let ax = tx, ay = ty;
        if (this.scan) {                                               // terrain: aim at the ground height where the foot will land and clear what lies between
          const fx = sim.data.site_xpos, o = 3 * L.foot.site;
          if (!L.swing) { L.g0 = L.g; L.w0 = [fx[o], fx[o + 1]]; L.bump = this.lift; L.adj = 0; L.land = null; }
          // where the base will be at touchdown: it carries the hip on at its (filtered) speed until then
          const rem = (1 - s2) * (1 - D) * T, vf = this.vf, bx = qp[a] + (cy * vf[0] - sy * vf[1]) * rem, by = qp[a + 1] + (sy * vf[0] + cy * vf[1]) * rem;
          {                                                           // the touchdown: the gait's own point, slid along the heading to flat ground away from edges and holes
            const ox = L.p0[0] + B * tx, oy = L.p0[1] + B * ty, wx = bx + cy * ox - sy * oy, wy = by + sy * ox + cy * oy;
            if (s2 < 0.7) L.adj = this.foothold(wx, wy, cy, sy, L.adj);
            L.land = [wx + cy * L.adj, wy + sy * L.adj];
            if (B > 0) ax = tx + L.adj / B;
          }
          const [wx1, wy1] = L.land, g1 = sim.ground(wx1, wy1), marg = 0.5 * this.lift, rf = 0.06 * this.height;
          // the height change comes early when stepping up and late when stepping down: up first then forward, forward first then down
          const ez = g1 > L.g0 ? (si) => { const q = Math.min(1, si / 0.6); return q * q * (3 - 2 * q); } : (si) => { const q = Math.max(0, (si - 0.4) / 0.6); return q * q * (3 - 2 * q); };
          const ux = wx1 - L.w0[0], uy = wy1 - L.w0[1], ul = Math.hypot(ux, uy) || 1;
          for (const si of [0.2, 0.35, 0.5, 0.65, 0.8]) {
            const ei = 0.5 - 0.5 * Math.cos(Math.PI * si), px = L.w0[0] + ux * ei, py = L.w0[1] + uy * ei;
            const top = Math.max(sim.ground(px, py), sim.ground(px + rf * ux / ul, py + rf * uy / ul));   // the foot has a width: look a little ahead too
            const need = (top + marg - (L.g0 + (g1 - L.g0) * ez(si))) / Math.sin(Math.PI * si);
            if (need > L.bump) L.bump = Math.min(need, 0.6 * this.height);
          }
          lift = L.bump; L.g = L.g0 + (g1 - L.g0) * ez(s2); gz = L.g - this.gref;
        }
        L.swing = true; L.w = 0;
        L.cx = L.fx + (ax - L.fx) * e; L.cy = L.fy + (ay - L.fy) * e;
        const up = Math.sin(Math.PI * s2);
        dz = lift * up - this.hi * (1 - up);                           // leaves and meets the ground at the stance length
      }
      L.off = [B * L.cx, B * L.cy, B * dz];
      if (this.scan) this.aim(L, gz); else for (let k2 = 0; k2 < 3; k2++) L.tg[k2] = L.p0[k2] + L.off[k2];
      L.wf = L.w;
    }
    this.att = [roll, pitch];
    this.solve();
    const qv = sim.data.qvel, b = sim.free.dadr;
    this.feedforward(this.q, [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], roll - this.rr, pitch - this.pr, qv[b + 3], qv[b + 4],
      { rel: null, dv: [this.dtrot * (vc[0] - vbx), this.dtrot * (vc[1] - vby)] });
    const k = Math.min(1, B * 3);
    this.out.set(sim.user);
    if (this.scan) for (const L of this.legs) for (const j of L.chain) this.out[j.act] = this.q[j.act] + (1 - k) * (sim.user[j.act] - sim.home[j.act]) + this.ff[j.act];
    else for (const L of this.legs) for (const j of L.chain) this.out[j.act] = sim.user[j.act] + k * (this.q[j.act] - sim.user[j.act]) + this.ff[j.act];
    return (this.live = true);
  }

  // Standing on terrain: every foot is planted, so each leg's length follows the ground height under its foot and
  // the body leans with the terrain plane. The hand targets still apply, as offsets from this stance.
  standOnTerrain() {
    const sim = this.sim, qp = sim.data.qpos, a = sim.free.qadr, qv = sim.data.qvel, b = sim.free.dadr, sx = sim.data.site_xpos;
    const w = qp[a + 3], x = qp[a + 4], y = qp[a + 5], z = qp[a + 6];
    const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), pitch = Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x))));
    const R = [1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y), 2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)];   // first two rows of the transpose
    let dx = 0, dy = 0, dz = 0;
    for (const L of this.legs) {
      const o = 3 * L.foot.site;
      L.g = sim.ground(sx[o], sx[o + 1]); L.off = [0, 0, 0];
      this.aim(L, L.g - this.gref);
      dx += sx[o] - qp[a]; dy += sx[o + 1] - qp[a + 1]; dz += sx[o + 2] - qp[a + 2];
    }
    const n = this.legs.length, v = sim.baseVel(), vz = qv[b + 2];
    dx /= n; dy /= n; dz /= n;
    this.solve();
    for (let i = 0; i < this.cfg.length; i++) this.cfg[i] = sim.user[i] + this.q[i] - sim.home[i];
    this.feedforward(this.cfg, [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], roll - this.rr, pitch - this.pr, qv[b + 3], qv[b + 4],
      { rel: [R[0] * dx + R[1] * dy + R[2] * dz, R[3] * dx + R[4] * dy + R[5] * dz], dv: [-(R[0] * v[0] + R[1] * v[1] + R[2] * vz), -(R[3] * v[0] + R[4] * v[1] + R[5] * vz)] });
    for (let i = 0; i < this.out.length; i++) this.out[i] = this.cfg[i] + this.ff[i];
    return (this.live = true);
  }

  // Weight feedforward. The stance legs share the robot's weight; the joint torques that carry it (tau = -J^T f)
  // are added as an offset on the servo targets, tau / kp, so a soft servo does not have to sag to produce them.
  feedforward(cfg, up, roll, pitch, wx, wy, hor) {
    const { mj, model: m } = this.sim, nv = m.nv;
    this.ff.fill(0);
    let sw = 0, sr = 0;
    for (const L of this.legs) { const wl = L.wf || 0; sw += wl; sr += wl * (L.p0[0] * L.p0[0] + L.p0[1] * L.p0[1]); }
    if (sw <= 0 || !this.ffGain) return;
    this.kin(cfg);
    const W = this.sim.mass * 9.81 * this.ffGain, mgh = this.sim.mass * 9.81 * this.height, tau0 = Math.sqrt(this.height / 9.81);
    // moment that levels the body, from a spring and damper sized by the robot's own m g h; the stance feet
    // produce what they can of it by pushing unequally (two diagonal feet only reach the part across their line)
    let Mx = -mgh * (this.katt * roll + this.datt * tau0 * wx), My = -mgh * (this.katt * pitch + this.datt * tau0 * wy);
    // the centre of mass is rarely over the middle of the feet: shift the shares so the weight itself makes no moment
    {
      const sx = this.scratch.site_xpos, com = this.scratch.subtree_com, o = 3 * this.sim.base;
      let px = 0, py = 0;
      for (const L of this.legs) { const wl = L.wf || 0; px += wl * sx[3 * L.foot.site]; py += wl * sx[3 * L.foot.site + 1]; }
      if (this.scan) {                                                 // leaning with the terrain: the weight acts along the reference vertical, not the body's z
        let pz = 0;
        for (const L of this.legs) pz += (L.wf || 0) * sx[3 * L.foot.site + 2];
        const ux = -Math.sin(this.pr), uy = Math.sin(this.rr) * Math.cos(this.pr), uz = Math.cos(this.rr) * Math.cos(this.pr);
        const rx = px / sw - com[o], ry = py / sw - com[o + 1], rz = pz / sw - com[o + 2];
        Mx -= W * (ry * uz - rz * uy); My -= W * (rz * ux - rx * uz);
      } else { Mx -= W * (py / sw - com[o + 1]); My += W * (px / sw - com[o]); }
    }
    // horizontal force on the body: damper on the speed error and, when standing, a spring to the middle of the feet
    const M = this.sim.mass, Dh = this.dhor * M / tau0, Kh = this.khor * M * 9.81 / this.height, Fh = [Dh * hor.dv[0], Dh * hor.dv[1]];
    if (hor.rel) {
      const sx = this.scratch.site_xpos;
      let cx = 0, cy = 0;
      for (const L of this.legs) { cx += sx[3 * L.foot.site]; cy += sx[3 * L.foot.site + 1]; }
      Fh[0] += Kh * (hor.rel[0] - cx / this.legs.length); Fh[1] += Kh * (hor.rel[1] - cy / this.legs.length);
    }
    const fh = Math.hypot(Fh[0], Fh[1]), fmax = 0.3 * W;
    if (fh > fmax) { Fh[0] *= fmax / fh; Fh[1] *= fmax / fh; }
    for (const L of this.legs) {
      if (!(L.wf > 0)) continue;
      mj.mj_jacSite(m, this.scratch, this.jac, null, L.foot.site);
      const f0 = W * L.wf / sw, df = L.wf * (Mx * L.p0[1] - My * L.p0[0]) / sr;
      const J = view(this.jac), f = Math.max(0.2 * f0, Math.min(2.2 * f0, f0 + df));
      for (const j of L.chain) {
        const c = j.dadr, a = this.sim.act[j.act], lim = 0.8 * a.peak;
        const tau = -(J[c] * (f * up[0] + Fh[0] * L.wf / sw) + J[nv + c] * (f * up[1] + Fh[1] * L.wf / sw) + J[2 * nv + c] * f * up[2]);
        this.ff[j.act] = Math.max(-lim, Math.min(lim, tau)) / (this.sim.gain0[j.act][0] * this.sim.stiffness);
      }
    }
  }

  solve(iters = 2) {
    const { mj, model: m } = this.sim, nv = m.nv, lam = 1e-4;
    for (let it = 0; it < iters; it++) {
      this.kin(this.q);
      const sx = this.scratch.site_xpos;
      for (const L of this.legs) {
        mj.mj_jacSite(m, this.scratch, this.jac, null, L.foot.site);
        const J = view(this.jac), n = L.chain.length;
        const e = [0, 1, 2].map((k) => L.tg[k] - sx[3 * L.foot.site + k]);
        const A = new Array(9).fill(0);
        for (let r = 0; r < 3; r++) for (let c2 = 0; c2 < 3; c2++) {
          let s = r === c2 ? lam : 0;
          for (let k = 0; k < n; k++) s += J[r * nv + L.chain[k].dadr] * J[c2 * nv + L.chain[k].dadr];
          A[3 * r + c2] = s;
        }
        const yv = solve3(A, e);
        for (let k = 0; k < n; k++) {
          const j = L.chain[k], col = j.dadr;
          let dq = J[col] * yv[0] + J[nv + col] * yv[1] + J[2 * nv + col] * yv[2];
          dq = Math.max(-0.2, Math.min(0.2, dq));
          let qn = this.q[j.act] + dq;
          if (j.lo < j.hi) qn = Math.max(j.lo, Math.min(j.hi, qn));
          this.q[j.act] = qn;
        }
      }
    }
  }

  dispose() {
    if (!this.ok) return;
    this.scratch.delete();
    this.jac.delete();
  }
}
