"""Make a parametric spec from an existing robot model (MJCF or URDF that MuJoCo can load).

What is kept from the source model: where every hinge axis is at the zero pose, the axis
direction, joint limits, home pose, link masses and the appearance meshes. What is replaced:
every actuator becomes a three-cylinder motor sized from its peak torque, and links become
balls and rods. Left/right and front/rear limbs that mirror each other share one template,
so one set of parameters drives all of them.
"""

from __future__ import annotations

import json
import math
import re
from pathlib import Path

import mujoco
import numpy as np

from .catalog import load_motor
from .motors import generic_motor
from .spec import library_dirs
from .texts import FOOT_RADIUS, foot_offset_desc, offset_desc

HINGE = int(mujoco.mjtJoint.mjJNT_HINGE)
FREE = int(mujoco.mjtJoint.mjJNT_FREE)
REFLECTIONS = [np.array(s, float) for s in ([1, -1, 1], [-1, 1, 1], [-1, -1, 1])]


class Node:
    def __init__(self, jid, name):
        self.jid, self.name = jid, name
        self.children: list[Node] = []
        self.parent: Node | None = None
        self.anchor = np.zeros(3)  # mm, root frame
        self.axis = np.array([0.0, 0, 1])
        self.link = ""  # final link name
        self.bodies: list[int] = []  # source bodies welded into this link
        self.range = None
        self.init = 0.0
        self.tau = 20.0
        self.damping = None  # N m s/rad, when the joint keeps the damping of the source joint
        self.motor = ""
        self.foot = None  # (pos mm relative to the anchor, radius mm)
        self.mass = 0.0
        # the source link: mass, centre of mass and the box around its shapes (mm, link frame), and its moment of
        # inertia about the axis of its joint (kg m^2)
        self.src_mass, self.src_com, self.box = 0.0, np.zeros(3), (np.zeros(3), np.zeros(3))
        self.src_spin = 0.0
        # where the motor of this joint sits (see ``import_model``)
        self.zs = 0.0  # sign of the motor axis along the source axis; 0: the output points away from the root
        self.shift = 0.0  # mm the motor is slid along its axis
        self.canon: Node | None = None  # for a mirrored copy of a limb: the same joint of the limb it copies
        self.S = np.ones(3)  # the reflection from that limb to this one
        self.twin: dict = {}  # id(node of that limb) -> node of this limb
        self.com = None  # where the link's own (structural) mass is centred, mm, link frame; None: at its shapes

    @property
    def delta(self):
        return self.anchor - (self.parent.anchor if self.parent is not None else 0.0)

    def walk(self):
        yield self
        for c in self.children:
            yield from c.walk()


def _ident(s):
    s = re.sub(r"[^0-9A-Za-z_]", "_", s)
    return s if not s[:1].isdigit() else "_" + s


def _n(x, nd=3):
    x = round(float(x), nd)
    if x == 0:
        x = 0.0
    s = f"{x:.{nd}f}".rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def _vec(v, nd=4):
    return "[" + ", ".join(_n(x, nd) for x in v) + "]"


def _rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _match(a: Node, b: Node, S, tol=0.4):
    if len(a.children) != len(b.children) or a.motor != b.motor or a.damping != b.damping:
        return False
    if np.linalg.norm(S * a.delta - b.delta) > tol:
        return False
    if abs(abs(float(np.dot(S * a.axis, b.axis))) - 1.0) > 2e-3:
        return False
    return all(_match(ca, cb, S, tol) for ca, cb in zip(a.children, b.children, strict=False))


def _common_prefix(names):
    p = names[0]
    for n in names[1:]:
        while not n.startswith(p):
            p = p[:-1]
    if "_" in p:
        return p[: p.rfind("_") + 1]
    return ""


def _mesh_arrays(m, mid):
    va, vn = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
    fa, fn = int(m.mesh_faceadr[mid]), int(m.mesh_facenum[mid])
    return np.array(m.mesh_vert[va : va + vn], float), np.array(m.mesh_face[fa : fa + fn], np.int64)


def decimate(v, f, target):
    """Vertex clustering: merge vertices that fall in one grid cell, choosing the cell size
    that brings the triangle count just under ``target``."""

    def cluster(cell):
        key = np.floor((v - v.min(0)) / cell).astype(np.int64)
        _, inv = np.unique(key, axis=0, return_inverse=True)
        inv = inv.ravel()
        n = int(inv.max()) + 1
        acc = np.zeros((n, 3))
        np.add.at(acc, inv, v)
        cnt = np.bincount(inv, minlength=n)[:, None]
        f2 = inv[f]
        ok = (f2[:, 0] != f2[:, 1]) & (f2[:, 1] != f2[:, 2]) & (f2[:, 0] != f2[:, 2])
        f2 = f2[ok]
        if len(f2):
            _, idx = np.unique(np.sort(f2, axis=1), axis=0, return_index=True)
            f2 = f2[np.sort(idx)]
        return acc / cnt, f2

    diag = float(np.linalg.norm(v.max(0) - v.min(0))) or 1.0
    v1, f1 = cluster(diag * 1e-5)  # weld duplicates
    if len(f1) <= target:
        return _compact(v1, f1)
    lo, hi = diag * 1e-5, diag * 0.25
    for _ in range(14):
        mid = math.sqrt(lo * hi)
        _, f2 = cluster(mid)
        if len(f2) > target:
            lo = mid
        else:
            hi = mid
    return _compact(*cluster(hi))


def _compact(v, f):
    used = np.unique(f)
    remap = -np.ones(len(v), np.int64)
    remap[used] = np.arange(len(used))
    return v[used], remap[f]


def _primitive_mesh(m, g):
    """Triangles for a primitive appearance geom (box, cylinder, capsule, sphere, ellipsoid)."""
    t, s = int(m.geom_type[g]), m.geom_size[g]
    G = mujoco.mjtGeom
    if t == G.mjGEOM_BOX:
        c = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * s
        f = [
            [0, 1, 3],
            [0, 3, 2],
            [4, 6, 7],
            [4, 7, 5],
            [0, 4, 5],
            [0, 5, 1],
            [2, 3, 7],
            [2, 7, 6],
            [0, 2, 6],
            [0, 6, 4],
            [1, 5, 7],
            [1, 7, 3],
        ]
        return c, np.array(f)
    n, rings = 24, 8
    if t in (G.mjGEOM_SPHERE, G.mjGEOM_ELLIPSOID, G.mjGEOM_CAPSULE):
        th = np.linspace(0, math.pi, 2 * rings + 1)
        ph = np.linspace(0, 2 * math.pi, n, endpoint=False)
        vs = np.array([[math.sin(a) * math.cos(b), math.sin(a) * math.sin(b), math.cos(a)] for a in th for b in ph])
        if t == G.mjGEOM_CAPSULE:
            vs = vs * s[0]
            vs[: (rings + 1) * n, 2] += s[1]
            vs[(rings + 1) * n :, 2] -= s[1]
            vs[rings * n : (rings + 1) * n, 2] = s[1]
        elif t == G.mjGEOM_SPHERE:
            vs = vs * s[0]
        else:
            vs = vs * s
        f = []
        for i in range(2 * rings):
            for j in range(n):
                a, b = i * n + j, i * n + (j + 1) % n
                f += [[a, a + n, b + n], [a, b + n, b]]
        return vs, np.array(f)
    if t == G.mjGEOM_CYLINDER:
        ph = np.linspace(0, 2 * math.pi, n, endpoint=False)
        ring = np.column_stack([np.cos(ph), np.sin(ph)]) * s[0]
        vs = np.vstack(
            [
                np.column_stack([ring, np.full(n, s[1])]),
                np.column_stack([ring, np.full(n, -s[1])]),
                [[0, 0, s[1]], [0, 0, -s[1]]],
            ]
        )
        f = []
        for j in range(n):
            k = (j + 1) % n
            f += [[j, j + n, k + n], [j, k + n, k], [2 * n, j, k], [2 * n + 1, k + n, j + n]]
        return vs, np.array(f)
    return None


def load_source(xml):
    """Load MJCF as is; for URDF keep the fixed base as a body, keep visuals and repair inertias."""
    xml = str(xml)
    if not xml.lower().endswith(".urdf"):
        return mujoco.MjModel.from_xml_path(xml)
    s = mujoco.MjSpec.from_file(xml)
    s.compiler.balanceinertia = True
    s.compiler.fusestatic = False
    s.compiler.discardvisual = False
    return s.compile()


def import_model(
    xml,
    name,
    *,
    label=None,
    description="",
    zh=None,
    source="",
    license="",
    yaw=0.0,
    tau=None,
    floating=None,
    order=50,
    skin=True,
    max_faces=80000,
    out_dir: Path | None = None,
    ignore=None,
    init=None,
    motor_mass="source",
    motors=None,
    damping="motor",
    servo_gain=1.0,
    slide="mass",
    verbose=False,
) -> Path:
    """Write ``robots/<name>.yaml`` (and ``skins/<name>.rgsk``) from the model at ``xml``.

    ``tau`` maps a regular expression on the joint name to a peak torque (N*m) and overrides what
    the source file says. ``init`` does the same for the home pose (degrees); without it the first
    keyframe of the source is used. ``yaw`` turns the root frame about z so the robot faces +x.
    ``ignore`` is a regular expression of joint names to weld (grippers, for example).
    ``label`` and ``description`` are English; ``zh`` gives their Chinese texts as a dict with the same two keys.
    Every motor sits on its joint. ``motor_mass="source"`` makes a motor lighter where its link would otherwise
    balance nearer to the joint than the source link does; ``"torque"`` keeps the mass that the torque gives.
    ``motors`` maps a regular expression on the joint name to a motor of the library: those joints get that motor
    with its own size, mass and torque instead of one estimated from the peak torque.
    ``damping="motor"`` leaves the damping of a joint to its motor; ``"source"`` gives each joint the damping of
    the source joint (N*m*s/rad), also where that is zero.
    ``servo_gain`` multiplies the gains that the peak torque of a motor gives the servo of its joint. It is
    written as the option ``servo_gain`` of the robot file.
    ``slide`` says how far a motor is slid along its axis. ``"mass"``: until the link that carries it balances
    where the source link does. ``"link"``: until the motor is centred on the link that carries it, as in an arm
    built from joint modules; the links then say where their own mass is centred.
    """
    if damping not in ("motor", "source"):
        raise ValueError(f"damping is 'motor' or 'source', not {damping!r}")
    if slide not in ("mass", "link"):
        raise ValueError(f"slide is 'mass' or 'link', not {slide!r}")
    if not float(servo_gain) > 0:
        raise ValueError(f"servo_gain is a positive number, not {servo_gain!r}")
    m = load_source(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    # root = the body under the world whose subtree has the most hinges
    def subtree(b):
        out, stack = [], [b]
        kids = {}
        for i in range(1, m.nbody):
            kids.setdefault(int(m.body_parentid[i]), []).append(i)
        while stack:
            x = stack.pop()
            out.append(x)
            stack += reversed(kids.get(x, []))
        return out

    tops = [b for b in range(1, m.nbody) if m.body_parentid[b] == 0]

    def hinge_ok(j):
        return m.jnt_type[j] == HINGE and not (ignore and re.search(ignore, m.joint(j).name))

    def nh(b):
        return sum(
            1 for x in subtree(b) for j in range(m.body_jntadr[x], m.body_jntadr[x] + m.body_jntnum[x]) if hinge_ok(j)
        )

    root = max(tops, key=nh)
    bodies = subtree(root)
    is_free = any(m.jnt_type[j] == FREE for j in range(m.body_jntadr[root], m.body_jntadr[root] + m.body_jntnum[root]))
    floating = is_free if floating is None else floating
    R0 = d.xmat[root].reshape(3, 3) @ _rz(yaw)
    p0 = d.xpos[root].copy()

    def loc(p):
        return R0.T @ (np.asarray(p) - p0) * 1000.0

    def rot(v):
        return R0.T @ np.asarray(v)

    act = {}
    for a in range(m.nu):
        if m.actuator_trntype[a] != mujoco.mjtTrn.mjTRN_JOINT:
            continue
        j = int(m.actuator_trnid[a, 0])
        t = None
        if m.actuator_forcelimited[a] and max(abs(m.actuator_forcerange[a])) < 600:
            t = float(max(abs(m.actuator_forcerange[a])))
        elif m.actuator_ctrllimited[a] and m.actuator_biastype[a] == 0 and abs(m.actuator_gainprm[a, 0] - 1) < 1e-9:
            t = float(max(abs(m.actuator_ctrlrange[a])))
        if t:
            act[j] = t
    key = m.key_qpos[0] if m.nkey else None

    base = Node(-1, "")
    base.link = _ident(m.body(root).name) or "base"
    base.bodies = [root]
    node_of = {root: base}
    notes = []
    for b in bodies[1:]:
        par = node_of[int(m.body_parentid[b])]
        js = [j for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b])]
        hs = [j for j in js if hinge_ok(j)]
        skipped = [m.joint(j).name for j in js if j not in hs]
        if skipped:
            notes.append(f"joint {', '.join(skipped)} welded")
        if not hs:
            node_of[b] = par
            par.bodies.append(b)
            continue
        cur = par
        for k, j in enumerate(hs):
            nd = Node(j, m.joint(j).name)
            nd.parent = cur if cur is not base else None
            cur.children.append(nd)
            nd.anchor = loc(d.xanchor[j])
            ax = rot(d.xaxis[j])
            nd.axis = ax / np.linalg.norm(ax)
            if m.jnt_limited[j]:
                nd.range = tuple(float(np.degrees(x)) for x in m.jnt_range[j])
            if key is not None:
                nd.init = float(np.degrees(key[m.jnt_qposadr[j]] - m.qpos0[m.jnt_qposadr[j]]))
            for pat, val in (init or {}).items():
                if re.search(pat, nd.name):
                    nd.init = float(val)
            t = act.get(j)
            for pat, val in (tau or {}).items():
                if re.search(pat, nd.name):
                    t = float(val)
            if t is None and m.jnt_actfrclimited[j]:
                t = float(max(abs(m.jnt_actfrcrange[j])))
            nd.tau = t if t else 20.0
            if damping == "source":
                nd.damping = round(float(m.dof_damping[m.jnt_dofadr[j]]), 6)
            nd.link = _ident(m.body(b).name) if k == len(hs) - 1 else _ident(nd.name) + "_link"
            if k == len(hs) - 1:
                nd.bodies = [b]
            cur = nd
        node_of[b] = cur
    nodes = [n for c in base.children for n in c.walk()]
    if not nodes:
        raise ValueError(f"{xml}: no hinge joints found")
    # avoid a link and a joint with one name
    jn = {n.name for n in nodes}
    for n in nodes + [base]:
        if n.link in jn:
            n.link += "_link"

    # motors: one alias per distinct peak torque
    taus = sorted({round(n.tau, 2) for n in nodes})
    alias = {}
    for t in taus:
        a = f"m{int(round(t))}"
        while a in alias.values():
            a += "b"
        alias[t] = a
    library = motors or {}
    motors = {a: generic_motor(a, t) for t, a in alias.items()}
    lighter = {}  # (peak torque, mass) -> alias of a motor that is lighter than the trend says, see ``lighten``
    chosen = set()  # motors of the library that ``motors`` puts on joints; nothing below changes their mass
    for n in nodes:
        n.motor = alias[round(n.tau, 2)]
        for pattern, file in library.items():
            if re.search(pattern, n.name):
                n.motor = file
                if file not in chosen:
                    chosen.add(file)
                    motors[file] = load_motor(file)
                break

    # feet: lowest colliding geom of each leaf link, if it is near the robot's lowest point
    def geom_low(g):
        t = int(m.geom_type[g])
        r = (
            float(m.geom_size[g, 0])
            if t in (mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_CAPSULE)
            else float(m.geom_rbound[g])
        )
        return float(d.geom_xpos[g, 2]) - r

    coll = [
        g
        for g in range(m.ngeom)
        if m.geom_bodyid[g] in bodies
        and (m.geom_contype[g] or m.geom_conaffinity[g])
        and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_PLANE
    ]
    if floating and coll:
        zmin = min(geom_low(g) for g in coll)
        for n in nodes:
            if n.children:
                continue
            gs = [g for g in coll if int(m.geom_bodyid[g]) in n.bodies]
            if not gs:
                continue
            g = min(gs, key=geom_low)
            if geom_low(g) > zmin + 0.06:
                continue
            t = int(m.geom_type[g])
            if t == mujoco.mjtGeom.mjGEOM_SPHERE:
                c, r = d.geom_xpos[g].copy(), float(m.geom_size[g, 0])
            else:
                r = float(min(x for x in m.geom_size[g] if x > 0)) if t != mujoco.mjtGeom.mjGEOM_MESH else 0.02
                r = min(max(r, 0.01), 0.04)
                c = d.geom_xpos[g].copy()
                c[2] = geom_low(g) + r
            n.foot = (loc(c) - n.anchor, r * 1000.0)

    # ---- what the source says about each link: mass, centre of mass, inertia about its joint axis, and the box
    # around its shapes ----
    for n in nodes + [base]:
        ms = [float(m.body_mass[b]) for b in n.bodies]
        n.src_mass = float(sum(ms))
        if n.src_mass > 0:
            n.src_com = sum(w * loc(d.xipos[b]) for w, b in zip(ms, n.bodies, strict=True)) / n.src_mass - n.anchor
        if n is not base:
            for w, b in zip(ms, n.bodies, strict=True):
                R = R0.T @ d.ximat[b].reshape(3, 3)
                r = (loc(d.xipos[b]) - n.anchor) / 1000.0
                r = r - n.axis * float(np.dot(r, n.axis))
                n.src_spin += float(n.axis @ R @ np.diag(m.body_inertia[b]) @ R.T @ n.axis) + w * float(np.dot(r, r))
        pts = [np.zeros(3)] + [c.anchor - n.anchor for c in n.children]
        if n.foot:
            pts.append(n.foot[0])
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g]) not in n.bodies or m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
                continue
            c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
            Rg = d.geom_xmat[g].reshape(3, 3)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    for sz in (-1, 1):
                        pts.append(loc(d.geom_xpos[g] + Rg @ (c + h * [sx, sy, sz])) - n.anchor)
        n.box = (np.min(pts, axis=0), np.max(pts, axis=0))

    # ---- where each motor sits ----
    # A motor sits on its joint, with the output face on the joint point, so that the rods of a leg lie in one
    # plane. The one motor of a link then slides along its axis until the link's centre of mass is as near the
    # source's as a slide along that axis brings it.
    def par(n: Node):
        return n.parent if n.parent is not None else base

    def carried(link: Node):
        return [c for c in nodes if par(c) is link]

    def mmass(n: Node):
        return float(motors[n.motor].properties["mass"])

    def foot_mass(n: Node):
        """A solid ball at 1200 kg/m^3, and not more than 15 % of the link it is on."""
        return min(1200.0 * 4 / 3 * math.pi * (n.foot[1] / 1000.0) ** 3, 0.15 * n.src_mass)

    def mdia(n: Node):
        return float(motors[n.motor].geometry["d_body"])

    def rfrac(n: Node):
        return float(motors[n.motor].properties["rotor_mass_frac"])

    def motor_z(n: Node):
        s = n.zs or (1.0 if float(np.dot(n.axis, n.anchor * [1, 1, 0])) >= -1e-6 else -1.0)
        return n.axis * s, s

    def centre(c: Node):
        """Centre of the motor of joint ``c`` in the frame of the link that carries it, mm."""
        z, _s = motor_z(c)
        return c.anchor - par(c).anchor + z * (c.shift - motors[c.motor].total_len / 2.0)

    def added(n: Node):
        """Mass of the motor parts and the foot on link ``n``; the rest of the source mass is its structure."""
        a = 0.0
        if n is not base:
            a += mmass(n) * rfrac(n)
        for c in carried(n):
            a += mmass(c) * (1.0 - rfrac(c))
        if n.foot:
            a += foot_mass(n)
        return a

    def settle():
        """Mirrored copies of a limb follow the limb they copy; then every link gets its structural mass."""
        for nb in nodes:
            nc = nb.canon
            if nc is None:
                continue
            nb.motor, nb.shift = nc.motor, nc.shift
            nb.zs = 1.0 if float(np.dot(nb.S * motor_z(nc)[0], nb.axis)) >= 0 else -1.0
            nb.com = None if nc.com is None else nb.S * nc.com
        for n in nodes + [base]:
            n.mass = max(n.src_mass - added(n), 0.002)

    def clamp(p, link: Node):
        return np.minimum(np.maximum(p, link.box[0]), link.box[1])

    def lighten():
        """The source can make a link lighter than the motor parts that the joints put on it: the rotor of its own
        motor and the stators of the motors it carries. The motors on such a link all get lighter by one factor,
        until they are 0.9 of what the link weighs without its foot. Leaves first, so that a motor made lighter
        there counts for the link above. Returns the joints whose motor changed."""
        changed = []
        for n in list(reversed(nodes)) + [base]:
            if n.canon is not None:
                continue
            foot = foot_mass(n) if n.foot else 0.0
            load, room = added(n) - foot, 0.9 * n.src_mass - foot
            if n.src_mass <= 0 or load <= room:
                continue
            mine = {id(c.canon or c): (c.canon or c) for c in ([] if n is base else [n]) + carried(n)}
            free = [c for c in mine.values() if c.motor not in chosen]
            fixed = load - sum(part(n, c) for c in mine.values() if c.motor not in chosen)
            if not free or room <= fixed:
                continue
            for c in free:
                weigh(c, mmass(c) * (room - fixed) / (load - fixed))
                changed.append(c.name)
            settle()
        return sorted(set(changed))

    def part(link: Node, c: Node):
        """Mass that the motor of joint ``c`` and of its mirrored copies puts on ``link``, kg."""
        kg = 0.0
        for x in ([] if link is base else [link]) + carried(link):
            if (x.canon or x) is c:
                kg += mmass(x) * (rfrac(x) if x is link else 1.0 - rfrac(x))
        return kg

    def weigh(c: Node, kg: float):
        """Give joint ``c`` a motor of its peak torque that weighs ``kg`` (not less than 5 g)."""
        t, kg = round(c.tau, 2), max(round(kg, 3), 0.005)
        if (t, kg) not in lighter:
            a = f"{alias[t]}_{int(round(kg * 1000))}g"
            lighter[(t, kg)], motors[a] = a, generic_motor(a, t, mass=kg)
        c.motor = lighter[(t, kg)]

    def centre_structures():
        """What the motors could not explain is the structure's: every link says where its own mass is centred,
        inside the box around the source link."""
        for n in nodes + [base]:
            n.com = None
        settle()
        got = measure(render()[0])
        for n in nodes + [base]:
            if n.canon is not None or n.src_mass <= 0:
                continue
            mass, com, own_mass, own_com = got[n.link][:4]
            if own_mass < 0.01:
                continue
            want = clamp(own_com + (n.src_com - com) * mass / own_mass, n)
            if float(np.linalg.norm(want - own_com)) > 0.5:
                n.com = want
        settle()

    def fit_masses() -> list:
        """One round for the links that the source builds with their motor away from the joint. Here every motor
        sits on its joint, so such a link balances too near that joint, even with its structure centred as far the
        other way as the box lets it be. The one motor the link carries then gets lighter: mass goes from its
        stator into the structure, until the link's centre of mass is the source's. Returns the joints whose motor
        changed."""
        got = measure(render()[0])
        changed = []
        for n in nodes:
            if n.canon is not None or n.src_mass <= 0:
                continue
            mine = [c for c in carried(n) if c.canon is None]
            mass, com, own_mass, own_com = got[n.link][:4]
            if len(mine) != 1 or len(carried(n)) != 1 or own_mass < 0.002:
                continue
            c = mine[0]
            if c.motor in chosen:
                continue
            left = (n.src_com - com) * mass  # first moment that is still missing, kg mm
            if float(np.linalg.norm(left)) < mass:  # the centre of mass is within 1 mm
                continue
            arm = (own_com if n.com is None else n.com) - centre(c)  # from the motor to the structure's centre
            less = float(np.dot(left, arm)) / max(float(np.dot(arm, arm)), 1e-9)  # kg to take out of the stator
            if less < 0.002 or mmass(c) <= 0.005:
                continue
            weigh(c, mmass(c) - less / (1.0 - rfrac(c)))
            changed.append(c.name)
        settle()
        return changed

    def measure(text):
        """Of every link of the robot that ``text`` describes: mass (kg), centre of mass (mm, link frame), the same
        two for its structure alone, and the link's moment of inertia about the axis of its joint (kg m^2)."""
        import tempfile

        from .mjcf import build
        from .shapes import mass_centre
        from .spec import load_spec, resolve

        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / f"{name}.yaml"
            f.write_text(text, encoding="utf-8")
            robot = resolve(load_spec(f))
            bm = build(robot, scene=False, floating=False).model
        own = {link.name: mass_centre(link.mass_prims) for link in robot.links()}  # the structure by itself
        out = {}
        for i in range(1, bm.nbody):
            spin, j = 0.0, int(bm.body_jntadr[i])
            if j >= 0 and bm.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE:
                u, R = bm.jnt_axis[j], np.zeros(9)
                mujoco.mju_quat2Mat(R, bm.body_iquat[i])
                R = R.reshape(3, 3)
                r = bm.body_ipos[i] - bm.jnt_pos[j]
                r = r - u * float(np.dot(r, u))
                spin = float(u @ R @ np.diag(bm.body_inertia[i]) @ R.T @ u)
                spin += float(bm.body_mass[i]) * float(np.dot(r, r))
            name_i = bm.body(i).name
            out[name_i] = (float(bm.body_mass[i]), bm.body_ipos[i] * 1000.0, *own[name_i], spin)
        return out

    def follow_com(text) -> float:
        """One round: slide the one motor of every link along its axis towards the source's centre of mass.
        Returns the largest move, mm."""
        got = measure(text)
        moved = 0.0
        for n in nodes:
            if n.canon is not None or n.src_mass <= 0:
                continue
            mass, com = got[n.link][:2]
            mine = [c for c in carried(n) if c.canon is None]
            if len(mine) != 1 or len(carried(n)) != 1:
                continue
            c = mine[0]
            z, _s = motor_z(c)
            along = float(np.dot((n.src_com - com) * mass, z)) / (mmass(c) * (1.0 - rfrac(c)))
            here = centre(c)
            step = float(np.dot(clamp(here + along * z, n) - here, z))
            c.shift += step
            moved = max(moved, abs(step))
            t = c.shift - motors[c.motor].total_len / 2.0  # the motor centre, from the joint point along z
            if t > 0:  # the centre is past the joint point: turn the motor round so its output faces the joint
                c.zs = -motor_z(c)[1]
                c.shift = motors[c.motor].total_len / 2.0 - t
        settle()
        return moved

    def make_room():
        """Slide back the motors that were not placed by a centre of mass (several on one link, the root) where the
        next link carries a motor on their output face."""
        for n in nodes:
            if n.canon is not None:
                continue
            p = par(n)
            if p is not base and len(carried(p)) == 1:
                continue  # placed by the centre of mass of its link
            z, _s = motor_z(n)
            r = motors[n.motor].geometry["d_body"] / 2.0
            for c in carried(n):
                q = centre(c)
                t = float(np.dot(q, z))
                if float(np.linalg.norm(q - t * z)) > r:
                    continue
                mo = motors[c.motor]
                side = abs(float(np.dot(motor_z(c)[0], z))) < 0.7  # the next motor lies across this one's axis
                reach = mo.geometry["d_body"] / 2.0 if side else mo.total_len / 2.0
                if -2.0 * mo.geometry["d_body"] < t - reach < n.shift:
                    n.shift = t - reach
        settle()

    def render():
        """The robot file as text, for the motor places the nodes hold now."""
        # ---- group mirrored limbs under each link into templates ----
        params, used_names = [], set()
        templates = {}

        def pname(base_name, comp):
            nm = _ident(re.sub(r"(_joint|_Joint)$", "", base_name)) + "_" + comp
            k, out = 2, nm
            while out in used_names:
                out = f"{nm}{k}"
                k += 1
            used_names.add(out)
            return out

        def shift_text(n: Node, z, comps):
            """The shift as a number, or as a formula that keeps the motor where it is on the link that carries it
            when the joint point moves along the motor axis: for a motor that sits nearer that link's origin than the
            joint."""
            k = int(np.argmax(np.abs(z)))
            v, s = float(n.delta[k]), float(np.sign(z[k]))
            ck = v + s * (n.shift - motors[n.motor].total_len / 2.0)
            if abs(z[k]) < 0.999 or comps[k] == "0" or abs(ck) >= abs(ck - v):
                return _n(n.shift, 1)
            return f"{_n(n.shift + s * v, 1)} {'-' if s > 0 else '+'} {comps[k]}"

        def emit_joint(n: Node, tname, group, strip, ind, lines, prev, in_tpl=False):
            """Write one template/inline joint. ``strip(name)`` gives the name used inside the template."""
            jn_ = strip(n.name)
            comps = []
            for i, c in enumerate("xyz"):
                v = float(n.delta[i])
                if abs(v) < 0.05:
                    comps.append("0")
                    continue
                p = pname(jn_, c)
                lo, hi = sorted((v * 0.5, v * 1.6))
                params.append((p, v, lo, hi, "mm", offset_desc(c, jn_, prev), group))
                comps.append(p)
            z, s = motor_z(n)
            pad = "  " * ind
            lines.append(f"{pad}- name: {jn_}")
            lines.append(f"{pad}  motor: {n.motor}")
            lines.append(f"{pad}  out: [{', '.join(comps)}]")
            lines.append(f"{pad}  z: {_vec(z)}")
            if abs(n.shift) > 0.05:
                lines.append(f"{pad}  motor_shift: {shift_text(n, z, comps)}")
            if s < 0:
                lines.append(f"{pad}  sign: -1")
            if n.range is not None:
                lines.append(f"{pad}  range: [{_n(n.range[0], 2)}, {_n(n.range[1], 2)}]")
            if abs(n.init) > 1e-6:
                lines.append(f"{pad}  init: {_n(n.init, 2)}")
            if n.damping is not None:
                lines.append(f"{pad}  damping: {_n(n.damping, 6)}")
            lines.append(f"{pad}  link:")
            lines.append(f"{pad}    name: {strip(n.link)}")
            lines.append(f"{pad}    mass: {_n(n.mass)}")
            if n.com is not None:
                lines.append(f"{pad}    com: [{', '.join(_n(x, 1) for x in n.com)}]")
            lines.append(f"{pad}    shape: {{type: ball_rod, ball: false}}")
            if n.foot is not None:
                fc = []
                for i, c in enumerate("xyz"):
                    v = float(n.foot[0][i])
                    if abs(v) < 0.05:
                        fc.append("0")
                        continue
                    p = pname(strip(n.link) + "_foot", c)
                    lo, hi = sorted((v * 0.5, v * 1.6))
                    params.append((p, v, lo, hi, "mm", foot_offset_desc(c, jn_), group))
                    fc.append(p)
                pr = pname(strip(n.link) + "_foot", "r")
                params.append((pr, n.foot[1], n.foot[1] * 0.5, n.foot[1] * 2, "mm", FOOT_RADIUS, group))
                lines.append(f"{pad}    foot: {{pos: [{', '.join(fc)}], r: {pr}, mass: {_n(foot_mass(n))}}}")
            if n.children:
                lines.append(f"{pad}    children:")
                emit_children(n, strip, ind + 3, lines, group, jn_, inside=in_tpl)

        def emit_children(parent: Node, strip, ind, lines, group, prev, inside=False):
            kids = list(parent.children)
            done = set()
            pad = "  " * ind
            for a in kids:
                if id(a) in done:
                    continue
                mates = []
                if not inside:
                    for b in kids:
                        if b is a or id(b) in done:
                            continue
                        for S in REFLECTIONS:
                            if _match(a, b, S):
                                mates.append((b, S))
                                break
                if not mates:
                    done.add(id(a))
                    emit_joint(a, None, group if inside else _group(a), strip, ind, lines, prev, in_tpl=inside)
                    continue
                members = [(a, np.ones(3))] + mates
                # canonical limb: left (y > 0) and front (x > 0) if there is one
                members.sort(key=lambda t: (-np.sign(round(t[0].delta[1], 1)), -np.sign(round(t[0].delta[0], 1))))
                canon = members[0][0]
                Sc = members[0][1]
                tname = _tpl_name(canon, templates)
                cn = [n.name for n in canon.walk()] + [n.link for n in canon.walk()]
                cpre = _common_prefix(cn)

                def cstrip(s, p=cpre):
                    return s[len(p) :] if p and s.startswith(p) else s

                tl = []
                emit_joint(canon, tname, _group(canon), cstrip, 1, tl, None if parent is base else prev, in_tpl=True)
                templates[tname] = tl
                for b, Sb in members:
                    done.add(id(b))
                    S = Sb * Sc  # canonical -> this member
                    if b is not canon:
                        twin = {id(x): y for x, y in zip(canon.walk(), b.walk(), strict=False)}
                        for x, y in zip(canon.walk(), b.walk(), strict=False):
                            y.canon, y.S, y.twin = x, S, twin
                    bn = [n.name for n in b.walk()] + [n.link for n in b.walk()]
                    bpre = _common_prefix(bn)
                    item = [f"use: {tname}"]
                    same = cpre and bpre and all(x[len(bpre) :] == y[len(cpre) :] for x, y in zip(bn, cn, strict=False))
                    if same:
                        item.append(f"prefix: {bpre}")
                    elif b is not canon or not cpre:
                        mp = ", ".join(f"{cstrip(y)}: {x}" for x, y in zip(bn, cn, strict=False) if cstrip(y) != x)
                        if mp:
                            item.append(f"names: {{{mp}}}")
                    elif cpre:
                        item.append(f"prefix: {cpre}")
                    if not np.allclose(S, 1):
                        item.append(f"reflect: [{', '.join(str(int(x)) for x in S)}]")
                    ov = []
                    for nc, nb in zip(canon.walk(), b.walk(), strict=False):
                        o = []
                        zc, sc_ = motor_z(nc)
                        sb = float(np.sign(np.dot(S * zc, nb.axis)))
                        if sb != sc_:
                            o.append(f"sign: {int(sb)}")
                        if nb.range is not None and (
                            nc.range is None or max(abs(np.subtract(nb.range, nc.range))) > 0.05
                        ):
                            o.append(f"range: [{_n(nb.range[0], 2)}, {_n(nb.range[1], 2)}]")
                        if abs(nb.init - nc.init) > 0.01:
                            o.append(f"init: {_n(nb.init, 2)}")
                        if o:
                            ov.append(f"{cstrip(nc.name)}: {{{', '.join(o)}}}")
                    if ov:
                        item.append(f"joints: {{{', '.join(ov)}}}")
                    lines.append(f"{pad}- {{{', '.join(item)}}}")

        def _group(n: Node):
            s = " ".join(x.name.lower() for x in n.walk())
            if any(k in s for k in ("shoulder", "elbow", "wrist")):
                return "Arm"
            if any(
                k in s for k in ("hip", "knee", "thigh", "calf", "haa", "hfe", "kfe", "ankle", "abad", "_hx", "_kn")
            ):
                return "Leg"
            if any(k in s for k in ("waist", "torso", "head", "neck")):
                return "Torso"
            return "Chain"

        def _tpl_name(n: Node, existing):
            base_name = {"Arm": "arm", "Leg": "leg", "Torso": "torso"}.get(_group(n), "limb")
            nm, k = base_name, 2
            while nm in existing:
                nm = f"{base_name}{k}"
                k += 1
            existing[nm] = None
            return nm

        body_lines = []
        emit_children(base, lambda s: s, 2, body_lines, "Chain", None)

        # ---- write the YAML ----
        src_mass = float(sum(m.body_mass[b] for b in bodies))
        lens = [float(np.linalg.norm(n.delta)) for n in nodes if n.parent is not None]
        rod = float(np.clip(0.09 * (np.mean(lens) if lens else 200.0), 12, 36))
        out = [
            f'# Written by "bones import" from {source or Path(xml).name}. You can edit the parameters; '
            "importing again overwrites this file.",
            f"name: {name}",
            f"label: {label or name}",
        ]
        if description:
            out.append(f"description: {json.dumps(description, ensure_ascii=False)}")
        if zh:
            out.append("zh:")
            out += [f"  {k}: {v}" for k, v in zh.items() if k in ("label", "description")]
        meta = ["kind: benchmark", f"order: {order}", f'source: "{source or Path(xml).name}"']
        if license:
            meta.append(f'license: "{license}"')
        out.append("meta:")
        out += [f"  {x}" for x in meta]
        compare_line = f"  compare: {{mass_src: {_n(src_mass)}, ndof_src: {len(nodes)}}}"
        out.append(compare_line)
        out.append(
            "  # A point on each joint axis and the axis direction at the source model's zero pose (base frame, mm), "
            "for checking"
        )
        out.append("  source_joints:")
        for n in nodes:
            out.append(
                f"    {n.name}: [{', '.join(_n(x, 2) for x in n.anchor)}, {', '.join(_n(x, 4) for x in n.axis)}]"
            )
        opts = [
            f"floating: {'true' if floating else 'false'}",
            "mirror_axes: false",
            f"rod_diameter: {_n(rod, 1)}",
            "ball_scale: 0.9",
        ]
        if not floating:
            opts.append(f"base_height: {_n(p0[2] * 1000, 1)}")
        if abs(float(servo_gain) - 1.0) > 1e-9:
            opts.append(f"servo_gain: {_n(servo_gain)}")
        out.append(f"options: {{{', '.join(opts)}}}")
        out.append("params:")
        w = max(len(p[0]) for p in params) if params else 4
        for p, v, lo, hi, _unit, desc, group in params:
            fields = f"value: {_n(v, 2)}, min: {_n(lo, 1)}, max: {_n(hi, 1)}, desc: {desc}, group: {group}"
            out.append(f"  {p + ':':{w + 1}s} {{{fields}}}")
        out.append("motors:")
        listed = [(t, None, a) for t, a in alias.items()] + [(t, kg, a) for (t, kg), a in lighter.items()]
        for t, kg, a in sorted(listed, key=lambda e: (e[0], -(e[1] or 1e9))):
            users = sum(1 for n in nodes if n.motor == a)
            if users:
                given = "" if kg is None else f", mass: {_n(kg, 3)}"
                out.append(f"  {a}: {{generic: {{tau_peak: {_n(t, 2)}{given}}}}}   # {users} joints")
        for a in sorted(chosen):
            users = sum(1 for n in nodes if n.motor == a)
            out.append(f"  {a}: {{file: {a}}}   # {users} joints")
        if any(v for v in templates.values()):
            out.append("templates:")
            for tn, tl in templates.items():
                out.append(f"  {tn}:")
                first = tl[0].replace("- name:", "  name:", 1)
                out.append("  " + first)
                out += ["  " + x for x in tl[1:]]
        out.append("base:")
        out.append(f"  name: {base.link}")
        out.append(f"  mass: {_n(base.mass)}")
        if base.com is not None:
            out.append(f"  com: [{', '.join(_n(x, 1) for x in base.com)}]")
        if floating and len(base.children) >= 3:
            out.append("  shape: {type: auto}")
        else:
            out.append("  shapes:")
            out.append("    - {type: ball_rod}")
            if not floating:
                out.append("    - {type: cylinder, p0: [0, 0, 0], p1: [0, 0, 12], r: 70}")
        out.append("  children:")
        out += body_lines
        return "\n".join(out) + "\n", compare_line, src_mass

    text, compare_line, src_mass = render()  # this first pass also finds the mirrored limbs
    settle()
    lightened = lighten()
    if lightened:
        notes.append(f"lighter motors on {len(lightened)} joints, so that their links weigh what the source says")

    def centre_on_links():
        """Every motor is centred where the link that carries it reaches its axis: at the foot of the perpendicular
        from that link's own joint point. Its output faces the joint point of the link it turns. A motor of the root
        link keeps its output face on the joint point."""
        for c in nodes:
            if c.canon is not None or c.parent is None:
                continue
            off = c.anchor - c.parent.anchor
            along = float(np.dot(off, motor_z(c)[0]))
            if along < -0.5:
                c.zs, along = -motor_z(c)[1], -along
            c.shift = motors[c.motor].total_len / 2.0 - along
        settle()

    def slide_motors():
        if slide == "link":
            centre_on_links()
            return
        for _ in range(12):  # every motor on its joint, slid along its axis
            if follow_com(render()[0]) < 0.2:
                break

    slide_motors()
    centre_structures()
    if motor_mass == "source":
        fitted = set()
        for _ in range(12):
            now = fit_masses()
            if not now:
                break
            fitted.update(now)
            for n in nodes + [base]:
                n.com = None
            settle()
            slide_motors()
            centre_structures()
        if fitted:
            notes.append(f"lighter motors on {len(fitted)} joints, so that their links balance where the source's do")
    make_room()
    centre_structures()
    text, compare_line, src_mass = render()
    got = measure(text)
    errs = {n.link: float(np.linalg.norm(got[n.link][1] - n.src_com)) for n in nodes + [base] if n.src_mass > 0}
    # a mirrored copy of a limb follows the limb it copies, also where the source is not mirrored exactly
    com_err = max(errs[n.link] for n in nodes + [base] if n.canon is None and n.link in errs)
    if verbose:
        for n in nodes + [base]:
            where = ""
            if n is not base:
                spin = got[n.link][4] / n.src_spin if n.src_spin > 0 else 0.0
                where = f", inertia about its joint {spin:4.2f} of the source's, motor {n.motor} slid {n.shift:6.1f} mm"
            print(f"    {n.link:26s} {n.src_mass:7.3f} kg  centre of mass off by {errs.get(n.link, 0):5.1f} mm{where}")

    path = Path(out_dir or library_dirs("robots")[0]) / f"{name}.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")

    # ---- appearance meshes ----
    if skin:
        _write_skin(m, d, name, bodies, node_of, base, R0, p0, max_faces)

    # ---- compare with the source ----
    cmp_ = compare(path)
    errors = f"max_joint_err_mm: {_n(cmp_['max_joint_err_mm'], 4)}, max_axis_err_deg: {_n(cmp_['max_axis_err_deg'], 4)}"
    errors += f", max_com_err_mm: {_n(com_err, 1)}"
    text = path.read_text(encoding="utf-8").replace(compare_line, f"{compare_line[:-1]}, {errors}}}")
    path.write_text(text, encoding="utf-8")
    if notes:
        print("  note:", "; ".join(sorted(set(notes))))
    print(
        f"  {name}: {len(nodes)} joints, source mass {src_mass:.2f} kg, generated {cmp_['mass']:.2f} kg, "
        f"max joint error {cmp_['max_joint_err_mm']:.4f} mm, axis {cmp_['max_axis_err_deg']:.4f} deg, "
        f"link centre of mass within {com_err:.1f} mm"
    )
    return path


def compare(spec_path) -> dict:
    """Build the spec and measure how far its joint axes are from the ones recorded from the source."""
    from .mjcf import build
    from .spec import load_spec, resolve

    robot = resolve(load_spec(spec_path))
    ref = (robot.meta or {}).get("source_joints") or {}
    b = build(robot, scene=False, floating=False)
    m = b.model
    dd = mujoco.MjData(m)
    mujoco.mj_forward(m, dd)  # zero pose
    base = dd.xpos[m.body(robot.base.name).id]
    perr, aerr = 0.0, 0.0
    for nme, v in ref.items():
        j = m.joint(nme).id
        a = (dd.xanchor[j] - base) * 1000.0
        ax = dd.xaxis[j]
        u = np.array(v[3:6], float)
        dp = a - np.array(v[:3], float)
        dp = dp - u * float(np.dot(dp, u))  # sliding along the axis does not matter
        perr = max(perr, float(np.linalg.norm(dp)))
        aerr = max(aerr, float(np.degrees(np.arccos(np.clip(np.dot(ax, u), -1, 1)))))
    return {"max_joint_err_mm": perr, "max_axis_err_deg": aerr, "mass": b.info["mass"], "ndof": b.info["ndof"]}


def _write_skin(m, d, name, bodies, node_of, base, R0, p0, max_faces):
    from .skins import write_pack

    G = mujoco.mjtGeom
    vis = [
        g
        for g in range(m.ngeom)
        if int(m.geom_bodyid[g]) in bodies
        and m.geom_contype[g] == 0
        and m.geom_conaffinity[g] == 0
        and m.geom_type[g] not in (G.mjGEOM_PLANE, G.mjGEOM_HFIELD)
    ]
    if not vis:
        vis = [
            g
            for g in range(m.ngeom)
            if int(m.geom_bodyid[g]) in bodies and m.geom_type[g] not in (G.mjGEOM_PLANE, G.mjGEOM_HFIELD)
        ]
    raw, links = {}, {}
    for g in vis:
        if m.geom_rgba[g, 3] < 0.05:
            continue
        if m.geom_type[g] == G.mjGEOM_MESH:
            keyk = ("mesh", int(m.geom_dataid[g]))
            if keyk not in raw:
                raw[keyk] = _mesh_arrays(m, keyk[1])
        else:
            pm = _primitive_mesh(m, g)
            if pm is None:
                continue
            keyk = ("prim", g)
            raw[keyk] = pm
        nd = node_of[int(m.geom_bodyid[g])]
        rgba = m.geom_rgba[g].copy()
        if m.geom_matid[g] >= 0:
            mid_ = int(m.geom_matid[g])
            rgba = m.mat_rgba[mid_].copy()
            tex = [int(t) for t in np.atleast_1d(m.mat_texid[mid_]) if t >= 0]
            if tex:  # textured: use the texture's mean colour, we do not ship textures
                t = tex[0]
                n = int(m.tex_height[t]) * int(m.tex_width[t]) * int(m.tex_nchannel[t])
                px = np.asarray(m.tex_data[int(m.tex_adr[t]) : int(m.tex_adr[t]) + n], float).reshape(
                    -1, int(m.tex_nchannel[t])
                )
                rgba[:3] = rgba[:3] * px[:, :3].mean(0) / 255.0
        Rg = R0.T @ d.geom_xmat[g].reshape(3, 3)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, Rg.ravel())
        pos = R0.T @ (d.geom_xpos[g] - p0) - nd.anchor / 1000.0
        links.setdefault(nd.link, []).append(
            {
                "key": keyk,
                "pos": [round(float(x), 6) for x in pos],
                "quat": [round(float(x), 6) for x in q],
                "rgba": [round(float(x), 3) for x in rgba],
            }
        )
    if not raw:
        return None
    total = sum(len(f) for _, f in raw.values())
    meshes, index = [], {}
    for k, (v, f) in raw.items():
        target = max(200, int(max_faces * len(f) / total)) if total > max_faces else len(f)
        v2, f2 = decimate(v, f, target)
        index[k] = len(meshes)
        meshes.append({"name": f"{k[0]}{k[1]}", "verts": v2, "faces": f2})
    for items in links.values():
        for it in items:
            it["mesh"] = index[it.pop("key")]
    return write_pack(name, links, meshes)
