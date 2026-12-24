"""Resolved robot tree -> MuJoCo model (MjSpec, MuJoCo >= 4.2).

Geom groups
  0  feet, floor and terrain
  1  motors (stator, back, flange, adapter, markers)
  2  link shells (plates, rods, balls, body box)
  3  vendor appearance meshes ("skin"), hidden by default in MuJoCo viewers
  4  accessories (phone, ...)

Contact
  The contact shapes are the shapes that are drawn: the cylinders of each motor, the rods and plates of each link,
  the trunk, the feet and the body of the phone. The feet collide with everything. The others touch the floor and
  the terrain and pass through each other (see ``C_GROUND``). ``contype`` and ``conaffinity`` of a geom say which
  it is: 1 and 1 for a foot, 2 and 0 for a shape that touches the ground only, 0 and 0 for a picture.
  Pictures only (see ``NO_CONTACT_ROLES``): the glass ball that the link style ``bone`` draws around a motor, the
  marks on a motor (cable outlet, the two direction marks), the lenses of the phone, a skin, and the output flange
  of a motor that carries an adapter disc, which lies between the motor body and the wider disc.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .shapes import COLORS
from .spec import Robot

MM = 1e-3
G_COLLIDE, G_MOTOR, G_LINK, G_SKIN, G_ACC = 0, 1, 2, 3, 4
# Collision bits. C_ALL: feet, floor, terrain (and every link shape with collide_links). C_GROUND: a shape that
# touches only the floor and the terrain: a knee or the trunk meets the ground and a step, while the parts of the
# robot still pass through each other. Floor and terrain accept both.
C_ALL, C_GROUND = 1, 2
# Roles of shapes that are drawn and never touch anything: the glass ball around a motor (link style ``bone``), the
# cable outlet and the direction marks of a motor, the lenses of the phone.
NO_CONTACT_ROLES = frozenset({"ball", "outlet", "marker", "lens"})
_GEOM = {
    "box": mujoco.mjtGeom.mjGEOM_BOX,
    "sphere": mujoco.mjtGeom.mjGEOM_SPHERE,
    "capsule": mujoco.mjtGeom.mjGEOM_CAPSULE,
    "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER,
    "ellipsoid": mujoco.mjtGeom.mjGEOM_ELLIPSOID,
}


def mat2quat(R) -> list:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, dtype=float).reshape(9))
    return q.tolist()


def axisangle_quat(axis, deg) -> list:
    q = np.zeros(4)
    mujoco.mju_axisAngle2Quat(q, np.asarray(axis, dtype=float), math.radians(deg))
    return q.tolist()


@dataclass
class Build:
    robot: Robot
    spec: mujoco.MjSpec
    model: mujoco.MjModel
    roles: dict = field(default_factory=dict)  # geom name -> role
    owners: dict = field(default_factory=dict)  # geom name -> joint/link that owns it
    base_height: float = 0.0
    info: dict = field(default_factory=dict)
    # names of shapes that are drawn, would touch the floor in the home pose, and are left out of contact for that
    below_feet: tuple = ()

    def xml(self) -> str:
        return self.spec.to_xml()

    def home_qpos(self) -> np.ndarray:
        m = self.model
        if m.nkey:
            return m.key_qpos[0].copy()
        return m.qpos0.copy()


class _Builder:
    def __init__(
        self,
        robot: Robot,
        floating: bool,
        scene: bool,
        skin,
        terrain,
        mass_model: bool = False,
        inertials: dict | None = None,
        no_ground=frozenset(),
    ):
        self.r = robot
        self.mass_model = mass_model  # build from the spec's own shapes (they define mass and inertia)
        self.inertials = inertials  # body name -> (mass, ipos, iquat, inertia) to impose
        self.floating = floating
        self.scene = scene
        self.skin = skin or {}
        self.terrain = terrain
        self.roles, self.owners = {}, {}
        self.collide_links = bool(robot.options.get("collide_links"))
        self.servo_gain = float(robot.options.get("servo_gain", 1.0))
        # A robot on a fixed base has no contact shapes. The answer comes from the robot file and not from
        # ``floating``: a model built with its base held, as the viewer builds it, says which shapes collide in
        # the model that is exported.
        self.ground_contact = bool(robot.options.get("floating", True)) and bool(
            robot.options.get("ground_contact", True)
        )
        self.no_ground = no_ground  # names of shapes left out of ground contact (see build)
        s = mujoco.MjSpec()
        s.modelname = robot.name
        s.compiler.degree = False
        s.option.timestep = 0.002
        s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        s.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        s.option.impratio = 10.0
        self.s = s
        self.foot_sites = []
        self.touch = []

    # -- helpers --
    def geom(self, body, p, owner, group, collide=False, picture=False):
        name = f"{owner}_{p['tag']}"
        n, i = name, 1
        while n in self.roles:
            i += 1
            n = f"{name}{i}"
        if picture or p["role"] in NO_CONTACT_ROLES:
            ct, ca = 0, 0
        elif collide:
            ct, ca = C_ALL, C_ALL
        elif self.ground_contact and n not in self.no_ground:
            ct, ca = C_GROUND, 0
        else:
            ct, ca = 0, 0
        kw = dict(
            name=n,
            rgba=list(p["rgba"]),
            group=group,
            mass=max(float(p.get("mass", 0.0)), 0.0),
            contype=ct,
            conaffinity=ca,
        )
        k = p["kind"]
        if k == "box":
            body.add_geom(
                type=_GEOM[k],
                pos=(p["pos"] * MM).tolist(),
                quat=mat2quat(p["mat"]),
                size=(p["half"] * MM).tolist(),
                **kw,
            )
        elif k == "sphere":
            body.add_geom(type=_GEOM[k], pos=(p["pos"] * MM).tolist(), size=[p["r"] * MM, 0, 0], **kw)
        elif k == "ellipsoid":
            body.add_geom(
                type=_GEOM[k],
                pos=(p["pos"] * MM).tolist(),
                quat=mat2quat(p["mat"]),
                size=(p["half"] * MM).tolist(),
                **kw,
            )
        else:
            p0, p1 = p["p0"] * MM, p["p1"] * MM
            if np.linalg.norm(p1 - p0) < 1e-6:
                body.add_geom(type=_GEOM["sphere"], pos=p0.tolist(), size=[p["r"] * MM, 0, 0], **kw)
            else:
                body.add_geom(type=_GEOM[k], fromto=p0.tolist() + p1.tolist(), size=[p["r"] * MM, 0, 0], **kw)
        self.roles[n] = p["role"]
        self.owners[n] = owner
        return n

    def site(self, body, name, pos_mm, rgba, size=0.004):
        body.add_site(name=name, pos=(np.asarray(pos_mm) * MM).tolist(), size=[size, 0, 0], rgba=rgba, group=0)

    # -- tree --
    def link(self, body, link):
        from .shapes import recentred, rotor_prims, stator_prims

        prims = link.mass_prims if self.mass_model else link.prims
        if self.mass_model and link.com is not None:
            prims = recentred(prims, link.com)  # the link says where its own mass is centred
        for p in prims:
            self.geom(body, p, link.name, G_LINK, collide=self.collide_links)
        if self.inertials and link.name in self.inertials:
            mass, ipos, iquat, inertia = self.inertials[link.name]
            body.explicitinertial = True
            body.mass, body.ipos, body.iquat, body.inertia = mass, ipos, iquat, inertia
        for sk in self.skin.get(link.name, []):
            self.s_skin_geom(body, link, sk)
        if link.foot is not None:
            f = link.foot
            n = f"{link.name}_foot"
            body.add_geom(
                name=n,
                type=_GEOM["sphere"],
                pos=(f["pos"] * MM).tolist(),
                size=[f["r"] * MM, 0, 0],
                rgba=list(COLORS["foot"]),
                group=G_COLLIDE,
                contype=1,
                conaffinity=1,
                condim=3,
                friction=[float(self.r.options["foot_friction"]), 0.02, 0.001],
                mass=float(f.get("mass", 1200.0 * 4 / 3 * math.pi * (f["r"] * MM) ** 3)),
            )
            self.roles[n] = "foot"
            self.owners[n] = link.name
            sn = f"{link.name}_foot_site"
            body.add_site(
                name=sn,
                pos=(f["pos"] * MM).tolist(),
                size=[f["r"] * MM * 1.08, 0, 0],
                rgba=[0.2, 0.9, 0.5, 0.25],
                group=1,
            )
            self.s.add_sensor(
                name=f"{link.name}_touch",
                type=mujoco.mjtSensor.mjSENS_TOUCH,
                objtype=mujoco.mjtObj.mjOBJ_SITE,
                objname=sn,
            )
            self.foot_sites.append(sn)
        for mnt in link.mounts:
            from .accessories import add_mount

            add_mount(self, body, link, mnt)
        for j in link.joints:
            m = j.motor
            for p in stator_prims(j):
                self.geom(body, p, j.name, G_MOTOR)
            self.site(body, f"{j.name}_mount", j.p_mount, [0.16, 0.47, 0.95, 1], 0.005)
            self.site(body, f"{j.name}_back", j.p_back, [0.55, 0.57, 0.62, 1])
            quat = [1, 0, 0, 0]
            if j.locked is not None:
                quat = axisangle_quat(j.axis, j.locked)
            child = body.add_body(name=j.child.name, pos=(j.p_link * MM).tolist(), quat=quat)
            if j.locked is None:
                kw = dict(
                    name=j.name,
                    type=mujoco.mjtJoint.mjJNT_HINGE,
                    axis=j.axis.tolist(),
                    armature=float(j.armature if j.armature is not None else m.armature),
                    damping=float(j.damping if j.damping is not None else m.properties["damping"]),
                    frictionloss=float(m.properties["frictionloss"]),
                )
                if j.range is not None:
                    kw["range"] = [math.radians(j.range[0]), math.radians(j.range[1])]
                    kw["limited"] = mujoco.mjtLimited.mjLIMITED_TRUE
                child.add_joint(**kw)
                tau = float(m.properties["tau_peak"])
                a = self.s.add_actuator(name=j.name, target=j.name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
                # position servo; default gains follow Draft's scaling with peak torque, times the robot's servo_gain
                a.set_to_position(
                    kp=float(j.kp if j.kp is not None else 1.43 * tau * self.servo_gain),
                    kv=float(j.kd if j.kd is not None else 0.071 * tau * self.servo_gain),
                )
                a.forcelimited = True
                a.forcerange = [-tau, tau]
                if j.range is not None:
                    a.ctrllimited = True
                    a.ctrlrange = [math.radians(j.range[0]), math.radians(j.range[1])]
            covered = float(m.geometry["h_adapter"]) > 0  # the flange lies under the adapter disc
            for p in rotor_prims(j):
                self.geom(child, p, j.name, G_MOTOR, picture=covered and p["role"] == "flange")
            self.site(child, f"{j.name}_out", j.face_in_child - j.z * m.geometry["h_adapter"], [0.95, 0.26, 0.21, 1])
            self.link(child, j.child)

    def s_skin_geom(self, body, link, sk):
        mname = sk["mesh"]
        if mname not in self._meshes:
            self.s.add_mesh(name=mname, file=str(sk["file"]))
            self._meshes.add(mname)
        n = f"{link.name}_skin_{len([k for k in self.roles if k.startswith(link.name + '_skin_')])}"
        body.add_geom(
            name=n,
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mname,
            pos=list(sk["pos"]),
            quat=list(sk["quat"]),
            rgba=list(sk.get("rgba", [0.7, 0.7, 0.7, 1])),
            group=G_SKIN,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )
        self.roles[n] = "skin"
        self.owners[n] = link.name

    def build(self, base_z: float):
        s, r = self.s, self.r
        self._meshes = set()
        w = s.worldbody
        if self.scene:
            s.add_texture(
                name="grid",
                type=mujoco.mjtTexture.mjTEXTURE_2D,
                builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                width=512,
                height=512,
                rgb1=[0.22, 0.24, 0.28],
                rgb2=[0.26, 0.28, 0.33],
            )
            mat = s.add_material(name="grid", texrepeat=[4, 4], reflectance=0.05)
            mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid"
            s.add_texture(
                name="sky",
                type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                width=256,
                height=256,
                rgb1=[0.55, 0.65, 0.80],
                rgb2=[0.10, 0.12, 0.16],
            )
            w.add_light(pos=[0, 0, 4], dir=[0.2, 0.2, -1], diffuse=[0.9, 0.9, 0.9])
            if self.terrain is None:
                w.add_geom(
                    name="floor",
                    type=mujoco.mjtGeom.mjGEOM_PLANE,
                    size=[0, 0, 0.05],
                    material="grid",
                    contype=C_ALL,
                    conaffinity=C_ALL | C_GROUND,
                    group=G_COLLIDE,
                )
                self.roles["floor"] = "floor"
        if self.terrain is not None:
            from .terrain import add_terrain

            add_terrain(self, self.terrain)
        base = w.add_body(name=r.base.name, pos=[0, 0, base_z])
        if self.floating:
            base.add_freejoint(name="floating_base")
        base.add_site(name="imu", pos=[0, 0, 0], size=[0.006, 0, 0], rgba=[0.9, 0.8, 0.1, 1], group=1)
        s.add_sensor(
            name="imu_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu"
        )
        s.add_sensor(
            name="imu_gyro", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu"
        )
        self.link(base, r.base)
        return base


def _geom_low(model, data, g) -> float:
    """Lowest world z of a geom: exact for sphere, capsule, cylinder, box and ellipsoid, else its bounding sphere."""
    G = mujoco.mjtGeom
    t, c, s = model.geom_type[g], data.geom_xpos[g], model.geom_size[g]
    R = data.geom_xmat[g].reshape(3, 3)
    if t == G.mjGEOM_SPHERE:
        return float(c[2] - s[0])
    if t == G.mjGEOM_CAPSULE:
        return float(c[2] - abs(R[2, 2]) * s[1] - s[0])
    if t == G.mjGEOM_CYLINDER:
        return float(c[2] - abs(R[2, 2]) * s[1] - s[0] * math.sqrt(max(0.0, 1.0 - R[2, 2] ** 2)))
    if t == G.mjGEOM_BOX:
        return float(c[2] - np.abs(R[2]) @ s)
    if t == G.mjGEOM_ELLIPSOID:
        return float(c[2] - np.linalg.norm(R[2] * s))
    return float(c[2] - model.geom_rbound[g])


def _lowest_point(model, data) -> float:
    """Lowest z of the colliding geoms (fall back to all robot geoms)."""
    zs_c, zs_all = [], []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] == 0:
            continue
        t = model.geom_type[g]
        rb = model.geom_rbound[g]
        if t == mujoco.mjtGeom.mjGEOM_SPHERE:
            rb = model.geom_size[g, 0]
        z = data.geom_xpos[g, 2] - rb
        zs_all.append(z)
        if model.geom_contype[g] & C_ALL:
            zs_c.append(z)
    zs = zs_c or zs_all
    return float(min(zs)) if zs else 0.0


def build(
    robot: Robot,
    *,
    floating: bool | None = None,
    scene: bool = True,
    skin: dict | None = None,
    terrain: dict | None = None,
    ground_clearance: float = 0.0,
) -> Build:
    """Compile the robot. The base is placed so the lowest foot touches the ground in the home pose."""
    floating = bool(robot.options.get("floating", True)) if floating is None else floating
    fixed_z = robot.options.get("base_height")

    inertials = None
    if robot.options.get("link_style", "spec") != "spec" or any(link.com is not None for link in robot.links()):
        # a schematic link style only changes what is drawn: take every body's inertia from the spec's shapes,
        # moved to where a link says its own mass is centred
        ref = _Builder(robot, floating, False, None, None, mass_model=True)
        ref.build(0.0)
        mr = ref.s.compile()
        inertials = {
            mr.body(i).name: (
                float(mr.body_mass[i]),
                mr.body_ipos[i].tolist(),
                mr.body_iquat[i].tolist(),
                mr.body_inertia[i].tolist(),
            )
            for i in range(1, mr.nbody)
        }

    def once(z, no_ground=frozenset()):
        b = _Builder(robot, floating, scene, skin, terrain, inertials=inertials, no_ground=no_ground)
        b.build(z)
        return b

    b = once(0.0)
    model = b.s.compile()
    data = mujoco.MjData(model)
    init = {j.name: math.radians(j.init) for j in robot.joints() if j.locked is None}
    for n, v in init.items():
        data.qpos[model.joint(n).qposadr[0]] = v
    mujoco.mj_forward(model, data)
    z = float(fixed_z) * MM if fixed_z is not None else -_lowest_point(model, data) + ground_clearance
    # A ground-only shape that would already touch the floor in the home pose (an ankle motor that reaches below
    # the sole) is left out of contact, so the robot stands on its feet and nothing else.
    skip = frozenset(
        model.geom(g).name
        for g in range(model.ngeom)
        if model.geom_contype[g] == C_GROUND and _geom_low(model, data, g) + z < 1e-3
    )
    if terrain is not None:
        z += float(terrain.get("spawn_height", 0.0))
    b = once(z, skip)
    model = b.s.compile()
    q = model.qpos0.copy()
    for n, v in init.items():
        q[model.joint(n).qposadr[0]] = v
    ctrl = np.zeros(model.nu)
    for i in range(model.nu):
        jid = model.actuator_trnid[i, 0]
        ctrl[i] = q[model.jnt_qposadr[jid]]
    b.s.add_key(name="home", qpos=q.tolist(), ctrl=ctrl.tolist())
    model = b.s.compile()
    info = {
        "mass": float(model.body_subtreemass[1]) if model.nbody > 1 else 0.0,
        "ndof": int(sum(1 for j in robot.joints() if j.locked is None)),
        "base_height": z,
        "nbody": int(model.nbody - 1),
    }
    return Build(
        robot=robot,
        spec=b.s,
        model=model,
        roles=b.roles,
        owners=b.owners,
        base_height=z,
        info=info,
        below_feet=tuple(sorted(skip)),
    )


def keypoints(build_: Build, qpos=None) -> dict:
    """World positions (metres) of every key-point site at ``qpos`` (default: home)."""
    m = build_.model
    d = mujoco.MjData(m)
    d.qpos[:] = build_.home_qpos() if qpos is None else qpos
    mujoco.mj_forward(m, d)
    out = {}
    for i in range(m.nsite):
        n = m.site(i).name
        if n.endswith(("_mount", "_out", "_back")):
            out[n] = d.site_xpos[i].copy()
    return out
