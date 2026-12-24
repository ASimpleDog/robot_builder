"""Robot spec (YAML) -> resolved kinematic tree.

Spec layout (lengths in mm, angles in degrees, frames x forward / y left / z up):

    name: asimpledog
    params:                       # numbers or expressions of earlier params
      thigh_len: {value: 196.5, min: 100, max: 400}
      shank_len: "1.37 * thigh_len"
    motors:
      rs06: {file: rs06}          # motors/rs06.yaml, exposes rs06_d_body ... to expressions
    templates:
      leg: { ...joint definition... }
    base:
      name: trunk
      shape: {type: box, size: [body_len, body_width, body_height]}
      children:
        - {use: leg, prefix: FL_, reflect: [1, 1, 1]}
        - {use: leg, prefix: FR_, reflect: [1, -1, 1]}

``label``, ``description`` and the ``desc`` and ``group`` of a parameter are English. An optional ``zh`` block gives
their Chinese texts (see ``texts.py``).

A joint definition places one motor on its parent link and carries the child link:

    name: hfe
    motor: rs06
    out: [hip_x, hfe_face_y, 0]   # P_out in the parent link frame (or pos: for P_mount)
    z: [0, 1, 0]                  # motor axis, from the back towards the output
    x: [1, 0, 0]                  # cable outlet direction (optional)
    sign: 1                       # hinge axis = sign * z
    range: [-90, 90]
    init: 30                      # home angle
    keep_foot: true               # another home angle than 0 leaves the foot of this leg where it is (optional)
    link: {name: hip, shape: {type: l_plate}, children: [...]}

Every link frame is parallel to its parent's frame when all joint angles are 0, and
its origin is the centre of the face the driving motor's output presents to it.
"""

from __future__ import annotations

import copy
import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .expr import ExprError, evaluate, evaluate_vec
from .motors import SIZE_KEYS, Motor, read_yaml, resolve_motors
from .texts import check_zh

PACKAGE_DIR = Path(__file__).resolve().parent
LIBRARY_DIR = PACKAGE_DIR / "library"  # the robots, motors and skins that come with the package
ROBOTS_DIR = LIBRARY_DIR / "robots"
MOTORS_DIR = LIBRARY_DIR / "motors"
HOME_VARIABLE = "BONES_HOME"


def library_dirs(kind: str) -> list[Path]:
    """The folders searched for ``kind`` ("robots", "motors", "skins", "motor_skins" or "phones"): the folder of that
    name under ``$BONES_HOME`` if the variable is set, then the one that comes with the package. New files
    are written to the first."""
    home = os.environ.get(HOME_VARIABLE)
    own = [Path(home).expanduser() / kind] if home else []
    return own + [LIBRARY_DIR / kind]


def library_file(kind: str, filename: str) -> Path | None:
    """The first file of that name in ``library_dirs``, or None."""
    for d in library_dirs(kind):
        if (d / filename).is_file():
            return d / filename
    return None


class SpecError(ValueError):
    """A robot spec that cannot be read or resolved. The message names the place in the spec."""


_REGISTERED: dict[str, dict] = {}  # specs written in code, by name (see register_spec)


def register_spec(spec: dict) -> str:
    """Make a spec that was written in code known by its name, for this process: ``list_robots``, ``load_spec``
    and the web viewer then find it like a spec file. Returns the name."""
    if not isinstance(spec, dict) or "base" not in spec or not spec.get("name"):
        raise SpecError("a robot spec needs a 'name' and a 'base' link")
    _REGISTERED[str(spec["name"])] = copy.deepcopy(spec)
    return str(spec["name"])


def registered_spec(name: str) -> dict | None:
    """The spec registered under ``name``, or None."""
    d = _REGISTERED.get(name)
    return copy.deepcopy(d) if d is not None else None


@dataclass
class Param:
    name: str
    value: float
    expr: str | None = None  # set for derived params
    min: float | None = None
    max: float | None = None
    step: float | None = None
    unit: str = "mm"
    desc: str = ""
    group: str = ""

    @property
    def independent(self) -> bool:
        return self.expr is None

    def to_dict(self):
        return {
            k: getattr(self, k) for k in ("name", "value", "expr", "min", "max", "step", "unit", "desc", "group")
        } | {"independent": self.independent}


@dataclass
class Joint:
    name: str
    motor: Motor
    p_mount: np.ndarray  # in the parent link frame, mm
    z: np.ndarray  # unit, motor axis back -> output
    x: np.ndarray  # unit, cable outlet
    sign: float = 1.0
    range: tuple | None = None  # degrees
    init: float = 0.0  # degrees, home pose
    locked: float | None = None  # degrees; if set the joint is frozen at this angle
    armature: float | None = None
    damping: float | None = None  # N m s/rad at the joint; None: the damping of the motor
    kp: float | None = None
    kd: float | None = None
    child: Link = None
    parent: Link = None
    semantic: str = ""  # e.g. hip_pitch, knee; used for retargeting correspondences
    frame: str = "out"  # where the child link frame sits: "out" (output face) or "center" (motor centre)
    origin: np.ndarray | None = None  # the joint point: origin of the child link frame, in the parent link frame
    shift: float = 0.0  # mm the motor is slid along its axis away from the place ``frame`` gives it
    keep_foot: bool = False  # the leg's other joints follow this joint's home angle so the foot stays (see _keep_feet)

    @property
    def y(self):
        return np.cross(self.z, self.x)

    @property
    def p_out(self):
        return self.p_mount + self.z * self.motor.geometry["h_flange"]

    @property
    def p_back(self):
        return self.p_mount - self.z * self.motor.stator_len

    @property
    def p_face(self):
        """Centre of the face the next link bolts to (flange plus adapter disc), in the parent link frame."""
        return self.p_mount + self.z * self.motor.out_offset

    @property
    def p_center(self):
        return 0.5 * (self.p_back + self.p_face)

    @property
    def p_link(self):
        """Origin of the child link frame, in the parent link frame."""
        if self.origin is not None:
            return self.origin
        return self.p_center if self.frame == "center" else self.p_face

    @property
    def face_in_child(self):
        """The output face seen from the child link frame (zero when the frame sits on the face and the motor is
        not slid along its axis)."""
        return self.p_face - self.p_link

    @property
    def axis(self):
        return self.sign * self.z


@dataclass
class Link:
    name: str
    shape_defs: list = field(default_factory=list)
    joints: list = field(default_factory=list)  # child joints
    driven_by: Joint | None = None
    foot: dict | None = None  # {pos: np3, r: float}
    mass: float | None = None  # structural mass override, kg
    com: np.ndarray | None = None  # where that structural mass is centred, mm, link frame; None: where its shapes are
    mounts: list = field(default_factory=list)  # accessories (phone, ...)
    semantic: str = ""
    prims: list = field(default_factory=list)  # filled by shapes.resolve_shapes
    mass_prims: list = field(default_factory=list)  # the spec's own shapes; they carry the mass


@dataclass
class Robot:
    name: str
    label: str
    description: str
    params: list
    env: dict
    motors: dict
    base: Link
    options: dict
    presets: dict
    meta: dict
    raw: dict
    zh: dict = field(default_factory=dict)  # the Chinese texts of the file (see texts.py)

    def links(self):
        out = []

        def rec(link):
            out.append(link)
            for j in link.joints:
                rec(j.child)

        rec(self.base)
        return out

    def joints(self):
        return [link.driven_by for link in self.links() if link.driven_by is not None]


DEFAULT_OPTIONS = {
    "floating": True,  # free joint on the base in exported MJCF
    "mirror_axes": True,  # reflected instances get physically mirrored joint axes
    "link_density": 1200.0,  # kg/m^3 for plates and rods
    "shell_thickness": 3.0,  # mm, balls are treated as thin shells for mass
    "body_density": 654.0,  # kg/m^3 for box bodies without an explicit mass (Draft quadruped torso)
    "plate_thickness": 5.0,  # mm
    "rod_diameter": 20.0,  # mm
    "ball_scale": 1.0,
    "link_style": "bone",  # one of shapes.LINK_STYLES: how links are drawn (see shapes._styled)
    "bone_ratio": 0.24,  # rod radius / joint-ball radius in the bone style
    "collide_links": False,  # step 1: mechanism only, the parts pass through each other
    "ground_contact": True,  # a floating robot's trunk, links and motors still rest on the ground when it falls over
    "foot_friction": 0.8,
    "servo_gain": 1.0,  # multiplies the kp and kd that a motor's peak torque gives its joint
}


def list_robots(robots_dir: Path | None = None, drafts: bool = True) -> list[str]:
    """Names of the robot specs in ``robots_dir`` (default: every folder of ``library_dirs("robots")``).

    ``drafts=False`` leaves out the files marked ``meta: {draft: true}``.
    """
    dirs = [Path(robots_dir)] if robots_dir is not None else library_dirs("robots")
    names = {p.stem for d in dirs for p in d.glob("*.yaml")}
    names = sorted(names | set(_REGISTERED) if robots_dir is None else names)
    return names if drafts else [n for n in names if not is_draft(n, robots_dir)]


def is_draft(name: str, robots_dir: Path | None = None) -> bool:
    """True when the robot file ``name`` marks itself as a draft with ``meta: {draft: true}``.

    A draft builds by name like any other robot. The lists leave it out: ``bones list``, the viewer, the static
    site, ``find_robots`` and the MCP tool ``list_robots``.
    """
    try:
        return bool((load_spec(name, robots_dir).get("meta") or {}).get("draft"))
    except (SpecError, OSError, ValueError):
        return False


def show_drafts() -> bool:
    """True when the environment variable ``BONES_DRAFTS`` asks the lists to include draft robots."""
    return os.environ.get("BONES_DRAFTS", "").strip().lower() in ("1", "true", "yes", "on")


def _merge(base, over):
    """``over`` on top of ``base``: mappings merge key by key, anything else is replaced."""
    if isinstance(base, dict) and isinstance(over, dict):
        out = dict(base)
        for k, v in over.items():
            out[k] = _merge(base[k], v) if k in base else v
        return out
    return over


def spec_path(name: str, robots_dir: Path | None = None) -> Path | None:
    """The file of the robot spec ``name``: in ``robots_dir`` if given, else the first in the robots folders."""
    if robots_dir is not None:
        p = Path(robots_dir) / f"{name}.yaml"
        return p if p.is_file() else None
    return library_file("robots", f"{name}.yaml")


def with_parent(d: dict, robots_dir: Path | None = None, me: Path | None = None) -> dict:
    """``extends: other`` starts from another spec and lays this one over it, so a version of a robot that only
    switches an option or moves a few numbers is a few lines long. The other spec is looked for next to this one
    first, then in the robots folders."""
    if not (isinstance(d, dict) and d.get("extends")):
        return d
    d = dict(d)
    name = d.pop("extends")
    parent = spec_path(name, robots_dir) or spec_path(name)
    if parent is None:
        raise SpecError(f"extends: spec '{name}' not found")
    if me is not None and parent.resolve() == Path(me).resolve():
        raise SpecError(f"{parent.name}: a spec cannot extend itself")
    base = load_spec(parent)
    base.pop("name", None)
    return _merge(base, d)


def load_spec(name_or_path, robots_dir: Path | None = None) -> dict:
    """Read a robot spec: the name of one in the robots folders (or registered in code), or the path of a YAML
    file."""
    if robots_dir is None and str(name_or_path) in _REGISTERED:
        return with_parent(registered_spec(str(name_or_path)))
    p = Path(name_or_path)
    if not p.suffix:
        found = spec_path(str(name_or_path), robots_dir)
        if found is None:
            known = ", ".join(list_robots(robots_dir, drafts=show_drafts()))
            raise SpecError(f"no robot named '{name_or_path}'; the robots are: {known}")
        p = found
    if not p.exists():
        raise SpecError(f"robot file not found: {p}")
    d = with_parent(read_yaml(p.read_text(encoding="utf-8")), p.parent, p)
    if not isinstance(d, dict) or "base" not in d:
        raise SpecError(f"{p.name}: a robot spec needs a 'base' link")
    d.setdefault("name", p.stem)
    return d


# -- params -------------------------------------------------------------------


def _resolve_params(raw: dict, env: dict, overrides: dict, options: dict | None = None) -> list[Param]:
    """Evaluate the params in order. One marked ``when: <option>`` belongs to an optional part: it always has a value
    (expressions may use it) but is listed, and so shown and varied, only while that option is on."""
    out = []
    for name, d in (raw or {}).items():
        if not isinstance(d, dict):
            d = {"value": d} if isinstance(d, (int, float)) else {"expr": d}
        meta = {k: d.get(k) for k in ("min", "max", "step")}
        common = dict(unit=d.get("unit", "mm"), desc=d.get("desc", ""), group=d.get("group", ""))
        try:
            if "expr" in d and name not in overrides:
                val = evaluate(d["expr"], env)
                p = Param(name, val, expr=str(d["expr"]), **common)
            else:
                val = float(overrides[name]) if name in overrides else evaluate(d.get("value", 0.0), env)
                p = Param(name, val, min=meta["min"], max=meta["max"], step=meta["step"], **common)
                if p.min is None:
                    p.min = round(min(0.3 * val, 3 * val), 3) if val != 0 else -100.0
                if p.max is None:
                    p.max = round(max(0.3 * val, 3 * val), 3) if val != 0 else 100.0
        except ExprError as e:
            raise SpecError(f"param '{name}': {e}") from None
        env[name] = p.value
        if d.get("when") is None or (options or {}).get(str(d["when"])):
            out.append(p)
    return out


# -- tree expansion -------------------------------------------------------------


def _unit(v, what):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    if n < 1e-9:
        raise SpecError(f"{what}: zero-length direction")
    return v / n


def _perp_x(z, x=None):
    """A unit x axis perpendicular to z, as close as possible to the requested one."""
    cands = [x] if x is not None else []
    cands += [np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), np.array([0, 1.0, 0])]
    for c in cands:
        c = np.asarray(c, dtype=float)
        p = c - z * np.dot(c, z)
        if np.linalg.norm(p) > 1e-6:
            return p / np.linalg.norm(p)
    raise SpecError("cannot build a motor x axis")


class _Expander:
    def __init__(self, spec, env, motors, options):
        self.spec, self.env, self.motors, self.options = spec, env, motors, options
        self.templates = spec.get("templates") or {}
        self.names = set()

    def _name(self, n, kind):
        if n in self.names:
            raise SpecError(f"duplicate {kind} name '{n}'")
        self.names.add(n)
        return n

    def _final(self, env, prefix, n):
        mapped = (env.get("__names__") or {}).get(n)
        return str(mapped) if mapped else prefix + n

    def link(self, d, env, S, prefix, driven_by=None) -> Link:
        d = d or {}
        lname = self._name(self._final(env, prefix, str(d.get("name", "link"))), "link/joint")
        shapes = d.get("shapes")
        if shapes is None:
            shapes = [d["shape"]] if d.get("shape") else [{"type": "auto"}]
        L = Link(
            name=lname,
            shape_defs=[self._shape(s, env, S, lname) for s in shapes],
            driven_by=driven_by,
            semantic=str(d.get("semantic", "")),
        )
        if d.get("mass") is not None:
            L.mass = self._num(d["mass"], env, f"{lname}.mass")
        if d.get("com") is not None:
            L.com = S * np.array(self._vec(d["com"], env, f"{lname}.com"))
        if d.get("foot"):
            f = d["foot"]
            L.foot = {
                "pos": S * np.array(self._vec(f.get("pos", [0, 0, 0]), env, f"{lname}.foot.pos")),
                "r": self._num(f.get("r", 20), env, f"{lname}.foot.r"),
            }
            if f.get("mass") is not None:  # kg; without it the ball is solid at 1200 kg/m^3
                L.foot["mass"] = self._num(f["mass"], env, f"{lname}.foot.mass")
        for m in d.get("mounts") or []:
            mm = dict(m)
            mm["pos"] = S * np.array(self._vec(m.get("pos", [0, 0, 0]), env, f"{lname}.mount.pos"))
            for k in ("pitch", "yaw", "roll"):
                if k in m:
                    mm[k] = self._num(m[k], env, f"{lname}.mount.{k}")
            L.mounts.append(mm)
        for c in d.get("children") or []:
            if c.get("when") is not None and not self.options.get(str(c["when"])):
                continue  # an optional part, switched by an option of that name
            if "use" in c:
                tname = c["use"]
                if tname not in self.templates:
                    raise SpecError(f"{lname}: unknown template '{tname}'")
                env2 = dict(env)
                env2["__joints__"] = c.get("joints") or {}  # per-instance joint settings (range, init, sign)
                env2["__names__"] = c.get("names") or {}  # template name -> final name, when a prefix cannot do it
                for k, v in (c.get("with") or {}).items():
                    env2[k] = self._num(v, env, f"{lname}.with.{k}")
                S2 = S * np.array([float(x) for x in c.get("reflect", [1, 1, 1])])
                off = np.array(self._vec(c.get("offset", [0, 0, 0]), env, f"{lname}.offset"))
                j = self.joint(
                    copy.deepcopy(self.templates[tname]), env2, S2, prefix + str(c.get("prefix", "")), L, off
                )
            else:
                j = self.joint(c, env, S, prefix, L, np.zeros(3))
            L.joints.append(j)
        return L

    def joint(self, d, env, S, prefix, parent: Link, offset) -> Joint:
        ov = (env.get("__joints__") or {}).get(str(d.get("name", "joint")))
        if ov:
            d = {**d, **ov}
        jname = self._name(self._final(env, prefix, str(d.get("name", "joint"))), "link/joint")
        mname = d.get("motor")
        if mname not in self.motors:
            raise SpecError(f"joint '{jname}': unknown motor '{mname}'")
        motor = self.motors[mname]
        z = _unit(S * np.array(self._vec(d.get("z", [0, 0, 1]), env, f"{jname}.z")), f"{jname}.z")
        x = _perp_x(z, S * np.array(self._vec(d["x"], env, f"{jname}.x")) if d.get("x") is not None else None)
        frame = str(d.get("frame", "center" if "center" in d else "out"))
        if frame not in ("out", "center"):
            raise SpecError(f"joint '{jname}': frame must be 'out' or 'center'")
        half = (motor.out_offset - motor.stator_len) / 2.0  # from the mounting face to the motor centre, along z
        if "out" in d:
            p_mount = S * np.array(self._vec(d["out"], env, f"{jname}.out")) - z * motor.geometry["h_flange"]
        elif "center" in d:
            p_mount = S * np.array(self._vec(d["center"], env, f"{jname}.center")) - z * half
        else:
            p_mount = S * np.array(self._vec(d.get("pos", [0, 0, 0]), env, f"{jname}.pos"))
        p_mount = p_mount + offset
        # the joint point stays where it is; only the motor slides along its axis
        origin = p_mount + z * (half if frame == "center" else motor.out_offset)
        shift = self._num(d.get("motor_shift", 0), env, f"{jname}.motor_shift")
        p_mount = p_mount + z * shift
        sign = float(d.get("sign", 1))
        if self.options["mirror_axes"]:
            sign *= float(np.prod(S))
        rng = d.get("range")
        if rng is not None:
            rng = tuple(self._num(v, env, f"{jname}.range") for v in rng)
        J = Joint(
            name=jname,
            motor=motor,
            p_mount=p_mount,
            z=z,
            x=x,
            sign=sign,
            range=rng,
            init=self._num(d.get("init", 0), env, f"{jname}.init"),
            locked=None if d.get("locked") is None else self._num(d["locked"], env, f"{jname}.locked"),
            armature=None if d.get("armature") is None else float(d["armature"]),
            damping=None if d.get("damping") is None else float(d["damping"]),
            kp=None if d.get("kp") is None else float(d["kp"]),
            kd=None if d.get("kd") is None else float(d["kd"]),
            parent=parent,
            semantic=str(d.get("semantic", "")),
            frame=frame,
            origin=origin,
            shift=shift,
            keep_foot=bool(d.get("keep_foot", False)),
        )
        J.child = self.link(d.get("link") or {"name": d.get("name", "joint") + "_link"}, env, S, prefix, driven_by=J)
        return J

    def _shape(self, s, env, S, owner):
        s = dict(s)
        t = s.get("type", "auto")
        out = {"type": t}
        for k, v in s.items():
            if k == "type":
                continue
            if k in ("size",):
                out[k] = np.abs(np.array(self._vec(v, env, f"{owner}.shape.{k}")))
            elif k in ("pos", "p0", "p1", "bulge_dir"):
                out[k] = S * np.array(self._vec(v, env, f"{owner}.shape.{k}"))
            elif isinstance(v, (int, float, str)) and not isinstance(v, bool) and k not in ("color", "name", "to"):
                try:
                    out[k] = self._num(v, env, f"{owner}.shape.{k}")
                except SpecError:
                    out[k] = v
            else:
                out[k] = v
        if "bulge" in out:
            for k in ("bulge", "bulge_angle"):
                if isinstance(out.get(k), str):
                    raise SpecError(f"{owner}.shape.{k}: '{out[k]}' is not a number or an expression of parameters")
            out["_mirror"] = float(np.prod(S))  # a mirrored copy bows to the mirrored side
        return out

    def _num(self, v, env, what):
        try:
            return evaluate(v, env)
        except ExprError as e:
            raise SpecError(f"{what}: {e}") from None

    def _vec(self, v, env, what):
        try:
            return evaluate_vec(v, env)
        except ExprError as e:
            raise SpecError(f"{what}: {e}") from None


def _turn(axis, deg) -> np.ndarray:
    """The rotation by ``deg`` degrees about the unit vector ``axis``."""
    t = np.radians(deg)
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + np.sin(t) * k + (1.0 - np.cos(t)) * (k @ k)


def _foot_point(chain, link, angles) -> np.ndarray:
    """Centre of the foot of ``link`` in the base frame (mm), with the joints of ``chain`` at ``angles`` (degrees)."""
    R, p = np.eye(3), np.zeros(3)
    for j, q in zip(chain, angles, strict=True):
        p = p + R @ j.p_link
        R = R @ _turn(j.axis, q)
    return p + R @ link.foot["pos"]


def _keep_feet(robot: Robot, stated: set) -> None:
    """Home angles for the legs that have a joint marked ``keep_foot``.

    The home angles of the robot file hold for that joint at 0. When its home angle (or the angle it is locked at)
    is another one, the free joints between the base and the foot take the home angles that leave the centre of the
    foot where it was, each inside its range. Where the ranges do not allow that, the foot ends as near as they do.
    A leg is left as it is when one of these joints has a home angle in ``stated``: the names of the joints whose
    home angle a preset, the spec's ``joints`` or the caller wrote.
    """
    for mark in [j for j in robot.joints() if j.keep_foot]:
        chain, j = [], mark
        while j is not None:
            chain.insert(0, j)
            j = j.parent.driven_by
        link = mark.child
        while link.foot is None and link.joints:
            chain.append(link.joints[0])
            link = link.joints[0].child
        turn = mark.locked if mark.locked is not None else mark.init
        free = [k for k, j in enumerate(chain) if j is not mark and j.locked is None]
        if link.foot is None or not free or abs(turn) < 1e-12 or any(chain[k].name in stated for k in free):
            continue
        q = np.array([j.locked if j.locked is not None else j.init for j in chain], dtype=float)
        at = chain.index(mark)
        q[at] = 0.0
        target = _foot_point(chain, link, q)
        lo = np.array([chain[k].range[0] if chain[k].range else -np.inf for k in free])
        hi = np.array([chain[k].range[1] if chain[k].range else np.inf for k in free])
        steps = int(np.ceil(abs(turn) / 10.0))  # in steps of at most 10 degrees, so the leg stays on its branch
        for n in range(1, steps + 1):
            q[at] = turn * n / steps
            for _ in range(60):
                miss = _foot_point(chain, link, q) - target
                if np.linalg.norm(miss) < 1e-9:
                    break
                J = np.zeros((3, len(free)))
                for c, k in enumerate(free):
                    dq = q.copy()
                    dq[k] += 1e-4
                    J[:, c] = (_foot_point(chain, link, dq) - target - miss) / 1e-4
                step = np.linalg.lstsq(J, -miss, rcond=None)[0]
                # a joint at the end of its range that would leave it stays there; the others do what they can
                held = ((q[free] <= lo + 1e-12) & (step < 0)) | ((q[free] >= hi - 1e-12) & (step > 0))
                if held.any() and not held.all():
                    step[:] = 0.0
                    step[~held] = np.linalg.lstsq(J[:, ~held], -miss, rcond=None)[0]
                elif held.all():
                    break
                size = np.linalg.norm(step)
                if size < 1e-10:
                    break
                q[free] = np.clip(q[free] + step * min(1.0, 10.0 / size), lo, hi)
        for k in free:
            chain[k].init = float(round(q[k], 6))


def resolve(
    spec: dict,
    *,
    overrides: dict | None = None,
    motor_overrides: dict | None = None,
    preset: str | None = None,
    options: dict | None = None,
    joints: dict | None = None,
    motors_dir: Path | None = None,
) -> Robot:
    """Evaluate params, expand templates and return the resolved tree.

    ``overrides`` maps a parameter to a value, ``motor_overrides`` a motor alias to ``{dimension or property: value}``.
    ``joints`` maps a joint to its home angle in degrees, or to ``{"init": angle}`` or ``{"locked": angle}`` (``None``
    unlocks); it is applied on top of ``preset``.
    """
    spec = copy.deepcopy(spec)
    overrides = dict(overrides or {})
    presets = spec.get("presets") or {}
    joint_over: dict = {}

    def lay(more):
        for jn, jo in (more or {}).items():
            before = joint_over.get(jn) or {}
            joint_over[jn] = {**before, **({"init": jo} if isinstance(jo, (int, float)) else (jo or {}))}

    lay(spec.get("joints"))  # joint settings by final name, written at the top of the spec
    if preset:
        if preset not in presets:
            raise SpecError(f"unknown preset '{preset}'")
        pz = presets[preset] or {}
        overrides = {**(pz.get("params") or {}), **overrides}
        lay(pz.get("joints"))
    lay(joints)
    opts = dict(DEFAULT_OPTIONS)
    opts.update(spec.get("options") or {})
    opts.update(options or {})
    gain = opts.get("servo_gain")
    if isinstance(gain, bool) or not isinstance(gain, int | float) or not gain > 0:
        raise SpecError(f"option servo_gain: {gain!r} is not a positive number")

    motor_defs = dict(spec.get("motors") or {})
    used = set()

    def collect(d):
        if isinstance(d, dict):
            if "motor" in d:
                used.add(d["motor"])
            for v in d.values():
                collect(v)
        elif isinstance(d, list):
            for v in d:
                collect(v)

    collect(spec.get("base"))
    collect(spec.get("templates"))
    motors_dirs = [Path(motors_dir)] if motors_dir is not None else library_dirs("motors")
    for m in sorted(used):
        if m not in motor_defs:
            if any((d / f"{m}.yaml").exists() for d in motors_dirs):
                motor_defs[m] = {"file": m}
            else:
                raise SpecError(f"motor '{m}' is not defined in 'motors:' and motors/{m}.yaml does not exist")
    motors = resolve_motors(motor_defs, motors_dirs, motor_overrides)

    env: dict = {}
    for alias, m in motors.items():
        for k in SIZE_KEYS:
            env[f"{alias}_{k}"] = m.geometry[k]
        env[f"{alias}_out_offset"] = m.out_offset
        env[f"{alias}_stator_len"] = m.stator_len
        env[f"{alias}_mass"] = m.properties["mass"]
    params = _resolve_params(spec.get("params"), env, overrides, opts)

    ex = _Expander(spec, env, motors, opts)
    base = ex.link(spec["base"], env, np.ones(3), "")

    try:
        zh = check_zh(spec.get("zh"))
    except ValueError as e:
        raise SpecError(str(e)) from None
    robot = Robot(
        name=spec.get("name", "robot"),
        label=spec.get("label", spec.get("name", "robot")),
        description=spec.get("description", ""),
        params=params,
        env=env,
        motors=motors,
        base=base,
        options=opts,
        presets=presets,
        meta=spec.get("meta") or {},
        raw=spec,
        zh=zh,
    )
    jmap = {j.name: j for j in robot.joints()}
    for jn, jo in joint_over.items():
        if jn not in jmap:
            raise SpecError(f"preset '{preset}': unknown joint '{jn}'" if preset else f"unknown joint '{jn}'")
        if "init" in jo:
            jmap[jn].init = float(jo["init"])
        if "locked" in jo:
            jmap[jn].locked = None if jo["locked"] is None else float(jo["locked"])
    _keep_feet(robot, {jn for jn, jo in joint_over.items() if "init" in jo})

    from .shapes import resolve_shapes

    try:
        resolve_shapes(robot)
    except SpecError:
        raise
    except ValueError as e:
        raise SpecError(str(e)) from None
    return robot
