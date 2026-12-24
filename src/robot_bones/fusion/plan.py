"""The part list the Fusion side is built from.

``fusion_plan`` resolves a spec and writes down every motor, link, joint and key point with each length as a
Fusion expression in the spec's own parameters, so the Fusion design follows its user parameters the way the MJCF
follows the spec. The expressions are found by probing: the spec is resolved once per parameter with that parameter
nudged, which gives the slope of every length in every parameter, and a few times more with all parameters nudged
at once, which shows which lengths are not a weighted sum of parameters. The radius of the ball that contains a
motor is such a length; it is a Fusion parameter of its own and the sums may use it. What is left is written as
plain numbers.

A rod that MuJoCo gets as a chain of capsules (an arc for a ``bulge``, the L or Z of the ``bent`` style) goes to
Fusion as one swept body: its path is written here as points with expressions, see ``_arc`` and ``_poly``.

Each link also lists its frames, under the names the MJCF uses: the link's own frame (the MuJoCo body), the three
key points of each motor (``<joint>_mount``, ``<joint>_out``, ``<joint>_back``, with the motor's axes), the foot and,
on the base, ``imu``. Every configuration row says where each frame is in that pose.

A phone on a link (``accessories.py``) is a part of its own under ``accessories``. Its tilt is a sine and a cosine
of a parameter, so the part list keeps the phone's shapes and frames fixed in the part and gives the tilt as the
angle of the joint that holds the part on its link.
"""

from __future__ import annotations

import math

import numpy as np

from ..motors import SIZE_KEYS as GEOM_KEYS
from ..shapes import rotor_prims, stator_prims
from ..spec import Robot, resolve

SCHEMA = 1
TOL = 1e-6  # mm: a length that misses its weighted sum by more than this is not written as an expression
FUSION_UNITS = {"mm": "mm", "deg": "deg", "kg": "kg", "": ""}


class Aff:
    """A weighted sum of variables plus a constant: ``c0 + sum(c[name] * name)``."""

    __slots__ = ("c0", "c", "exact")

    def __init__(self, c0=0.0, c=None, exact=True):
        self.c0 = float(c0)
        self.c = dict(c or {})
        self.exact = exact  # False: the quantity is not a weighted sum, ``c0`` is its value and ``c`` is empty

    def __add__(self, o):
        o = o if isinstance(o, Aff) else Aff(o)
        c = dict(self.c)
        for k, v in o.c.items():
            c[k] = c.get(k, 0.0) + v
        return Aff(self.c0 + o.c0, c, self.exact and o.exact)

    __radd__ = __add__

    def __neg__(self):
        return self * -1.0

    def __sub__(self, o):
        return self + (-(o if isinstance(o, Aff) else Aff(o)))

    def __mul__(self, k):
        k = float(k)
        return Aff(self.c0 * k, {n: v * k for n, v in self.c.items()}, self.exact)

    __rmul__ = __mul__

    def at(self, values: dict) -> float:
        return self.c0 + sum(v * values[n] for n, v in self.c.items())

    @property
    def constant(self) -> bool:
        return all(abs(v) < 1e-9 for v in self.c.values())


def _num(v: float) -> str:
    """A number as short as it can be written without losing a micrometre."""
    s = f"{v:.9f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def expression(a: Aff, variables: dict, values: dict, unit: str = "mm") -> str:
    """``a`` as a Fusion expression of the given unit. ``variables`` maps a name to its unit."""
    u = f" {unit}" if unit else ""
    terms = []
    for n, k in a.c.items():
        if abs(k) < 1e-9:
            continue
        vu = variables[n]
        if vu == unit:
            body = n if abs(abs(k) - 1.0) < 1e-9 else f"{_num(abs(k))} * {n}"
        elif vu == "":
            body = f"{_num(abs(k))}{u} * {n}"
        else:
            body = f"{_num(abs(k))}{u} * ({n} / 1 {vu})"
        terms.append((k < 0, body))
    c0 = a.at(values) - sum(k * values[n] for n, k in a.c.items() if abs(k) >= 1e-9)
    c0 = round(c0, 7)
    if abs(c0) >= 5e-7 or not terms:
        terms.append((c0 < 0, f"{_num(abs(c0))}{u}"))
    terms.sort(key=lambda t: t[0])  # what is added first, what is taken away after it
    out = ""
    for i, (neg, body) in enumerate(terms):
        if i == 0:
            out = f"-{body}" if neg else body
        else:
            out += f" - {body}" if neg else f" + {body}"
    return out


# -- measuring one resolved robot -------------------------------------------------


def _prim(p, to_local=None):
    """One primitive with its numbers as float arrays, moved into another frame by ``to_local(point, is_vector)``."""
    f = to_local or (lambda q, vec=False: np.asarray(q, float))
    d = {"kind": p["kind"], "tag": p["tag"], "role": p["role"], "rgba": tuple(float(c) for c in p["rgba"])}
    if p["kind"] in ("box", "ellipsoid"):
        d["pos"] = f(p["pos"])
        d["mat"] = np.column_stack([f(p["mat"][:, i], True) for i in range(3)])
        d["half"] = np.asarray(p["half"], float)
    elif p["kind"] == "sphere":
        d["pos"] = f(p["pos"])
        d["r"] = float(p["r"])
    else:
        d["p0"], d["p1"], d["r"] = f(p["p0"]), f(p["p1"]), float(p["r"])
    return d


def _path(path: dict, piece: dict) -> dict:
    """A whole rod that the MuJoCo side draws as several capsules (``shapes._rod``, the ``bent`` style): an arc as
    end points, bulge, angle and the two directions the angle turns between, or a polyline with rounded corners."""
    d = {
        "kind": "path",
        "shape": path["kind"],
        "tag": path["tag"],
        "role": piece["role"],
        "rgba": tuple(float(c) for c in piece["rgba"]),
        "r": float(piece["r"]),
    }
    if path["kind"] == "arc":
        d["p0"], d["p1"] = np.asarray(path["p0"], float), np.asarray(path["p1"], float)
        d["bulge"], d["angle"] = float(path["bulge"]), float(path["angle"])
        d["side0"], d["side1"] = np.asarray(path["side0"], float), np.asarray(path["side1"], float)
    else:
        d["points"] = [np.asarray(q, float) for q in path["points"]]
        d["radii"] = [float(r) for r in path["radii"]]
    return d


def _snapshot(robot: Robot) -> dict:
    """Everything the Fusion side needs from one resolved robot. Numbers are floats or float arrays (mm)."""
    snap = {"params": {p.name: float(p.value) for p in robot.params}, "motors": {}, "links": []}
    first = {}
    for j in robot.joints():
        first.setdefault(j.motor.name, j)
    for alias, m in robot.motors.items():
        j = first.get(alias)
        if j is None:
            continue
        R = np.column_stack([j.x, j.y, j.z])
        o_child = j.face_in_child - j.z * m.out_offset  # the mounting-face centre seen from the child link

        def in_parent(q, vec=False, R=R, o=j.p_mount):
            return R.T @ (np.asarray(q, float) - (0 if vec else o))

        def in_child(q, vec=False, R=R, o=o_child):
            return R.T @ (np.asarray(q, float) - (0 if vec else o))

        snap["motors"][alias] = {
            "geometry": {k: float(m.geometry[k]) for k in GEOM_KEYS},
            "stator": [_prim(p, in_parent) for p in stator_prims(j)],
            "rotor": [_prim(p, in_child) for p in rotor_prims(j)],
            "out": float(m.geometry["h_flange"]),
            "back": float(-m.stator_len),
            "face": float(m.out_offset),
            "r_env": float(m.envelope_radius),
        }
    for link in robot.links():
        solids, whole = [], set()
        for p in link.prims:
            path = p.get("path")
            if path is None:
                solids.append(_prim(p))
            elif id(path) not in whole:  # a rod drawn as several pieces: Fusion gets it as one swept body
                whole.add(id(path))
                solids.append(_path(path, p))
        d = {"name": link.name, "drive": None, "mounts": [], "solids": solids, "foot": None}
        j = link.driven_by
        if j is not None:
            d["drive"] = {
                "joint": j.name,
                "pos": np.asarray(j.face_in_child, float),
                "R": np.column_stack([j.x, j.y, j.z]),
            }
        for c in link.joints:
            d["mounts"].append(
                {"joint": c.name, "pos": np.asarray(c.p_mount, float), "R": np.column_stack([c.x, c.y, c.z])}
            )
        if link.foot is not None:
            d["foot"] = {"pos": np.asarray(link.foot["pos"], float), "r": float(link.foot["r"])}
        d["frames"] = _frames(robot, link)
        snap["links"].append(d)
    snap["accessories"] = _accessories(robot)
    return snap


def _accessories(robot: Robot) -> list:
    """What the links carry besides the mechanism (``accessories.py``: a phone), each as a part that tilts on its
    link."""
    from ..accessories import mounted

    return [mounted(link, mnt) for link in robot.links() for mnt in link.mounts]


def _frames(robot: Robot, link) -> list:
    """The frames of one link, in the link's frame, named as in the MJCF: the link itself (the MuJoCo body), the
    output face of the motor that drives it, the mounting face and the back of each motor it carries, its foot,
    and ``imu`` on the base. A motor frame has the motor's axes: z along the axis, x towards the cable outlet."""
    eye, zero = np.eye(3), np.zeros(3)
    frames = [{"joint": link.name, "pos": zero.copy(), "R": eye.copy()}]
    if link is robot.base:
        frames.append({"joint": "imu", "pos": zero.copy(), "R": eye.copy()})
    j = link.driven_by
    if j is not None:
        out = np.asarray(j.face_in_child - j.z * j.motor.geometry["h_adapter"], float)
        frames.append({"joint": f"{j.name}_out", "pos": out, "R": np.column_stack([j.x, j.y, j.z])})
    for c in link.joints:
        R = np.column_stack([c.x, c.y, c.z])
        frames.append({"joint": f"{c.name}_mount", "pos": np.asarray(c.p_mount, float), "R": R.copy()})
        frames.append({"joint": f"{c.name}_back", "pos": np.asarray(c.p_back, float), "R": R.copy()})
    if link.foot is not None:
        frames.append({"joint": f"{link.name}_foot", "pos": np.asarray(link.foot["pos"], float), "R": eye.copy()})
    return frames


def _flatten(o, out: list):
    """Collect every float of a nested structure in order; return the structure with the floats left out."""
    if isinstance(o, dict):
        return {k: _flatten(v, out) for k, v in o.items()}
    if isinstance(o, list):
        return [_flatten(v, out) for v in o]
    if isinstance(o, np.ndarray):
        out.extend(float(v) for v in o.ravel())
        return ("__array__", o.shape)
    if isinstance(o, float):
        out.append(o)
        return ("__float__",)
    return ("__const__", o)


def _unflatten(skel, it):
    if isinstance(skel, dict):
        return {k: _unflatten(v, it) for k, v in skel.items()}
    if isinstance(skel, list):
        return [_unflatten(v, it) for v in skel]
    if skel[0] == "__array__":
        n = int(np.prod(skel[1]))
        return np.array([next(it) for _ in range(n)], dtype=object).reshape(skel[1])
    if skel[0] == "__float__":
        return next(it)
    return skel[1]


# -- probing ----------------------------------------------------------------------


def _probe(spec, overrides, motor_overrides, options):
    """Resolve the spec around its current values. Returns the base robot, the variables (name -> unit), their values,
    one ``Aff`` per measured number arranged like ``_snapshot``'s result, and the warnings."""
    overrides = dict(overrides or {})
    motor_overrides = {a: dict(v) for a, v in (motor_overrides or {}).items()}

    def run(changes: dict):
        ov, mo = dict(overrides), {a: dict(v) for a, v in motor_overrides.items()}
        for n, v in changes.items():
            kind, a, k = where[n]
            if kind == "param":
                ov[n] = v
            else:
                mo.setdefault(a, {})[k] = v
        robot = resolve(spec, overrides=ov, motor_overrides=mo, options=options)
        vals = []
        skel = _flatten(_snapshot(robot), vals)
        return robot, repr(skel), skel, np.array(vals)

    where, units, values, limits = {}, {}, {}, {}
    base = resolve(spec, overrides=overrides, motor_overrides=motor_overrides, options=options)
    used = {j.motor.name for j in base.joints()}
    for alias, m in base.motors.items():
        if alias not in used:
            continue
        for k in GEOM_KEYS:
            if m.geometry[k] > 0:
                n = f"{alias}_{k}"
                where[n], units[n], values[n], limits[n] = ("motor", alias, k), "mm", float(m.geometry[k]), (1e-3, None)
    for p in base.params:
        if p.independent:
            where[p.name], units[p.name], values[p.name] = ("param", None, None), p.unit, float(p.value)
            limits[p.name] = (p.min, p.max)

    _, sig0, skel, f0 = run({})
    warnings = []
    slopes, steps, fixed = {}, {}, []
    for n, v in values.items():
        d = 1.0 if units[n] in ("mm", "deg") else 0.01 * max(1.0, abs(v))
        lo, hi = limits[n]
        tries = [d, -d] if hi is None or v + d <= hi else [-d, d]
        for step in tries:
            if lo is not None and v + step < lo:
                continue
            try:
                _, sig, _, f = run({n: v + step})
            except Exception:
                continue
            if sig == sig0:
                slopes[n], steps[n] = (f - f0) / step, abs(step)
                break
        else:
            fixed.append(n)
            slopes[n], steps[n] = np.zeros_like(f0), 0.0
            warnings.append(f"changing {n} changes the list of parts: export again after changing it")

    ok = np.ones(len(f0), bool)
    samples, misses = [f0], []
    rng = np.random.default_rng(7)
    for _ in range(5):
        ch, pred = {}, f0.copy()
        for n, v in values.items():
            if steps[n] == 0.0:
                continue
            step = float(rng.uniform(-1.0, 1.0)) * steps[n]
            lo, hi = limits[n]
            if (lo is not None and v + step < lo) or (hi is not None and v + step > hi):
                step = -step
            ch[n] = v + step
            pred += slopes[n] * step
        try:
            _, sig, _, f = run(ch)
        except Exception:
            continue
        if sig != sig0:
            continue
        ok &= np.abs(pred - f) <= TOL * (1.0 + np.abs(f0) * 1e-3)
        samples.append(f)
        misses.append(f - pred)
    for n in values:  # the single-parameter points serve the ratio test below as well
        if steps[n]:
            samples.append(f0 + slopes[n] * steps[n])

    affs = []
    for i, v0 in enumerate(f0):
        if ok[i]:
            c = {n: float(s[i]) for n, s in slopes.items() if abs(s[i]) > 1e-9}
            affs.append(Aff(v0 - sum(k * values[n] for n, k in c.items()), c))
        else:
            affs.append(Aff(v0, None, exact=False))
    tree = _unflatten(skel, iter(affs))

    # A length that is not a weighted sum may still be a fixed multiple of a motor's envelope radius, or a weighted
    # sum plus such a multiple (a rod that lies on a flange face starts one rod radius above it). The second kind
    # shows in what the random runs miss their weighted sums by: the same multiple of what the radius misses its own.
    env_index = {alias: next(i for i, a in enumerate(affs) if a is m["r_env"]) for alias, m in tree["motors"].items()}
    runs, miss = np.array(samples), np.array(misses)
    for i, a in enumerate(affs):
        if a.exact or abs(a.c0) < 1e-9:
            continue
        for alias, e in env_index.items():
            ratio = runs[:, i] / runs[:, e]
            if np.ptp(ratio) < 1e-9 * abs(ratio[0]):
                a.c0, a.c, a.exact = 0.0, {f"{alias}_r_env": float(ratio[0])}, True
                break
        else:
            for alias, e in env_index.items():
                if len(miss) < 3 or float(miss[:, e] @ miss[:, e]) < 1e-14:
                    continue
                k = float(miss[:, i] @ miss[:, e]) / float(miss[:, e] @ miss[:, e])
                if np.all(np.abs(miss[:, i] - k * miss[:, e]) <= TOL):
                    c = {n: float(sl[i] - k * sl[e]) for n, sl in slopes.items()}
                    a.c = {n: v for n, v in c.items() if abs(v) > 1e-9}
                    a.c[f"{alias}_r_env"] = k
                    a.c0 = float(f0[i] - k * f0[e]) - sum(v * values[n] for n, v in a.c.items() if n in values)
                    a.exact = True
                    break
    for alias, e in env_index.items():  # the envelope radius is a Fusion parameter of its own: expressions may use it
        units[f"{alias}_r_env"], values[f"{alias}_r_env"] = "mm", float(f0[e])
    return base, units, values, tree, warnings


# -- the part list ------------------------------------------------------------------


class _Writer:
    def __init__(self, units, values):
        self.units, self.values = units, values
        self.loose = 0  # lengths written as plain numbers

    def scalar(self, a, unit="mm") -> dict:
        a = a if isinstance(a, Aff) else Aff(a)
        if not a.exact:
            self.loose += 1
        return {"expr": expression(a, self.units, self.values, unit), "value": round(a.at(self.values), 6)}

    def vec(self, v) -> list:
        return [self.scalar(a) for a in v]

    def matrix(self, m, what, warnings) -> np.ndarray:
        """A direction matrix as plain numbers: Fusion gets the directions it has now."""
        if any(a.exact and not a.constant for a in m.ravel()):
            warnings.append(f"{what} turns when a parameter changes; Fusion keeps the direction it has now")
        return np.array([[a.at(self.values) for a in row] for row in m], float)


def _axis_aligned(R: np.ndarray):
    """For a signed permutation matrix: which local axis lies along each parent axis. Else None."""
    idx = []
    for row in R:
        k = int(np.argmax(np.abs(row)))
        if abs(abs(row[k]) - 1.0) > 1e-9:
            return None
        idx.append(k)
    return idx if sorted(idx) == [0, 1, 2] else None


def _solid(w: _Writer, p: dict, names: set, warnings: list, owner: str, axial=False):
    kind = p["kind"]
    name, i = p["tag"], 1
    while name in names:
        i += 1
        name = f"{p['tag']}{i}"
    names.add(name)
    out = {"name": name, "role": p["role"], "rgba": [round(c, 4) for c in p["rgba"]]}
    if kind == "sphere":
        return {**out, "kind": "ball", "center": w.vec(p["pos"]), "r": w.scalar(p["r"]), "d": w.scalar(p["r"] * 2.0)}
    if kind == "box":
        R = w.matrix(p["mat"], f"{owner}/{name}", warnings)
        size = [a * 2.0 for a in p["half"]]
        perm = _axis_aligned(R)
        if perm is not None:  # along the frame's axes: Fusion draws it from its lowest corner
            size = [size[k] for k in perm]
            return {
                **out,
                "kind": "box",
                "center": w.vec(p["pos"]),
                "size": w.vec(size),
                "corner": w.vec([c - 0.5 * e for c, e in zip(p["pos"], size, strict=False)]),
            }
        return {
            **out,
            "kind": "box",
            "center": w.vec(p["pos"]),
            "size": w.vec(size),
            "R": np.round(R, 9).tolist(),
            "half_back": w.vec([-0.5 * e for e in size]),
        }
    if kind in ("capsule", "cylinder"):
        p0, p1 = p["p0"], p["p1"]
        on_axis = axial and all(a.exact and a.constant and abs(a.c0) < 1e-9 for a in (p0[0], p0[1], p1[0], p1[1]))
        if on_axis:
            return {
                **out,
                "kind": "cyl",
                "z0": w.scalar(p0[2]),
                "z1": w.scalar(p1[2]),
                "h": w.scalar(p1[2] - p0[2]),
                "r": w.scalar(p["r"]),
                "d": w.scalar(p["r"] * 2.0),
            }
        return {
            **out,
            "kind": "rod",
            "p0": w.vec(p0),
            "p1": w.vec(p1),
            "r": w.scalar(p["r"]),
            "d": w.scalar(p["r"] * 2.0),
            "round": kind == "capsule",
        }
    if kind == "path" and p["shape"] == "arc":
        return _arc(w, p, out, warnings, f"{owner}/{name}")
    if kind == "path":
        return _poly(w, p, out)
    warnings.append(f"{owner}/{name}: a '{kind}' has no Fusion counterpart yet and is left out")
    return None


def _wrap(expr: str) -> str:
    """An expression in brackets, unless it is one name or one number with its unit."""
    return expr if all(c.isalnum() or c in "_. " for c in expr) else f"({expr})"


def _arc(w: _Writer, p: dict, out: dict, warnings: list, what: str) -> dict:
    """A rod along a circular arc, as a swept body through five points of the arc.

    With the chord ``D`` from the first point to the second, its length ``c``, the bulge ``b`` and the unit vector
    ``s`` towards which the arc bows, the arc is the conic through the two ends with the middle point
    ``mid + s * c * b / 2`` and the points ``mid -+ D * (1 + b^2) / (4 + b^2) + s * c * 1.5 * b / (4 + b^2)``. These
    stay finite at ``b = 0``, where they lie on the chord, so the Fusion body follows the bulge through zero.
    ``s = side0 * cos(angle) + side1 * sin(angle)``, and ``side1 * c`` is the cross product of ``D`` and ``side0``.
    """
    p0, p1, b, ang = p["p0"], p["p1"], p["bulge"], p["angle"]
    if b.exact and b.constant and abs(b.c0) < 1e-9:  # a bulge that is the number 0 and no parameter: a straight rod
        return {
            **out,
            "kind": "rod",
            "p0": w.vec(p0),
            "p1": w.vec(p1),
            "r": w.scalar(p["r"]),
            "d": w.scalar(p["r"] * 2.0),
            "round": True,
        }
    v0, v1 = np.array([a.at(w.values) for a in p0]), np.array([a.at(w.values) for a in p1])
    bv, av = b.at(w.values), ang.at(w.values)
    if any(not a.exact or not a.constant for a in p["side0"]):
        warnings.append(f"{what} turns when a parameter changes; Fusion keeps the direction it bows to now")
    s0 = np.array([a.at(w.values) for a in p["side0"]])
    s0[np.abs(s0) < 1e-9] = 0.0
    D = [p1[k] - p0[k] for k in range(3)]
    Dx = [_wrap(w.scalar(a)["expr"]) for a in D]
    Dv = v1 - v0
    c = float(np.linalg.norm(Dv))
    live = [k for k in range(3) if not (D[k].exact and D[k].constant and abs(D[k].c0) < 1e-9)]
    C = f"abs({Dx[live[0]]})" if len(live) == 1 else "sqrt(" + " + ".join(f"{Dx[k]} ^ 2" for k in live) + ")"
    B = _wrap(w.scalar(b, "")["expr"])
    A = w.scalar(ang, "deg")["expr"]
    turned = not (ang.exact and ang.constant and abs(av) < 1e-9)
    side = s0 * math.cos(math.radians(av)) + np.cross(Dv / max(c, 1e-9), s0) * math.sin(math.radians(av))

    def bow(k):  # the component k of s * c as an expression, or None where it is zero
        terms = []
        if abs(s0[k]) > 0:
            terms.append(f"{_num(s0[k])} * {C}" + (f" * cos({A})" if turned else ""))
        if turned:
            i, j = (k + 1) % 3, (k + 2) % 3  # cross(D, s0)[k] = D[i] * s0[j] - D[j] * s0[i]
            cross = []
            if abs(s0[j]) > 0 and i in live:
                cross.append(f"{Dx[i]} * {_num(s0[j])}")
            if abs(s0[i]) > 0 and j in live:
                cross.append(f"{Dx[j]} * {_num(-s0[i])}")
            if cross:
                terms.append(f"({' + '.join(cross)}) * sin({A})")
        return " + ".join(terms) if terms else None

    q, h = (1.0 + bv * bv) / (4.0 + bv * bv), 1.5 * bv / (4.0 + bv * bv)
    Q, H = f"(1 + {B} ^ 2) / (4 + {B} ^ 2)", f"1.5 * {B} / (4 + {B} ^ 2)"

    def point(sign, across, across_value):
        """mid + sign * D * q + s * c * across: one of the points on the arc, component by component."""
        vec = []
        for k in range(3):
            mid = (p0[k] + p1[k]) * 0.5
            ex = "" if mid.exact and mid.constant and abs(mid.c0) < 1e-9 else w.scalar(mid)["expr"]
            if sign and k in live:
                ex += (" + " if sign > 0 and ex else " - " if ex else "" if sign > 0 else "-") + f"{Dx[k]} * {Q}"
            sc = bow(k)
            if sc:
                ex += (" + " if ex else "") + f"({sc}) * {across}"
            value = 0.5 * (v0[k] + v1[k]) + sign * Dv[k] * q + side[k] * c * across_value
            vec.append({"expr": ex or "0 mm", "value": round(float(value), 6)})
        return vec

    fit = [w.vec(p0), point(-1, H, h), point(0, f"{B} / 2", bv / 2.0), point(1, H, h), w.vec(p1)]
    # what the body should measure: the length of its centre line and where the middle of that line lies
    if abs(bv) < 1e-9:
        length, centre = c, 0.5 * (v0 + v1)
    else:
        theta = 4.0 * math.atan(abs(bv))
        R = c / (2.0 * math.sin(theta / 2.0))
        length = R * theta
        rise = R * math.sin(theta / 2.0) / (theta / 2.0) - (R - abs(bv) * c / 2.0)  # centroid of the arc over the chord
        centre = 0.5 * (v0 + v1) + side * math.copysign(rise, bv)
    return {
        **out,
        "kind": "path",
        "shape": "arc",
        "fit": fit,
        "bulge": w.scalar(b, ""),
        "angle": w.scalar(ang, "deg"),
        "r": w.scalar(p["r"]),
        "d": w.scalar(p["r"] * 2.0),
        "length": round(float(length), 5),
        "centre": [round(float(v), 5) for v in centre],
        "round": True,
    }


def _poly(w: _Writer, p: dict, out: dict) -> dict:
    """A rod along straight legs with rounded corners (the ``bent`` style): corners, corner radii and what the body
    should measure. A corner the MuJoCo side keeps sharp lies on a straight line and is left out."""
    keep = [0] + [i + 1 for i, r in enumerate(p["radii"]) if r.at(w.values) > 1e-6] + [len(p["points"]) - 1]
    points, radii = [p["points"][i] for i in keep], [p["radii"][i - 1] for i in keep[1:-1]]
    if len(points) == 2:
        return {
            **out,
            "kind": "rod",
            "p0": w.vec(points[0]),
            "p1": w.vec(points[1]),
            "r": w.scalar(p["r"]),
            "d": w.scalar(p["r"] * 2.0),
            "round": True,
        }
    pts = [np.array([a.at(w.values) for a in q]) for q in points]
    length, moment, start = 0.0, np.zeros(3), pts[0]

    def add(q0, q1):
        nonlocal length, moment
        seg = float(np.linalg.norm(q1 - q0))
        length, moment = length + seg, moment + seg * 0.5 * (q0 + q1)

    for i, radius in enumerate(radii, start=1):
        a, c, b, R = pts[i - 1], pts[i], pts[i + 1], radius.at(w.values)
        u, v = (a - c) / np.linalg.norm(a - c), (b - c) / np.linalg.norm(b - c)
        ang = math.acos(max(-1.0, min(1.0, float(np.dot(u, v)))))
        t = R / math.tan(ang / 2.0)
        add(start, c + u * t)
        centre = c + (u + v) / np.linalg.norm(u + v) * (R / math.sin(ang / 2.0))
        sweep = math.pi - ang
        e0, e1 = (c + u * t - centre) / R, (c + v * t - centre) / R
        n = 64
        arc = [
            centre + R * (math.sin((1 - f / n) * sweep) * e0 + math.sin(f / n * sweep) * e1) / math.sin(sweep)
            for f in range(n + 1)
        ]
        for q0, q1 in zip(arc, arc[1:], strict=False):
            add(q0, q1)
        start = c + v * t
    add(start, pts[-1])
    return {
        **out,
        "kind": "path",
        "shape": "poly",
        "points": [w.vec(q) for q in points],
        "radii": [w.scalar(a) for a in radii],
        "r": w.scalar(p["r"]),
        "d": w.scalar(p["r"] * 2.0),
        "length": round(length, 5),
        "centre": [round(float(v), 5) for v in moment / max(length, 1e-9)],
    }


def _frame(w: _Writer, d: dict, warnings: list, what: str) -> dict:
    """A joint origin: where it sits in the link frame, its z and x axes, and its offsets along its own axes
    (Fusion measures a joint origin's offsets along the origin's axes, not the component's)."""
    R = w.matrix(d["R"], what, warnings)
    pos = d["pos"]
    off = [sum((pos[k] * float(R[k, i]) for k in range(3)), Aff()) for i in range(3)]
    return {
        "joint": d["joint"],
        "pos": w.vec(pos),
        "offset": w.vec(off),
        "x": np.round(R[:, 0], 9).tolist(),
        "z": np.round(R[:, 2], 9).tolist(),
    }


def _pose(robot: Robot, zero=False) -> dict:
    """Joint angles in degrees: the home pose, or every free joint at zero. A locked joint keeps its angle."""
    return {
        f"q_{j.name}": float(j.locked) if j.locked is not None else (0.0 if zero else float(j.init))
        for j in robot.joints()
    }


def expected_keypoints(robot: Robot, pose: dict) -> dict:
    """Where MuJoCo puts every key point (mm, in the base link's frame) with the joints at ``pose`` (degrees)."""
    import mujoco

    from ..mjcf import build

    b = build(robot, scene=False)
    m = b.model
    d = mujoco.MjData(m)
    d.qpos[:] = m.qpos0
    for j in robot.joints():
        if j.locked is None:
            d.qpos[m.joint(j.name).qposadr[0]] = math.radians(pose[f"q_{j.name}"])
    mujoco.mj_forward(m, d)
    bid = 1  # the base link is the first body after the world
    Rb, pb = d.xmat[bid].reshape(3, 3), d.xpos[bid]
    out = {}
    for i in range(m.nsite):
        n = m.site(i).name
        if n.endswith(("_mount", "_out", "_back")):
            key = n
        elif n.endswith("_foot_site"):
            key = n[: -len("_site")]
        else:
            continue
        out[key] = [round(float(v), 5) for v in (Rb.T @ (d.site_xpos[i] - pb)) * 1e3]
    return out


def expected_frames(robot: Robot, pose: dict) -> dict:
    """Where MuJoCo puts every frame of the robot with the joints at ``pose`` (degrees): ``{name: [origin (mm),
    x axis, z axis]}`` as nine numbers, in the base link's frame. A frame of a link is laid on the link's body; a
    frame of an accessory is read from its site."""
    import mujoco

    from ..mjcf import build

    b = build(robot, scene=False)
    m = b.model
    d = mujoco.MjData(m)
    d.qpos[:] = m.qpos0
    for j in robot.joints():
        if j.locked is None:
            d.qpos[m.joint(j.name).qposadr[0]] = math.radians(pose[f"q_{j.name}"])
    mujoco.mj_forward(m, d)
    Rb, pb = d.xmat[1].reshape(3, 3), d.xpos[1]  # the base link is the first body after the world

    def nine(origin, R):
        return [round(float(v), 5) for v in origin] + [round(float(v), 9) for k in (0, 2) for v in R[:, k]]

    out = {}
    for link in robot.links():
        bid = m.body(link.name).id
        R, p = Rb.T @ d.xmat[bid].reshape(3, 3), Rb.T @ (d.xpos[bid] - pb) * 1e3
        for f in _frames(robot, link):
            out[f["joint"]] = nine(p + R @ f["pos"], R @ f["R"])
    for a in _accessories(robot):
        for f in a["frames"]:
            sid = m.site(f["joint"]).id
            out[f["joint"]] = nine(Rb.T @ (d.site_xpos[sid] - pb) * 1e3, Rb.T @ d.site_xmat[sid].reshape(3, 3))
    return out


def fusion_plan(
    spec: dict,
    *,
    link_style: str | None = None,
    overrides: dict | None = None,
    motor_overrides: dict | None = None,
    options: dict | None = None,
    variants: dict | None = None,
    presets: bool = True,
) -> dict:
    """The part list of ``spec`` for the Fusion side.

    ``link_style`` picks which shapes the links get (default: the robot's own, see ``shapes.LINK_STYLES``).
    ``variants`` maps a name to parameter overrides; each becomes a configuration row next to the home pose, the
    zero pose and, with ``presets``, the spec's presets. Lengths are in mm, angles in degrees.
    """
    opts = dict(options or {})
    if link_style:
        opts["link_style"] = link_style
    robot, units, values, tree, warnings = _probe(spec, overrides, motor_overrides, opts)
    w = _Writer(units, values)

    motor_params, motors = [], {}
    for alias, t in tree["motors"].items():
        m = robot.motors[alias]
        g = m.geometry
        for k in GEOM_KEYS:
            if g[k] > 0:
                motor_params.append(
                    {
                        "name": f"{alias}_{k}",
                        "expr": f"{_num(g[k])} mm",
                        "unit": "mm",
                        "value": g[k],
                        "comment": f"{m.label}: {k}",
                    }
                )
        ds = [f"{alias}_{k}" for k in ("d_body", "d_back", "d_flange", "d_adapter") if g[k] > 0]
        widest = ds[0]
        for n in ds[1:]:
            widest = f"max({widest}; {n})"
        length = " + ".join(f"{alias}_{k}" for k in ("h_body", "h_back", "h_flange", "h_adapter") if g[k] > 0)
        motor_params.append(
            {
                "name": f"{alias}_r_env",
                "unit": "mm",
                "value": round(m.envelope_radius, 6),
                "expr": f"sqrt(({widest} / 2) ^ 2 + (({length}) / 2) ^ 2)",
                "comment": f"{m.label}: radius of the ball that contains the motor",
            }
        )
        names_s, names_r = set(), set()
        motors[alias] = {
            "label": m.label,
            "properties": {k: float(v) for k, v in m.properties.items()},
            "stator": [s for s in (_solid(w, p, names_s, warnings, alias, axial=True) for p in t["stator"]) if s],
            "rotor": [s for s in (_solid(w, p, names_r, warnings, alias, axial=True) for p in t["rotor"]) if s],
            "points": {"mount": w.scalar(Aff(0.0)), "out": w.scalar(t["out"]), "back": w.scalar(t["back"])},
            "face": w.scalar(t["face"]),
        }

    params = []
    for p in robot.params:
        unit = FUSION_UNITS.get(p.unit, "")
        a = tree["params"][p.name]
        if p.independent:
            ex = f"{_num(p.value)} {unit}".strip()
        else:
            ex = expression(a, units, values, unit) if a.exact else f"{_num(p.value)} {unit}".strip()
        params.append(
            {
                "name": p.name,
                "expr": ex,
                "unit": unit,
                "value": float(p.value),
                "comment": p.desc,
                "independent": p.independent,
            }
        )

    links = []
    for t in tree["links"]:
        names = set()
        d = {
            "name": t["name"],
            "drive": _frame(w, t["drive"], warnings, f"{t['name']}: driving joint") if t["drive"] else None,
            "mounts": [_frame(w, mnt, warnings, f"{t['name']}: {mnt['joint']}") for mnt in t["mounts"]],
            "solids": [s for s in (_solid(w, p, names, warnings, t["name"]) for p in t["solids"]) if s],
            "points": {},
            "frames": [],
        }
        for f in t["frames"]:
            frame = _frame(w, f, warnings, f"{t['name']}: frame {f['joint']}")
            frame["name"] = frame.pop("joint")
            # in view after the build: the base and the feet; the others are one click away in the browser
            frame["show"] = frame["name"] == robot.base.name or frame["name"].endswith("_foot")
            d["frames"].append(frame)
        if t["foot"]:
            d["points"]["foot"] = w.vec(t["foot"]["pos"])
            d["solids"].append(
                {
                    "name": "foot",
                    "role": "foot",
                    "rgba": [0.12, 0.12, 0.13, 1.0],
                    "kind": "ball",
                    "center": w.vec(t["foot"]["pos"]),
                    "r": w.scalar(t["foot"]["r"]),
                    "d": w.scalar(t["foot"]["r"] * 2.0),
                }
            )
        links.append(d)

    accessories = []
    for t in tree["accessories"]:
        names = set()
        d = {
            "name": t["name"],
            "link": t["link"],
            "label": t["label"],
            "seat": _frame(w, {"joint": t["name"], **t}, warnings, f"{t['link']}: {t['name']}"),
            "angle": w.scalar(t["pitch"], "deg"),
            "solids": [s for s in (_solid(w, p, names, warnings, t["name"]) for p in t["solids"]) if s],
            "frames": [],
        }
        for f in t["frames"]:
            frame = _frame(w, f, warnings, f"{t['name']}: frame {f['joint']}")
            frame["name"] = frame.pop("joint")
            frame["show"] = frame["name"].endswith("_cam_main_optical")  # where the main camera looks
            d["frames"].append(frame)
        accessories.append(d)

    joints = []
    for j in robot.joints():
        joints.append(
            {
                "name": j.name,
                "motor": j.motor.name,
                "parent": j.parent.name,
                "child": j.child.name,
                "sign": float(j.sign),
                "range": None if j.range is None else [float(j.range[0]), float(j.range[1])],
                "locked": j.locked is not None,
                "q": f"q_{j.name}",
            }
        )

    home = _pose(robot)
    configs = [
        {"name": "home", "label": "home pose", "q": home, "params": {}},
        {"name": "zero", "label": "every free joint at zero", "q": _pose(robot, zero=True), "params": {}},
    ]
    todo = [(c, robot) for c in configs]
    if presets:
        for name, pz in (robot.presets or {}).items():
            r = resolve(spec, overrides=overrides, motor_overrides=motor_overrides, options=opts, preset=name)
            c = {
                "name": name,
                "label": (pz or {}).get("label", name),
                "q": _pose(r),
                "params": {k: float(v) for k, v in ((pz or {}).get("params") or {}).items()},
            }
            configs.append(c)
            todo.append((c, r))
    for name, ov in (variants or {}).items():
        r = resolve(spec, overrides={**(overrides or {}), **ov}, motor_overrides=motor_overrides, options=opts)
        c = {"name": name, "label": name, "q": _pose(r), "params": {k: float(v) for k, v in ov.items()}}
        configs.append(c)
        todo.append((c, r))
    for c, r in todo:
        c["expect"] = expected_keypoints(r, c["q"])
        c["frames"] = expected_frames(r, c["q"])

    return {
        "schema": SCHEMA,
        "robot": robot.name,
        "label": robot.label,
        "units": {"length": "mm", "angle": "deg"},
        "link_style": robot.options.get("link_style"),
        "params": motor_params + params,
        "angles": [{"name": n, "value": v} for n, v in home.items()],
        "motors": motors,
        "links": links,
        "accessories": accessories,
        "joints": joints,
        "base": robot.base.name,
        "configurations": configs,
        "numeric": w.loose,
        "warnings": sorted(set(warnings)),
    }
