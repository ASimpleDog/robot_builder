"""A stand-in for the ``mujoco`` module where its Python package cannot be installed: a web page.

Pyodide runs this package's Python in the browser, and MuJoCo has no Pyodide build. The page carries MuJoCo as
WebAssembly, so this module offers the names of ``mujoco`` that the model builder uses (``MjSpec`` and what hangs
from it, ``MjData``, ``mj_forward``, a few enums and helpers) and passes the work on. ``MjSpec`` writes the model as
MJCF text; a backend compiles the text and answers questions about the result:

    compile(xml) -> model           data(model) -> data            free(handle)
    size(model, "nbody") -> int     array(handle, "geom_size") -> flat array
    put(data, "qpos", values)       forward(model, data)
    name(model, objtype, id)        id(model, objtype, name)

``JsBackend`` talks to the WebAssembly build. ``NativeBackend`` talks to the real package, so that the tests can
build every robot both ways and compare the models. The module imports nothing from robot_bones: a page loads it
from its file and registers it as ``mujoco`` before it imports the package (see ``web/py.js``).
"""

from __future__ import annotations

import enum
import math
from xml.sax.saxutils import quoteattr

import numpy as np

__version__ = "web"
_backend = None
_live = []  # handles to free once a request is answered


def use(backend) -> None:
    """Choose who compiles: a ``JsBackend`` in a page, a ``NativeBackend`` in the tests."""
    global _backend
    _backend = backend


def release() -> None:
    """Free every model and data that was made since the last call. The WebAssembly side has no garbage collector."""
    while _live:
        _backend.free(_live.pop())


# ------------------------------------------------------------------ enums (values as in mujoco 4.2)
class mjtGeom(enum.IntEnum):
    mjGEOM_PLANE = 0
    mjGEOM_HFIELD = 1
    mjGEOM_SPHERE = 2
    mjGEOM_CAPSULE = 3
    mjGEOM_ELLIPSOID = 4
    mjGEOM_CYLINDER = 5
    mjGEOM_BOX = 6
    mjGEOM_MESH = 7


class mjtJoint(enum.IntEnum):
    mjJNT_FREE = 0
    mjJNT_BALL = 1
    mjJNT_SLIDE = 2
    mjJNT_HINGE = 3


class mjtObj(enum.IntEnum):
    mjOBJ_BODY = 1
    mjOBJ_JOINT = 3
    mjOBJ_GEOM = 5
    mjOBJ_SITE = 6
    mjOBJ_CAMERA = 7


class mjtSensor(enum.IntEnum):
    mjSENS_TOUCH = 0
    mjSENS_ACCELEROMETER = 1
    mjSENS_GYRO = 3


class mjtTrn(enum.IntEnum):
    mjTRN_JOINT = 0


class mjtLimited(enum.IntEnum):
    mjLIMITED_FALSE = 0
    mjLIMITED_TRUE = 1
    mjLIMITED_AUTO = 2


class mjtIntegrator(enum.IntEnum):
    mjINT_EULER = 0
    mjINT_RK4 = 1
    mjINT_IMPLICIT = 2
    mjINT_IMPLICITFAST = 3


class mjtCone(enum.IntEnum):
    mjCONE_PYRAMIDAL = 0
    mjCONE_ELLIPTIC = 1


class mjtTexture(enum.IntEnum):
    mjTEXTURE_2D = 0
    mjTEXTURE_CUBE = 1
    mjTEXTURE_SKYBOX = 2


class mjtBuiltin(enum.IntEnum):
    mjBUILTIN_NONE = 0
    mjBUILTIN_GRADIENT = 1
    mjBUILTIN_CHECKER = 2
    mjBUILTIN_FLAT = 3


class mjtTextureRole(enum.IntEnum):
    mjTEXROLE_RGB = 1


# ------------------------------------------------------------------ helpers of mujoco that need no model
def mju_mat2Quat(quat, mat) -> None:
    m = [float(x) for x in np.asarray(mat, dtype=float).ravel()]
    if m[0] + m[4] + m[8] > 0:
        q0 = 0.5 * math.sqrt(1 + m[0] + m[4] + m[8])
        q = [q0, 0.25 * (m[7] - m[5]) / q0, 0.25 * (m[2] - m[6]) / q0, 0.25 * (m[3] - m[1]) / q0]
    elif m[0] > m[4] and m[0] > m[8]:
        q1 = 0.5 * math.sqrt(1 + m[0] - m[4] - m[8])
        q = [0.25 * (m[7] - m[5]) / q1, q1, 0.25 * (m[1] + m[3]) / q1, 0.25 * (m[2] + m[6]) / q1]
    elif m[4] > m[8]:
        q2 = 0.5 * math.sqrt(1 + m[4] - m[0] - m[8])
        q = [0.25 * (m[2] - m[6]) / q2, 0.25 * (m[1] + m[3]) / q2, q2, 0.25 * (m[5] + m[7]) / q2]
    else:
        q3 = 0.5 * math.sqrt(1 + m[8] - m[0] - m[4])
        q = [0.25 * (m[3] - m[1]) / q3, 0.25 * (m[2] + m[6]) / q3, 0.25 * (m[5] + m[7]) / q3, q3]
    n = math.sqrt(sum(x * x for x in q))
    quat[:] = [x / n for x in q]


def mju_axisAngle2Quat(quat, axis, angle) -> None:
    if angle == 0:
        quat[:] = [1.0, 0.0, 0.0, 0.0]
        return
    s = math.sin(angle * 0.5)
    quat[:] = [math.cos(angle * 0.5), axis[0] * s, axis[1] * s, axis[2] * s]


def mju_quat2Mat(mat, quat) -> None:
    w, x, y, z = (float(v) for v in quat)
    if w == 1 and x == 0 and y == 0 and z == 0:
        mat[:] = [1, 0, 0, 0, 1, 0, 0, 0, 1]
        return
    mat[:] = [
        w * w + x * x - y * y - z * z,
        2 * (x * y - w * z),
        2 * (x * z + w * y),
        2 * (x * y + w * z),
        w * w - x * x + y * y - z * z,
        2 * (y * z - w * x),
        2 * (x * z - w * y),
        2 * (y * z + w * x),
        w * w - x * x - y * y + z * z,
    ]


# ------------------------------------------------------------------ MJCF text
def _vec(v) -> str:
    if isinstance(v, (list, tuple)):  # the usual case, and the fast one
        return " ".join([repr(float(x)) for x in v])
    return " ".join([repr(float(x)) for x in np.asarray(v, dtype=float).ravel()])


def _ints(v) -> str:
    if isinstance(v, (list, tuple)):
        return " ".join([str(int(x)) for x in v])
    return str(int(v))


def _flag(v) -> str:
    return "true" if v else "false"


def _named(table, what):
    def to_text(v):
        try:
            return table[int(v)]
        except KeyError:
            raise NotImplementedError(f"mujoco_web: {what} {int(v)}") from None

    return to_text


_GEOM_TYPE = _named(
    {0: "plane", 1: "hfield", 2: "sphere", 3: "capsule", 4: "ellipsoid", 5: "cylinder", 6: "box", 7: "mesh"},
    "geom type",
)
# attribute of the element as mujoco.MjSpec names it -> (attribute in MJCF, how to write the value)
_ATTRS = {
    "geom": {
        "name": ("name", str),
        "type": ("type", _GEOM_TYPE),
        "pos": ("pos", _vec),
        "quat": ("quat", _vec),
        "size": ("size", _vec),
        "fromto": ("fromto", _vec),
        "rgba": ("rgba", _vec),
        "group": ("group", _ints),
        "mass": ("mass", _vec),
        "contype": ("contype", _ints),
        "conaffinity": ("conaffinity", _ints),
        "condim": ("condim", _ints),
        "friction": ("friction", _vec),
        "meshname": ("mesh", str),
        "hfieldname": ("hfield", str),
        "material": ("material", str),
    },
    "site": {
        "name": ("name", str),
        "pos": ("pos", _vec),
        "quat": ("quat", _vec),
        "size": ("size", _vec),
        "rgba": ("rgba", _vec),
        "group": ("group", _ints),
    },
    "joint": {
        "name": ("name", str),
        "type": ("type", _named({0: "free", 1: "ball", 2: "slide", 3: "hinge"}, "joint type")),
        "axis": ("axis", _vec),
        "armature": ("armature", _vec),
        "damping": ("damping", _vec),
        "frictionloss": ("frictionloss", _vec),
        "range": ("range", _vec),
        "limited": ("limited", _named({0: "false", 1: "true", 2: "auto"}, "limited")),
    },
    "freejoint": {"name": ("name", str)},
    "light": {"pos": ("pos", _vec), "dir": ("dir", _vec), "diffuse": ("diffuse", _vec)},
    "camera": {
        "name": ("name", str),
        "pos": ("pos", _vec),
        "quat": ("quat", _vec),
        "fovy": ("fovy", _vec),
        "resolution": ("resolution", _ints),
    },
    "position": {
        "name": ("name", str),
        "target": ("joint", str),
        "kp": ("kp", _vec),
        "kv": ("kv", _vec),
        "forcelimited": ("forcelimited", _flag),
        "forcerange": ("forcerange", _vec),
        "ctrllimited": ("ctrllimited", _flag),
        "ctrlrange": ("ctrlrange", _vec),
    },
    "sensor": {"name": ("name", str), "objname": ("site", str)},
    "texture": {
        "name": ("name", str),
        "type": ("type", _named({0: "2d", 1: "cube", 2: "skybox"}, "texture type")),
        "builtin": ("builtin", _named({0: "none", 1: "gradient", 2: "checker", 3: "flat"}, "builtin texture")),
        "width": ("width", _ints),
        "height": ("height", _ints),
        "rgb1": ("rgb1", _vec),
        "rgb2": ("rgb2", _vec),
    },
    "material": {
        "name": ("name", str),
        "texture": ("texture", str),
        "texrepeat": ("texrepeat", _vec),
        "reflectance": ("reflectance", _vec),
    },
    "mesh": {"name": ("name", str), "file": ("file", str)},
    "hfield": {
        "name": ("name", str),
        "nrow": ("nrow", _ints),
        "ncol": ("ncol", _ints),
        "size": ("size", _vec),
        "elevation": ("elevation", str),
    },
    "key": {"name": ("name", str), "qpos": ("qpos", _vec), "ctrl": ("ctrl", _vec)},
}
_SENSOR_TAG = {0: "touch", 1: "accelerometer", 3: "gyro"}


class _Item:
    """One element of the model. Its attributes are those that were given, under the names MjSpec uses."""

    def __init__(self, kind, **attrs):
        self._kind = kind
        self.__dict__.update(attrs)

    def _text(self, tag=None, skip=(), **extra) -> str:
        table = _ATTRS[self._kind]
        out = [tag or self._kind]
        for k, v in (*self.__dict__.items(), *extra.items()):
            if k[0] == "_" or k in skip:
                continue
            if k not in table:
                raise NotImplementedError(f"mujoco_web: {self._kind}.{k}")
            name, write = table[k]
            # only a name can hold a character that MJCF has to escape
            out.append(f"{name}={quoteattr(v)}" if write is str else f'{name}="{write(v)}"')
        return f"<{' '.join(out)}/>"


class _Actuator(_Item):
    def set_to_position(self, kp, kv=None) -> None:
        self.kp = kp
        if kv is not None:
            self.kv = kv

    def _text(self) -> str:
        if self.__dict__.get("trntype", 0) != mjtTrn.mjTRN_JOINT or "kp" not in self.__dict__:
            raise NotImplementedError("mujoco_web: only position servos on joints")
        return super()._text(skip=("trntype",))


class _Sensor(_Item):
    def _text(self) -> str:
        kind, obj = int(self.type), int(self.objtype)
        if kind not in _SENSOR_TAG or obj != mjtObj.mjOBJ_SITE:
            raise NotImplementedError(f"mujoco_web: sensor type {kind} on object type {obj}")
        return super()._text(_SENSOR_TAG[kind], skip=("type", "objtype"))


class _Material(_Item):
    def __init__(self, **attrs):
        super().__init__("material", **attrs)
        self.textures = {}

    def _text(self) -> str:
        if set(self.textures) - {mjtTextureRole.mjTEXROLE_RGB}:
            raise NotImplementedError("mujoco_web: only the colour texture of a material")
        extra = {"texture": self.textures[mjtTextureRole.mjTEXROLE_RGB]} if self.textures else {}
        return super()._text(skip=("textures",), **extra)


class _Body:
    def __init__(self, name=None, pos=None, quat=None):
        self._name, self._pos, self._quat = name, pos, quat
        self._items, self._bodies = [], []
        self.explicitinertial = False
        self.mass = self.ipos = self.iquat = self.inertia = None

    def _add(self, item):
        self._items.append(item)
        return item

    def add_body(self, name="", pos=(0, 0, 0), quat=(1, 0, 0, 0)):
        self._bodies.append(_Body(name, pos, quat))
        return self._bodies[-1]

    def add_geom(self, **attrs):
        return self._add(_Item("geom", **attrs))

    def add_site(self, **attrs):
        return self._add(_Item("site", **attrs))

    def add_joint(self, **attrs):
        return self._add(_Item("joint", **attrs))

    def add_freejoint(self, **attrs):
        return self._add(_Item("freejoint", **attrs))

    def add_light(self, **attrs):
        return self._add(_Item("light", **attrs))

    def add_camera(self, **attrs):
        return self._add(_Item("camera", **attrs))

    def _lines(self, out, pad):
        if self.explicitinertial:
            out.append(
                f'{pad}<inertial pos="{_vec(self.ipos)}" quat="{_vec(self.iquat)}" mass="{_vec(self.mass)}" '
                f'diaginertia="{_vec(self.inertia)}"/>'
            )
        # joints lead, as MJCF wants them; within a kind the order is the order of the calls, which sets the ids
        for joints in (True, False):
            out.extend(pad + i._text() for i in self._items if (i._kind in ("joint", "freejoint")) == joints)
        for b in self._bodies:
            out.append(f'{pad}<body name={quoteattr(b._name)} pos="{_vec(b._pos)}" quat="{_vec(b._quat)}">')
            b._lines(out, pad + "  ")
            out.append(f"{pad}</body>")


class _Settings:
    pass


class MjSpec:
    def __init__(self):
        self.modelname = "model"
        self.compiler, self.option = _Settings(), _Settings()
        self.worldbody = _Body()
        self._assets, self._actuators, self._sensors, self._keys = [], [], [], []

    def add_actuator(self, **attrs):
        self._actuators.append(_Actuator("position", **attrs))
        return self._actuators[-1]

    def add_sensor(self, **attrs):
        self._sensors.append(_Sensor("sensor", **attrs))
        return self._sensors[-1]

    def add_texture(self, **attrs):
        self._assets.append(_Item("texture", **attrs))
        return self._assets[-1]

    def add_material(self, **attrs):
        self._assets.append(_Material(**attrs))
        return self._assets[-1]

    def add_mesh(self, **attrs):
        self._assets.append(_Item("mesh", **attrs))
        return self._assets[-1]

    def add_hfield(self, name, nrow, ncol, size, userdata):
        # MJCF lists the rows from the far edge to the near one; MjSpec takes them near edge first
        rows = np.asarray(userdata, dtype=np.float32).reshape(nrow, ncol)[::-1]
        text = " ".join(f"{float(x):.9g}" for x in rows.ravel())
        self._assets.append(_Item("hfield", name=name, nrow=nrow, ncol=ncol, size=size, elevation=text))
        return self._assets[-1]

    def add_key(self, **attrs):
        self._keys.append(_Item("key", **attrs))
        return self._keys[-1]

    def to_xml(self) -> str:
        c, o = self.compiler.__dict__, self.option.__dict__
        known = {"timestep": _vec, "impratio": _vec}
        known["integrator"] = _named({0: "Euler", 1: "RK4", 2: "implicit", 3: "implicitfast"}, "integrator")
        known["cone"] = _named({0: "pyramidal", 1: "elliptic"}, "cone")
        if set(c) - {"degree"} or set(o) - set(known):
            raise NotImplementedError(f"mujoco_web: compiler {sorted(c)}, option {sorted(o)}")
        out = [f"<mujoco model={quoteattr(self.modelname)}>"]
        out.append(f'  <compiler angle="{"degree" if c.get("degree", True) else "radian"}"/>')
        if o:
            out.append(f"  <option {' '.join(f'{k}={quoteattr(known[k](v))}' for k, v in o.items())}/>")

        def block(tag, items):
            if items:
                out.append(f"  <{tag}>")
                out.extend("    " + i._text() for i in items)
                out.append(f"  </{tag}>")

        block("asset", self._assets)
        out.append("  <worldbody>")
        self.worldbody._lines(out, "    ")
        out.append("  </worldbody>")
        block("actuator", self._actuators)
        block("sensor", self._sensors)
        block("keyframe", self._keys)
        out.append("</mujoco>")
        return "\n".join(out) + "\n"

    def compile(self):
        return MjModel(_backend.compile(self.to_xml()))


# ------------------------------------------------------------------ the compiled model
_SIZES = (
    *("nq", "nv", "nu", "nbody", "njnt", "ngeom", "nsite", "ncam", "nlight"),
    *("nkey", "nsensor", "nhfield", "nmesh", "nmat"),
)
# the first part of an array's name says what its rows are
_ROWS = {
    "body": "nbody",
    "jnt": "njnt",
    "dof": "nv",
    "geom": "ngeom",
    "site": "nsite",
    "cam": "ncam",
    "light": "nlight",
    "actuator": "nu",
    "key": "nkey",
    "sensor": "nsensor",
    "hfield": "nhfield",
    "mesh": "nmesh",
    "mat": "nmat",
    "xpos": "nbody",
    "xquat": "nbody",
    "xmat": "nbody",
    "xipos": "nbody",
    "ximat": "nbody",
}
_COLS = {"key_qpos": "nq", "key_qvel": "nv", "key_ctrl": "nu"}  # where one column would otherwise read as none
_FLAT = ("hfield_data",)
_KINDS = {
    "body": (mjtObj.mjOBJ_BODY, "body"),
    "joint": (mjtObj.mjOBJ_JOINT, "jnt"),
    "geom": (mjtObj.mjOBJ_GEOM, "geom"),
    "site": (mjtObj.mjOBJ_SITE, "site"),
    "camera": (mjtObj.mjOBJ_CAMERA, "cam"),
}


class _Named:
    """``model.joint("knee")`` or ``model.geom(3)``: the id, the name, and the element's rows of the arrays."""

    def __init__(self, model, kind, key):
        self._model, (self._obj, self._prefix) = model, _KINDS[kind]
        if isinstance(key, str):
            self.id = _backend.id(model._h, int(self._obj), key)
            if self.id < 0:
                raise KeyError(f"no {kind} named '{key}'")
            self.name = key
        else:
            self.id = int(key)
            self.name = _backend.name(model._h, int(self._obj), self.id) or ""

    def __getattr__(self, attr):
        if attr[0] == "_":
            raise AttributeError(attr)
        return np.atleast_1d(getattr(self._model, f"{self._prefix}_{attr}")[self.id])


class MjModel:
    def __init__(self, handle):
        self._h = handle
        self._cache = {}
        _live.append(handle)

    def _shaped(self, name, flat):
        a = np.asarray(flat)
        n = self._cache.get(_ROWS.get(name.split("_")[0], ""))
        if name in _COLS and n:
            a = a.reshape(n, self._cache[_COLS[name]])
        elif name not in _FLAT and n and a.size != n and a.size % n == 0:
            a = a.reshape(n, a.size // n)
        return a

    def _sizes(self):
        if not self._cache:
            self._cache.update({k: int(_backend.size(self._h, k)) for k in _SIZES})

    def __getattr__(self, name):
        if name[0] == "_":
            raise AttributeError(name)
        self._sizes()
        if name not in self._cache:
            self._cache[name] = self._shaped(name, _backend.array(self._h, name))
        return self._cache[name]

    def body(self, key):
        return _Named(self, "body", key)

    def joint(self, key):
        return _Named(self, "joint", key)

    def geom(self, key):
        return _Named(self, "geom", key)

    def site(self, key):
        return _Named(self, "site", key)

    def camera(self, key):
        return _Named(self, "camera", key)


class MjData:
    _INPUTS = ("qpos", "qvel", "ctrl")

    def __init__(self, model):
        self._model, self._h = model, _backend.data(model._h)
        self._set, self._got = {}, {}
        model._sizes()  # they shape the arrays of the data too
        _live.append(self._h)

    def __getattr__(self, name):
        if name[0] == "_":
            raise AttributeError(name)
        if name in self._INPUTS:  # written in place by the caller; mj_forward hands them over
            if name not in self._set:
                self._set[name] = np.array(_backend.array(self._h, name), dtype=float)
            return self._set[name]
        if name not in self._got:
            self._got[name] = self._model._shaped(name, _backend.array(self._h, name))
        return self._got[name]


def mj_forward(model, data) -> None:
    for name, values in data._set.items():
        _backend.put(data._h, name, values)
    _backend.forward(model._h, data._h)
    data._got.clear()


def mj_id2name(model, objtype, i):
    return _backend.name(model._h, int(objtype), int(i)) or None


# ------------------------------------------------------------------ backends
class JsBackend:
    """The MuJoCo WebAssembly module of the page, as Pyodide shows it to Python."""

    def __init__(self, mj):
        self.mj = mj

    def compile(self, xml):
        return self.mj.MjModel.from_xml_string(xml)

    def data(self, model):
        return self.mj.MjData.new(model)

    def free(self, handle):
        handle.delete()

    def size(self, model, name):
        return getattr(model, name)

    def array(self, handle, name):
        return np.array(getattr(handle, name).to_py())

    def put(self, data, name, values):
        getattr(data, name).assign(np.ascontiguousarray(values, dtype=np.float64))

    def forward(self, model, data):
        self.mj.mj_forward(model, data)

    def name(self, model, objtype, i):
        return self.mj.mj_id2name(model, objtype, i)

    def id(self, model, objtype, name):
        return self.mj.mj_name2id(model, objtype, name)


class NativeBackend:
    """The real ``mujoco`` package behind the same nine calls."""

    def __init__(self, mujoco):
        self.mj = mujoco

    def compile(self, xml):
        return self.mj.MjModel.from_xml_string(xml)

    def data(self, model):
        return self.mj.MjData(model)

    def free(self, handle):
        pass

    def size(self, model, name):
        return getattr(model, name)

    def array(self, handle, name):
        return np.array(getattr(handle, name)).ravel()

    def put(self, data, name, values):
        getattr(data, name)[:] = values

    def forward(self, model, data):
        self.mj.mj_forward(model, data)

    def name(self, model, objtype, i):
        return self.mj.mj_id2name(model, objtype, i)

    def id(self, model, objtype, name):
        return self.mj.mj_name2id(model, objtype, name)
