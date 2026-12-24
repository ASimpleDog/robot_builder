"""Things bolted onto a link that are not part of the mechanism: for now, a phone used as a sensor.

Spec syntax, inside a link:

```yaml
mounts:
  - {type: iphone_17_pro, name: phone, pos: [240, 0, 80], pitch: 15, orientation: landscape}
```

The phone is a model file written by iMuninn (https://github.com/Bardreamaster/imuninn), which makes one for each
iPhone from Apple's dimensional drawings:

```python
from imuninn import hardware
hardware.export("iPhone 17 Pro", "mjcf", "phones/")  # writes phones/iphone_17_pro.xml
```

The file holds one body, ``device``: a box for the phone, a cylinder for each rear lens, and a site for each frame
(``magsafe``, ``cam_main_optical``, ...). The device frame has x toward the right edge, y toward the top edge and z
out of the screen. This module reads the file and fixes the phone to a link. It does not import iMuninn. The frames
keep their iMuninn names behind the name of the mount, for example ``phone_cam_main_optical``.

``pos`` is the centre of the phone's box in the link frame (mm). The rear cameras look along the link's +x, turned
by ``yaw`` about z and tilted down by ``pitch`` (degrees). With ``orientation: landscape`` the top edge of the phone
points to the robot's left: the picture of the rear cameras is then upright. With ``portrait`` it points up.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from .spec import SpecError, library_dirs

MM = 1e-3
G_ACC = 4
C_GROUND = 2  # mjcf.C_GROUND: touches the floor and the terrain only
PHONES_KIND = "phones"

# What the iMuninn file does not carry, from Apple's technical specifications: the weight, and the 35 mm equivalent
# focal lengths of the rear cameras. Without a weight here, the mass is the estimate in the file.
PUBLISHED = {
    "iphone_17_pro": {
        "label": "iPhone 17 Pro",
        "mass": 0.206,  # kg
        "focal_35mm": {"main": 24.0, "ultrawide": 13.0, "tele": 100.0},
    },
}
RESOLUTION = (1920, 1440)  # the 4:3 picture, long side first
# The camera names of this package and the iMuninn frame of each.
CAMERA_FRAMES = {
    "main": "cam_main_optical",
    "ultrawide": "cam_ultra_wide_optical",
    "tele": "cam_telephoto_optical",
    "front": "cam_front_optical",
}


@dataclass
class Phone:
    """A phone model read from an iMuninn file. Lengths are in mm, in the device frame."""

    key: str  # the file name without ".xml", for example "iphone_17_pro"
    label: str
    mass: float  # kg
    boxes: list = field(default_factory=list)  # (name, centre, half size, rgba)
    cylinders: list = field(default_factory=list)  # (name, centre, radius, half length, rgba); the axis is device z
    sites: dict = field(default_factory=dict)  # name: (position, 3 x 3 rotation)
    focal_35mm: dict = field(default_factory=dict)  # camera name: 35 mm equivalent focal length

    @property
    def body(self) -> tuple:
        """The box of the phone itself: the one named ``body``, or the first."""
        return next((b for b in self.boxes if b[0] == "body"), self.boxes[0])

    @property
    def centre(self) -> np.ndarray:
        """The centre of the phone's box."""
        return self.body[1]


def _plain(text: str) -> str:
    return re.sub(r"[^a-z0-9]", "", str(text).lower())


def phone_files() -> dict[str, Path]:
    """The phone files by name: those in ``$BONES_HOME/phones`` first, then the ones of the package."""
    found: dict[str, Path] = {}
    for folder in library_dirs(PHONES_KIND):
        for path in sorted(folder.glob("*.xml")) if folder.is_dir() else []:
            found.setdefault(path.stem, path)
    return found


def _numbers(text: str | None, count: int, what: str) -> np.ndarray:
    values = [float(v) for v in (text or "").split()]
    if len(values) != count:
        raise SpecError(f"{what}: expected {count} numbers, found '{text}'")
    return np.array(values)


def load_phone(kind: str) -> Phone:
    """Read the phone file whose name matches ``kind``. Case, spaces and punctuation do not count: ``iphone17pro``,
    ``iphone_17_pro`` and ``iPhone 17 Pro`` name the same file."""
    files = phone_files()
    key = next((k for k in files if _plain(k) == _plain(kind)), None)
    if key is None:
        raise SpecError(f"unknown mount type '{kind}' (known: {', '.join(sorted(files))})")
    path = files[key]
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as error:
        raise SpecError(f"{path}: not a model file ({error})") from None
    body = root.find("./worldbody/body")
    if body is None:
        raise SpecError(f"{path}: no body in the file")
    materials = {
        m.get("name"): _numbers(m.get("rgba"), 4, f"{path.name}: material").tolist() for m in root.iter("material")
    }
    published = PUBLISHED.get(key, {})
    inertial = body.find("inertial")
    mass = published.get("mass", float(inertial.get("mass")) if inertial is not None else 0.0)
    phone = Phone(key, published.get("label", key), mass, focal_35mm=dict(published.get("focal_35mm", {})))
    for geom in body.findall("geom"):
        name, what = geom.get("name") or f"geom{len(phone.boxes) + len(phone.cylinders)}", f"{path.name}: geom"
        if any(geom.get(a) for a in ("quat", "euler", "axisangle", "fromto", "zaxis", "xyaxes")):
            raise SpecError(f"{what} '{name}' is turned; this reader takes boxes and cylinders along the device axes")
        centre = _numbers(geom.get("pos", "0 0 0"), 3, what) / MM
        rgba = materials.get(geom.get("material"), [0.5, 0.5, 0.5, 1.0])
        if geom.get("type") == "box":
            phone.boxes.append((name, centre, _numbers(geom.get("size"), 3, what) / MM, rgba))
        elif geom.get("type") == "cylinder":
            radius, half = _numbers(geom.get("size"), 2, what) / MM
            phone.cylinders.append((name, centre, radius, half, rgba))
        else:
            raise SpecError(f"{what} '{name}' has type '{geom.get('type')}'; this reader takes boxes and cylinders")
    if not phone.boxes:
        raise SpecError(f"{path}: no box for the phone")
    for site in body.findall("site"):
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, _numbers(site.get("quat", "1 0 0 0"), 4, f"{path.name}: site"))
        phone.sites[site.get("name")] = (
            _numbers(site.get("pos", "0 0 0"), 3, f"{path.name}: site") / MM,
            rotation.reshape(3, 3),
        )
    return phone


def fov_deg(f35: float) -> tuple[float, float]:
    """(long-side, short-side) field of view in degrees of a 4:3 sensor with this 35 mm equivalent focal length."""
    return (2 * math.degrees(math.atan(17.3 / f35)), 2 * math.degrees(math.atan(13.0 / f35)))


def _rot(axis, deg):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q.tolist()


def _axes(mnt: dict, pitch: float | None = None):
    """Up of a mounted phone in its link, and the axes of its device frame as the columns of a matrix (z out of the
    screen, so the back of the phone faces forward). ``pitch`` replaces the mount's own."""
    tilt = float(mnt.get("pitch", 0)) if pitch is None else pitch
    R = _rot([0, 0, 1], float(mnt.get("yaw", 0))) @ _rot([0, 1, 0], tilt)
    f, left, up = R[:, 0], R[:, 1], R[:, 2]
    if float(mnt.get("roll", 0)):
        Rr = _rot(f, float(mnt["roll"]))
        left, up = Rr @ left, Rr @ up
    landscape = mnt.get("orientation", "landscape") != "portrait"
    return up, (np.column_stack([up, left, -f]) if landscape else np.column_stack([-left, up, -f]))


def mounted(link, mnt: dict) -> dict:
    """A mounted phone as a part of its own that tilts on its link, for the Fusion side (mm and degrees).

    ``pos`` and ``R`` are the seat in the link's frame: the centre of the phone's box, x where the rear cameras look
    before the tilt, z the axis the phone tilts about. The part's own frame lies on the seat, turned about z by
    ``pitch``. ``solids`` and ``frames`` are the shapes and the frames of the MJCF in the part's frame; a frame is
    named as its site."""
    try:
        ph = load_phone(mnt.get("type"))
    except SpecError as error:
        raise SpecError(f"link '{link.name}': {error}") from None
    name = mnt.get("name") or ph.key
    yaw = _rot([0, 0, 1], float(mnt.get("yaw", 0)))
    seat = np.column_stack([yaw[:, 0], -yaw[:, 2], yaw[:, 1]])
    part = _axes(mnt, 0.0)[1].T @ seat  # the part's axes in the device frame

    def place(p):
        return part.T @ (np.asarray(p, float) - ph.centre)

    solids = []
    for tag, centre, half, rgba in ph.boxes:
        box = {"kind": "box", "tag": tag, "role": "phone", "rgba": tuple(rgba)}
        solids.append({**box, "pos": place(centre), "mat": part.T.copy(), "half": np.asarray(half, float)})
    for tag, centre, radius, half, rgba in ph.cylinders:
        lens = {"kind": "cylinder", "tag": tag, "role": "lens", "rgba": tuple(rgba), "r": float(radius)}
        solids.append({**lens, "p0": place(centre - [0, 0, half]), "p1": place(centre + [0, 0, half])})
    frames = {"device": (np.zeros(3), np.eye(3)), **ph.sites}
    frames.setdefault("imu", frames["device"])

    def turn(rot):  # the file gives a site's turn to nine digits: take the nearest true rotation, as MuJoCo does
        u, _, vt = np.linalg.svd(rot)
        return part.T @ u @ vt

    return {
        "name": name,
        "link": link.name,
        "label": ph.label,
        "pos": np.asarray(mnt["pos"], float),
        "R": seat,
        "pitch": float(mnt.get("pitch", 0)),
        "solids": solids,
        "frames": [{"joint": f"{name}_{tag}", "pos": place(p), "R": turn(rot)} for tag, (p, rot) in frames.items()],
    }


def add_mount(builder, body, link, mnt: dict):
    try:
        ph = load_phone(mnt.get("type"))
    except SpecError as error:
        raise SpecError(f"link '{link.name}': {error}") from None
    name = mnt.get("name") or ph.key
    pos = np.asarray(mnt["pos"], float)
    landscape = mnt.get("orientation", "landscape") != "portrait"
    up, D = _axes(mnt)
    origin = pos - D @ ph.centre

    def place(p):
        return origin + D @ p

    def register(tag, role):
        builder.roles[f"{name}_{tag}"] = role
        builder.owners[f"{name}_{tag}"] = name
        # the body, like the motors and the links: touches the floor and the terrain, passes through the robot
        solid = role == "phone" and builder.ground_contact and f"{name}_{tag}" not in builder.no_ground
        return dict(name=f"{name}_{tag}", group=G_ACC, contype=C_GROUND if solid else 0, conaffinity=0)

    for tag, centre, half, rgba in ph.boxes:
        body.add_geom(
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=(place(centre) * MM).tolist(),
            quat=_quat(D),
            size=(half * MM).tolist(),
            rgba=list(rgba),
            mass=ph.mass if tag == ph.body[0] else 0.0,
            **register(tag, "phone"),
        )
    for tag, centre, radius, half, rgba in ph.cylinders:
        p0, p1 = place(centre - [0, 0, half]), place(centre + [0, 0, half])
        body.add_geom(
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            fromto=(p0 * MM).tolist() + (p1 * MM).tolist(),
            size=[radius * MM, 0, 0],
            rgba=list(rgba),
            mass=0.0,
            **register(tag, "lens"),
        )
    frames = {"device": (np.zeros(3), np.eye(3)), **ph.sites}
    frames.setdefault("imu", frames["device"])
    for tag, (p, rotation) in frames.items():
        body.add_site(
            name=f"{name}_{tag}",
            pos=(place(p) * MM).tolist(),
            quat=_quat(D @ rotation),
            size=[0.004 if tag == "imu" else 0.002, 0, 0],
            rgba=[0.9, 0.8, 0.1, 1],
            group=1,
        )
    builder.s.add_sensor(
        name=f"{name}_acc",
        type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname=f"{name}_imu",
    )
    builder.s.add_sensor(
        name=f"{name}_gyro", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=mujoco.mjtObj.mjOBJ_SITE, objname=f"{name}_imu"
    )
    focal = {**ph.focal_35mm, **(mnt.get("focal_35mm") or {})}
    want = mnt.get("cameras") or [c for c in CAMERA_FRAMES if c in focal and CAMERA_FRAMES[c] in ph.sites]
    w, h = RESOLUTION if landscape else RESOLUTION[::-1]
    for cname in want:
        if cname not in CAMERA_FRAMES:
            raise SpecError(f"mount '{name}': unknown camera '{cname}' (known: {', '.join(CAMERA_FRAMES)})")
        if CAMERA_FRAMES[cname] not in ph.sites:
            raise SpecError(f"mount '{name}': the file of {ph.label} has no frame '{CAMERA_FRAMES[cname]}'")
        if cname not in focal:
            raise SpecError(f"mount '{name}': no focal length for camera '{cname}'; give focal_35mm: {{{cname}: mm}}")
        p, rotation = ph.sites[CAMERA_FRAMES[cname]]
        axis = D @ rotation[:, 2]  # where the camera looks
        # A MuJoCo camera looks along its -z with +y up. Keep the picture upright in both orientations.
        fl, fs = fov_deg(float(focal[cname]))
        cam = body.add_camera(
            name=f"{name}_{cname}",
            pos=(place(p) * MM).tolist(),
            quat=_quat(np.column_stack([np.cross(axis, up), up, -axis])),
            fovy=fs if landscape else fl,
        )
        cam.resolution = [int(w), int(h)]
