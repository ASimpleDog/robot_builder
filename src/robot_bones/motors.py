"""Parametric motor: three coaxial cylinders plus properties.

The cylinders are the body, the bump on the back and the output flange: three diameters and three heights.

Motor frame (the same on the Fusion side and the MuJoCo side)
  origin  centre of the mounting face: the housing face on the output side that
          bolts to the fixed part
  +z      rotation axis, pointing from the back of the motor towards the output
  +x      towards the cable outlet (stator reference); the rotor marker also
          points along +x at joint angle 0

Key points on the axis
  P_mount (0, 0, 0)                   design datum
  P_out   (0, 0, h_flange)            centre of the outer flange face
  P_back  (0, 0, -(h_body + h_back))  centre of the back face

All lengths are millimetres.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

GEOM_KEYS = ["d_body", "h_body", "d_back", "h_back", "d_flange", "h_flange"]  # the motor itself
# A disc that a robot bolts on the output flange, between the flange and the link it drives. It is a part of the
# robot, so a robot file gives it where it names the motor: ``motors: {rs06: {file: rs06, adapter: {d: 50, h: 8}}}``.
ADAPTER_KEYS = ["d_adapter", "h_adapter"]
SIZE_KEYS = GEOM_KEYS + ADAPTER_KEYS  # every length a robot can set or change for one of its motors
GEOM_LABELS = {
    "d_body": "壳体直径",
    "h_body": "壳体高度",
    "d_back": "背部凸起直径",
    "h_back": "背部凸起高度",
    "d_flange": "输出法兰直径",
    "h_flange": "法兰凸出安装面的高度",
    "d_adapter": "转接盘直径",
    "h_adapter": "转接盘厚度",
}
PROP_DEFAULTS = {
    "mass": 0.5,  # kg
    "tau_peak": 10.0,  # N*m
    "tau_rated": 3.0,  # N*m
    "gear_ratio": 6.0,
    "speed_noload": 300.0,  # rpm at the output
    "rotor_inertia": 5e-5,  # kg*m^2, before the gearbox
    "damping": 0.05,  # N*m*s/rad at the output
    "frictionloss": 0.1,  # N*m at the output
    "rotor_mass_frac": 0.1,  # share of the mass that turns with the output
}

# libyaml where PyYAML was built with it: the same data, several times faster than the pure-Python loader
_Loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)


def read_yaml(text: str):
    """Parse YAML text into plain Python data."""
    return yaml.load(text, Loader=_Loader)  # noqa: S506 (a safe loader either way)


@dataclass
class Motor:
    name: str
    label: str = ""
    geometry: dict = field(default_factory=dict)
    properties: dict = field(default_factory=dict)
    source: str = "inline"
    vendor: str = ""
    catalog: dict = field(default_factory=dict)  # values of the data sheet that the model does not use
    file: str = ""  # name of the motor file in the library, if the motor comes from one

    def __post_init__(self):
        g = {k: float(self.geometry.get(k, 0.0)) for k in SIZE_KEYS}
        for k in ("d_body", "h_body", "d_flange", "h_flange"):
            if g[k] <= 0:
                raise ValueError(f"motor '{self.name}': {k} must be > 0")
        for k in ("d_back", "h_back", "d_adapter", "h_adapter"):
            if g[k] < 0:
                raise ValueError(f"motor '{self.name}': {k} must be >= 0")
        self.geometry = g
        p = dict(PROP_DEFAULTS)
        p.update({k: float(v) for k, v in (self.properties or {}).items()})
        self.properties = p
        if not self.label:
            self.label = self.name

    # -- derived lengths (mm) -------------------------------------------------
    @property
    def stator_len(self) -> float:
        return self.geometry["h_body"] + self.geometry["h_back"]

    @property
    def out_offset(self) -> float:
        """Distance from the mounting face to the face the driven link bolts to."""
        return self.geometry["h_flange"] + self.geometry["h_adapter"]

    @property
    def total_len(self) -> float:
        return self.stator_len + self.out_offset

    @property
    def out_diameter(self) -> float:
        g = self.geometry
        return g["d_adapter"] if g["h_adapter"] > 0 and g["d_adapter"] > 0 else g["d_flange"]

    @property
    def envelope_radius(self) -> float:
        """Radius of the sphere centred mid-way along the axis that contains the motor."""
        g = self.geometry
        r = max(g["d_body"], g["d_back"], g["d_flange"], g["d_adapter"]) / 2.0
        return math.hypot(r, self.total_len / 2.0)

    @property
    def armature(self) -> float:
        p = self.properties
        return p["gear_ratio"] ** 2 * p["rotor_inertia"]

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "label": self.label,
            "source": self.source,
            "file": self.file,
            "vendor": self.vendor,
            "geometry": {k: self.geometry[k] for k in GEOM_KEYS},
            "adapter": {"d": self.geometry["d_adapter"], "h": self.geometry["h_adapter"]},
            "properties": dict(self.properties),
            "catalog": dict(self.catalog),
            "derived": {
                "stator_len": self.stator_len,
                "out_offset": self.out_offset,
                "total_len": self.total_len,
                "envelope_radius": self.envelope_radius,
                "armature": self.armature,
            },
        }


def generic_mass(tau_peak: float) -> float:
    """Mass (kg) the actuator trend gives a motor of this peak torque (N m)."""
    return 0.0653 * max(float(tau_peak), 0.05) ** 0.666


def generic_motor(
    name: str,
    tau_peak: float,
    gear_ratio: float | None = None,
    speed_noload: float | None = None,
    label: str = "",
    mass: float | None = None,
) -> Motor:
    """Estimate a motor's cylinders from its peak torque.

    Mass follows the actuator trend fitted in Draft (Nguyen, Coelho, Kim 2026):
    m = 0.0653 * tau^0.666, unless ``mass`` (kg) gives it. The volume uses the RS06's mean density (about
    2040 kg/m^3) and the cylinder proportions are the RS06's. Rotor inertia uses
    Draft's J = 27.2 * r^4 with the radius the trend gives for this torque, so ``mass`` changes the size and
    the weight of the motor and leaves the armature of its joint alone.
    """
    tau = max(float(tau_peak), 0.05)
    aspect = 0.574  # total length / diameter (RS06)

    def diameter(kg):  # m
        return (4.0 * (kg / 2040.0) / (math.pi * aspect)) ** (1.0 / 3.0)

    d_trend = diameter(generic_mass(tau))
    mass = float(mass) if mass else generic_mass(tau)
    d = diameter(mass)
    total = aspect * d
    h_flange = max(0.06 * total, 0.0015)
    h_back = 0.30 * total
    h_body = total - h_back - h_flange
    geometry = {
        "d_body": d * 1e3,
        "h_body": h_body * 1e3,
        "d_back": 0.8 * d * 1e3,
        "h_back": h_back * 1e3,
        "d_flange": 0.5 * d * 1e3,
        "h_flange": h_flange * 1e3,
    }
    gr = float(gear_ratio) if gear_ratio else 6.0
    props = {
        "mass": mass,
        "tau_peak": tau,
        "tau_rated": tau / 3.0,
        "gear_ratio": gr,
        "speed_noload": float(speed_noload) if speed_noload else 300.0,
        "rotor_inertia": 27.2 * (d_trend / 2.0) ** 4,
        "damping": 0.002 * tau,
        "frictionloss": 0.004 * tau,
    }
    return Motor(
        name=name,
        label=label or f"generic {tau:g} N·m",
        geometry=geometry,
        properties=props,
        source="generic",
    )


def _no_adapter(geometry: dict, where: str) -> dict:
    extra = [k for k in ADAPTER_KEYS if k in (geometry or {})]
    if extra:
        raise ValueError(
            f"{where}: {' and '.join(extra)} are not motor dimensions. The adapter disc is a part of the robot: "
            "write 'adapter: {d: ..., h: ...}' beside the motor in the robot file"
        )
    return geometry or {}


def load_motor_file(path: Path) -> Motor:
    d = read_yaml(Path(path).read_text(encoding="utf-8"))
    return Motor(
        name=d.get("name", Path(path).stem),
        label=d.get("label", ""),
        geometry=_no_adapter(d.get("geometry", {}), f"motor file {Path(path).name}"),
        properties=d.get("properties", {}),
        source="file",
        vendor=str(d.get("vendor", "")),
        catalog=dict(d.get("catalog") or {}),
        file=Path(path).stem,
    )


def resolve_motors(defs: dict | None, motors_dir, overrides: dict | None = None) -> dict[str, Motor]:
    """Build the motor table of one robot.

    ``motors_dir`` is one folder or a list of folders searched in order. ``defs`` maps an alias to
    ``{file: rs06}``, ``{generic: {tau_peak: 24}}`` or an inline ``{geometry: ..., properties: ...}``. Each of them
    can add ``adapter: {d: 50, h: 8}``: a disc that this robot bolts on the output flange of the motor.
    ``overrides`` maps an alias to the geometry, adapter and property values laid over it. An entry
    ``file: rs03`` there puts that motor file in place of the robot's own motor; the adapter disc stays.
    """
    out: dict[str, Motor] = {}
    dirs = [Path(x) for x in (motors_dir if isinstance(motors_dir, (list, tuple)) else [motors_dir])]
    for alias, d in (defs or {}).items():
        d = d or {}
        swap = ((overrides or {}).get(alias) or {}).get("file")
        if swap:
            d = {"file": str(swap), **({"adapter": d["adapter"]} if d.get("adapter") else {})}
        if "file" in d:
            found = next((x / f"{d['file']}.yaml" for x in dirs if (x / f"{d['file']}.yaml").is_file()), None)
            if found is None:
                known = sorted({f.stem for x in dirs for f in x.glob("*.yaml")})
                raise ValueError(f"motor '{alias}': no motor file named '{d['file']}' (known: {', '.join(known)})")
            m = load_motor_file(found)
            m = copy.deepcopy(m)
            m.name = alias
        elif "generic" in d:
            g = d["generic"]
            m = generic_motor(
                alias, g["tau_peak"], g.get("gear_ratio"), g.get("speed_noload"), d.get("label", ""), g.get("mass")
            )
        else:
            m = Motor(
                name=alias,
                label=d.get("label", ""),
                geometry=_no_adapter(d.get("geometry", {}), f"motor '{alias}'"),
                properties=d.get("properties", {}),
                source="inline",
            )
        # per-robot tweaks on top of the file / the estimate
        geo, props = dict(m.geometry), dict(m.properties)
        if "file" in d or "generic" in d:
            geo.update({k: float(v) for k, v in _no_adapter(d.get("geometry"), f"motor '{alias}'").items()})
            props.update({k: float(v) for k, v in (d.get("properties") or {}).items()})
        adapter = d.get("adapter") or {}
        unknown = sorted(set(adapter) - {"d", "h"})
        if unknown:
            raise ValueError(f"motor '{alias}': adapter takes d and h, not {', '.join(unknown)}")
        geo.update({f"{k}_adapter": float(v) for k, v in adapter.items()})
        ov = (overrides or {}).get(alias) or {}
        for k, v in ov.items():
            if k in SIZE_KEYS:
                geo[k] = float(v)
            elif k in PROP_DEFAULTS:
                props[k] = float(v)
        out[alias] = Motor(
            name=alias,
            label=m.label,
            geometry=geo,
            properties=props,
            source=m.source,
            vendor=m.vendor,
            catalog=m.catalog,
            file=m.file,
        )
    return out
