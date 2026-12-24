"""Write a robot spec in Python instead of YAML.

The classes here fill in the same dictionary that a robot file holds, so a robot made in code and a robot read
from a file go through the same resolver and give the same outputs.

```python
from robot_bones import RobotSpec

spec = RobotSpec("one_leg", label="One leg")
spec.param("thigh", 200, min=120, max=300, desc="hip axis to knee axis")
spec.param("shank", expr="1.2 * thigh")
spec.motor("rs06")
trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90), init=30)
thigh = hip.link("thigh")
knee = thigh.joint("knee", motor="rs06", out=[0, 0, "-thigh"], z=[0, 1, 0], range=(-150, 0), init=-60)
knee.link("shank", foot={"pos": [0, 0, "-shank"], "r": 18})
design = spec.design()
```

A length or an angle is a number or an expression of the parameters, written as a string. Lengths are in mm and
angles in degrees; x points forward, y to the left and z up.
"""

from __future__ import annotations

import copy
from collections.abc import Mapping, Sequence
from typing import Any

Number = float | int | str  # a value or an expression such as "2 * thigh"
Vector = Sequence[Number]


def _clean(d: dict) -> dict:
    return {k: v for k, v in d.items() if v is not None}


def _plain(v: Any) -> Any:
    """Tuples become lists so the spec can be written as YAML."""
    if isinstance(v, Mapping):
        return {k: _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_plain(x) for x in v]
    return v


class JointSpec:
    """One motor: where it sits on its parent link, which way its axis points, and the link it drives."""

    def __init__(self, data: dict):
        self.data = data

    @property
    def name(self) -> str:
        return self.data["name"]

    def link(
        self,
        name: str,
        *,
        shape: Mapping | str | None = None,
        shapes: Sequence[Mapping] | None = None,
        mass: Number | None = None,
        foot: Mapping | None = None,
        semantic: str | None = None,
        **more: Any,
    ) -> LinkSpec:
        """Define the link this motor drives and return it.

        ``shape`` is one shape (``"auto"``, ``"l_plate"``, ``"ball_rod"`` or a dictionary such as
        ``{"type": "box", "size": [...]}``); ``shapes`` is a list of them. Without either the link gets the shape
        ``auto``: a rod from the driving motor to every motor and foot the link carries. ``foot`` is
        ``{"pos": [...], "r": radius}`` in the link's frame. Positions are in the frame of the link, whose origin is
        the output face of the driving motor.
        """
        if isinstance(shape, str):
            shape = {"type": shape}
        self.data["link"] = _clean(
            {
                "name": name,
                "semantic": semantic,
                "mass": mass,
                "shape": _plain(shape),
                "shapes": _plain(shapes),
                "foot": _plain(foot),
                **_plain(more),
            }
        )
        return LinkSpec(self.data["link"])


class LinkSpec:
    """One rigid part. Motors are added to it with ``joint``, or as copies of a template with ``use``."""

    def __init__(self, data: dict):
        self.data = data

    @property
    def name(self) -> str:
        return self.data["name"]

    def joint(
        self,
        name: str,
        *,
        motor: str,
        z: Vector,
        out: Vector | None = None,
        pos: Vector | None = None,
        center: Vector | None = None,
        x: Vector | None = None,
        range: Sequence[Number] | None = None,
        init: Number | None = None,
        locked: Number | None = None,
        sign: float | None = None,
        semantic: str | None = None,
        when: str | None = None,
        keep_foot: bool | None = None,
        **more: Any,
    ) -> JointSpec:
        """Mount a motor on this link and return the joint.

        Give the motor's place in one of three ways, all in this link's frame: ``out`` is the centre of the output
        flange's outer face, ``pos`` is the centre of the mounting face (the motor's origin), ``center`` is the
        middle of the motor. ``z`` is the axis, pointing from the back of the motor to its output; ``x`` is the
        side the cable leaves on. ``range`` and ``init`` are in degrees; ``locked`` freezes the joint at an angle.
        ``when`` names an option: the motor and everything it carries exist only while that option is on.
        With ``keep_foot`` the foot of the leg stays where it is when this joint's home angle is not 0: the leg's
        other joints take the home angles that hold it there.
        """
        if sum(v is not None for v in (out, pos, center)) > 1:
            raise ValueError(f"joint '{name}': give one of out, pos and center")
        d = _clean(
            {
                "when": when,
                "name": name,
                "semantic": semantic,
                "motor": motor,
                "out": _plain(out),
                "pos": _plain(pos),
                "center": _plain(center),
                "z": _plain(z),
                "x": _plain(x),
                "range": _plain(range),
                "init": init,
                "locked": locked,
                "sign": sign,
                "keep_foot": keep_foot,
                **_plain(more),
            }
        )
        self.data.setdefault("children", []).append(d)
        return JointSpec(d)

    def use(
        self,
        template: str,
        *,
        prefix: str = "",
        reflect: Sequence[float] = (1, 1, 1),
        joints: Mapping | None = None,
        offset: Vector | None = None,
        names: Mapping | None = None,
        values: Mapping | None = None,
        when: str | None = None,
    ) -> None:
        """Add a copy of a template (see ``RobotSpec.template``).

        ``prefix`` goes in front of every name in the copy. ``reflect`` mirrors it: ``(1, -1, 1)`` makes the
        right-hand copy of a left-hand template. ``joints`` changes settings of single joints in this copy, for
        example ``{"knee": {"init": -60, "range": [-150, 0]}}``. ``values`` sets names the template's expressions
        use, for this copy only.
        """
        d = _clean(
            {
                "when": when,
                "use": template,
                "prefix": prefix or None,
                "reflect": list(reflect),
                "joints": _plain(joints),
                "offset": _plain(offset),
                "names": _plain(names),
                "with": _plain(values),
            }
        )
        self.data.setdefault("children", []).append(d)

    def shape(self, type: str, **fields: Any) -> LinkSpec:
        """Add one more shape to the link, for example ``shape("cylinder", p0=[0, 0, 0], p1=[100, 0, 0], r=8)``."""
        if "shape" in self.data:
            self.data["shapes"] = [self.data.pop("shape")]
        self.data.setdefault("shapes", []).append({"type": type, **_plain(fields)})
        return self

    def foot(self, pos: Vector, r: Number = 20) -> LinkSpec:
        """Give the link a ball foot with a touch sensor at ``pos``."""
        self.data["foot"] = {"pos": _plain(pos), "r": r}
        return self

    def mount(self, type: str, name: str, *, pos: Vector, **fields: Any) -> LinkSpec:
        """Fix an accessory to the link, for example ``mount("iphone_17_pro", "phone", pos=[...], pitch=15)``."""
        self.data.setdefault("mounts", []).append({"type": type, "name": name, "pos": _plain(pos), **_plain(fields)})
        return self


class RobotSpec:
    """A robot spec under construction. ``to_dict`` gives the dictionary a spec file would hold."""

    def __init__(
        self,
        name: str,
        *,
        label: str | None = None,
        description: str = "",
        floating: bool | None = None,
        mirror_axes: bool | None = None,
        link_style: str | None = None,
        **options: Any,
    ):
        self.data: dict = _clean({"name": name, "label": label or name, "description": description or None})
        opts = _clean({"floating": floating, "mirror_axes": mirror_axes, "link_style": link_style, **options})
        if opts:
            self.data["options"] = opts

    @property
    def name(self) -> str:
        return self.data["name"]

    def param(
        self,
        name: str,
        value: float | None = None,
        *,
        expr: str | None = None,
        min: float | None = None,
        max: float | None = None,
        step: float | None = None,
        unit: str = "mm",
        desc: str = "",
        group: str = "",
        when: str | None = None,
    ) -> RobotSpec:
        """Declare a parameter: an independent one with ``value`` (and the range it may be varied in), or a derived
        one with ``expr``. Later parameters and every length in the robot can use it by name."""
        if (value is None) == (expr is None):
            raise ValueError(f"param '{name}': give either a value or an expr")
        d = _clean(
            {
                "value": value,
                "expr": expr,
                "min": min,
                "max": max,
                "step": step,
                "unit": unit if unit != "mm" else None,
                "desc": desc or None,
                "group": group or None,
                "when": when,
            }
        )
        self.data.setdefault("params", {})[name] = d
        return self

    def motor(
        self,
        alias: str,
        *,
        file: str | None = None,
        tau_peak: float | None = None,
        gear_ratio: float | None = None,
        speed_noload: float | None = None,
        geometry: Mapping | None = None,
        properties: Mapping | None = None,
        label: str | None = None,
    ) -> RobotSpec:
        """Declare a motor type under the name ``alias``.

        Without other arguments the motor is read from ``motors/<alias>.yaml``; ``file`` names another file.
        With ``tau_peak`` (N m) the motor is a generic one sized from its peak torque. ``geometry`` and
        ``properties`` give or change single values, for example ``geometry={"d_body": 90, "h_body": 42}``.
        Its dimensions are then available to expressions as ``<alias>_d_body``, ``<alias>_h_flange`` and so on.
        """
        if tau_peak is not None:
            d: dict = {
                "generic": _clean({"tau_peak": tau_peak, "gear_ratio": gear_ratio, "speed_noload": speed_noload})
            }
        elif file is not None or (geometry is None and properties is None):
            d = {"file": file or alias}
        else:
            d = {}
        d.update(_clean({"label": label, "geometry": _plain(geometry), "properties": _plain(properties)}))
        self.data.setdefault("motors", {})[alias] = d
        return self

    def base(
        self,
        name: str = "base",
        *,
        shape: Mapping | str | None = None,
        shapes: Sequence[Mapping] | None = None,
        mass: Number | None = None,
        semantic: str | None = None,
        **more: Any,
    ) -> LinkSpec:
        """Define the root link (the trunk of a legged robot, the stand of an arm) and return it."""
        if isinstance(shape, str):
            shape = {"type": shape}
        self.data["base"] = _clean(
            {
                "name": name,
                "semantic": semantic,
                "mass": mass,
                "shape": _plain(shape),
                "shapes": _plain(shapes),
                **_plain(more),
            }
        )
        return LinkSpec(self.data["base"])

    def template(
        self,
        template: str,
        name: str,
        *,
        motor: str,
        z: Vector,
        out: Vector | None = None,
        pos: Vector | None = None,
        center: Vector | None = None,
        x: Vector | None = None,
        range: Sequence[Number] | None = None,
        init: Number | None = None,
        semantic: str | None = None,
        **more: Any,
    ) -> JointSpec:
        """Start a template: a chain that begins with the joint described here and is added to a link, once or
        several times, with ``LinkSpec.use``. A leg is the usual template."""
        holder = LinkSpec({"name": "_"})
        j = holder.joint(
            name,
            motor=motor,
            z=z,
            out=out,
            pos=pos,
            center=center,
            x=x,
            range=range,
            init=init,
            semantic=semantic,
            **more,
        )
        self.data.setdefault("templates", {})[template] = j.data
        return j

    def preset(
        self, name: str, *, label: str | None = None, params: Mapping | None = None, joints: Mapping | None = None
    ) -> RobotSpec:
        """Name a configuration: parameter values and joint settings (``{"hip": {"init": 20}}`` or
        ``{"hip": {"locked": 0}}``) laid over the robot when the preset is chosen."""
        self.data.setdefault("presets", {})[name] = _clean(
            {"label": label, "params": _plain(params), "joints": _plain(joints)}
        )
        return self

    def option(self, **options: Any) -> RobotSpec:
        """Set options such as ``floating``, ``mirror_axes``, ``link_style`` or a switch a ``when`` refers to."""
        self.data.setdefault("options", {}).update(options)
        return self

    def to_dict(self) -> dict:
        """The spec as a plain dictionary (a copy)."""
        if "base" not in self.data:
            raise ValueError(f"robot '{self.name}': define the base link first")
        return copy.deepcopy(self.data)

    def to_yaml(self) -> str:
        """The spec as the text of a spec file."""
        import yaml

        return yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True, default_flow_style=None, width=110)

    def design(self):
        """The robot at the values written in the spec, ready to build, vary and export."""
        from .design import Design

        return Design(self.to_dict())
