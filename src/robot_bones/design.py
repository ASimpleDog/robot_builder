"""A robot at one set of values, and the things made from it.

``Design`` is the Python entry point of the package. It holds a spec (read from a file or written with
``robot_bones.RobotSpec``) and the values laid over it, and gives the MuJoCo model, MJCF, URDF, key points
and Fusion scripts. A design is a value: every method that changes something returns a new design.

```python
from robot_bones import Design

dog = Design.load("asimpledog")
longer = dog.set(thigh_len=220, shank_len=290)
longer.save("out/longer")                       # MJCF, URDF and the actuator table
batch = dog.sample(64, spread=0.2, seed=1)      # 64 designs with every length varied by up to 20 %
```
"""

from __future__ import annotations

import copy
import itertools
from collections.abc import Callable, Iterable, Mapping, Sequence
from functools import cached_property
from pathlib import Path
from typing import Any

from .motors import ADAPTER_KEYS, GEOM_KEYS, PROP_DEFAULTS, SIZE_KEYS
from .spec import Param, Robot, SpecError, load_spec, register_spec, resolve


def _joint_entry(v: Any) -> dict:
    return {"init": float(v)} if isinstance(v, (int, float)) else dict(v)


class Design:
    """One robot at one set of values.

    Args:
        spec: The robot spec as a dictionary, as ``load_spec`` or ``RobotSpec.to_dict`` gives it.
        params: Parameter values that differ from the spec, by parameter name.
        motors: Motor values that differ, as ``{alias: {dimension or property: value}}``.
        joints: Joint settings that differ, as ``{joint: angle}`` (the home angle in degrees),
            ``{joint: {"init": angle}}`` or ``{joint: {"locked": angle}}``; ``{"locked": None}`` unlocks.
        preset: One of the spec's presets, laid over the spec before the other values.
        options: Options that differ, for example ``{"link_style": "bent"}``.
        label: A name for this design in tables and file names.
    """

    def __init__(
        self,
        spec: Mapping,
        *,
        params: Mapping[str, float] | None = None,
        motors: Mapping[str, Mapping[str, float]] | None = None,
        joints: Mapping[str, Any] | None = None,
        preset: str | None = None,
        options: Mapping[str, Any] | None = None,
        label: str | None = None,
    ):
        if not isinstance(spec, Mapping) or "base" not in spec:
            raise SpecError("a robot spec needs a 'base' link")
        self.spec: dict = copy.deepcopy(dict(spec))
        self.overrides: dict = {k: float(v) for k, v in (params or {}).items()}
        self.motor_overrides: dict = {
            a: {k: str(v) if k == "file" else float(v) for k, v in d.items()} for a, d in (motors or {}).items() if d
        }
        self.joint_overrides: dict = {j: _joint_entry(v) for j, v in (joints or {}).items()}
        self.preset = preset
        self.options: dict = dict(options or {})
        self.label = label

    # -- making designs --------------------------------------------------------------------------------------------
    @classmethod
    def load(cls, name_or_path: str | Path, **values: Any) -> Design:
        """Read a spec by name (from the robots folders) or from a YAML file. ``values`` are those of ``Design``."""
        return cls(load_spec(name_or_path), **values)

    @classmethod
    def from_fusion(
        cls, export: Mapping | str | Path, row: str | None = None, *, spec: Mapping | None = None
    ) -> Design:
        """The design of one configuration row of a Fusion export (see ``bones from-fusion``).

        ``export`` is the file the Fusion export wrote, or its content. Without ``spec`` the robot file the design
        was built from is loaded, or the robot named in the file. Without ``row`` the row that was active in Fusion
        is used.
        """
        from .fusion import from_fusion, read_export, spec_of_export

        data = dict(export) if isinstance(export, Mapping) else read_export(export)
        if spec is None:
            spec = spec_of_export(data)
        r = from_fusion(dict(spec), data, row)
        return cls(spec, params=r.overrides, motors=r.motor_overrides, joints=r.joints, preset=r.preset, label=r.name)

    def _with(self, **changes: Any) -> Design:
        kw = dict(
            params=self.overrides,
            motors=self.motor_overrides,
            joints=self.joint_overrides,
            preset=self.preset,
            options=self.options,
            label=self.label,
        )
        kw.update(changes)
        return Design(self.spec, **kw)

    def set(self, values: Mapping[str, float] | None = None, **more: float) -> Design:
        """A design with these parameter values, for example ``design.set(thigh_len=240)``. An unknown name is an
        error. A derived parameter can be set too; it then no longer follows its formula."""
        new = {**(values or {}), **more}
        known = {p.name for p in self.robot.params} | set(self.spec.get("params") or {})
        unknown = sorted(set(new) - known)
        if unknown:
            raise SpecError(f"{self.name}: unknown parameter {', '.join(unknown)} (known: {', '.join(sorted(known))})")
        return self._with(params={**self.overrides, **new})

    def with_motor(self, alias: str, **values: float) -> Design:
        """A design with other dimensions or properties of one motor type, for example
        ``design.with_motor("rs06", d_body=95, tau_peak=40)``."""
        if alias not in self.robot.motors:
            raise SpecError(f"{self.name}: unknown motor '{alias}' (known: {', '.join(self.robot.motors)})")
        unknown = sorted(k for k in values if k not in SIZE_KEYS and k not in PROP_DEFAULTS)
        if unknown:
            raise SpecError(f"motor '{alias}': unknown value {', '.join(unknown)}")
        return self._with(motors={**self.motor_overrides, alias: {**self.motor_overrides.get(alias, {}), **values}})

    def use_motor(self, alias: str, name: str) -> Design:
        """A design in which the joints of motor type ``alias`` use another motor of the library, for example
        ``design.use_motor("rs06", "rs03")``. The adapter disc of the robot stays; other values set for this
        motor type with ``with_motor`` are dropped. ``robot_bones.find_motors`` finds the names."""
        from .catalog import load_motor

        if alias not in self.robot.motors:
            raise SpecError(f"{self.name}: unknown motor '{alias}' (known: {', '.join(self.robot.motors)})")
        load_motor(name)
        kept = {k: v for k, v in self.motor_overrides.get(alias, {}).items() if k in ADAPTER_KEYS}
        return self._with(motors={**self.motor_overrides, alias: {**kept, "file": name}})

    def with_joints(self, values: Mapping[str, Any] | None = None, **more: Any) -> Design:
        """A design with other joint settings: ``with_joints(FL_kfe=-100)`` sets a home angle in degrees,
        ``with_joints({"FL_hr": {"locked": 30}})`` holds a joint at an angle."""
        new = {j: _joint_entry(v) for j, v in {**(values or {}), **more}.items()}
        known = {j.name for j in self.robot.joints()}
        unknown = sorted(set(new) - known)
        if unknown:
            raise SpecError(f"{self.name}: unknown joint {', '.join(unknown)}")
        merged = {j: dict(v) for j, v in self.joint_overrides.items()}
        for j, v in new.items():
            merged[j] = {**merged.get(j, {}), **v}
        return self._with(joints=merged)

    def with_preset(self, preset: str | None) -> Design:
        """A design on one of the spec's presets (``None`` goes back to the plain spec)."""
        if preset is not None and preset not in self.presets:
            raise SpecError(f"{self.name}: unknown preset '{preset}' (known: {', '.join(self.presets) or 'none'})")
        return self._with(preset=preset)

    def with_options(self, **options: Any) -> Design:
        """A design with other options, for example ``with_options(link_style="bent")``."""
        return self._with(options={**self.options, **options})

    def named(self, label: str) -> Design:
        """The same design under another label."""
        return self._with(label=label)

    def sample(self, n: int, *, spread: float = 0.25, seed: int = 0, only: Sequence[str] | None = None) -> list[Design]:
        """``n`` designs with every independent length and angle parameter drawn uniformly within ``spread`` (a
        fraction) of its value here, inside the parameter's own range. ``only`` limits the draw to some parameters.
        The same seed gives the same designs."""
        from .variations import sample

        drawn = sample(
            self.spec,
            n,
            seed=seed,
            spread=spread,
            base=self.overrides,
            only=list(only) if only else None,
            motor_overrides=self.motor_overrides,
            preset=self.preset,
            options=self.options,
        )
        width = max(3, len(str(n)))
        return [
            self._with(params=ov, label=f"{self.label or self.name}_{i + 1:0{width}d}") for i, ov in enumerate(drawn)
        ]

    def grid(self, **axes: Iterable[float]) -> list[Design]:
        """Every combination of the given parameter values, for example
        ``design.grid(thigh_len=[180, 200, 220], shank_len=[250, 280])`` gives six designs."""
        names = list(axes)
        values = [list(axes[n]) for n in names]
        out = []
        for combo in itertools.product(*values):
            d = self.set(dict(zip(names, combo, strict=True)))
            out.append(
                d.named("_".join([self.label or self.name] + [f"{n}{v:g}" for n, v in zip(names, combo, strict=True)]))
            )
        return out

    # -- what the design is ----------------------------------------------------------------------------------------
    @cached_property
    def robot(self) -> Robot:
        """The resolved robot: every length evaluated, templates expanded, shapes and masses worked out.

        Raises:
            SpecError: The spec has an error, or a value of this design names a parameter, motor or joint that the
                robot does not have.
        """
        robot = resolve(
            self.spec,
            overrides=self.overrides,
            motor_overrides=self.motor_overrides,
            joints=self.joint_overrides,
            preset=self.preset,
            options=self.options,
        )
        known = {p.name for p in robot.params} | set(self.spec.get("params") or {})
        for kind, given, names in (
            ("parameter", self.overrides, known),
            ("motor", self.motor_overrides, set(robot.motors)),
            ("joint", self.joint_overrides, {j.name for j in robot.joints()}),
        ):
            unknown = sorted(set(given) - names)
            if unknown:
                raise SpecError(f"{self.name}: unknown {kind} {', '.join(unknown)} (known: {', '.join(sorted(names))})")
        return robot

    @property
    def name(self) -> str:
        """The robot's name in the spec."""
        return str(self.spec.get("name", "robot"))

    @property
    def parameters(self) -> list[Param]:
        """The parameters with value, range, unit and description. ``independent`` ones can be varied."""
        return list(self.robot.params)

    @property
    def params(self) -> dict[str, float]:
        """Parameter name to value at this design."""
        return {p.name: float(p.value) for p in self.robot.params}

    @property
    def presets(self) -> list[str]:
        """Names of the spec's presets."""
        return list(self.spec.get("presets") or {})

    @property
    def joint_names(self) -> list[str]:
        """Names of the joints that move, in the order of the model's degrees of freedom."""
        return [j.name for j in self.robot.joints() if j.locked is None]

    @cached_property
    def info(self) -> dict:
        """Numbers of the built model: ``ndof``, ``mass`` (kg), ``base_height`` (m) and more."""
        return dict(self.build(scene=False).info)

    def __repr__(self) -> str:
        changed = len(self.overrides) + sum(len(v) for v in self.motor_overrides.values()) + len(self.joint_overrides)
        bits = [f"{changed} values changed"] if changed else []
        if self.preset:
            bits.append(f"preset {self.preset}")
        return f"Design({self.label or self.name}{': ' + ', '.join(bits) if bits else ''})"

    # -- what is made from it --------------------------------------------------------------------------------------
    def build(
        self,
        *,
        scene: bool = True,
        floating: bool | None = None,
        terrain: Mapping | None = None,
        skin: bool = False,
        skin_dir: str | Path | None = None,
    ):
        """Compile the MuJoCo model. Returns a ``robot_bones.mjcf.Build`` with ``model`` (``mujoco.MjModel``),
        ``xml()``, ``home_qpos()``, ``base_height`` and ``info``.

        ``scene`` adds the floor, light and camera. ``terrain`` is ``{"type": ..., "difficulty": 0..1, "seed": n}``.
        ``skin`` adds the vendor's appearance meshes if the robot has a skin pack; their files go to ``skin_dir``.
        """
        from .mjcf import build

        skin_data = None
        if skin:
            from . import skins

            if skins.has_skin(self.name):
                skin_data = skins.skin_for_mjcf(self.name, Path(skin_dir or "."))
        return build(
            self.robot, scene=scene, floating=floating, terrain=dict(terrain) if terrain else None, skin=skin_data
        )

    def model(self, **options: Any):
        """The compiled ``mujoco.MjModel`` (see ``build`` for the options)."""
        return self.build(**options).model

    def mjcf(self, **options: Any) -> str:
        """The model as MJCF text (see ``build`` for the options)."""
        return self.build(**options).xml()

    def urdf(self) -> str:
        """The robot as URDF text, with primitive shapes."""
        from .urdf import to_urdf

        return to_urdf(self.build(scene=False))

    def actuators(self) -> dict:
        """Gains, limits, armature and home angle of every joint, as written next to a URDF."""
        from .urdf import actuator_table

        return actuator_table(self.build())

    def keypoints(self) -> dict[str, list[float]]:
        """The key points in the base link's frame at the home pose, in mm: per motor ``<joint>_mount`` (centre of
        the mounting face, the motor's origin), ``<joint>_out`` (centre of the output flange's outer face) and
        ``<joint>_back`` (centre of the back), and ``<link>_foot`` per foot. The Fusion design has the same points."""
        from .fusion.plan import _pose, expected_keypoints

        return expected_keypoints(self.robot, _pose(self.robot))

    def save(
        self,
        folder: str | Path,
        stem: str | None = None,
        *,
        urdf: bool = True,
        isaaclab: bool = False,
        skin: bool = False,
    ) -> dict[str, Path]:
        """Write ``<stem>.xml`` (MJCF) and, with ``urdf``, ``<stem>.urdf`` and ``<stem>.actuators.json`` into
        ``folder``. ``isaaclab`` adds ``<stem>_isaaclab.py``, an Isaac Lab ``ArticulationCfg`` for the URDF.
        Returns the paths by kind."""
        import json

        from .urdf import actuator_table, to_urdf

        out = Path(folder)
        out.mkdir(parents=True, exist_ok=True)
        stem = stem or self.label or self.name
        b = self.build(skin=skin, skin_dir=out)
        paths = {"mjcf": out / f"{stem}.xml"}
        paths["mjcf"].write_text(b.xml(), encoding="utf-8")
        if urdf or isaaclab:
            bare = self.build(scene=False)
            paths["urdf"] = out / f"{stem}.urdf"
            paths["urdf"].write_text(to_urdf(bare), encoding="utf-8")
            paths["actuators"] = out / f"{stem}.actuators.json"
            paths["actuators"].write_text(json.dumps(actuator_table(b), indent=1), encoding="utf-8")
            if isaaclab:
                from .isaaclab import describe, module_text

                paths["isaaclab"] = out / f"{stem}_isaaclab.py"
                paths["isaaclab"].write_text(module_text([describe(bare, stem)], self.name), encoding="utf-8")
        return paths

    def to_fusion(
        self,
        folder: str | Path,
        *,
        variants: Mapping[str, Mapping[str, float]] | Sequence[Design] | None = None,
        link_style: str | None = None,
        presets: bool = True,
    ) -> dict:
        """Write the folders Fusion runs as scripts (see ``bones to-fusion``) for this design.

        ``variants`` become rows of the Configurations table: a mapping from a row name to parameter values, or a
        list of designs of this robot (their parameter values are used). Returns the two folders and the part list.
        """
        from .fusion import write_fusion_scripts

        rows: dict | None = None
        if variants is not None:
            if isinstance(variants, Mapping):
                rows = {str(k): dict(v) for k, v in variants.items()}
            else:
                rows = {(d.label or f"variant_{i + 1:03d}"): dict(d.overrides) for i, d in enumerate(variants)}
        return write_fusion_scripts(
            self.to_spec(joints=True),
            folder,
            overrides=None,
            link_style=link_style,
            variants=rows,
            presets=presets,
            options=self.options or None,
        )

    def to_spec(self, *, joints: bool = True) -> dict:
        """A spec with this design's values written in: parameter values, motor values and, with ``joints``, the
        joint settings (of the preset too) under the spec's ``joints`` key. Loading it gives this design again."""
        spec = copy.deepcopy(self.spec)
        params = spec.setdefault("params", {}) if self.overrides else (spec.get("params") or {})
        preset_params = ((spec.get("presets") or {}).get(self.preset) or {}).get("params") or {} if self.preset else {}
        for k, v in {**preset_params, **self.overrides}.items():
            entry = params.get(k)
            if isinstance(entry, dict):
                entry.pop("expr", None)
                entry["value"] = float(v)
            else:
                params[k] = {"value": float(v)}
        for alias, vals in self.motor_overrides.items():
            entry = spec.setdefault("motors", {}).get(alias)
            if entry is None:
                entry = spec["motors"][alias] = {"file": alias}
            if vals.get("file"):  # another motor of the library: the tweaks written for the old one go
                entry = spec["motors"][alias] = {
                    "file": vals["file"],
                    **{k: entry[k] for k in ("adapter",) if k in entry},
                }
            for k, v in vals.items():
                if k == "file":
                    continue
                if k in ADAPTER_KEYS:
                    entry.setdefault("adapter", {})[k[0]] = float(v)
                else:
                    entry.setdefault("geometry" if k in GEOM_KEYS else "properties", {})[k] = float(v)
        if joints:
            merged = {j: _joint_entry(v) for j, v in (spec.get("joints") or {}).items()}
            layers = [((spec.get("presets") or {}).get(self.preset) or {}).get("joints") or {}] if self.preset else []
            for layer in layers + [self.joint_overrides]:
                for j, v in layer.items():
                    merged[j] = {**merged.get(j, {}), **_joint_entry(v)}
            if merged:
                spec["joints"] = merged
        if self.options:
            spec.setdefault("options", {}).update(self.options)
        return spec

    def to_yaml(self) -> str:
        """``to_spec`` as the text of a spec file."""
        import yaml

        return yaml.safe_dump(self.to_spec(), sort_keys=False, allow_unicode=True, default_flow_style=None, width=110)

    def save_spec(self, path: str | Path, name: str | None = None) -> Path:
        """Write this design as a spec file. With ``name`` the robot in the file gets that name. A file in a robots
        folder (see ``BONES_HOME``) is then listed by ``bones list`` and by the web viewer."""
        import yaml

        spec = self.to_spec()
        path = Path(path)
        spec["name"] = name or (path.stem if path.suffix else self.name)
        if path.suffix == "":
            path = path / f"{spec['name']}.yaml"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            yaml.safe_dump(spec, sort_keys=False, allow_unicode=True, default_flow_style=None, width=110),
            encoding="utf-8",
        )
        return path

    def view(self, *, host: str = "127.0.0.1", port: int = 8765, open_browser: bool = True) -> None:
        """Show this design in the web viewer. The call serves until it is interrupted (Ctrl+C)."""
        from .server import serve

        spec = self.to_spec()
        spec["name"] = self.label or self.name
        register_spec(spec)
        serve(host, port, open_browser=open_browser, robot=spec["name"])


def write_designs(
    designs: Sequence[Design],
    folder: str | Path,
    *,
    urdf: bool = True,
    stand_seconds: float = 2.0,
    progress: Callable[[int, int], None] | None = None,
) -> dict:
    """Write a batch of designs as files a learning pipeline can read.

    Per design ``<index>_<label>.xml`` (MJCF) and, with ``urdf``, the URDF and its actuator table; ``params.csv``
    with one row per design (the parameter values that differ between the designs, mass, base height, degrees of
    freedom and a standing test); ``dataset.json`` describing the columns; with ``urdf`` also
    ``isaaclab_assets.py``. A design that cannot be built is skipped and listed under ``failed`` in the result.
    ``stand_seconds=0`` leaves the standing test out.
    """
    from .dataset import write_batch

    return write_batch(list(designs), Path(folder), urdf=urdf, stand_seconds=stand_seconds, progress=progress)
