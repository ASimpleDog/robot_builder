"""The way back from Fusion: read the file the export script wrote and resolve the same robot on the MuJoCo side.

Only values come back: spec parameters, motor dimensions and joint angles. Shapes somebody modelled by hand in
Fusion, and joints added or removed there, do not; the spec stays the place where the structure is defined.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

from ..motors import SIZE_KEYS as GEOM_KEYS
from ..spec import Robot, SpecError, load_spec, resolve
from .plan import expected_keypoints

TOL = 1e-6  # a Fusion value this close to the spec's (mm or deg) counts as unchanged


@dataclass
class FusionRow:
    """One configuration row of a Fusion design, resolved on the MuJoCo side."""

    name: str
    robot: Robot
    preset: str | None  # the spec's preset the row was resolved on top of
    overrides: dict  # spec parameter -> value
    motor_overrides: dict  # motor alias -> {dimension: value}
    joints: dict  # joint -> {"init": deg} or {"locked": deg}
    distance: float | None  # largest key-point distance Fusion vs MuJoCo, mm (None: no key points in the file)
    where: str = ""  # the key point that distance belongs to
    points: int = 0  # key points compared
    notes: list = field(default_factory=list)


def read_export(path) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict) or "rows" not in data:
        raise SpecError(f"{path}: not a file written by the Fusion export script")
    return data


def spec_of_export(export: dict, robot=None) -> dict:
    """The robot spec an export belongs to: ``robot`` if given (a name or a file), else the robot file the Fusion
    add-in built the design from, if that file is still there, else the robot of that name."""
    if robot:
        return load_spec(robot)
    source = export.get("source")
    if source and Path(source).is_file():
        return load_spec(source)
    if not export.get("robot"):
        raise SpecError("the export does not name its robot")
    return load_spec(export["robot"])


def from_fusion(
    spec: dict, export: dict, row: str | None = None, *, preset: str | None = "auto", options: dict | None = None
) -> FusionRow:
    """Resolve ``spec`` with the values of one row of a Fusion export (default: the row that was active).

    A row named like one of the spec's presets is resolved on top of that preset, so the joints the preset locks stay
    locked. Pass ``preset=None`` to start from the plain spec, or a preset's name to choose one.
    """
    name = row or export.get("active") or next(iter(export["rows"]))
    if name not in export["rows"]:
        raise SpecError(f"the export has no row '{name}' (rows: {', '.join(export['rows'])})")
    if export.get("robot") and spec.get("name") and export["robot"] != spec["name"]:
        raise SpecError(f"the export is of robot '{export['robot']}', the spec is '{spec['name']}'")
    data = export["rows"][name]
    fusion = dict(data.get("parameters") or {})
    if preset == "auto":
        preset = name if name in (spec.get("presets") or {}) else None
    base = resolve(spec, options=options, preset=preset)
    notes, known = [], set()

    motor_over: dict = {}
    for alias, m in base.motors.items():
        known.add(f"{alias}_r_env")
        for k in GEOM_KEYS:
            n = f"{alias}_{k}"
            known.add(n)
            if n in fusion and abs(fusion[n] - m.geometry[k]) > TOL:
                motor_over.setdefault(alias, {})[k] = float(fusion[n])

    over, derived = {}, []
    for p in base.params:
        known.add(p.name)
        if p.name not in fusion:
            notes.append(f"parameter {p.name} is not in the Fusion design; the spec's value is used")
        elif p.independent:
            if abs(fusion[p.name] - p.value) > TOL:
                over[p.name] = float(fusion[p.name])
        else:
            derived.append(p.name)

    joints = {}
    for j in base.joints():
        n = f"q_{j.name}"
        known.add(n)
        if n not in fusion:
            notes.append(f"joint angle {n} is not in the Fusion design; the spec's value is used")
            continue
        now = float(j.locked) if j.locked is not None else float(j.init)
        if abs(fusion[n] - now) > TOL:
            joints[j.name] = {"locked" if j.locked is not None else "init": float(fusion[n])}

    robot = resolve(spec, overrides=over, motor_overrides=motor_over, joints=joints, options=options, preset=preset)
    # A derived parameter follows its formula on both sides. If somebody typed a number over the formula in Fusion,
    # that number is carried back as an override, and the note says so.
    pinned = {}
    values = {p.name: p.value for p in robot.params}
    for n in derived:
        if abs(fusion[n] - values[n]) > 1e-4:
            pinned[n] = float(fusion[n])
            notes.append(
                f"{n} is {fusion[n]:g} in Fusion but its formula gives {values[n]:g}; the Fusion value is used"
            )
    if pinned:
        over.update(pinned)
        robot = resolve(spec, overrides=over, motor_overrides=motor_over, joints=joints, options=options, preset=preset)
    extra = sorted(n for n in fusion if n not in known)
    if extra:
        notes.append("parameters only in Fusion, not carried back: " + ", ".join(extra))

    distance, where, count = None, "", 0
    points = data.get("keypoints") or {}
    if points:
        pose = {f"q_{j.name}": float(j.locked) if j.locked is not None else float(j.init) for j in robot.joints()}
        expect = expected_keypoints(robot, pose)
        distance = 0.0
        for n, want in expect.items():
            if n not in points:
                notes.append(f"key point {n} is not in the Fusion design")
                continue
            count += 1
            d = math.dist(points[n], want)
            if d > distance:
                distance, where = d, n
    return FusionRow(
        name=name,
        robot=robot,
        preset=preset,
        overrides=over,
        motor_overrides=motor_over,
        joints=joints,
        distance=distance,
        where=where,
        points=count,
        notes=notes,
    )


def rows_from_fusion(spec: dict, export: dict, *, options: dict | None = None) -> list[FusionRow]:
    """Every row of the export, in the file's order."""
    return [from_fusion(spec, export, name, options=options) for name in export["rows"]]
