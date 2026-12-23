"""Write a batch of parameter variations of one robot as files a learning pipeline can read.

    python -m robot_bones dataset asimpledog -n 64 --spread 0.25 --seed 0 -o build/dataset/asimpledog

gives one MJCF (and URDF plus actuator table) per variant, ``params.csv`` with the sampled parameters and a
short standing test of each variant, ``dataset.json`` describing the columns and ``isaaclab_assets.py`` with
an Isaac Lab ``ArticulationCfg`` per URDF. Variant 000 is the spec as written.
"""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from . import __version__
from .isaaclab import describe, module_text
from .urdf import actuator_table, to_urdf


def stand_test(model, seconds: float = 2.0) -> dict:
    """Hold the home pose with the position servos for ``seconds`` and report how well the robot stays there."""
    d = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, d, 0)
    mujoco.mj_forward(model, d)
    free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    z0 = float(d.qpos[model.jnt_qposadr[free[0]] + 2]) if free else 0.0
    peak = 0.0
    lim = (
        np.where(model.actuator_forcelimited, np.abs(model.actuator_forcerange[:, 1]), np.inf)
        if model.nu
        else np.zeros(0)
    )
    for i in range(int(seconds / model.opt.timestep)):
        mujoco.mj_step(model, d)
        if model.nu and i * model.opt.timestep > 0.3:  # skip the first contact transient
            peak = max(peak, float(np.max(np.abs(d.actuator_force) / lim)))
    out = {"torque_frac": round(peak, 4)}
    if free:
        a = model.jnt_qposadr[free[0]]
        q = d.qpos[a + 3 : a + 7]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q[1] ** 2 + q[2] ** 2)))))
        drop = z0 - float(d.qpos[a + 2])
        out.update(
            tilt_deg=round(tilt, 3),
            drop_mm=round(1000 * drop, 2),
            ok=bool(tilt < 5 and abs(drop) < 0.1 * z0 and peak < 1.0),
        )
    else:
        out.update(tilt_deg=0.0, drop_mm=0.0, ok=bool(peak < 1.0))
    return out


def write_batch(
    designs: list,
    out: Path,
    *,
    urdf: bool = True,
    stand_seconds: float = 2.0,
    progress=None,
    stems: list | None = None,
    extra: dict | None = None,
) -> dict:
    """Write one MJCF (and URDF plus actuator table) per design, ``params.csv``, ``dataset.json`` and, with
    ``urdf``, ``isaaclab_assets.py``. See ``robot_bones.write_designs``."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if not designs:
        raise ValueError("no designs to write")
    name = designs[0].name
    built = []  # (index, stem, design, robot, Build)
    failed = []
    width = max(3, len(str(len(designs) - 1)))
    for i, d in enumerate(designs):
        stem = stems[i] if stems else f"{i:0{width}d}_{_safe(d.label or d.name)}"
        try:
            built.append((i, stem, d, d.robot, d.build()))
        except Exception as e:  # a sampled geometry can be infeasible; keep going and say so
            failed.append({"index": i, "label": d.label or d.name, "error": f"{type(e).__name__}: {e}"})
        if progress:
            progress(i, len(designs))
    # the columns: every independent parameter whose value is not the same in all designs
    values = [{p.name: p.value for p in r.params if p.independent} for _, _, _, r, _ in built]
    cols = [
        n
        for n in (values[0] if values else {})
        if all(n in v for v in values) and len({round(float(v[n]), 9) for v in values}) > 1
    ]
    rows, entries = [], []
    for (i, stem, d, _robot, b), vals in zip(built, values, strict=True):
        (out / f"{stem}.xml").write_text(b.xml(), encoding="utf-8")
        if urdf:
            bare = d.build(scene=False)
            (out / f"{stem}.urdf").write_text(to_urdf(bare), encoding="utf-8")
            (out / f"{stem}.actuators.json").write_text(json.dumps(actuator_table(b), indent=1), encoding="utf-8")
            entries.append(describe(bare, stem, {c: vals[c] for c in cols}))
        row = {
            "index": i,
            "label": d.label or d.name,
            "file": f"{stem}.xml",
            **{c: round(float(vals[c]), 4) for c in cols},
            "mass_kg": round(b.info["mass"], 4),
            "base_height_m": round(b.base_height, 5),
            "ndof": b.info["ndof"],
        }
        if stand_seconds > 0:
            st = stand_test(b.model, stand_seconds)
            row.update(
                stand_ok=int(st["ok"]),
                stand_tilt_deg=st["tilt_deg"],
                stand_drop_mm=st["drop_mm"],
                stand_torque_frac=st["torque_frac"],
            )
        rows.append(row)
    if entries:
        (out / "isaaclab_assets.py").write_text(module_text(entries, name), encoding="utf-8")
    with open(out / "params.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["index"])
        w.writeheader()
        w.writerows(rows)
    nominal = built[0][3] if built else None
    units = {
        p.name: {"unit": p.unit, "desc": p.desc, "first": p.value, "min": p.min, "max": p.max}
        for p in (nominal.params if nominal else [])
        if p.name in cols
    }
    columns = {
        "label": "the design's label",
        "mass_kg": "total mass",
        "base_height_m": "base height in the home pose with the lowest foot on the ground",
        "ndof": "degrees of freedom of the joints",
    }
    if stand_seconds > 0:
        columns.update(
            {
                "stand_ok": f"1 if the robot holds the home pose for {stand_seconds:g} s: tilt under 5 deg, "
                "height change under 10 %, no joint at its peak torque",
                "stand_tilt_deg": "base tilt at the end of the standing test",
                "stand_drop_mm": "base height lost at the end of the standing test",
                "stand_torque_frac": "largest joint torque while standing, as a fraction of the motor's peak torque",
            }
        )
    files = {"<stem>.xml": "MJCF with floor, sensors and the home keyframe"}
    if urdf:
        files.update(
            {
                "<stem>.urdf": "URDF of the same robot (primitives only)",
                "<stem>.actuators.json": "gains, limits, armature and home pose per joint",
                "isaaclab_assets.py": "Isaac Lab ArticulationCfg per design (generated text, not run in Isaac Sim)",
            }
        )
    meta = {
        "robot": name,
        "generator": f"robot_bones {__version__}",
        "mujoco": mujoco.__version__,
        "count": len(rows),
        "failed": failed,
        "parameters": units,
        "columns": columns,
        "files": files,
        **(extra or {}),
    }
    (out / "dataset.json").write_text(json.dumps(meta, indent=1, ensure_ascii=False), encoding="utf-8")
    return meta


def _safe(text: str) -> str:
    return "".join(c if c.isalnum() or c in "_-." else "_" for c in text)


def write_dataset(
    name: str,
    out: Path,
    n: int = 32,
    spread: float = 0.25,
    seed: int = 0,
    preset: str | None = None,
    only: list | None = None,
    urdf: bool = True,
    base: dict | None = None,
    progress=None,
) -> dict:
    """The spec of ``name`` as variant 000 and ``n`` sampled variants after it (see ``Design.sample``)."""
    from .design import Design

    first = Design.load(name, params=base, preset=preset)
    designs = [first] + first.sample(n, spread=spread, seed=seed, only=only)
    stems = [f"variant_{i:03d}" for i in range(len(designs))]
    return write_batch(
        designs,
        Path(out),
        urdf=urdf,
        progress=progress,
        stems=stems,
        extra={"preset": preset, "seed": seed, "spread": spread},
    )
