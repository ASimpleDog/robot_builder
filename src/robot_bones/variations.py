"""Sample parameter variations of a robot and write edited parameters back to YAML."""

from __future__ import annotations

import io
from pathlib import Path

import numpy as np
from ruamel.yaml import YAML

from .motors import ADAPTER_KEYS, GEOM_KEYS, PROP_DEFAULTS
from .spec import SpecError, library_dirs, load_spec, registered_spec, resolve, spec_path


def _span(p, spread: float) -> tuple[float, float]:
    """Range of one parameter: +-spread of its current value, inside its [min, max]."""
    span = abs(p.value) * spread if p.value != 0 else 0.15 * ((p.max or 1) - (p.min or -1))
    lo, hi = p.value - span, p.value + span
    if p.min is not None:
        lo = max(lo, p.min)
    if p.max is not None:
        hi = min(hi, p.max)
    if hi < lo:
        lo, hi = hi, lo
    return lo, hi


def sample(
    name,
    n: int,
    seed: int = 0,
    spread: float = 0.3,
    base: dict | None = None,
    only: list | None = None,
    *,
    motor_overrides: dict | None = None,
    preset: str | None = None,
    options: dict | None = None,
) -> list[dict]:
    """Return ``n`` override dicts: every independent length and angle parameter is drawn uniformly within
    +-spread of its current value, clipped to its [min, max]. ``name`` is a robot's name or a spec dictionary."""
    spec = load_spec(name) if isinstance(name, (str, Path)) else name
    robot = resolve(spec, overrides=base, motor_overrides=motor_overrides, preset=preset, options=options)
    free = [p.name for p in robot.params if p.independent and p.unit in ("mm", "deg")]
    unknown = sorted(set(only or ()) - set(free))
    if unknown:
        raise SpecError(
            f"{robot.name}: {', '.join(unknown)} cannot be varied; the independent lengths and angles are "
            f"{', '.join(free)}"
        )
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        ov = dict(base or {})
        for p in robot.params:
            if not p.independent or p.unit not in ("mm", "deg") or (only and p.name not in only):
                continue
            ov[p.name] = round(float(rng.uniform(*_span(p, spread))), 2)
        out.append(ov)
    return out


def grid(
    name: str,
    px: str | None = None,
    py: str | None = None,
    nx: int = 7,
    ny: int = 7,
    spread: float = 0.3,
    base: dict | None = None,
    preset: str | None = None,
) -> dict:
    """A design map: two parameters stepped over a grid, everything else as it is.

    Returns the two axes (``values`` ascending, ``at`` = the index holding the current value: the nearest step is moved
    onto it, so one cell of the map is the current design), the parameters an axis can be (``choices``) and one override
    dict per cell, row by row (``cells[j * nx + i]`` has x value i and y value j). The default axes are
    ``meta.design_axes`` of the spec, else the two longest vertical offsets.
    """
    spec = load_spec(name)
    robot = resolve(spec, overrides=base, preset=preset or None)
    cand = {p.name: p for p in robot.params if p.independent and p.unit in ("mm", "deg")}
    if len(cand) < 2:
        raise ValueError(f"{name} has fewer than two independent size parameters")
    dflt = [a for a in ((spec.get("meta") or {}).get("design_axes") or []) if a in cand][:2]
    if len(dflt) < 2:  # imported robots: the two longest vertical offsets are the thigh and the shank
        order = list(cand)
        best = sorted(cand.values(), key=lambda p: (p.unit != "mm", not p.name.endswith("_z"), -abs(p.value)))
        dflt = sorted((p.name for p in best[:2]), key=order.index)
    px, py = px or dflt[0], py or dflt[1]
    for a in (px, py):
        if a not in cand:
            raise ValueError(f"{a} is not an independent size parameter of {name}")
    if px == py:
        raise ValueError("the two axes of a design map must be different parameters")

    def axis(p, n):
        n = max(2, min(int(n), 11))
        vals = [round(float(v), 1) for v in np.linspace(*_span(p, spread), n)]
        at = int(np.argmin([abs(v - p.value) for v in vals]))
        vals[at] = float(p.value)
        return {"name": p.name, "desc": p.desc, "unit": p.unit, "values": vals, "at": at}

    x, y = axis(cand[px], nx), axis(cand[py], ny)
    cells = [{**(base or {}), px: xv, py: yv} for yv in y["values"] for xv in x["values"]]
    return {
        "x": x,
        "y": y,
        "choices": [{"name": p.name, "desc": p.desc, "unit": p.unit} for p in cand.values()],
        "cells": cells,
    }


def _apply(doc, overrides: dict, motors: dict):
    ext = bool(doc.get("extends"))
    if ext and overrides and doc.get("params") is None:
        doc["params"] = {}
    params = doc["params"] if doc.get("params") is not None else {}
    for k, v in overrides.items():
        if k not in params:
            if ext:
                params[k] = {"value": float(v)}  # laid over the parent spec's entry of the same name
            continue
        if isinstance(params[k], dict):
            if "expr" in params[k]:
                continue
            params[k]["value"] = float(v)
        else:
            params[k] = float(v)
    if motors:
        if doc.get("motors") is None:
            doc["motors"] = {}
        for alias, vals in motors.items():
            if not vals:
                continue
            entry = doc["motors"].get(alias)
            if entry is None:
                entry = {"file": alias}
                doc["motors"][alias] = entry
            if vals.get("file"):  # another motor of the library: the tweaks written for the old one go
                for k in [k for k in entry if k != "adapter"]:
                    del entry[k]
                entry["file"] = str(vals["file"])
            for k, v in vals.items():
                sect = "geometry" if k in GEOM_KEYS else ("properties" if k in PROP_DEFAULTS else None)
                if k in ADAPTER_KEYS:
                    sect, k = "adapter", k[0]
                if sect is None:
                    continue
                if entry.get(sect) is None:
                    entry[sect] = {}
                entry[sect][k] = float(v)
    return doc


def spec_text(name: str) -> str:
    """The text of a robot's spec file. A spec registered in code is written out as YAML."""
    made = registered_spec(name)
    if made is not None:
        import yaml

        return yaml.safe_dump(made, sort_keys=False, allow_unicode=True, default_flow_style=None, width=110)
    source = spec_path(name)
    if source is None:
        raise SpecError(f"no robot named '{name}'")
    return source.read_text(encoding="utf-8")


def spec_with_overrides_text(name: str, overrides: dict, motors: dict, rename: dict | None = None) -> str:
    """The robot file of ``name`` with the edited values written in, comments and layout kept. ``rename`` gives the
    file a ``name`` and a ``label`` of its own, for a design that started from this robot."""
    y = YAML()
    y.preserve_quotes = True
    y.width = 200
    doc = y.load(spec_text(name))
    _apply(doc, overrides, motors)
    if rename:
        label = str(rename.get("label") or rename.get("name") or name)
        doc["name"] = file_name(str(rename.get("name") or label)) or f"my_{name}"
        doc["label"] = label
        if (doc.get("zh") or {}).get("label"):
            doc["zh"]["label"] = label
    buf = io.StringIO()
    y.dump(doc, buf)
    return buf.getvalue()


def file_name(text: str) -> str:
    """``text`` as the name of a robot file: lower-case letters, digits and ``_``."""
    out = "".join(c if c.isascii() and c.isalnum() else "_" for c in text.strip().lower())
    return "_".join(p for p in out.split("_") if p)


def save_overrides(name: str, overrides: dict, motors: dict, save_as: str | None = None) -> str:
    """Write edited values into the spec file of ``name`` (or a copy named ``save_as``), keeping comments and
    layout. A copy goes to the first robots folder (see ``library_dirs``). Returns the path written."""
    text = spec_with_overrides_text(name, overrides, motors)
    target = save_as or name
    target = "".join(c for c in target if c.isalnum() or c in "_-") or name
    path = (spec_path(name) if target == name else None) or library_dirs("robots")[0] / f"{target}.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    if save_as and target != name:
        y = YAML()
        doc = y.load(text)
        doc["name"] = target
        if doc.get("label"):
            doc["label"] = f"{doc['label']} ({target})"
        if (doc.get("zh") or {}).get("label"):
            doc["zh"]["label"] = f"{doc['zh']['label']}（{target}）"
        buf = io.StringIO()
        y.dump(doc, buf)
        text = buf.getvalue()
    resolve(load_spec_text(text))  # refuse to write a spec that no longer builds
    path.write_text(text, encoding="utf-8")
    return f"{path.parent.name}/{path.name}"


def load_spec_text(text: str) -> dict:
    from .motors import read_yaml
    from .spec import with_parent

    d = with_parent(read_yaml(text))
    d.setdefault("name", "robot")
    return d
