"""Write a view-only copy of the editor: the web files plus baked scenes, so it can be hosted
as plain files (no Python behind it). Joint sliders, presets, skins, terrain, the lineup and the
in-browser physics work (each robot's MJCF is baked next to its scene); changing dimensions needs the
local server."""

from __future__ import annotations

import json
import shutil
from pathlib import Path

from . import skins, variations
from .server import WEB_DIR, design_map, export_text, make_scene, motors_payload, robots_index
from .spec import load_spec
from .terrain import TYPES, terrain_payload

VARIANT_ROBOTS = ("asimpledog", "go2", "spot", "g1")
DESIGN_MAP_ROBOTS = ("asimpledog",)


def _delta(base: dict, sc: dict) -> dict:
    """Return what differs from ``base``.

    Lists of the same length keep only the changed items (``at``); the rest is stored whole (``all``).
    """
    d = {}
    for k, v in sc.items():
        b = base.get(k)
        if v == b:
            continue
        if isinstance(v, list) and isinstance(b, list) and len(v) == len(b):
            d[k] = {"at": {str(i): x for i, x in enumerate(v) if x != b[i]}}
        else:
            d[k] = {"all": v}
    return d


PAGES = {"index.html": "app.js", "motors.html": "motors.js"}  # each page of the viewer and its script


def _static_page(html: str, script: str, home: dict | None = None, docs: dict | None = None) -> str:
    """Mark a page of the viewer as the static copy. ``home`` and ``docs`` are passed on to the page (see
    ``export_static``)."""
    settings = {"base": "data/"} | ({"home": home} if home else {}) | ({"docs": docs} if docs else {})
    tag = f'<script type="module" src="{script}"></script>'
    return html.replace(tag, f"<script>window.__STATIC__ = {json.dumps(settings)};</script>\n{tag}")


def write_motor_meshes(data: Path) -> dict:
    """Copy the mesh of every motor that has one into ``data`` as ``motor_skin_<motor>.bin``, where the motor page
    of the static copy looks for it. Returns what the page reads as ``motors.json``."""
    motors = motors_payload()
    for m in motors["motors"]:
        if m["has_skin"]:
            key = m["file"] or m["name"]
            (data / f"motor_skin_{key}.bin").write_bytes(skins.read_motor_pack(key))
    return motors


def export_static(out: Path, skin_faces: int = 45000, home: dict | None = None, docs: dict | None = None) -> Path:
    """Write the view-only copy of the viewer into ``out``.

    ``home`` gives the address of a homepage for each language, ``{"en": ..., "zh": ...}``. The name in the top
    bar of the copy then links to it. ``docs`` gives the folder of the documentation for each language in the same
    way, and the motor page then links to it. The project site uses both (tools/build_site.py).
    """
    out = Path(out)
    data = out / "data"
    data.mkdir(parents=True, exist_ok=True)
    for f in WEB_DIR.rglob("*"):
        if f.is_file():
            dst = out / f.relative_to(WEB_DIR)
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(f, dst)

    def dump(name, obj):
        return (data / name).write_text(json.dumps(obj, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")

    # "variants" and "designmap" tell the page which robots have a prebuilt batch, so it does not ask for a file
    # that is not there
    index = [
        {**r, "variants": r["name"] in VARIANT_ROBOTS, "designmap": r["name"] in DESIGN_MAP_ROBOTS}
        for r in robots_index(drafts=False)
        if "error" not in r
    ]
    dump("robots.json", {"robots": index})

    def bake(n, preset, fname):
        dump(f"{fname}.json", make_scene({"name": n, "preset": preset}))

    for r in index:
        n = r["name"]
        bake(n, None, f"scene_{n}")
        (data / f"sim_{n}.xml").write_text(export_text({"name": n, "format": "mjcf"})[0], encoding="utf-8")
        for p in load_spec(n).get("presets") or {}:
            bake(n, p, f"preset_{n}_{p}")
            (data / f"sim_{n}_{p}.xml").write_text(
                export_text({"name": n, "format": "mjcf", "preset": p})[0], encoding="utf-8"
            )
        if r["has_skin"]:
            (data / f"skin_{n}.bin").write_bytes(skins.repack(n, skin_faces))
        if n in VARIANT_ROBOTS:
            vs, xmls = [], []
            for ov in variations.sample(n, 12, seed=1, spread=0.25):
                try:
                    vs.append({"overrides": ov, "scene": make_scene({"name": n, "overrides": ov})})
                    xmls.append(export_text({"name": n, "format": "mjcf", "overrides": ov})[0])
                except Exception:
                    pass
            dump(f"variants_{n}.json", {"variants": vs})
            if vs and sum(1 for st in vs[0]["scene"]["sites"] if st["kind"] == "foot") == 4:
                dump(
                    f"varsim_{n}.json", xmls
                )  # one MJCF per variant, for the same-field trot in the browser (quadrupeds only)
        if n in DESIGN_MAP_ROBOTS:  # the default design map: scenes and MJCF lines as differences from the first cell
            m = design_map({"name": n})
            if all("scene" in c for c in m["cells"]):
                base = m["cells"][0]["scene"]
                dump(
                    f"designmap_{n}.json",
                    {
                        **m,
                        "base": base,
                        "cells": [{"overrides": c["overrides"], "d": _delta(base, c["scene"])} for c in m["cells"]],
                    },
                )
                lines = [c["xml"].split("\n") for c in design_map({"name": n}, xml=True)["cells"]]
                dump(
                    f"dmsim_{n}.json",
                    {
                        "base": lines[0],
                        "cells": [_delta({"l": lines[0]}, {"l": ls}).get("l", {"at": {}}) for ls in lines],
                    },
                )
    dump("motors.json", write_motor_meshes(data))
    for t in TYPES[1:] + ["curriculum"]:
        dump(f"terrain_{t}.json", terrain_payload({"type": t}))
    for page, script in PAGES.items():
        html = (out / page).read_text(encoding="utf-8")
        (out / page).write_text(_static_page(html, script, home, docs), encoding="utf-8")
    return out
