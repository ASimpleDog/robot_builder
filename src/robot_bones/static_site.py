"""Write a copy of the editor that is hosted as plain files, with no server behind it: the web files plus baked
scenes. Joint sliders, presets, skins, terrain, the lineup and the in-browser physics work from the baked files
(each robot's MJCF is baked next to its scene).

Changing a dimension or a motor needs the generator. Given a Pyodide runtime (``python=``), the copy carries this
package and runs it in the page; without one the copy is view-only and dimensions change in the local server."""

from __future__ import annotations

import json
import shutil
import zipfile
from pathlib import Path

from . import skins, variations
from .server import WEB_DIR, design_map, export_text, make_scene, motors_payload, robots_index
from .spec import LIBRARY_DIR, PACKAGE_DIR, load_spec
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


def _static_page(html: str, script: str, home: dict | None = None, docs: dict | None = None, py: str = "") -> str:
    """Mark a page of the viewer as the static copy. ``home`` and ``docs`` are passed on to the page (see
    ``export_static``); ``py`` is the folder with the Python runtime, if the copy has one."""
    settings = {"base": "data/"} | ({"home": home} if home else {}) | ({"docs": docs} if docs else {})
    settings |= {"py": py} if py else {}
    tag = f'<script type="module" src="{script}"></script>'
    return html.replace(tag, f"<script>window.__STATIC__ = {json.dumps(settings)};</script>\n{tag}")


PY_RUNTIME = ("pyodide.mjs", "pyodide.asm.mjs", "pyodide.asm.wasm", "python_stdlib.zip", "pyodide-lock.json")
PY_PACKAGES = ("numpy", "pyyaml", "ruamel.yaml")  # what the generator imports; web/py.js loads them by these names


def write_package_zip(path: Path) -> Path:
    """The part of this package that builds a robot, as one zip for the page's Python: the modules, the robot and
    motor files, and an empty file for each skin so that a scene still says the robot has one. The page fetches the
    skins themselves from the baked data."""
    files = {f"robot_bones/{f.name}": f.read_bytes() for f in sorted(PACKAGE_DIR.glob("*.py"))}
    for kind in ("robots", "motors", "phones"):
        for f in sorted((LIBRARY_DIR / kind).rglob("*")):
            if f.is_file():
                files[f"robot_bones/library/{kind}/{f.relative_to(LIBRARY_DIR / kind).as_posix()}"] = f.read_bytes()
    for f in sorted((LIBRARY_DIR / "skins").glob("*.rgsk")):
        files[f"robot_bones/library/skins/{f.name}"] = b""
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():  # a fixed date: the same sources give the same file
            z.writestr(zipfile.ZipInfo(name, date_time=(2026, 1, 1, 0, 0, 0)), data, zipfile.ZIP_DEFLATED)
    return path


def write_python(out: Path, runtime: Path) -> None:
    """Copy a Pyodide runtime into ``out`` and put this package next to it. ``runtime`` holds the files of
    ``PY_RUNTIME`` and the wheels that its ``pyodide-lock.json`` lists for ``PY_PACKAGES``."""
    runtime = Path(runtime)
    lock = json.loads((runtime / "pyodide-lock.json").read_text(encoding="utf-8"))
    wheels = [lock["packages"][k.replace(".", "-")]["file_name"] for k in PY_PACKAGES]
    missing = [f for f in (*PY_RUNTIME, *wheels) if not (runtime / f).is_file()]
    if missing:
        raise FileNotFoundError(f"{runtime} lacks {', '.join(missing)}")
    out.mkdir(parents=True, exist_ok=True)
    for f in (*PY_RUNTIME, *wheels):
        shutil.copyfile(runtime / f, out / f)
    write_package_zip(out / "robot_bones.zip")


def write_motor_meshes(data: Path) -> dict:
    """Copy the mesh of every motor that has one into ``data`` as ``motor_skin_<motor>.bin``, where the motor page
    of the static copy looks for it. Returns what the page reads as ``motors.json``."""
    motors = motors_payload()
    for m in motors["motors"]:
        if m["has_skin"]:
            key = m["file"] or m["name"]
            (data / f"motor_skin_{key}.bin").write_bytes(skins.read_motor_pack(key))
    return motors


def export_static(
    out: Path,
    skin_faces: int = 45000,
    home: dict | None = None,
    docs: dict | None = None,
    python: Path | None = None,
) -> Path:
    """Write the static copy of the viewer into ``out``.

    ``home`` gives the address of a homepage for each language, ``{"en": ..., "zh": ...}``. The name in the top
    bar of the copy then links to it. ``docs`` gives the folder of the documentation for each language in the same
    way, and the motor page then links to it. ``python`` is a folder with a Pyodide runtime (see
    ``write_python``): the copy then changes dimensions and motors in the page. The project site uses all three
    (tools/build_site.py).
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
        (out / page).write_text(_static_page(html, script, home, docs, "py/" if python else ""), encoding="utf-8")
    if python:
        write_python(out / "py", python)
    return out
