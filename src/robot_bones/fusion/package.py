"""Writes what Fusion runs: the script folders (one builds a robot, one exports a design's values) and the add-in
that does both from inside Fusion."""

from __future__ import annotations

import json
import os
import re
import shutil
import sys
from pathlib import Path

from .plan import fusion_plan

HERE = Path(__file__).resolve().parent
EXPORT_SCRIPT = "robot_export"
ADDIN = "Bones"
ADDIN_ID = "c84ead6e-c3b8-4966-b9fc-563e7fd83d10"  # Fusion tells add-ins apart by this


def _manifest(description: str, **more) -> str:
    return (
        json.dumps(
            {
                "autodeskProduct": "Fusion",
                "type": "script",
                "author": "",
                "description": {"": description},
                "supportedOS": "windows|mac",
                "editEnabled": True,
                **more,
            },
            indent=4,
        )
        + "\n"
    )


def fusion_addins_dir() -> Path:
    """The folder Fusion loads add-ins from on this computer."""
    if sys.platform == "darwin":
        return Path.home() / "Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns"
    if sys.platform == "win32":
        return (
            Path(os.environ.get("APPDATA", Path.home() / "AppData/Roaming")) / "Autodesk/Autodesk Fusion 360/API/AddIns"
        )
    raise OSError("Fusion runs on macOS and Windows; give the folder for the add-in yourself")


def write_fusion_addin(out_dir=None, *, python: str | None = None, env: dict | None = None) -> Path:
    """Write the add-in folder ``Bones/`` under ``out_dir`` (default: Fusion's add-in folder) and return its path.

    The add-in builds a robot from a robot file and exports a design's parameter table. Fusion's own Python cannot
    make the part list, so the add-in calls ``python`` (default: the Python that runs this function) with ``env``
    added to its environment. The dialog's last choices in an existing ``config.json`` are kept.
    """
    from .. import __version__
    from ..shapes import LINK_STYLES

    folder = Path(out_dir) if out_dir is not None else fusion_addins_dir()
    folder = folder / ADDIN
    folder.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(HERE / "templates" / "addin.py", folder / f"{ADDIN}.py")
    shutil.copyfile(HERE / "builder.py", folder / "builder.py")
    for icons in sorted((HERE / "templates" / "addin_icons").iterdir()):
        if icons.is_dir():
            (folder / "resources" / icons.name).mkdir(parents=True, exist_ok=True)
            for png in sorted(icons.glob("*.png")):
                shutil.copyfile(png, folder / "resources" / icons.name / png.name)
    manifest = _manifest(
        "Builds a robot from its YAML file and exports the parameter table of a design.",
        type="addin",
        id=ADDIN_ID,
        version=__version__,
        runOnStartup=True,
    )
    (folder / f"{ADDIN}.manifest").write_text(manifest, encoding="utf-8")
    config = {}
    try:
        config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        pass
    config.update(
        python=python or sys.executable, env=dict(env or {}), link_styles=list(LINK_STYLES), version=__version__
    )
    (folder / "config.json").write_text(json.dumps(config, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return folder


def _script_folder(out: Path, name: str, template: str, description: str) -> Path:
    folder = out / name
    folder.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(HERE / "templates" / template, folder / f"{name}.py")
    shutil.copyfile(HERE / "builder.py", folder / "builder.py")
    (folder / f"{name}.manifest").write_text(_manifest(description), encoding="utf-8")
    return folder


def write_fusion_scripts(spec: dict, out_dir, *, plan: dict | None = None, **plan_options) -> dict:
    """Write ``<robot>_build/`` and ``robot_export/`` under ``out_dir`` and return their paths and the plan.

    Each folder holds a script, its manifest and a copy of the builder, so it runs on a computer without this
    package. ``plan_options`` go to ``robot_bones.fusion.fusion_plan`` (``link_style``, ``overrides``,
    ``motor_overrides``, ``variants``, ...).
    """
    out = Path(out_dir)
    plan = plan or fusion_plan(spec, **plan_options)
    name = re.sub(r"[^A-Za-z0-9_]", "_", plan["robot"]) + "_build"
    build = _script_folder(out, name, "build_script.py", f"Builds {plan['label']} from its parameters.")
    (build / "plan.json").write_text(json.dumps(plan, ensure_ascii=False), encoding="utf-8")
    export = _script_folder(
        out,
        EXPORT_SCRIPT,
        "export_script.py",
        "Writes the parameters and key points of the active design to a JSON file.",
    )
    return {"build": build, "export": export, "plan": plan}
