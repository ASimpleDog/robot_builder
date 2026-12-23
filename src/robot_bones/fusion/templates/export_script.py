"""Fusion script: writes the parameters and key points of the active design to a JSON file.

The file holds every configuration row. ``python -m robot_bones from-fusion <file>`` reads it and writes the same
robot as MJCF. Run this script from Utilities > Scripts and Add-Ins with a design that the build script made.
"""

import importlib.util
import os
import traceback

import adsk.core
import adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))


def load_builder():
    spec = importlib.util.spec_from_file_location("robot_fusion_builder", os.path.join(HERE, "builder.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main(path=None, rows="all"):
    """Write the export file. Without ``path`` a file dialog asks where. Returns the path, or None if cancelled."""
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = load_builder()
    design = adsk.fusion.Design.cast(app.activeProduct)
    name = builder.robot_name(design) if design is not None else None
    if name is None:
        raise RuntimeError("the active design was not made by the build script")
    if path is None:
        dialog = ui.createFileDialog()
        dialog.title = "Save the parameters and key points"
        dialog.filter = "JSON (*.json)"
        dialog.initialDirectory = os.path.dirname(HERE)
        dialog.initialFilename = f"{name}_fusion.json"
        if dialog.showSave() != adsk.core.DialogResults.DialogOK:
            return None
        path = dialog.filename
    data = builder.export(design, rows=rows)
    with open(path, "w", encoding="utf-8") as f:
        f.write(builder.dump(data))
    return path


def run(context):
    try:
        path = main()
        if path:
            adsk.core.Application.get().userInterface.messageBox(f"Wrote {path}")
    except Exception:
        adsk.core.Application.get().userInterface.messageBox("The export stopped:\n" + traceback.format_exc())
