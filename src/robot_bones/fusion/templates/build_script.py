"""Fusion script: builds the robot in ``plan.json`` (next to this file) in a new design.

Run it from Utilities > Scripts and Add-Ins. If the active design is an unfinished build of the same robot, the
script goes on with it. Nothing is saved: save the design yourself when you want to keep it.
"""

import importlib.util
import json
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


def main(show=True):
    """Build the robot. Returns the lines of the report; with ``show`` they also go into a message box."""
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = load_builder()
    with open(os.path.join(HERE, "plan.json"), encoding="utf-8") as f:
        plan = json.load(f)
    design = adsk.fusion.Design.cast(app.activeProduct)
    resume = (
        design is not None
        and builder.robot_name(design) == plan["robot"]
        and design.rootComponent.joints.count < 3 * len(plan["joints"])
    )
    if not resume:
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    lines = []
    progress = ui.createProgressDialog() if show else None
    if progress is not None:
        progress.isCancelButtonShown = True
        progress.show("Building {}".format(plan["label"]), "%v of %m joints", 0, max(1, len(plan["joints"])), 0)

    def step(done, total, name):
        if progress is None:
            return True
        progress.progressValue = done
        adsk.doEvents()
        return not progress.wasCancelled

    try:
        done = builder.build(plan, log=lines.append, step=step)
    finally:
        if progress is not None:
            progress.hide()
    if done:
        result = builder.check(plan, log=lines.append)
        worst = max((r[0] for r in result.values()), default=0.0)
        lines.append(f"key points: largest distance from MuJoCo {worst:.5f} mm over {len(result)} configuration rows")
        framed = [r for r in result.values() if len(r) > 4]
        if framed:
            count, far, turn = min(r[4] for r in framed), max(r[5] for r in framed), max(r[6] for r in framed)
            lines.append(f"frames: {count} in each row, largest distance {far:.5f} mm, largest angle {turn:.5f} deg")
        app.activeViewport.fit()
    else:
        lines.append("The build is not finished. Run the script again to go on.")
    if show:
        ui.messageBox("\n".join(lines[-14:]), "Build {}".format(plan["label"]))
    return lines


def run(context):
    try:
        main()
    except Exception:
        adsk.core.Application.get().userInterface.messageBox("The build stopped:\n" + traceback.format_exc())
