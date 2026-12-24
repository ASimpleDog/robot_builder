"""Fusion add-in: builds a robot from its YAML file and exports the parameter table of a design.

Two commands appear under Utilities > Add-Ins:

  Build robot from YAML    asks for a robot file (or the name of a robot of the library) and a link style, has the
                           Python that holds the ``robot_bones`` package write the part list, and builds the robot
                           in a new design.
  Export parameter table   writes the user parameters and the key points of every configuration row of the active
                           design to a JSON file. ``bones from-fusion <file>`` reads it.

Fusion's own Python has neither NumPy nor MuJoCo, so the part list is made outside Fusion. ``config.json`` next to
this file names the Python to call; ``bones fusion-addin`` writes this folder and that file.
"""

import importlib.util
import json
import os
import subprocess
import tempfile
import traceback

import adsk.core
import adsk.fusion

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "config.json")
BUILD_ID = "bonesBuildRobot"
EXPORT_ID = "bonesExportTable"
EVENT_ID = "bonesWorkRequested"
WORKSPACE_ID = "FusionSolidEnvironment"
PANEL_ID = "SolidScriptsAddinsPanel"
OWN_STYLE = "As in the robot file"

_handlers = []  # Fusion keeps no reference to a handler: without this list they are collected and never called
_event = None


def read_config():
    with open(CONFIG, encoding="utf-8") as f:
        return json.load(f)


def remember(**values):
    """Keep the last choices of the dialog for the next time."""
    try:
        cfg = read_config()
        cfg.update(values)
        with open(CONFIG, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=1, ensure_ascii=False)
    except OSError:
        pass  # a read-only folder: the dialog starts empty next time


def load_builder():
    spec = importlib.util.spec_from_file_location("robot_fusion_builder", os.path.join(HERE, "builder.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def part_list(robot, link_style=None, presets=True):
    """The part list of a robot file (a path) or of a library robot (a name), made by the package's own Python."""
    cfg = read_config()
    fd, path = tempfile.mkstemp(prefix="bones_plan_", suffix=".json")
    os.close(fd)
    cmd = [cfg["python"], "-m", "robot_bones", "to-fusion", robot, "--plan", path]
    if link_style:
        cmd += ["--link-style", link_style]
    if not presets:
        cmd.append("--no-presets")
    env = dict(os.environ)
    for name in ("PYTHONHOME", "PYTHONPATH"):  # Fusion's own Python must not leak into the other one
        env.pop(name, None)
    env["PYTHONIOENCODING"] = "utf-8"
    env.update(cfg.get("env") or {})
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)  # Windows: no console window
    try:
        done = subprocess.run(
            cmd, capture_output=True, text=True, encoding="utf-8", timeout=600, env=env, creationflags=flags
        )
        if done.returncode != 0:
            raise RuntimeError((done.stderr or done.stdout or "").strip()[-1500:] or "the part list was not written")
        with open(path, encoding="utf-8") as f:
            return json.load(f), [line for line in done.stdout.splitlines() if line.strip()]
    finally:
        try:
            os.remove(path)
        except OSError:
            pass


def build(plan, show=True, source=None):
    """Build ``plan`` in a new design, or go on with the active design if it is an unfinished build of the same
    robot. ``source`` is the robot file the plan was made from: the design keeps its path, so that an export of the
    design names the file. Returns the lines of the report."""
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = load_builder()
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
    if source:
        adsk.fusion.Design.cast(app.activeProduct).rootComponent.attributes.add(builder.GROUP, "source", source)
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
        lines.append("The build is not finished. Run the command again with the same robot to go on.")
    return lines


def build_from_yaml(robot, link_style=None, presets=True, show=True):
    """The whole first command: part list, then the build. Returns the lines of the report."""
    plan, notes = part_list(robot, link_style, presets)
    source = os.path.abspath(robot) if os.path.isfile(robot) else None
    notes = [n for n in notes if n.lstrip().startswith("note:") or "plain numbers" in n]
    return notes + build(plan, show=show, source=source)


def export_table(path=None, rows="all"):
    """Write the parameters and key points of the active design. Without ``path`` a file dialog asks where.
    Returns the path, or None if the dialog was cancelled."""
    app = adsk.core.Application.get()
    ui = app.userInterface
    builder = load_builder()
    design = adsk.fusion.Design.cast(app.activeProduct)
    name = builder.robot_name(design) if design is not None else None
    if name is None:
        raise RuntimeError("The active design was not built from a robot file.")
    if path is None:
        dialog = ui.createFileDialog()
        dialog.title = "Save the parameters and key points"
        dialog.filter = "JSON (*.json)"
        dialog.initialFilename = f"{name}_fusion.json"
        if dialog.showSave() != adsk.core.DialogResults.DialogOK:
            return None
        path = dialog.filename
    data = builder.export(design, rows=rows)
    with open(path, "w", encoding="utf-8") as f:
        f.write(builder.dump(data))
    return path


# -- commands -----------------------------------------------------------------------------------------------------


class _Work(adsk.core.CustomEventHandler):
    """Does the work of both commands once the command has ended: a new document and a change of configuration
    row are not allowed while a command runs."""

    def notify(self, args):
        ui = adsk.core.Application.get().userInterface
        try:
            request = json.loads(adsk.core.CustomEventArgs.cast(args).additionalInfo)
            if request["what"] == "build":
                lines = build_from_yaml(request["robot"], request.get("link_style"), request.get("presets", True))
                ui.messageBox("\n".join(lines[-14:]), "Bones")
            else:
                path = export_table()
                if path:
                    ui.messageBox(f'Wrote {path}\n\nRead it with: bones from-fusion "{path}"', "Bones")
        except Exception:
            ui.messageBox("Bones stopped:\n" + traceback.format_exc()[-1800:], "Bones")


class _BuildCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        try:
            cfg = read_config()
            cmd = adsk.core.CommandCreatedEventArgs.cast(args).command
            inputs = cmd.commandInputs
            inputs.addStringValueInput("robot", "Robot file or name", cfg.get("last_robot", ""))
            inputs.addBoolValueInput("browse", "Choose a file", False, os.path.join(HERE, "resources", "browse"), False)
            style = inputs.addDropDownCommandInput(
                "style", "Link style", adsk.core.DropDownStyles.TextListDropDownStyle
            )
            last = cfg.get("last_style") or OWN_STYLE
            for name in [OWN_STYLE] + list(cfg.get("link_styles", [])):
                style.listItems.add(name, name == last)
            inputs.addBoolValueInput(
                "presets", "Presets as configuration rows", True, "", cfg.get("last_presets", True)
            )
            cmd.okButtonText = "Build"
            for event, handler in (
                (cmd.inputChanged, _BuildChanged()),
                (cmd.validateInputs, _BuildValid()),
                (cmd.execute, _BuildExecute()),
            ):
                event.add(handler)
                _handlers.append(handler)
        except Exception:
            adsk.core.Application.get().userInterface.messageBox("Bones stopped:\n" + traceback.format_exc(), "Bones")


class _BuildChanged(adsk.core.InputChangedEventHandler):
    def notify(self, args):
        a = adsk.core.InputChangedEventArgs.cast(args)
        if a.input.id != "browse":
            return
        ui = adsk.core.Application.get().userInterface
        dialog = ui.createFileDialog()
        dialog.title = "Choose a robot file"
        dialog.filter = "Robot files (*.yaml;*.yml)"
        dialog.isMultiSelectEnabled = False
        if dialog.showOpen() == adsk.core.DialogResults.DialogOK:
            adsk.core.StringValueCommandInput.cast(a.inputs.itemById("robot")).value = dialog.filename


class _BuildValid(adsk.core.ValidateInputsEventHandler):
    def notify(self, args):
        a = adsk.core.ValidateInputsEventArgs.cast(args)
        robot = adsk.core.StringValueCommandInput.cast(a.inputs.itemById("robot")).value.strip()
        a.areInputsValid = bool(robot)


class _BuildExecute(adsk.core.CommandEventHandler):
    def notify(self, args):
        inputs = adsk.core.CommandEventArgs.cast(args).command.commandInputs
        robot = adsk.core.StringValueCommandInput.cast(inputs.itemById("robot")).value.strip()
        style = adsk.core.DropDownCommandInput.cast(inputs.itemById("style")).selectedItem.name
        presets = adsk.core.BoolValueCommandInput.cast(inputs.itemById("presets")).value
        remember(last_robot=robot, last_style=style, last_presets=presets)
        request = {"what": "build", "robot": robot, "link_style": None if style == OWN_STYLE else style}
        request["presets"] = presets
        adsk.core.Application.get().fireCustomEvent(EVENT_ID, json.dumps(request))


class _ExportCreated(adsk.core.CommandCreatedEventHandler):
    def notify(self, args):
        cmd = adsk.core.CommandCreatedEventArgs.cast(args).command
        handler = _ExportExecute()
        cmd.execute.add(handler)  # a command without inputs runs at once
        _handlers.append(handler)


class _ExportExecute(adsk.core.CommandEventHandler):
    def notify(self, args):
        adsk.core.Application.get().fireCustomEvent(EVENT_ID, json.dumps({"what": "export"}))


COMMANDS = (
    (
        BUILD_ID,
        "Build robot from YAML",
        "Builds a robot in a new design from its robot file: motors, links, joints, user parameters and a "
        "configuration table.",
        "robot",
        _BuildCreated,
    ),
    (
        EXPORT_ID,
        "Export parameter table",
        "Writes the user parameters and the key points of every configuration row to a JSON file for "
        "'bones from-fusion'.",
        "export",
        _ExportCreated,
    ),
)


def _remove():
    ui = adsk.core.Application.get().userInterface
    panel = ui.allToolbarPanels.itemById(PANEL_ID)
    for cid, *_ in COMMANDS:
        control = panel.controls.itemById(cid) if panel is not None else None
        if control is not None:
            control.deleteMe()
        definition = ui.commandDefinitions.itemById(cid)
        if definition is not None:
            definition.deleteMe()


def run(context):
    global _event
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        _remove()
        app.unregisterCustomEvent(EVENT_ID)
        _event = app.registerCustomEvent(EVENT_ID)
        work = _Work()
        _event.add(work)
        _handlers.append(work)
        panel = ui.allToolbarPanels.itemById(PANEL_ID)
        for cid, name, tip, icons, created in COMMANDS:
            definition = ui.commandDefinitions.addButtonDefinition(
                cid, name, tip, os.path.join(HERE, "resources", icons)
            )
            handler = created()
            definition.commandCreated.add(handler)
            _handlers.append(handler)
            if panel is not None:
                panel.controls.addCommand(definition)
    except Exception:
        ui.messageBox("Bones could not start:\n" + traceback.format_exc(), "Bones")


def stop(context):
    global _event
    app = adsk.core.Application.get()
    try:
        _remove()
        app.unregisterCustomEvent(EVENT_ID)
        _event = None
        _handlers.clear()
    except Exception:
        app.userInterface.messageBox("Bones could not stop:\n" + traceback.format_exc(), "Bones")
