"""The Fusion side, as far as it can be tested without Fusion: the part list, the script folders and the way back.

The builder itself (``robot_bones/fusion/builder.py``) needs Fusion's ``adsk`` modules and is tested in Fusion.
"""

import importlib.util
import json
import math
import re
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from robot_bones import Design
from robot_bones.cli import main
from robot_bones.fusion import from_fusion, fusion_plan, write_fusion_addin, write_fusion_scripts
from robot_bones.spec import list_robots, load_spec, resolve

CHANGES = {
    "shank_len": 301.0,
    "hip_x": 232.5,
    "body_end": 12.0,
    "thigh_bulge": -0.2,
    "shank_bulge": 0.35,
    "shank_bulge_angle": 40.0,
}
MOTOR_CHANGES = {"rs06": {"h_body": 44.0, "d_flange": 61.0}}


LEGS = ("FL", "FR", "RL", "RR")


def fx_eval(expr: str, values: dict) -> float:
    """Evaluate a Fusion parameter expression with plain numbers (mm, deg, kg)."""
    e = re.sub(r"(?<![A-Za-z_0-9.])(\d+(?:\.\d+)?(?:e[+-]?\d+)?)\s*(?:mm|deg|kg)\b", r"\1", expr)
    e = e.replace("^", "**").replace(";", ",")
    names = {
        "sqrt": math.sqrt,
        "max": max,
        "abs": abs,
        "cos": lambda deg: math.cos(math.radians(deg)),
        "sin": lambda deg: math.sin(math.radians(deg)),
    }
    return float(eval(e, {"__builtins__": {}}, {**values, **names}))


def scalars(o, path=""):
    """Every ``{"expr", "value"}`` pair in a plan."""
    if isinstance(o, dict):
        if set(o) == {"expr", "value"}:
            yield path, o
        else:
            for k, v in o.items():
                if k not in ("configurations", "params", "angles"):
                    yield from scalars(v, f"{path}/{k}")
    elif isinstance(o, list):
        for i, v in enumerate(o):
            yield from scalars(v, f"{path}/{i}")


def parameter_values(plan: dict, independent: dict) -> dict:
    """The value of every Fusion user parameter of ``plan`` after the independent ones are set to ``independent``."""
    values = {a["name"]: a["value"] for a in plan["angles"]}
    for p in plan["params"]:
        values[p["name"]] = independent[p["name"]] if p["name"] in independent else fx_eval(p["expr"], values)
    return values


@pytest.mark.parametrize("name", list_robots())
def test_every_robot_has_a_part_list(name):
    plan = fusion_plan(load_spec(name), presets=False)
    assert plan["robot"] == name
    assert plan["links"] and plan["configurations"][0]["expect"]
    assert len(plan["joints"]) == sum(len(link["mounts"]) for link in plan["links"])
    for _, s in scalars(plan):
        assert fx_eval(s["expr"], parameter_values(plan, {})) == pytest.approx(s["value"], abs=1e-5)


def test_asimpledog_has_no_plain_numbers():
    plan = fusion_plan(load_spec("asimpledog"))
    assert plan["numeric"] == 0 and plan["warnings"] == []
    assert [c["name"] for c in plan["configurations"]][:2] == ["home", "zero"]
    assert len(plan["configurations"]) == 2 + len(load_spec("asimpledog")["presets"])


def on_circle(points, middle, bulge):
    """The radius of the arc of ``bulge`` from the first to the last of ``points`` over the point ``middle``, checked
    against every point."""
    pts = np.array(points, float)
    chord = float(np.linalg.norm(pts[-1] - pts[0]))
    radius = chord * (1.0 + bulge * bulge) / (4.0 * abs(bulge))
    mid = 0.5 * (pts[0] + pts[-1])
    centre = mid + (np.asarray(middle, float) - mid) * (1.0 - radius / (abs(bulge) * chord / 2.0))
    assert np.linalg.norm(pts - centre, axis=1) == pytest.approx(radius, abs=1e-5)
    return radius


def test_a_curved_rod_goes_to_fusion_as_one_path():
    """With a bulge the part list holds the rod as one path through five points of the arc MuJoCo draws."""
    from robot_bones.shapes import ARC_SEGMENTS

    ov = {"shank_bulge": 0.25, "shank_bulge_angle": 30.0}
    plan = fusion_plan(load_spec("asimpledog"), presets=False, overrides=ov)
    assert plan["numeric"] == 0 and plan["warnings"] == []
    robot = resolve(load_spec("asimpledog"), overrides=ov)
    for name in ("FL_shank", "FR_shank"):
        shank = next(link for link in plan["links"] if link["name"] == name)
        (path,) = [s for s in shank["solids"] if s["kind"] == "path"]
        assert path["shape"] == "arc" and not any(s["kind"] == "rod" for s in shank["solids"])
        fit = [[c["value"] for c in q] for q in path["fit"]]
        radius = on_circle(fit, fit[2], 0.25)
        assert path["length"] == pytest.approx(radius * 4.0 * math.atan(0.25), abs=1e-4)
        # the pieces MuJoCo gets lie on the same circle, in the same plane
        link = next(link for link in robot.links() if link.name == name)
        pieces = [p for p in link.prims if p["tag"].startswith("limb_foot_")]
        assert len(pieces) == ARC_SEGMENTS
        on_circle([fit[0], *(p["p1"] for p in pieces)], fit[2], 0.25)
    left, right = (next(link for link in plan["links"] if link["name"] == n) for n in ("FL_shank", "FR_shank"))
    mids = [[c["value"] for c in s["fit"][2]] for link in (left, right) for s in link["solids"] if s["kind"] == "path"]
    assert mids[0] == pytest.approx([mids[1][0], -mids[1][1], mids[1][2]], abs=1e-6)  # mirrored legs mirror


def test_rods_have_round_ends_like_the_capsules_of_mujoco():
    """A rod of the default style is a capsule in MuJoCo, so the part list asks for a ball about each of its ends:
    for a straight piece, for both pieces of a rod with a corner and for a rod with a bulge."""
    plan = fusion_plan(load_spec("asimpledog"), presets=False, overrides={"shank_bulge": 0.25})
    rods = [s for link in plan["links"] for s in link["solids"] if s["kind"] in ("rod", "path")]
    assert len(rods) == 28 and all(s["round"] for s in rods)
    assert {s["kind"] for s in rods} == {"rod", "path"}
    link = next(link for link in plan["links"] if link["name"] == "FL_pitch_link")
    first, second = (next(s for s in link["solids"] if s["name"] == n) for n in ("limb_0_a", "limb_0"))
    # the two pieces of a rod with a corner end in the same point, so their balls there are one ball
    assert [c["value"] for c in first["p1"]] == pytest.approx([c["value"] for c in second["p0"]])
    assert first["r"] == second["r"]


def test_the_part_list_names_the_frames_of_the_mjcf():
    """Each link lists its frames under the names the MJCF uses, and each row says where they are in that pose:
    the links (MuJoCo bodies), the three key points of every motor, the feet and the IMU."""
    import mujoco

    from robot_bones import build

    spec = load_spec("asimpledog")
    plan = fusion_plan(spec, presets=False, variants={"twisted": {"hip_rotation": 30, "hip_x": 232.5}})
    assert plan["numeric"] == 0 and plan["warnings"] == []
    frames = {f["name"]: (link["name"], f) for link in plan["links"] for f in link["frames"]}
    assert len(frames) == 17 + 1 + 16 * 3 + 4
    assert frames["imu"][0] == "trunk" and frames["FL_hfe_mount"][0] == "trunk" and frames["FL_hfe_back"][0] == "trunk"
    assert frames["FL_hfe_out"][0] == "FL_pitch_link" and frames["FL_shank_foot"][0] == "FL_shank"
    assert frames["FL_hfe_mount"][1]["z"] == [0, 1, 0] and frames["FL_hfe_mount"][1]["x"] == [1, 0, 0]  # the motor
    assert [f["name"] for _, f in frames.values() if f["show"]] == ["trunk", *(f"{leg}_shank_foot" for leg in LEGS)]
    for row, overrides in (("home", {}), ("twisted", {"hip_rotation": 30, "hip_x": 232.5})):
        c = next(c for c in plan["configurations"] if c["name"] == row)
        assert set(c["frames"]) == set(frames) | {f["name"] for a in plan["accessories"] for f in a["frames"]}
        for name, point in c["expect"].items():  # a key point and the frame of its name are one point
            assert c["frames"][name][:3] == pytest.approx(point, abs=1e-4), name
        b = build(resolve(spec, overrides=overrides), scene=False)
        d = mujoco.MjData(b.model)
        d.qpos[:] = b.home_qpos()
        mujoco.mj_forward(b.model, d)
        trunk = d.body("trunk")
        for body in ("FL_thigh", "RR_shank", "trunk"):
            R = trunk.xmat.reshape(3, 3).T @ d.body(body).xmat.reshape(3, 3)
            got = c["frames"][body]
            assert got[:3] == pytest.approx((d.body(body).xpos - trunk.xpos) * 1e3, abs=1e-4)
            assert got[3:6] == pytest.approx(R[:, 0], abs=1e-8) and got[6:] == pytest.approx(R[:, 2], abs=1e-8)
        site = (d.site("imu").xpos - trunk.xpos) * 1e3
        assert c["frames"]["imu"][:3] == pytest.approx(site, abs=1e-6)


def test_a_phone_goes_to_fusion_as_a_part_that_tilts():
    """The phone on the trunk is a part of its own. Its seat follows the trunk's parameters, its tilt is the
    parameter ``phone_pitch``, and its frames are the sites of the MJCF: laid out from the part list's expressions
    the way Fusion does it, they land on MuJoCo's sites in every row."""
    import mujoco

    from robot_bones import build

    spec = load_spec("asimpledog")
    variants = {"down": {"phone_pitch": 40.0}, "long": {"hip_x": 280.0, "body_height": 120.0, "phone_pitch": -10.0}}
    plan = fusion_plan(spec, presets=False, variants=variants)
    assert plan["numeric"] == 0 and plan["warnings"] == []
    (phone,) = plan["accessories"]
    assert (phone["name"], phone["link"], phone["label"]) == ("phone", "trunk", "iPhone 17 Pro")
    assert phone["angle"] == {"expr": "phone_pitch", "value": 15.0}
    assert [(s["name"], s["kind"]) for s in phone["solids"]] == [
        ("body", "box"),
        ("lens_ultra_wide", "rod"),
        ("lens_main", "rod"),
        ("lens_telephoto", "rod"),
    ]
    assert [v["value"] for v in phone["solids"][0]["size"]] == pytest.approx([8.75, 71.85, 150.01])
    tags = ("device", "magsafe", "cam_ultra_wide_optical", "cam_main_optical", "cam_telephoto_optical")
    assert [f["name"] for f in phone["frames"]] == [f"phone_{t}" for t in (*tags, "cam_front_optical", "imu")]
    assert [f["name"] for f in phone["frames"] if f["show"]] == ["phone_cam_main_optical"]
    for f in phone["frames"]:  # each axis lies along an axis of the part, to the last digit
        assert sorted(abs(v) for v in f["x"]) == [0, 0, 1] and sorted(abs(v) for v in f["z"]) == [0, 0, 1]
    seat = phone["seat"]
    x, z = np.array(seat["x"]), np.array(seat["z"])
    for row, overrides in (("home", {}), *variants.items()):
        c = next(c for c in plan["configurations"] if c["name"] == row)
        b = build(resolve(spec, overrides=overrides), scene=False)
        d = mujoco.MjData(b.model)
        d.qpos[:] = b.home_qpos()
        mujoco.mj_forward(b.model, d)
        trunk = d.body("trunk")
        values = parameter_values(plan, overrides)
        turn = math.radians(fx_eval(phone["angle"]["expr"], values))
        assert math.degrees(turn) == pytest.approx(overrides.get("phone_pitch", 15.0))
        part = np.column_stack([x, np.cross(z, x), z]) @ [
            [math.cos(turn), -math.sin(turn), 0],
            [math.sin(turn), math.cos(turn), 0],
            [0, 0, 1],
        ]
        origin = np.array([fx_eval(v["expr"], values) for v in seat["pos"]])
        for f in phone["frames"]:
            site = d.site(f["name"])
            want = trunk.xmat.reshape(3, 3).T @ (site.xpos - trunk.xpos) * 1e3
            R = trunk.xmat.reshape(3, 3).T @ site.xmat.reshape(3, 3)
            got = origin + part @ [fx_eval(v["expr"], values) for v in f["pos"]]
            assert got == pytest.approx(want, abs=1e-5), (row, f["name"])
            assert part @ f["x"] == pytest.approx(R[:, 0], abs=1e-8), (row, f["name"])
            assert part @ f["z"] == pytest.approx(R[:, 2], abs=1e-8), (row, f["name"])
            assert c["frames"][f["name"]] == pytest.approx([*want, *R[:, 0], *R[:, 2]], abs=1e-4)
    look = next(c for c in plan["configurations"] if c["name"] == "down")["frames"]["phone_cam_main_optical"][6:]
    assert look == pytest.approx([math.cos(math.radians(40)), 0, -math.sin(math.radians(40))], abs=1e-8)


def test_a_bent_rod_goes_to_fusion_as_one_path():
    """The ``bent`` style: each rod is one path of corners and corner radii, written as expressions."""
    plan = fusion_plan(load_spec("asimpledog"), presets=False, link_style="bent")
    assert plan["numeric"] == 0 and plan["warnings"] == []
    thigh = next(link for link in plan["links"] if link["name"] == "FL_thigh")
    (path,) = [s for s in thigh["solids"] if s["kind"] == "path"]
    assert path["shape"] == "poly" and len(path["points"]) == 3 and len(path["radii"]) == 1
    corner = [c["value"] for c in path["points"][1]]
    a, b = ([c["value"] for c in path["points"][k]] for k in (0, 2))
    legs = [math.dist(a, corner), math.dist(corner, b)]
    assert np.dot(np.subtract(a, corner), np.subtract(b, corner)) == pytest.approx(0.0, abs=1e-6)  # an L
    r = path["radii"][0]["value"]
    assert path["length"] == pytest.approx(sum(legs) - 2.0 * r + 0.5 * math.pi * r, abs=1e-3)


def test_expressions_follow_the_parameters():
    """Set new parameter values the way Fusion would (through the expressions) and compare every length with a part
    list resolved from scratch at those values."""
    spec = load_spec("asimpledog")
    a = fusion_plan(spec, presets=False)
    b = fusion_plan(spec, presets=False, overrides=CHANGES, motor_overrides=MOTOR_CHANGES)
    independent = dict(CHANGES)
    independent.update({f"{alias}_{k}": v for alias, d in MOTOR_CHANGES.items() for k, v in d.items()})
    values = parameter_values(a, independent)
    want = {p["name"]: p["value"] for p in b["params"]}
    for n, v in want.items():
        assert values[n] == pytest.approx(v, abs=1e-5), n
    fresh = dict(scalars(b))
    checked = 0
    for path, s in scalars(a):
        assert fx_eval(s["expr"], values) == pytest.approx(fresh[path]["value"], abs=1e-4), path
        checked += 1
    assert checked > 300


def test_variants_become_configuration_rows():
    plan = fusion_plan(load_spec("asimpledog"), presets=False, variants={"long": {"shank_len": 320.0}})
    row = plan["configurations"][-1]
    assert row["name"] == "long" and row["params"] == {"shank_len": 320.0}
    assert row["expect"]["RR_shank_foot"] != plan["configurations"][0]["expect"]["RR_shank_foot"]


def test_script_folders(tmp_path):
    r = write_fusion_scripts(load_spec("motor_demo"), tmp_path)
    build, export = r["build"], r["export"]
    assert build.name == "motor_demo_build" and export.name == "robot_export"
    for folder in (build, export):
        manifest = json.loads((folder / f"{folder.name}.manifest").read_text())
        assert manifest["type"] == "script" and manifest["autodeskProduct"] == "Fusion"
        for py in (f"{folder.name}.py", "builder.py"):
            compile((folder / py).read_text(encoding="utf-8"), py, "exec")
    assert json.loads((build / "plan.json").read_text(encoding="utf-8"))["robot"] == "motor_demo"


def test_values_come_back_from_fusion(fake_export):
    spec = load_spec("asimpledog")
    export = fake_export(spec, CHANGES, MOTOR_CHANGES, {"FL_kfe": -60.0, "FL_hr": 15.0})
    row = from_fusion(spec, export)
    assert row.overrides == CHANGES
    assert row.motor_overrides == MOTOR_CHANGES
    assert row.joints == {"FL_kfe": {"init": -60.0}, "FL_hr": {"init": 15.0}}
    assert row.points == 52 and row.distance < 1e-4
    assert row.notes == [] and row.preset is None


def test_a_row_named_like_a_preset_keeps_its_locked_joints():
    spec = load_spec("asimpledog")
    plan = fusion_plan(spec)
    c = next(c for c in plan["configurations"] if c["name"] == "circular_030")
    params = {p["name"]: p["value"] for p in plan["params"]}
    params.update(c["q"])
    params["q_FL_hr"] = 25.0
    export = {
        "schema": 1,
        "robot": "asimpledog",
        "active": "circular_030",
        "rows": {"circular_030": {"parameters": params, "keypoints": {}}},
    }
    row = from_fusion(spec, export)
    assert row.preset == "circular_030" and row.joints == {"FL_hr": {"locked": 25.0}}
    joints = {j.name: j for j in row.robot.joints()}
    assert joints["FL_hr"].locked == 25.0 and joints["FR_hr"].locked == -30.0
    assert from_fusion(spec, export, preset=None).joints["FL_hr"] == {"init": 25.0}


def test_nothing_changed_means_no_overrides(fake_export):
    spec = load_spec("anymal_c")
    row = from_fusion(spec, fake_export(spec))
    assert row.overrides == {} and row.motor_overrides == {} and row.joints == {}
    assert row.distance < 1e-4


def test_a_number_typed_over_a_formula_is_reported(fake_export):
    spec = load_spec("asimpledog")
    export = fake_export(spec)
    derived = next(p.name for p in resolve(spec).params if not p.independent)
    export["rows"]["home"]["parameters"][derived] += 7.0
    export["rows"]["home"]["parameters"]["my_own_parameter"] = 1.0
    del export["rows"]["home"]["keypoints"]
    row = from_fusion(spec, export)
    assert derived in row.overrides and row.distance is None
    assert any(derived in n for n in row.notes) and any("my_own_parameter" in n for n in row.notes)


def test_joint_overrides_in_resolve():
    spec = load_spec("asimpledog")
    robot = resolve(spec, joints={"FL_kfe": -60, "FL_hr": {"locked": 20}}, preset="circular_030")
    joints = {j.name: j for j in robot.joints()}
    assert joints["FL_kfe"].init == -60 and joints["FL_hr"].locked == 20
    assert joints["FR_hr"].locked == -30


def test_command_line(tmp_path, capsys, fake_export):
    assert main(["to-fusion", "motor_demo", "-o", str(tmp_path)]) == 0
    assert (tmp_path / "motor_demo_build" / "plan.json").exists()
    export = fake_export(load_spec("motor_demo"), {"arm_len": 150.0})
    path = tmp_path / "motor_demo_fusion.json"
    path.write_text(json.dumps(export), encoding="utf-8")
    assert main(["from-fusion", str(path), "-o", str(tmp_path / "out"), "--json"]) == 0
    assert (tmp_path / "out" / "motor_demo_home.xml").exists()
    assert json.loads((tmp_path / "out" / "motor_demo_home.json").read_text())["overrides"] == {"arm_len": 150.0}
    assert "largest distance from Fusion 0.00000 mm" in capsys.readouterr().out


def test_plan_only_and_the_addin_folder(tmp_path, capsys):
    plan_file = tmp_path / "plans" / "dog.json"
    assert main(["to-fusion", "asimpledog", "--plan", str(plan_file), "--link-style", "bent", "--no-presets"]) == 0
    plan = json.loads(plan_file.read_text(encoding="utf-8"))
    assert plan["robot"] == "asimpledog" and len(plan["configurations"]) == 2
    assert not (tmp_path / "plans" / "asimpledog_build").exists()

    assert main(["fusion-addin", "--dir", str(tmp_path), "--python", "/opt/python"]) == 0
    folder = tmp_path / "Bones"
    manifest = json.loads((folder / "Bones.manifest").read_text(encoding="utf-8"))
    assert manifest["type"] == "addin" and manifest["id"] and manifest["runOnStartup"] is True
    config = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    assert config["python"] == "/opt/python" and "bent" in config["link_styles"]
    for icons in ("robot", "export", "browse"):
        assert {p.name for p in (folder / "resources" / icons).iterdir()} >= {"16x16.png", "32x32.png", "64x64.png"}
    builder = Path(write_fusion_addin.__code__.co_filename).with_name("builder.py")
    assert (folder / "builder.py").read_bytes() == builder.read_bytes()

    # what the dialog remembers stays when the add-in is installed again
    config["last_robot"] = "my_dog.yaml"
    (folder / "config.json").write_text(json.dumps(config), encoding="utf-8")
    write_fusion_addin(tmp_path)
    again = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    assert again["last_robot"] == "my_dog.yaml" and again["python"] == sys.executable
    assert "Build robot from YAML" in capsys.readouterr().out


def test_the_addin_gets_its_part_list_from_this_python(tmp_path, monkeypatch):
    """Load the add-in with stand-ins for Fusion's modules and let it ask for a part list the way it does in Fusion."""

    class Standin(types.ModuleType):
        def __getattr__(self, name):
            return type(name, (), {})

    adsk = Standin("adsk")
    adsk.core, adsk.fusion = Standin("adsk.core"), Standin("adsk.fusion")
    for module in (adsk, adsk.core, adsk.fusion):
        monkeypatch.setitem(sys.modules, module.__name__, module)
    folder = write_fusion_addin(tmp_path)
    spec = importlib.util.spec_from_file_location("bones_addin_under_test", folder / "Bones.py")
    addin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(addin)

    robot = tmp_path / "my_dog.yaml"
    robot.write_text("extends: asimpledog\nparams:\n  thigh_len: {value: 230}\n", encoding="utf-8")
    plan, notes = addin.part_list(str(robot), "bent", presets=False)
    assert plan["robot"] == "my_dog" and len(plan["joints"]) == 16
    assert next(p for p in plan["params"] if p["name"] == "thigh_len")["value"] == 230.0
    assert any("16 joints" in line for line in notes)
    with pytest.raises(RuntimeError, match="no robot named"):
        addin.part_list("no_such_robot")


def test_an_export_finds_the_robot_file_it_was_built_from(tmp_path, capsys, fake_export):
    """The add-in builds from a robot file anywhere on the disk. The export names that file, so ``from-fusion`` needs
    no robot name, and its output files carry the robot's name."""
    robot = tmp_path / "my_dog.yaml"
    robot.write_text("extends: asimpledog\nparams:\n  thigh_len: {value: 230}\n", encoding="utf-8")
    export = fake_export(load_spec(robot), {"shank_len": 290.0})
    assert export["robot"] == "my_dog"
    export["source"] = str(robot)
    path = tmp_path / "my_dog_fusion.json"
    path.write_text(json.dumps(export), encoding="utf-8")
    assert main(["from-fusion", str(path), "-o", str(tmp_path / "out"), "--json"]) == 0
    assert json.loads((tmp_path / "out" / "my_dog_home.json").read_text())["overrides"] == {"shank_len": 290.0}
    assert Design.from_fusion(path).overrides == {"shank_len": 290.0}
    # a robot given by its file: the output is still named after the robot, inside the output folder
    assert main(["from-fusion", str(path), "--robot", str(robot), "-o", str(tmp_path / "again")]) == 0
    assert (tmp_path / "again" / "my_dog_home.xml").is_file()
    robot.unlink()
    assert main(["from-fusion", str(path), "-o", str(tmp_path / "gone")]) == 2
    assert "no robot named 'my_dog'" in capsys.readouterr().err
