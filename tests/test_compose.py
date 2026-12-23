"""Writing a robot spec in Python."""

import runpy
from pathlib import Path

import pytest
import yaml

from robot_bones import Design, RobotSpec, SpecError

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def one_leg() -> RobotSpec:
    spec = RobotSpec("one_leg", label="One leg", floating=False)
    spec.param("thigh", 200, min=120, max=300, desc="hip axis to knee axis")
    spec.param("shank", expr="1.2 * thigh")
    spec.motor("rs06")
    trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
    hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90), init=30)
    knee = hip.link("thigh").joint("knee", motor="rs06", out=[0, 0, "-thigh"], z=[0, 1, 0], range=(-150, 0), init=-60)
    knee.link("shank", foot={"pos": [0, 0, "-shank"], "r": 18})
    return spec


def test_a_robot_written_in_code_builds():
    d = one_leg().design()
    assert d.info["ndof"] == 2 and d.joint_names == ["hip", "knee"]
    assert d.params == {"thigh": 200.0, "shank": 240.0}
    assert d.set(thigh=250).params["shank"] == 300.0
    assert d.keypoints()["knee_out"][2] != d.set(thigh=250).keypoints()["knee_out"][2]


def test_the_yaml_text_gives_the_same_robot(tmp_path):
    spec = one_leg()
    path = tmp_path / "one_leg.yaml"
    path.write_text(spec.to_yaml(), encoding="utf-8")
    assert yaml.safe_load(path.read_text(encoding="utf-8")) == spec.to_dict()
    assert Design.load(path).keypoints() == spec.design().keypoints()


def test_templates_mirror_and_presets():
    spec = RobotSpec("pair", mirror_axes=False)
    spec.param("width", 160).param("arm", 120)
    spec.motor("small", tau_peak=12)
    j = spec.template("side", "shoulder", motor="small", out=[0, "width / 2", 0], z=[0, 1, 0])
    j.link("arm").foot([0, 0, "-arm"], 15)
    base = spec.base("body", shape={"type": "box", "size": [100, "width", 60]})
    base.use("side", prefix="L_")
    base.use("side", prefix="R_", reflect=(1, -1, 1), joints={"shoulder": {"init": 20}})
    spec.preset("folded", label="Folded", joints={"L_shoulder": {"locked": 90}})
    d = spec.design()
    points = d.keypoints()
    assert points["L_shoulder_out"][1] == pytest.approx(80) and points["R_shoulder_out"][1] == pytest.approx(-80)
    assert {j.name: j.init for j in d.robot.joints()} == {"L_shoulder": 0.0, "R_shoulder": 20.0}
    assert d.presets == ["folded"] and d.with_preset("folded").info["ndof"] == 1


def test_mistakes_are_reported():
    with pytest.raises(ValueError, match="either a value or an expr"):
        RobotSpec("x").param("a")
    with pytest.raises(ValueError, match="one of out, pos and center"):
        RobotSpec("x").base("b").joint("j", motor="rs06", z=[0, 0, 1], out=[0, 0, 0], pos=[0, 0, 0])
    with pytest.raises(ValueError, match="base link"):
        RobotSpec("x").to_dict()
    spec = RobotSpec("x")
    spec.base("b").joint("j", motor="no_such_motor", z=[0, 0, 1])
    with pytest.raises(SpecError, match="no_such_motor"):
        _ = spec.design().robot
    spec = RobotSpec("x")
    spec.base("b", shape="box")
    with pytest.raises(SpecError, match="a box shape needs size"):
        _ = spec.design().robot


def test_shapes_mounts_and_options():
    spec = RobotSpec("stand", floating=False)
    spec.motor("rs06")
    base = spec.base("stand", shape={"type": "box", "size": [120, 120, 60], "pos": [0, 0, "-30 - rs06_stator_len"]})
    arm = base.joint("motor", motor="rs06", pos=[0, 0, 0], z=[0, 0, 1], x=[1, 0, 0]).link("arm", shapes=[])
    arm.shape("capsule", p0=[0, 0, 6], p1=[120, 0, 6], r=6).shape("sphere", pos=[120, 0, 6], r=10)
    base.mount("iphone17pro", "phone", pos=[0, 0, 40], pitch=10)
    d = spec.design()
    assert [s["type"] for s in d.spec["base"]["children"][0]["link"]["shapes"]] == ["capsule", "sphere"]
    assert d.info["ndof"] == 1 and d.robot.options["floating"] is False


@pytest.mark.parametrize("script", ["make_a_robot.py", "batch_of_designs.py"])
def test_examples_run(script, tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)
    module = runpy.run_path(str(EXAMPLES / script))
    if script == "make_a_robot.py":
        module["main"]("out")
        assert (tmp_path / "out" / "two_legs.xml").exists() and (tmp_path / "out" / "long_legs.urdf").exists()
        assert (tmp_path / "out" / "fusion" / "two_legs_build" / "plan.json").exists()
    else:
        module["main"]("go2", "2", "out")
        assert (tmp_path / "out" / "params.csv").exists()
    assert "wrote" in capsys.readouterr().out
