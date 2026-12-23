"""The Python interface: ``Design`` and ``write_designs``."""

import csv
import json

import mujoco
import numpy as np
import pytest

from robot_bones import Design, SpecError, list_robots, load_spec, register_spec, write_designs


def same_points(a: dict, b: dict) -> bool:
    return set(a) == set(b) and all(np.allclose(a[k], b[k], atol=1e-4) for k in a)


def test_load_and_read():
    d = Design.load("go2")
    assert d.name == "go2" and d.info["ndof"] == 12 and len(d.joint_names) == 12
    assert set(d.params) == {p.name for p in d.parameters}
    assert repr(d) == "Design(go2)"


def test_set_returns_a_new_design():
    d = Design.load("go2")
    name = next(p.name for p in d.parameters if p.independent and p.unit == "mm")
    e = d.set(**{name: d.params[name] + 20})
    assert e.params[name] == d.params[name] + 20
    assert d.overrides == {} and e.overrides == {name: d.params[name] + 20}
    with pytest.raises(SpecError, match="unknown parameter"):
        d.set(no_such_length=1)


def test_motor_joint_preset_and_options():
    d = Design.load("asimpledog")
    assert d.with_motor("rs06", d_body=95).robot.motors["rs06"].geometry["d_body"] == 95
    with pytest.raises(SpecError):
        d.with_motor("rs06", no_such_value=1)
    with pytest.raises(SpecError):
        d.with_motor("no_such_motor", d_body=1)
    j = {x.name: x for x in d.with_joints(FL_kfe=-60, FL_hr={"locked": 10}).robot.joints()}
    assert j["FL_kfe"].init == -60 and j["FL_hr"].locked == 10
    with pytest.raises(SpecError, match="unknown joint"):
        d.with_joints(no_such_joint=1)
    p = d.with_preset(d.presets[1])
    assert p.info["ndof"] == 12 and d.info["ndof"] == 16
    with pytest.raises(SpecError, match="unknown preset"):
        d.with_preset("no_such_preset")
    assert d.with_options(link_style="bent").robot.options["link_style"] == "bent"


def test_sample_is_repeatable_and_inside_the_ranges():
    d = Design.load("go2")
    a, b = d.sample(5, spread=0.2, seed=3), d.sample(5, spread=0.2, seed=3)
    assert [x.overrides for x in a] == [x.overrides for x in b]
    assert a[0].overrides != d.sample(5, spread=0.2, seed=4)[0].overrides
    assert [x.label for x in a] == [f"go2_{i:03d}" for i in range(1, 6)]
    limits = {p.name: p for p in d.parameters}
    for x in a:
        for n, v in x.overrides.items():
            assert abs(v - limits[n].value) <= 0.2 * abs(limits[n].value) + 0.01
    only = d.sample(2, only=[next(iter(limits))])
    assert all(set(x.overrides) == {next(iter(limits))} for x in only)


def test_grid():
    d = Design.load("go2")
    x, y = [p.name for p in d.parameters if p.independent][:2]
    cells = d.grid(**{x: [100, 120], y: [50, 60, 70]})
    assert len(cells) == 6 and len({c.label for c in cells}) == 6
    assert {(c.params[x], c.params[y]) for c in cells} == {(a, b) for a in (100, 120) for b in (50, 60, 70)}


def test_outputs(tmp_path):
    d = Design.load("go2")
    assert isinstance(d.model(), mujoco.MjModel)
    assert d.mjcf(scene=False).startswith("<mujoco") and "<robot" in d.urdf()
    assert len(d.actuators()["joints"]) == 12
    points = d.keypoints()
    assert len(points) == 3 * 12 + 4 and all(len(v) == 3 for v in points.values())
    paths = d.named("mine").save(tmp_path, isaaclab=True)
    assert sorted(paths) == ["actuators", "isaaclab", "mjcf", "urdf"]
    assert all(p.exists() and p.name.startswith("mine") for p in paths.values())
    mujoco.MjModel.from_xml_path(str(paths["mjcf"]))


def test_spec_round_trip(tmp_path):
    d = Design.load("asimpledog").set(shank_len=300).with_motor("rs06", h_body=44).with_joints(FL_kfe=-60)
    d = d.with_preset("circular_030")
    again = Design(d.to_spec())
    assert same_points(again.keypoints(), d.keypoints())
    locked = {j.name: j.locked for j in again.robot.joints()}
    assert locked["FL_hr"] == 30 and again.info["ndof"] == 12
    path = d.save_spec(tmp_path / "robots" / "long_dog.yaml")
    assert Design.load(path).name == "long_dog"
    assert same_points(Design.load(path).keypoints(), d.keypoints())


def test_registered_specs_are_listed():
    spec = load_spec("motor_demo")
    spec["name"] = "made_in_code"
    assert register_spec(spec) == "made_in_code"
    assert "made_in_code" in list_robots() and load_spec("made_in_code")["name"] == "made_in_code"


def test_write_designs(tmp_path):
    d = Design.load("go2")
    name = next(p.name for p in d.parameters if p.independent and p.unit == "mm")
    designs = [d.named("nominal")] + d.sample(3, only=[name])
    meta = write_designs(designs, tmp_path, stand_seconds=0.2)
    assert meta["count"] == 4 and meta["failed"] == [] and list(meta["parameters"]) == [name]
    rows = list(csv.DictReader(open(tmp_path / "params.csv", encoding="utf-8")))
    assert [r["label"] for r in rows] == ["nominal", "go2_001", "go2_002", "go2_003"]
    assert float(rows[0][name]) == pytest.approx(d.params[name])
    for r in rows:
        assert (tmp_path / r["file"]).exists() and (tmp_path / r["file"]).with_suffix(".urdf").exists()
    assert json.loads((tmp_path / "dataset.json").read_text(encoding="utf-8"))["count"] == 4
    assert (tmp_path / "isaaclab_assets.py").exists()


def test_a_design_that_cannot_be_built_is_reported(tmp_path):
    d = Design.load("motor_demo")
    broken = Design(
        {**d.spec, "base": {**d.spec["base"], "children": [{**d.spec["base"]["children"][0], "z": [0, 0, 0]}]}}
    )
    meta = write_designs([d, broken.named("broken")], tmp_path, urdf=False, stand_seconds=0)
    assert meta["count"] == 1 and meta["failed"][0]["label"] == "broken"


def test_from_fusion(tmp_path, fake_export):
    spec = load_spec("asimpledog")
    path = tmp_path / "export.json"
    path.write_text(json.dumps(fake_export(spec, {"shank_len": 301.0}, None, {"FL_kfe": -60.0})), encoding="utf-8")
    d = Design.from_fusion(path)
    assert d.overrides == {"shank_len": 301.0} and d.joint_overrides == {"FL_kfe": {"init": -60.0}}
    assert d.params["shank_len"] == 301.0
