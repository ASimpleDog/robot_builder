"""The library of motors and robots: the RobStride files, finding by conditions, and using a library motor."""

import json

import pytest
import yaml

from robot_bones import Design, SpecError, find_motors, find_robots, list_motors, load_motor
from robot_bones import variations as var
from robot_bones.catalog import motor_value, parse_condition
from robot_bones.cli import main
from robot_bones.motors import GEOM_KEYS

ROBSTRIDE = ["edulite05", "rs00", "rs01", "rs02", "rs02_ip67", "rs03", "rs04", "rs05", "rs06", "rs10p"]


def test_the_robstride_series_is_in_the_library():
    assert list_motors() == ROBSTRIDE
    for name in ROBSTRIDE:
        motor = load_motor(name)
        assert motor.file == name and motor.vendor == "RobStride" and motor.label.startswith("RobStride")
        assert all(motor.geometry[k] > 0 for k in GEOM_KEYS if "back" not in k)  # a housing can be one cylinder
        assert motor.properties["tau_peak"] > motor.properties["tau_rated"] > 0
        assert {"voltage", "poles", "encoders", "current_peak"} <= set(motor.catalog)
        assert 15 < motor_value(motor, "torque_density") < 100
    table = {m.file: (m.properties["tau_peak"], m.properties["mass"], m.geometry["d_body"]) for m in find_motors()}
    assert table["rs00"] == (14, 0.31, 57) and table["rs03"] == (60, 0.88, 106) and table["rs04"] == (120, 1.42, 120)
    assert table["rs05"] == (5.5, 0.191, 46) and table["rs06"] == (36, 0.621, 88) and table["rs10p"] == (42, 0.46, 57)


def test_find_motors_by_conditions():
    names = lambda motors: [m.file for m in motors]  # noqa: E731
    assert names(find_motors())[0] == "rs05" and names(find_motors(sort="-tau_peak"))[0] == "rs04"
    assert names(find_motors("tau_peak >= 20", "mass < 1")) == ["rs06", "rs10p", "rs03"]
    assert names(find_motors(tau_peak=(20, None), mass=(None, 1))) == ["rs06", "rs10p", "rs03"]
    assert names(find_motors("tau_peak>36")) == ["rs10p", "rs03", "rs04"]
    assert names(find_motors("vendor = robstride")) == names(find_motors())
    assert names(find_motors(protection="IP67")) == ["rs02_ip67"]
    assert names(find_motors("poles = 42", sort="mass")) == ["rs03", "rs04"]
    assert names(find_motors(gear_ratio=9, diameter=lambda d: d < 50)) == ["edulite05"]
    assert names(find_motors("tau_peak >= 20", sort="-torque_density"))[0] == "rs10p"
    assert find_motors("tau_peak > 1000") == []
    with pytest.raises(SpecError, match="unknown motor value torque"):
        find_motors("torque > 3")
    with pytest.raises(SpecError, match="cannot read the condition"):
        parse_condition("tau_peak about 20")
    with pytest.raises(SpecError, match="needs a number"):
        parse_condition("tau_peak > big")
    with pytest.raises(SpecError, match="cannot sort"):
        find_motors(sort="colour")


def test_find_robots_by_conditions():
    by_name = {e["name"]: e for e in find_robots()}
    assert by_name["asimpledog"]["ndof"] == 16 and by_name["asimpledog"]["motor"] == ["rs06"]
    assert by_name["go2"]["motor"] == ["generic", "rs10p"] and by_name["go2"]["kind"] == "benchmark"
    assert by_name["b2"]["motor"] == ["generic"]
    quadrupeds = [e["name"] for e in find_robots("ndof = 12", sort="mass")]
    assert quadrupeds == ["mini_cheetah", "go2", "anymal_b", "anymal_c", "spot", "b2"]
    assert [e["name"] for e in find_robots(motor="rs06")] == ["asimpledog", "motor_demo"]
    assert [e["name"] for e in find_robots(motor="rs10p")] == ["go2"]
    assert [e["name"] for e in find_robots("ndof=12", mass=(None, 20))] == ["go2", "mini_cheetah"]
    with pytest.raises(SpecError, match="unknown robot value legs"):
        find_robots("legs = 4")


def test_the_motor_page_knows_which_robots_use_a_motor():
    from robot_bones.catalog import motor_users
    from robot_bones.server import motors_payload

    assert motor_users() == {"rs06": ["asimpledog", "motor_demo"], "rs10p": ["go2"]}
    page = motors_payload()
    assert len(page["motors"]) == 10 and page["used_by"]["rs06"] == ["asimpledog", "motor_demo"]
    assert page["used_by"]["rs10p"] == ["go2"]
    assert [m["name"] for m in motors_payload("tau_peak>=60")["motors"]] == ["rs03", "rs04"]


def test_a_design_can_use_another_library_motor():
    dog = Design.load("asimpledog")
    big = dog.use_motor("rs06", "rs03")
    motor = big.robot.motors["rs06"]
    assert motor.label == "RobStride RS03" and motor.file == "rs03" and motor.geometry["d_body"] == 106
    assert motor.to_dict()["adapter"] == {"d": 50.0, "h": 8.0}  # the robot's disc stays
    assert big.info["mass"] == pytest.approx(20.19, abs=0.01)  # 16 heavier motors, and longer links around them
    assert big.info["mass"] > dog.info["mass"] + 16 * (0.88 - 0.621)
    assert big.params["body_len"] == pytest.approx(2 * (250 + 53 + 1))
    assert big.to_spec()["motors"]["rs06"] == {"file": "rs03", "adapter": {"d": 50, "h": 8}}

    tuned = dog.with_motor("rs06", tau_peak=40, h_adapter=6).use_motor("rs06", "rs04")
    assert tuned.motor_overrides["rs06"] == {"h_adapter": 6.0, "file": "rs04"}  # values of the old motor are dropped
    again = Design(yaml.safe_load(tuned.with_motor("rs06", tau_peak=100).to_yaml()))
    assert again.robot.motors["rs06"].properties["tau_peak"] == 100 and again.robot.motors["rs06"].file == "rs04"
    assert again.robot.motors["rs06"].geometry["h_adapter"] == 6

    saved = yaml.safe_load(var.spec_with_overrides_text("asimpledog", {}, {"rs06": {"file": "rs04"}}))
    assert saved["motors"]["rs06"] == {"file": "rs04", "adapter": {"d": 50, "h": 8}}
    with pytest.raises(SpecError, match="no motor named 'rs99'"):
        dog.use_motor("rs06", "rs99")
    with pytest.raises(SpecError, match="unknown motor 'm1'"):
        dog.use_motor("m1", "rs03")
    with pytest.raises(ValueError, match="no motor file named 'nope'"):
        _ = Design(dog.spec, motors={"rs06": {"file": "nope"}}).robot


def test_the_motors_command(capsys):
    assert main(["motors", "tau_peak>=20", "mass<1", "--sort=-torque_density"]) == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert lines[0].split()[0] == "name" and [ln.split()[0] for ln in lines[1:]] == ["rs10p", "rs03", "rs06"]
    assert main(["motors", "protection=IP67", "--json"]) == 0
    listed = json.loads(capsys.readouterr().out)
    assert [m["file"] for m in listed] == ["rs02_ip67"] and listed[0]["catalog"]["protection"] == "IP67"
    assert main(["list", "ndof=12", "mass<20"]) == 0
    assert [ln.split()[0] for ln in capsys.readouterr().out.strip().splitlines()] == ["go2", "mini_cheetah"]


def test_a_draft_robot_builds_by_name_and_stays_out_of_the_lists(my_robots, monkeypatch):
    from robot_bones.server import robots_index
    from robot_bones.spec import is_draft, list_robots, load_spec, resolve

    assert is_draft("my_arm_wrist") and not is_draft("my_arm")
    assert resolve(load_spec("my_arm_wrist")).options["wrist"]  # it still builds by name
    assert "my_arm_wrist" in list_robots() and "my_arm_wrist" not in list_robots(drafts=False)
    assert "my_arm" in [r["name"] for r in robots_index()]
    assert "my_arm_wrist" not in [r["name"] for r in robots_index()]
    assert "my_arm_wrist" not in [e["name"] for e in find_robots()]
    monkeypatch.setenv("BONES_DRAFTS", "1")
    assert "my_arm_wrist" in [r["name"] for r in robots_index()]
    assert "my_arm_wrist" in [e["name"] for e in find_robots()]
    assert "my_arm_wrist" not in [r["name"] for r in robots_index(drafts=False)]  # what the static site uses
