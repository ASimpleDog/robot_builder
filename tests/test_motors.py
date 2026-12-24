"""The motor description (three cylinders) and what a robot adds to it."""

import numpy as np
import pytest
import yaml

from robot_bones import Design, SpecError
from robot_bones.motors import GEOM_KEYS, load_motor_file, resolve_motors
from robot_bones.shapes import resolve_shapes
from robot_bones.spec import MOTORS_DIR, load_spec, resolve


def test_a_motor_is_three_cylinders():
    motor = load_motor_file(MOTORS_DIR / "rs06.yaml")
    assert GEOM_KEYS == ["d_body", "h_body", "d_back", "h_back", "d_flange", "h_flange"]
    assert list(motor.to_dict()["geometry"]) == GEOM_KEYS
    assert motor.to_dict()["adapter"] == {"d": 0.0, "h": 0.0}
    assert motor.out_offset == motor.geometry["h_flange"] == 1.5
    assert "note" not in motor.to_dict()


def test_the_adapter_disc_belongs_to_the_robot(tmp_path):
    design = Design.load("asimpledog")
    assert design.robot.motors["rs06"].to_dict()["adapter"] == {"d": 50.0, "h": 8.0}
    assert Design.load("motor_demo").robot.motors["rs06"].to_dict()["adapter"] == {"d": 0.0, "h": 0.0}
    assert design.info["mass"] == pytest.approx(15.703, abs=2e-3)

    (tmp_path / "old.yaml").write_text(
        "name: old\ngeometry: {d_body: 80, h_body: 30, d_flange: 30, h_flange: 2, h_adapter: 8}\n"
    )
    with pytest.raises(ValueError, match="h_adapter are not motor dimensions.*robot file"):
        load_motor_file(tmp_path / "old.yaml")
    with pytest.raises(ValueError, match="adapter takes d and h, not t"):
        resolve_motors({"m": {"file": "rs06", "adapter": {"d": 50, "t": 8}}}, MOTORS_DIR)

    # a change of the disc is saved beside the motor, not in its geometry
    thicker = design.with_motor("rs06", h_adapter=10.0, d_body=90.0)
    entry = yaml.safe_load(thicker.to_yaml())["motors"]["rs06"]
    assert entry["adapter"] == {"d": 50, "h": 10.0} and entry["geometry"] == {"d_body": 90.0}


def test_the_trunk_follows_the_hips():
    design = Design.load("asimpledog")
    assert design.params["body_len"] == 590.0 and design.params["body_width"] == 223.0
    longer = design.set(hip_x=300.0)
    assert longer.params["body_len"] == 690.0
    assert design.with_motor("rs06", d_body=100.0).params["body_len"] == 602.0
    assert design.set(body_end=20.0).params["body_len"] == 628.0
    with pytest.raises(SpecError, match="body_len"):
        design.sample(1, only=["body_len"])


@pytest.mark.parametrize("style", ["bone", "line"])
def test_rods_run_from_the_output_flange_to_the_mounting_face(style):
    """A rod starts at the centre of the face that drives the link and ends at the centre of the mounting face of
    the motor it carries, or at the foot. In the style ``bone`` it turns once on the way where the two faces are not
    parallel: the first piece lies in the driving face, the second in the mounting face, at a right angle."""
    robot = resolve(load_spec("asimpledog"), options={"link_style": style})
    resolve_shapes(robot)
    rods = turns = 0
    for link in robot.links():
        if link.driven_by is None:
            continue
        start, z = link.driven_by.face_in_child, link.driven_by.z
        ends = [(j.p_mount, j.z) for j in link.joints] + (
            [(np.asarray(link.foot["pos"], float), None)] if link.foot else []
        )
        drawn = [p for p in link.prims if p["kind"] == "capsule"]
        for end, axis in ends:
            first = drawn.pop(0)
            assert np.allclose(first["p0"], start), link.name
            if first["tag"].endswith("_a"):
                second = drawn.pop(0)
                u, v = first["p1"] - first["p0"], second["p1"] - second["p0"]
                assert style == "bone" and np.allclose(first["p1"], second["p0"]) and np.allclose(second["p1"], end)
                assert abs(np.dot(u, z)) < 1e-9 and abs(np.dot(v, axis)) < 1e-9 and abs(np.dot(u, v)) < 1e-9, link.name
                turns += 1
            else:
                assert np.allclose(first["p1"], end), link.name
            rods += 1
        assert not drawn, link.name
    assert rods == 16 and turns == (12 if style == "bone" else 0)
