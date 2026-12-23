"""Helpers shared by the tests."""

import pytest

from robot_bones import resolve
from robot_bones.fusion import expected_keypoints, fusion_plan


def make_fake_export(spec, overrides=None, motor_overrides=None, joints=None):
    """What the Fusion export script would write for a design at these values."""
    plan = fusion_plan(spec, presets=False, overrides=overrides, motor_overrides=motor_overrides)
    params = {p["name"]: p["value"] for p in plan["params"]}
    params.update({a["name"]: a["value"] for a in plan["angles"]})
    for jn, v in (joints or {}).items():
        params[f"q_{jn}"] = v
    robot = resolve(spec, overrides=overrides, motor_overrides=motor_overrides, joints=joints)
    pose = {f"q_{j.name}": float(j.locked) if j.locked is not None else float(j.init) for j in robot.joints()}
    return {
        "schema": 1,
        "robot": plan["robot"],
        "active": "home",
        "rows": {"home": {"parameters": params, "keypoints": expected_keypoints(robot, pose)}},
    }


@pytest.fixture
def fake_export():
    return make_fake_export


MY_ARM = """\
# An arm with one joint, and a wrist that is built only when the option wrist is on.
name: my_arm
label: My arm
options: {floating: false, base_height: 120, wrist: false}
params:
  upper_len: {value: 200, min: 100, max: 400, desc: Length of the upper link, group: Link}
  wrist_len: {value: 80, min: 40, max: 200, desc: Length of the hand, group: Link, when: wrist}
motors:
  rs06: {file: rs06}
base:
  name: stand
  shape: {type: box, size: [120, 120, 60], pos: [0, 0, -30 - rs06_stator_len]}
  children:
    - name: shoulder
      motor: rs06
      pos: [0, 0, 0]
      z: [0, 0, 1]
      range: [-180, 180]
      link:
        name: upper
        shape: {type: auto}
        children:
          - when: wrist
            name: wrist
            motor: rs06
            out: [upper_len, 0, 60]
            z: [0, 0, 1]
            range: [-90, 90]
            link:
              name: hand
              shapes:
                - {type: capsule, p0: [0, 0, 6], p1: [wrist_len, 0, 6], r: 6}
"""
MY_ARM_WRIST = """\
# my_arm.yaml with the wrist on. It is a draft, so the lists leave it out.
extends: my_arm
name: my_arm_wrist
label: My arm with a wrist
meta: {draft: true}
options: {wrist: true}
"""


@pytest.fixture
def my_robots(tmp_path, monkeypatch):
    """A library folder of the user with two robot files: ``my_arm``, which has an optional part, and the draft
    ``my_arm_wrist``, which extends it and switches the part on."""
    monkeypatch.setenv("BONES_HOME", str(tmp_path))
    monkeypatch.delenv("BONES_DRAFTS", raising=False)
    (tmp_path / "robots").mkdir()
    (tmp_path / "robots" / "my_arm.yaml").write_text(MY_ARM, encoding="utf-8")
    (tmp_path / "robots" / "my_arm_wrist.yaml").write_text(MY_ARM_WRIST, encoding="utf-8")
    return tmp_path
