"""The importer on a small leg written here: motors sized from the torque, and motors taken from the library."""

import mujoco
import pytest

from robot_bones import build, load_motor, load_spec, resolve
from robot_bones.importer import import_model

LEG = """
<mujoco model="leg">
  <worldbody>
    <body name="trunk" pos="0 0 0.5">
      <freejoint/>
      <geom type="box" size="0.15 0.08 0.04" mass="4"/>
      <body name="thigh" pos="0.1 0.1 0">
        <joint name="hip" axis="0 1 0" range="-60 60"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="1.0"/>
        <body name="shank" pos="0 0 -0.2">
          <joint name="knee" axis="0 1 0" range="-150 -30"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.015" mass="0.3"/>
          <geom name="foot" type="sphere" pos="0 0 -0.2" size="0.02" mass="0.05"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor joint="hip" forcerange="-30 30" ctrlrange="-30 30"/>
    <motor joint="knee" forcerange="-40 40" ctrlrange="-40 40"/>
  </actuator>
</mujoco>
"""


def _import(tmp_path, **options):
    src = tmp_path / "leg.xml"
    src.write_text(LEG, encoding="utf-8")
    path = import_model(src, "leg", out_dir=tmp_path / "robots", skin=False, **options)
    robot = resolve(load_spec(path))
    return load_spec(path), robot, build(robot, scene=False).model


def test_import_sizes_motors_from_the_torque(tmp_path):
    spec, robot, m = _import(tmp_path)
    by_joint = {j.name: j.motor.name for j in robot.joints()}
    assert by_joint["hip"] == "m30" and by_joint["knee"].startswith("m40")
    assert {name: entry["generic"]["tau_peak"] for name, entry in spec["motors"].items()} == {
        "m30": 30,
        by_joint["knee"]: 40,
    }
    assert m.actuator_forcerange.tolist() == [[-30.0, 30.0], [-40.0, 40.0]]
    assert float(m.body_mass.sum()) == pytest.approx(5.35, abs=0.002)


def test_import_takes_a_motor_from_the_library(tmp_path):
    """A joint named in ``motors`` gets the library motor as it is: its torque, its mass and its size."""
    spec, robot, m = _import(tmp_path, motors={"knee": "rs10p"})
    rs10p = load_motor("rs10p")
    assert spec["motors"] == {"m30": {"generic": {"tau_peak": 30}}, "rs10p": {"file": "rs10p"}}
    knee = next(j for j in robot.joints() if j.name == "knee")
    assert knee.motor.name == "rs10p"
    assert knee.motor.properties["mass"] == rs10p.properties["mass"]
    assert knee.motor.geometry == rs10p.geometry
    peak = rs10p.properties["tau_peak"]
    assert m.actuator_forcerange[m.actuator("knee").id].tolist() == [-peak, peak]
    assert m.actuator_forcerange[m.actuator("hip").id].tolist() == [-30.0, 30.0]
    # the links still weigh what the source says, and the joints stay where the source has them
    assert float(m.body_mass.sum()) == pytest.approx(5.35, abs=0.002)
    assert spec["meta"]["compare"]["max_joint_err_mm"] == 0
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    below = d.xanchor[m.joint("knee").id] - d.xanchor[m.joint("hip").id]
    assert below.tolist() == pytest.approx([0.0, 0.0, -0.2], abs=1e-6)


def test_go2_has_a_library_motor_on_its_knees():
    robot = resolve(load_spec("go2"))
    motors = {j.name: j.motor.name for j in robot.joints()}
    assert {motors[k] for k in motors if k.endswith("calf_joint")} == {"rs10p"}
    assert {motors[k] for k in motors if not k.endswith("calf_joint")} == {"m24"}
