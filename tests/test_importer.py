"""The importer on a small leg written here: motors sized from the torque, motors taken from the library,
and joints that keep the damping of the source joints."""

import mujoco
import numpy as np
import pytest

from robot_bones import SpecError, build, load_motor, load_spec, resolve
from robot_bones.cli import main
from robot_bones.importer import import_model
from robot_bones.urdf import actuator_table, to_urdf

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


def _damping(m):
    return {m.joint(j).name: float(m.dof_damping[m.jnt_dofadr[j]]) for j in range(m.njnt) if m.jnt_type[j] == 3}


def _with_damping(tmp_path, xml, **options):
    src = tmp_path / "model.xml"
    src.write_text(xml, encoding="utf-8")
    path = import_model(src, "model", out_dir=tmp_path / "robots", skin=False, **options)
    return path.read_text(encoding="utf-8"), build(resolve(load_spec(path)), scene=False)


DAMPED = LEG.replace('name="hip" axis', 'name="hip" damping="1.5" axis')


def test_import_leaves_the_damping_to_the_motors(tmp_path):
    """Without the option the file has no damping lines, and each joint has the damping of its motor."""
    text, b = _with_damping(tmp_path, DAMPED)
    assert "damping" not in text
    assert _damping(b.model) == pytest.approx({"hip": 0.002 * 30, "knee": 0.002 * 40})


def test_import_keeps_the_damping_of_the_source_joints(tmp_path):
    """``damping="source"`` writes the damping of each source joint, also where it is zero."""
    text, b = _with_damping(tmp_path, DAMPED, damping="source")
    assert text.count("damping: 1.5") == 1 and text.count("damping: 0\n") == 1
    assert _damping(b.model) == {"hip": 1.5, "knee": 0.0}
    # the URDF and the actuator table carry the same numbers; the servo gains stay those of the motors
    assert '<dynamics damping="1.5"' in to_urdf(b)
    table = actuator_table(b)["joints"]
    assert table["hip"]["joint_damping"] == 1.5 and table["knee"]["joint_damping"] == 0.0
    assert table["hip"]["damping"] == pytest.approx(0.071 * 30)
    with pytest.raises(ValueError, match="damping"):
        _with_damping(tmp_path, DAMPED, damping="none")


def test_limbs_with_different_damping_keep_their_own(tmp_path):
    """Two mirrored legs share their parameters only where the damping is the same too."""
    leg = LEG[LEG.index('      <body name="thigh"') : LEG.index("    </body>\n  </worldbody>")]
    other = leg.replace('pos="0.1 0.1 0"', 'pos="0.1 -0.1 0"')
    for name in ("thigh", "hip", "shank", "knee", "foot"):
        other = other.replace(f'name="{name}"', f'name="{name}_r"')
    drive = '    <motor joint="hip_r" forcerange="-30 30" ctrlrange="-30 30"/>\n'
    drive += '    <motor joint="knee_r" forcerange="-40 40" ctrlrange="-40 40"/>\n'
    two = LEG.replace(leg, leg + other).replace("  </actuator>", drive + "  </actuator>")
    same = two.replace(' axis="0 1 0" range="-60 60"', ' damping="1" axis="0 1 0" range="-60 60"')
    apart = same.replace('name="hip_r" damping="1"', 'name="hip_r" damping="2"')
    text, b = _with_damping(tmp_path, same, damping="source")
    assert _damping(b.model) == {"hip": 1.0, "knee": 0.0, "hip_r": 1.0, "knee_r": 0.0}
    text_apart, b = _with_damping(tmp_path, apart, damping="source")
    assert _damping(b.model) == {"hip": 1.0, "knee": 0.0, "hip_r": 2.0, "knee_r": 0.0}
    assert text.count("damping:") < text_apart.count("damping:"), "the two legs no longer share one description"


def test_a_joint_in_a_robot_file_can_state_its_damping(tmp_path):
    src = tmp_path / "leg.xml"
    src.write_text(LEG, encoding="utf-8")
    spec = load_spec(import_model(src, "leg", out_dir=tmp_path / "robots", skin=False))
    spec["base"]["children"][0]["damping"] = 0.75
    assert _damping(build(resolve(spec), scene=False).model) == pytest.approx({"hip": 0.75, "knee": 0.002 * 40})


def test_import_command_takes_the_damping_option(tmp_path, monkeypatch):
    monkeypatch.setenv("BONES_HOME", str(tmp_path / "home"))
    src = tmp_path / "leg.xml"
    src.write_text(DAMPED, encoding="utf-8")
    assert main(["import", str(src), "damped_leg", "--no-skin", "--damping", "source"]) == 0
    assert "damping: 1.5" in (tmp_path / "home" / "robots" / "damped_leg.yaml").read_text(encoding="utf-8")


def _gains(m):
    out = {}
    for a in range(m.nu):
        joint = m.joint(m.actuator_trnid[a, 0]).name
        out[f"{joint} kp"], out[f"{joint} kd"] = float(m.actuator_gainprm[a, 0]), float(-m.actuator_biasprm[a, 2])
    return out


def test_servo_gain_multiplies_the_gains_the_motors_give(tmp_path):
    """The motors give kp = 1.43 * tau_peak and kd = 0.071 * tau_peak. The option ``servo_gain`` multiplies both.
    A joint that states its own ``kp`` and ``kd`` keeps them."""
    rule = {"hip kp": 1.43 * 30, "hip kd": 0.071 * 30, "knee kp": 1.43 * 40, "knee kd": 0.071 * 40}
    spec, _, m = _import(tmp_path)
    assert "servo_gain" not in (tmp_path / "robots" / "leg.yaml").read_text(encoding="utf-8")
    assert _gains(m) == pytest.approx(rule)
    spec, _, m = _import(tmp_path, servo_gain=3)
    assert spec["options"]["servo_gain"] == 3
    assert _gains(m) == pytest.approx({k: 3 * v for k, v in rule.items()})
    spec["base"]["children"][0].update(kp=100, kd=5)
    stated = {"hip kp": 100, "hip kd": 5, "knee kp": 3 * 1.43 * 40, "knee kd": 3 * 0.071 * 40}
    assert _gains(build(resolve(spec), scene=False).model) == pytest.approx(stated)
    with pytest.raises(ValueError, match="servo_gain"):
        _import(tmp_path, servo_gain=0)
    with pytest.raises(SpecError, match="servo_gain"):
        resolve(spec, options={"servo_gain": -1})


def test_import_command_takes_the_servo_gain_option(tmp_path, monkeypatch):
    monkeypatch.setenv("BONES_HOME", str(tmp_path / "home"))
    src = tmp_path / "leg.xml"
    src.write_text(LEG, encoding="utf-8")
    assert main(["import", str(src), "leg", "--no-skin", "--servo-gain", "2.5"]) == 0
    assert "servo_gain: 2.5" in (tmp_path / "home" / "robots" / "leg.yaml").read_text(encoding="utf-8")


SOURCE_DAMPING = {"go2": 2.0, "b2": 1.0, "anymal_b": 1.0, "anymal_c": 1.0, "tron1": 0.01}


def test_spot_is_the_benchmark_robot_with_a_servo_gain():
    names = [*SOURCE_DAMPING, "mini_cheetah", "spot", "g1", "ur5e"]
    gains = {n: load_spec(n).get("options", {}).get("servo_gain", 1) for n in names}
    assert {n: g for n, g in gains.items() if g != 1} == {"spot": 3}


@pytest.mark.parametrize("name", [*SOURCE_DAMPING, "mini_cheetah", "spot", "g1", "ur5e"])
def test_benchmark_robots_keep_the_joint_damping_their_sources_state(name):
    """Five sources state a joint damping, and those robots carry it. The other four take the damping of the motors."""
    robot = resolve(load_spec(name))
    damping = _damping(build(robot, scene=False).model)
    if name in SOURCE_DAMPING:
        assert set(damping.values()) == {SOURCE_DAMPING[name]}
    else:
        assert all(j.damping is None for j in robot.joints())
        assert damping == pytest.approx({j.name: j.motor.properties["damping"] for j in robot.joints()})


def _along_axis(robot, name):
    """How far the motor centre of joint ``name`` lies, along its axis, from the plane of the joint point of the
    link that carries it (mm)."""
    j = next(j for j in robot.joints() if j.name == name)
    return float(j.p_center @ j.z)


def test_import_can_centre_the_motors_on_their_links(tmp_path):
    """The thigh of this source carries its mass 30 mm to one side. ``slide="mass"`` moves the knee motor that way
    until the thigh balances where the source's does; ``slide="link"`` centres the motor on the thigh."""
    src = tmp_path / "side.xml"
    src.write_text(LEG.replace('fromto="0 0 0 0 0 -0.2" size="0.02"', 'fromto="0 .03 0 0 .03 -0.2" size="0.02"'))

    def knee_of(**options):
        robot = resolve(load_spec(import_model(src, "side", out_dir=tmp_path / "robots", skin=False, **options)))
        return next(j for j in robot.joints() if j.name == "knee"), build(robot, scene=False).model

    knee, m = knee_of(slide="link")
    assert float(knee.p_center @ knee.z) == pytest.approx(0.0, abs=0.06)
    assert knee.shift == pytest.approx(knee.motor.total_len / 2.0, abs=0.06)
    assert float(m.body_mass.sum()) == pytest.approx(5.35, abs=0.002)
    # the thigh's own mass makes up for it as far as the box around the source link lets it be centred
    assert float(m.body("thigh").ipos[1]) == pytest.approx(0.03, abs=0.006)
    knee, m = knee_of()
    assert float(knee.p_center[1]) > 5.0
    assert float(m.body("thigh").ipos[1]) == pytest.approx(0.03, abs=0.001)
    with pytest.raises(ValueError, match="slide"):
        knee_of(slide="centre")


def test_import_command_takes_the_slide_option(tmp_path, monkeypatch):
    monkeypatch.setenv("BONES_HOME", str(tmp_path / "home"))
    src = tmp_path / "leg.xml"
    src.write_text(LEG, encoding="utf-8")
    assert main(["import", str(src), "leg", "--no-skin", "--slide", "link"]) == 0
    robot = resolve(load_spec(tmp_path / "home" / "robots" / "leg.yaml"))
    assert _along_axis(robot, "knee") == pytest.approx(0.0, abs=0.06)


def test_ur5e_has_each_motor_in_the_end_of_the_link_that_carries_it():
    """The arm is built from joint modules. Every motor past the base is centred where its link reaches the axis,
    and the upper arm, between two parallel axes 131 mm apart along them, is a rod square to both."""
    robot = resolve(load_spec("ur5e"))
    for j in robot.joints():
        if j.name != "shoulder_pan_joint":
            assert _along_axis(robot, j.name) == pytest.approx(0.0, abs=0.06), j.name
    upper = next(x for x in robot.links() if x.name == "upper_arm_link")
    rod = next(p for p in upper.prims if p["tag"] == "limb_0")
    stub = next(p for p in upper.prims if p["tag"] == "limb_stub_0")
    elbow = upper.joints[0]
    # the rod ends on the mounting face, one flange height from the plane of the upper arm's own joint point
    assert abs(float((rod["p1"] - rod["p0"]) @ elbow.z)) == pytest.approx(elbow.motor.geometry["h_flange"])
    assert float(np.linalg.norm(np.cross(stub["p1"] - stub["p0"], elbow.z))) < 1e-6
