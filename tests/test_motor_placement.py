"""Motors that do not sit on their joint: motor_shift, motor_at, motor_on, and the masses that go with them."""

import copy
import math

import mujoco
import numpy as np
import pytest

from robot_bones import SpecError, build, resolve
from robot_bones.motors import generic_mass

LEG = {
    "name": "one_leg",
    "motors": {"m": {"generic": {"tau_peak": 30}}},
    "base": {
        "name": "trunk",
        "shape": {"type": "box", "size": [200, 120, 80]},
        "mass": 2.0,
        "children": [
            {
                "name": "hip",
                "motor": "m",
                "out": [0, 75, 0],
                "z": [0, 1, 0],
                "link": {
                    "name": "thigh",
                    "mass": 0.4,
                    "children": [
                        {
                            "name": "knee",
                            "motor": "m",
                            "center": [0, 0, -200],
                            "z": [0, 1, 0],
                            "link": {"name": "shank", "mass": 0.2, "foot": {"pos": [0, 0, -240], "r": 18}},
                        }
                    ],
                },
            }
        ],
    },
}
REMOTE = {"motor_at": [0, -20, 0]}  # the knee motor on the thigh, next to the hip


def leg(hip=None, knee=None, thigh=None, shank=None, motor=None):
    """The one-leg robot with extra keys on its joints, links and motor."""
    spec = copy.deepcopy(LEG)
    h = spec["base"]["children"][0]
    k = h["link"]["children"][0]
    h.update(hip or {})
    k.update(knee or {})
    h["link"].update(thigh or {})
    k["link"].update(shank or {})
    spec["motors"]["m"]["generic"].update(motor or {})
    return spec


def joint(robot, name):
    return next(j for j in robot.joints() if j.name == name)


def link(robot, name):
    return next(x for x in robot.links() if x.name == name)


def zero_pose(spec):
    b = build(resolve(spec), scene=False, floating=False)
    d = mujoco.MjData(b.model)
    mujoco.mj_forward(b.model, d)
    return b.model, d


def test_motor_shift_moves_the_motor_and_keeps_the_joint():
    a, b = joint(resolve(leg()), "hip"), joint(resolve(leg(hip={"motor_shift": -30})), "hip")
    assert np.allclose(b.p_mount, a.p_mount + a.z * -30), "the motor slides along its axis"
    assert np.allclose(b.p_link, a.p_link) and np.allclose(b.origin, [0, 75, 0]), "the child link frame stays"
    m0, d0 = zero_pose(leg())
    m1, d1 = zero_pose(leg(hip={"motor_shift": -30}))
    for name in ("hip", "knee"):
        assert np.allclose(d0.xanchor[m0.joint(name).id], d1.xanchor[m1.joint(name).id])
    assert np.isclose(m0.body_subtreemass[0], m1.body_subtreemass[0])


def test_motor_shift_takes_a_formula():
    spec = leg(hip={"out": [0, "hip_y", 0], "motor_shift": "50 - hip_y"})
    spec["params"] = {"hip_y": {"value": 75, "min": 40, "max": 120}}
    near, far = joint(resolve(spec), "hip"), joint(resolve(spec, overrides={"hip_y": 100}), "hip")
    assert np.allclose(near.p_face, far.p_face), "the motor keeps its place on the trunk"
    assert far.origin[1] == 100


def test_motor_at_puts_the_motor_on_the_parent_link():
    r = resolve(leg(knee=REMOTE))
    knee, thigh = joint(r, "knee"), link(r, "thigh")
    assert knee.remote and knee.carrier is thigh and knee in thigh.carried
    assert np.allclose(knee.p_center, [0, -20, 0]) and np.allclose(knee.p_link, [0, 0, -200])
    assert np.allclose(knee.face_in_child, 0), "a pin joint: the child frame is the joint point"

    m, d = zero_pose(leg(knee=REMOTE))
    m0, d0 = zero_pose(leg())
    j = m.joint("knee").id
    assert np.allclose(d.xanchor[j], d0.xanchor[m0.joint("knee").id]) and np.allclose(d.xaxis[j], [0, 1, 0])
    motor = generic_mass(30)
    foot = 1200.0 * 4 / 3 * math.pi * 0.018**3
    assert np.isclose(m.body("thigh").mass[0], 0.4 + motor + 0.1 * motor, atol=1e-6), (
        "the whole knee motor and the rotor of the hip motor ride on the thigh"
    )
    assert np.isclose(m.body("shank").mass[0], 0.2 + foot, atol=1e-6)
    assert np.isclose(m0.body("shank").mass[0], 0.2 + foot + 0.1 * motor, atol=1e-6)
    act = m.actuator("knee")
    assert act.trnid[0] == j and np.isclose(act.forcerange[1], 30)
    assert np.isclose(m.dof_armature[m.joint("knee").dofadr[0]], m0.dof_armature[m0.joint("knee").dofadr[0]])


def test_motor_on_names_a_link_further_up():
    spec = leg(knee={"motor_at": [0, 30, 20], "motor_on": "trunk", "motor_z": [1, 0, 0]})
    r = resolve(spec)
    knee = joint(r, "knee")
    assert knee.carrier is r.base and knee in r.base.carried and knee not in link(r, "thigh").carried
    assert np.allclose(knee.z, [1, 0, 0]) and np.allclose(knee.axis, [0, 1, 0]), "motor axis and pin axis differ"
    m, _ = zero_pose(spec)
    assert np.isclose(m.body("thigh").mass[0], 0.4 + 0.1 * generic_mass(30), atol=1e-6)


@pytest.mark.parametrize(
    "keys, message",
    [
        ({"motor_at": [0, 0, 0], "motor_shift": 5}, "motor_at or motor_shift, not both"),
        ({"motor_on": "trunk"}, "motor_on needs motor_at"),
        ({"motor_z": [1, 0, 0]}, "motor_z needs motor_at"),
        ({"motor_at": [0, 0, 0], "motor_on": "shank"}, "shank"),
    ],
)
def test_wrong_motor_keys_say_what_is_wrong(keys, message):
    with pytest.raises(SpecError, match=message):
        resolve(leg(knee=keys))


def test_link_com_centres_the_structural_mass():
    """Moving `com` by a vector moves the link's centre of mass by that vector times structure mass / link mass."""
    com_a, com_b = np.array([10.0, -15.0, -60.0]), np.array([-5.0, 20.0, -120.0])
    ma, _ = zero_pose(leg(thigh={"com": com_a.tolist()}, knee=REMOTE))
    mb, _ = zero_pose(leg(thigh={"com": com_b.tolist()}, knee=REMOTE))
    total = ma.body("thigh").mass[0]
    assert np.isclose(total, mb.body("thigh").mass[0])
    moved = (ma.body("thigh").ipos - mb.body("thigh").ipos) * 1000.0 * total
    assert np.allclose(moved, 0.4 * (com_a - com_b), atol=1e-3)


def test_foot_mass_and_generic_mass_are_taken_from_the_file():
    spec = leg(shank={"foot": {"pos": [0, 0, -240], "r": 18, "mass": 0.05}}, motor={"mass": 0.9}, knee=REMOTE)
    heavy, plain = joint(resolve(spec), "knee").motor, joint(resolve(leg()), "knee").motor
    assert heavy.properties["mass"] == 0.9 and heavy.geometry["d_body"] > plain.geometry["d_body"]
    assert heavy.armature == plain.armature, "the armature follows the torque, not the mass"
    m, _ = zero_pose(spec)
    assert np.isclose(m.body("shank").mass[0], 0.2 + 0.05, atol=1e-6)
    assert np.isclose(m.body("thigh").mass[0], 0.4 + 0.9 + 0.09, atol=1e-6)
