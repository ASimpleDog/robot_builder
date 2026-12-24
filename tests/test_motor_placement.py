"""A motor slid along its joint axis (motor_shift), and the masses a robot file can state: link com, foot, motor."""

import copy

import mujoco
import numpy as np

from robot_bones import build, resolve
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


def test_motor_shift_leaves_the_masses_on_their_links():
    """Slid or not, the stator is part of the parent link and the output flange part of the child link."""
    motor = generic_mass(30)
    m0, d0 = zero_pose(leg())
    m, d = zero_pose(leg(knee={"motor_shift": 40}))
    for model in (m0, m):
        assert np.isclose(model.body("thigh").mass[0], 0.4 + 0.9 * motor + 0.1 * motor, atol=1e-6), (
            "the stator of the knee motor and the output flange of the hip motor ride on the thigh"
        )
    j = m.joint("knee").id
    assert np.allclose(d.xanchor[j], d0.xanchor[m0.joint("knee").id]) and np.allclose(d.xaxis[j], [0, 1, 0])
    assert (m.body("thigh").ipos - m0.body("thigh").ipos)[1] > 0.01, "the thigh's centre of mass follows the stator"
    act = m.actuator("knee")
    assert act.trnid[0] == j and np.isclose(act.forcerange[1], 30)


def test_link_com_centres_the_structural_mass():
    """Moving `com` by a vector moves the link's centre of mass by that vector times structure mass / link mass."""
    com_a, com_b = np.array([10.0, -15.0, -60.0]), np.array([-5.0, 20.0, -120.0])
    ma, _ = zero_pose(leg(thigh={"com": com_a.tolist()}))
    mb, _ = zero_pose(leg(thigh={"com": com_b.tolist()}))
    total = ma.body("thigh").mass[0]
    assert np.isclose(total, mb.body("thigh").mass[0])
    moved = (ma.body("thigh").ipos - mb.body("thigh").ipos) * 1000.0 * total
    assert np.allclose(moved, 0.4 * (com_a - com_b), atol=1e-3)


def test_foot_mass_and_generic_mass_are_taken_from_the_file():
    spec = leg(shank={"foot": {"pos": [0, 0, -240], "r": 18, "mass": 0.05}}, motor={"mass": 0.9})
    heavy, plain = joint(resolve(spec), "knee").motor, joint(resolve(leg()), "knee").motor
    assert heavy.properties["mass"] == 0.9 and heavy.geometry["d_body"] > plain.geometry["d_body"]
    assert heavy.armature == plain.armature, "the armature follows the torque, not the mass"
    m, _ = zero_pose(spec)
    assert np.isclose(m.body("shank").mass[0], 0.2 + 0.05 + 0.09, atol=1e-6), "structure, foot, knee output flange"
    assert np.isclose(m.body("thigh").mass[0], 0.4 + 0.81 + 0.09, atol=1e-6), "structure, knee stator, hip flange"


def rod_of(robot, name, shapes="prims"):
    """End points of the rod and of the stub at the knee of link ``name``: drawn shapes, or those with the mass."""
    by_tag = {p["tag"]: p for p in getattr(link(robot, name), shapes)}
    rod = by_tag["limb_0" if shapes == "prims" else "rod_0"]
    stub = by_tag.get("limb_stub_0" if shapes == "prims" else "rod_0_stub")
    return rod["p0"], rod["p1"], stub


def test_a_link_between_parallel_axes_runs_square_to_them():
    """The knee axis is parallel to the hip axis. A knee joint point that lies 60 mm along the axis leaves the
    rod of the thigh in the plane of the hip's joint point, and a stub along the knee axis covers the 60 mm."""
    flat = resolve(leg(thigh={"shape": {"type": "ball_rod"}}, knee={"center": [0, 0, -200]}))
    off = resolve(leg(thigh={"shape": {"type": "ball_rod"}}, knee={"center": [0, 60, -200]}))
    for shapes in ("prims", "mass_prims"):
        p0, p1, stub = rod_of(flat, "thigh", shapes)
        q0, q1, stub_off = rod_of(off, "thigh", shapes)
        assert stub is None
        assert np.allclose(q0, p0) and np.allclose(q1, p1), "the rod stays where it is without the offset"
        assert np.allclose(stub_off["p0"], q1) and np.allclose(stub_off["p1"] - stub_off["p0"], [0, 60, 0])
    # the masses and the joint are those the file gives: only the shape of the thigh differs
    m, d = zero_pose(leg(thigh={"shape": {"type": "ball_rod"}}, knee={"center": [0, 60, -200]}))
    assert np.allclose(d.xanchor[m.joint("knee").id] - d.xanchor[m.joint("hip").id], [0, 0.06, -0.2], atol=1e-9)
    assert float(m.body_mass.sum()) == float(zero_pose(leg(thigh={"shape": {"type": "ball_rod"}}))[0].body_mass.sum())


def test_a_small_offset_and_a_crossing_axis_leave_the_rod_as_it_is():
    """Under 0.5 mm along the axis the rod runs to the joint point, and so it does to a motor across its axis."""
    near = resolve(leg(thigh={"shape": {"type": "ball_rod"}}, knee={"center": [0, 0.4, -200]}))
    p0, p1, stub = rod_of(near, "thigh")
    assert stub is None and p1[1] - p0[1] != 0
    across = resolve(leg(thigh={"shape": {"type": "ball_rod"}}, knee={"center": [0, 60, -200], "z": [1, 0, 0]}))
    p0, p1, stub = rod_of(across, "thigh")
    assert stub is None and np.allclose(p1, joint(across, "knee").p_mount)
