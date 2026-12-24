"""Run with:  python -m pytest -q"""

import math

import mujoco
import numpy as np
import pytest

from robot_bones import SpecError, build, keypoints, list_robots, load_spec, resolve
from robot_bones.importer import compare
from robot_bones.motors import generic_motor
from robot_bones.spec import ROBOTS_DIR
from robot_bones.terrain import TYPES, generate


def kp_mm(name, zero=False, **kw):
    """Key points in mm relative to the base. ``zero`` evaluates them with every joint at 0 instead of the home pose."""
    b = build(resolve(load_spec(name), **kw), scene=False, floating=False)
    base = np.array([0, 0, b.base_height])
    q = np.zeros(b.model.nq) if zero else None
    return {k: (v - base) * 1000 for k, v in keypoints(b, q).items()}, b


def test_motor_keypoints_rs06():
    """The three key points sit on one line: back, mounting face (origin), output face."""
    kp, b = kp_mm("motor_demo")
    m = b.robot.motors["rs06"].geometry
    assert np.allclose(kp["motor_mount"], [0, 0, 0], atol=1e-6)
    assert np.allclose(kp["motor_out"], [0, 0, m["h_flange"]], atol=1e-6)
    assert np.allclose(kp["motor_back"], [0, 0, -(m["h_body"] + m["h_back"])], atol=1e-6)


def test_asimpledog_matches_leg_v2():
    """Numbers from the printable leg v2 and the URDF: output faces of the four motors of one leg."""
    kp, b = kp_mm("asimpledog", zero=True)
    assert np.allclose(kp["FL_hfe_out"], [250, 113, 0], atol=1e-3)
    assert np.allclose(kp["FL_haa_out"], [186, 194, 0], atol=1e-3)
    assert np.allclose(kp["FL_hr_out"], [250, 194, -26], atol=1e-3)
    assert np.allclose(kp["FL_kfe_out"], [250, 180.3, -196.5], atol=1e-3)
    assert np.allclose(kp["RR_kfe_out"], [-250, -180.3, -196.5], atol=1e-3)
    assert b.info["ndof"] == 16
    assert 14.0 < b.info["mass"] < 17.0


def test_motor_edit_moves_only_what_it_should():
    """Making the flange stand prouder moves the output point and nothing behind the mounting face."""
    a, _ = kp_mm("motor_demo")
    c, _ = kp_mm("motor_demo", motor_overrides={"rs06": {"h_flange": 5.0}})
    assert np.allclose(a["motor_mount"], c["motor_mount"]) and np.allclose(a["motor_back"], c["motor_back"])
    assert np.allclose(c["motor_out"] - a["motor_out"], [0, 0, 3.5], atol=1e-6)


def test_presets_lock_hr():
    r = resolve(load_spec("asimpledog"), preset="circular_030")
    b = build(r, scene=False)
    assert b.info["ndof"] == 12
    assert {j.name: j.locked for j in r.joints() if j.locked is not None} == {
        "FL_hr": 30,
        "FR_hr": -30,
        "RL_hr": 30,
        "RR_hr": -30,
    }


@pytest.mark.parametrize("name", list_robots())
def test_every_spec_builds_and_stands(name):
    r = resolve(load_spec(name))
    b = build(r)
    m, d = b.model, mujoco.MjData(b.model)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    assert np.isfinite(d.qpos).all()
    if r.options["floating"]:
        low = min(
            d.geom_xpos[g, 2] - m.geom_size[g, 0]
            for g in range(m.ngeom)
            if m.geom_contype[g] & 1 and m.geom_bodyid[g] > 0
        )
        assert abs(low) < 1e-4, "lowest foot should touch the ground in the home pose"


@pytest.mark.parametrize("name", list_robots())
def test_geoms_joints_links_and_sites_have_names_of_their_own(name):
    """MuJoCo keeps names per kind of object, so a geom and a joint may share one. A USD conversion puts them in
    one namespace and renames one of the two, and then a joint is not found under its name."""
    m = build(resolve(load_spec(name)), scene=False).model
    kinds = {"geom": m.ngeom, "joint": m.njnt, "body": m.nbody, "site": m.nsite}
    seen = {}
    for kind, count in kinds.items():
        for i in range(count):
            n = mujoco.mj_id2name(m, getattr(mujoco.mjtObj, f"mjOBJ_{kind.upper()}"), i)
            if n:
                seen.setdefault(n, []).append(kind)
    assert {n: k for n, k in seen.items() if len(k) > 1} == {}


@pytest.mark.parametrize("name", ["asimpledog", "go2", "b2", "anymal_b", "anymal_c", "mini_cheetah", "spot"])
def test_quadrupeds_hold_their_home_pose(name):
    """With every servo target at the home pose a quadruped stays up for 3 s on flat ground: the base sinks less
    than 4 cm and nothing but the feet touches the ground. Spot stands on about twice the share of its peak torques
    that the others need, and has ``servo_gain: 3`` for it."""
    b = build(resolve(load_spec(name)), scene=True)
    m, d = b.model, mujoco.MjData(b.model)
    d.qpos[:] = b.home_qpos()
    d.ctrl[:] = [d.qpos[m.jnt_qposadr[m.actuator_trnid[a, 0]]] for a in range(m.nu)]
    mujoco.mj_forward(m, d)
    z0, touched = float(d.qpos[2]), set()
    for _ in range(round(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
        for c in d.contact[: d.ncon]:
            for g in (c.geom1, c.geom2):
                if m.geom_bodyid[g] > 0 and not m.geom(g).name.endswith("_foot"):
                    touched.add(m.geom(g).name)
    assert touched == set()
    assert z0 - float(d.qpos[2]) < 0.04


@pytest.mark.parametrize("name", [n for n in list_robots() if (load_spec(n).get("meta") or {}).get("source_joints")])
def test_benchmark_axes_match_source(name):
    """Every joint axis of an imported robot is where the source model has it."""
    c = compare(ROBOTS_DIR / f"{name}.yaml")
    assert c["max_joint_err_mm"] < 0.05
    assert c["max_axis_err_deg"] < 0.6
    src = load_spec(name)["meta"]["compare"]
    assert c["ndof"] == src["ndof_src"]


@pytest.mark.parametrize("name", [n for n in list_robots() if (load_spec(n).get("meta") or {}).get("compare")])
def test_benchmark_mass_matches_source(name):
    c = load_spec(name)["meta"]["compare"]
    b = build(resolve(load_spec(name)), scene=False)
    assert abs(b.info["mass"] - c["mass_src"]) < 0.02, "total mass within 20 g of the source model"
    # the largest offset is Mini Cheetah's 64 g shank: its source puts the centre of mass 8 mm below the sole
    assert c["max_com_err_mm"] < 40


@pytest.mark.parametrize("name", [n for n in list_robots() if (load_spec(n).get("meta") or {}).get("source_joints")])
def test_every_motor_sits_on_its_joint(name):
    """The stator is on the parent link, the rotor on the child link, and both are centred on the joint axis."""
    r = resolve(load_spec(name))
    b = build(r, scene=False, floating=False)
    m, d = b.model, mujoco.MjData(b.model)
    mujoco.mj_forward(m, d)
    for j in r.joints():
        anchor, axis = d.xanchor[m.joint(j.name).id] * 1000.0, d.xaxis[m.joint(j.name).id]
        rot = d.xmat[m.body(j.parent.name).id].reshape(3, 3)
        for p in (j.p_mount, j.p_back):
            off = rot @ p + d.xpos[m.body(j.parent.name).id] * 1000.0 - anchor
            assert np.linalg.norm(off - axis * (axis @ off)) < 1e-6, f"{j.name}: the motor is off its joint axis"
        assert abs(abs(float(axis @ (rot @ j.z))) - 1.0) < 1e-9, f"{j.name}: the motor axis is the joint axis"


@pytest.mark.parametrize("name, knee", [("go2", "FL_calf_joint"), ("b2", "FL_calf_joint")])
def test_leg_rods_lie_in_one_plane(name, knee):
    """The rods of the upper and the lower leg lie in one plane across the hip pitch axis. The upper rod ends on the
    mounting face of the knee motor and the lower one starts on its output face, one flange height further."""
    r = resolve(load_spec(name))
    b = build(r, scene=False, floating=False)
    m, d = b.model, mujoco.MjData(b.model)
    mujoco.mj_forward(m, d)
    j = next(x for x in r.joints() if x.name == knee)
    axis = d.xaxis[m.joint(j.parent.driven_by.name).id]
    across = []
    for part in (j.parent, j.child):
        rot = d.xmat[m.body(part.name).id].reshape(3, 3)
        pos = d.xpos[m.body(part.name).id] * 1000.0
        rods = [p for p in part.prims if p["role"] == "limb" and "stub" not in p["tag"]]  # a stub runs along the axis
        assert rods, f"{part.name} has a rod"
        for p in rods:
            across += [float(axis @ (rot @ p["p0"] + pos)), float(axis @ (rot @ p["p1"] + pos))]
    spread = max(across) - min(across)
    assert spread < j.motor.out_offset + 0.5, f"rod ends spread {spread:.1f} mm across the leg"


def test_generic_motor_scales_with_torque():
    a, b = generic_motor("a", 10), generic_motor("b", 80)
    assert b.properties["mass"] > a.properties["mass"] and b.geometry["d_body"] > a.geometry["d_body"]
    assert math.isclose(a.properties["mass"], 0.0653 * 10**0.666, rel_tol=1e-9)


@pytest.mark.parametrize("kind", TYPES + ["curriculum"])
def test_terrain_start_pad_is_flat_at_zero(kind):
    h, info = generate({"type": kind, "difficulty": 0.7, "seed": 3})
    res = info["cfg"]["resolution"]
    cx = int(round((info["size"][0] / 2 - info["origin"][0]) / res))
    cy = int(round((info["size"][1] / 2 - info["origin"][1]) / res))
    pad = h[cy - 4 : cy + 4, cx - 4 : cx + 4]
    assert np.allclose(pad, 0.0, atol=1e-9)


def test_robot_stays_up_on_terrain():
    b = build(resolve(load_spec("asimpledog")), terrain={"type": "stairs_up", "difficulty": 0.5})
    m, d = b.model, mujoco.MjData(b.model)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    z0 = d.qpos[2]
    for _ in range(500):
        mujoco.mj_step(m, d)
    assert abs(d.qpos[2] - z0) < 0.03  # the knees sag about 2 cm under the default servo gains
    assert d.xmat[1][8] > math.cos(math.radians(3))


def test_asimpledog_matches_reference_model():
    """Joint limits and standing poses of the reference MuJoCo models (hip height 0.35 m)."""
    r = resolve(load_spec("asimpledog"))
    rng = {j.name: j.range for j in r.joints()}
    assert rng["FL_haa"] == (-40.0, 220.0) and rng["RR_haa"] == (-40.0, 220.0)
    assert rng["FR_haa"] == (-220.0, 40.0) and rng["RL_haa"] == (-220.0, 40.0)  # mirrored legs, same axis direction
    assert rng["FL_hfe"] is None and rng["FL_kfe"] == (-135.0, 135.0)
    home = {
        "circular_000": (53.53, -0.39, -84.35),
        "circular_090": (0.36, 48.69, -84.87),
        "knees_axial_inward": (48.69, -0.39, -84.87),
        "knees_radial_outward": (-36.11, 35.11, -84.87),
    }
    for preset, (hfe, haa, kfe) in home.items():
        rp = resolve(load_spec("asimpledog"), preset=preset)
        init = {j.name: j.init for j in rp.joints()}
        assert (init["FL_hfe"], init["FL_haa"], init["FL_kfe"]) == (hfe, haa, kfe)
        assert init["FR_hfe"] == -hfe and init["FR_kfe"] == -kfe
        b = build(rp)
        assert 0.34 < b.base_height < 0.38
        for j in rp.joints():  # every standing angle is inside its joint's limits
            if j.range is not None and j.locked is None:
                assert j.range[0] <= j.init <= j.range[1], (preset, j.name)


def feet_mm(robot):
    """Centre of each foot ball in the trunk frame, mm, in the home pose."""
    b = build(robot, scene=False)
    d = mujoco.MjData(b.model)
    d.qpos[:] = b.home_qpos()
    mujoco.mj_forward(b.model, d)
    trunk = d.body("trunk").xpos
    return {leg: (d.geom(f"{leg}_shank_foot").xpos - trunk) * 1000 for leg in ("FL", "FR", "RL", "RR")}, b, d


def test_hip_rotation_at_zero_is_the_robot_as_it_was():
    r = resolve(load_spec("asimpledog"))
    init = {j.name: j.init for j in r.joints()}
    assert [init[f"{leg}_hr"] for leg in ("FL", "FR", "RL", "RR")] == [0, 0, 0, 0]
    assert (init["FL_hfe"], init["FL_haa"], init["FL_kfe"]) == (53.53, -0.39, -84.35)
    assert (init["RR_hfe"], init["RR_haa"], init["RR_kfe"]) == (-53.53, -0.39, 84.35)
    assert build(r).info["ndof"] == 16


@pytest.mark.parametrize("angle", [30, 90, -30])
def test_hip_rotation_turns_the_legs_and_leaves_the_feet(angle):
    """The twist angle: +angle on the left HR joints, -angle on the right. The feet stay, the knees turn."""
    spec = load_spec("asimpledog")
    before, _, d0 = feet_mm(resolve(spec))
    r = resolve(spec, overrides={"hip_rotation": angle})
    init = {j.name: j.init for j in r.joints()}
    assert [init[f"{leg}_hr"] for leg in ("FL", "FR", "RL", "RR")] == [angle, -angle, angle, -angle]
    after, b, d = feet_mm(r)
    for leg in before:
        assert np.allclose(after[leg], before[leg], atol=1e-4), leg
    assert b.info["ndof"] == 16 and b.base_height == pytest.approx(build(resolve(spec)).base_height, abs=1e-6)
    for j in r.joints():
        assert j.range is None or j.range[0] <= j.init <= j.range[1], j.name
    knee, knee0 = d.body("FL_shank").xpos[1], d0.body("FL_shank").xpos[1]
    assert (knee - knee0) * angle > 0  # a positive angle turns the knees outward
    assert d.body("FR_shank").xpos[1] == pytest.approx(-knee, abs=1e-6)  # left and right mirror each other
    assert d.body("RL_shank").xpos[1] == pytest.approx(knee, abs=1e-6)


def test_hip_rotation_stops_at_a_joint_limit():
    """Knees turned inward by 90 degrees would need the HAA at -49 degrees. It stays at its limit of -40, and the
    robot still stands level, with each foot near its place."""
    spec = load_spec("asimpledog")
    before, _, _ = feet_mm(resolve(spec))
    r = resolve(spec, overrides={"hip_rotation": -90})
    init = {j.name: j.init for j in r.joints()}
    assert init["FL_haa"] == -40.0 and init["FR_haa"] == 40.0 and init["RL_haa"] == 40.0 and init["RR_haa"] == -40.0
    after, _, _ = feet_mm(r)
    assert len({round(float(p[2]), 4) for p in after.values()}) == 1
    for leg in before:
        assert 1.0 < np.linalg.norm(after[leg] - before[leg]) < 40.0, leg


def test_a_written_standing_pose_is_kept():
    """A preset, the caller or the spec's ``joints`` can write the home angles of a leg; they are then left alone."""
    spec = load_spec("asimpledog")
    init = {j.name: j.init for j in resolve(spec, preset="circular_030", overrides={"hip_rotation": 60}).joints()}
    assert (init["FL_hfe"], init["FL_haa"], init["FL_kfe"]) == (44.59, 29.22, -84.56)
    r = resolve(spec, overrides={"hip_rotation": 30}, joints={"FL_hfe": 40})
    init = {j.name: j.init for j in r.joints()}
    assert (init["FL_hfe"], init["FL_haa"], init["FL_kfe"]) == (40, -0.39, -84.35)
    assert init["FR_haa"] == pytest.approx(-30.96, abs=0.01)  # the other legs follow the angle


def test_a_joint_locked_at_an_angle_keeps_its_foot_too():
    spec = load_spec("asimpledog")
    before, _, _ = feet_mm(resolve(spec))
    lock = {"FL_hr": {"locked": 45}, "FR_hr": {"locked": -45}, "RL_hr": {"locked": 45}, "RR_hr": {"locked": -45}}
    r = resolve(spec, joints=lock)
    after, b, _ = feet_mm(r)
    assert b.info["ndof"] == 12
    for leg in before:
        assert np.allclose(after[leg], before[leg], atol=1e-4), leg


def test_keep_foot_in_a_robot_written_in_python():
    from robot_bones import RobotSpec

    def leg(turn):
        spec = RobotSpec("one_leg")
        spec.motor("rs06")
        trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
        hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90), init=30)
        side = hip.link("hip_link").joint("side", motor="rs06", out=[-60, 80, 0], z=[1, 0, 0], range=(-60, 60))
        twist = side.link("side_link").joint(
            "twist", motor="rs06", out=[50, 0, -30], z=[0, 0, -1], init=turn, keep_foot=True
        )
        knee = twist.link("thigh").joint("knee", motor="rs06", out=[0, 0, -170], z=[0, 1, 0], range=(-150, 0), init=-60)
        knee.link("shank", foot={"pos": [0, 0, -220], "r": 18})
        return spec.design().robot

    def foot(robot):
        b = build(robot, scene=False, floating=False)
        d = mujoco.MjData(b.model)
        d.qpos[:] = b.home_qpos()
        mujoco.mj_forward(b.model, d)
        return d.geom("shank_foot").xpos - d.body("trunk").xpos

    straight, turned = leg(0), leg(40)
    assert {j.name: j.init for j in straight.joints()} == {"hip": 30, "side": 0, "twist": 0, "knee": -60}
    assert {j.name: j.init for j in turned.joints()}["side"] != 0
    assert np.allclose(foot(turned), foot(straight), atol=1e-7)


def test_save_roundtrip(tmp_path):
    from robot_bones import variations

    text = variations.spec_with_overrides_text("asimpledog", {"thigh_len": 222.0}, {"rs06": {"d_body": 90.0}})
    spec = variations.load_spec_text(text)
    r = resolve(spec)
    assert {p.name: p.value for p in r.params}["thigh_len"] == 222.0
    assert r.motors["rs06"].geometry["d_body"] == 90.0
    assert "# " in text, "comments of the spec file are kept"


def test_variations_are_reproducible():
    from robot_bones import variations

    a = variations.sample("asimpledog", 5, seed=4)
    assert a == variations.sample("asimpledog", 5, seed=4)
    assert a != variations.sample("asimpledog", 5, seed=5)
    for ov in a:
        build(resolve(load_spec("asimpledog"), overrides=ov), scene=False)


def test_skin_pack_roundtrip():
    from robot_bones import skins

    manifest, meshes = skins.load_pack("go2")
    assert manifest and set(manifest["links"]) <= {link.name for link in resolve(load_spec("go2")).links()}
    assert all(len(m["faces"]) and m["faces"].max() < len(m["verts"]) for m in meshes)


@pytest.mark.parametrize("name", ["asimpledog", "go2", "g1", "ur5e"])
def test_link_styles_only_change_the_drawing(name):
    """Every schematic link style builds, and mass, centre of mass and inertia stay those of the spec shapes."""
    from robot_bones.shapes import LINK_STYLES

    ref = build(resolve(load_spec(name), options={"link_style": "spec"}), scene=False).model
    for style in LINK_STYLES[1:]:
        m = build(resolve(load_spec(name), options={"link_style": style}), scene=False).model
        assert m.nbody == ref.nbody
        assert np.allclose(m.body_mass, ref.body_mass, atol=1e-9), style
        assert np.allclose(m.body_ipos, ref.body_ipos, atol=1e-9), style
        assert np.allclose(m.body_inertia, ref.body_inertia, atol=1e-12), style


def test_bent_path_turns_on_the_line_the_two_faces_share():
    from robot_bones.shapes import _bent_path, _fillet

    z, x = np.array([0, 0, 1.0]), np.array([1.0, 0, 0])
    p0, p1 = np.zeros(3), np.array([100.0, 30, 50])
    # flange face z = 0, mounting face x = 100: they share the line (100, y, 0); the shortest rod turns at y = 20
    path = _bent_path(p0, z, p1, x, 40.0)
    assert len(path) == 3 and np.allclose(path[1], [100, 20, 0])
    # parallel faces 50 apart: Z shape, the step along the axis sits 40 short of the end
    path = _bent_path(p0, z, np.array([200.0, 0, 50]), z, 40.0)
    assert len(path) == 4 and np.allclose(path[1], [160, 0, 0]) and np.allclose(path[2], [160, 0, 50])
    # a step smaller than a quarter of the clearance is not worth a Z
    assert len(_bent_path(p0, z, np.array([200.0, 0, 5]), z, 40.0)) == 2
    # faces 20 degrees apart meet far away: no L with a corner out there
    n = np.array([math.sin(math.radians(20)), 0, math.cos(math.radians(20))])
    far = _bent_path(p0, z, np.array([0.0, 200, 30]), n, 40.0)
    assert sum(np.linalg.norm(b - a) for a, b in zip(far, far[1:], strict=False)) < 1.5 * np.linalg.norm(
        far[-1] - far[0]
    )
    # rounded corner: ends kept, every chord of the arc turns by the same small angle, the arc stays inside the corner
    r = _fillet([p0, np.array([100.0, 0, 0]), np.array([100.0, 100, 0])], 20.0, n=4)
    assert np.allclose(r[0], p0) and np.allclose(r[-1], [100, 100, 0]) and len(r) == 7
    assert np.allclose([np.linalg.norm(q - np.array([80.0, 20, 0])) for q in r[1:-1]], 20.0)


@pytest.mark.parametrize("name", ["asimpledog", "anymal_c", "g1", "ur5e"])
def test_bent_rods_run_in_the_two_mounting_planes(name):
    """bent style: each rod is one unbroken chain that starts on the driving flange face, leaves inside that plane,
    and ends on the pad at the mounting face of the motor it carries, arriving inside that plane after an L."""
    from robot_bones import shapes

    r = resolve(load_spec(name), options={"link_style": "bent"})
    build(r, scene=False)
    kinds, rods = set(), 0
    for link in r.links():
        drive = shapes._drive_frame(link)
        if drive is None:
            continue
        z, a0 = drive[0], drive[1]
        for i, j in enumerate(link.joints):
            pad = next(p for p in link.prims if p["tag"] == f"pad_{i}")
            assert np.allclose(pad["p0"], j.p_mount) and np.dot(pad["p1"] - pad["p0"], j.z) > 0, (
                "pad on the output side"
            )
            segs = [p for p in link.prims if p["tag"].startswith(f"limb_{i}_")]
            rr = 0.55 * r.options["bone_ratio"] * drive[3] * r.options["ball_scale"]
            start, end = a0 + z * rr, j.p_mount + j.z * rr
            q = (segs[-1]["p1"] if segs else start) - end
            h = float(np.dot(q, j.z))
            assert abs(h) <= 1.2 * rr + 1e-6 and np.linalg.norm(q - j.z * h) <= pad["r"], "the rod reaches the pad"
            if not segs:  # the flange face already sits on the pad
                continue
            rods += 1
            assert np.allclose(segs[0]["p0"], start) and all(np.isclose(p["r"], rr) for p in segs)
            for a, b in zip(segs, segs[1:], strict=False):
                assert np.allclose(a["p1"], b["p0"])
            corners = shapes._bent_path(start, z, end, j.z, pad["r"] + 2 * rr)
            kinds.add(len(corners))
            assert sum(np.linalg.norm(p["p1"] - p["p0"]) for p in segs) < 1.5 * np.linalg.norm(end - start)
            if len(corners) > 2:
                assert abs(np.dot(segs[0]["p1"] - segs[0]["p0"], z)) < 1e-6, "leaves inside the flange plane"
            if len(corners) == 3 and abs(h) < 1e-6:
                assert abs(np.dot(segs[-1]["p1"] - segs[-1]["p0"], j.z)) < 1e-6, "arrives inside the mounting plane"
    assert 3 in kinds and rods >= 3


def test_arc_points_follow_the_bulge():
    """bulge = height of the arc over half the chord; every point lies on one circle; the sign picks the side."""
    from robot_bones.shapes import ARC_SEGMENTS, arc_points

    p0, p1 = np.array([10.0, 0, 0]), np.array([110.0, 0, 0])
    assert len(arc_points(p0, p1, 0.0, [0, 0, 1])) == 2
    for b in (0.2, -0.5, 1.0):
        pts = arc_points(p0, p1, b, [0.3, 0, 1])  # the part of the side along the chord is dropped
        assert len(pts) == ARC_SEGMENTS + 1 and np.allclose(pts[0], p0) and np.allclose(pts[-1], p1)
        assert np.allclose(pts[ARC_SEGMENTS // 2], [60, 0, b * 50])
        R = 50 * (1 + b * b) / (2 * abs(b))
        centre = np.array([60, 0, b * 50 - math.copysign(R, b)])
        assert np.allclose([np.linalg.norm(q - centre) for q in pts], R)
        steps = [np.linalg.norm(c - a) for a, c in zip(pts, pts[1:], strict=False)]
        assert np.ptp(steps) < 1e-9


def test_bulge_bends_the_rods_of_asimpledog():
    """With a bulge the thigh and shank rods are arcs between the same end points, mirrored like the legs. The foot
    stays where it is, and the shank, whose mass shape is a rod, gets heavier by the ratio of arc to chord."""
    from robot_bones.shapes import ARC_SEGMENTS

    straight = resolve(load_spec("asimpledog"))
    bent = resolve(load_spec("asimpledog"), overrides={"thigh_bulge": 0.3, "shank_bulge": -0.2})
    s0, s1 = {x.name: x for x in straight.links()}, {x.name: x for x in bent.links()}
    apex = {}
    for leg in ("FL", "FR", "RL", "RR"):
        for part, b in (("thigh", 0.3), ("shank", -0.2)):
            # the thigh rod turns once near the hip; the piece after the turn is the one that bows
            rod0 = [p for p in s0[f"{leg}_{part}"].prims if p["tag"].startswith("limb_") and p["tag"][-2:] != "_a"]
            rod = [p for p in s1[f"{leg}_{part}"].prims if p["tag"].startswith("limb_") and p["tag"][-2:] != "_a"]
            for prims in (s0[f"{leg}_{part}"].prims, s1[f"{leg}_{part}"].prims):
                assert sum(p["tag"] == "limb_0_a" for p in prims) == (part == "thigh")
            assert len(rod0) == 1 and len(rod) == ARC_SEGMENTS
            assert np.allclose(rod[0]["p0"], rod0[0]["p0"]) and np.allclose(rod[-1]["p1"], rod0[0]["p1"])
            for a, c in zip(rod, rod[1:], strict=False):
                assert np.allclose(a["p1"], c["p0"])
            chord = rod0[0]["p1"] - rod0[0]["p0"]
            mid = rod[ARC_SEGMENTS // 2]["p0"] - 0.5 * (rod0[0]["p0"] + rod0[0]["p1"])
            assert (
                np.isclose(np.linalg.norm(mid), abs(b) * np.linalg.norm(chord) / 2) and abs(np.dot(mid, chord)) < 1e-6
            )
            assert abs(mid[0]) > 0.9 * np.linalg.norm(mid), "a leg bows fore and aft"
            apex[leg, part] = mid
        assert np.allclose(s1[f"{leg}_shank"].foot["pos"], s0[f"{leg}_shank"].foot["pos"])
    for part in ("thigh", "shank"):  # left and right bow the same way, front and rear towards each other
        assert np.allclose(apex["FL", part] * [1, -1, 1], apex["FR", part])
        assert np.allclose(apex["FL", part] * [-1, 1, 1], apex["RL", part])
        assert np.allclose(apex["FL", part] * [-1, -1, 1], apex["RR", part])
    theta = 4 * math.atan(0.2)
    m0 = sum(p["mass"] for p in s0["FL_shank"].mass_prims)
    m1 = sum(p["mass"] for p in s1["FL_shank"].mass_prims)
    assert m0 < m1 < m0 * (theta / 2) / math.sin(theta / 2) + 1e-9
    b0, b1 = build(straight, scene=False), build(bent, scene=False)
    assert b1.model.ngeom == b0.model.ngeom + 8 * (ARC_SEGMENTS - 1)  # eight drawn rods; the mass shapes are no geoms
    assert np.isclose(b1.info["mass"] - b0.info["mass"], 4 * (m1 - m0), atol=1e-6)
    assert np.isclose(b1.base_height, b0.base_height)


def test_bulge_angle_turns_the_arc_about_the_rod():
    """``bulge_angle`` turns the side the rod bows to about the line between its ends: 90 degrees is across the
    swing plane, 180 is the other side, and a left and a right leg stay mirror images."""

    def apex(angle, leg="FL"):
        robot = resolve(load_spec("asimpledog"), overrides={"shank_bulge": 0.3, "shank_bulge_angle": angle})
        rod = [p for p in {x.name: x for x in robot.links()}[f"{leg}_shank"].prims if p["tag"].startswith("limb_")]
        ends = np.asarray(rod[0]["p0"]), np.asarray(rod[-1]["p1"])
        chord = ends[1] - ends[0]
        off = np.asarray(rod[len(rod) // 2]["p0"]) - 0.5 * (ends[0] + ends[1])
        assert abs(float(np.dot(off, chord))) < 1e-6  # the highest point of the arc is over the middle of the chord
        assert np.linalg.norm(off) == pytest.approx(0.3 * np.linalg.norm(chord) / 2.0)
        assert rod[0]["path"]["angle"] == pytest.approx(angle if leg.endswith("L") else -angle)
        return off, chord / np.linalg.norm(chord)

    a0, u = apex(0.0)
    a90, _ = apex(90.0)
    assert abs(a0[1]) < 0.05 * abs(a0[0])  # at 0 the shank bows along x, in the plane the leg swings in
    assert np.allclose(a90, np.cross(u, a0), atol=1e-6)  # a quarter turn about the rod, by the right-hand rule
    assert np.allclose(apex(180.0)[0], -a0, atol=1e-6) and np.allclose(apex(-90.0)[0], -a90, atol=1e-6)
    right, _ = apex(90.0, "FR")
    assert np.allclose(right, a90 * [1, -1, 1], atol=1e-6)
    spec = load_spec("asimpledog")
    leg = spec["templates"]["leg"]["link"]["children"][0]["link"]["children"][0]["link"]["children"][0]["link"]
    leg["shape"] = {"type": "auto", "bulge": 0.2, "bulge_angle": "no_such_parameter"}
    with pytest.raises(SpecError, match="bulge_angle"):
        resolve(spec)


def test_bulge_takes_a_direction_and_has_a_limit():
    spec = load_spec("asimpledog")
    leg = spec["templates"]["leg"]["link"]["children"][0]["link"]["children"][0]["link"]["children"][0]["link"]
    assert leg["name"] == "shank"
    leg["shape"] = {"type": "auto", "bulge": 0.4, "bulge_dir": [0, 1, 0]}
    links = {x.name: x for x in resolve(spec).links()}
    for name, side in (("FL_shank", 1), ("FR_shank", -1)):  # a direction in the file is mirrored with the leg
        rod = [p for p in links[name].prims if p["tag"].startswith("limb_")]
        mid = rod[len(rod) // 2]["p0"] - 0.5 * (rod[0]["p0"] + rod[-1]["p1"])
        assert mid[1] * side > 0.9 * np.linalg.norm(mid)
    with pytest.raises(SpecError, match="bulge must be between -1 and 1"):
        resolve(load_spec("asimpledog"), overrides={"shank_bulge": 1.2})
    leg["shape"] = {"type": "auto", "bulge": "no_such_parameter"}
    with pytest.raises(SpecError, match="bulge"):
        resolve(spec)


def test_unknown_link_style_is_rejected():
    with pytest.raises(SpecError, match="link_style must be one of"):
        build(resolve(load_spec("asimpledog"), options={"link_style": "nope"}), scene=False)


@pytest.mark.parametrize("name", ["asimpledog", "go2", "g1", "ur5e", "tron1"])
def test_urdf_matches_mjcf(name):
    """Load the exported URDF back into MuJoCo: same mass, and at random joint angles every link's centre of
    mass, world inertia and foot frame agree with the MJCF model."""
    from robot_bones.urdf import to_urdf

    b = build(resolve(load_spec(name)), scene=False, floating=False)
    m = b.model
    text = to_urdf(b).replace(
        "</robot>", '<mujoco><compiler fusestatic="false" discardvisual="true"/></mujoco></robot>'
    )
    u = mujoco.MjModel.from_xml_string(text)
    assert u.njnt == m.njnt
    assert math.isclose(float(u.body_mass.sum()), float(m.body_mass.sum()), rel_tol=1e-6)
    dm, du = mujoco.MjData(m), mujoco.MjData(u)
    rng = np.random.default_rng(3)
    base = np.array([0, 0, b.base_height])
    feet = 0
    for _ in range(4):
        for j in range(m.njnt):
            lo, hi = m.jnt_range[j] if m.jnt_limited[j] else (-math.pi, math.pi)
            q = rng.uniform(lo, hi)
            dm.qpos[m.jnt_qposadr[j]] = q
            du.qpos[u.joint(m.joint(j).name).qposadr[0]] = q
        mujoco.mj_forward(m, dm)
        mujoco.mj_forward(u, du)
        for i in range(1, m.nbody):
            if m.body_mass[i] == 0:
                continue
            k = u.body(m.body(i).name).id
            assert np.allclose(dm.xipos[i] - base, du.xipos[k], atol=1e-6), m.body(i).name
            Im = dm.ximat[i].reshape(3, 3) @ np.diag(m.body_inertia[i]) @ dm.ximat[i].reshape(3, 3).T
            Iu = du.ximat[k].reshape(3, 3) @ np.diag(u.body_inertia[k]) @ du.ximat[k].reshape(3, 3).T
            assert np.allclose(Im, Iu, atol=1e-7), m.body(i).name
        for s in range(m.nsite):
            sn = m.site(s).name
            if sn.endswith("_foot_site"):
                feet += 1
                assert np.allclose(dm.site_xpos[s] - base, du.xpos[u.body(sn.removesuffix("_site")).id], atol=1e-6), sn
    assert feet or name == "ur5e"


def test_dataset_files(tmp_path):
    import csv
    import json

    from robot_bones.dataset import write_dataset

    meta = write_dataset("asimpledog", tmp_path, n=3, seed=2, spread=0.2)
    rows = list(csv.DictReader(open(tmp_path / "params.csv", encoding="utf-8")))
    assert meta["count"] == len(rows) == 4 and not meta["failed"]
    assert rows[0]["thigh_len"] == "196.5" and rows[0]["stand_ok"] == "1"  # 000 is the spec as written
    assert len({r["shank_len"] for r in rows}) == 4
    for r in rows:
        m = mujoco.MjModel.from_xml_path(str(tmp_path / r["file"]))
        assert math.isclose(float(m.body_subtreemass[1]), float(r["mass_kg"]), abs_tol=1e-3)
        assert (tmp_path / r["file"].replace(".xml", ".urdf")).exists()
        act = json.loads((tmp_path / r["file"].replace(".xml", ".actuators.json")).read_text())
        assert len(act["joints"]) == 16 and act["joints"]["FL_kfe"]["effort_limit"] == 36.0
    assert set(json.loads((tmp_path / "dataset.json").read_text())["parameters"]) >= {
        "thigh_len",
        "shank_len",
        "hip_x",
    }
    lab = _run_isaaclab_module(tmp_path / "isaaclab_assets.py")
    assert [v["urdf"] for v in lab["VARIANTS"]] == [r["file"].replace(".xml", ".urdf") for r in rows]
    for v, r in zip(lab["VARIANTS"], rows, strict=False):
        assert math.isclose(v["base_height"], float(r["base_height_m"]), abs_tol=1e-4)
        assert math.isclose(v["params"]["shank_len"], float(r["shank_len"]), abs_tol=1e-3)
        assert math.isclose(lab["articulation_cfg"](v["name"]).init_state.pos[2], v["base_height"] + 0.02, abs_tol=1e-9)


# field names of the Isaac Lab 2.3.2 config classes the generated module uses (read from the Isaac Lab source)
ISAACLAB_FIELDS = {
    "UrdfFileCfg": "activate_contact_sensors articulation_props asset_path collider_type collision_props "
    "convert_mimic_joints_to_normal_joints copy_from_source deformable_props fix_base fixed_tendons_props "
    "force_usd_conversion func joint_drive joint_drive_props link_density make_instanceable mass_props "
    "merge_fixed_joints replace_cylinders_with_capsules rigid_props root_link_name scale self_collision "
    "semantic_tags spatial_tendons_props usd_dir usd_file_name visible visual_material visual_material_path",
    "RigidBodyPropertiesCfg": "angular_damping disable_gravity enable_gyroscopic_forces kinematic_enabled "
    "linear_damping max_angular_velocity max_contact_impulse max_depenetration_velocity max_linear_velocity "
    "retain_accelerations rigid_body_enabled sleep_threshold solver_position_iteration_count "
    "solver_velocity_iteration_count stabilization_threshold",
    "ArticulationRootPropertiesCfg": "articulation_enabled enabled_self_collisions fix_root_link sleep_threshold "
    "solver_position_iteration_count solver_velocity_iteration_count stabilization_threshold",
    "JointDriveCfg": "drive_type gains target_type",
    "PDGainsCfg": "damping stiffness",
    "ArticulationCfg": "actuators articulation_root_prim_path class_type collision_group debug_vis init_state "
    "prim_path soft_joint_pos_limit_factor spawn",
    "InitialStateCfg": "ang_vel joint_pos joint_vel lin_vel pos rot",
    "DCMotorCfg": "armature class_type damping dynamic_friction effort_limit effort_limit_sim friction "
    "joint_names_expr saturation_effort stiffness velocity_limit velocity_limit_sim viscous_friction",
}


def _run_isaaclab_module(path):
    """Run a generated config module against stand-ins for the Isaac Lab classes that refuse unknown keywords."""
    import runpy
    import sys
    import types

    def stub(name):
        fields = set(ISAACLAB_FIELDS[name].split())

        def init(self, **kw):
            assert set(kw) <= fields, f"{name} has no field {sorted(set(kw) - fields)}"
            self.__dict__.update(kw)

        return type(name, (), {"__init__": init})

    sim, act = types.ModuleType("isaaclab.sim"), types.ModuleType("isaaclab.actuators")
    assets, art, root = (
        types.ModuleType("isaaclab.assets"),
        types.ModuleType("isaaclab.assets.articulation"),
        types.ModuleType("isaaclab"),
    )
    for n in ("UrdfFileCfg", "RigidBodyPropertiesCfg", "ArticulationRootPropertiesCfg"):
        setattr(sim, n, stub(n))
    drive = stub("JointDriveCfg")
    drive.PDGainsCfg = stub("PDGainsCfg")
    sim.UrdfConverterCfg = type("UrdfConverterCfg", (), {"JointDriveCfg": drive})
    act.DCMotorCfg = stub("DCMotorCfg")
    art.ArticulationCfg = stub("ArticulationCfg")
    art.ArticulationCfg.InitialStateCfg = stub("InitialStateCfg")
    mods = {
        "isaaclab": root,
        "isaaclab.sim": sim,
        "isaaclab.actuators": act,
        "isaaclab.assets": assets,
        "isaaclab.assets.articulation": art,
    }
    old = {k: sys.modules.get(k) for k in mods}
    sys.modules.update(mods)
    try:
        ns = runpy.run_path(str(path))
        for i in range(len(ns["VARIANTS"])):
            ns["articulation_cfg"](i)
        return ns
    finally:
        for k, v in old.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


@pytest.mark.parametrize("name", ["asimpledog", "go2", "anymal_c", "g1", "ur5e"])
def test_isaaclab_module_matches_the_model(name, tmp_path):
    from robot_bones.isaaclab import describe, module_text
    from robot_bones.urdf import to_urdf

    b = build(resolve(load_spec(name)), scene=False)
    (tmp_path / f"{name}.urdf").write_text(to_urdf(b), encoding="utf-8")
    (tmp_path / "cfg.py").write_text(module_text([describe(b, name)], name), encoding="utf-8")
    lab = _run_isaaclab_module(tmp_path / "cfg.py")
    m = b.model
    joints = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, int(m.actuator_trnid[a, 0])) for a in range(m.nu)]
    assert lab["JOINT_NAMES"] == joints and set(lab["STANDING_JOINT_POS"]) == set(joints)
    assert sorted(j for a in lab["ACTUATORS"].values() for j in a["joints"]) == sorted(
        joints
    )  # every joint in one group
    urdf = (tmp_path / f"{name}.urdf").read_text()
    for body in lab["BODY_NAMES"] + lab["FOOT_BODY_NAMES"]:
        assert f'<link name="{body}">' in urdf
    arm = name == "ur5e"  # bolted down: no feet, nothing to drop
    assert lab["BASE_BODY_NAME"] == lab["BODY_NAMES"][0] and len(lab["FOOT_BODY_NAMES"]) == {"g1": 2, "ur5e": 0}.get(
        name, 4
    )
    cfg = lab["articulation_cfg"](0)
    assert cfg.spawn.asset_path == str(tmp_path / f"{name}.urdf") and cfg.spawn.root_link_name == lab["BASE_BODY_NAME"]
    assert cfg.spawn.fix_base is arm and cfg.spawn.articulation_props.fix_root_link is arm
    assert math.isclose(cfg.init_state.pos[2], b.base_height + (0 if arm else 0.02), abs_tol=1e-4)
    for a in cfg.actuators.values():
        assert a.effort_limit == a.saturation_effort > 0 and a.velocity_limit > 0 and a.stiffness > 0


def test_isaaclab_module_refuses_mixed_structures():
    from robot_bones.isaaclab import describe, module_text

    a = describe(build(resolve(load_spec("asimpledog")), scene=False), "a")
    b = describe(build(resolve(load_spec("go2")), scene=False), "b")
    with pytest.raises(ValueError, match="one module covers one structure"):
        module_text([a, b], "mixed")


def test_an_optional_part_is_built_only_while_its_option_is_on(my_robots):
    plain = resolve(load_spec("my_arm"))
    wrist = resolve(load_spec("my_arm_wrist"))  # extends my_arm and switches the option on
    assert [j.name for j in plain.joints()] == ["shoulder"]
    assert [j.name for j in wrist.joints()] == ["shoulder", "wrist"]
    assert [j.name for j in resolve(load_spec("my_arm"), options={"wrist": True}).joints()] == ["shoulder", "wrist"]
    # a parameter of the part is listed only with the part
    assert [p.name for p in plain.params] == ["upper_len"]
    assert [p.name for p in wrist.params] == ["upper_len", "wrist_len"]
    b0, b1 = build(plain), build(wrist)
    assert b1.info["ndof"] == b0.info["ndof"] + 1
    assert 0.62 < b1.info["mass"] - b0.info["mass"] < 0.9, "one RS06 (0.62 kg) and a rod"
    k0, k1 = keypoints(b0), keypoints(b1)
    assert all(np.allclose(k0[n], k1[n], atol=1e-9) for n in k0), "the rest does not move when the part is added"


def test_edits_to_a_derived_spec_are_written_over_its_parent(my_robots):
    from robot_bones import variations as var

    text = var.spec_with_overrides_text("my_arm_wrist", {"wrist_len": 120, "upper_len": 210}, {})
    assert "extends: my_arm" in text and "wrist_len" in text
    env = {p.name: p.value for p in resolve(var.load_spec_text(text)).params}
    assert env == {"upper_len": 210, "wrist_len": 120}


def test_design_map_steps_two_parameters_over_a_grid():
    from robot_bones import variations as var
    from robot_bones.server import design_map

    g = var.grid("asimpledog", nx=5, ny=3, spread=0.2)
    x, y = g["x"], g["y"]
    assert (x["name"], y["name"]) == ("thigh_len", "shank_len"), "the axes named in the spec's meta.design_axes"
    assert len(x["values"]) == 5 and len(y["values"]) == 3 and len(g["cells"]) == 15
    assert x["values"] == sorted(x["values"]) and y["values"] == sorted(y["values"])
    assert g["cells"][y["at"] * 5 + x["at"]] == {"thigh_len": 196.5, "shank_len": 268.5}, (
        "one cell is the current design"
    )
    assert g["cells"][0] == {"thigh_len": x["values"][0], "shank_len": y["values"][0]}
    assert g["cells"][-1] == {"thigh_len": x["values"][-1], "shank_len": y["values"][-1]}
    assert abs(x["values"][0] - 196.5 * 0.8) < 0.06 and abs(x["values"][-1] - 196.5 * 1.2) < 0.06

    g = var.grid("asimpledog", "hfe_face_y", "hip_x", 3, 3, base={"thigh_len": 220.0})
    assert all(c["thigh_len"] == 220.0 and set(c) == {"thigh_len", "hfe_face_y", "hip_x"} for c in g["cells"]), (
        "edits in the editor are kept"
    )
    g = var.grid("go2")
    assert (g["x"]["name"], g["y"]["name"]) == ("calf_z", "calf_foot_z"), "imported quadruped: thigh and shank"
    for bad in (("thigh_len", "thigh_len"), ("nope", "thigh_len")):
        with pytest.raises(ValueError):
            var.grid("asimpledog", *bad)

    m = design_map({"name": "asimpledog", "nx": 3, "ny": 3}, xml=True)
    lens = set()
    for c in m["cells"]:
        model = mujoco.MjModel.from_xml_string(c["xml"])
        assert model.nu == 16
        lens.add(round(float(model.body_subtreemass[1]), 3))
    assert len(lens) > 3, "the cells are different robots"
    assert all("scene" in c for c in design_map({"name": "asimpledog", "nx": 2, "ny": 2})["cells"])


def test_static_site_stores_a_design_map_as_differences():
    from robot_bones.static_site import _delta

    base = {"geoms": [{"p": 1}, {"p": 2}, {"p": 3}], "info": {"mass": 1.0}, "name": "a", "sites": [1, 2]}
    sc = {"geoms": [{"p": 1}, {"p": 9}, {"p": 3}], "info": {"mass": 2.0}, "name": "a", "sites": [1, 2, 3]}
    d = _delta(base, sc)
    assert d == {"geoms": {"at": {"1": {"p": 9}}}, "info": {"all": {"mass": 2.0}}, "sites": {"all": [1, 2, 3]}}
    opened = dict(base)
    for k, v in d.items():  # what the page does with it
        opened[k] = v["all"] if "all" in v else [v["at"].get(str(i), x) for i, x in enumerate(base[k])]
    assert opened == sc


def test_static_site_page_can_name_a_homepage():
    from robot_bones.static_site import _static_page

    page = '<body><script type="module" src="app.js"></script></body>'
    assert 'window.__STATIC__ = {"base": "data/"};' in _static_page(page, "app.js")
    with_home = _static_page(page, "app.js", {"en": "../index.html", "zh": "../zh/index.html"})
    assert '"home": {"en": "../index.html", "zh": "../zh/index.html"}' in with_home
    assert with_home.index("__STATIC__") < with_home.index("app.js")
    motors = '<body><script type="module" src="motors.js"></script></body>'
    assert '"docs": {"en": "../docs/en/"}' in _static_page(motors, "motors.js", docs={"en": "../docs/en/"})


def test_each_page_of_the_viewer_has_its_script():
    from robot_bones.spec import PACKAGE_DIR
    from robot_bones.static_site import PAGES

    for page, script in PAGES.items():
        html = (PACKAGE_DIR / "web" / page).read_text(encoding="utf-8")
        assert f'<script type="module" src="{script}"></script>' in html
        assert (PACKAGE_DIR / "web" / script).is_file()


@pytest.mark.parametrize("name", [n for n in list_robots() if load_spec(n).get("options", {}).get("floating", True)])
def test_a_robot_that_falls_over_stays_on_the_ground(name):
    _stands_on_feet_then_lies_on_the_ground(resolve(load_spec(name)))


@pytest.mark.parametrize("name", ["asimpledog", "go2", "anymal_c", "g1"])
def test_bent_link_style_touches_the_ground_like_the_others(name):
    _stands_on_feet_then_lies_on_the_ground(resolve(load_spec(name), options={"link_style": "bent"}))


def _stands_on_feet_then_lies_on_the_ground(r):
    m = build(r).model
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)

    def foot(g):
        return m.geom(g).name.endswith("_foot")

    assert all(foot(c.geom1) or foot(c.geom2) for c in d.contact[: d.ncon]), "standing, only the feet touch the floor"
    d.qpos[2] += 0.3  # dropped on its side from 0.3 m above the standing height
    d.qpos[3:7] = [0.7071, 0.7071, 0, 0]
    for _ in range(1500):
        mujoco.mj_step(m, d)
    # A centre of mass can lie outside the shapes of its link (the last link of an arm stands for the hand too), so
    # it may dip a few millimetres under the floor while every shape rests on it.
    assert d.xipos[1:, 2].min() > -0.01, "no body ends up below the floor"
    assert min(_lowest_point(m, d, g) for g in range(m.ngeom) if m.geom_contype[g] == 2) > -0.003, "no shape sinks in"
    assert d.ncon > 0
    for c in d.contact[: d.ncon]:
        assert not (m.geom_contype[c.geom1] == 2 and m.geom_contype[c.geom2] == 2), "the parts pass through each other"


def _lowest_point(m, d, g):
    """Height of the lowest point of geom ``g`` (m)."""
    centre, up, size = d.geom_xpos[g][2], d.geom_xmat[g].reshape(3, 3)[2], m.geom_size[g]
    kind = m.geom_type[g]
    if kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        return centre - size[0]
    if kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
        return centre - abs(up[2]) * size[1] - size[0]
    if kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        return centre - abs(up[2]) * size[1] - size[0] * math.sqrt(max(0.0, 1.0 - up[2] ** 2))
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        return centre - float(np.abs(up) @ size)
    return centre - m.geom_rbound[g]


def test_ground_contact_can_be_switched_off(tmp_path):
    from robot_bones.urdf import to_urdf

    on = build(resolve(load_spec("asimpledog")), scene=False)
    off = build(resolve(load_spec("asimpledog"), options={"ground_contact": False}), scene=False)
    assert (on.model.geom_contype == 2).sum() == 78 and (off.model.geom_contype == 2).sum() == 0
    # without it the feet are the only collision shapes, in the URDF too
    assert to_urdf(off).count("<collision") == 4 < to_urdf(on).count("<collision")
    # a fixed base has no shapes that touch the ground
    assert (build(resolve(load_spec("ur5e")), scene=False).model.geom_contype == 2).sum() == 0
