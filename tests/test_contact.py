"""What is drawn is what collides. The viewer's scene, the MJCF and the URDF name the same contact shapes: the
cylinders of each motor, the rods and plates of each link, the trunk, the feet and the body of the phone. The glass
balls, the marks on a motor and the lenses of the phone are pictures."""

import re
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from robot_bones import server
from robot_bones.mjcf import C_ALL, C_GROUND, NO_CONTACT_ROLES, build
from robot_bones.spec import PACKAGE_DIR, load_spec, resolve
from robot_bones.urdf import to_urdf

LIBRARY = sorted(p.stem for p in (PACKAGE_DIR / "library" / "robots").glob("*.yaml"))
FLOATING = [n for n in LIBRARY if resolve(load_spec(n)).options.get("floating", True)]


def _contact(model, g):
    return int(model.geom_contype[g]), int(model.geom_conaffinity[g])


def _shape(element):
    """Place and geometry of a ``<visual>`` or ``<collision>`` of a URDF, without the material."""
    origin, geometry = element.find("origin"), element.find("geometry")
    return dict(origin.attrib), [(e.tag, dict(e.attrib)) for e in geometry]


def _covered(robot):
    """Joints whose motor carries an adapter disc: its output flange lies under the disc."""
    return {j.name for j in robot.joints() if float(j.motor.geometry["h_adapter"]) > 0}


@pytest.mark.parametrize("name", FLOATING)
def test_every_drawn_shape_collides_but_the_pictures(name):
    robot = resolve(load_spec(name))
    b = build(robot, scene=False)
    m, covered = b.model, _covered(robot)
    assert b.below_feet == (), "no shape is left out because it reaches below the feet"
    pictures = 0
    for g in range(m.ngeom):
        gname = m.geom(g).name
        role = b.roles[gname]
        if role == "foot":
            assert _contact(m, g) == (C_ALL, C_ALL), gname
        elif role in NO_CONTACT_ROLES or (role == "flange" and b.owners[gname] in covered):
            assert _contact(m, g) == (0, 0), gname
            pictures += 1
        else:
            assert _contact(m, g) == (C_GROUND, 0), gname
    assert pictures >= 2 * len(list(robot.joints())), "each motor has a glass ball and a cable outlet"


def test_the_contact_shapes_of_asimpledog():
    """A motor collides with its cylinders: body, back and the adapter disc. A link collides with every piece of its
    rods. The glass balls, the cable outlets, the direction marks, the flanges under the discs and the lenses do
    not."""
    b = build(resolve(load_spec("asimpledog")), scene=False)
    m = b.model
    solid, picture = {}, {}
    for g in range(m.ngeom):
        role = b.roles[m.geom(g).name]
        into = solid if any(_contact(m, g)) else picture
        into[role] = into.get(role, 0) + 1
    assert solid == {"body": 1, "phone": 1, "stator": 16, "back": 16, "adapter": 16, "limb": 28, "foot": 4}
    assert picture == {"ball": 16, "outlet": 16, "marker": 32, "flange": 16, "lens": 3}
    # the shank: one rod from the knee to the foot, and it touches the ground like every other rod
    rods = [g for g in range(m.ngeom) if m.geom(g).name.startswith("FL_shank_limb")]
    assert len(rods) == 1 and _contact(m, rods[0]) == (C_GROUND, 0)
    assert m.geom_type[rods[0]] == mujoco.mjtGeom.mjGEOM_CAPSULE and np.isclose(
        m.geom_size[rods[0], 0], 0.01268, atol=1e-5
    )


@pytest.mark.parametrize("name", LIBRARY)
def test_the_viewer_marks_the_same_shapes(name):
    """The scene that the viewer draws says of each shape whether it collides, and says what the exported model
    says. The viewer holds the base of its own model, the exported model has a free base."""
    scene = server.make_scene({"name": name})
    m = build(resolve(load_spec(name)), scene=False).model
    exported = {m.geom(g).name: m.geom_contype[g] | m.geom_conaffinity[g] for g in range(m.ngeom)}
    drawn = {g["name"]: g["contact"] for g in scene["geoms"]}
    assert drawn == {k: int(v) for k, v in exported.items() if k in drawn} and len(drawn) > 5


@pytest.mark.parametrize("name", LIBRARY)
def test_the_urdf_collides_with_the_same_shapes(name):
    """Every contact shape of the MJCF is a collision shape of the URDF with the geometry and the place of its
    visual shape, and no other shape is."""
    b = build(resolve(load_spec(name)), scene=False)
    m = b.model
    solid = {m.geom(g).name for g in range(m.ngeom) if any(_contact(m, g))}
    names = {m.geom(g).name for g in range(m.ngeom)}
    seen = set()
    for link in ET.fromstring(to_urdf(b)).iter("link"):
        shown = {v.get("name"): _shape(v) for v in link.iter("visual")}
        hit = {c.get("name"): _shape(c) for c in link.iter("collision")}
        for part, text in shown.items():
            geom = part if part in names else re.sub(r"_\d+$", "", part)  # a capsule is written as several shapes
            assert geom in names, part
            assert (part in hit) == (geom in solid), part
            if part in hit:
                assert hit[part] == text, part
                seen.add(geom)
        assert set(hit) <= set(shown)
    assert seen == solid


def test_a_glass_ball_never_collides_and_a_fixed_base_has_no_contact():
    b = build(resolve(load_spec("asimpledog"), options={"collide_links": True}), scene=False)
    m = b.model
    balls = [g for g in range(m.ngeom) if b.roles[m.geom(g).name] == "ball"]
    rods = [g for g in range(m.ngeom) if b.roles[m.geom(g).name] == "limb"]
    assert len(balls) == 16 and all(_contact(m, g) == (0, 0) for g in balls)
    assert all(_contact(m, g) == (C_ALL, C_ALL) for g in rods)
    arm = build(resolve(load_spec("ur5e")), scene=False).model
    assert not arm.geom_contype.any() and not arm.geom_conaffinity.any()


def test_a_knee_on_the_ground_holds_the_robot():
    """Lowered until its knees are under the floor level, the robot is pushed back up by the knee motors and the
    rods: the shapes of a link with a foot touch the ground too."""
    b = build(resolve(load_spec("asimpledog")), scene=True)
    m = b.model
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    for j in range(m.njnt):  # fold the legs: the feet go up, the knees come down first
        if m.joint(j).name.endswith("_kfe"):
            d.qpos[m.jnt_qposadr[j]] = m.jnt_range[j][np.argmax(np.abs(m.jnt_range[j]))]
    d.ctrl[:] = [d.qpos[m.jnt_qposadr[m.actuator_trnid[i, 0]]] for i in range(m.nu)]
    for _ in range(1500):
        mujoco.mj_step(m, d)
    touching = {m.geom(c.geom1).name for c in d.contact[: d.ncon]} | {m.geom(c.geom2).name for c in d.contact[: d.ncon]}
    assert any(b.roles.get(n) in {"stator", "back", "adapter", "limb", "body"} for n in touching), touching
    lowest = min(
        d.geom_xpos[g][2] - m.geom_rbound[g]
        for g in range(m.ngeom)
        if m.geom_bodyid[g] and any(_contact(m, g)) and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
    )
    assert lowest > -0.005 and d.qpos[2] > 0.03
