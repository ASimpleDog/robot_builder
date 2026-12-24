"""The stand-in for ``mujoco`` that the page's Python uses (``mujoco_web``), checked against the real package.

In a page the stand-in writes MJCF text and the MuJoCo WebAssembly build compiles it. Here the real package
compiles that text, behind the same backend calls, so each robot can be built both ways and compared.
"""

import json

import mujoco
import numpy as np
import pytest

from robot_bones import accessories, mjcf, scene, terrain, urdf
from robot_bones import mujoco_web as web
from robot_bones.scene import scene_from_build
from robot_bones.spec import PACKAGE_DIR, load_spec, resolve
from robot_bones.urdf import to_urdf

USERS = (mjcf, scene, terrain, accessories, urdf)  # the modules that ask for "mujoco"
NO_NUMBERS = ("names", "paths", "text_data")  # the tables of names of a compiled model


@pytest.fixture
def standin(monkeypatch):
    """Inside the test, the builder talks to the stand-in, as it does in a page."""
    web.use(web.NativeBackend(mujoco))
    for module in USERS:
        monkeypatch.setattr(module, "mujoco", web)
    yield web
    web.release()


def arrays(model) -> dict:
    out = {}
    for key in dir(model):
        if key.startswith("_") or key in NO_NUMBERS:
            continue
        try:
            value = getattr(model, key)
        except Exception:
            continue
        if isinstance(value, np.ndarray) and value.dtype.kind in "fiub":
            out[key] = value
    return out


def assert_same_model(real, made):
    a, b = arrays(real), arrays(made)
    assert a.keys() == b.keys()
    for key, value in a.items():
        assert value.shape == b[key].shape, key
        if value.size:
            assert np.abs(value.astype(float) - b[key].astype(float)).max() < 1e-12, key


def test_the_enums_have_the_values_of_mujoco():
    kinds = [v for v in vars(web).values() if isinstance(v, type) and v.__name__.startswith("mjt")]
    assert len(kinds) == 11
    for kind in kinds:
        for member in kind:
            assert int(getattr(getattr(mujoco, kind.__name__), member.name)) == int(member)


def test_the_helpers_agree_with_mujoco():
    rng = np.random.default_rng(0)
    for _ in range(300):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        want, got = np.zeros(9), np.zeros(9)
        mujoco.mju_quat2Mat(want, q)
        web.mju_quat2Mat(got, q)
        assert np.abs(want - got).max() < 1e-12
        back, mine = np.zeros(4), np.zeros(4)
        mujoco.mju_mat2Quat(back, want)
        web.mju_mat2Quat(mine, want)
        assert np.abs(back - mine).max() < 1e-12
        axis, angle = rng.normal(size=3), rng.uniform(-4, 4)
        axis /= np.linalg.norm(axis)
        mujoco.mju_axisAngle2Quat(back, axis, angle)
        web.mju_axisAngle2Quat(mine, axis, angle)
        assert np.abs(back - mine).max() < 1e-12
    for unit in (np.eye(3).ravel(), np.diag([1, -1, -1]).ravel(), np.diag([-1, 1, -1]).ravel(), np.diag([-1, -1, 1])):
        back, mine = np.zeros(4), np.zeros(4)
        mujoco.mju_mat2Quat(back, np.asarray(unit, float).ravel())
        web.mju_mat2Quat(mine, unit)
        assert np.abs(back - mine).max() < 1e-12


@pytest.mark.parametrize("name", sorted(p.stem for p in (PACKAGE_DIR / "library" / "robots").glob("*.yaml")))
def test_a_robot_built_through_the_standin_is_the_same_model(name, standin, monkeypatch):
    robot = resolve(load_spec(name))
    made = mjcf.build(robot, scene=True)
    made_scene = scene_from_build(mjcf.build(robot, scene=False, floating=False))
    made_urdf = to_urdf(mjcf.build(robot, scene=False))
    for module in USERS:
        monkeypatch.setattr(module, "mujoco", mujoco)
    real = mjcf.build(robot, scene=True)
    assert_same_model(real.model, made.model._h)
    assert made.info == real.info and made.roles == real.roles
    # the wrapper hands out the arrays in the shapes of the real model
    for key, value in arrays(real.model).items():
        if key.split("_")[0] in web._ROWS and value.size:
            assert getattr(made.model, key).shape == value.shape, key
    real_scene = scene_from_build(mjcf.build(robot, scene=False, floating=False))
    assert json.dumps(made_scene, sort_keys=True) == json.dumps(real_scene, sort_keys=True)
    assert made_urdf == to_urdf(mjcf.build(robot, scene=False))
    # MJCF text of the stand-in compiles to that model again
    assert_same_model(real.model, mujoco.MjModel.from_xml_string(made.xml()))


def test_presets_and_changed_values_come_out_the_same(standin, monkeypatch):
    spec = load_spec("asimpledog")
    cases = [dict(preset=p) for p in spec["presets"]] + [
        dict(overrides={"thigh_len": 260, "shank_len": 330}),
        dict(motor_overrides={"rs06": {"file": "rs03"}}),
        dict(options={"link_style": "spec"}),
    ]
    made = [mjcf.build(resolve(spec, **case), scene=True) for case in cases]
    for module in USERS:
        monkeypatch.setattr(module, "mujoco", mujoco)
    for case, b in zip(cases, made, strict=True):
        assert_same_model(mjcf.build(resolve(spec, **case), scene=True).model, b.model._h)


@pytest.mark.parametrize("kind", ["rough", "stairs_up", "curriculum"])
def test_terrain_comes_out_the_same(kind, standin, monkeypatch):
    robot, cfg = resolve(load_spec("go2")), {"type": kind, "difficulty": 0.6, "seed": 3}
    made = mjcf.build(robot, scene=True, terrain=cfg)
    for module in USERS:
        monkeypatch.setattr(module, "mujoco", mujoco)
    real = mjcf.build(robot, scene=True, terrain=cfg)
    assert real.model.nhfield == 1
    assert_same_model(real.model, made.model._h)


def test_what_the_standin_cannot_write_is_an_error_not_a_silent_gap(standin):
    spec = web.MjSpec()
    body = spec.worldbody.add_body(name="a")
    body.add_geom(type=web.mjtGeom.mjGEOM_SPHERE, size=[0.1, 0, 0], solref=[0.02, 1])
    with pytest.raises(NotImplementedError, match=r"geom\.solref"):
        spec.to_xml()
    spec = web.MjSpec()
    spec.option.gravity = [0, 0, -1]
    with pytest.raises(NotImplementedError, match="gravity"):
        spec.to_xml()


def test_a_name_with_special_characters_is_escaped(standin):
    spec = web.MjSpec()
    spec.worldbody.add_body(name='a<"b">&c').add_geom(name="g'1", type=web.mjtGeom.mjGEOM_SPHERE, size=[0.1, 0, 0])
    model = spec.compile()
    assert model.body(1).name == 'a<"b">&c' and model.geom("g'1").id == 0


def test_models_are_freed_on_release(standin):
    freed = []
    backend = web.NativeBackend(mujoco)
    backend.free = freed.append
    web.use(backend)
    b = mjcf.build(resolve(load_spec("motor_demo")), scene=False)
    mujoco_data = web.MjData(b.model)
    web.mj_forward(b.model, mujoco_data)
    assert not freed
    web.release()
    assert len(freed) >= 4 and not web._live  # the models of one build, and the data
