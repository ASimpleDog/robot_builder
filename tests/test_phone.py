"""The phone: the model file written by iMuninn, fixed to a link."""

import mujoco
import numpy as np
import pytest

from robot_bones import Design, RobotSpec, SpecError
from robot_bones.accessories import load_phone, phone_files


def forward(design):
    built = design.build()
    data = mujoco.MjData(built.model)
    mujoco.mj_forward(built.model, data)
    return built.model, data


def one_link(mount: dict) -> Design:
    """A box with a phone on it."""
    fields = dict(mount)
    spec = RobotSpec("phone_test", floating=False)
    spec.base("trunk", shape={"type": "box", "size": [300, 200, 100]}).mount(
        fields.pop("type"), fields.pop("name"), **fields
    )
    return spec.design()


def test_the_file_of_the_package():
    phone = load_phone("iPhone 17 Pro")
    assert phone.key == "iphone_17_pro"
    assert load_phone("iphone17pro").key == phone.key  # the spelling of earlier robot files
    assert (2 * phone.body[2]).tolist() == pytest.approx([71.85, 150.01, 8.75])
    assert [c[0] for c in phone.cylinders] == ["lens_ultra_wide", "lens_main", "lens_telephoto"]
    assert phone.mass == 0.206
    assert {"magsafe", "cam_main_optical", "cam_ultra_wide_optical", "cam_telephoto_optical", "imu"} <= set(phone.sites)


def test_frames_on_the_robot_are_the_frames_of_the_file():
    model, data = forward(Design.load("asimpledog"))
    phone = load_phone("iphone_17_pro")
    device = model.site("phone_device").id
    origin, axes = data.site_xpos[device], data.site_xmat[device].reshape(3, 3)
    for name, (position, rotation) in phone.sites.items():
        site = model.site(f"phone_{name}").id
        assert axes.T @ (data.site_xpos[site] - origin) * 1000 == pytest.approx(position, abs=1e-9)
        assert axes.T @ data.site_xmat[site].reshape(3, 3) == pytest.approx(rotation, abs=1e-8)
    assert {model.sensor(i).name for i in range(model.nsensor)} >= {"phone_acc", "phone_gyro"}


def test_cameras_sit_on_the_optical_frames_and_look_forward():
    model, data = forward(one_link({"type": "iphone_17_pro", "name": "phone", "pos": [0, 0, 90], "pitch": 15}))
    frames = {"main": "cam_main_optical", "ultrawide": "cam_ultra_wide_optical", "tele": "cam_telephoto_optical"}
    for camera, frame in frames.items():
        cam, site = model.camera(f"phone_{camera}").id, model.site(f"phone_{frame}").id
        assert data.cam_xpos[cam] == pytest.approx(data.site_xpos[site])
        # an optical frame has z along the view and y down; a MuJoCo camera looks along -z with y up
        optical = data.site_xmat[site].reshape(3, 3)
        assert data.cam_xmat[cam].reshape(3, 3) == pytest.approx(optical @ np.diag([1, -1, -1]), abs=1e-8)
        assert model.cam_resolution[cam].tolist() == [1920, 1440]
    view = -data.cam_xmat[model.camera("phone_main").id].reshape(3, 3)[:, 2]
    assert view == pytest.approx([np.cos(np.radians(15)), 0, -np.sin(np.radians(15))], abs=1e-8)
    # landscape: the top edge of the phone (device y) points to the left of the robot
    assert data.site_xmat[model.site("phone_device").id].reshape(3, 3)[:, 1] == pytest.approx([0, 1, 0], abs=1e-8)
    assert [round(float(model.cam_fovy[model.camera(f"phone_{c}").id]), 1) for c in frames] == [56.9, 90.0, 14.8]


def test_portrait_keeps_the_picture_upright():
    mount = {"type": "iphone_17_pro", "name": "phone", "pos": [0, 0, 90], "orientation": "portrait"}
    model, data = forward(one_link(mount))
    cam = model.camera("phone_main").id
    assert data.cam_xmat[cam].reshape(3, 3)[:, 1] == pytest.approx([0, 0, 1], abs=1e-8)  # picture up is world up
    assert data.site_xmat[model.site("phone_device").id].reshape(3, 3)[:, 1] == pytest.approx([0, 0, 1], abs=1e-8)
    assert model.cam_resolution[cam].tolist() == [1440, 1920]
    assert round(float(model.cam_fovy[cam]), 1) == 71.6


def test_a_phone_file_in_your_own_folder(tmp_path, monkeypatch):
    folder = tmp_path / "phones"
    folder.mkdir()
    text = phone_files()["iphone_17_pro"].read_text(encoding="utf-8")
    (folder / "test_phone.xml").write_text(text.replace('mass="0.217"', 'mass="0.3"'), encoding="utf-8")
    monkeypatch.setenv("BONES_HOME", str(tmp_path))
    assert load_phone("test_phone").mass == 0.3  # no published weight: the mass of the file
    model, _ = forward(one_link({"type": "test_phone", "name": "p", "pos": [0, 0, 90]}))
    assert model.ncam == 0 and model.site("p_cam_main_optical").id >= 0  # no focal length, so no camera
    model, _ = forward(one_link({"type": "test_phone", "name": "p", "pos": [0, 0, 90], "focal_35mm": {"main": 26}}))
    assert [model.camera(i).name for i in range(model.ncam)] == ["p_main"]


def test_errors_name_what_is_known():
    with pytest.raises(SpecError, match="unknown mount type 'pixel'.*iphone_17_pro"):
        one_link({"type": "pixel", "name": "p", "pos": [0, 0, 0]}).build()
    with pytest.raises(SpecError, match="unknown camera 'wide'.*main"):
        one_link({"type": "iphone_17_pro", "name": "p", "pos": [0, 0, 0], "cameras": ["wide"]}).build()
    with pytest.raises(SpecError, match="no focal length for camera 'front'"):
        one_link({"type": "iphone_17_pro", "name": "p", "pos": [0, 0, 0], "cameras": ["front"]}).build()


def test_the_package_file_is_unchanged_from_imuninn(tmp_path):
    """Runs only where imuninn is installed: the file of the package is what imuninn writes."""
    try:
        from imuninn import hardware
    except Exception:  # not installed, or its own imports fail
        pytest.skip("imuninn is not installed")
    written = hardware.export("iPhone 17 Pro", "mjcf", tmp_path)
    assert written.read_text(encoding="utf-8") == phone_files()["iphone_17_pro"].read_text(encoding="utf-8")
