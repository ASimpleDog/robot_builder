"""The appearance meshes of the library motors: the packs, the motor page data, the server route, the static copy."""

import json
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from robot_bones import list_motors, load_motor, skins

SOURCES = {  # where each maker publishes its models
    "RobStride": "https://github.com/RobStride/Product_Information",
    "Damiao": "https://github.com/dmBots",
    "CubeMars": "https://github.com/Darrell-Song/CubeMars",
}
NO_MESH = ["go_m8010_6"]  # Unitree publishes no model of its motor
WITH_MESH = [name for name in list_motors() if name not in NO_MESH]
NO_BACK = {"edulite05", "rs00", "rs02_ip67", "rs05", "rs10p"}  # RobStride motors whose housing is one cylinder
PINS = {  # locating pins that stand above the output face, mm
    "ak45_36": 2.0,
    "dm_j10010l": 3.0,
    "dm_jh11_51": 1.6,
    "dm_jh11_101": 1.6,
    "dm_jh14_51": 2.4,
    "dm_jh14_101": 2.4,
    "dm_jh17_51": 2.0,
    "dm_jh17_101": 2.0,
    "dm_jh20_51": 5.0,
    "dm_jh20_101": 5.0,
}
LUGS = {"dm_j10010": 4.0}  # mounting lugs that reach beyond the body cylinder, mm on the radius


@pytest.mark.parametrize("name", WITH_MESH)
def test_a_motor_mesh_fits_the_cylinders_of_its_file(name):
    """The mesh is in the motor frame: mounting face at z = 0, output towards +z, and as long as the motor file."""
    manifest, meshes = skins.load_motor_pack(name)
    motor = load_motor(name)
    assert list(manifest["links"]) == ["motor"] and len(meshes) == 1
    assert manifest["source"].startswith(SOURCES[motor.vendor])
    v, g = meshes[0]["verts"] * 1000.0, motor.geometry
    assert 8000 < len(meshes[0]["faces"]) < 25000
    assert v[:, 2].max() == pytest.approx(g["h_flange"] + PINS.get(name, 0.0), abs=0.05), "the output face"
    assert v[:, 2].min() == pytest.approx(-(g["h_body"] + g["h_back"]), abs=0.05), "the back face"
    r = np.hypot(v[:, 0], v[:, 1])
    assert np.percentile(r, 50) <= g["d_body"] / 2 + 0.05
    if name != "rs02_ip67":  # its cable leaves the housing sideways
        assert r.max() == pytest.approx(g["d_body"] / 2 + LUGS.get(name, 0.0), abs=1.0), "the body cylinder"
    assert (g["h_back"] == 0) == (g["d_back"] == 0)
    if motor.vendor == "RobStride":
        assert (g["h_back"] == 0) == (name in NO_BACK)


def test_a_motor_without_a_model_of_its_maker_has_no_mesh():
    assert [name for name in list_motors() if not skins.has_motor_skin(name)] == NO_MESH
    assert skins.read_motor_pack("go_m8010_6") is None


def test_a_motor_pack_can_be_written_and_read(tmp_path, monkeypatch):
    monkeypatch.setenv("BONES_HOME", str(tmp_path))
    verts = np.array([[0, 0, 0], [0.01, 0, 0], [0, 0.01, 0], [0, 0, 0.01]])
    faces = np.array([[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]])
    path = skins.write_motor_pack("mine", verts, faces, [0.3, 0.3, 0.3, 1], {"source": "a test"})
    assert path == tmp_path / "motor_skins" / "mine.rgsk" and skins.has_motor_skin("mine")
    manifest, meshes = skins.load_motor_pack("mine")
    assert manifest["source"] == "a test" and np.allclose(meshes[0]["verts"], verts, atol=1e-6)
    assert np.array_equal(meshes[0]["faces"], faces)
    assert skins.has_motor_skin("rs06"), "the motors of the package are still found"
    assert not skins.has_motor_skin("nothing") and skins.read_motor_pack("nothing") is None


def test_the_motor_page_gets_the_meshes(tmp_path):
    from http.server import ThreadingHTTPServer

    from robot_bones.server import Handler, motors_payload

    assert [m["name"] for m in motors_payload()["motors"] if not m["has_skin"]] == NO_MESH
    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        with urllib.request.urlopen(f"{base}/api/motor_skin?name=rs06") as r:
            assert r.read() == skins.read_motor_pack("rs06")
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"{base}/api/motor_skin?name=nothing")
        assert e.value.code == 404
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(f"{base}/api/motor_skin?name=go_m8010_6")
        assert e.value.code == 404
        with urllib.request.urlopen(f"{base}/api/motors") as r:
            assert [m["name"] for m in json.load(r)["motors"] if not m["has_skin"]] == NO_MESH
    finally:
        server.shutdown()


def test_the_static_copy_holds_the_meshes(tmp_path):
    from robot_bones.static_site import write_motor_meshes

    motors = write_motor_meshes(tmp_path)
    assert sorted(f.name for f in tmp_path.iterdir()) == sorted(f"motor_skin_{name}.bin" for name in WITH_MESH)
    assert (tmp_path / "motor_skin_rs06.bin").read_bytes() == skins.read_motor_pack("rs06")
    assert sorted(m["name"] for m in motors["motors"] if m["has_skin"]) == sorted(WITH_MESH)
