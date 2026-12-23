"""The in-browser physics (web/sim.js on MuJoCo's WebAssembly build), run headless in Node.
Skipped when Node is not installed."""

import json
import shutil
import subprocess
from pathlib import Path

import mujoco
import numpy as np
import pytest

from robot_bones.server import export_text
from robot_bones.terrain import terrain_payload

NODE = shutil.which("node")
SCRIPT = Path(__file__).with_name("sim_walk.mjs")
pytestmark = pytest.mark.skipif(NODE is None, reason="node is not installed")


def run_sim(tmp_path, req, terrain=None):
    xml = tmp_path / "model.xml"
    xml.write_text(export_text({**req, "format": "mjcf"})[0], encoding="utf-8")
    args = [NODE, str(SCRIPT), str(xml)]
    if terrain:
        tj = tmp_path / "terrain.json"
        tj.write_text(json.dumps(terrain_payload(terrain)), encoding="utf-8")
        args += [str(tj), str(tmp_path / "injected.xml")]
    out = subprocess.run(args, capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr[-800:]
    return json.loads(out.stdout.strip().splitlines()[-1])


@pytest.mark.parametrize(
    "req",
    [
        {"name": "asimpledog"},
        {"name": "asimpledog", "preset": "circular_090"},
        {"name": "asimpledog", "preset": "knees_radial_inward"},
        {"name": "go2"},
        {"name": "spot"},
        {"name": "anymal_c"},
        {"name": "mini_cheetah"},
        {"name": "b2"},
        {"name": "anymal_b"},
    ],
    ids=lambda r: r["name"] + ("-" + r["preset"] if "preset" in r else ""),
)
def test_quadruped_stands_and_trots(tmp_path, req):
    r = run_sim(tmp_path, req)
    assert r["gait"] and r["feet"] == 4
    assert r["stiffness"] is not None and r["stiffness"] <= 8, (
        "stands and passes the trot probe with at most 8x the default servo gains"
    )
    assert not r["stand"]["fallen"] and r["stand"]["tilt"] < 0.05
    assert abs(r["stand"]["load"] - 1.0) < 0.05, "the feet carry the weight"
    assert not any(r[k]["fallen"] for k in ("walk", "turn", "back", "stop"))
    assert 1.1 < r["walk"]["base"][0] < 1.6, "0.3 m/s for 5 s, less the ramp at the start"
    assert abs(r["walk"]["base"][1]) < 0.15 and abs(r["walk"]["yaw"]) < 0.15, "holds its heading"
    dyaw = (r["turn"]["yaw"] - r["walk"]["yaw"] + np.pi) % (2 * np.pi) - np.pi
    assert 1.3 < dyaw < 2.3, "0.6 rad/s for 3 s, give or take the overshoot"
    moved = np.hypot(r["back"]["base"][0] - r["turn"]["base"][0], r["back"]["base"][1] - r["turn"]["base"][1])
    assert 0.3 < moved < 0.7, "backs up at 0.18 m/s for 3 s"
    soft = r["soft"]
    assert not soft["fallen"] and soft["tilt"] < 0.05, "stands with the exported (1x) gains"
    assert abs(soft["base"][2] - r["z0"]) < 0.02 * r["z0"], "and does not sag: the weight goes through the feedforward"


def test_biped_and_arm_load(tmp_path):
    g1 = run_sim(tmp_path, {"name": "g1"})
    assert g1["feet"] == 2 and not g1["gait"] and g1["stiffness"] is None
    arm = run_sim(tmp_path, {"name": "ur5e"})
    assert arm["feet"] == 0 and arm["stand"]["base"] is None and arm["stand"]["use"] < 0.5


def test_terrain_injected_in_the_browser_matches_the_generator(tmp_path):
    cfg = {"type": "curriculum"}
    r = run_sim(tmp_path, {"name": "asimpledog"}, terrain=cfg)
    assert not r["stand"]["fallen"]
    a = mujoco.MjModel.from_xml_path(str(tmp_path / "injected.xml"))
    b = mujoco.MjModel.from_xml_string(export_text({"name": "asimpledog", "format": "mjcf", "terrain": cfg})[0])
    assert a.hfield_nrow[0] == b.hfield_nrow[0] and a.hfield_ncol[0] == b.hfield_ncol[0]
    assert np.allclose(a.hfield_size, b.hfield_size, atol=1e-3)
    ha, hb = a.hfield_data * a.hfield_size[0, 2], b.hfield_data * b.hfield_size[0, 2]
    assert np.abs(ha - hb).max() < 1.5e-3, "heights agree to the 1 mm the payload is quantised to"
    assert np.allclose(a.geom("terrain").pos, b.geom("terrain").pos, atol=1e-3)


TERRAIN_SCRIPT = Path(__file__).with_name("sim_terrain.mjs")


@pytest.mark.parametrize("kind", ["rough", "slope_up", "slope_down", "stairs_up", "stairs_down", "boxes"])
def test_asimpledog_trots_over_terrain(tmp_path, kind):
    xml = tmp_path / "model.xml"
    xml.write_text(export_text({"name": "asimpledog", "format": "mjcf"})[0], encoding="utf-8")
    tj = tmp_path / "terrain.json"
    tj.write_text(json.dumps(terrain_payload({"type": kind})), encoding="utf-8")
    out = subprocess.run(
        [NODE, str(TERRAIN_SCRIPT), str(xml), str(tj), "0.3", "12"], capture_output=True, text=True, timeout=180
    )
    assert out.returncode == 0, out.stderr[-800:]
    r = json.loads(out.stdout.strip().splitlines()[-1])
    assert r["lookup"] < 1e-3, "ground() reads the same heights the generator wrote"
    assert r["fell"] is None and r["tilt"] < 0.7
    assert r["base"][0] > 1.8, "gets most of the way to the rim (stairs are taken at a walking pace)"
    assert abs(r["base"][1]) < 0.3
    assert abs(r["base"][2] - r["ground"] - r["z0"]) < 0.12, "keeps its standing height above the ground it is on"


def test_design_map_trots_every_cell(tmp_path):
    """tools/design_map.mjs: a 3 x 3 map of asimpledog over thigh and shank length, every cell on its own model."""
    from robot_bones.server import design_map

    m = design_map({"name": "asimpledog", "nx": 3, "ny": 3}, xml=True)
    f = tmp_path / "grid.json"
    f.write_text(json.dumps({"name": "asimpledog", **m}), encoding="utf-8")
    tool = Path(__file__).parents[1] / "tools" / "design_map.mjs"
    out = subprocess.run([NODE, str(tool), str(f), "0.4", "6"], capture_output=True, text=True, timeout=240)
    assert out.returncode == 0, out.stderr[-800:]
    r = json.loads(out.stdout.strip().splitlines()[-1])
    res = r["results"]
    assert len(res) == 9 and all(c["ok"] and not c["fell"] for c in res), "all nine walk on flat ground"
    assert all(2.0 < c["dist"] < 2.6 for c in res), "0.4 m/s for 6 s, less the ramp at the start"
    cot = [c["cot"] for c in res]
    assert 0.5 < cot[4] < 0.9, "the current design, in the middle"
    assert cot[6] > 2 * min(cot), "short thigh with a long shank costs this controller the most"
    assert res[6]["use"] > res[0]["use"], "and loads the motors more than the short-legged corner"


def test_trot_log_records_joints_feet_and_base(tmp_path):
    """tools/trot_log.mjs: 100 rows a second with torque, angle and speed of every joint, the foot forces and the
    base position. The torques stay inside the motors' limits and the feet carry the weight on average."""
    xml, csv = tmp_path / "asimpledog.xml", tmp_path / "log.csv"
    xml.write_text(export_text({"name": "asimpledog", "format": "mjcf"})[0], encoding="utf-8")
    tool = Path(__file__).parents[1] / "tools" / "trot_log.mjs"
    out = subprocess.run([NODE, str(tool), str(xml), str(csv), "0.4", "3"], capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr[-800:]
    head, *rows = csv.read_text(encoding="utf-8").strip().split("\n")
    cols = head.split(",")
    data = np.array([[float(v) for v in r.split(",")] for r in rows])
    m = mujoco.MjModel.from_xml_path(str(xml))
    joints = [m.joint(m.actuator_trnid[a, 0]).name for a in range(m.nu)]
    assert cols[0] == "time_s" and cols[1 : 1 + m.nu] == [f"{j}_torque_Nm" for j in joints]
    assert cols[1 + m.nu] == "FL_hfe_angle_rad" and cols[1 + 2 * m.nu] == "FL_hfe_speed_rad_s"
    assert cols[-3:] == ["base_x_m", "base_y_m", "base_z_m"] and len(cols) == 1 + 3 * m.nu + 4 + 3
    assert data.shape == (300, len(cols)) and np.allclose(np.diff(data[:, 0]), 0.01, atol=1e-6)
    tau = data[:, 1 : 1 + m.nu]
    assert np.all(np.abs(tau) <= m.actuator_forcerange[:, 1] + 1e-6) and np.abs(tau).max() > 5
    feet = data[:, 1 + 3 * m.nu : 5 + 3 * m.nu]
    weight = float(m.body_subtreemass[1]) * 9.81
    assert feet.min() >= 0 and (feet == 0).any(), "a trot lifts feet"
    assert 0.85 < feet.sum(axis=1).mean() / weight < 1.15
    assert 0.8 < data[-1, -3] - data[0, -3] < 1.3, "0.4 m/s for 3 s, less the ramp at the start"
    table = out.stdout.strip().split("\n")
    assert "300 rows" in table[0] and len(table) == 2 + m.nu
    kfe = next(line.split() for line in table if line.startswith("FL_kfe"))
    assert np.isclose(float(kfe[1]), np.abs(tau[:, joints.index("FL_kfe")]).max(), atol=0.006)
