"""The project site: the homepage has its texts in both languages, and the small builder gets its robots."""

import importlib.util
import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from robot_bones.server import make_scene

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
NODE = shutil.which("node")
# What home.js needs of the 3D view of the builder; it keeps the last scene it was given.
VIEWER_STAND_IN = """
export class Viewer {
  constructor() {
    this.controls = {}; this.renderer = { domElement: { style: {} } };
    this.camera = { setViewOffset() {}, clearViewOffset() {} };
    globalThis.__viewer = this;
  }
  clear() {}
  add(scene) { this.last = scene; return { vis: {}, refresh() {} }; }
  fit() {}
}
"""
TEXTS = json.loads((SITE / "home.json").read_text(encoding="utf-8"))


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("build_site", ROOT / "tools" / "build_site.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def hero(tool):
    """The data of the small builder on a 2 x 2 grid with two motors, which builds in a few seconds."""
    saved = tool.HERO_AXES, tool.HERO_MOTORS
    tool.HERO_AXES = {"thigh_len": (140.0, 300.0), "shank_len": (180.0, 380.0)}
    tool.HERO_MOTORS = ("rs06", "rs04")
    try:
        return tool.hero_data()
    finally:
        tool.HERO_AXES, tool.HERO_MOTORS = saved


def opened(base: dict, delta: dict) -> dict:
    """Undo ``_delta`` the way home.js does."""
    out = dict(base)
    for key, change in delta.items():
        if "all" in change:
            out[key] = change["all"]
        else:
            out[key] = [change["at"].get(str(i), item) for i, item in enumerate(base[key])]
    return out


def test_every_text_has_both_languages():
    for key, text in TEXTS["texts"].items():
        assert set(text) == {"en", "zh"}, key
        assert text["en"].strip() and text["zh"].strip(), key
        if key != "other_name":  # the link to the other language is written in that language
            assert not re.search(r"[\u4e00-\u9fff]", text["en"]), f"{key}: Chinese in the English text"


def test_every_text_is_used():
    pages = (SITE / "home.html").read_text(encoding="utf-8") + (SITE / "paper.html").read_text(encoding="utf-8")
    slots = set(re.findall(r"\{\{(\w+)\}\}", pages))
    assert set(TEXTS["texts"]) <= slots, sorted(set(TEXTS["texts"]) - slots)


def test_pages_render_in_both_languages(tool, hero, tmp_path):
    tool.write_home(tmp_path, hero)
    en = (tmp_path / "index.html").read_text(encoding="utf-8")
    zh = (tmp_path / "zh" / "index.html").read_text(encoding="utf-8")
    for page in (en, zh):
        assert "{{" not in page and "{motor_count}" not in page and "{robot_count}" not in page
        assert page.count('name="motor"') == 2 and 'value="rs06" checked' in page
        assert 'id="paper"' not in page
    assert '<html lang="en">' in en and '<html lang="zh-CN">' in zh
    assert 'href="builder/index.html?lang=en' in en and 'href="../builder/index.html?lang=zh' in zh
    assert 'href="docs/en/index.html"' in en and 'href="../docs/zh/index.html"' in zh
    links_to_chinese = r'<a [^>]*lang="zh-CN"[^>]*>.*?</a>'
    assert not re.search(r"[\u4e00-\u9fff]", re.sub(links_to_chinese, "", en)), "Chinese on the English page"
    # the tables list every maker of motors and every robot of the library, and the search output is the real one
    for maker, motors in (("Damiao", 24), ("CubeMars", 12), ("RobStride", 10), ("Unitree", 1)):
        assert f'<td><a href="builder/motors.html?lang=en">{maker}</a></td><td>{motors}</td>' in en
    assert "<code>asimpledog</code>" in en
    assert 'href="builder/motors.html?lang=en">Actuators</a>' in en and "../builder/motors.html?lang=zh" in zh
    assert re.search(r"rs10p\s+42\s+14\s+125", en)
    assert (tmp_path / "home.css").is_file() and (tmp_path / "home.js").is_file()
    for picture in re.findall(r'src="(img/[^"]+)"', en):
        assert (tmp_path / picture).is_file(), picture


def test_paper_section_appears_with_a_paper(tool, hero, tmp_path):
    paper = {
        "title": "A paper about Bones",
        "authors": "A. Author, B. Author",
        "url": "https://arxiv.org/abs/0000.00000",
    }
    tool.write_home(tmp_path, hero, {**TEXTS, "paper": paper})
    for name in ("index.html", "zh/index.html"):
        page = (tmp_path / name).read_text(encoding="utf-8")
        assert (
            'id="paper"' in page and "A paper about Bones" in page and 'href="https://arxiv.org/abs/0000.00000"' in page
        )


def test_small_builder_data_holds_each_grid_node(tool, hero):
    assert hero["robot"] == "asimpledog" and hero["start_motor"] == "rs06"
    assert [m["name"] for m in hero["motors"]] == ["rs06", "rs04"]
    assert hero["x"]["values"][0] <= hero["x"]["start"] <= hero["x"]["values"][-1]
    assert hero["y"]["values"][0] <= hero["y"]["start"] <= hero["y"]["values"][-1]
    assert len(hero["cells"]) == 2 and all(len(grid) == 4 for grid in hero["cells"])
    assert "motors" in hero["base"], "the viewer needs the motors of a scene"

    # the last node of the second motor, opened as the page opens it, is the robot built with those values
    first = opened(hero["base"], hero["cells"][1][0])
    last = opened(first, hero["cells"][1][3])
    direct = make_scene(
        {
            "name": "asimpledog",
            "overrides": {"thigh_len": 300.0, "shank_len": 380.0},
            "motors": {"rs06": {"file": "rs04"}},
        }
    )
    assert last["info"]["mass"] == pytest.approx(direct["info"]["mass"], abs=1e-4)
    assert len(last["geoms"]) == len(direct["geoms"])
    # the page mixes scenes item by item, so all of them list the same things in the same order
    for grid in hero["cells"]:
        scenes = [opened(hero["base"], grid[0])]
        scenes += [opened(scenes[0], delta) for delta in grid[1:]]
        for scene in scenes:
            assert len(scene["geoms"]) == len(hero["base"]["geoms"])
            assert [g.get("name") for g in scene["geoms"]] == [g.get("name") for g in hero["base"]["geoms"]]


@pytest.mark.skipif(NODE is None, reason="node is not installed")
@pytest.mark.parametrize("motion", ["", "reduce"])
def test_small_builder_follows_its_controls(tool, hero, tmp_path, motion):
    """home.js runs in Node with a stand-in page: a motor button and a slider change the robot that is drawn."""
    tool.write_home(tmp_path, hero)
    (tmp_path / "data").mkdir()
    (tmp_path / "data" / "hero.json").write_text(json.dumps(hero), encoding="utf-8")
    (tmp_path / "builder").mkdir()
    (tmp_path / "builder" / "viewer.js").write_text(VIEWER_STAND_IN, encoding="utf-8")
    (tmp_path / "package.json").write_text('{"type": "module"}', encoding="utf-8")
    run = [NODE, str(ROOT / "tests" / "site_home.mjs"), str(tmp_path), motion]
    out = subprocess.run(run, capture_output=True, text=True, timeout=60)
    assert out.returncode == 0, out.stderr[-800:]
    seen = json.loads(out.stdout.strip().splitlines()[-1])
    assert seen["errors"] == []
    radius = {m["name"]: m["d_body"] / 2000 for m in hero["motors"]}
    assert seen["start"]["stator"] == pytest.approx(radius["rs06"], abs=1e-5)
    for m in hero["motors"]:  # the drawn motor has the diameter of the chosen one, and the readout names its torque
        assert seen["motors"][m["name"]]["stator"] == pytest.approx(radius[m["name"]], abs=1e-5), m["name"]
        assert float(seen["motors"][m["name"]]["tau"]) == m["tau_peak"]
    assert seen["motors"]["rs04"]["mass"] > seen["motors"]["rs06"]["mass"] + 5
    assert seen["long"]["mass"] > seen["motors"]["rs04"]["mass"] and seen["long"]["shown"] == "300 mm"
