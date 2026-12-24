"""The project site: the homepage has its texts in both languages, and the small builder gets its robots."""

import importlib.util
import json
import re
import shutil
import subprocess
from pathlib import Path

import mujoco
import pytest

from robot_bones.server import export_text, make_scene

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
NODE = shutil.which("node")
# What home.js needs of the 3D view of the builder; it keeps the last scene it was given and the view made of it.
VIEWER_STAND_IN = """
const point = () => ({ x: 0, y: 0, z: 0 });
export const T = { Vector3: class { constructor(x, y, z) { Object.assign(this, { x, y, z }); } } };
export class Viewer {
  constructor() {
    this.controls = { target: point() }; this.renderer = { domElement: { style: {} } };
    this.camera = { position: point(), setViewOffset() {}, clearViewOffset() {} };
    globalThis.__viewer = this;
  }
  clear() {}
  add(scene) { this.last = scene; this.view = { vis: {}, refresh() {} }; return this.view; }
  fit() {}
  track() {}
}
"""
# What home.js needs of the simulation of the builder: a robot that moves at the commanded speed.
SIM_STAND_IN = """
globalThis.__sims = [];
export const loadMujoco = async () => ({});
export class Sim {
  constructor(mj, xml) {
    Object.assign(this, { xml, dt: 0.002, fallen: false, steps: 0, resets: 0, pos: [0, 0, 0.3] });
    globalThis.__sims.push(this);
  }
  autoStiffness() { return 3; }
  setStiffness(k) { this.k = k; }
  reset() { this.resets++; this.fallen = false; this.pos = [0, 0, 0.3]; }
  step(n) { this.steps += n; this.pos[0] += n * this.dt * this.gait.cmd.vx; }
  apply(view) { this.applied = view; }
  basePos() { return this.pos; }
  dispose() { this.disposed = true; }
}
export class Gait { constructor() { this.ok = true; this.cmd = { on: false, vx: 0, vy: 0, wz: 0 }; } }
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


@pytest.fixture(scope="module")
def models(tool):
    """The MuJoCo models of the small builder on the same 2 x 2 grid."""
    saved = tool.HERO_AXES, tool.HERO_MOTORS
    tool.HERO_AXES = {"thigh_len": (140.0, 300.0), "shank_len": (180.0, 380.0)}
    tool.HERO_MOTORS = ("rs06", "rs04")
    try:
        return tool.hero_models()
    finally:
        tool.HERO_AXES, tool.HERO_MOTORS = saved


NUMBER = re.compile(r"-?\d+\.?\d*(?:[eE][-+]?\d+)?")


def same_model(a: str, b: str) -> bool:
    """Two MJCF texts that differ at most in how their numbers are written."""
    numbers = [float(n) for n in NUMBER.findall(a)], [float(n) for n in NUMBER.findall(b)]
    return NUMBER.sub("0", a) == NUMBER.sub("0", b) and numbers[0] == pytest.approx(numbers[1], rel=1e-8, abs=1e-12)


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
    pages = "".join((SITE / name).read_text(encoding="utf-8") for name in ("home.html", "paper.html", "og.html"))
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
    assert (tmp_path / "home.css").is_file()
    for script in re.findall(r'<script type="module" src="([^"]+)">', en):  # and blend.js, which home.js imports
        assert (tmp_path / script).is_file(), script
    assert (tmp_path / "blend.js").is_file()
    # the keys that drive the robot, the three states of the button and the frame of the 3D lineup
    assert en.count("data-key=") == 4 and 'data-run="Run physics"' in en and 'data-stop="结束仿真"' in zh
    assert 'data-sim="data/hero_sim_"' in en and 'data-sim="../data/hero_sim_"' in zh
    assert 'id="lineup" data-src="builder/data/" data-open="builder/index.html?lang=en"' in en
    for picture in re.findall(r'(?:src|poster)="(img/[^"]+)"', en):
        assert (tmp_path / picture).is_file(), picture
    # the clip of the build in Fusion, the report of its comparison with MuJoCo and the link to that chapter
    assert 'src="img/fusion-build.mp4" poster="img/fusion-build.jpg"' in en and "../img/fusion-build.mp4" in zh
    assert "frames: 70 in each row" in en and "frames: 70 in each row" in zh
    assert 'href="docs/en/user/fusion.html"' in en and 'href="../docs/zh/user/fusion.html"' in zh


def _jpeg_size(path):
    """Width and height of a JPEG file, read from its frame header."""
    data = path.read_bytes()
    at = 2
    while at < len(data):
        marker, length = data[at + 1], int.from_bytes(data[at + 2 : at + 4], "big")
        if 0xC0 <= marker <= 0xCF and marker not in (0xC4, 0xC8, 0xCC):
            return int.from_bytes(data[at + 7 : at + 9], "big"), int.from_bytes(data[at + 5 : at + 7], "big")
        at += 2 + length
    raise ValueError(f"{path} has no frame header")


def test_pages_carry_the_tags_for_link_previews(tool, hero, tmp_path):
    """Each homepage names the card of its language; with the site's address the addresses are absolute."""

    def tags(page):
        return dict(re.findall(r'<meta property="(og:[\w:]+)" content="([^"]*)">', page))

    tool.write_home(tmp_path, hero)
    en = tags((tmp_path / "index.html").read_text(encoding="utf-8"))
    zh = tags((tmp_path / "zh" / "index.html").read_text(encoding="utf-8"))
    assert en["og:image"] == "img/og-en.jpg" and zh["og:image"] == "../img/og-zh.jpg" and "og:url" not in en
    assert en["og:title"] == TEXTS["texts"]["title"]["en"] and zh["og:title"] == TEXTS["texts"]["title"]["zh"]
    assert en["og:locale"] == "en_US" and zh["og:locale"] == "zh_CN" and zh["og:locale:alternate"] == "en_US"
    assert en["og:image:alt"] and zh["og:image:alt"] != en["og:image:alt"]
    for language in ("en", "zh"):
        card = tmp_path / "img" / f"og-{language}.jpg"
        assert _jpeg_size(card) == (int(en["og:image:width"]), int(en["og:image:height"])) == (1200, 630)
        assert card.stat().st_size < 300_000, "small enough for every preview service"

    tool.write_home(tmp_path, hero, base_url="https://bones.example/")
    en_page = (tmp_path / "index.html").read_text(encoding="utf-8")
    en, zh = tags(en_page), tags((tmp_path / "zh" / "index.html").read_text(encoding="utf-8"))
    assert en["og:url"] == "https://bones.example/" and zh["og:url"] == "https://bones.example/zh/"
    assert en["og:image"] == "https://bones.example/img/og-en.jpg"
    assert zh["og:image"] == "https://bones.example/img/og-zh.jpg"
    assert '<meta name="twitter:card" content="summary_large_image">' in en_page


def test_builder_pages_get_the_tags_for_link_previews(tool, tmp_path):
    from robot_bones.static_site import WEB_DIR

    for name in ("index.html", "motors.html"):
        page = tmp_path / name
        page.write_text((WEB_DIR / name).read_text(encoding="utf-8"), encoding="utf-8")
        tool.add_preview_tags(page, "What the page is & does.", "The card.", "https://bones.example")
        text = page.read_text(encoding="utf-8")
        head = text[: text.index("</head>")]
        assert f'<meta property="og:url" content="https://bones.example/builder/{name}">' in head
        assert '<meta property="og:image" content="https://bones.example/img/og-en.jpg">' in head
        assert '<meta property="og:description" content="What the page is &amp; does.">' in head
        assert re.search(r'<meta property="og:title" content="Bones: [a-z ]+">', head)
        assert text.count("</head>") == 1 and text.count("og:image:alt") == 1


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


def test_small_builder_models_hold_each_grid_node(tool, models):
    assert list(models) == ["rs06", "rs04"]
    for name, pack in models.items():
        assert len(pack["nodes"]) == 4 and all(len(node) == len(pack["parts"]) - 1 for node in pack["nodes"])
        # the parts with the numbers of the last node between them are the model of that robot
        last = pack["nodes"][3]
        pairs = zip(pack["parts"], last, strict=False)
        text = "".join(part + repr(number) for part, number in pairs) + pack["parts"][-1]
        request = {"name": "asimpledog", "format": "mjcf", "overrides": {"thigh_len": 300.0, "shank_len": 380.0}}
        if name != tool.HERO_ALIAS:
            request["motors"] = {tool.HERO_ALIAS: {"file": name}}
        assert same_model(text, export_text(request)[0]), name


@pytest.mark.skipif(NODE is None, reason="node is not installed")
@pytest.mark.parametrize("motion", ["", "reduce"])
def test_small_builder_follows_its_controls(tool, hero, models, tmp_path, motion):
    """home.js runs in Node with a stand-in page: a motor button and a slider change the robot that is drawn."""
    tool.write_home(tmp_path, hero)
    (tmp_path / "data").mkdir()
    (tmp_path / "data" / "hero.json").write_text(json.dumps(hero), encoding="utf-8")
    for name, pack in models.items():
        (tmp_path / "data" / f"hero_sim_{name}.json").write_text(json.dumps(pack), encoding="utf-8")
    (tmp_path / "builder").mkdir()
    (tmp_path / "builder" / "viewer.js").write_text(VIEWER_STAND_IN, encoding="utf-8")
    (tmp_path / "builder" / "sim.js").write_text(SIM_STAND_IN, encoding="utf-8")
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

    # The physics. It starts with the model of the robot on the screen: at the last node, the exported one.
    sim = seen["sim"]
    assert (sim["label"], sim["pressed"], sim["pad"], sim["caption"]) == ("stop", "true", True, "drive")
    assert sim["stiffness"] == 3
    corner = {"thigh_len": 300.0, "shank_len": 380.0}
    request = {"name": "asimpledog", "format": "mjcf", "motors": {"rs06": {"file": "rs04"}}}
    assert same_model(sim["corner"], export_text({**request, "overrides": corner})[0])
    # W walks forward for as long as it is down, the camera goes with the robot, and R brings both back
    assert sim["forward"] == {"on": True, "vx": 0.4, "vy": 0, "wz": 0} and sim["released"]["on"] is False
    walked = sim["walked"]
    assert walked["steps"] == 500 and walked["drawn"] is True
    assert walked["robot"] == pytest.approx(0.4, abs=0.01) and walked["camera"] == walked["target"]
    assert walked["camera"] == pytest.approx(walked["robot"], abs=0.01)
    assert sim["fell"] == "fell"
    assert sim["reset"] == {"caption": "drive", "camera": pytest.approx(0, abs=1e-9), "resets": 2}
    # A slider change ends that simulation and starts one of the new robot. Between the nodes the model is mixed
    # from them: MuJoCo compiles it, and it has the mass of the robot built with these lengths.
    assert sim["edited"] == {"disposed": True, "label": "loading"}
    assert sim["middle"]["count"] == 2 and sim["middle"]["label"] == "stop"
    mixed = mujoco.MjModel.from_xml_string(sim["middle"]["xml"])
    exact = mujoco.MjModel.from_xml_string(export_text({**request, "overrides": {**corner, "thigh_len": 220.0}})[0])
    assert mixed.nbody == exact.nbody and mixed.nu == exact.nu
    assert mixed.body_mass == pytest.approx(exact.body_mass, rel=1e-4)
    assert mixed.body_pos == pytest.approx(exact.body_pos, abs=1e-5)
    assert sim["stopped"] == {"disposed": True, "label": "run", "pad": False, "caption": "still"}
