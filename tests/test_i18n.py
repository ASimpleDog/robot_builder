"""The two languages of the viewer and of the robot files.

The viewer's source texts are Chinese and ``web/i18n.js`` holds the English of each. The robot files are English and
their ``zh`` block, with ``texts.py``, holds the Chinese.
"""

import json
import re
from html.parser import HTMLParser

import pytest
import yaml

from robot_bones.mjcf import build
from robot_bones.scene import scene_from_build
from robot_bones.server import robots_index
from robot_bones.spec import PACKAGE_DIR, SpecError, list_robots, load_spec, resolve
from robot_bones.texts import FOOT_RADIUS, foot_offset_desc, imported_zh, offset_desc, zh_texts

WEB = PACKAGE_DIR / "web"
CJK = re.compile(r"[\u4e00-\u9fff]")


def _string(src, i):
    quote, i = src[i], i + 1
    while src[i] != quote:
        i += 2 if src[i] == "\\" else 1
    return i + 1


def _template(src, i):
    """Read a template literal from the index after its opening backtick: its key (the text parts joined by ``{}``)
    and the index after the closing backtick."""
    parts, cur = [], []
    while src[i] != "`":
        if src[i] == "\\":
            cur.append(src[i : i + 2])
            i += 2
        elif src.startswith("${", i):
            parts.append("".join(cur))
            cur, depth, i = [], 1, i + 2
            while depth:  # the expression can hold braces, strings and templates of its own
                c = src[i]
                if c == "`":
                    i = _template(src, i + 1)[1]
                elif c in "'\"":
                    i = _string(src, i)
                else:
                    depth += (c == "{") - (c == "}")
                    i += 1
        else:
            cur.append(src[i])
            i += 1
    parts.append("".join(cur))
    return "{}".join(parts), i + 1


def tr_keys(src):
    """The texts that a script passes to tr(): tr('...') calls and tr`...` templates."""
    keys = [m.group(1).replace("\\'", "'") for m in re.finditer(r"\btr\('((?:[^'\\]|\\.)*)'\)", src)]
    return keys + [_template(src, m.end())[0] for m in re.finditer(r"\btr`", src)]


def english():
    src = (WEB / "i18n.js").read_text(encoding="utf-8")
    return json.loads(src[src.index("export const EN = ") + len("export const EN = ") :].rstrip().rstrip(";"))


def test_every_text_of_the_viewer_has_english():
    en = english()
    used = set()
    for name in ("app.js", "viewer.js", "motors.js"):
        used |= set(tr_keys((WEB / name).read_text(encoding="utf-8")))
    assert len(used) > 300
    assert sorted(used - set(en)) == []
    assert sorted(set(en) - used) == []  # no entry that the page does not use
    for key, text in en.items():
        assert not CJK.search(text), key
        holes = key.count("{}")
        assert all(int(i) < holes for i in re.findall(r"\{(\d+)\}", text)), key


def test_no_chinese_text_outside_tr_in_the_scripts():
    for name in ("app.js", "viewer.js", "sim.js", "motors.js"):
        src = (WEB / name).read_text(encoding="utf-8")
        code = re.sub(r"//[^\n]*", "", src)
        code = re.sub(r"\btr\('(?:[^'\\]|\\.)*'\)", "", code)
        out, i = [], 0
        for m in re.finditer(r"\btr`", code):  # drop the tr templates, keep the code between them
            if m.start() < i:
                continue
            out.append(code[i : m.start()])
            i = _template(code, m.end())[1]
        out.append(code[i:])
        left = [line.strip()[:80] for line in "".join(out).split("\n") if CJK.search(line)]
        # the language button names Chinese in Chinese
        assert [x for x in left if "'中文'" not in x] == [], name


@pytest.mark.parametrize("page", ["index.html", "motors.html"])
def test_a_page_has_english_for_each_chinese_text(page):
    missing = []

    class Page(HTMLParser):
        def __init__(self):
            super().__init__()
            self.stack = []

        def handle_starttag(self, tag, attrs):
            attrs = dict(attrs)
            if tag not in ("meta", "link", "path", "circle", "br", "input"):
                self.stack.append(attrs)
            for a in ("title", "aria-label"):
                if CJK.search(attrs.get(a) or "") and f"data-en-{a}" not in attrs:
                    missing.append((tag, a, attrs[a]))

        def handle_endtag(self, tag):
            if self.stack:
                self.stack.pop()

        def handle_data(self, data):
            if CJK.search(data) and "data-en" not in (self.stack[-1] if self.stack else {}):
                missing.append(("text", data.strip()))

    Page().feed((WEB / page).read_text(encoding="utf-8"))
    assert missing == []


@pytest.mark.parametrize("name", list_robots())
def test_robot_file_is_english_with_chinese_texts(name):
    robot = resolve(load_spec(name))
    texts = [robot.label, robot.description] + [p.desc + p.group for p in robot.params]
    texts += [(v or {}).get("label", "") for v in robot.presets.values()]
    assert not [t for t in texts if CJK.search(t)]
    zh = zh_texts(robot)
    assert zh.get("description")
    assert [p.name for p in robot.params if p.desc and p.name not in zh.get("params", {})] == []
    assert sorted({p.group for p in robot.params if p.group} - set(zh.get("groups", {}))) == []


def test_importer_sentences_have_chinese():
    assert imported_zh(offset_desc("x", "hip_joint", None)) == "hip_joint 轴相对机身原点的 x 向偏移"
    assert imported_zh(offset_desc("z", "calf_joint", "thigh_joint")) == "calf_joint 轴相对 thigh_joint 轴的 z 向偏移"
    assert imported_zh(foot_offset_desc("y", "KFE")) == "足端中心相对 KFE 轴的 y 向偏移"
    assert imported_zh(FOOT_RADIUS) == "球形足端半径"
    assert imported_zh("Trunk height") is None


def test_scene_and_index_carry_the_chinese_texts():
    robot = resolve(load_spec("asimpledog"))
    scene = scene_from_build(build(robot, scene=False))
    assert scene["label"] == "ASimpleDog" and "label" not in scene["zh"]
    assert scene["zh"]["params"]["thigh_len"] == "髋点 H 到膝轴的距离"
    assert scene["zh"]["groups"] == {"Trunk": "身体", "Hip": "髋", "Leg": "腿", "Sensors": "传感器"}
    entry = next(r for r in robots_index() if r["name"] == "motor_demo")
    assert entry["label"] == "Single motor (RS06)" and entry["zh"]["label"] == "单电机演示（RS06）"
    go2 = next(r for r in robots_index() if r["name"] == "go2")
    assert "label" not in go2["zh"] and go2["zh"]["description"].startswith("Unitree 小狗")


def test_zh_block_is_checked():
    text = "name: t\nzh: {title: 机器人}\nbase: {name: b, shape: {type: box, size: [10, 10, 10]}}\n"
    with pytest.raises(SpecError, match="'zh' has no key 'title'"):
        resolve(yaml.safe_load(text))
    with pytest.raises(SpecError, match="'zh.params' must be a mapping"):
        resolve(yaml.safe_load(text.replace("{title: 机器人}", "{params: 长度}")))
