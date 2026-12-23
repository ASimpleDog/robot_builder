"""The colours and the logo: docs/design/tokens.json is the one source, and the copies in the code agree with it."""

import json
import math
import re
from pathlib import Path

import pytest

from robot_bones.shapes import COLORS

ROOT = Path(__file__).resolve().parents[1]
WEB = ROOT / "src" / "robot_bones" / "web"
ICONS = ROOT / "docs" / "design" / "icons"
TOKENS = json.loads((ROOT / "docs" / "design" / "tokens.json").read_text(encoding="utf-8"))["color"]


def lch(text: str) -> tuple[float, float, float]:
    """Return lightness, chroma and hue of an ``oklch(L C H)`` string."""
    found = re.fullmatch(r"oklch\(([\d.]+) ([\d.]+) ([\d.]+)\)", text.strip())
    assert found, text
    return tuple(float(v) for v in found.groups())


def to_srgb(lightness: float, chroma: float, hue: float) -> tuple[list[float], bool]:
    """Convert OKLCH to sRGB. Return the three channels (0 to 1) and whether the colour lies inside sRGB."""
    a, b = chroma * math.cos(math.radians(hue)), chroma * math.sin(math.radians(hue))
    lms = (
        (lightness + 0.3963377774 * a + 0.2158037573 * b) ** 3,
        (lightness - 0.1055613458 * a - 0.0638541728 * b) ** 3,
        (lightness - 0.0894841775 * a - 1.2914855480 * b) ** 3,
    )
    linear = (
        4.0767416621 * lms[0] - 3.3077115913 * lms[1] + 0.2309699292 * lms[2],
        -1.2684380046 * lms[0] + 2.6097574011 * lms[1] - 0.3413193965 * lms[2],
        -0.0041960863 * lms[0] - 0.7034186147 * lms[1] + 1.7076147010 * lms[2],
    )
    inside = all(-0.0005 <= v <= 1.0005 for v in linear)
    clipped = [min(1.0, max(0.0, v)) for v in linear]
    return [12.92 * v if v <= 0.0031308 else 1.055 * v ** (1 / 2.4) - 0.055 for v in clipped], inside


def to_hex(rgb: list[float]) -> str:
    return "#" + "".join(f"{round(v * 255):02x}" for v in rgb)


@pytest.mark.parametrize("name", sorted(TOKENS))
def test_hex_is_the_oklch_value_and_lies_inside_srgb(name):
    rgb, inside = to_srgb(*lch(TOKENS[name]["oklch"]))
    assert inside, f"{name} is outside sRGB"
    assert to_hex(rgb) == TOKENS[name]["hex"]


def test_style_sheet_has_the_same_values():
    css = (WEB / "style.css").read_text(encoding="utf-8")
    variables = dict(re.findall(r"--([a-z0-9-]+): (oklch\([^)]*\));", css))
    names = ["ink", "ink-2", "muted", "line", "hair", "paper", "panel", "signal", "signal-deep", "spark"]
    for name in [*names, "warn", "error", "blue"]:
        assert lch(variables[name]) == lch(TOKENS[name]["oklch"]), name


def test_homepage_has_the_same_values():
    css = (ROOT / "site" / "home.css").read_text(encoding="utf-8")
    variables = dict(re.findall(r"--([a-z0-9-]+): (oklch\([^)]*\));", css))
    assert {"ink", "paper", "panel", "signal"} <= set(variables)
    for name, value in variables.items():
        assert lch(value) == lch(TOKENS[name]["oklch"]), name
    # every other colour of the sheet is one of these variables
    rest = re.sub(r"--[a-z0-9-]+: oklch\([^)]*\);", "", css)
    assert not re.findall(r"#[0-9a-fA-F]{3,8}\b|rgba?\(|oklch\(|hsla?\(", rest)


def test_model_colours_are_the_tokens():
    roles = {
        "stator": "model-stator",
        "back": "model-back",
        "outlet": "model-outlet",
        "flange": "model-flange",
        "adapter": "model-adapter",
        "marker": "model-green",
        "plate": "model-green",
        "rod": "model-green",
        "joint": "model-green",
        "ball": "model-green-pale",
        "limb": "model-limb",
        "line": "ink",
        "body": "model-body",
        "foot": "model-foot",
    }
    assert set(roles) == set(COLORS)
    for role, name in roles.items():
        rgb, _ = to_srgb(*lch(TOKENS[name]["oklch"]))
        assert COLORS[role][:3] == pytest.approx(rgb, abs=0.0006), role


def test_viewer_has_the_same_values():
    viewer = (WEB / "viewer.js").read_text(encoding="utf-8")
    found = re.search(r"INK = 0x(\w{6}), PAPER = 0x(\w{6}), SIGNAL = 0x(\w{6}), BLUE = 0x(\w{6});", viewer)
    assert found
    assert ["#" + v for v in found.groups()] == [TOKENS[n]["hex"] for n in ("ink", "paper", "model-green", "blue")]
    page = (WEB / "index.html").read_text(encoding="utf-8")
    assert f"background:{TOKENS['key-out']['hex']}" in page
    assert f"background:{TOKENS['key-back']['hex']}" in page


def test_logo_copies_are_the_same():
    for kind in ("svg", "png"):
        assert (WEB / f"favicon.{kind}").read_bytes() == (ICONS / f"bones-favicon.{kind}").read_bytes()
    # The top bar of the viewer draws the mark inline; its outline is the one in the icon file.
    icon = (ICONS / "bones-icon-light.svg").read_text(encoding="utf-8")
    outline = re.search(r'<path fill="[^"]+" d="([^"]+)"', icon).group(1)
    assert outline in (WEB / "index.html").read_text(encoding="utf-8")
    assert outline in (ROOT / "site" / "home.html").read_text(encoding="utf-8")
    for theme, ink, green in (("light", "ink", "signal"), ("dark", "white", "spark")):
        for kind in ("icon", "wordmark"):
            text = (ICONS / f"bones-{kind}-{theme}.svg").read_text(encoding="utf-8")
            assert set(re.findall(r"#[0-9a-f]{6}", text)) == {TOKENS[ink]["hex"], TOKENS[green]["hex"]}
