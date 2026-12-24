"""Build the project site: the homepage, the builder and the documentation.

    site/build/index.html        homepage in English
    site/build/zh/index.html     homepage in Chinese
    site/build/data/hero.json    the robots of the small builder on the homepage
    site/build/data/hero_sim_<motor>.json    their MuJoCo models, for the physics of the small builder
    site/build/builder/          the web viewer as static files (`bones static`)
    site/build/builder/py/       Pyodide and this package, so that the builder changes dimensions without a server
    site/build/docs/             the documentation site (docs/build_docs.py)

Run it from the repository root: `uv run python tools/build_site.py`. `--base-url` is the public address of the site;
it gives absolute links in the documentation's `llms.txt` and in the tags for link previews (`og:image`, `og:url`).
`--skip-docs` leaves the documentation out, for a quick look at the homepage. `--skip-python` leaves Pyodide out; the
builder is then view-only.

Pyodide is not in the repository. `site/pyodide.json` names its files, where each comes from and its hash; the first
build downloads them into `site/.pyodide/` (or the folder in `BONES_PYODIDE_CACHE`) and later builds reuse them.

The sources of the homepage are in `site/`: `home.html` is the page with `{{name}}` slots, `home.json` holds the
texts of both languages, the style `home.css` and the scripts `home.js`, `blend.js` and `lineup.js` are copied as they
are. `site/img/` holds the pictures; `tools/site_pictures.cjs` takes them from the built site. `og.html` is the card
that link previews show; the same tool saves it as `img/og-<language>.jpg`. `img/fusion-build.mp4` and its poster
are viewport pictures from Autodesk Fusion, taken while the build script ran, then while five configuration rows
were activated and `thigh_len` was made longer.
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import html
import io
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "site"
sys.path.insert(0, str(ROOT / "src"))

from robot_bones.catalog import find_motors  # noqa: E402
from robot_bones.server import export_text, make_scene, robots_index  # noqa: E402
from robot_bones.static_site import _delta, export_static  # noqa: E402

# The small builder on the homepage: one robot, two lengths and the motor type.
HERO_ROBOT = "asimpledog"
HERO_ALIAS = "rs06"  # the motor alias of that robot which the motor buttons replace
HERO_MOTORS = ("rs02", "rs06", "rs03", "rs04")
HERO_AXES = {"thigh_len": (140.0, 220.0, 300.0), "shank_len": (180.0, 280.0, 380.0)}
REPOSITORY = "https://github.com/ASimpleDog/robot_builder"
SHOWCASE = "https://asimpledog.pages.dev/"


def hero_data() -> dict:
    """The scenes of the homepage builder: for each motor, the robot at each node of a 3 x 3 grid of the two lengths.

    The page interpolates between the four nodes around a slider position. The scenes have the same structure, so
    the first scene of a motor is stored as its difference from ``base``, and the other scenes of that motor as
    their difference from its first scene. Lengths are rounded to 0.01 mm.
    """
    (ax, xs), (ay, ys) = HERO_AXES.items()
    start = make_scene({"name": HERO_ROBOT})
    default = {p["name"]: p["value"] for p in start["params"]}
    drop = ("params", "presets", "zh", "description")  # the page shows the robot, not its texts
    motors, cells, base = [], [], None
    library = {m.name: m for m in find_motors()}
    for name in HERO_MOTORS:
        m = library[name]
        motors.append(
            {
                "name": name,
                "label": m.label.replace("RobStride ", ""),
                "tau_peak": m.properties["tau_peak"],
                "mass": m.properties["mass"],
                "d_body": m.geometry["d_body"],
            }
        )
        grid, first = [], None
        for y in ys:
            for x in xs:
                req = {"name": HERO_ROBOT, "overrides": {ax: x, ay: y}}
                if name != HERO_ALIAS:
                    req["motors"] = {HERO_ALIAS: {"file": name}}
                sc = _rounded({k: v for k, v in make_scene(req).items() if k not in drop})
                if base is None:
                    base = sc
                grid.append(_delta(first or base, sc))
                first = first or sc
        cells.append(grid)
    return {
        "robot": HERO_ROBOT,
        "x": {"name": ax, "values": xs, "start": default[ax]},
        "y": {"name": ay, "values": ys, "start": default[ay]},
        "motors": motors,
        "start_motor": HERO_ALIAS,
        "base": base,
        "cells": cells,
    }


NUMBER = re.compile(r"-?\d+\.?\d*(?:[eE][-+]?\d+)?")


def hero_models() -> dict[str, dict]:
    """The MuJoCo model of the homepage builder for each motor, at the nodes of the grid of the scenes.

    The models of one motor have the same text and differ in some of the numbers. ``parts`` is the first model cut
    at those numbers and ``nodes`` holds them for each node, in the order of the scenes. The page writes the model
    for a slider position by mixing the numbers of the four nodes around it (site/blend.js).
    """
    (ax, xs), (ay, ys) = HERO_AXES.items()
    packs = {}
    for name in HERO_MOTORS:
        models = []
        for y in ys:
            for x in xs:
                req = {"name": HERO_ROBOT, "format": "mjcf", "overrides": {ax: x, ay: y}}
                if name != HERO_ALIAS:
                    req["motors"] = {HERO_ALIAS: {"file": name}}
                models.append(export_text(req)[0])
        first = models[0]
        if any(NUMBER.sub("0", m) != NUMBER.sub("0", first) for m in models):
            raise ValueError(f"the models of {HERO_ROBOT} with {name} differ in more than numbers")
        numbers = [NUMBER.findall(m) for m in models]
        spans = [m.span() for m in NUMBER.finditer(first)]
        varying = [i for i in range(len(spans)) if any(n[i] != numbers[0][i] for n in numbers)]
        parts, at = [], 0
        for i in varying:
            parts.append(first[at : spans[i][0]])
            at = spans[i][1]
        parts.append(first[at:])
        packs[name] = {"parts": parts, "nodes": [[float(n[i]) for i in varying] for n in numbers]}
    return packs


def _rounded(value):
    if isinstance(value, float):
        return round(value, 5)
    if isinstance(value, list):
        return [_rounded(v) for v in value]
    if isinstance(value, dict):
        return {k: _rounded(v) for k, v in value.items()}
    return value


def _num(v: float, digits: int = 3) -> str:
    return f"{v:.{digits}f}".rstrip("0").rstrip(".")


def motor_rows(motors_href: str) -> str:
    """The rows of the motor table, one for each maker: the number of its motors and the range of their peak
    torque and mass."""
    makers: dict[str, list] = {}
    for m in find_motors(sort="tau_peak"):
        makers.setdefault(m.vendor, []).append(m.properties)

    def span(values: list[float]) -> str:
        return _num(min(values)) if min(values) == max(values) else f"{_num(min(values))} – {_num(max(values))}"

    rows = []
    for maker, motors in sorted(makers.items(), key=lambda item: -len(item[1])):
        rows.append(
            f'<tr><td><a href="{motors_href}">{html.escape(maker)}</a></td><td>{len(motors)}</td>'
            f"<td>{span([p['tau_peak'] for p in motors])}</td><td>{span([p['mass'] for p in motors])}</td></tr>"
        )
    return "\n".join(rows)


def robot_rows(language: str) -> str:
    rows = []
    for r in robots_index(drafts=False):
        label = (r.get("zh") or {}).get("label", r["label"]) if language == "zh" else r["label"]
        rows.append(
            f"<tr><td><code>{r['name']}</code></td><td>{html.escape(label)}</td><td>{r['ndof']}</td>"
            f"<td>{r['mass']:.2f}</td></tr>"
        )
    return "\n".join(rows)


def motor_options(data: dict) -> str:
    """The motor buttons: each ring is drawn at the scale of the motor's body diameter."""
    biggest = max(m["d_body"] for m in data["motors"])
    out = []
    for m in data["motors"]:
        r = 15 * m["d_body"] / biggest
        checked = " checked" if m["name"] == data["start_motor"] else ""
        out.append(
            f'<label class="motor"><input type="radio" name="motor" value="{m["name"]}"{checked}>'
            f'<svg viewBox="0 0 40 40" aria-hidden="true"><circle cx="20" cy="20" r="{r - 3:.1f}"/></svg>'
            f"<b>{html.escape(m['label'])}</b><span>{_num(m['tau_peak'])} N·m</span></label>"
        )
    return "\n".join(out)


def render(template: str, values: dict) -> str:
    def put(match):
        key = match.group(1)
        if key not in values:
            raise KeyError(f"home.html names '{key}', which has no text")
        value = values[key]
        return value if key.endswith("_html") else html.escape(str(value), quote=True)

    return re.sub(r"\{\{(\w+)\}\}", put, template)


def preview_image(base_url: str, language: str, root: str) -> str:
    """Address of the card that link previews show: absolute with the site's address, else from the page."""
    base = base_url.rstrip("/")
    return f"{base}/img/og-{language}.jpg" if base else f"{root}img/og-{language}.jpg"


def add_preview_tags(page: Path, description: str, alt: str, base_url: str = "") -> None:
    """Give a page of the builder the tags that link previews read. Its English title is the title of the card."""
    text = page.read_text(encoding="utf-8")
    title = re.search(r'<title data-en="([^"]*)"', text).group(1)
    rows = [
        ("og:type", "website"),
        ("og:site_name", "Bones"),
        ("og:title", html.unescape(title)),
        ("og:description", description),
        *([("og:url", f"{base_url.rstrip('/')}/builder/{page.name}")] if base_url else []),
        ("og:image", preview_image(base_url, "en", "../")),
        ("og:image:width", "1200"),
        ("og:image:height", "630"),
        ("og:image:alt", alt),
    ]
    tags = "".join(f'<meta property="{name}" content="{html.escape(value, quote=True)}">\n' for name, value in rows)
    tags += '<meta name="twitter:card" content="summary_large_image">\n'
    page.write_text(text.replace("</head>", tags + "</head>", 1), encoding="utf-8")


def write_home(out: Path, data: dict, texts: dict | None = None, base_url: str = "") -> None:
    """Write the two homepages, their style, script and pictures into ``out``.

    ``texts`` is the content of ``site/home.json``; the file is read when it is not given. ``base_url`` is the
    public address of the site; with it the tags for link previews hold absolute addresses.
    """
    texts = texts or json.loads((SITE / "home.json").read_text(encoding="utf-8"))
    base = base_url.rstrip("/")
    template = (SITE / "home.html").read_text(encoding="utf-8")
    paper = texts.get("paper")  # {"title", "authors", "url"} once the paper is out
    for language in ("en", "zh"):
        root = "" if language == "en" else "../"
        counts = {"{motor_count}": str(len(find_motors())), "{robot_count}": str(len(robots_index(drafts=False)))}
        values = {}
        for key, text in texts["texts"].items():
            values[key] = text[language]
            for slot, number in counts.items():
                values[key] = values[key].replace(slot, number)
        values.update(
            lang="en" if language == "en" else "zh-CN",
            language=language,
            root=root,
            home_href=f"{root}index.html" if language == "en" else "index.html",
            other_href="zh/index.html" if language == "en" else "../index.html",
            other_lang="zh-CN" if language == "en" else "en",
            builder_href=f"{root}builder/index.html?lang={language}",
            motors_href=f"{root}builder/motors.html?lang={language}",
            docs_href=f"{root}docs/{language}/index.html",
            repository=REPOSITORY,
            showcase=SHOWCASE,
            motor_options_html=motor_options(data),
            motor_rows_html=motor_rows(f"{root}builder/motors.html?lang={language}"),
            robot_rows_html=robot_rows(language),
            find_output=subprocess.run(
                [sys.executable, "-m", "robot_bones", "motors", "tau_peak>=40", "mass<0.5"],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.rstrip(),
            x_min=_num(data["x"]["values"][0]),
            x_max=_num(data["x"]["values"][-1]),
            x_start=_num(data["x"]["start"]),
            y_min=_num(data["y"]["values"][0]),
            y_max=_num(data["y"]["values"][-1]),
            y_start=_num(data["y"]["start"]),
            paper_html="",
            og_locale="en_US" if language == "en" else "zh_CN",
            og_locale_other="zh_CN" if language == "en" else "en_US",
            og_image=preview_image(base, language, root),
            og_url_html="",
        )
        if base:
            address = html.escape(f"{base}/{'' if language == 'en' else 'zh/'}", quote=True)
            values["og_url_html"] = f'<meta property="og:url" content="{address}">\n'
        if paper:
            values["paper_html"] = render(
                (SITE / "paper.html").read_text(encoding="utf-8"),
                {**values, **{k: v[language] if isinstance(v, dict) else v for k, v in paper.items()}},
            )
        page = out / ("index.html" if language == "en" else "zh/index.html")
        page.parent.mkdir(parents=True, exist_ok=True)
        page.write_text(render(template, values), encoding="utf-8")
    for name in ("home.css", "home.js", "blend.js", "lineup.js"):
        shutil.copyfile(SITE / name, out / name)
    if (SITE / "img").is_dir():
        shutil.copytree(SITE / "img", out / "img", dirs_exist_ok=True)


def _download(url: str) -> bytes:
    print(f"downloading {url}")
    request = urllib.request.Request(url, headers={"User-Agent": "bones-site-build"})
    with urllib.request.urlopen(request, timeout=300) as r:
        return r.read()


def pyodide_runtime(cache: Path | None = None) -> Path:
    """The folder with the Pyodide files that the builder needs (see ``robot_bones.static_site.write_python``):
    the runtime from its npm package, the wheels, and a lock file that lists only these wheels. Every file is
    checked against the hash in ``site/pyodide.json``; a file already in ``cache`` is not downloaded again."""
    pin = json.loads((SITE / "pyodide.json").read_text(encoding="utf-8"))
    cache = Path(cache or os.environ.get("BONES_PYODIDE_CACHE") or SITE / ".pyodide") / pin["version"]
    cache.mkdir(parents=True, exist_ok=True)
    runtime = pin["runtime"]
    if any(not (cache / f).is_file() for f in runtime["files"]):
        blob = _download(runtime["url"])
        if base64.b64encode(hashlib.sha512(blob).digest()).decode() != runtime["sha512"]:
            raise SystemExit(f"{runtime['url']}: the file does not match the hash in site/pyodide.json")
        with tarfile.open(fileobj=io.BytesIO(blob), mode="r:gz") as tar:
            for f in runtime["files"]:
                (cache / f).write_bytes(tar.extractfile(f"package/{f}").read())
    packages = {}
    for key, package in pin["packages"].items():
        path = cache / package["file_name"]
        if not path.is_file():
            path.write_bytes(_download(package["url"]))
        if hashlib.sha256(path.read_bytes()).hexdigest() != package["sha256"]:
            path.unlink()
            raise SystemExit(f"{package['url']}: the file does not match the hash in site/pyodide.json")
        packages[key] = {k: v for k, v in package.items() if k != "url"}
    lock = {"info": pin["info"], "packages": packages}
    (cache / "pyodide-lock.json").write_text(json.dumps(lock, separators=(",", ":")), encoding="utf-8")
    return cache


def main() -> None:
    ap = argparse.ArgumentParser(description="Build the project site into site/build.")
    ap.add_argument("-o", "--out", type=Path, default=SITE / "build")
    ap.add_argument("--base-url", default=os.environ.get("SITE_BASE_URL", ""), help="public address of the site")
    ap.add_argument("--skip-docs", action="store_true", help="leave the documentation out")
    ap.add_argument("--skip-builder", action="store_true", help="keep the builder that is already in the folder")
    ap.add_argument("--skip-python", action="store_true", help="leave Pyodide out: the builder is then view-only")
    a = ap.parse_args()
    out = a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)

    texts = json.loads((SITE / "home.json").read_text(encoding="utf-8"))
    if not a.skip_builder:
        export_static(
            out / "builder",
            home={"en": "../index.html", "zh": "../zh/index.html"},
            docs=None if a.skip_docs else {"en": "../docs/en/", "zh": "../docs/zh/"},
            python=None if a.skip_python else pyodide_runtime(),
        )
        for page, text in (("index.html", "way_builder_p"), ("motors.html", "way_motors_p")):
            words = texts["texts"]
            add_preview_tags(out / "builder" / page, words[text]["en"], words["og_alt"]["en"], a.base_url)
    data = hero_data()
    (out / "data").mkdir(exist_ok=True)
    (out / "data" / "hero.json").write_text(
        json.dumps(data, ensure_ascii=False, separators=(",", ":")), encoding="utf-8"
    )
    for name, pack in hero_models().items():
        (out / "data" / f"hero_sim_{name}.json").write_text(json.dumps(pack, separators=(",", ":")), encoding="utf-8")
    write_home(out, data, texts, a.base_url)
    if not a.skip_docs:
        env = dict(os.environ, DOCS_IN_SITE="1")  # the sidebar then links to the other parts of the site
        if a.base_url:
            env["DOCS_BASE_URL"] = a.base_url.rstrip("/") + "/docs"
            env["DOCS_PREVIEW_IMAGE"] = preview_image(a.base_url, "{language}", "")
        subprocess.run([sys.executable, str(ROOT / "docs" / "build_docs.py")], check=True, env=env)
        shutil.rmtree(out / "docs", ignore_errors=True)
        shutil.copytree(ROOT / "docs" / "build" / "html", out / "docs")
    print(f"The site is in {out}")


if __name__ == "__main__":
    main()
