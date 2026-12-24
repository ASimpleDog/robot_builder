"""The generator in a page: the requests it answers, the package zip it runs from, and the Pyodide files of the site.

Pyodide itself is not run here. ``tools/py_check.mjs`` does that in Node against a static copy.
"""

import base64
import hashlib
import importlib.util
import io
import json
import subprocess
import sys
import tarfile
import zipfile
from pathlib import Path

import pytest
import yaml

from robot_bones import server
from robot_bones.spec import PACKAGE_DIR
from robot_bones.static_site import PY_PACKAGES, PY_RUNTIME, _static_page, write_package_zip, write_python

ROOT = Path(__file__).resolve().parents[1]
CHANGED = {"name": "asimpledog", "overrides": {"thigh_len": 260}, "motors": {"rs06": {"file": "rs03"}}}

# Stands where the page has the MuJoCo WebAssembly module: the real package behind the calls and the array methods
# that Pyodide gives to Python. With it the start-up code of web/py.js runs as it is.
PAGE = """
import sys, types
import mujoco as real
import numpy as np

class Array:
    def __init__(self, a): self.a = a
    def to_py(self): return memoryview(np.ascontiguousarray(self.a).ravel())
    def assign(self, values): self.a[...] = np.asarray(values).reshape(self.a.shape)

class Handle:
    live = 0
    def __init__(self, obj): self.obj = obj; Handle.live += 1
    def __getattr__(self, name):
        value = getattr(self.obj, name)
        return Array(value) if isinstance(value, np.ndarray) else value
    def delete(self): Handle.live -= 1

class Model: from_xml_string = staticmethod(lambda xml: Handle(real.MjModel.from_xml_string(xml)))
class Data: new = staticmethod(lambda model: Handle(real.MjData(model.obj)))
class Mj:
    MjModel, MjData = Model, Data
    mj_forward = staticmethod(lambda m, d: real.mj_forward(m.obj, d.obj))
    mj_id2name = staticmethod(lambda m, kind, i: real.mj_id2name(m.obj, kind, i))
    mj_name2id = staticmethod(lambda m, kind, name: real.mj_name2id(m.obj, kind, name))

page = types.ModuleType("bones_page")
page.mj = Mj
sys.modules["bones_page"] = page
"""


def boot_code() -> str:
    src = (PACKAGE_DIR / "web" / "py.js").read_text(encoding="utf-8")
    start = src.index("const BOOT = `") + len("const BOOT = `")
    return src[start : src.index("`;", start)]


def test_answer_gives_what_each_route_sends():
    assert server.answer("/api/build", CHANGED) == server.make_scene(CHANGED)
    text, ext = server.export_text({**CHANGED, "format": "urdf"})
    assert server.answer("/api/export", {**CHANGED, "format": "urdf"}) == {"text": text, "ext": ext}
    assert server.answer("/api/terrain", {"type": "rough"})["nrow"] > 0
    variants = server.answer("/api/variations", {"name": "go2", "n": 3, "seed": 1})["variants"]
    assert len(variants) == 3 and all("scene" in v for v in variants)
    with pytest.raises(LookupError):
        server.answer("/api/nothing", {})


def test_answer_text_reports_a_failure_as_the_server_does():
    assert json.loads(server.answer_text("/api/build", json.dumps(CHANGED)))["info"]["ndof"] == 16
    assert "no robot named 'nope'" in json.loads(server.answer_text("/api/build", '{"name": "nope"}'))["error"]
    bad = {"name": "asimpledog", "overrides": {"thigh_len": "1 +"}}
    assert json.loads(server.answer_text("/api/build", json.dumps(bad)))["error"]


def test_exported_robot_file_takes_the_name_of_the_design():
    req = {**CHANGED, "format": "yaml", "rename": {"label": "Long Legs", "name": "long_legs"}}
    doc = yaml.safe_load(server.export_text(req)[0])
    assert (doc["name"], doc["label"]) == ("long_legs", "Long Legs")
    assert doc["zh"].get("label", "Long Legs") == "Long Legs"  # a Chinese label of the library robot is replaced too
    assert doc["params"]["thigh_len"]["value"] == 260 and doc["motors"]["rs06"]["file"] == "rs03"
    # a label without a letter or digit of ASCII still gives a file name
    doc = yaml.safe_load(server.export_text({**req, "rename": {"label": "长腿"}})[0])
    assert (doc["name"], doc["label"]) == ("my_asimpledog", "长腿")
    assert yaml.safe_load(server.export_text({**CHANGED, "format": "yaml"})[0])["name"] == "asimpledog"


def test_the_package_zip_builds_robots_on_its_own(tmp_path):
    z = zipfile.ZipFile(write_package_zip(tmp_path / "robot_bones.zip"))
    names = z.namelist()
    assert "robot_bones/mujoco_web.py" in names and "robot_bones/library/robots/asimpledog.yaml" in names
    assert not any(n.startswith(("robot_bones/web/", "robot_bones/fusion/")) for n in names)
    skins = [n for n in names if n.startswith("robot_bones/library/skins/")]
    assert skins and all(z.getinfo(n).file_size == 0 for n in skins)  # markers only: the page fetches the skins
    assert write_package_zip(tmp_path / "again.zip").read_bytes() == (tmp_path / "robot_bones.zip").read_bytes()
    z.extractall(tmp_path / "bones")
    library = sorted(p.stem for p in (PACKAGE_DIR / "library" / "robots").glob("*.yaml"))  # not those made in code
    script = tmp_path / "run.py"
    script.write_text(
        PAGE
        + boot_code().replace("/bones", (tmp_path / "bones").as_posix())
        + "\nimport json, robot_bones\n"
        + f"print(json.dumps([robot_bones.__file__, Handle.live, answer('/api/build', {json.dumps(CHANGED)!r}), "
        + f"Handle.live, answer('/api/export', {json.dumps({**CHANGED, 'format': 'mjcf'})!r})] "
        + "+ [answer('/api/build', json.dumps({'name': n})) for n in "
        + f"{library!r}]))\n",
        encoding="utf-8",
    )
    out = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, cwd=tmp_path, timeout=300)
    assert out.returncode == 0, out.stderr[-2000:]
    where, before, scene, after, mjcf, *scenes = json.loads(out.stdout.splitlines()[-1])
    assert Path(where).is_relative_to(tmp_path / "bones")
    assert before == 0 and after == 0  # every model was freed once its request was answered
    assert json.loads(scene) == json.loads(json.dumps(server.make_scene(CHANGED)))
    import mujoco

    made = mujoco.MjModel.from_xml_string(json.loads(mjcf)["text"])
    assert made.nu == 16 and made.nkey == 1
    for name, text in zip(library, scenes, strict=True):
        assert json.loads(text) == json.loads(json.dumps(server.make_scene({"name": name}))), name


def fake_runtime(folder: Path) -> Path:
    folder.mkdir()
    lock = {"info": {}, "packages": {}}
    for key in PY_PACKAGES:
        wheel = f"{key.replace('.', '_')}-1-none.whl"
        (folder / wheel).write_bytes(key.encode())
        lock["packages"][key.replace(".", "-")] = {"file_name": wheel}
    for f in PY_RUNTIME:
        (folder / f).write_bytes(b"x")
    (folder / "pyodide-lock.json").write_text(json.dumps(lock), encoding="utf-8")
    return folder


def test_a_static_copy_carries_the_runtime_and_the_package(tmp_path):
    runtime = fake_runtime(tmp_path / "runtime")
    write_python(tmp_path / "py", runtime)
    got = sorted(p.name for p in (tmp_path / "py").iterdir())
    assert got == sorted([*PY_RUNTIME, "robot_bones.zip", *(p.name for p in runtime.glob("*.whl"))])
    page = '<script type="module" src="app.js"></script>'
    assert '"py": "py/"' in _static_page(page, "app.js", py="py/") and '"py"' not in _static_page(page, "app.js")
    (runtime / "pyodide.asm.wasm").unlink()
    with pytest.raises(FileNotFoundError, match=r"pyodide\.asm\.wasm"):
        write_python(tmp_path / "py2", runtime)
    # the page loads the packages by the names in PY_PACKAGES
    src = (PACKAGE_DIR / "web" / "py.js").read_text(encoding="utf-8")
    assert json.loads(src[src.index("const PACKAGES = ") + 17 : src.index("];") + 1].replace("'", '"')) == list(
        PY_PACKAGES
    )


@pytest.fixture
def tool():
    spec = importlib.util.spec_from_file_location("build_site", ROOT / "tools" / "build_site.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_site_names_every_pyodide_file_it_needs():
    pin = json.loads((ROOT / "site" / "pyodide.json").read_text(encoding="utf-8"))
    assert sorted([*pin["runtime"]["files"], "pyodide-lock.json"]) == sorted(PY_RUNTIME)
    assert sorted(pin["packages"]) == sorted(k.replace(".", "-") for k in PY_PACKAGES)
    for package in pin["packages"].values():
        assert package["url"].startswith("https://") and package["url"].endswith("/" + package["file_name"])
        assert len(package["sha256"]) == 64
    assert pin["version"] in pin["runtime"]["url"]


def test_the_site_build_checks_each_pyodide_file(tool, tmp_path, monkeypatch):
    blob = io.BytesIO()
    with tarfile.open(fileobj=blob, mode="w:gz") as tar:
        for name in ("pyodide.mjs", "pyodide.asm.wasm"):
            info = tarfile.TarInfo(f"package/{name}")
            info.size = len(name)
            tar.addfile(info, io.BytesIO(name.encode()))
    files = {"https://x/runtime.tgz": blob.getvalue(), "https://x/numpy.whl": b"numpy wheel"}
    pin = {
        "version": "1.2.3",
        "runtime": {
            "url": "https://x/runtime.tgz",
            "sha512": base64.b64encode(hashlib.sha512(blob.getvalue()).digest()).decode(),
            "files": ["pyodide.mjs", "pyodide.asm.wasm"],
        },
        "info": {"python": "3.14"},
        "packages": {
            "numpy": {
                "file_name": "numpy.whl",
                "sha256": hashlib.sha256(b"numpy wheel").hexdigest(),
                "url": "https://x/numpy.whl",
            }
        },
    }
    site = tmp_path / "site"
    site.mkdir()
    (site / "pyodide.json").write_text(json.dumps(pin), encoding="utf-8")
    asked = []
    monkeypatch.setattr(tool, "SITE", site)
    monkeypatch.setattr(tool, "_download", lambda url: asked.append(url) or files[url])
    folder = tool.pyodide_runtime(tmp_path / "cache")
    assert folder == tmp_path / "cache" / "1.2.3" and len(asked) == 2
    assert (folder / "pyodide.mjs").read_bytes() == b"pyodide.mjs" and (
        folder / "numpy.whl"
    ).read_bytes() == b"numpy wheel"
    lock = json.loads((folder / "pyodide-lock.json").read_text(encoding="utf-8"))
    assert lock == {
        "info": {"python": "3.14"},
        "packages": {"numpy": {k: v for k, v in pin["packages"]["numpy"].items() if k != "url"}},
    }
    tool.pyodide_runtime(tmp_path / "cache")
    assert len(asked) == 2  # nothing is downloaded twice
    # a file that does not match its hash stops the build and is not kept
    (folder / "numpy.whl").write_bytes(b"something else")
    with pytest.raises(SystemExit, match="does not match"):
        tool.pyodide_runtime(tmp_path / "cache")
    assert not (folder / "numpy.whl").exists()
    pin["runtime"]["sha512"] = "wrong"
    (site / "pyodide.json").write_text(json.dumps(pin), encoding="utf-8")
    with pytest.raises(SystemExit, match="does not match"):
        tool.pyodide_runtime(tmp_path / "other")
