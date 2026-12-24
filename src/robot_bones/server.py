"""Local web editor: ``python -m robot_bones serve`` then open http://localhost:8765 ."""

from __future__ import annotations

import json
import mimetypes
import subprocess
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import variations as var
from .mjcf import build
from .scene import scene_from_build
from .spec import PACKAGE_DIR, SpecError, list_robots, load_spec, resolve, show_drafts
from .texts import zh_texts

WEB_DIR = PACKAGE_DIR / "web"
BUILD_DIR = Path.cwd() / "build"  # exports made from the web editor go under the working folder
_lock = threading.Lock()
_studio = {"proc": None, "url": None, "xml": None}


def make_scene(req: dict) -> dict:
    """Build one robot from a request {name, overrides, motors, preset, options, terrain}."""
    from . import skins

    spec = load_spec(req["name"])
    robot = resolve(
        spec,
        overrides=req.get("overrides"),
        motor_overrides=req.get("motors"),
        preset=req.get("preset") or None,
        options=req.get("options"),
    )
    terrain = req.get("terrain") or None
    b = build(robot, scene=False, floating=False, terrain=None)
    sc = scene_from_build(b)
    sc["has_skin"] = skins.has_skin(robot.name)
    sc["compare"] = (robot.meta or {}).get("compare")
    sc["preset"] = req.get("preset") or ""
    if terrain:
        from .terrain import terrain_payload

        sc["terrain"] = terrain_payload(terrain)
    return sc


def design_map(req: dict, xml: bool = False) -> dict:
    """The cells of a design map (see variations.grid), each with its scene, or with its MJCF when ``xml`` is set."""
    g = var.grid(
        req["name"],
        req.get("px") or None,
        req.get("py") or None,
        int(req.get("nx", 7)),
        int(req.get("ny", 7)),
        float(req.get("spread", 0.3)),
        base=req.get("overrides"),
        preset=req.get("preset") or None,
    )
    cells = []
    for ov in g["cells"]:
        r = {
            "name": req["name"],
            "overrides": ov,
            "motors": req.get("motors"),
            "preset": req.get("preset"),
            "options": req.get("options"),
        }
        try:
            cells.append(
                {"overrides": ov, "xml": export_text({**r, "format": "mjcf"})[0]}
                if xml
                else {"overrides": ov, "scene": make_scene(r)}
            )
        except Exception as e:
            cells.append({"overrides": ov, "error": str(e)})
    return {**g, "cells": cells}


def export_text(req: dict) -> tuple[str, str]:
    from . import skins

    fmt = req.get("format", "mjcf")
    spec = load_spec(req["name"])
    if fmt == "yaml":
        text = var.spec_with_overrides_text(
            req["name"], req.get("overrides") or {}, req.get("motors") or {}, rename=req.get("rename") or None
        )
        return text, "yaml"
    robot = resolve(
        spec,
        overrides=req.get("overrides"),
        motor_overrides=req.get("motors"),
        preset=req.get("preset") or None,
        options=req.get("options"),
    )
    if fmt == "urdf":
        from .urdf import to_urdf

        return to_urdf(build(robot, scene=False)), "urdf"
    skin = skins.skin_for_mjcf(robot.name, BUILD_DIR / "export" / robot.name) if req.get("skin") else None
    b = build(robot, scene=True, skin=skin, terrain=req.get("terrain") or None)
    return b.xml(), "xml"


def sample_scenes(req: dict) -> list:
    """Variants of one robot, each with its scene (see variations.sample)."""
    out = []
    for ov in var.sample(
        req["name"],
        int(req.get("n", 12)),
        int(req.get("seed", 0)),
        float(req.get("spread", 0.3)),
        base=req.get("overrides"),
    ):
        try:
            sc = make_scene(
                {"name": req["name"], "overrides": ov, "motors": req.get("motors"), "preset": req.get("preset")}
            )
            out.append({"overrides": ov, "scene": sc})
        except Exception as e:
            out.append({"overrides": ov, "error": str(e)})
    return out


POSTS = (
    *("/api/build", "/api/export", "/api/save", "/api/variations"),
    *("/api/designmap", "/api/terrain", "/api/studio"),
)


def answer(path: str, req: dict) -> dict:
    """What the viewer gets for one POST. The server sends it as JSON. A page without a server runs this package
    in the browser and calls the function itself (``web/py.js``)."""
    if path == "/api/build":
        return make_scene(req)
    if path == "/api/export":
        text, ext = export_text(req)
        return {"text": text, "ext": ext}
    if path == "/api/save":
        saved = var.save_overrides(
            req["name"], req.get("overrides") or {}, req.get("motors") or {}, req.get("save_as") or None
        )
        return {"saved": saved}
    if path == "/api/variations":
        return {"variants": sample_scenes(req)}
    if path == "/api/designmap":
        return design_map(req)
    if path == "/api/terrain":
        from .terrain import terrain_payload

        return terrain_payload(req)
    if path == "/api/studio":
        return launch_studio(req)
    raise LookupError(f"unknown endpoint {path}")


def answer_text(path: str, body: str) -> str:
    """``answer`` for a caller that passes JSON text. A failure comes back as ``{"error": ...}``, as the server
    sends it."""
    try:
        return json.dumps(answer(path, json.loads(body or "{}")))
    except SpecError as e:
        return json.dumps({"error": str(e)})
    except Exception as e:
        return json.dumps({"error": f"{type(e).__name__}: {e}"})


def write_model_file(req: dict) -> Path:
    """Write the current model (with skin meshes if available) under build/ and return the XML path."""
    from . import skins

    spec = load_spec(req["name"])
    robot = resolve(
        spec,
        overrides=req.get("overrides"),
        motor_overrides=req.get("motors"),
        preset=req.get("preset") or None,
        options=req.get("options"),
    )
    out = BUILD_DIR / "export" / robot.name
    out.mkdir(parents=True, exist_ok=True)
    skin = skins.skin_for_mjcf(robot.name, out) if (req.get("skin", True) and skins.has_skin(robot.name)) else None
    b = build(robot, scene=True, skin=skin, terrain=req.get("terrain") or None)
    path = out / f"{robot.name}.xml"
    path.write_text(b.xml(), encoding="utf-8")
    return path


def launch_studio(req: dict) -> dict:
    """Start MuJoCo Studio's web viewer on the current model (or point the running one at the new file)."""
    path = write_model_file(req)
    p = _studio["proc"]
    if p is not None and p.poll() is None and _studio["xml"] == str(path):
        return {"url": _studio["url"], "xml": str(path), "reused": True}
    if p is not None and p.poll() is None:
        p.terminate()
    port = int(req.get("port", 8080))
    cmd = [sys.executable, "-m", "mujoco.studio.viewer", f"--model={path}", "--gfx=web", f"--port={port}", "--private"]
    _studio["proc"] = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    _studio["url"] = f"http://localhost:{port}"
    _studio["xml"] = str(path)
    time.sleep(1.0)
    return {"url": _studio["url"], "xml": str(path), "reused": False}


def robots_index(drafts: bool | None = None) -> list:
    """The robots shown in the viewer's list. Draft robots are left out unless ``drafts`` is true; ``None`` reads
    the environment variable ``BONES_DRAFTS``."""
    from . import skins

    out = []
    for name in list_robots(drafts=show_drafts() if drafts is None else drafts):
        try:
            spec = load_spec(name)
            robot = resolve(spec)
            b = build(robot, scene=False, floating=False)
            out.append(
                {
                    "name": name,
                    "label": robot.label,
                    "description": robot.description,
                    "ndof": b.info["ndof"],
                    "mass": round(b.info["mass"], 2),
                    "height": round(b.info["base_height"], 3),
                    "has_skin": skins.has_skin(name),
                    "kind": (robot.meta or {}).get("kind", ""),
                    "order": (robot.meta or {}).get("order", 50),
                    "source": (robot.meta or {}).get("source", ""),
                    "lineup": bool((robot.meta or {}).get("lineup", True)),
                    "zh": {k: v for k, v in zh_texts(robot).items() if k in ("label", "description")},
                }
            )
        except Exception as e:  # keep the list usable when one spec is broken
            out.append({"name": name, "label": name, "error": str(e)})
    out.sort(key=lambda r: (r.get("order", 99), r["name"]))
    return out


class Handler(BaseHTTPRequestHandler):
    server_version = "robot_bones/0.1"

    def log_message(self, fmt, *args):  # quiet
        pass

    # -- helpers --
    def _send(self, code, body: bytes, ctype="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"))

    def _body(self) -> dict:
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n) or b"{}")

    def _guard(self, fn):
        try:
            with _lock:
                return fn()
        except SpecError as e:
            self._json({"error": str(e)}, 400)
        except Exception as e:
            traceback.print_exc()
            self._json({"error": f"{type(e).__name__}: {e}"}, 500)
        return None

    # -- routes --
    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        if u.path == "/api/robots":
            r = self._guard(robots_index)
            if r is not None:
                self._json({"robots": r})
        elif u.path == "/api/skin":
            from . import skins

            data = skins.read_pack(q.get("name", ""))
            if data is None:
                self._json({"error": "no skin for this robot"}, 404)
            else:
                self._send(200, data, "application/octet-stream")
        elif u.path == "/api/motor_skin":
            from . import skins

            data = skins.read_motor_pack(q.get("name", ""))
            if data is None:
                self._json({"error": "no mesh for this motor"}, 404)
            else:
                self._send(200, data, "application/octet-stream")
        elif u.path == "/api/lineup":

            def go():
                return {
                    "robots": [
                        make_scene({"name": r["name"]})
                        for r in robots_index()
                        if "error" not in r and r.get("kind") != "demo" and r.get("lineup", True)
                    ]
                }

            r = self._guard(go)
            if r is not None:
                self._json(r)
        elif u.path == "/api/motors":
            r = self._guard(lambda: motors_payload(*[w for w in q.get("where", "").split(";") if w]))
            if r is not None:
                self._json(r)
        elif u.path == "/api/yaml":
            try:
                self._send(200, var.spec_text(q.get("name", "")).encode("utf-8"), "text/plain; charset=utf-8")
            except SpecError:
                self._json({"error": "not found"}, 404)
        else:
            self._static(u.path)

    def do_POST(self):
        u = urlparse(self.path)
        try:
            req = self._body()
        except Exception:
            return self._json({"error": "bad JSON"}, 400)
        if u.path not in POSTS:
            return self._json({"error": "unknown endpoint"}, 404)
        r = self._guard(lambda: answer(u.path, req))
        if r is not None:
            self._json(r)

    def _static(self, path):
        if path in ("", "/"):
            path = "/index.html"
        f = (WEB_DIR / path.lstrip("/")).resolve()
        if WEB_DIR.resolve() not in f.parents or not f.is_file():
            return self._json({"error": "not found"}, 404)
        ctype = mimetypes.guess_type(f.name)[0] or "application/octet-stream"
        if f.suffix in (".js", ".mjs"):
            ctype = "text/javascript; charset=utf-8"
        elif f.suffix in (".html", ".css"):
            ctype += "; charset=utf-8"
        self._send(200, f.read_bytes(), ctype)


def motors_payload(*where: str) -> dict:
    """What the viewer and the motor page read: the motors that meet the conditions, and for each motor file the
    robots of the library that use it."""
    from . import skins
    from .catalog import find_motors, motor_users

    motors = []
    for m in find_motors(*where):
        d = m.to_dict()
        d["has_skin"] = skins.has_motor_skin(m.file or m.name)  # the maker's model as a mesh, for the motor page
        motors.append(d)
    return {"motors": motors, "used_by": motor_users()}


def serve(host="127.0.0.1", port=8765, open_browser=False, robot=None):
    """Serve the web viewer until interrupted. ``robot`` names the robot the page opens with."""
    httpd = ThreadingHTTPServer((host, port), Handler)
    url = f"http://{'localhost' if host in ('127.0.0.1', '0.0.0.0') else host}:{port}"
    if robot:
        url += f"/#{robot}"
    print(f"bones viewer: {url}  (Ctrl+C to stop)")
    if open_browser:
        import webbrowser

        webbrowser.open(url)
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if _studio["proc"] is not None and _studio["proc"].poll() is None:
            _studio["proc"].terminate()
