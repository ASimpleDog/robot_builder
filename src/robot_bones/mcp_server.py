"""A local MCP server for AI agents: the documentation and the main functions of the package.

Start it with `bones mcp`. It talks over standard input and output (stdio) and needs the `mcp` extra:
`pip install "robot-bones[mcp]"`.

The tools are plain functions in this module, so Python code and the tests can call them without an MCP client.
"""

from __future__ import annotations

import functools
import inspect
import re
from pathlib import Path
from typing import Any

from .spec import PACKAGE_DIR, SpecError

LANGUAGES = ("en", "zh")
# Folders inside a language tree that Sphinx extensions write.
GENERATED = frozenset({"apidocs"})

INSTRUCTIONS = """\
Bones writes a robot from parameters as MuJoCo MJCF, URDF and Autodesk Fusion scripts.
Read the documentation first: list_docs, search_docs and read_doc. Start with the page agents/using.
Lengths are in mm and angles in degrees in every input. The MJCF and URDF files use metres and radians.
The tools that write files need output_dir. A relative path starts at the folder the server runs in.
"""


# ---------------------------------------------------------------------------------------------------- documentation
def docs_dir() -> Path:
    """Return the folder that holds the Markdown sources of the documentation (`en/` and `zh/`).

    An installed package carries a copy in `robot_bones/docs`. A checkout of the repository has `docs/` at its
    root.
    """
    for folder in (PACKAGE_DIR / "docs", PACKAGE_DIR.parents[1] / "docs"):
        if (folder / "en" / "index.md").is_file():
            return folder
    raise FileNotFoundError("the documentation sources are not installed with this copy of robot-bones")


def _language(language: str) -> str:
    if language not in LANGUAGES:
        raise ValueError(f"language must be one of {', '.join(LANGUAGES)}")
    return language


def _pages(language: str) -> dict[str, Path]:
    root = docs_dir() / _language(language)
    pages = {}
    for file in sorted(root.rglob("*.md")):
        parts = file.relative_to(root).parts
        if not GENERATED.intersection(parts):
            pages[file.relative_to(root).with_suffix("").as_posix()] = file
    return pages


def _title(text: str, fallback: str) -> str:
    match = re.search(r"^#\s+(.+?)\s*$", text, re.MULTILINE)
    return match.group(1) if match else fallback


def list_docs(language: str = "en") -> list[dict]:
    """List the documentation pages of one language.

    Args:
        language: `en` or `zh`.

    Returns:
        One entry per page with `page` (the name `read_doc` takes) and `title`.
    """
    return [
        {"page": page, "title": _title(file.read_text(encoding="utf-8"), page)}
        for page, file in _pages(language).items()
    ]


def read_doc(page: str, language: str = "en") -> str:
    """Return one documentation page as Markdown.

    Args:
        page: A page name from `list_docs` or `search_docs`, for example `user/quickstart`.
        language: `en` or `zh`.
    """
    pages = _pages(language)
    name = page.strip().strip("/").removesuffix(".md")
    if name not in pages:
        raise ValueError(f"no page '{page}'; the pages are: {', '.join(pages)}")
    return pages[name].read_text(encoding="utf-8")


def _sections(text: str) -> list[tuple[str, str]]:
    """Split a page at its headings into (heading, body) pairs. Headings inside code fences do not count."""
    sections: list[tuple[str, list[str]]] = [("", [])]
    fenced = False
    for line in text.splitlines():
        if line.lstrip().startswith(("```", ":::")):
            fenced = not fenced if line.lstrip().startswith("```") else fenced
        if not fenced and re.match(r"#{1,4}\s", line):
            sections.append((line.lstrip("#").strip(), []))
        else:
            sections[-1][1].append(line)
    return [(heading, "\n".join(body).strip()) for heading, body in sections if heading or "".join(body).strip()]


def _terms(query: str) -> list[str]:
    """Words of a query. A run of Chinese characters also gives its two-character pieces."""
    terms = []
    for word in re.findall(r"[A-Za-z0-9_.\-]+|[\u4e00-\u9fff]+", query.lower()):
        terms.append(word)
        if re.match(r"[\u4e00-\u9fff]", word) and len(word) > 2:
            terms += [word[i : i + 2] for i in range(len(word) - 1)]
    return list(dict.fromkeys(terms))


def search_docs(query: str, language: str = "en", limit: int = 5) -> list[dict]:
    """Search the documentation and return the sections that match best.

    Args:
        query: Words to look for, for example `fusion export` or `joint limits`.
        language: `en` or `zh`.
        limit: The largest number of sections to return.

    Returns:
        One entry per section with `page`, `title` (of the page), `section` (its heading), `score` and `excerpt`.
        Read the whole page with `read_doc`.
    """
    terms = _terms(query)
    if not terms:
        return []
    found = []
    for page, file in _pages(language).items():
        text = file.read_text(encoding="utf-8")
        title = _title(text, page)
        for heading, body in _sections(text):
            low_body, low_heading = body.lower(), heading.lower()
            score = 0.0
            for term in terms:
                score += min(low_body.count(term), 5) + 4 * (term in low_heading) + 2 * (term in title.lower())
            hits = sum(1 for term in terms if term in low_body or term in low_heading)
            if not hits:
                continue
            score *= hits / len(terms)
            first = min((low_body.find(t) for t in terms if t in low_body), default=0)
            start = max(0, first - 80)
            excerpt = " ".join(body[start : start + 320].split())
            found.append(
                {"page": page, "title": title, "section": heading, "score": round(score, 2), "excerpt": excerpt}
            )
    found.sort(key=lambda entry: -entry["score"])
    return found[: max(1, int(limit))]


# ------------------------------------------------------------------------------------------------------- Python API
def _summary(obj: Any) -> str:
    doc = inspect.getdoc(obj) or ""
    return doc.split("\n\n")[0].replace("\n", " ").strip()


def _signature(obj: Any) -> str:
    try:
        return str(inspect.signature(obj))
    except (TypeError, ValueError):
        return ""


def python_api(name: str = "") -> dict:
    """Return the signature and the docstring of a public Python object of the package.

    Args:
        name: Empty for the list of public names. Otherwise a name such as `Design`, `Design.sample`,
            `RobotSpec` or `robot_bones.fusion.from_fusion`.

    Returns:
        For the list: `names`, each with a one-line summary. For one object: `name`, `kind`, `signature`, `doc`
        and, for a class, `members` with the signature and the summary of each public method and property.
    """
    import importlib

    import robot_bones

    if not name.strip():
        return {
            "names": {n: _summary(getattr(robot_bones, n)) for n in robot_bones.__all__ if n != "__version__"},
            "modules": ["robot_bones.fusion", "robot_bones.terrain", "robot_bones.motors"],
        }
    parts = name.strip().removeprefix("robot_bones.").split(".")
    obj: Any = robot_bones
    for i, part in enumerate(parts):
        if part.startswith("_"):
            raise ValueError(f"'{name}' is not a public name")
        if hasattr(obj, part):
            obj = getattr(obj, part)
            continue
        try:
            obj = importlib.import_module(".".join(["robot_bones", *parts[: i + 1]]))
        except ImportError:
            raise ValueError(f"robot_bones has no public object '{name}'") from None
    kind = (
        "module"
        if inspect.ismodule(obj)
        else "class"
        if inspect.isclass(obj)
        else "property"
        if isinstance(obj, property)
        else "function"
    )
    target = obj.fget if isinstance(obj, property) else obj
    result = {"name": name, "kind": kind, "signature": _signature(target), "doc": inspect.getdoc(target) or ""}
    if kind in ("class", "module"):
        members = {}
        for member, value in vars(obj).items():
            if member.startswith("_"):
                continue
            inner = value.fget if isinstance(value, property) else getattr(value, "func", value)
            if isinstance(value, (classmethod, staticmethod)):
                inner = value.__func__
            if kind == "module" and member not in getattr(obj, "__all__", ()):
                if getattr(inner, "__module__", None) != obj.__name__:
                    continue
            if callable(inner) or isinstance(value, property):
                members[member] = {"signature": _signature(inner), "summary": _summary(inner)}
        result["members"] = members
    return result


# ------------------------------------------------------------------------------------------------------- the robots
def _design(robot: str, params=None, motors=None, joints=None, preset=None, options=None):
    from .design import Design

    return Design.load(robot, params=params, motors=motors, joints=joints, preset=preset, options=options)


def _info(design) -> dict:
    info = design.info
    return {
        "ndof": int(info["ndof"]),
        "mass_kg": round(float(info["mass"]), 4),
        "base_height_m": round(float(info["base_height"]), 4),
    }


def list_robots() -> list[dict]:
    """List the robots the package can build: the built-in library and the files in `$BONES_HOME/robots`.

    Returns:
        One entry per robot with `name`, `label`, `ndof`, `mass_kg`, `base_height_m` and `presets`. A robot that
        does not build has `error` in place of the numbers.
    """
    from .spec import list_robots as names
    from .spec import show_drafts

    out = []
    for name in names(drafts=show_drafts()):
        try:
            design = _design(name)
            out.append(
                {"name": name, "label": design.spec.get("label", name), **_info(design), "presets": design.presets}
            )
        except (SpecError, ValueError, KeyError, OSError) as error:
            out.append({"name": name, "error": str(error)})
    return out


def find_motors(where: list[str] | None = None, sort: str = "tau_peak") -> list[dict]:
    """Find motors in the library: the built-in motor files and those in `$BONES_HOME/motors`.

    Args:
        where: Conditions that a motor must all meet, each as `<name> <operator> <value>` with `>=`, `<=`, `>`,
            `<` or `=`. Examples: `tau_peak >= 20`, `mass < 1`, `vendor = RobStride`. Names: the dimensions
            (`d_body`, `h_body`, `d_back`, `h_back`, `d_flange`, `h_flange`, mm), the properties (`tau_peak`,
            `tau_rated`, `mass`, `gear_ratio`, `speed_noload`, ...), the catalogue values of the file (`voltage`,
            `kt`, `poles`, ...), and `diameter`, `length`, `armature`, `torque_density`. Without conditions, all
            motors are returned.
        sort: Name to sort by, smallest first. A leading `-` sorts largest first.

    Returns:
        One entry per motor with `name` (use it as `file` in a robot file or in the `motors` argument of
        `build_robot`), `label`, `vendor`, `geometry_mm`, the properties, `catalog`, `diameter_mm`, `length_mm`
        and `torque_density`.
    """
    from . import catalog

    return [
        {
            "name": m.file or m.name,
            "label": m.label,
            "vendor": m.vendor,
            "geometry_mm": {k: round(v, 3) for k, v in m.to_dict()["geometry"].items()},
            **{k: float(f"{v:.6g}") for k, v in m.properties.items()},
            "catalog": dict(m.catalog),
            "diameter_mm": round(catalog.motor_value(m, "diameter"), 3),
            "length_mm": round(catalog.motor_value(m, "length"), 3),
            "torque_density": round(catalog.motor_value(m, "torque_density"), 2),
        }
        for m in catalog.find_motors(*(where or []), sort=sort)
    ]


def describe_robot(robot: str, preset: str | None = None) -> dict:
    """Describe one robot: parameters, motors, joints, presets and the main numbers.

    Args:
        robot: A name from `list_robots`, or the path of a robot file (YAML).
        preset: One of the robot's presets. Without it the plain file is described.

    Returns:
        `parameters` (name, value, range, unit, description and `independent`: only those can be varied),
        `motors` (dimensions in mm and properties for each motor alias), `joints` (motor, range and home angle in
        degrees, `locked` if the joint does not move), `presets`, `options`, `ndof`, `mass_kg`, `base_height_m`.
    """
    design = _design(robot, preset=preset)
    r = design.robot
    parameters = [
        {
            "name": p.name,
            "value": float(p.value),
            "min": p.min,
            "max": p.max,
            "unit": p.unit,
            "description": p.desc,
            "group": p.group,
            "independent": bool(p.independent),
        }
        for p in r.params
    ]
    motors = {
        alias: {
            "label": m.label,
            **({"file": m.file} if m.file else {}),
            "geometry_mm": {k: round(v, 3) for k, v in m.to_dict()["geometry"].items()},
            **({"adapter_mm": m.to_dict()["adapter"]} if m.geometry["h_adapter"] > 0 else {}),
            **{k: float(f"{v:.6g}") for k, v in m.properties.items()},
        }
        for alias, m in r.motors.items()
    }
    joints = [
        {
            "name": j.name,
            "motor": j.motor.name,
            "range_deg": [float(j.range[0]), float(j.range[1])] if j.range else None,
            "home_deg": float(j.init),
            "locked": j.locked is not None,
        }
        for j in r.joints()
    ]
    return {
        "name": design.name,
        "label": design.spec.get("label", design.name),
        "description": design.spec.get("description", ""),
        **_info(design),
        "parameters": parameters,
        "motors": motors,
        "joints": joints,
        "presets": design.presets,
        "options": dict(r.options),
    }


def build_robot(
    robot: str,
    output_dir: str,
    params: dict[str, float] | None = None,
    motors: dict[str, dict[str, Any]] | None = None,
    joints: dict[str, Any] | None = None,
    preset: str | None = None,
    urdf: bool = True,
    isaaclab: bool = False,
    keypoints: bool = False,
) -> dict:
    """Build one robot and write it as MJCF and, on request, URDF.

    Args:
        robot: A name from `list_robots`, or the path of a robot file (YAML).
        output_dir: Folder for the files. The call makes it if it is not there.
        params: Parameter values that differ from the file, for example `{"thigh_len": 240}` (mm or degrees).
        motors: Motor values that differ, for example `{"rs06": {"d_body": 95, "tau_peak": 40}}`. An entry
            `{"rs06": {"file": "rs03"}}` puts another motor of the library (a name from `find_motors`) in place
            of the robot's own.
        joints: Joint settings: `{"FL_knee": -70}` sets the home angle in degrees, `{"FL_hip": {"locked": 0}}`
            holds a joint at an angle.
        preset: One of the robot's presets, applied before the other values.
        urdf: Also write the URDF and `<name>.actuators.json` (gains, limits, armature and home angle per joint).
        isaaclab: Also write `<name>_isaaclab.py`, an Isaac Lab `ArticulationCfg` for the URDF.
        keypoints: Also return the key points (mm, base frame, home pose).

    Returns:
        `files` (paths by kind), `ndof`, `mass_kg`, `base_height_m`, `joints` (names in model order) and, on
        request, `keypoints`.
    """
    design = _design(robot, params, motors, joints, preset)
    paths = design.save(output_dir, urdf=urdf, isaaclab=isaaclab)
    result = {"files": {k: str(v) for k, v in paths.items()}, **_info(design), "joints": design.joint_names}
    if keypoints:
        result["keypoints"] = design.keypoints()
    return result


def sample_designs(
    robot: str,
    output_dir: str,
    n: int = 8,
    spread: float = 0.25,
    seed: int = 0,
    only: list[str] | None = None,
    params: dict[str, float] | None = None,
    preset: str | None = None,
    urdf: bool = True,
    stand_seconds: float = 2.0,
) -> dict:
    """Write a batch of designs of one robot: the robot at its own values and `n` sampled variants.

    Each independent length and angle parameter is drawn uniformly within `spread` of its value and inside its
    own range. The same seed gives the same batch.

    Args:
        robot: A name from `list_robots`, or the path of a robot file (YAML).
        output_dir: Folder for the batch.
        n: Number of sampled variants.
        spread: Fraction of each value the draw may move, for example 0.25 for 25 %.
        seed: Seed of the random draw.
        only: Names of the parameters to vary. Without it all independent parameters vary.
        params: Parameter values of the starting design.
        preset: Preset of the starting design.
        urdf: Also write a URDF, an actuator table and the Isaac Lab module.
        stand_seconds: Length of the standing test in seconds. 0 leaves the test out.

    Returns:
        `folder`, `count`, `failed` (designs that did not build), `params_csv`, `columns` (name to meaning) and
        `varied` (the parameters that differ between the designs).
    """
    from .design import write_designs

    base = _design(robot, params, preset=preset)
    designs = [base, *base.sample(int(n), spread=spread, seed=seed, only=only)]
    result = write_designs(designs, output_dir, urdf=urdf, stand_seconds=stand_seconds)
    out = Path(output_dir)
    failed = result.get("failed", [])
    return {
        "folder": str(out),
        "count": len(designs) - len(failed),
        "failed": failed,
        "params_csv": str(out / "params.csv"),
        "columns": result.get("columns", {}),
        "varied": list(result.get("parameters", {})),
    }


def fusion_scripts(
    robot: str,
    output_dir: str,
    params: dict[str, float] | None = None,
    preset: str | None = None,
    variants: int = 0,
    spread: float = 0.25,
    seed: int = 0,
    link_style: str | None = None,
) -> dict:
    """Write the two script folders that Autodesk Fusion runs: one builds the robot, one exports its values.

    The user runs them in Fusion from Utilities > Scripts and Add-Ins. This call does not start Fusion.

    Args:
        robot: A name from `list_robots`, or the path of a robot file (YAML).
        output_dir: Folder that receives `<robot>_build/` and `robot_export/`.
        params: Parameter values that differ from the file.
        preset: Preset of the design.
        variants: Number of sampled variants to add as rows of the Configurations table.
        spread: Fraction of each value the draw may move.
        seed: Seed of the random draw.
        link_style: How links are drawn (`bone`, `bent`, `spec`, ...). Without it the robot's own style is used.

    Returns:
        `build` and `export` (the two folders), `rows` (names of the configuration rows), `parameters` (count of
        Fusion user parameters) and `warnings` (lengths that are plain numbers and do not follow a parameter).
    """
    design = _design(robot, params, preset=preset)
    rows = design.sample(int(variants), spread=spread, seed=seed) if variants else None
    made = design.to_fusion(output_dir, variants=rows, link_style=link_style)
    plan = made["plan"]
    return {
        "build": str(made["build"]),
        "export": str(made["export"]),
        "rows": [row["name"] for row in plan.get("configurations", [])],
        "parameters": len(plan.get("params", [])),
        "warnings": plan.get("warnings", []),
    }


def read_fusion_export(file: str, robot: str | None = None, row: str | None = None) -> dict:
    """Read the JSON file that the `robot_export` script wrote in Fusion and compare it with MuJoCo.

    Args:
        file: Path of the export.
        robot: Name or file of the robot. Without it the robot named in the export is used.
        row: One configuration row. Without it every row is read.

    Returns:
        `robot`, `active` (the row that was active in Fusion) and `rows`. Each row has the values that differ from
        the robot file (`params`, `motors`, `joints`), `preset`, `keypoints` (count), `largest_distance_mm`
        between the key points of Fusion and of MuJoCo, `where` (the point with that distance) and `notes`.
    """
    from .fusion import from_fusion, read_export, rows_from_fusion
    from .spec import load_spec

    export = read_export(file)
    name = robot or export.get("robot")
    if not name:
        raise SpecError("the export does not name its robot; pass robot")
    spec = load_spec(name)
    rows = [from_fusion(spec, export, row)] if row else rows_from_fusion(spec, export)
    return {
        "robot": spec.get("name", name),
        "active": export.get("active"),
        "rows": [
            {
                "name": r.name,
                "preset": r.preset,
                "params": r.overrides,
                "motors": r.motor_overrides,
                "joints": r.joints,
                "keypoints": r.points,
                "largest_distance_mm": r.distance,
                "where": r.where,
                "notes": list(r.notes),
            }
            for r in rows
        ],
    }


READ_TOOLS = (
    list_docs,
    search_docs,
    read_doc,
    python_api,
    list_robots,
    describe_robot,
    find_motors,
    read_fusion_export,
)
WRITE_TOOLS = (build_robot, sample_designs, fusion_scripts)


# ------------------------------------------------------------------------------------------------------- the server
def make_server():
    """Return the MCP server with every tool of this module registered."""
    try:
        from mcp.server.mcpserver import MCPServer
        from mcp.server.mcpserver.exceptions import ToolError
        from mcp.types import ToolAnnotations
    except ImportError as error:
        raise SystemExit(
            'The MCP server needs the "mcp" package, version 2 or later: pip install "robot-bones[mcp]"'
        ) from error

    from . import __version__

    def reported(tool):
        """Send a wrong name, value or path to the caller as the tool's message, not as a crash."""

        @functools.wraps(tool)
        def call(*args, **kwargs):
            try:
                return tool(*args, **kwargs)
            except (SpecError, ValueError, OSError) as error:
                raise ToolError(str(error)) from error

        return call

    server = MCPServer("bones", instructions=INSTRUCTIONS, version=__version__)
    for tool in READ_TOOLS:
        server.tool(annotations=ToolAnnotations(readOnlyHint=True), structured_output=False)(reported(tool))
    for tool in WRITE_TOOLS:
        server.tool(annotations=ToolAnnotations(readOnlyHint=False, destructiveHint=False), structured_output=False)(
            reported(tool)
        )
    return server


def main() -> None:
    """Run the server on standard input and output."""
    make_server().run("stdio")
