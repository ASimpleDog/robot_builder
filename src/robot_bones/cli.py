"""Command line: ``python -m robot_bones <command>``."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .spec import SpecError, list_robots, load_spec, resolve, show_drafts


def _overrides(items):
    out = {}
    for it in items or []:
        k, _, v = it.partition("=")
        out[k.strip()] = float(v)
    return out


def _terrain(a):
    if not getattr(a, "terrain", None):
        return None
    t = {"type": a.terrain, "difficulty": a.difficulty, "seed": a.seed}
    return t


def cmd_motors(a):
    from .catalog import find_motors, motor_value

    motors = find_motors(*a.where, sort=a.sort)
    if a.json:
        print(json.dumps([m.to_dict() for m in motors], ensure_ascii=False, indent=1))
        return
    cols = [("name", 12), ("peak N·m", 8), ("rated", 6), ("rpm", 5), ("ratio", 6), ("kg", 6), ("D mm", 6), ("L mm", 6)]
    print(" ".join(f"{t:{'<' if i == 0 else '>'}{w}s}" for i, (t, w) in enumerate(cols)) + "  label")
    for m in motors:
        p = m.properties
        size = f"{motor_value(m, 'diameter'):6.1f} {motor_value(m, 'length'):6.1f}"
        print(
            f"{m.file or m.name:12s} {p['tau_peak']:8g} {p['tau_rated']:6g} {p['speed_noload']:5g} "
            f"{p['gear_ratio']:6g} {p['mass']:6.3f} {size}  {m.label}"
        )


def cmd_list(a):
    from .mjcf import build

    names = list_robots(drafts=show_drafts())
    if a.where:
        from .catalog import find_robots

        names = [e["name"] for e in find_robots(*a.where)]
    for n in names:
        try:
            r = resolve(load_spec(n))
            b = build(r, scene=False)
            print(f"{n:22s} {b.info['ndof']:3d} DoF  {b.info['mass']:7.2f} kg  {r.label}")
        except Exception as e:
            print(f"{n:22s} ERROR {e}")


def cmd_build(a):
    from . import skins
    from .mjcf import build

    robot = resolve(load_spec(a.robot), overrides=_overrides(a.set), preset=a.preset)
    out = Path(a.out or f"build/{robot.name}.xml")
    out.parent.mkdir(parents=True, exist_ok=True)
    skin = skins.skin_for_mjcf(robot.name, out.parent) if (a.skin and skins.has_skin(robot.name)) else None
    b = build(robot, skin=skin, terrain=_terrain(a))
    out.write_text(b.xml(), encoding="utf-8")
    print(f"{out}: {b.info['ndof']} DoF, {b.info['mass']:.2f} kg, base height {b.base_height:.3f} m")
    return out


def cmd_view(a):
    import subprocess

    out = cmd_build(a)
    cmd = [sys.executable, "-m", "mujoco.studio.viewer", f"--model={out}"]
    if a.web:
        cmd += ["--gfx=web", f"--port={a.port}", "--private"]
    print(" ".join(cmd))
    subprocess.call(cmd)


def cmd_keypoints(a):
    from .mjcf import build, keypoints

    robot = resolve(load_spec(a.robot), overrides=_overrides(a.set), preset=a.preset)
    b = build(robot, scene=False, floating=False)
    kp = keypoints(b)
    if a.json:
        print(json.dumps({k: [round(float(x) * 1000, 4) for x in v] for k, v in kp.items()}, indent=1))
        return
    print(
        f"# {robot.name}: key points in the world frame at the home pose, mm (base at z = {b.base_height * 1000:.1f})"
    )
    for k, v in kp.items():
        print(f"{k:28s} {v[0] * 1000:10.3f} {v[1] * 1000:10.3f} {v[2] * 1000:10.3f}")


def cmd_serve(a):
    from .server import serve

    serve(a.host, a.port, open_browser=a.open)


def cmd_check(a):
    from .mjcf import build

    bad = 0
    for n in [a.robot] if a.robot else list_robots():
        try:
            r = resolve(load_spec(n))
            b = build(r)
            cmp_ = (r.meta or {}).get("compare") or {}
            extra = f"  joint error vs source {cmp_['max_joint_err_mm']:.2f} mm" if "max_joint_err_mm" in cmp_ else ""
            print(f"ok   {n:22s} {b.info['ndof']:3d} DoF {b.info['mass']:7.2f} kg{extra}")
        except Exception as e:
            bad += 1
            print(f"FAIL {n:22s} {type(e).__name__}: {e}")
    return 1 if bad else 0


def cmd_import(a):
    from .importer import import_model

    motors = {}
    for item in a.motor:
        joint, sep, motor = item.partition("=")
        if not (joint and sep and motor):
            raise SpecError(f"--motor takes JOINT=MOTOR, got '{item}'")
        motors[joint] = motor
    path = import_model(
        a.xml,
        a.name,
        label=a.label,
        skin=not a.no_skin,
        motors=motors,
        damping=a.damping,
        servo_gain=a.servo_gain,
        slide=a.slide,
    )
    print(f"wrote {path}")


def cmd_urdf(a):
    from .mjcf import build
    from .urdf import actuator_table, to_urdf

    robot = resolve(load_spec(a.robot), overrides=_overrides(a.set), preset=a.preset)
    out = Path(a.out or f"build/{robot.name}.urdf")
    out.parent.mkdir(parents=True, exist_ok=True)
    b = build(robot, scene=False)
    out.write_text(to_urdf(b), encoding="utf-8")
    out.with_suffix(".actuators.json").write_text(json.dumps(actuator_table(b), indent=1), encoding="utf-8")
    table = out.with_suffix(".actuators.json").name
    print(f"{out}: {b.info['ndof']} DoF, {b.info['mass']:.2f} kg (gains and limits in {table})")
    if a.isaaclab:
        from .isaaclab import describe, module_text

        mod = out.with_name(f"{out.stem}_isaaclab.py")
        mod.write_text(module_text([describe(b, out.stem)], robot.name), encoding="utf-8")
        print(f"{mod}: Isaac Lab ArticulationCfg for {out.name} (generated text, not run in Isaac Sim)")


def cmd_dataset(a):
    from .dataset import write_dataset

    out = Path(a.out or f"build/dataset/{a.robot}")
    meta = write_dataset(
        a.robot,
        out,
        n=a.n,
        spread=a.spread,
        seed=a.seed,
        preset=a.preset,
        only=a.only,
        urdf=not a.no_urdf,
        base=_overrides(a.set),
    )
    ok = sum(1 for _ in open(out / "params.csv", encoding="utf-8")) - 1
    print(f"{out}: {meta['count']} variants ({len(meta['failed'])} could not be built), params.csv has {ok} rows")


def cmd_designmap(a):
    from .server import design_map

    m = design_map(
        {
            "name": a.robot,
            "px": a.x,
            "py": a.y,
            "nx": a.n,
            "ny": a.n,
            "spread": a.spread,
            "overrides": _overrides(a.set),
            "preset": a.preset,
        },
        xml=True,
    )
    out = Path(a.out or f"build/designmap/{a.robot}.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({"name": a.robot, **m}, ensure_ascii=False), encoding="utf-8")
    bad = sum(1 for c in m["cells"] if "xml" not in c)
    print(
        f"{out}: {m['x']['name']} x {m['y']['name']}, {len(m['cells'])} cells"
        + (f" ({bad} could not be built)" if bad else "")
    )
    print(f"run it: node tools/design_map.mjs {out}")


def cmd_to_fusion(a):
    from .fusion import fusion_plan, write_fusion_scripts
    from .variations import sample

    spec = load_spec(a.robot)
    over = _overrides(a.set)
    variants = None
    if a.variants:
        variants = {
            f"variant_{i + 1:03d}": v
            for i, v in enumerate(sample(a.robot, a.variants, seed=a.seed, spread=a.spread, base=over, only=a.only))
        }
    options = {"overrides": over, "link_style": a.link_style, "variants": variants, "presets": not a.no_presets}
    if a.plan:  # the part list alone: what the Fusion add-in asks for
        plan = fusion_plan(spec, **options)
        where = Path(a.plan)
        where.parent.mkdir(parents=True, exist_ok=True)
        where.write_text(json.dumps(plan, ensure_ascii=False), encoding="utf-8")
    else:
        r = write_fusion_scripts(spec, Path(a.out or "build/fusion"), **options)
        plan, where = r["plan"], r["build"]
    print(
        f"{where}: {len(plan['links'])} links, {len(plan['joints'])} joints, {len(plan['params'])} parameters, "
        f"{len(plan['configurations'])} configuration rows"
    )
    if plan["numeric"]:
        print(f"  {plan['numeric']} lengths are plain numbers: they do not follow the parameters in Fusion")
    for w in plan["warnings"]:
        print(f"  note: {w}")
    if not a.plan:
        print(f"{r['export']}: writes a design's parameters and key points to a file for 'from-fusion'")
        print("In Fusion: Utilities > Scripts and Add-Ins > + > Script or add-in from device, choose the folder, Run.")


def cmd_fusion_addin(a):
    from .fusion import write_fusion_addin

    try:
        folder = write_fusion_addin(a.dir, python=a.python)
    except OSError as e:
        raise SpecError(f"{e}; use --dir") from e
    print(f"{folder}: the Fusion add-in, set to call {a.python or sys.executable}")
    print("In Fusion: Utilities > Add-Ins > Scripts and Add-Ins, tab Add-Ins, choose Bones, Run.")
    print("The commands 'Build robot from YAML' and 'Export parameter table' are then under Utilities > Add-Ins.")


def cmd_from_fusion(a):
    from .fusion import from_fusion, read_export, spec_of_export
    from .mjcf import build

    export = read_export(a.file)
    spec = spec_of_export(export, a.robot)
    name = spec["name"]
    names = list(export["rows"]) if a.all else [a.row or export.get("active") or next(iter(export["rows"]))]
    out = Path(a.out or "build/from_fusion")
    out.mkdir(parents=True, exist_ok=True)
    bad = 0
    for n in names:
        r = from_fusion(spec, export, n)
        b = build(r.robot)
        path = out / f"{name}_{n}.xml"
        path.write_text(b.xml(), encoding="utf-8")
        changed = len(r.overrides) + sum(len(v) for v in r.motor_overrides.values())
        if r.distance is None:
            match = "no key points in the file"
        else:
            match = f"{r.points} key points, largest distance from Fusion {r.distance:.5f} mm"
            if r.distance > a.tol:
                bad += 1
                match += f" at {r.where} (over {a.tol} mm)"
        on = f"preset {r.preset}" if r.preset else "the spec"
        print(f"{path}: {changed} values and {len(r.joints)} joint angles differ from {on}; {match}")
        for note in r.notes:
            print(f"  note: {note}")
        if a.json:
            (out / f"{name}_{n}.json").write_text(
                json.dumps(
                    {
                        "robot": name,
                        "row": n,
                        "preset": r.preset,
                        "overrides": r.overrides,
                        "motor_overrides": r.motor_overrides,
                        "joints": r.joints,
                        "distance_mm": r.distance,
                    },
                    indent=1,
                ),
                encoding="utf-8",
            )
    return 1 if bad else 0


def cmd_static(a):
    from .static_site import export_static

    print(export_static(Path(a.out), python=Path(a.python) if a.python else None))


def cmd_mcp(a):
    from .mcp_server import main as run

    run()


def main(argv=None):
    p = argparse.ArgumentParser(
        prog="bones",
        description="Write robots from parameters as MuJoCo MJCF, URDF and Autodesk Fusion scripts.",
    )
    sub = p.add_subparsers(dest="cmd", required=True)

    def common(s):
        s.add_argument("robot")
        s.add_argument("--set", action="append", metavar="PARAM=VALUE", help="override a parameter")
        s.add_argument("--preset")

    s = sub.add_parser("list", help="list robot specs")
    s.add_argument(
        "where", nargs="*", metavar="CONDITION", help='only robots that meet it, such as "ndof=12" "mass<20"'
    )
    s.set_defaults(fn=cmd_list)
    s = sub.add_parser("motors", help="list the motors of the library, or those that meet conditions")
    s.add_argument("where", nargs="*", metavar="CONDITION", help='such as "tau_peak>=20" "mass<1" "vendor=RobStride"')
    s.add_argument("--sort", default="tau_peak", help="value to sort by; a leading - sorts largest first")
    s.add_argument("--json", action="store_true")
    s.set_defaults(fn=cmd_motors)
    s = sub.add_parser("serve", help="start the web viewer")
    s.add_argument("--host", default="127.0.0.1")
    s.add_argument("--port", type=int, default=8765)
    s.add_argument("--open", action="store_true", help="open the browser")
    s.set_defaults(fn=cmd_serve)
    for nm, fn, hp in (("build", cmd_build, "write MJCF"), ("view", cmd_view, "build and open in MuJoCo Studio")):
        s = sub.add_parser(nm, help=hp)
        common(s)
        s.add_argument("-o", "--out")
        s.add_argument("--skin", action="store_true", help="include vendor appearance meshes")
        s.add_argument("--terrain", help="terrain type (flat, rough, stairs_up, curriculum, ...)")
        s.add_argument("--difficulty", type=float, default=0.5)
        s.add_argument("--seed", type=int, default=0)
        if nm == "view":
            s.add_argument("--web", action="store_true", help="serve the Studio web viewer instead of a window")
            s.add_argument("--port", type=int, default=8080)
        s.set_defaults(fn=fn)
    s = sub.add_parser("keypoints", help="print motor key points (mm)")
    common(s)
    s.add_argument("--json", action="store_true")
    s.set_defaults(fn=cmd_keypoints)
    s = sub.add_parser("check", help="build every spec and report")
    s.add_argument("robot", nargs="?")
    s.set_defaults(fn=cmd_check)
    s = sub.add_parser("import", help="make a spec (and skin pack) from an existing MJCF")
    s.add_argument("xml")
    s.add_argument("name")
    s.add_argument("--label")
    s.add_argument("--no-skin", action="store_true")
    s.add_argument(
        "--motor",
        action="append",
        default=[],
        metavar="JOINT=MOTOR",
        help="put this motor of the library on the joints whose name matches the regular expression JOINT",
    )
    s.add_argument(
        "--damping",
        choices=["motor", "source"],
        default="motor",
        help="where the damping of a joint comes from: its motor (default) or the joint of the source model",
    )
    s.add_argument(
        "--servo-gain",
        type=float,
        default=1.0,
        metavar="K",
        help="multiply the kp and kd that the motors give the joint servos by K (default 1)",
    )
    s.add_argument(
        "--slide",
        choices=["mass", "link"],
        default="mass",
        help="how far a motor is slid along its axis: until its link balances where the source link does (default), "
        "or until the motor is centred on the link that carries it",
    )
    s.set_defaults(fn=cmd_import)
    s = sub.add_parser("urdf", help="write URDF and an actuator table")
    common(s)
    s.add_argument("-o", "--out")
    s.add_argument(
        "--isaaclab", action="store_true", help="also write an Isaac Lab ArticulationCfg module next to the URDF"
    )
    s.set_defaults(fn=cmd_urdf)
    s = sub.add_parser("dataset", help="write N sampled variants (MJCF, URDF, params.csv)")
    common(s)
    s.add_argument("-n", type=int, default=32, help="number of sampled variants (the spec itself is added as 000)")
    s.add_argument("--spread", type=float, default=0.25, help="each length is drawn within +-spread of its value")
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--only", nargs="+", metavar="PARAM", help="vary only these parameters")
    s.add_argument("--no-urdf", action="store_true")
    s.add_argument("-o", "--out")
    s.set_defaults(fn=cmd_dataset)
    s = sub.add_parser(
        "designmap", help="write a grid of designs over two parameters (run it with tools/design_map.mjs)"
    )
    common(s)
    s.add_argument("--x", metavar="PARAM", help="parameter across (default: the spec's meta.design_axes)")
    s.add_argument("--y", metavar="PARAM", help="parameter up")
    s.add_argument("-n", type=int, default=7, help="steps per axis (2 to 11)")
    s.add_argument("--spread", type=float, default=0.3, help="each axis covers +-spread of the parameter's value")
    s.add_argument("-o", "--out")
    s.set_defaults(fn=cmd_designmap)
    s = sub.add_parser("to-fusion", help="write the Fusion scripts that build a robot and export its values")
    common(s)
    s.add_argument("-o", "--out", help="folder for the script folders (default build/fusion)")
    s.add_argument("--link-style", help="how links are drawn (bone, bent, spec, ...; default: the robot's own)")
    s.add_argument("--variants", type=int, default=0, metavar="N", help="add N sampled variants as configuration rows")
    s.add_argument("--spread", type=float, default=0.25)
    s.add_argument("--seed", type=int, default=0)
    s.add_argument("--only", nargs="+", metavar="PARAM", help="vary only these parameters")
    s.add_argument("--no-presets", action="store_true", help="leave the spec's presets out of the configuration table")
    s.add_argument("--plan", metavar="FILE", help="write only the part list to FILE (the Fusion add-in reads it)")
    s.set_defaults(fn=cmd_to_fusion)
    s = sub.add_parser("fusion-addin", help="install the Fusion add-in that builds a robot from its YAML file")
    s.add_argument("--dir", help="folder to write the add-in folder into (default: Fusion's add-in folder)")
    s.add_argument("--python", help="the Python the add-in calls for the part list (default: this one)")
    s.set_defaults(fn=cmd_fusion_addin)
    s = sub.add_parser("from-fusion", help="read a Fusion export and write the same robot as MJCF")
    s.add_argument("file", help="the JSON file the robot_export script wrote")
    s.add_argument("--robot", help="robot name or file to use (default: the one the design was built from)")
    s.add_argument("--row", help="configuration row (default: the one that was active)")
    s.add_argument("--all", action="store_true", help="every configuration row")
    s.add_argument("--tol", type=float, default=0.01, help="largest key-point distance in mm that still passes")
    s.add_argument("--json", action="store_true", help="also write the values that differ from the spec")
    s.add_argument("-o", "--out", help="folder for the MJCF files (default build/from_fusion)")
    s.set_defaults(fn=cmd_from_fusion)
    s = sub.add_parser("static", help="write the viewer as plain files that need no server")
    s.add_argument("out")
    s.add_argument("--python", metavar="DIR", help="folder with a Pyodide runtime: the copy then changes dimensions")
    s.set_defaults(fn=cmd_static)
    s = sub.add_parser("mcp", help="run the MCP server for AI agents on standard input and output")
    s.set_defaults(fn=cmd_mcp)
    a = p.parse_args(argv)
    try:
        r = a.fn(a)
        return r if isinstance(r, int) else 0
    except SpecError as e:
        print(f"spec error: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
