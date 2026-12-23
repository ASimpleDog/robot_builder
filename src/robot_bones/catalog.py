"""The library of motors and robots: list it, load from it and find entries by conditions.

A condition is a text such as ``"tau_peak >= 20"`` or a keyword such as ``tau_peak=(20, None)``. Both forms
can be mixed::

    find_motors("mass < 1", tau_peak=(20, None), vendor="RobStride")
    find_robots("ndof = 12", motor="rs06")
"""

from __future__ import annotations

import math
import re
from collections.abc import Callable
from typing import Any

from .motors import GEOM_KEYS, PROP_DEFAULTS, Motor, load_motor_file
from .spec import SpecError, library_dirs, list_robots, load_spec, resolve, show_drafts

MOTOR_TEXT_KEYS = ["name", "label", "vendor"]
MOTOR_DERIVED_KEYS = ["diameter", "length", "armature", "torque_density"]
ROBOT_KEYS = ["name", "label", "kind", "ndof", "mass", "height", "motor"]

_CONDITION = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*(>=|<=|==|=|>|<)\s*(.+?)\s*$")
_COMPARE: dict[str, Callable[[float, float], bool]] = {
    ">=": lambda a, b: a >= b,
    "<=": lambda a, b: a <= b,
    ">": lambda a, b: a > b,
    "<": lambda a, b: a < b,
}


def list_motors() -> list[str]:
    """Names of the motor files: those in ``$BONES_HOME/motors`` and those that come with the package."""
    return sorted({p.stem for d in library_dirs("motors") for p in d.glob("*.yaml")})


def load_motor(name: str) -> Motor:
    """The motor of one file of the library.

    Raises:
        SpecError: No motor file has this name.
    """
    for folder in library_dirs("motors"):
        path = folder / f"{name}.yaml"
        if path.is_file():
            return load_motor_file(path)
    raise SpecError(f"no motor named '{name}' (known: {', '.join(list_motors())})")


def motor_value(motor: Motor, key: str) -> Any:
    """One value of a motor by its name in a condition, or None if the motor has no such value.

    Names: ``name``, ``label``, ``vendor``; the six dimensions; the properties (``tau_peak``, ``mass``, ...); the
    entries of the file's ``catalog`` block (``voltage``, ``kt``, ...); and four derived values: ``diameter`` (the
    largest of the three, mm), ``length`` (back to flange face, mm), ``armature`` (kg·m²) and ``torque_density``
    (peak torque per mass, N·m/kg).
    """
    if key in MOTOR_TEXT_KEYS:
        return getattr(motor, key)
    if key in GEOM_KEYS:
        return motor.geometry[key]
    if key in motor.properties:
        return motor.properties[key]
    if key == "diameter":
        return max(motor.geometry[k] for k in ("d_body", "d_back", "d_flange"))
    if key == "length":
        return motor.stator_len + motor.geometry["h_flange"]
    if key == "armature":
        return motor.armature
    if key == "torque_density":
        return motor.properties["tau_peak"] / motor.properties["mass"]
    return motor.catalog.get(key)


def _number(text: str) -> float | None:
    try:
        return float(text)
    except ValueError:
        return None


def _same(value: Any, wanted: Any) -> bool:
    if isinstance(value, (list, tuple, set)):
        return any(_same(v, wanted) for v in value)
    if isinstance(wanted, str):
        number = _number(wanted)
        if number is not None and isinstance(value, (int, float)):
            return math.isclose(float(value), number, rel_tol=1e-9, abs_tol=1e-12)
        return str(value).strip().lower() == wanted.strip().lower()
    if isinstance(value, (int, float)) and isinstance(wanted, (int, float)):
        return math.isclose(float(value), float(wanted), rel_tol=1e-9, abs_tol=1e-12)
    return value == wanted


def _test(key: str, wanted: Any) -> Callable[[Any], bool]:
    """The test for one keyword condition: a callable, a ``(low, high)`` pair or a value to equal."""
    if callable(wanted):
        return lambda v: v is not None and bool(wanted(v))
    if isinstance(wanted, (tuple, list)):
        if len(wanted) != 2:
            raise SpecError(f"condition on '{key}': a range is (low, high), with None for an open end")
        low, high = wanted
        return lambda v: isinstance(v, (int, float)) and (low is None or v >= low) and (high is None or v <= high)
    return lambda v: v is not None and _same(v, wanted)


def parse_condition(text: str) -> tuple[str, Callable[[Any], bool]]:
    """Read a condition such as ``"tau_peak >= 20"``, ``"mass < 0.7"`` or ``"vendor = RobStride"``.

    Returns:
        The name of the value and a test for it.

    Raises:
        SpecError: The text is not ``<name> <operator> <value>`` with one of ``>=``, ``<=``, ``>``, ``<``, ``=``.
    """
    match = _CONDITION.match(text)
    if not match:
        raise SpecError(f"cannot read the condition '{text}': write <name> <operator> <value>, such as tau_peak>=20")
    key, op, raw = match.groups()
    raw = raw.strip("'\"")
    if op in ("=", "=="):
        return key, lambda v: v is not None and _same(v, raw)
    number = _number(raw)
    if number is None:
        raise SpecError(f"condition '{text}': {op} needs a number")
    return key, lambda v: isinstance(v, (int, float)) and _COMPARE[op](v, number)


def _tests(where: tuple, conditions: dict, known: set[str], what: str) -> list[tuple[str, Callable[[Any], bool]]]:
    tests = [parse_condition(w) for w in where] + [(k, _test(k, v)) for k, v in conditions.items()]
    unknown = sorted({k for k, _ in tests} - known)
    if unknown:
        raise SpecError(f"unknown {what} value {', '.join(unknown)} (known: {', '.join(sorted(known))})")
    return tests


def _sorted(items: list, sort: str | None, value: Callable[[Any, str], Any], known: set[str], what: str) -> list:
    if not sort:
        return items
    key, descending = (sort[1:], True) if sort.startswith("-") else (sort, False)
    if key not in known:
        raise SpecError(f"cannot sort {what}s by '{key}' (known: {', '.join(sorted(known))})")

    def rank(item):
        v = value(item, key)
        if isinstance(v, (list, tuple)):
            v = ", ".join(map(str, v))
        number = isinstance(v, (int, float))
        return (v is None, 0 if number else 1, (-v if descending else v) if number else str(v).lower())

    return sorted(items, key=rank)


def find_motors(*where: str, sort: str | None = "tau_peak", **conditions: Any) -> list[Motor]:
    """The motors of the library that meet every condition.

    Args:
        *where: Conditions as text, for example ``"tau_peak >= 20"``. ``motor_value`` lists the names.
        sort: Name of the value to sort by, smallest first. A leading ``-`` sorts largest first.
        **conditions: Conditions by keyword: a value to equal (text ignores case), a ``(low, high)`` pair with
            None for an open end, or a function of the value that returns true or false.

    Returns:
        The motors, sorted. A motor that has no value of a name in a condition is left out.

    Raises:
        SpecError: A condition cannot be read, or no motor has a value of that name.
    """
    motors = [load_motor(name) for name in list_motors()]
    known = set(MOTOR_TEXT_KEYS + GEOM_KEYS + list(PROP_DEFAULTS) + MOTOR_DERIVED_KEYS)
    known |= {k for m in motors for k in m.catalog}
    tests = _tests(where, conditions, known, "motor")
    found = [m for m in motors if all(test(motor_value(m, key)) for key, test in tests)]
    return _sorted(found, sort, motor_value, known, "motor")


def _motor_types(spec: dict, robot) -> list[str]:
    """The motor types the joints of a resolved robot use: file names, or ``generic``."""
    defs = spec.get("motors") or {}
    used = sorted({j.motor.name for j in robot.joints()})
    return sorted(
        {
            str((defs.get(a) or {}).get("file", a)) if robot.motors[a].source == "file" else robot.motors[a].source
            for a in used
        }
    )


def motor_users() -> dict[str, list[str]]:
    """For each motor file, the names of the robots of the library whose joints use it.

    A robot whose file cannot be read is left out, and so is a draft unless ``BONES_DRAFTS`` is set.
    """
    users: dict[str, list[str]] = {}
    for name in list_robots(drafts=show_drafts()):
        try:
            spec = load_spec(name)
            types = _motor_types(spec, resolve(spec))
        except Exception:
            continue
        for motor in types:
            if motor != "generic":
                users.setdefault(motor, []).append(name)
    return users


def robot_entry(name: str) -> dict:
    """The values of one robot that ``find_robots`` tests: ``name``, ``label``, ``kind``, ``ndof``, ``mass`` in
    kg, ``height`` of the base at the home pose in m, and ``motor``, the motor types its joints use (the name of
    a motor file, or ``generic`` for a motor sized from its peak torque)."""
    from .mjcf import build

    spec = load_spec(name)
    robot = resolve(spec)
    built = build(robot, scene=False, floating=False)
    types = _motor_types(spec, robot)
    return {
        "name": name,
        "label": robot.label,
        "kind": (robot.meta or {}).get("kind", ""),
        "ndof": int(built.info["ndof"]),
        "mass": round(float(built.info["mass"]), 3),
        "height": round(float(built.info["base_height"]), 3),
        "motor": types,
    }


def find_robots(*where: str, sort: str | None = "name", **conditions: Any) -> list[dict]:
    """The robots of the library that meet every condition.

    Args:
        *where: Conditions as text, for example ``"ndof = 12"`` or ``"mass < 20"``.
        sort: Name of the value to sort by, smallest first. A leading ``-`` sorts largest first.
        **conditions: Conditions by keyword, as for ``find_motors``. ``motor="rs06"`` finds the robots that use
            this motor file.

    Returns:
        One entry per robot, as ``robot_entry`` makes it. A robot whose file does not build is left out, and so
        is a draft (``meta: {draft: true}``) unless the environment variable ``BONES_DRAFTS`` is set.

    Raises:
        SpecError: A condition cannot be read or names an unknown value.
    """
    known = set(ROBOT_KEYS)
    tests = _tests(where, conditions, known, "robot")
    entries = []
    for name in list_robots(drafts=show_drafts()):
        try:
            entries.append(robot_entry(name))
        except (ValueError, KeyError, OSError):
            continue
    found = [e for e in entries if all(test(e.get(key)) for key, test in tests)]
    return _sorted(found, sort, lambda e, k: e.get(k), known, "robot")
