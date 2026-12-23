"""The texts of a robot file in two languages.

A robot file is written in English: ``label``, ``description``, the ``desc`` and ``group`` of each parameter and the
``label`` of each preset. Its optional ``zh`` block gives the Chinese texts, which the viewer shows when its language
is Chinese::

    zh:
      label: 单电机演示（RS06）
      description: 参数化电机：三个同轴圆柱、三个关键点、两个接口。
      params: {arm_len: 摆杆长度}
      groups: {Link: 连杆}
      presets: {c0: 圆形 0°}

``bones import`` writes parameter descriptions in fixed sentences. Both languages of these sentences and of
the standard group names are here, so an imported file needs no ``zh`` entry for them.
"""

from __future__ import annotations

import re

ZH_KEYS = ("label", "description", "params", "groups", "presets")

# Group names that the built-in robots and the importer use.
GROUPS_ZH = {
    "Trunk": "身体",
    "Hip": "髋",
    "Leg": "腿",
    "Arm": "臂",
    "Torso": "躯干",
    "Chain": "关节链",
    "Sensors": "传感器",
    "Link": "连杆",
}

FOOT_RADIUS = "Radius of the foot ball"


def offset_desc(axis: str, joint: str, ref: str | None) -> str:
    """The importer's description of one offset of a joint axis: from the axis of joint ``ref``, or from the base
    origin when ``ref`` is None."""
    return f"{axis} offset of the {joint} axis from " + (f"the {ref} axis" if ref else "the base origin")


def foot_offset_desc(axis: str, joint: str) -> str:
    """The importer's description of one offset of a foot centre from the axis of the last joint of its leg."""
    return f"{axis} offset of the foot centre from the {joint} axis"


_IMPORTED_ZH = [
    (re.compile(r"^([xyz]) offset of the foot centre from the (\S+) axis$"), r"足端中心相对 \2 轴的 \1 向偏移"),
    (re.compile(r"^([xyz]) offset of the (\S+) axis from the base origin$"), r"\2 轴相对机身原点的 \1 向偏移"),
    (re.compile(r"^([xyz]) offset of the (\S+) axis from the (\S+) axis$"), r"\2 轴相对 \3 轴的 \1 向偏移"),
    (re.compile(rf"^{FOOT_RADIUS}$"), "球形足端半径"),
]


def imported_zh(desc: str) -> str | None:
    """The Chinese text of a description that the importer wrote, or None for any other text."""
    for pattern, zh in _IMPORTED_ZH:
        if pattern.match(desc):
            return pattern.sub(zh, desc)
    return None


def check_zh(block) -> dict:
    """The ``zh`` block of a robot file as a dict. Raises ``ValueError`` for a key that the block cannot have."""
    if block is None:
        return {}
    if not isinstance(block, dict):
        raise ValueError("'zh' must be a mapping with the keys " + ", ".join(ZH_KEYS))
    unknown = [k for k in block if k not in ZH_KEYS]
    if unknown:
        raise ValueError(f"'zh' has no key '{unknown[0]}' (known: {', '.join(ZH_KEYS)})")
    for key in ("params", "groups", "presets"):
        if block.get(key) is not None and not isinstance(block[key], dict):
            raise ValueError(f"'zh.{key}' must be a mapping")
    return block


def zh_texts(robot) -> dict:
    """The Chinese texts of a resolved robot: its ``zh`` block, then the importer's sentences and the standard group
    names for what the block leaves out. Keys without a Chinese text are left out."""
    own = robot.zh or {}
    params = {str(k): str(v) for k, v in (own.get("params") or {}).items()}
    groups = {str(k): str(v) for k, v in (own.get("groups") or {}).items()}
    for p in robot.params:
        if p.name not in params and p.desc and (zh := imported_zh(p.desc)):
            params[p.name] = zh
        if p.group and p.group not in groups and p.group in GROUPS_ZH:
            groups[p.group] = GROUPS_ZH[p.group]
    shown = {p.name for p in robot.params}
    out = {
        "label": own.get("label"),
        "description": own.get("description"),
        "params": {k: v for k, v in params.items() if k in shown},
        "groups": groups,
        "presets": {str(k): str(v) for k, v in (own.get("presets") or {}).items() if k in robot.presets},
    }
    return {k: v for k, v in out.items() if v}
