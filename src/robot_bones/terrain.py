"""Terrain generator: height fields for MuJoCo and for the web viewer.

A terrain is described by a small dict, for example:

```python
{"type": "stairs_up", "difficulty": 0.5, "size": 6.0, "seed": 0}
{"type": "curriculum", "types": ["rough", "slope_up", "stairs_up", "stones", "wave"], "rows": 3, "tile": 4.0, "seed": 0}
```

Every tile is square, has height 0 on its border and a flat pad in the middle where the
robot starts. ``difficulty`` runs from 0 to 1. Lengths are metres.
"""

from __future__ import annotations

import base64

import mujoco
import numpy as np

TYPES = ["flat", "rough", "wave", "slope_up", "slope_down", "stairs_up", "stairs_down", "stones", "boxes", "gaps"]
LABELS = {
    "flat": "平地",
    "rough": "碎石",
    "wave": "波浪",
    "slope_up": "上坡",
    "slope_down": "下坡",
    "stairs_up": "上台阶",
    "stairs_down": "下台阶",
    "stones": "梅花桩",
    "boxes": "方块障碍",
    "gaps": "沟",
    "curriculum": "课程网格",
}
DEFAULTS = {
    "type": "flat",
    "difficulty": 0.5,
    "size": 6.0,
    "resolution": 0.05,
    "seed": 0,
    "pad": 1.0,
    "rows": 3,
    "tile": 4.0,
    "types": ["rough", "slope_down", "stairs_up", "stairs_down", "stones", "boxes"],
}


def _grid(n, size):
    c = (np.arange(n) + 0.5) / n * size - size / 2
    return np.meshgrid(c, c)  # x[row, col], y[row, col]


def _blur(a, k):
    for axis in (0, 1):
        pad = [(k, k) if i == axis else (0, 0) for i in range(2)]
        p = np.pad(a, pad, mode="edge")
        c = np.cumsum(p, axis=axis)
        c = np.concatenate([np.zeros_like(np.take(c, [0], axis=axis)), c], axis=axis)
        lo = np.take(c, np.arange(0, a.shape[axis]), axis=axis)
        hi = np.take(c, np.arange(2 * k + 1, a.shape[axis] + 2 * k + 1), axis=axis)
        a = (hi - lo) / (2 * k + 1)
    return a


def tile(kind: str, difficulty: float, size: float, res: float, rng, pad: float = 1.0):
    """Heights (n, n) of one tile and the height of its start pad."""
    n = max(8, int(round(size / res)))
    x, y = _grid(n, size)
    d = float(np.clip(difficulty, 0.0, 1.0))
    r = np.maximum(np.abs(x), np.abs(y))  # square distance from the tile centre
    half = size / 2
    edge = np.clip((half - r) / 0.4, 0.0, 1.0)  # 1 inside, falls to 0 on the border
    padm = np.clip((r - pad / 2) / 0.3, 0.0, 1.0)  # 0 on the pad, 1 away from it
    h = np.zeros((n, n))
    pad_h = 0.0
    if kind == "rough":
        amp = 0.02 + 0.10 * d
        noise = _blur(rng.uniform(-1, 1, (n, n)), max(1, int(0.08 / res)))
        noise /= max(1e-9, np.abs(noise).max())
        h = amp * noise * edge * padm
    elif kind == "wave":
        amp = 0.03 + 0.12 * d
        k = 2 * np.pi / (1.6 - 0.6 * d)
        h = amp * np.sin(k * x) * np.cos(k * y) * edge * padm
    elif kind in ("slope_down", "slope_up"):
        ang = np.radians(5 + 25 * d)
        pad_h = np.tan(ang) * (half - pad / 2 - 0.2)
        h = np.clip((half - 0.2 - r) * np.tan(ang), 0.0, pad_h)
        if kind == "slope_up":  # a pit: walking away from the pad goes uphill
            h, pad_h = -h, -pad_h
    elif kind in ("stairs_down", "stairs_up"):
        step_h = 0.04 + 0.16 * d
        step_w = 0.30
        k = np.floor(np.clip(half - 0.3 - r, 0, None) / step_w)
        kmax = np.floor((half - 0.3 - pad / 2) / step_w)
        h = np.minimum(k, kmax) * step_h
        pad_h = kmax * step_h
        if kind == "stairs_up":
            h, pad_h = -h, -pad_h
    elif kind == "stones":
        stone = 0.55 - 0.30 * d
        gap = 0.06 + 0.22 * d
        pitch = stone + gap
        ox, oy = rng.uniform(0, pitch, 2)
        on = (np.mod(x + ox, pitch) < stone) & (np.mod(y + oy, pitch) < stone)
        ix = np.floor((x + ox) / pitch).astype(int)
        iy = np.floor((y + oy) / pitch).astype(int)
        jitter = rng.uniform(-0.03, 0.03, (ix.max() - ix.min() + 1, iy.max() - iy.min() + 1)) * d
        h = np.where(on, jitter[ix - ix.min(), iy - iy.min()], -0.6)
        h = np.where(r < pad / 2 + 0.1, 0.0, h)
        h = np.where(r > half - 0.25, 0.0, h)
    elif kind == "boxes":
        count = int(10 + 30 * d)
        for _ in range(count):
            w, depth = rng.uniform(0.25, 0.9, 2)
            cx, cy = rng.uniform(-half + 0.6, half - 0.6, 2)
            hh = rng.uniform(0.03, 0.05 + 0.18 * d) * rng.choice([-1, 1], p=[0.25, 0.75])
            m = (np.abs(x - cx) < w / 2) & (np.abs(y - cy) < depth / 2)
            h[m] = hh
        h = h * (padm > 0.5) * (edge > 0.5)
    elif kind == "gaps":
        width = 0.10 + 0.45 * d
        ring = 0.9
        k = np.mod(r - pad / 2 - 0.3, ring + width)
        h = np.where((r > pad / 2 + 0.3) & (k > ring) & (r < half - 0.3), -0.8, 0.0)
    return h, float(pad_h)


def generate(cfg: dict | None):
    """Return ``(heights[nrow, ncol], info)``. Row index runs along y, column index along x.

    ``info`` has ``size`` (x, y extent), ``origin`` (terrain centre in the world so the start pad
    sits at the world origin) and ``pad`` (height of the start pad before shifting; already removed).
    """
    c = dict(DEFAULTS)
    c.update(cfg or {})
    rng = np.random.default_rng(int(c["seed"]))
    res = float(c["resolution"])
    if c["type"] != "curriculum":
        if c["type"] not in TYPES:
            raise ValueError(f"unknown terrain type '{c['type']}' (known: {', '.join(TYPES)}, curriculum)")
        h, pad_h = tile(c["type"], float(c["difficulty"]), float(c["size"]), res, rng, float(c["pad"]))
        size = float(c["size"])
        return h - pad_h, {"size": [size, size], "origin": [0.0, 0.0], "cfg": c, "tiles": [[c["type"]]]}
    types = [t for t in c["types"] if t in TYPES] or ["rough"]
    rows = max(1, int(c["rows"]))
    T = float(c["tile"])
    blocks, pads = [], []
    for ri in range(rows):
        d = (ri + 1) / rows if rows > 1 else float(c["difficulty"])
        row = []
        for t in types:
            h, p = tile(t, d, T, res, rng, float(c["pad"]))
            row.append(h)
            pads.append(p)
        blocks.append(row)
    H = np.block(blocks)
    r0, c0 = 0, len(types) // 2  # start on the easiest row, middle column
    pad_h = pads[r0 * len(types) + c0]
    sx, sy = T * len(types), T * rows
    origin = [sx / 2 - (c0 + 0.5) * T, sy / 2 - (r0 + 0.5) * T]
    return H - pad_h, {"size": [sx, sy], "origin": origin, "cfg": c, "tiles": [[t for t in types] for _ in range(rows)]}


def add_terrain(builder, cfg: dict):
    """Add the height field to a model being built (``builder`` is mjcf._Builder)."""
    h, info = generate(cfg)
    s = builder.s
    lo, hi = float(h.min()), float(h.max())
    elev = max(hi - lo, 1e-3)
    nrow, ncol = h.shape
    s.add_hfield(
        name="terrain",
        nrow=nrow,
        ncol=ncol,
        size=[info["size"][0] / 2, info["size"][1] / 2, elev, 0.2],
        userdata=((h - lo) / elev).astype(np.float32).ravel().tolist(),
    )
    s.worldbody.add_geom(
        name="terrain",
        type=mujoco.mjtGeom.mjGEOM_HFIELD,
        hfieldname="terrain",
        pos=[info["origin"][0], info["origin"][1], lo],
        rgba=[0.613, 0.642, 0.619, 1],  # oklch(0.71 0.012 152)
        contype=1,
        conaffinity=3,
        group=0,
        friction=[1.0, 0.02, 0.001],
    )  # 3: see mjcf.C_GROUND
    builder.roles["terrain"] = "terrain"
    return info


def terrain_payload(cfg: dict) -> dict:
    """Compact form for the web viewer: heights in millimetres as base64 int16."""
    h, info = generate(cfg)
    q = np.clip(np.round(h * 1000), -32000, 32000).astype("<i2")
    return {
        "nrow": int(h.shape[0]),
        "ncol": int(h.shape[1]),
        "size": info["size"],
        "origin": info["origin"],
        "min": float(h.min()),
        "max": float(h.max()),
        "tiles": info["tiles"],
        "heights": base64.b64encode(q.tobytes()).decode("ascii"),
        "cfg": {k: info["cfg"][k] for k in ("type", "difficulty", "seed", "rows", "tile", "size", "types")},
    }
