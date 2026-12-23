"""Primitive geometry for motors and links (millimetres, link frames).

A primitive is a dict:
  box      {kind, pos, mat (3x3, columns = box axes), half}
  sphere   {kind, pos, r}
  capsule  {kind, p0, p1, r}
  cylinder {kind, p0, p1, r}
  ellipsoid {kind, pos, mat (3x3, columns = axes), half (semi-axes)}
plus ``role``, ``rgba``, ``mass`` (kg) and ``tag`` (used for the geom name).
"""

from __future__ import annotations

import math

import numpy as np

# Chosen in OKLCH (lightness, chroma, hue) and written as sRGB, which is what MuJoCo takes. Greys carry a faint tint
# of the green's hue, 152. The web viewer uses the same values (web/style.css, web/viewer.js).
COLORS = {
    "stator": (0.142, 0.154, 0.145, 1.0),  # oklch(0.27 0.006 152)
    "back": (0.231, 0.243, 0.233, 1.0),  # oklch(0.36 0.006 152)
    "outlet": (0.071, 0.080, 0.073, 1.0),  # oklch(0.19 0.005 152)
    "flange": (0.721, 0.736, 0.724, 1.0),  # oklch(0.79 0.006 152)
    "adapter": (0.821, 0.836, 0.824, 1.0),  # oklch(0.87 0.006 152)
    "marker": (0.143, 0.623, 0.339, 1.0),  # the green, oklch(0.62 0.15 152)
    "plate": (0.143, 0.623, 0.339, 1.0),
    "rod": (0.143, 0.623, 0.339, 1.0),
    "ball": (0.696, 0.854, 0.732, 0.30),  # oklch(0.85 0.06 152)
    "joint": (0.143, 0.623, 0.339, 1.0),  # opaque ball around a motor (schematic link styles)
    "limb": (0.962, 0.970, 0.963, 1.0),  # the segment between two joints
    "line": (0.074, 0.092, 0.078, 1.0),  # the ink, oklch(0.20 0.010 152)
    "body": (0.887, 0.900, 0.889, 0.55),  # oklch(0.92 0.005 152)
    "foot": (0.107, 0.116, 0.109, 1.0),  # oklch(0.23 0.005 152)
}


def _vol(p):
    k = p["kind"]
    if k == "box":
        h = p["half"]
        return 8.0 * h[0] * h[1] * h[2]
    if k == "sphere":
        return 4.0 / 3.0 * math.pi * p["r"] ** 3
    if k == "ellipsoid":
        h = p["half"]
        return 4.0 / 3.0 * math.pi * h[0] * h[1] * h[2]
    L = float(np.linalg.norm(np.asarray(p["p1"]) - np.asarray(p["p0"])))
    v = math.pi * p["r"] ** 2 * L
    if k == "capsule":
        v += p.get("caps", 1.0) * 4.0 / 3.0 * math.pi * p["r"] ** 3  # a piece of a chain counts the caps it shows
    return v


def box(pos, half, role, mat=None, tag=""):
    return {
        "kind": "box",
        "pos": np.asarray(pos, float),
        "mat": np.eye(3) if mat is None else np.asarray(mat, float),
        "half": np.asarray(half, float),
        "role": role,
        "rgba": COLORS[role],
        "tag": tag or role,
    }


def sphere(pos, r, role, tag=""):
    return {
        "kind": "sphere",
        "pos": np.asarray(pos, float),
        "r": float(r),
        "role": role,
        "rgba": COLORS[role],
        "tag": tag or role,
    }


def capsule(p0, p1, r, role, tag=""):
    return {
        "kind": "capsule",
        "p0": np.asarray(p0, float),
        "p1": np.asarray(p1, float),
        "r": float(r),
        "role": role,
        "rgba": COLORS[role],
        "tag": tag or role,
    }


def ellipsoid_between(p0, p1, r, role, tag="", overlap=0.0):
    """Spindle from p0 to p1: semi-axis |p1-p0|/2 (+overlap) along the line, ``r`` across it."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L = float(np.linalg.norm(d))
    if L < 1e-6:
        return sphere(p0, r, role, tag)
    ez = d / L
    ref = np.array([1.0, 0, 0]) if abs(ez[0]) < 0.9 else np.array([0, 1.0, 0])
    ex = np.cross(ref, ez)
    ex /= np.linalg.norm(ex)
    ey = np.cross(ez, ex)
    return {
        "kind": "ellipsoid",
        "pos": (p0 + p1) / 2,
        "mat": np.column_stack([ex, ey, ez]),
        "half": np.array([r, r, L / 2 + overlap]),
        "role": role,
        "rgba": COLORS[role],
        "tag": tag or role,
    }


def cylinder(p0, p1, r, role, tag=""):
    return {
        "kind": "cylinder",
        "p0": np.asarray(p0, float),
        "p1": np.asarray(p1, float),
        "r": float(r),
        "role": role,
        "rgba": COLORS[role],
        "tag": tag or role,
    }


# -- motor --------------------------------------------------------------------


def stator_prims(j) -> list:
    """Housing, back bump, cable outlet and zero mark, in the parent link frame."""
    g, m = j.motor.geometry, j.motor
    z, x, y = j.z, j.x, j.y
    R = np.column_stack([x, y, z])
    p = j.p_mount
    mass_s = m.properties["mass"] * (1.0 - m.properties["rotor_mass_frac"])
    v_body = g["d_body"] ** 2 * g["h_body"]
    v_back = g["d_back"] ** 2 * g["h_back"]
    out = []
    c = cylinder(p, p - z * g["h_body"], g["d_body"] / 2, "stator", "stator_body")
    c["mass"] = mass_s * v_body / (v_body + v_back)
    out.append(c)
    if g["h_back"] > 0 and g["d_back"] > 0:
        c = cylinder(p - z * g["h_body"], p - z * (g["h_body"] + g["h_back"]), g["d_back"] / 2, "back", "stator_back")
        c["mass"] = mass_s * v_back / (v_body + v_back)
        out.append(c)
    d = g["d_body"]
    b = box(
        p - z * (0.62 * g["h_body"]) + x * (d / 2 + 0.03 * d),
        (0.05 * d, 0.10 * d, 0.22 * g["h_body"]),
        "outlet",
        R,
        "stator_outlet",
    )
    b["mass"] = 0.0
    out.append(b)
    b = box(
        p - z * (0.10 * g["h_body"]) + x * (d / 2),
        (0.025 * d, 0.03 * d, 0.10 * g["h_body"]),
        "marker",
        R,
        "stator_mark",
    )
    b["mass"] = 0.0
    out.append(b)
    return out


def rotor_prims(j) -> list:
    """Output flange, optional adapter disc and rotation marker, in the child link frame (for a remote motor: in the
    frame of the link that carries it)."""
    g, m = j.motor.geometry, j.motor
    z, x, y = j.z, j.x, j.y
    R = np.column_stack([x, y, z])
    mass_r = m.properties["mass"] * m.properties["rotor_mass_frac"]
    o = j.p_face if j.remote else j.face_in_child  # a remote motor is whole on the link that carries it
    out = []
    c = cylinder(o - z * m.out_offset, o - z * g["h_adapter"], g["d_flange"] / 2, "flange", "flange")
    c["mass"] = mass_r
    out.append(c)
    has_ad = g["h_adapter"] > 0 and g["d_adapter"] > 0
    if has_ad:
        c = cylinder(o - z * g["h_adapter"], o, g["d_adapter"] / 2, "adapter", "adapter")
        c["mass"] = 2700.0 * math.pi * (g["d_adapter"] / 2e3) ** 2 * g["h_adapter"] / 1e3
        out.append(c)
    h_outer = g["h_adapter"] if has_ad else g["h_flange"]
    d_out = m.out_diameter
    b = box(
        o - z * (h_outer / 2) + x * (d_out / 2),
        (0.09 * d_out, 0.06 * d_out, max(h_outer / 2, 1.2)),
        "marker",
        R,
        "rotor_mark",
    )
    b["mass"] = 0.0
    out.append(b)
    return out


# -- links --------------------------------------------------------------------


def _drive_frame(link):
    """Driving motor in this link's frame: (z, flange-face origin, motor centre, envelope radius, output pad)."""
    j = link.driven_by
    if j is None:
        return None
    if j.remote:  # a pin at the link's origin; the motor is on another link
        return j.pivot_z, np.zeros(3), np.zeros(3), j.motor.envelope_radius, j.motor.out_diameter / 2.0
    z = j.z
    face = j.face_in_child
    centre = face - z * (j.motor.total_len / 2.0)
    return z, face, centre, j.motor.envelope_radius, j.motor.out_diameter / 2.0


def _l_plate(a0, nA, padA, b0, nB, padB, t, tag):
    nBp = nB - nA * float(np.dot(nB, nA))
    n = np.linalg.norm(nBp)
    if n < 0.5:
        return None
    nBp = nBp / n
    u = np.cross(nA, nBp)
    d = b0 - a0
    bA, sB, bu = float(np.dot(d, nA)), float(np.dot(d, nBp)), float(np.dot(d, u))
    ulo, uhi = min(-padA, bu - padB), max(padA, bu + padB)
    lo, hi = min(-padA, sB), max(padA, sB + t)
    R = np.column_stack([nA, nBp, u])
    pa = box(
        a0 + nA * (t / 2) + nBp * ((lo + hi) / 2) + u * ((ulo + uhi) / 2),
        (t / 2, (hi - lo) / 2, (uhi - ulo) / 2),
        "plate",
        R,
        f"plate_{tag}_a",
    )
    loA, hiA = min(0.0, bA - padB), max(t, bA + padB)
    pb = box(
        a0 + nBp * (sB + t / 2) + nA * ((loA + hiA) / 2) + u * ((ulo + uhi) / 2),
        ((hiA - loA) / 2, t / 2, (uhi - ulo) / 2),
        "plate",
        R,
        f"plate_{tag}_b",
    )
    return [pa, pb]


def _auto_box(link, margin=6.0):
    """Axis-aligned box around the stators of the motors mounted on this link."""
    pts = []
    for j in link.carried:
        r = j.motor.geometry["d_body"] / 2.0
        for p in (j.p_mount, j.p_back):
            for a in (j.x, j.y):
                pts += [p + a * r, p - a * r]
    pts += [j.p_link for j in link.joints if j.remote]  # joints driven from elsewhere: the pin is inside the box
    if link.com is not None:
        pts.append(link.com)  # and so is the point the link's own mass is centred on
    if link.foot:
        pts.append(link.foot["pos"])
    if not pts:
        return box(np.zeros(3), (30, 30, 30), "body", tag="body")
    pts = np.array(pts)
    lo, hi = pts.min(0) - margin, pts.max(0) + margin
    # keep each mounting face flush with the box where the motor axis is a box axis
    for j in link.carried:
        if j.remote:
            continue
        k = int(np.argmax(np.abs(j.z)))
        if abs(j.z[k]) > 0.99:
            if j.z[k] > 0:
                hi[k] = min(hi[k], j.p_mount[k]) if np.sum(pts[:, k] > j.p_mount[k] + 1e-6) == 0 else hi[k]
            else:
                lo[k] = max(lo[k], j.p_mount[k]) if np.sum(pts[:, k] < j.p_mount[k] - 1e-6) == 0 else lo[k]
    half = np.maximum((hi - lo) / 2, 2.0)
    return box((lo + hi) / 2, half, "body", tag="body")


LINK_STYLES = ("spec", "bone", "bent", "collar", "mannequin", "line", "capsule")
ARC_SEGMENTS = 8  # straight pieces a curved rod is drawn with


def arc_points(p0, p1, bulge, side, n=ARC_SEGMENTS):
    """Points of the circular arc from ``p0`` to ``p1`` that bows towards ``side``.

    ``bulge`` is the height of the arc above the chord divided by half the chord: 0 is the straight line, 1 a half
    circle, and a negative value bows the other way. This is the bulge of a DXF polyline, tan(angle / 4) for the
    angle the arc spans. ``side`` need not be at a right angle to the chord: its part along the chord is dropped.
    Returns ``n + 1`` points, or the two end points if the arc is straight."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    chord = p1 - p0
    c = float(np.linalg.norm(chord))
    b = float(bulge)
    if c < 1e-9 or abs(b) < 1e-9:
        return [p0, p1]
    u = chord / c
    w = np.asarray(side, float)
    w = w - u * float(np.dot(w, u))
    if np.linalg.norm(w) < 1e-9:  # the side is along the chord: any direction across it
        w = np.cross(u, [0.0, 0.0, 1.0] if abs(u[2]) < 0.9 else [1.0, 0.0, 0.0])
    w = w / np.linalg.norm(w) * math.copysign(1.0, b)
    theta = 4.0 * math.atan(abs(b))
    R = c / (2.0 * math.sin(theta / 2.0))
    centre = 0.5 * (p0 + p1) + w * (abs(b) * c / 2.0 - R)
    return [
        centre + R * (w * math.cos((k / n - 0.5) * theta) + u * math.sin((k / n - 0.5) * theta)) for k in range(n + 1)
    ]


def _rod(p0, p1, r, role, tag, sd, axes):
    """The rod of a link between two points: one capsule, or a chain of capsules along an arc if the shape has a
    ``bulge``.

    Without ``bulge_dir`` the arc bows across the chord and across the first of ``axes`` that is not along the rod:
    the axis of the motor that drives the link, then the axis of the motor at the far end. A leg thus bends in the
    plane it swings in. ``bulge_angle`` (degrees) turns that direction about the chord, seen from the first point to
    the second. A mirrored copy of a link bows to the mirrored side.

    Every piece of a rod whose shape has a ``bulge`` carries the same ``path`` entry: the arc as end points, bulge,
    angle and the two directions the angle turns between. The Fusion side draws one swept body from it."""
    if "bulge" not in sd:
        return [capsule(p0, p1, r, role, tag)]
    b = float(sd.get("bulge") or 0.0)
    if abs(b) > 1.0:
        raise ValueError(f"bulge must be between -1 and 1, got {b:g}")
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    chord = p1 - p0
    u = chord / max(float(np.linalg.norm(chord)), 1e-9)
    mirror = float(sd.get("_mirror", 1.0))
    side = sd.get("bulge_dir")
    if side is None:
        for z in [*axes, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]:
            if z is None:
                continue
            side = np.cross(z, u)
            if np.linalg.norm(side) > 0.3:
                break
        side = side * mirror
    side = np.asarray(side, float)
    side = side - u * float(np.dot(side, u))
    if np.linalg.norm(side) < 1e-9:  # the direction is along the chord: any direction across it
        side = np.cross(u, [0.0, 0.0, 1.0] if abs(u[2]) < 0.9 else [1.0, 0.0, 0.0])
    side0 = side / np.linalg.norm(side)
    side1 = np.cross(u, side0)
    angle = float(sd.get("bulge_angle") or 0.0) * mirror
    w = side0 * math.cos(math.radians(angle)) + side1 * math.sin(math.radians(angle))
    pts = arc_points(p0, p1, b, w)
    if len(pts) == 2:
        out = [capsule(p0, p1, r, role, tag)]
    else:
        out = [capsule(a, c, r, role, f"{tag}_{k}") for k, (a, c) in enumerate(zip(pts, pts[1:], strict=False))]
        for k, seg in enumerate(out):  # the round ends inside the chain are no extra volume
            seg["caps"] = 0.5 * ((k == 0) + (k == len(out) - 1))
    path = {"kind": "arc", "tag": tag, "p0": p0, "p1": p1, "bulge": b, "angle": angle, "side0": side0, "side1": side1}
    for seg in out:
        seg["path"] = path
    return out


def _fillet(pts, radius, n=4, radii=None):
    """Polyline with every inner corner replaced by an arc of ``radius`` drawn as ``n`` chords.
    The arc is made smaller where a leg is short: it never uses more than 45 % of one.
    ``radii``, if given, receives the radius used at each inner corner (0 where the corner is kept)."""
    out = [pts[0]]
    radii = [] if radii is None else radii
    for a, c, b in zip(pts, pts[1:], pts[2:], strict=False):
        u, v = a - c, b - c
        lu, lv = float(np.linalg.norm(u)), float(np.linalg.norm(v))
        if lu < 1e-6 or lv < 1e-6:
            radii.append(0.0)
            continue
        u, v = u / lu, v / lv
        ang = math.acos(max(-1.0, min(1.0, float(np.dot(u, v)))))  # angle between the two legs at the corner
        if ang > math.pi - 0.05 or ang < 0.05:
            out.append(c)
            radii.append(0.0)
            continue
        t = min(radius / math.tan(ang / 2), 0.45 * min(lu, lv))  # corner to tangent point
        R = t * math.tan(ang / 2)
        radii.append(R)
        bis = (u + v) / np.linalg.norm(u + v)
        centre = c + bis * (R / math.sin(ang / 2))
        e0, e1 = (c + u * t - centre) / R, (c + v * t - centre) / R
        sweep = math.pi - ang
        for k in range(n + 1):
            f = k / n
            out.append(centre + R * (math.sin((1 - f) * sweep) * e0 + math.sin(f * sweep) * e1) / math.sin(sweep))
    out.append(pts[-1])
    return out


def _bent_path(p0, nA, p1, nB, clear):
    """Corners of a rod that leaves ``p0`` inside the plane with normal ``nA`` (the driving flange face) and reaches
    ``p1`` inside the plane with normal ``nB`` (the mounting face of the motor it carries).

    L: the rod turns once on the line the two planes share, at the point that makes it shortest. This is the centre
       line of an L-shaped plate. Used while it is at most 1.5 times the straight distance (two faces at a right
       angle give at most 1.41; faces at a small angle meet far away).
    Z: where the faces are within 30 degrees of parallel, the rod runs in the first plane and steps over along the
       axis ``clear`` short of ``p1``. A step smaller than a quarter of ``clear`` is left out.
    Otherwise the rod is straight."""
    d = p1 - p0
    w = np.cross(nA, nB)
    s = float(np.linalg.norm(w))
    if s > 0.25:
        w = w / s
        c0 = np.linalg.solve(np.vstack([nA, nB, w]), [np.dot(nA, p0), np.dot(nB, p1), np.dot(w, p0)])
        dA = float(np.linalg.norm(p0 - c0))  # c0 is the foot of p0 on the shared line
        sB = float(np.dot(p1 - c0, w))
        dB = float(np.linalg.norm(p1 - c0 - w * sB))
        if dA + dB > 1e-6:
            c = c0 + w * (sB * dA / (dA + dB))
            if np.linalg.norm(c - p0) + np.linalg.norm(p1 - c) <= 1.5 * np.linalg.norm(d):
                return [p0, c, p1]
    along = float(np.dot(d, nA))
    e = d - nA * along
    L = float(np.linalg.norm(e))
    if s >= 0.5 or L < 1e-6 or abs(along) < 0.25 * clear:
        return [p0, p1]
    e = e / L
    c1 = p0 + e * (L - min(clear, 0.5 * L))
    return [p0, c1, c1 + nA * along, p1]


def _trim_end(pts, origin, axis, radius, half):
    """Cut the polyline where it first enters the disc around ``origin``: closer than ``radius`` to the line along
    ``axis`` and less than ``half`` away from the disc's mid-plane."""

    def inside(p):
        q = p - origin
        h = float(np.dot(q, axis))
        return abs(h) < half and float(np.linalg.norm(q - axis * h)) < radius

    if inside(pts[0]):
        return pts[:1]
    for i in range(1, len(pts)):
        if inside(pts[i]):
            a, b = pts[i - 1], pts[i]
            lo, hi = 0.0, 1.0
            for _ in range(30):
                mid = 0.5 * (lo + hi)
                lo, hi = (lo, mid) if inside(a + (b - a) * mid) else (mid, hi)
            return pts[:i] + [a + (b - a) * hi]
    return pts


PIN_RATIO = 1.7  # radius of the ball on a joint that is driven from elsewhere, in rod radii


def _exit_point(link, j):
    """Where the chain from ``link`` to joint ``j`` leaves ``link``, in the frame of ``link``: the joint point of
    ``j`` if ``link`` is its parent, else the joint point of the joint of ``link`` that leads to ``j``."""
    cur = j
    while cur.parent is not link:
        cur = cur.parent.driven_by
    return cur.p_link


def _remote_parts(link, r, ball_scale) -> list:
    """What is drawn for the remote motors bolted to ``link``: a glass ball around each (if ``ball_scale`` is not
    zero) and a thin rod from the rim of its output flange to the joint it drives, or to where the chain to that
    joint leaves this link. The rod stands for the linkage or belt; it runs beside the link's own rod."""
    out = []
    for j in link.carried:
        if not j.remote:
            continue
        if ball_scale:
            out.append(sphere(j.p_center, j.motor.envelope_radius * ball_scale, "ball", f"ball_{j.name}"))
        end = np.asarray(_exit_point(link, j), float)
        u = end - j.p_face
        n = float(np.linalg.norm(u))
        if n < 1e-6:
            continue
        w = np.cross(j.z, u / n)  # crank direction: across the motor axis and across the rod
        if np.linalg.norm(w) < 0.2:
            w = j.x
        w = w / np.linalg.norm(w) * (0.5 * j.motor.out_diameter + 1.5 * r)
        out.append(capsule(j.p_face + w, end + w, max(1.5, 0.3 * r), "line", f"drive_{j.name}"))
        out.append(capsule(end, end + w, max(1.5, 0.3 * r), "line", f"drive_{j.name}_arm"))
    return out


def _styled(link, drive, style, opts, sd) -> list:
    """Schematic link between its driving motor and the motors (or foot) it carries.

    None of these try to look like real parts and all of them may overlap the motors:
      bone       glass ball around the driving motor, and a round rod from the centre of the face the link is driven
                 by (the output flange) to the centre of the mounting face of every motor it carries, or to the foot.
                 With a ``bulge`` in the shape the rod is an arc (see ``_rod``); the same holds for ``line``.
      bent       thin pad on the driving flange face and on the mounting face of every child motor, and between them
                 a round rod that runs in the flange plane, turns, and arrives in the mounting plane (an L-shaped
                 plate reduced to its centre line; a Z where the two faces are parallel). The rod to a foot is
                 straight, or an arc with a ``bulge``.
      collar     hub disc on the driving flange, a band around every child motor, rods between
      mannequin  ball joint plus a spindle (ellipsoid) per segment, like an artist's lay figure
      line       thin lines between the same points as bone, motors left bare
      capsule    one thick capsule from motor centre to motor centre, wrapping both motors
    """
    z, a0, centre, renv, pad_out = drive
    ra = float(sd.get("r_a", renv * float(opts["ball_scale"])))
    j0 = link.driven_by
    direct = [(i, j) for i, j in enumerate(link.joints) if not j.remote]  # motors that sit on their joint
    pins = [(j.p_link, str(i), j.pivot_z) for i, j in enumerate(link.joints) if j.remote]  # joints driven from afar
    ends = [(j.p_center, j.motor.envelope_radius * float(opts["ball_scale"]), str(i)) for i, j in direct]
    ends += [(p, 0.0, "foot") for p, _tag, _z in pins]
    if link.foot is not None:
        ends.append((np.asarray(link.foot["pos"], float), float(link.foot["r"]), "foot"))
    out = []
    # A link joins the output flange of the motor that drives it to the mounting face of each motor it carries.
    # A motor that was slid along its axis keeps the rod where it was: a stub along the axis reaches the face.
    start, stubs = a0, []
    if not j0.remote and abs(j0.shift) > 1e-6:
        start = a0 - z * j0.shift
        stubs.append((a0, start, "drive"))
    joins = []
    for i, j in direct:
        if abs(j.shift) > 1e-6:
            joins.append((j.p_mount - j.z * j.shift, str(i), j.z))
            stubs.append((joins[-1][0], j.p_mount, str(i)))
        else:
            joins.append((j.p_mount, str(i), j.z))
    joins += pins
    if link.foot is not None:
        joins.append((np.asarray(link.foot["pos"], float), "foot", None))
    if style == "line":
        r = max(3.0, 0.11 * ra)
        out.append(sphere(start, 2.0 * r, "line", "line_node"))
        for p, tag, zb in joins:
            out += _rod(start, p, r, "line", f"line_{tag}", sd, [z, zb])
        out += [capsule(p, q, r, "line", f"line_stub_{tag}") for p, q, tag in stubs]
        return out + _remote_parts(link, r, 0.0)
    if style == "bone":
        r = float(opts["bone_ratio"]) * ra
        if j0.remote:  # the joint is a pin; its motor is drawn on the link that carries it
            out.append(sphere(a0, PIN_RATIO * r, "joint", "pin"))
        else:
            out.append(sphere(centre, ra, "ball", "joint"))
        for p, tag, zb in joins:
            out += _rod(start, p, r, "limb", f"limb_{tag}", sd, [z, zb])
        out += [capsule(p, q, r, "limb", f"limb_stub_{tag}") for p, q, tag in stubs]
        return out + _remote_parts(link, r, float(opts["ball_scale"]))
    if j0.remote:  # the other styles are drawn around the driving motor: here there is a pin and rods
        r = float(opts["bone_ratio"]) * 0.8 * ra
        out.append(sphere(a0, PIN_RATIO * r, "joint", "pin"))
        out += [capsule(a0, p, r, "limb", f"limb_{tag}") for p, tag, _z in joins]
        return out + _remote_parts(link, r, 0.0)
    if style == "bent":
        r = 0.55 * float(opts["bone_ratio"]) * ra
        tp = 0.7 * r  # pads: thin discs on the two faces the link bolts to
        start = a0 + z * r  # the rod lies on the flange face
        out.append(cylinder(a0, a0 + z * tp, max(1.2 * pad_out, 0.55 * renv), "joint", "pad_drive"))
        out += [capsule(start, p, r, "limb", f"limb_pin_{tag}") for p, tag, _z in pins]
        out += _remote_parts(link, r, 0.0)
        for i, j in direct:
            r_pad = j.motor.geometry["d_body"] / 2.0
            out.append(cylinder(j.p_mount, j.p_mount + j.z * (0.8 * tp), r_pad, "joint", f"pad_{i}"))
            end = j.p_mount + j.z * r
            corners, radii = _bent_path(start, z, end, j.z, r_pad + 2.0 * r), []
            path = _fillet(corners, 2.5 * r, radii=radii)
            path = _trim_end(path, end, j.z, r_pad - 0.3 * r, 1.2 * r)  # stop where the rod meets the pad
            # the same rod as corners and corner radii, for the Fusion side: one swept body in place of the pieces
            whole = {"kind": "poly", "tag": f"limb_{i}", "points": corners, "radii": radii}
            for k, (a, b) in enumerate(zip(path, path[1:], strict=False)):
                out.append(capsule(a, b, r, "limb", f"limb_{i}_{k}"))
                out[-1]["path"] = whole
        if link.foot is not None:
            out += _rod(start, np.asarray(link.foot["pos"], float), r, "limb", "limb_foot", sd, [z])
        return out
    if style == "collar":
        th = 0.2 * renv
        hub = a0 + z * (th / 2.0)
        r_rod = float(opts["bone_ratio"]) * 0.8 * ra
        out.append(cylinder(a0, a0 + z * th, max(1.2 * pad_out, 0.55 * renv), "joint", "hub"))
        out += [capsule(hub, p, r_rod, "limb", f"limb_pin_{tag}") for p, tag, _z in pins]
        out += _remote_parts(link, r_rod, 0.0)
        for i, j in direct:
            g = j.motor.geometry
            c0, c1 = j.p_mount - j.z * (0.22 * g["h_body"]), j.p_mount - j.z * (0.78 * g["h_body"])
            out.append(cylinder(c0, c1, g["d_body"] / 2.0 * 1.12, "joint", f"collar_{i}"))
            out.append(capsule(hub, 0.5 * (c0 + c1), r_rod, "limb", f"limb_{i}"))
        if link.foot is not None:
            out.append(capsule(hub, np.asarray(link.foot["pos"], float), r_rod, "limb", "limb_foot"))
        return out
    if style == "capsule":
        for p, rb, tag in ends:
            if tag == "foot":  # drumstick: ball at the motor, thinner capsule to the foot
                out.append(sphere(centre, ra, "limb", "limb_ball"))
                out.append(capsule(centre, p, max(rb * 1.05, 0.5 * ra), "limb", "limb_foot"))
            else:
                out.append(capsule(centre, p, 0.5 * (ra + rb), "limb", f"limb_{tag}"))
        if not ends:
            out.append(sphere(centre, ra, "limb", "limb_ball"))
        return out
    # mannequin
    out.append(sphere(centre, 0.8 * ra, "joint", "joint"))
    for p, _rb, tag in ends:
        L = float(np.linalg.norm(p - centre))
        r = min(0.7 * ra, max(0.45 * ra, 0.17 * L))
        out.append(ellipsoid_between(centre, p, r, "limb", f"limb_{tag}", overlap=0.0 if tag == "foot" else 0.15 * ra))
    return out


def resolve_link_shapes(link, opts) -> list:
    t = float(opts["plate_thickness"])
    d_rod = float(opts["rod_diameter"])
    scale = float(opts["ball_scale"])
    style = str(opts.get("link_style", "spec"))
    if style not in LINK_STYLES:
        raise ValueError(f"link_style must be one of {', '.join(LINK_STYLES)}")
    drive = _drive_frame(link)
    prims = []
    needs = {"box": ("size",), "capsule": ("p0", "p1"), "cylinder": ("p0", "p1")}
    for sd in link.shape_defs:
        kind = sd.get("type", "auto")
        missing = [k for k in needs.get(kind, ()) if k not in sd]
        if missing:
            raise ValueError(f"link '{link.name}': a {kind} shape needs {' and '.join(missing)}")
        if style != "spec" and drive is not None and kind in ("auto", "ball_rod", "l_plate"):
            prims += _styled(link, drive, style, opts, sd)
            continue
        if kind == "none":
            continue
        if kind == "box":
            b = box(sd.get("pos", np.zeros(3)), np.asarray(sd["size"], float) / 2.0, "body", tag="body")
            prims.append(b)
            continue
        if kind == "sphere":
            prims.append(sphere(sd.get("pos", np.zeros(3)), sd.get("r", 20.0), "ball", "ball"))
            continue
        if kind in ("capsule", "cylinder"):
            f = capsule if kind == "capsule" else cylinder
            prims.append(f(sd["p0"], sd["p1"], sd.get("r", d_rod / 2), "rod", "rod"))
            continue
        if kind not in ("auto", "ball_rod", "l_plate"):
            raise ValueError(f"link '{link.name}': unknown shape type '{kind}'")
        if drive is None:
            if kind == "auto":
                prims.append(_auto_box(link))
                continue
            # a root link drawn as balls and rods: hub at the centroid of its motors
            # (or where the link says its own mass is centred: a trunk whose mass sits above its hips reaches there)
            cs = [j.p_center for j in link.carried] + [j.p_link for j in link.joints if j.remote] or [np.zeros(3)]
            hub = np.mean(cs, axis=0) if link.com is None else link.com
            for i, j in enumerate(link.carried):
                prims.append(sphere(j.p_center, sd.get("r_b", j.motor.envelope_radius * scale), "ball", f"ball_{i}"))
                prims.append(capsule(hub, j.p_center, sd.get("d_rod", d_rod) / 2, "rod", f"rod_{i}"))
            for i, j in enumerate(link.joints):
                if j.remote:
                    prims.append(capsule(hub, j.p_link, sd.get("d_rod", d_rod) / 2, "rod", f"rod_pin_{i}"))
            continue
        z, a0, centre, renv, pad_out = drive
        tt = float(sd.get("thickness", t))
        rr = float(sd.get("d_rod", d_rod)) / 2.0
        show_ball = sd.get("ball", True) not in (False, 0, "false")
        used_ball = False
        j0 = link.driven_by
        motor_c = centre
        if not j0.remote and abs(j0.shift) > 1e-6:
            # the motor was slid along its axis: the rods start where its centre would be, a stub reaches the motor
            prims.append(capsule(centre, centre - z * j0.shift, rr, "rod", "rod_stub"))
            centre = centre - z * j0.shift
        for j in link.carried:  # a remote motor hangs on a rod of its own, which is drawn and weighs nothing
            if j.remote:
                prims.append(capsule(centre, j.p_center, rr, "rod", f"rod_{j.name}"))
                prims[-1]["mass"] = 0.0
        for i, j in enumerate(link.joints):
            if j.remote:  # a pin: the rod ends on the joint point
                used_ball = True
                prims += _rod(centre, j.p_link, rr, "rod", f"rod_{i}", sd, [z, j.pivot_z])
                continue
            want_l = kind == "l_plate" or (kind == "auto" and abs(float(np.dot(j.z, z))) < 0.3)
            pl = None
            if want_l:
                pl = _l_plate(
                    a0,
                    z,
                    pad_out + float(sd.get("margin", 4.0)),
                    j.p_mount,
                    j.z,
                    j.motor.geometry["d_body"] / 2.0,
                    tt,
                    str(i),
                )
            if pl is not None:
                prims += pl
            else:
                used_ball = True
                if show_ball:
                    prims.append(
                        sphere(j.p_center, sd.get("r_b", j.motor.envelope_radius * scale), "ball", f"ball_{i}")
                    )
                end = j.p_center - j.z * j.shift
                prims += _rod(centre, end, rr, "rod", f"rod_{i}", sd, [z, j.z])
                if abs(j.shift) > 1e-6:
                    prims.append(capsule(end, j.p_center, rr, "rod", f"rod_{i}_stub"))
        if link.foot is not None:
            if kind == "ball_rod":
                used_ball = True
                prims += _rod(centre, link.foot["pos"], rr, "rod", "rod_foot", sd, [z])
            else:
                start = a0 + z * rr
                prims += _rod(start, link.foot["pos"], rr, "rod", "rod_foot", sd, [z])
        if (used_ball or (not link.joints and link.foot is None)) and show_ball and kind != "l_plate" and not j0.remote:
            prims.append(sphere(motor_c, sd.get("r_a", renv * scale), "ball", "ball_drive"))
    return prims


def _assign_mass(link, opts, prims):
    rho = float(opts["link_density"])
    shell = float(opts["shell_thickness"])
    for p in prims:
        if "mass" in p:
            continue
        v = _vol(p) * 1e-9
        if p["role"] == "ball":
            p["mass"] = 4.0 * math.pi * (p["r"] / 1e3) ** 2 * (shell / 1e3) * rho
        elif p["role"] == "body":
            p["mass"] = float(opts["body_density"]) * v
        else:
            p["mass"] = rho * v
    if link.mass is not None and prims:
        s = sum(p["mass"] for p in prims)
        for p in prims:
            p["mass"] = link.mass * (p["mass"] / s if s > 0 else 1.0 / len(prims))


def mass_centre(prims):
    """Total mass (kg) and centre of mass (mm) of a list of primitives."""
    tot, c = 0.0, np.zeros(3)
    for p in prims:
        w = float(p.get("mass", 0.0))
        q = p["pos"] if "pos" in p else 0.5 * (np.asarray(p["p0"], float) + np.asarray(p["p1"], float))
        tot, c = tot + w, c + w * np.asarray(q, float)
    return tot, (c / tot if tot > 0 else c)


def recentred(prims, com):
    """Copies of the primitives, moved as one piece so that their centre of mass is ``com``."""
    tot, c = mass_centre(prims)
    if tot <= 0:
        return prims
    v = np.asarray(com, float) - c
    out = []
    for p in prims:
        q = dict(p)
        for k in ("pos", "p0", "p1"):
            if k in q:
                q[k] = np.asarray(q[k], float) + v
        out.append(q)
    return out


def resolve_shapes(robot):
    """``link.mass_prims`` are the shapes the spec asks for and carry the mass. ``link.prims`` are what is drawn:
    the same list, or one of the schematic link styles, which changes the look and nothing else."""
    style = str(robot.options.get("link_style", "spec"))
    spec_opts = {**robot.options, "link_style": "spec"}
    for link in robot.links():
        link.mass_prims = resolve_link_shapes(link, spec_opts)
        _assign_mass(link, robot.options, link.mass_prims)
        if style == "spec":
            link.prims = link.mass_prims
        else:
            link.prims = resolve_link_shapes(link, robot.options)
            for p in link.prims:
                p["mass"] = 0.0
