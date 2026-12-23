"""Compare the joint axes of two URDFs of the same quadruped at the zero pose.

    python tools/compare_urdf_axes.py theirs.urdf build/asimpledog.urdf

Prints, per joint, where the axis sits (relative to the centre of the four hip pitch joints), which way it
points and its limits, and how far apart the two axis lines are. No meshes are read, so a URDF whose mesh
files are missing still works. The first file uses the names of ASimpleDog_RL's asimpledog_v0.1.urdf
(lf_hip_flexion ...), the second the names robot_bones writes (FL_hfe ...).
"""

import math
import sys
import xml.etree.ElementTree as ET

import numpy as np


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def load(path):
    root = ET.parse(path).getroot()
    J = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz") if o is not None and o.get("xyz") else "0 0 0").split()])
        R = rpy(*[float(v) for v in (o.get("rpy") if o is not None and o.get("rpy") else "0 0 0").split()])
        ax = j.find("axis")
        a = np.array([float(v) for v in ax.get("xyz").split()]) if ax is not None else np.array([1.0, 0, 0])
        lim = j.find("limit")
        J[j.get("name")] = dict(
            parent=j.find("parent").get("link"),
            child=j.find("child").get("link"),
            xyz=xyz,
            R=R,
            axis=a,
            type=j.get("type"),
            lim=(float(lim.get("lower", "nan")), float(lim.get("upper", "nan"))) if lim is not None else None,
        )
    by_child = {v["child"]: k for k, v in J.items()}

    def world(link):
        if link not in by_child:
            return np.zeros(3), np.eye(3)
        j = J[by_child[link]]
        p, R = world(j["parent"])
        return p + R @ j["xyz"], R @ j["R"]

    out = {}
    for k, j in J.items():
        if j["type"] == "fixed":
            continue
        p, R = world(j["child"])
        out[k] = (p, R @ (j["axis"] / np.linalg.norm(j["axis"])), j["lim"])
    masses = {
        link.get("name"): float(link.find("inertial/mass").get("value"))
        for link in root.findall("link")
        if link.find("inertial/mass") is not None
    }
    return out, masses


a, ma = load(sys.argv[1])
b, mb = load(sys.argv[2])
leg = {"lf": "FL", "rf": "FR", "lr": "RL", "rr": "RR"}
jn = {"hip_flexion": "hfe", "hip_abduction": "haa", "hip_rotation": "hr", "knee_flexion": "kfe"}
ca = np.mean([a[f"{theirs}_hip_flexion"][0] for theirs in leg], axis=0)
cb = np.mean([b[f"{L}_hfe"][0] for L in leg.values()], axis=0)
print(
    f"masses: theirs {sum(ma.values()):.2f} kg ({len(ma)} links), generated {sum(mb.values()):.2f} kg ({len(mb)} links)"
)
print(
    "joint                 anchor theirs (mm, rel. hip centre)   generated                 d(mm)  "
    "axis theirs        generated          limits theirs (deg)   generated"
)
for theirs, L in leg.items():
    for k, K in jn.items():
        pa, xa, la = a[f"{theirs}_{k}"]
        pb, xb, lb = b[f"{L}_{K}"]
        ra, rb = (pa - ca) * 1000, (pb - cb) * 1000
        # distance between the two axis lines' anchors, measured across the axis (a point may slide along its axis)
        d = (ra - rb) - np.dot(ra - rb, xb) * xb

        def f(v):
            return "[{:7.1f} {:7.1f} {:7.1f}]".format(*tuple(v))

        def g(v):
            return "[{:4.1f} {:4.1f} {:4.1f}]".format(*tuple(v))

        def deg(t):
            return "[{:6.1f} {:6.1f}]".format(*tuple(math.degrees(x) for x in t)) if t else "-"

        print(f"{theirs}_{k:14s} {f(ra)}   {f(rb)}  {np.linalg.norm(d):6.1f}  {g(xa)}  {g(xb)}  {deg(la)}  {deg(lb)}")
