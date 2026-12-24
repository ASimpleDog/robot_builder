"""Compiled MuJoCo model -> JSON the web viewer draws.

The viewer rebuilds the body tree as nested transforms and turns hinge joints
itself, so moving a joint slider needs no round trip to the server.
"""

from __future__ import annotations

import mujoco
import numpy as np

from .mjcf import Build
from .texts import zh_texts

_TYPES = {
    int(mujoco.mjtGeom.mjGEOM_PLANE): "plane",
    int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere",
    int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
    int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder",
    int(mujoco.mjtGeom.mjGEOM_BOX): "box",
    int(mujoco.mjtGeom.mjGEOM_MESH): "mesh",
    int(mujoco.mjtGeom.mjGEOM_ELLIPSOID): "ellipsoid",
    int(mujoco.mjtGeom.mjGEOM_HFIELD): "hfield",
}


def _r(a, n=6):
    return [round(float(x), n) for x in np.asarray(a).ravel()]


def scene_from_build(b: Build) -> dict:
    m, robot = b.model, b.robot
    base_id = m.body(robot.base.name).id
    ids = [i for i in range(1, m.nbody) if i == base_id or _under(m, i, base_id)]
    index = {bid: k for k, bid in enumerate(ids)}
    bodies = []
    for bid in ids:
        par = int(m.body_parentid[bid])
        bodies.append(
            {
                "name": m.body(bid).name,
                "parent": index.get(par, -1),
                "pos": _r(m.body_pos[bid]) if bid != base_id else [0, 0, 0],
                "quat": _r(m.body_quat[bid]) if bid != base_id else [1, 0, 0, 0],
                "mass": round(float(m.body_mass[bid]), 5),
            }
        )
    jinfo = {j.name: j for j in robot.joints()}
    joints = []
    for jid in range(m.njnt):
        if m.jnt_type[jid] != mujoco.mjtJoint.mjJNT_HINGE:
            continue
        name = m.joint(jid).name
        j = jinfo.get(name)
        lim = bool(m.jnt_limited[jid])
        joints.append(
            {
                "name": name,
                "body": index[int(m.jnt_bodyid[jid])],
                "axis": _r(m.jnt_axis[jid]),
                "pos": _r(m.jnt_pos[jid]),
                "range": _r(m.jnt_range[jid], 5) if lim else None,
                "init": round(float(np.radians(j.init)), 6) if j else 0.0,
                "motor": j.motor.name if j else "",
                "semantic": j.semantic if j else "",
                "frame": _frame(j, index, m) if j else None,
                "armature": round(float(m.dof_armature[m.jnt_dofadr[jid]]), 6),
            }
        )
    locked = [
        {"name": j.name, "angle": j.locked, "motor": j.motor.name, "frame": _frame(j, index, m)}
        for j in robot.joints()
        if j.locked is not None
    ]
    geoms = []
    for g in range(m.ngeom):
        bid = int(m.geom_bodyid[g])
        if bid not in index:
            continue
        name = m.geom(g).name
        t = _TYPES.get(int(m.geom_type[g]), "box")
        if t == "mesh":
            continue  # appearance meshes are sent separately
        geoms.append(
            {
                "name": name,
                "body": index[bid],
                "type": t,
                "size": _r(m.geom_size[g]),
                "pos": _r(m.geom_pos[g]),
                "quat": _r(m.geom_quat[g]),
                "rgba": _r(m.geom_rgba[g], 3),
                "group": int(m.geom_group[g]),
                "role": b.roles.get(name, ""),
                "owner": b.owners.get(name, ""),
                # 0: a picture only; 1: collides with everything; 2: touches the floor and the terrain (see mjcf)
                "contact": int(m.geom_contype[g]) | int(m.geom_conaffinity[g]),
            }
        )
    sites = []
    for s in range(m.nsite):
        bid = int(m.site_bodyid[s])
        if bid not in index:
            continue
        name = m.site(s).name
        kind = next((k for k in ("mount", "out", "back") if name.endswith("_" + k)), None)
        if kind is None:
            kind = "foot" if name.endswith("_foot_site") else ("imu" if name == "imu" else "other")
        sites.append(
            {
                "name": name,
                "body": index[bid],
                "pos": _r(m.site_pos[s]),
                "kind": kind,
                "size": round(float(m.site_size[s, 0]), 5),
            }
        )
    cams = []
    for c in range(m.ncam):
        bid = int(m.cam_bodyid[c])
        if bid not in index:
            continue
        cams.append(
            {
                "name": m.camera(c).name,
                "body": index[bid],
                "pos": _r(m.cam_pos[c]),
                "quat": _r(m.cam_quat[c]),
                "fovy": round(float(m.cam_fovy[c]), 3),
                "resolution": [int(x) for x in m.cam_resolution[c]],
            }
        )
    info = dict(b.info)
    info["motor_mass"] = round(sum(j.motor.properties["mass"] for j in robot.joints()), 4)
    info["n_motors"] = len(robot.joints())
    return {
        "name": robot.name,
        "label": robot.label,
        "description": robot.description,
        "info": info,
        "bodies": bodies,
        "joints": joints,
        "locked": locked,
        "geoms": geoms,
        "sites": sites,
        "cameras": cams,
        "params": [p.to_dict() for p in robot.params],
        "motors": {k: v.to_dict() for k, v in robot.motors.items()},
        "presets": [{"name": k, "label": (v or {}).get("label", k)} for k, v in robot.presets.items()],
        "meta": robot.meta,
        "zh": zh_texts(robot),
        "options": {
            k: robot.options[k] for k in ("plate_thickness", "rod_diameter", "ball_scale", "mirror_axes", "link_style")
        },
    }


def _frame(j, index, m):
    """Motor frame (origin P_mount, x to the cable outlet, z along the axis) in the parent body."""
    return {"body": index[m.body(j.parent.name).id], "pos": _r(j.p_mount * 1e-3), "x": _r(j.x), "z": _r(j.z)}


def _under(m, bid, root):
    while bid != 0:
        bid = int(m.body_parentid[bid])
        if bid == root:
            return True
    return False
