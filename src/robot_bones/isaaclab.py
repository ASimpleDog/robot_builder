"""Isaac Lab articulation configs for robots written by robot_bones.

    python -m robot_bones urdf asimpledog --isaaclab          # build/asimpledog.urdf + build/asimpledog_isaaclab.py
    python -m robot_bones dataset asimpledog -n 64            # build/dataset/asimpledog/isaaclab_assets.py

The output is a Python module that sits next to the URDF files and builds one ``ArticulationCfg`` per file,
laid out like the robot modules of an Isaac Lab project: a ``UrdfFileCfg`` spawn, ``DCMotorCfg`` actuators and
the standing pose as the initial state. robot_bones writes the module as text and never imports Isaac Lab, so
the module has not been run in Isaac Sim here. The tests check that it is valid Python and that every keyword
it passes is a field of the Isaac Lab 2.3 config classes.
"""

from __future__ import annotations

from pprint import pformat

import mujoco

from . import __version__
from .mjcf import Build
from .urdf import actuator_table

_B, _S = mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_SITE


def _r(x, n: int = 6):
    return None if x is None else round(float(x), n)


def describe(b: Build, stem: str, params: dict | None = None) -> dict:
    """What the config module needs to know about one built robot whose URDF is ``<stem>.urdf``."""
    m = b.model

    def name(t, i):
        return mujoco.mj_id2name(m, t, i)

    root = next(i for i in range(1, m.nbody) if m.body_parentid[i] == 0)
    feet = []
    for s in range(m.nsite):
        if (name(_S, s) or "").endswith("_foot_site") and name(_B, m.site_bodyid[s]) not in feet:
            feet.append(name(_B, m.site_bodyid[s]))
    fixed = not any(m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE for j in range(m.njnt))
    return {
        "name": stem,
        "urdf": f"{stem}.urdf",
        "base": name(_B, root),
        "fixed": fixed,
        "bodies": [name(_B, i) for i in range(1, m.nbody) if m.body_mass[i] > 0],
        "feet": feet,
        "table": actuator_table(b),
        "params": {k: _r(v, 4) for k, v in (params or {}).items()},
    }


def _groups(joints: dict) -> dict:
    """Joints that share a motor model and the same servo values become one actuator group."""
    keys = ("effort_limit", "velocity_limit", "stiffness", "damping", "armature", "friction")
    seen, out = {}, {}
    for jn, j in joints.items():
        sig = (j["motor"] or "motor", *(_r(j[k]) for k in keys))
        if sig not in seen:
            label = sig[0] if sig[0] not in out else f"{sig[0]}_{sum(1 for s in seen if s[0] == sig[0]) + 1}"
            seen[sig] = label
            out[label] = {
                "joints": [],
                **{("friction_loss" if k == "friction" else k): v for k, v in zip(keys, sig[1:], strict=False)},
            }
        out[seen[sig]]["joints"].append(jn)
    return out


def module_text(entries: list, robot: str) -> str:
    """Source of the config module for ``entries`` (see ``describe``), all of the same robot."""
    if not entries:
        raise ValueError("no robot to write a config for")
    first = entries[0]
    joints = first["table"]["joints"]
    for e in entries[1:]:
        if list(e["table"]["joints"]) != list(joints) or e["bodies"] != first["bodies"] or e["fixed"] != first["fixed"]:
            raise ValueError(
                f"'{e['name']}' does not have the joints and links of '{first['name']}'; "
                "one module covers one structure"
            )
    stand = {jn: _r(j["init"]) for jn, j in joints.items()}
    variants = []
    for e in entries:
        v = {
            "name": e["name"],
            "urdf": e["urdf"],
            "base_height": _r(e["table"]["base_height"], 5),
            "mass": _r(e["table"]["mass"], 4),
        }
        pose = {jn: _r(j["init"]) for jn, j in e["table"]["joints"].items()}
        if pose != stand:
            v["joint_pos"] = pose
        if e["params"]:
            v["params"] = e["params"]
        variants.append(v)

    def lit(x, indent=0):
        return pformat(x, width=112, sort_dicts=False, compact=True).replace("\n", "\n" + " " * indent)

    return f'''"""Isaac Lab articulation configs for {robot}, written by robot_bones {__version__}.

Generated file. robot_bones does not import Isaac Lab and this module has not been run in Isaac Sim by the
generator. The keywords follow Isaac Lab 2.3 (UrdfFileCfg, ArticulationCfg, DCMotorCfg). Lengths in m, angles
in rad. Gains, limits and armature are the ones of the position servos in the MJCF of the same robot;
effort_limit and saturation_effort are both the motor's peak torque. MuJoCo's joint friction loss (N m) is
listed as friction_loss and is not passed on, because Isaac Lab's joint friction is a different quantity.

    from {{this module}} import articulation_cfg, JOINT_NAMES, FOOT_BODY_NAMES
    robot = articulation_cfg(0).replace(prim_path="{{ENV_REGEX_NS}}/Robot")
"""
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets.articulation import ArticulationCfg

ASSET_DIR = Path(__file__).resolve().parent
ROBOT_NAME = {robot!r}
BASE_BODY_NAME = {first["base"]!r}
FIXED_BASE = {first["fixed"]!r}
BODY_NAMES = {lit(first["bodies"])}
JOINT_NAMES = {lit(list(joints))}
FOOT_BODY_NAMES = {lit(first["feet"])}
NO_FOOT_BODY_NAMES = [name for name in BODY_NAMES if name not in FOOT_BODY_NAMES]

# joint angles of the standing pose
STANDING_JOINT_POS = {lit(stand)}

# one actuator group per motor model
ACTUATORS = {lit(_groups(joints))}

# one entry per URDF in this folder; base_height is the base origin above the ground in the standing pose
VARIANTS = {lit(variants)}


def articulation_cfg(variant=0, usd_dir=None, clearance=0.02) -> ArticulationCfg:
    """Config of one variant, by index or by name. A floating robot is dropped from ``clearance`` above the ground."""
    v = VARIANTS[variant] if isinstance(variant, int) else next(x for x in VARIANTS if x["name"] == variant)
    return ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            asset_path=str(ASSET_DIR / v["urdf"]),
            usd_dir=usd_dir or str(ASSET_DIR / "usd" / v["name"]),
            usd_file_name=v["name"] + ".usda",
            fix_base=FIXED_BASE,
            root_link_name=BASE_BODY_NAME,
            merge_fixed_joints=True,          # the massless foot and IMU frames fold into their parent links
            collider_type="convex_hull",
            self_collision=False,             # motors and rods of one robot pass through each other, as in the MJCF
            activate_contact_sensors=True,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=0,
                fix_root_link=FIXED_BASE,
            ),
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=None, damping=None)
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, v["base_height"] + (0.0 if FIXED_BASE else clearance)),
            rot=(1.0, 0.0, 0.0, 0.0),
            joint_pos=dict(v.get("joint_pos", STANDING_JOINT_POS)),
            joint_vel={{".*": 0.0}},
        ),
        soft_joint_pos_limit_factor=0.9,
        actuators={{
            name: DCMotorCfg(
                joint_names_expr=list(a["joints"]),
                effort_limit=a["effort_limit"],
                saturation_effort=a["effort_limit"],
                velocity_limit=a["velocity_limit"],
                stiffness=a["stiffness"],
                damping=a["damping"],
                armature=a["armature"],
            )
            for name, a in ACTUATORS.items()
        }},
    )
'''
