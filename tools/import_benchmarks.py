"""Write the benchmark robot files and their skin packs again from the vendor models.

The vendor files are not part of this repository. Clone these repositories into one folder:

    https://github.com/google-deepmind/mujoco_menagerie
    https://github.com/unitreerobotics/unitree_mujoco
    https://github.com/limxdynamics/robot-description
    https://github.com/Improbable-AI/rapid-locomotion-rl

Then run:  python tools/import_benchmarks.py <that folder> [-v] [--no-skin] [name ...]

With -v every link is listed with its mass, how far its centre of mass is from the source's, and where its motor sits.
--no-skin leaves the skin packs as they are. The files go to the robot library, or to $BONES_HOME if that is set.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from robot_bones.importer import import_model  # noqa: E402

MEN = "mujoco_menagerie"
BSD = "BSD-3-Clause"
ANYMAL_STAND = {"F_HFE": 23, "F_KFE": -46, "H_HFE": -23, "H_KFE": 46}  # the usual X stance, degrees
# Five sources state the damping of their joints, and those robots keep it (damping="source").
# The other four have none on the joints, and their joints take the damping of the motors.
# Spot has servo_gain=3. It stands on about 40 % of its peak torques, the other quadrupeds on about 20 %. With
# the gains that the peak torques give, it sinks 12 cm at the home pose and its rear knee motors touch the ground.
ROBOTS = [
    dict(
        name="go2",
        damping="source",
        xml=f"{MEN}/unitree_go2/go2.xml",
        label="Unitree Go2",
        order=20,
        source="MuJoCo Menagerie unitree_go2",
        license=BSD,
        description=(
            "Unitree Go2, the small quadruped. Each leg has 3 joints. On the robot the knee motor sits at the top "
            "of the thigh and drives the shank through a rod; in this model a RobStride 10P sits on the knee."
        ),
        zh=dict(
            description="Unitree 小狗。每条腿 3 个关节。实机的膝电机在大腿上端，经连杆驱动小腿；"
            "这个模型里膝关节上是一台 RobStride 10P。"
        ),
        # the motor of the library nearest to the knee's 45.4 N*m; with it every link keeps its centre of mass
        motors={"calf": "rs10p"},
    ),
    dict(
        name="b2",
        damping="source",
        xml="unitree_mujoco/unitree_robots/b2/b2.xml",
        label="Unitree B2",
        order=21,
        init={"thigh": 38.4, "calf": -74.5},
        source="unitreerobotics/unitree_mujoco b2",
        license=BSD,
        description="Unitree B2, the large industrial quadruped.",
        zh=dict(description="Unitree 大狗（工业级）。"),
    ),
    dict(
        name="anymal_b",
        damping="source",
        xml=f"{MEN}/anybotics_anymal_b/anymal_b.xml",
        label="ANYmal B",
        order=22,
        init=ANYMAL_STAND,
        source="MuJoCo Menagerie anybotics_anymal_b",
        license=BSD,
        description="ANYbotics ANYmal B with 12 ANYdrive series elastic actuators.",
        zh=dict(description="ANYbotics ANYmal B，12 台 ANYdrive 串联弹性驱动器。"),
    ),
    dict(
        name="anymal_c",
        damping="source",
        xml=f"{MEN}/anybotics_anymal_c/anymal_c.xml",
        label="ANYmal C",
        order=23,
        init=ANYMAL_STAND,
        source="MuJoCo Menagerie anybotics_anymal_c",
        license=BSD,
        description="ANYbotics ANYmal C.",
        zh=dict(description="ANYbotics ANYmal C。"),
    ),
    dict(
        name="mini_cheetah",
        xml="rapid-locomotion-rl/resources/robots/mini_cheetah/urdf/mini_cheetah.urdf",
        label="MIT Mini Cheetah",
        order=24,
        floating=True,
        init={"thigh": -46, "calf": 92},
        source="Improbable-AI/rapid-locomotion-rl mini_cheetah.urdf",
        license="MIT",
        description=(
            "MIT Mini Cheetah. "
            "The source file is a URDF, and the torque limits are its effort values (hip 18, knee 26 N·m)."
        ),
        zh=dict(description="MIT Mini Cheetah。原文件是 URDF，扭矩上限取其中的 effort（髋 18、膝 26 N·m）。"),
    ),
    dict(
        name="spot",
        xml=f"{MEN}/boston_dynamics_spot/spot.xml",
        label="Boston Dynamics Spot",
        order=25,
        tau={"_h[xy]$": 45.0, "_kn$": 115.0},
        servo_gain=3.0,
        source="MuJoCo Menagerie boston_dynamics_spot",
        license=BSD,
        description=(
            "Boston Dynamics Spot. The source model has no torque limits. "
            "Hip 45 and knee 115 N·m are from the URDF of the Spot SDK."
        ),
        zh=dict(description="波士顿动力 Spot。原模型不带扭矩上限，髋 45、膝 115 N·m 取自 Spot SDK 的 URDF。"),
    ),
    dict(
        name="tron1",
        damping="source",
        xml="robot-description/pointfoot/PF_TRON1A/xml/robot.xml",
        label="LimX TRON 1 (point foot)",
        order=30,
        source="limxdynamics/robot-description PF_TRON1A",
        license="Apache-2.0",
        description="LimX Dynamics TRON 1, a biped with point feet and 3 joints per leg.",
        zh=dict(label="LimX TRON 1（点足）", description="逐际动力 TRON 1 点足双足，每条腿 3 个关节。"),
    ),
    dict(
        name="g1",
        xml=f"{MEN}/unitree_g1/g1.xml",
        label="Unitree G1",
        order=40,
        source="MuJoCo Menagerie unitree_g1",
        license=BSD,
        description="Unitree G1 humanoid with 29 joints.",
        zh=dict(description="Unitree G1 人形，29 个关节。"),
    ),
    dict(
        name="ur5e",
        xml=f"{MEN}/universal_robots_ur5e/ur5e.xml",
        label="UR5e arm",
        order=45,
        source="MuJoCo Menagerie universal_robots_ur5e",
        license=BSD,
        description="Universal Robots UR5e, a 6-axis arm on a fixed base.",
        zh=dict(label="UR5e 机械臂", description="Universal Robots UR5e，6 轴单臂，固定基座。"),
        slide="link",
    ),
]


def main():
    root, rest = Path(sys.argv[1]), sys.argv[2:]
    extra = {}
    if "--no-skin" in rest:
        extra["skin"] = False
    verbose = "-v" in rest
    only = set(rest) - {"-v", "--no-skin"}
    for r in ROBOTS:
        r = dict(r)
        if only and r["name"] not in only:
            continue
        xml = root / r.pop("xml")
        if not xml.exists():
            print(f"skip {r['name']}: {xml} not found")
            continue
        name = r.pop("name")
        print(f"import {name}")
        import_model(xml, name, verbose=verbose, **r, **extra)


if __name__ == "__main__":
    main()
