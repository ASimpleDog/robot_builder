"""Make a batch of variants of one robot and test each one.

    python examples/batch_of_designs.py [robot] [count] [output folder]

The script draws `count` variants of the robot (every length within 20 % of its value), builds each MuJoCo model,
lets it stand for two seconds and writes everything a learning pipeline needs: one MJCF and one URDF per variant,
`params.csv` with the parameters and the result of the standing test, and `isaaclab_assets.py`.
"""

import sys
from pathlib import Path

import mujoco

from robot_bones import Design, write_designs


def main(robot: str = "go2", count: str = "8", folder: str = "build/batch") -> None:
    base = Design.load(robot)
    designs = [base.named("nominal")] + base.sample(int(count), spread=0.2, seed=0)

    # Each design gives a mujoco.MjModel. Step it yourself, or hand the files below to your training code.
    for design in designs[:3]:
        model = design.model()
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, 0)  # keyframe 0 is the home pose
        for _ in range(250):
            mujoco.mj_step(model, data)
        print(f"{design.label:14s} {design.info['mass']:6.2f} kg, base at {data.qpos[2]:.3f} m after 0.5 s")

    result = write_designs(designs, Path(folder))
    print(f"wrote {result['count']} designs to {folder}; varied parameters: {', '.join(result['parameters'])}")
    for failure in result["failed"]:
        print("could not build", failure["label"], failure["error"])


if __name__ == "__main__":
    main(*sys.argv[1:4])
