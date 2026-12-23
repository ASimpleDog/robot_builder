"""Write a robot in Python, check it and export it.

    python examples/make_a_robot.py [output folder]

The robot is a body on two legs with two motors each. The script prints its size, mass and key points, and writes
the MuJoCo model, the URDF and the Fusion script folders.
"""

import sys
from pathlib import Path

from robot_bones import RobotSpec


def two_legs() -> RobotSpec:
    spec = RobotSpec("two_legs", label="Two legs", description="A body on two legs, two motors per leg.")
    spec.param("body_width", 180, min=120, max=300, desc="distance between the two hip motors' output faces")
    spec.param("thigh", 200, min=120, max=320, desc="hip axis to knee axis")
    spec.param("shank", 220, min=120, max=360, desc="knee axis to the centre of the foot")
    spec.param("foot_r", 18, min=10, max=40, desc="radius of the ball foot")
    spec.motor("rs06")

    # One leg, written for the left side. The hip motor points to the left, the knee motor too.
    hip = spec.template(
        "leg",
        "hip",
        motor="rs06",
        out=[0, "body_width / 2", 0],
        z=[0, 1, 0],
        x=[1, 0, 0],
        range=(-90, 90),
        semantic="hip_pitch",
    )
    thigh = hip.link("thigh", semantic="thigh")
    knee = thigh.joint(
        "knee", motor="rs06", out=[0, 0, "-thigh"], z=[0, 1, 0], x=[0, 0, 1], range=(-150, 150), semantic="knee"
    )
    knee.link("shank", semantic="shank", foot={"pos": [0, 0, "-shank"], "r": "foot_r"})

    body = spec.base("body", shape={"type": "box", "size": [160, "body_width - 2 * rs06_h_flange", 90]}, mass=1.5)
    body.use("leg", prefix="L_", joints={"hip": {"init": 30}, "knee": {"init": -60}})
    # The right leg is the mirror image; with mirror_axes off its angles have the opposite sign.
    body.use("leg", prefix="R_", reflect=(1, -1, 1), joints={"hip": {"init": -30}, "knee": {"init": 60}})
    spec.option(mirror_axes=False)
    return spec


def main(folder: str = "build/two_legs") -> None:
    out = Path(folder)
    design = two_legs().design()
    info = design.info
    height = info["base_height"] * 1000
    print(f"{design.name}: {info['ndof']} joints, {info['mass']:.2f} kg, body {height:.0f} mm above the ground")
    for name, point in design.keypoints().items():
        if name.endswith(("_out", "_foot")):
            print(f"  {name:14s} {point[0]:8.1f} {point[1]:8.1f} {point[2]:8.1f} mm")

    paths = design.save(out)
    print("wrote", ", ".join(p.name for p in paths.values()), "to", out)

    # The same robot with longer legs, and the scripts that build both in Fusion as two configuration rows.
    longer = design.set(thigh=260, shank=280).named("long_legs")
    longer.save(out)
    scripts = design.to_fusion(out / "fusion", variants=[longer])
    print("Fusion scripts:", scripts["build"], "and", scripts["export"])


if __name__ == "__main__":
    main(*sys.argv[1:2])
