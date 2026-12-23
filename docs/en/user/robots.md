# Built-in robots

`bones list` shows the robots that come with the package.

| Name | Robot | Joints | Mass |
| --- | --- | --- | --- |
| `motor_demo` | One RS06 motor on a stand, with an arm on its output. | 1 | 1.21 kg |
| `asimpledog` | ASimpleDog: a quadruped with four RS06 motors in each leg. | 16 | 15.70 kg |
| `go2`, `b2` | Unitree Go2 and B2. | 12 | 15.20 kg, 83.50 kg |
| `anymal_b`, `anymal_c` | ANYbotics ANYmal B and C. | 12 | 33.33 kg, 44.96 kg |
| `mini_cheetah` | MIT Mini Cheetah. | 12 | 12.39 kg |
| `spot` | Boston Dynamics Spot. | 12 | 50.34 kg |
| `tron1` | LimX Dynamics TRON 1, a biped with point feet. | 6 | 18.23 kg |
| `g1` | Unitree G1, a humanoid. | 29 | 33.35 kg |
| `ur5e` | Universal Robots UR5e, an arm on a fixed base. | 6 | 21.00 kg |

## ASimpleDog

Each leg has four joints: hip flexion (HFE), hip abduction (HAA), hip rotation (HR) and knee flexion (KFE).
All 16 motors are RS06. The main parameters are `thigh_len` (196.5 mm) and `shank_len` (268.5 mm).

The file has eight presets. Each preset locks the four HR joints at an angle, which leaves 12 joints,
and has its own standing pose with the trunk 350 mm above the ground.

| Presets | Layout |
| --- | --- |
| `circular_000`, `circular_030`, `circular_060`, `circular_090` | All four HR joints at 0°, 30°, 60° or 90°. The right legs have the opposite sign. |
| `knees_axial_inward` | Front HR joints at 0°, rear HR joints at 180°. |
| `knees_axial_outward` | Front HR joints at 180°, rear HR joints at 0°. |
| `knees_radial_inward` | Front HR joints at 38°, rear HR joints at 142°, with a sign for each leg. |
| `knees_radial_outward` | Front HR joints at 142°, rear HR joints at 38°, with a sign for each leg. |

```python
from robot_bones import Design

layouts = [Design.load("asimpledog", preset=name) for name in Design.load("asimpledog").presets]
```

## Benchmark robots

The nine other robots come from public models. The importer reads, at the zero pose of the source model,
the position and direction of each joint axis, the limits, the start pose, and the mass and centre of mass of each link.
It then replaces each actuator with a [motor sized from its peak torque](motors.md) and each link with rods.
Limbs that mirror each other become one template with one set of parameters.

The importer places the motors so that each link has the mass and the centre of mass of the source link:

- A motor starts with its output face on the joint point. The rods of a leg then lie in one plane.
- A motor slides along its joint axis (`motor_shift`) until the link that carries it has the centre of mass of the source link.
- A motor leaves its joint (`motor_at`) when the centre of mass of the source link lies far from the joint axis and near the joint above.
  The knee motors of `go2`, `b2`, `mini_cheetah`, `spot` and `tron1` sit at the top of the upper leg.
  In `g1` the motors of ankle roll, wrist pitch, waist roll and waist pitch sit one link further up.
- The link's `com` holds the rest of the difference.
- When the motors weigh more than the source links, all motors of the robot become lighter in steps of 10 %.
  The motors of `g1` have 0.7 times the mass that their torque gives.

[Robot files](robot-files.md) describes `motor_shift`, `motor_at` and `com`.

| Name | Source model | Licence of the source | Largest axis offset | Largest offset of a link's centre of mass |
| --- | --- | --- | --- | --- |
| `go2` | MuJoCo Menagerie, `unitree_go2` | BSD-3-Clause | 0 mm | 0.1 mm |
| `b2` | `unitreerobotics/unitree_mujoco` | BSD-3-Clause | 0 mm | 0 mm |
| `anymal_b` | MuJoCo Menagerie, `anybotics_anymal_b` | BSD-3-Clause | 0 mm | 0 mm |
| `anymal_c` | MuJoCo Menagerie, `anybotics_anymal_c` | BSD-3-Clause | 0 mm | 0 mm |
| `mini_cheetah` | `Improbable-AI/rapid-locomotion-rl` (URDF) | MIT | 0 mm | 17.6 mm |
| `spot` | MuJoCo Menagerie, `boston_dynamics_spot` | BSD-3-Clause | 0 mm | 0 mm |
| `tron1` | `limxdynamics/robot-description`, `PF_TRON1A` | Apache-2.0 | 0 mm | 0.1 mm |
| `g1` | MuJoCo Menagerie, `unitree_g1` | BSD-3-Clause | 0.03 mm | 20.7 mm |
| `ur5e` | MuJoCo Menagerie, `universal_robots_ur5e` | BSD-3-Clause | 0 mm | 26.7 mm |

The axis offset is the distance between the joint axes of the generated model and of the source model at the zero pose.
Each file keeps the source data under `meta.source_joints`, and the tests compare them each time.
The last column compares the centre of mass of each link, motors included, with the source link.

The total mass of each robot equals the source model.
For `go2` and `b2`, the inertia of a leg about each of its joint axes is 0.84 to 1.01 times the source's.
Spot uses 45 N·m for the hips and 115 N·m for the knees, from the URDF of the Spot SDK.

## Skins

A skin holds the appearance meshes of the source model, simplified to about 80,000 triangles for each robot, without textures.
Use a skin to show the real robot over the parametric one:

```bash
bones build go2 --skin -o out/go2.xml
```

The meshes are fixed in the link frames and fit at the dimensions of the source robot.

`NOTICE` in the repository lists the source and the licence of each skin.

## Import a model of your own

```bash
bones import my_robot.xml my_robot --label "My robot"
```

The command reads a MuJoCo model and writes `my_robot.yaml`, and a skin if the model has meshes.
The files go to `$BONES_HOME/robots/` and `$BONES_HOME/skins/`, or to the built-in library if the variable is not set.
The command prints the largest axis offset and the largest centre-of-mass offset between the source and the result.

To import the benchmark robots again, get the source repositories and run `tools/import_benchmarks.py`.
The docstring of the script lists the repositories.
