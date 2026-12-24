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

(hip-rotation)=
### Hip rotation

`hip_rotation` is the twist angle of the legs: the angle of the four HR joints in the home pose.
The left legs take `+hip_rotation` and the right legs `-hip_rotation`.
A positive angle turns the knees outward, a negative angle turns them inward.
The default is 0° and the range is -90° to 90°.

The feet stay where they are: HFE, HAA and KFE of each leg take the home angles that hold the foot in its place.
At 30° the front left leg stands at HFE 45.75°, HAA 30.96° and KFE -84.35°.
The HAA joint has a limit of 40° towards the middle of the robot, and knees turned inward by more than 45° reach it.
From there the HAA stays at its limit and each foot ends as near to its place as the leg allows.
At -90° each foot is 17 mm further out and the trunk stands 26 mm higher.

HR stays a joint with its motor, so the robot keeps its 16 joints. Lock the HR joints for a robot with 12 joints:

```python
from robot_bones import Design

twisted = Design.load("asimpledog").set(hip_rotation=30)
locked = Design.load("asimpledog").with_joints(
    {"FL_hr": {"locked": 30}, "FR_hr": {"locked": -30}, "RL_hr": {"locked": 30}, "RR_hr": {"locked": -30}}
)
```

Both robots stand on the same four points as the robot at 0°. A preset keeps its own standing pose.

## Benchmark robots

The nine other robots come from public models. The importer reads, at the zero pose of the source model,
the position and direction of each joint axis, the limits, the start pose, and the mass and centre of mass of each link.
It then replaces each actuator with a [motor sized from its peak torque](motors.md) and each link with rods.
Limbs that mirror each other become one template with one set of parameters.

The importer keeps every motor on its joint and gives each link the mass and the centre of mass of the source link:

- A motor has its output face on the joint point. The rods of a leg then lie in one plane.
- A motor slides along its joint axis (`motor_shift`) until the link that carries it has the centre of mass of the source link.
- The link's `com` holds the rest of the difference.
- A motor becomes lighter where the source link weighs less than the motor parts on it, and where the link still balances too near the joint.

[Robot files](robot-files.md) describes `motor_shift` and `com`.

A joint can also take a motor of the [library](motors.md), with that motor's own size, mass and torque.
The knees of `go2` carry a RobStride 10P (42 N·m, 0.46 kg). The source model gives the knee 45.4 N·m, and on the robot this motor sits at the top of the thigh.
Of the library's motors the 10P is the nearest in torque, and with it every link of `go2` has the centre of mass of the source link.

```bash
bones import go2.xml go2 --motor calf=rs10p
```

`calf` is a regular expression on the joint name. In Python, `import_model(xml, name, motors={"calf": "rs10p"})` does the same.

The damping of a joint comes from its motor. With `--damping source` each joint keeps the damping of the source joint,
written as `damping` on the joint in the robot file. A joint without damping in the source gets `damping: 0`.
Five of the benchmark robots are imported this way. Their source models state a joint damping:

| Robot | Joint damping in N·m·s/rad |
| --- | --- |
| `go2` | 2 |
| `b2`, `anymal_b`, `anymal_c` | 1 |
| `tron1` | 0.01 |

The sources of `mini_cheetah`, `spot`, `g1` and `ur5e` have no damping on their joints. These four take the damping of their motors.

```bash
bones import go2.xml go2 --motor calf=rs10p --damping source
```

In Python this is `import_model(xml, name, damping="source")`.

The servo gains of a joint follow the peak torque of its motor. `--servo-gain K` multiplies them by K
and writes the option `servo_gain` into the robot file. `spot` is imported with 3.
The table shows each quadruped after 5 s on flat ground with every servo target at the home pose.

| Robot | `servo_gain` | Base sinks | Largest joint torque, share of the limit |
| --- | --- | --- | --- |
| `asimpledog` | 1 | 2.2 cm | 28 % |
| `go2` | 1 | 2.5 cm | 19 % |
| `b2` | 1 | 3.1 cm | 23 % |
| `anymal_b` | 1 | 3.2 cm | 27 % |
| `anymal_c` | 1 | 2.2 cm | 18 % |
| `mini_cheetah` | 1 | 2.1 cm | 22 % |
| `spot` | 3 | 2.3 cm | 42 % |

With `servo_gain` 1, Spot sinks 12.0 cm and its rear knee motors reach the ground.

```bash
bones import spot.xml spot --servo-gain 3
```

In Python this is `import_model(xml, name, servo_gain=3)`.

`ur5e` is an arm of joint modules: each motor sits in the end of the link that carries it.
With `--slide link` the importer centres every motor on the link that carries it and does not move it for the centre of mass.
The links' `com` then holds the centre of mass of each link.

```bash
bones import ur5e.xml ur5e --slide link
```

In Python this is `import_model(xml, name, slide="link")`.

| Name | Source model | Licence of the source | Largest axis offset | Largest offset of a link's centre of mass |
| --- | --- | --- | --- | --- |
| `go2` | MuJoCo Menagerie, `unitree_go2` | BSD-3-Clause | 0 mm | 0 mm |
| `b2` | `unitreerobotics/unitree_mujoco` | BSD-3-Clause | 0 mm | 0.3 mm |
| `anymal_b` | MuJoCo Menagerie, `anybotics_anymal_b` | BSD-3-Clause | 0 mm | 0 mm |
| `anymal_c` | MuJoCo Menagerie, `anybotics_anymal_c` | BSD-3-Clause | 0 mm | 0 mm |
| `mini_cheetah` | `Improbable-AI/rapid-locomotion-rl` (URDF) | MIT | 0 mm | 37.6 mm |
| `spot` | MuJoCo Menagerie, `boston_dynamics_spot` | BSD-3-Clause | 0 mm | 0.7 mm |
| `tron1` | `limxdynamics/robot-description`, `PF_TRON1A` | Apache-2.0 | 0 mm | 0.3 mm |
| `g1` | MuJoCo Menagerie, `unitree_g1` | BSD-3-Clause | 0.03 mm | 1 mm |
| `ur5e` | MuJoCo Menagerie, `universal_robots_ur5e` | BSD-3-Clause | 0 mm | 26.7 mm |

The axis offset is the distance between the joint axes of the generated model and of the source model at the zero pose.
Each file keeps the source data under `meta.source_joints`, and the tests compare them each time.
The last column compares the centre of mass of each link, motors included, with the source link.

The total mass of each robot equals the source model.
With the knee motor on the knee, the inertia of a leg about its joint axes is 1.08 to 1.52 times the source's for `go2` and 0.97 to 1.96 times for `b2`.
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
