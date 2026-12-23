# Build robots in Python

`Design` is the entry point for Python code. A design is one robot at one set of values.
A design does not change: each method that changes a value returns a new design.

## Load a robot

```python
from robot_bones import Design

dog = Design.load("asimpledog")  # a built-in robot
mine = Design.load("robots/my_robot.yaml")  # a robot file
```

To write a robot in code, use `RobotSpec`. See [robot files](robot-files.md).

## Read what a design is

| Call | Result |
| --- | --- |
| `design.parameters` | The parameters with value, range, unit and description. |
| `design.params` | A dictionary from parameter name to value. |
| `design.joint_names` | The names of the joints that move, in the order of the model. |
| `design.presets` | The names of the presets of the robot file. |
| `design.info` | `ndof`, `mass` in kg, `base_height` in m and `nbody`. |
| `design.keypoints()` | The [key points](motors.md) in mm, in the base frame, at the home pose. |

A parameter is `independent` if no formula gives its value. Only independent parameters change in a sample.

## Change values

```python
longer = dog.set(thigh_len=220, shank_len=290)  # parameters, in mm or degrees
strong = dog.with_motor("rs06", d_body=95, tau_peak=40)  # motor dimensions and properties
crouch = dog.with_joints(FL_kfe=-100, FR_kfe=100)  # home angles in degrees
locked = dog.with_joints({"FL_hr": {"locked": 30}})  # hold a joint at an angle
preset = dog.with_preset("circular_030")  # a preset of the robot file
bent = dog.with_options(link_style="bent")  # an option
```

An unknown name raises `SpecError`. The message lists the known names.

## Get the outputs

```python
model = longer.model()  # mujoco.MjModel
xml = longer.mjcf()  # MJCF text
urdf = longer.urdf()  # URDF text
table = longer.actuators()  # gains and limits for each joint
longer.save("out", isaaclab=True)
```

[MJCF, URDF and Isaac Lab](outputs.md) describes the files.

## Make many designs

`sample` draws designs at random. `grid` gives each combination of the values that you list.

```python
batch = dog.sample(64, spread=0.2, seed=1)
legs = dog.sample(64, spread=0.3, seed=1, only=["thigh_len", "shank_len"])
table = dog.grid(thigh_len=[180, 200, 220], shank_len=[250, 280])  # 6 designs
```

- `spread` is a fraction. With `spread=0.2` each value changes by 20 % at most and stays in the range of its parameter.
- The same `seed` gives the same designs.
- `only` limits the draw to the parameters that you name.

## Write a batch for a learning experiment

```python
from robot_bones import write_designs

result = write_designs([dog, *batch], "batch")
```

The folder gets these files:

| File | Content |
| --- | --- |
| `<index>_<label>.xml` | The MJCF of one design. |
| `<index>_<label>.urdf`, `.actuators.json` | The URDF and the actuator table of one design. |
| `params.csv` | One row for each design. |
| `dataset.json` | The meaning of each column, the units and ranges, and the designs that failed. |
| `isaaclab_assets.py` | An Isaac Lab configuration for each design. |

`params.csv` has these columns:

| Column | Meaning |
| --- | --- |
| `index`, `label`, `file` | The number, the label and the MJCF file of the design. |
| one column for each parameter that differs | The value in mm or degrees. |
| `mass_kg`, `base_height_m`, `ndof` | Total mass, height of the base in the home pose, number of joints. |
| `stand_ok` | 1 if the design holds the home pose for 2 s. |
| `stand_tilt_deg`, `stand_drop_mm` | Tilt of the base and lost height at the end of the standing test. |
| `stand_torque_frac` | Largest joint torque in the test, as a fraction of the peak torque of the motor. |

A design that does not build is not in the table. `result["failed"]` and `dataset.json` list it with the error.

The standing test holds the home pose with the servo gains of the exported model.
For `asimpledog` with `spread=0.25` and `seed=0`, 12 of 17 designs pass.
Use `stand_ok` to remove designs before training, or pass `stand_seconds=0` to skip the test.

## Send a design to Fusion and read it back

```python
scripts = dog.to_fusion("fusion", variants=dog.sample(3))
back = Design.from_fusion("asimpledog_fusion.json", row="home")
```

[Autodesk Fusion](fusion.md) explains the two steps.

## Keep a design

```python
longer.save_spec("robots/long_dog.yaml")  # a robot file with these values
same = Design.load("robots/long_dog.yaml")
```

## Show a design

```python
longer.view()  # serves the web viewer until you press Ctrl+C
```
