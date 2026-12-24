# Motors

A motor is three coaxial cylinders: the body, the bump on the back and the output flange.
Each cylinder has a diameter and a height. A motor without a bump on the back leaves out `d_back` and `h_back`.

## Dimensions

| Name | Meaning | RS06 (mm) |
| --- | --- | --- |
| `d_body`, `h_body` | Diameter and height of the body. The height goes from the mounting face to the foot of the back bump. | 88, 33 |
| `d_back`, `h_back` | Diameter and height of the back bump. | 70, 16 |
| `d_flange`, `h_flange` | Diameter of the output flange, and how far its outer face stands above the mounting face. | 37, 1.5 |

A formula in a robot file reads a dimension as `<alias>_<name>`, for example `rs06_h_flange`.

## Frame and key points

The origin of a motor is the centre of its mounting face.
The mounting face is the face on the output side that bolts to the fixed part.
The z axis is the rotation axis and points to the output. The x axis points to the cable outlet.

Each motor has three key points. MuJoCo has a site at each point, and the Fusion design has a construction point.

| Key point | Position in the motor frame | Meaning |
| --- | --- | --- |
| `<joint>_mount` | (0, 0, 0) | Centre of the mounting face. This is the design datum. |
| `<joint>_out` | (0, 0, `h_flange`) | Centre of the outer face of the output flange. |
| `<joint>_back` | (0, 0, −(`h_body` + `h_back`)) | Centre of the back. |

Print the key points of a robot:

```bash
bones keypoints motor_demo
```

```text
# motor_demo: key points in the world frame at the home pose, mm (base at z = 120.0)
motor_mount                       0.000      0.000    120.000
motor_back                        0.000      0.000     71.000
motor_out                         0.000      0.000    121.500
```

In Python, `design.keypoints()` gives the same points in the base frame.

## What turns

The body and the back bump belong to the parent link. The flange and a green marker belong to the child link.
When the joint turns, the marker moves away from the zero line on the body.

## Properties

| Property | Use in the model | RS06 |
| --- | --- | --- |
| `mass` | Mass of the motor in kg. `rotor_mass_frac` of it turns with the child link. | 0.621 |
| `tau_peak` | Torque limit of the actuator in N·m. | 36 |
| `tau_rated` | Rated torque in N·m. | 11 |
| `gear_ratio`, `rotor_inertia` | Give the armature of the joint: `rotor_inertia * gear_ratio²`. | 9, 1.02e-4 kg·m² |
| `speed_noload` | Speed limit in rpm. | 480 |
| `damping`, `frictionloss` | Damping and friction of the joint. | 0.05 N·m·s/rad, 0.15 N·m |

Each joint gets a position servo with `kp = 1.43 * tau_peak` and `kd = 0.071 * tau_peak`.
The option `servo_gain` of the robot file multiplies both on every joint of the robot.
To use other gains on one joint, give `kp` and `kd` on that joint in the robot file.
A joint can give `damping` too, in N·m·s/rad. It replaces the damping of the motor on that joint.

## The motor library

The package comes with 47 motors of four makers:

| Maker | Motors | Peak torque, N·m | Mass, kg |
| --- | --- | --- | --- |
| RobStride | 10 | 5.5 to 120 | 0.191 to 1.42 |
| Damiao | 24 | 3 to 400 | 0.15 to 2.7 |
| CubeMars | 12 | 4.1 to 120 | 0.19 to 0.94 |
| Unitree | 1 | 23.7 | 0.53 |

`bones motors` prints all of them. A condition on `vendor` gives the motors of one maker:

```bash
bones motors vendor=RobStride
```

```text
name         peak N·m  rated   rpm  ratio     kg   D mm   L mm  label
rs05              5.5    1.6   480   7.75  0.191   46.0   47.0  RobStride RS05
edulite05           6    1.8   430      9  0.242   46.0   47.0  RobStride EduLite05
rs00               14      5   315     10  0.310   57.0   52.1  RobStride RS00
rs01               17      6   315   7.75  0.380   78.5   40.5  RobStride RS01
rs02               17      6   410   7.75  0.405   78.5   45.5  RobStride RS02
rs02_ip67          17      6   410   7.75  0.490   81.0   48.0  RobStride RS02 IP67
rs06               36     11   480      9  0.621   88.0   50.5  RobStride RS06
rs10p              42     14   125     25  0.460   57.0   60.6  RobStride 10P
rs03               60     20   200      9  0.880  106.0   56.6  RobStride RS03
rs04              120     40   200      9  1.420  120.0   55.7  RobStride RS04
```

`D` is the largest diameter. `L` is the length from the back to the outer face of the flange.

The viewer shows the same list as a page with pictures, filters and a sheet for each motor, see [The motor library](#motor-library).

A motor file also has a `vendor` and a `catalog` block with data-sheet values: `voltage`, `voltage_min`, `voltage_max`, `kt`, `current_rated`, `current_peak`, `poles`, `encoders` and `protection`.
The model does not use the `catalog` values. They are there for the search.

## The maker's model

The motors of RobStride, Damiao and CubeMars also have a mesh of the maker's model in `library/motor_skins/`,
made from the STEP files that the maker publishes. The mesh is in the motor frame: the mounting face at `z = 0`,
the output towards `+z` and the cable outlet towards `+x`.
The [motor library](#motor-library) page draws the mesh and the cylinders together.

| Maker | STEP files |
| --- | --- |
| RobStride | [RobStride/Product_Information](https://github.com/RobStride/Product_Information) |
| Damiao | [dmBots](https://github.com/dmBots), one repository for each motor |
| CubeMars | [Darrell-Song/CubeMars](https://github.com/Darrell-Song/CubeMars) |

This makes the meshes of one maker again:

```bash
git clone https://github.com/RobStride/Product_Information
uv run --isolated --with cadquery-ocp python tools/import_motor_skins.py robstride Product_Information --measure
```

The first argument is `robstride`, `damiao` or `cubemars`. The second is the folder with the files of that maker.
For Damiao it holds the clones of the motor repositories.
`--measure` prints the outline of each model beside the dimensions of its motor file.
For a motor of your own, `robot_bones.skins.write_motor_pack` writes the mesh to `$BONES_HOME/motor_skins/<name>.rgsk`.

## Find a motor

Give conditions to the command. A motor must meet all of them:

```bash
bones motors "tau_peak>=20" "mass<0.5" --sort=-torque_density
```

```text
name         peak N·m  rated   rpm  ratio     kg   D mm   L mm  label
dm_j4340           40     12    56     40  0.362   57.0   53.3  Damiao DM-J4340-2EC
dm_j4340p          40     12    56     40  0.381   57.0   56.5  Damiao DM-J4340P-2EC
rs10p              42     14   125     25  0.460   57.0   60.6  RobStride 10P
ak45_36            24      8    52     36  0.349   55.0   54.5  CubeMars AK45-36 V3.0 KV80
ak80_9             22      9   570      9  0.490   98.0   38.5  CubeMars AK80-9 V3.0 KV100
```

A condition is `<name> <operator> <value>`. The operators are `>=`, `<=`, `>`, `<` and `=`.
`--sort` takes a name. A leading `-` puts the largest value first. `--json` prints every value of each motor.

| Names in a condition | Meaning |
| --- | --- |
| `d_body`, `h_body`, `d_back`, `h_back`, `d_flange`, `h_flange` | The six dimensions, mm. |
| `tau_peak`, `tau_rated`, `mass`, `gear_ratio`, `speed_noload`, `rotor_inertia`, `damping`, `frictionloss` | The properties. |
| `voltage`, `kt`, `current_peak`, `poles`, `encoders`, `protection` and the other `catalog` entries | Data-sheet values. |
| `diameter`, `length` | Largest diameter and length from the back to the flange face, mm. |
| `armature` | `rotor_inertia * gear_ratio²`, kg·m². |
| `torque_density` | Peak torque divided by mass, N·m/kg. |
| `name`, `label`, `vendor` | Text. `=` ignores upper and lower case. |

The same search in Python:

```python
from robot_bones import find_motors

for motor in find_motors("tau_peak >= 20", "mass < 0.5", sort="-torque_density"):
    print(motor.file, motor.properties["tau_peak"], motor.properties["mass"])

light = find_motors(tau_peak=(10, None), vendor="RobStride", sort="mass")
print([motor.file for motor in light])
```

A keyword condition is a value, a `(low, high)` pair with `None` for an open end, or a function of the value.
`find_robots` searches the robots in the same way, for example `find_robots("ndof = 12", motor="rs06")`.

## Use a library motor in a robot

A robot file names the motor file:

```yaml
motors:
  m: {file: rs03}
```

In Python, `use_motor` puts another library motor in place of the one in the robot file:

```python
from robot_bones import Design

dog = Design.load("asimpledog")
big = dog.use_motor("rs06", "rs03")
print(round(dog.info["mass"], 2), round(big.info["mass"], 2))
```

The alias `rs06` stays, so the formulas of the robot file read the dimensions of the new motor.
In the viewer, the **Motors** tab lists the library. Select a row to use that motor.

## Adapter disc

A robot can bolt a disc on the output flange of a motor. The disc is a part of the robot, so the robot file gives it beside the motor:

```yaml
motors:
  rs06: {file: rs06, adapter: {d: 50, h: 8}}
```

`d` is the diameter and `h` is the thickness in mm. The disc turns with the child link, and the child link starts at the outer face of the disc.
A formula reads the two values as `rs06_d_adapter` and `rs06_h_adapter`.

## Size a motor from its peak torque

```yaml
motors:
  m45: {generic: {tau_peak: 45, gear_ratio: 6}}
```

This entry sizes a motor from its peak torque:

- the mass is `0.0653 * tau_peak ** 0.666` kg, a trend from published actuator data;
- the volume uses the mean density of the RS06, and the proportions are those of the RS06;
- the rotor inertia is `27.2 * r ** 4`, with the radius `r` of the body in m.

`mass` in the entry gives the mass in kg: `{generic: {tau_peak: 45, mass: 0.6}}`.
The motor then has the size of that mass, and the rotor inertia stays the one of its torque.

The [built-in benchmark robots](robots.md) use motors of this kind.

## Add a motor file

Put a file `<name>.yaml` in `$BONES_HOME/motors/`:

```yaml
name: my_motor
label: My motor
vendor: My company
geometry: {d_body: 60, h_body: 25, d_back: 45, h_back: 10, d_flange: 28, h_flange: 1.5}
properties: {mass: 0.3, tau_peak: 12, gear_ratio: 6, speed_noload: 300}
catalog: {voltage: 24, poles: 14}
```

`vendor` and `catalog` are optional. The file then appears in `bones motors` and on the motor page of the viewer, and a robot file uses it with `motors: {m: {file: my_motor}}`.
