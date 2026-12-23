# Robot files

A robot file is a YAML file that describes one robot. You can write the same content in Python with `RobotSpec`.
Both ways give the same result.

## Units and frames

- Lengths are in mm. Angles are in degrees.
- The x axis points forward, the y axis to the left and the z axis up.
- In the zero pose, each link frame is parallel to the frame of the base link.
  Thus a position in the file is an offset in the directions of the robot at the zero pose.
- The origin of a link frame is the centre of the output face of the motor that drives the link.

## A small example

```yaml
name: one_leg
label: One leg
params:
  thigh: {value: 200, min: 120, max: 300, desc: hip axis to knee axis}
  shank: {expr: 1.2 * thigh}
motors:
  rs06: {file: rs06}
base:
  name: trunk
  shape: {type: box, size: [200, 120, 80]}
  mass: 2.0
  children:
    - name: hip
      motor: rs06
      out: [0, 75, 0]
      z: [0, 1, 0]
      range: [-90, 90]
      init: 30
      link:
        name: thigh
        children:
          - name: knee
            motor: rs06
            out: [0, 0, -thigh]
            z: [0, 1, 0]
            range: [-150, 0]
            init: -60
            link:
              name: shank
              foot: {pos: [0, 0, -shank], r: 18}
```

The same robot in Python:

```python
from robot_bones import RobotSpec

spec = RobotSpec("one_leg", label="One leg")
spec.param("thigh", 200, min=120, max=300, desc="hip axis to knee axis")
spec.param("shank", expr="1.2 * thigh")
spec.motor("rs06")
trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90), init=30)
thigh = hip.link("thigh")
knee = thigh.joint("knee", motor="rs06", out=[0, 0, "-thigh"], z=[0, 1, 0], range=(-150, 0), init=-60)
knee.link("shank", foot={"pos": [0, 0, "-shank"], "r": 18})

design = spec.design()
print(spec.to_yaml())
```

`examples/make_a_robot.py` in the repository builds a robot with two legs from a template.

## Parameters

```yaml
params:
  thigh_len: {value: 196.5, min: 120, max: 300, unit: mm, desc: hip point to knee axis, group: leg}
  body_width: {expr: 2 * (hfe_face_y - rs06_h_flange)}
```

- A parameter with `value` is independent. `min` and `max` give the range for samples and for the viewer.
- A parameter with `expr` is derived. It follows its formula.
- A formula can use earlier parameters, the motor dimensions (`<alias>_d_body`, `<alias>_h_flange` and so on),
  the operators `+ - * / ** %` and the functions `sin cos tan asin acos atan atan2 sqrt abs min max radians degrees hypot`.
- Each position, direction, size and angle in the file can be a number or a formula.

## Motors

```yaml
motors:
  rs06: {file: rs06, adapter: {d: 50, h: 8}}  # a motor file of the library, and this robot's adapter disc
  m45: {generic: {tau_peak: 45}}              # a motor sized from its peak torque; add mass: 0.6 to give its mass in kg
  small:
    geometry: {d_body: 60, h_body: 25, d_back: 45, h_back: 10, d_flange: 28, h_flange: 1.5}
    properties: {mass: 0.3, tau_peak: 12}
```

[Motors](motors.md) describes the dimensions, the properties, the motor library and the adapter disc.

## Joints and links

A joint entry puts one motor on its parent link and carries the child link.

| Key | Meaning |
| --- | --- |
| `name` | Name of the joint. |
| `motor` | Alias of the motor. |
| `out`, `pos` or `center` | Where the motor sits, in the parent link frame: the centre of the outer face of the output flange, the centre of the mounting face, or the centre of the motor. Give one of the three. |
| `z` | Direction of the motor axis, from the back to the output. |
| `x` | Direction of the cable outlet. Optional. |
| `sign` | The joint turns about `sign * z`. Default 1. |
| `motor_shift` | Slides the motor along its axis by this many mm, towards the output if positive. The joint point and the child link stay where they are. |
| `motor_at` | The motor does not sit on the joint: this is its centre, in the frame of the link that carries it. See [a motor away from its joint](#a-motor-away-from-its-joint). |
| `motor_on` | With `motor_at`: the link that carries the motor, the parent link or one further up towards the base. Default: the parent link. |
| `motor_z`, `motor_x` | With `motor_at`: the directions of the motor axis and of the cable outlet. Default: `z` and `x`. |
| `range` | Joint limits. Without it the joint has no limits. |
| `init` | Angle in the home pose. |
| `locked` | Angle at which the joint is held. A locked joint is not a degree of freedom. |
| `semantic` | A role such as `hip_pitch` or `knee`, for code that maps one robot to another. |
| `link` | The child link. |

A link has these keys:

| Key | Meaning |
| --- | --- |
| `name` | Name of the link. |
| `shape` or `shapes` | The shape or shapes that give mass and inertia. See [links](links.md). |
| `mass` | Structural mass in kg. Without it the shape and the density give the mass. |
| `com` | The point the structural mass is centred on, in the link frame. Without it the mass is centred where the shapes are. |
| `foot` | `{pos, r}`: a ball foot with a touch sensor. `mass` gives the ball's mass in kg; without it the ball is solid at 1200 kg/m³. |
| `mounts` | Things on the link, for example a phone. See [sensors and terrain](sensors-terrain.md). |
| `children` | The joints that the link carries. |

### A motor away from its joint

`out`, `pos` or `center` put the motor on the joint, and the child link frame sits on the output face (`out`, `pos`) or on the motor centre (`center`). Two keys move the motor away from there.

`motor_shift` keeps the motor on the joint axis and slides it along the axis. The child link frame stays on the joint point, and a stub of rod along the axis joins the output face to it. The value can be a formula: `motor_shift: 16.4 - thigh_y` keeps the motor at one place of the parent link while `thigh_y` moves the joint point.

`motor_at` takes the motor off the joint. The joint is then a pin at the point that `out`, `pos` or `center` names, `z` is the pin's axis, and the whole motor, output flange included, belongs to the link that carries it. This is the knee of a leg whose knee motor sits at the top of the thigh and drives the shank through a rod:

```yaml
- name: calf_joint
  motor: m45
  center: [0, 0, calf_z]      # the knee pin, in the thigh frame
  z: [0, 1, 0]
  motor_at: [0, -20.3, 0]     # the motor centre, in the thigh frame: on the hip axis
```

The viewer draws a green ball on the pin and a thin dark rod from the motor to the joint it drives. The actuator of the exported model acts on the joint with the motor's torque limit, armature and damping, as for a motor on the joint.

## Templates

A template is a joint entry that you write one time and use for each limb.

```yaml
templates:
  leg:
    name: hfe
    motor: rs06
    out: [hip_x, hfe_face_y, 0]
    z: [0, 1, 0]
    link: {name: pitch_link, children: [...]}
base:
  name: trunk
  children:
    - {use: leg, prefix: FL_, reflect: [1, 1, 1]}
    - {use: leg, prefix: FR_, reflect: [1, -1, 1]}
    - {use: leg, prefix: RL_, reflect: [-1, 1, 1]}
    - {use: leg, prefix: RR_, reflect: [-1, -1, 1]}
```

- `prefix` goes before each joint name and link name of the copy.
- `reflect` mirrors the copy. `[1, -1, 1]` mirrors it in the xz plane.
- `joints` on a copy changes the settings of its joints, for example `joints: {haa: {range: [-220, 40]}}`.

:::{admonition} Mirrored copies and joint limits
:class: warning

With the option `mirror_axes: false`, each copy uses the limits and the home angles of the template as written.
A mirrored copy then needs its own values under `joints`. The `asimpledog` file does this for the HAA joints.
:::

## Presets

A preset is a named set of parameter values and joint settings.

```yaml
presets:
  circular_030:
    label: circular 30 deg
    params: {hip_offset: 81}
    joints:
      FL_hr: {locked: 30}
      FR_hr: {locked: -30}
```

Use a preset with `Design.load("asimpledog", preset="circular_030")` or `--preset circular_030`.

## Options

| Option | Default | Meaning |
| --- | --- | --- |
| `floating` | `true` | The base has a free joint. Set it to `false` for a fixed base. |
| `mirror_axes` | `true` | A mirrored copy gets mirrored joint axes. |
| `link_style` | `bone` | How links are drawn. See [links](links.md). |
| `link_density` | `1200` | Density of plates and rods in kg/m³. |
| `body_density` | `654` | Density of a box without `mass` in kg/m³. |
| `plate_thickness`, `rod_diameter` | `5`, `20` | Sizes of the link shapes in mm. |
| `ground_contact` | `true` | Trunk, links and motors touch the ground when the robot falls. |
| `collide_links` | `false` | Parts of the robot collide with each other. |
| `foot_friction` | `0.8` | Friction coefficient of the feet. |

## Optional parts and files that extend other files

```yaml
# In my_dog.yaml: the entry is built only when the option tail is on.
options: {tail: false}
params:
  tail_len: {value: 260, min: 100, max: 500, when: tail}
base:
  children:
    - when: tail
      name: tail_yaw
      motor: rs06
```

```yaml
# my_dog_tail.yaml: read my_dog.yaml, then put these values on top.
extends: my_dog
label: My dog with a tail
options: {tail: true}
presets: null
```

## Draft robots

```yaml
meta: {draft: true}
```

A draft builds by name in Python and on the command line.
`bones list`, the viewer, the static site, `find_robots` and the MCP tool `list_robots` leave it out.
Set the environment variable `BONES_DRAFTS=1` to have them list drafts too. The static site never includes a draft.

## Texts in two languages

```yaml
name: motor_demo
label: Single motor (RS06)
description: "The parametric motor: three coaxial cylinders, three key points and two interfaces."
params:
  arm_len: {value: 120, min: 40, max: 300, desc: Length of the swing arm, group: Link}
zh:
  label: 单电机演示（RS06）
  description: 参数化电机：三个同轴圆柱、三个关键点、两个接口。
  params: {arm_len: 摆杆长度}
  groups: {Link: 连杆}
```

`label`, `description`, the `desc` and `group` of a parameter and the `label` of a preset are English.
The `zh` block gives the Chinese texts, and the [viewer](viewer.md) shows them when its language is Chinese.

| Key of `zh` | Content |
| --- | --- |
| `label`, `description` | The Chinese name and description of the robot. |
| `params` | The Chinese description of each parameter, by parameter name. |
| `groups` | The Chinese name of each group, by its English name. |
| `presets` | The Chinese label of each preset, by preset name. |

The group names `Trunk`, `Hip`, `Leg`, `Arm`, `Torso`, `Chain`, `Sensors` and `Link` have a Chinese name without an entry in `groups`.
The parameter descriptions that `bones import` writes have a Chinese text without an entry in `params`.
A file that extends another file takes the `zh` block of that file and puts its own entries on top.

## Where the files are

`bones list` shows the built-in robots and the files in `$BONES_HOME/robots/`.
[Commands and settings](configuration.md) explains the folder.
