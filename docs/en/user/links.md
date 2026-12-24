# Links and link styles

A link has a shape and a style. The shape gives mass and inertia. The style is how the link looks.
Both are a schematic of the mechanism: they show where the motors are and what connects them.

## Where a link attaches

A link starts at the centre of the output face of the motor that drives it.
The output face is the outer face of the flange, or of the [adapter disc](motors.md) if the robot has one.
The link ends at the centre of the mounting face of each motor that it carries, or at a foot.

Between two parallel joint axes a link runs square to them, in the plane of its own joint point.
Where the joint point of the next motor lies off that plane, a stub of rod along the axis covers the distance.
The upper arm of `ur5e` is a straight rod, and the 131 mm between it and the forearm are a stub along the elbow axis, where the elbow motor sits.
The two axes count as parallel up to 30° between them. An offset under 0.5 mm stays in the rod.

## Shapes

Write the shape in the robot file under `shape` (one) or `shapes` (a list).

| Type | Shape | Fields |
| --- | --- | --- |
| `auto` | An L-shaped plate if the two motor axes are almost perpendicular, or else a ball and a rod. This is the default. | `bulge` |
| `l_plate` | An L-shaped plate from the output face of the driving motor to the mounting face of each carried motor. | `bulge` |
| `ball_rod` | A ball around each motor and a rod between them. | `bulge` |
| `box` | A box, usually the trunk. | `size`, `pos` |
| `sphere` | A ball. | `r`, `pos` |
| `capsule`, `cylinder` | A rod between two points. | `p0`, `p1`, `r` |
| `none` | No shape. Give the link a `mass`. | none |

Without `mass`, the package computes the mass from the shape:
plates and rods use `link_density`, a box uses `body_density`, and a ball is a thin shell.

## Styles

The option `link_style` selects how links are drawn.

| Style | Drawing |
| --- | --- |
| `bone` | A clear ball around the driving motor, and a white rod from the centre of the output face to the centre of each carried motor's mounting face or to the foot. Between two motors whose axes are perpendicular, the rod turns once at a right angle. For a motor with `motor_shift`, the rod ends where the face is without the shift, and a stub along the axis reaches the motor. This is the default. |
| `bent` | A thin pad on the output face, a pad on the next mounting face and a rod with rounded corners between them. The rod is L-shaped where the two faces meet at an angle, and Z-shaped where they are parallel. It follows the centre line of the L-shaped plate. |
| `collar` | A disc on the output face, a ring around each carried motor and rods between them. |
| `mannequin` | Ball joints and spindle-shaped segments. |
| `line` | Thin lines between the same points as `bone`. |
| `capsule` | One thick capsule around the two motors. |
| `spec` | The shapes of the robot file. |

```python
from robot_bones import Design

Design.load("asimpledog", options={"link_style": "bent"}).save("out")
```

A style other than `spec` leaves the mass alone.
The package computes mass, centre of mass and inertia of each link from the shapes of the robot file.
It then writes these values into the model. Thus two styles give the same mass and the same inertia.
The drawn shapes are the [contact shapes](#contact).

### The right-angle rod

In the style `bone`, a rod between two motors has two straight pieces if the output face of the driving motor and the mounting face of the carried motor are at an angle of more than 30°.
The first piece lies in the output face, and the second piece lies in the mounting face.
The corner is on the line that the two faces share. Where the two axes are perpendicular, the corner is a right angle.
Each piece is a capsule, and the round ends of the two capsules form the corner.

The rod stays straight in three cases: it ends at a foot, the turn makes it more than 1.5 times as long, or a piece is shorter than the radius of the rod.

| Robot | Rods with a corner |
| --- | --- |
| `asimpledog` | 12 |
| `g1` | 10 |
| `anymal_b`, `anymal_c` | 4 |
| `tron1` | 2 |
| `go2`, `b2`, `spot`, `mini_cheetah`, `ur5e` | 0 |

## Curved rods

The rod of a link is straight. With `bulge` in the shape, the rod is a circular arc between the same two end points.

`bulge` is the height of the arc above the straight line, divided by half the length of that line.
The value 0 gives a straight rod and 1 gives a half circle. A negative value bends the rod to the other side.
The value must be between -1 and 1.
This is the bulge of a DXF polyline: the tangent of a quarter of the angle that the arc spans.

```yaml
params:
  shank_bulge: {value: 0.2, min: -0.6, max: 0.6, step: 0.01, unit: "", desc: Bulge of the shank rod}
```

```yaml
link:
  name: shank
  shape: {type: auto, bulge: shank_bulge}
```

| Field | Content |
| --- | --- |
| `bulge` | A number or an expression of parameters. |
| `bulge_dir` | The side to which a positive bulge bends the rod: a vector in the link frame. Optional. |
| `bulge_angle` | The angle in degrees by which that side is turned about the rod. Optional, the default is 0. |

Without `bulge_dir`, the rod bends in the plane that is perpendicular to the axis of the motor that drives the link.
If the rod runs along that axis, the package uses the axis of the motor at the far end of the rod.
A leg thus bends in the plane in which it swings. A mirrored copy of a link bends to the mirrored side.

`bulge_angle` turns the bend about the straight line between the two ends of the rod.

| `bulge_angle` | The rod bends |
| --- | --- |
| 0 | in the plane in which the leg swings |
| 90 | at a right angle to that plane |
| 180 | to the opposite side, like a negative `bulge` |

A positive angle turns the bend clockwise, seen from the driving motor towards the far end of the rod.
A mirrored copy of a link turns the other way, so a left leg and a right leg stay mirror images.

The bulge applies to the rods of the shapes `auto` and `ball_rod` and to the rods of the styles `bone` and `line`.
In a rod with a corner, the piece after the corner bends.
In the style `bent`, it applies to the rod that ends at a foot.
An L-shaped plate does not change.
In the MJCF, the URDF and the viewer, a curved rod is 8 straight pieces.
In Fusion it is one swept body along the arc, and it follows `bulge` and `bulge_angle` like each other parameter.
If the shape of the robot file is a rod, its mass increases with the length of the arc.

`asimpledog` has the parameters `thigh_bulge`, `shank_bulge`, `thigh_bulge_angle` and `shank_bulge_angle`:

```python
from robot_bones import Design

Design.load("asimpledog").set(thigh_bulge=0.2, shank_bulge=-0.15, shank_bulge_angle=90).save("out")
```

(contact)=
## Contact

The shapes in the viewer are the contact shapes. The simulation in the viewer, the MJCF and the URDF use the same ones.

| Part | Contact |
| --- | --- |
| Trunk | ground |
| Motor: body, back and adapter disc | ground |
| Motor: output flange | ground, or none under an adapter disc |
| Motor: cable outlet and direction marks | none |
| Link: each piece of a rod, each plate | ground |
| Link: clear ball | none |
| Foot | ground and every other foot |
| Phone: body | ground |
| Phone: lenses | none |
| [Skin](robots.md) | none |

- A part with ground contact touches the floor and the terrain. In the MJCF it has `contype="2"` and `conaffinity="0"`.
- A part without contact has `contype="0"` and `conaffinity="0"`.
- A foot has the MuJoCo defaults: `contype` and `conaffinity` are 1. The floor and the terrain have `conaffinity="3"`.
- The parts of a robot pass through each other. Thus a rod can cross a motor or a clear ball.
- On the RobStride 06 of `asimpledog`, the cable outlet reaches 7.8 mm beyond the cylinder of the body.
- A robot with `floating: false` has no contact shapes.

The Scene tab of the viewer has the switch "Contact shapes only". It hides each shape without contact.

| Option | Effect |
| --- | --- |
| `ground_contact: false` | Only the feet have contact. |
| `collide_links: true` | Each contact shape collides with the ground and with each other part of the robot. |

`asimpledog` has 82 contact shapes: the trunk, the body of the phone, 48 motor cylinders, 28 rod pieces and 4 feet.
