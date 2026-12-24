# Design and architecture

## The idea

The package is for mechanism design, not for mechanical design.
It answers one question: if the lengths, the motor positions or the motors change, what robot do you get?
Thus a robot is made of primitive shapes only, and each dimension is a parameter that code can change.

The purpose is to make many robots that differ in their mechanism and to give them to a learning pipeline.

## From a robot file to the outputs

```text
robot file (YAML)  or  RobotSpec (Python)
            |
            v
      spec dictionary ----- values of a Design: parameters, motors, joints, preset, options
            |
            v  spec.resolve
       Robot: links, joints, motors, shapes, masses (mm, degrees)
            |
   +--------+-----------+----------------+
   v                    v                v
mjcf.build         fusion.fusion_plan   scene.make_scene
MuJoCo model       part list (JSON)     data for the web viewer
   |                    |
   v                    v
MJCF, URDF,        Fusion script folders
actuator table,
batches, Isaac Lab
```

All outputs come from the same resolved `Robot`. No output is the source of a different output,
except the URDF: `urdf.to_urdf` reads the compiled MuJoCo model, so that both files hold the same masses and axes.

## Modules

| Module | Content |
| --- | --- |
| `spec.py` | Reads a robot file, evaluates formulas, expands templates and returns a `Robot`. Finds the library folders. |
| `expr.py` | The formulas: arithmetic and a fixed list of functions, parsed with `ast`. |
| `motors.py` | The motor: six dimensions, properties, the adapter disc of a robot, and the sizing from a peak torque. |
| `catalog.py` | The library of motors and robots: list, load and find by conditions. |
| `texts.py` | The Chinese texts of a robot file: its `zh` block, the importer's sentences and the standard group names. |
| `shapes.py` | Link shapes with mass and inertia, link styles, and the primitives of a motor. |
| `mjcf.py` | Builds the MuJoCo model with `mujoco.MjSpec`: bodies, joints, actuators, sites, sensors, keyframe. |
| `urdf.py` | Writes URDF and the actuator table from a compiled model. |
| `isaaclab.py` | Writes the Isaac Lab configuration module as text. |
| `design.py` | `Design`, the Python entry point, and `write_designs`. |
| `compose.py` | `RobotSpec`, `LinkSpec` and `JointSpec`: a robot file written in Python. |
| `variations.py`, `dataset.py` | Sampling, grids, batches and the standing test. |
| `terrain.py`, `accessories.py` | Height fields and the phone. |
| `importer.py`, `skins.py` | Make a robot file and a skin from an existing MuJoCo model. |
| `fusion/plan.py` | The part list for Fusion: each length as an expression of the parameters. |
| `fusion/builder.py` | Runs in Fusion. Builds the design from a part list, checks it and exports values. |
| `fusion/package.py`, `fusion/pull.py` | Write the script folders and the add-in folder; read an export back. |
| `fusion/templates/` | The build script, the export script and the add-in. Fusion runs copies of them. |
| `server.py`, `scene.py`, `static_site.py`, `web/` | The web viewer and its static copy. |
| `mujoco_web.py` | Takes the place of `mujoco` where the package runs in a browser: the part of the API that the package calls, on top of the MuJoCo WebAssembly build. See [The project site](site.md). |
| `mcp_server.py` | The MCP server and the functions behind its tools. |
| `cli.py` | The `bones` command. |

## Decisions and their reasons

### Primitive shapes only

A motor is three cylinders, a link is a ball and a rod, an L-shaped plate or a box.
The same description then works in MuJoCo, in URDF and in Fusion, and a parameter change cannot make a shape that fails to build.

### The origin of a motor is the centre of its mounting face

This face is where the motor bolts to the fixed part,
so it is the datum a designer uses in CAD. The output face is `h_flange` above it.

### Link frames are parallel to the base frame at the zero pose

A position in a robot file is then an offset
along the axes of the robot. Nobody has to compute a rotation to write a robot file.

### Shape and style are separate

The shape in the robot file gives mass and inertia. The style is the drawing.
`mjcf.build` computes the inertial values from the shapes and writes them into the model, so a different style does not change the dynamics.

### Parts do not collide with each other

The first purpose is the mechanism. Balls and rods can overlap motors,
which keeps every sampled design valid. Only the ground contact is real.

### A design is a value

`Design` methods return new designs. A batch is a list, and no design changes when you make the next one.

### Fusion follows parameters

`fusion_plan` resolves the robot one time for each parameter with that parameter changed a little.
The slopes give each length as a weighted sum of parameters, which becomes a Fusion expression.
The radius of the ball around a motor is a Fusion parameter too, and a sum can contain it.
A length that is not such a sum becomes a plain number and is counted under `numeric`.

A rod that bends is one entry of the part list: the five points of an arc, or the corners and corner radii of an L or a Z.
`shapes.py` attaches this entry to the capsules that MuJoCo gets, so the two sides come from the same numbers.

### The Fusion builder has no dependencies

`fusion/builder.py` uses the standard library and Fusion's `adsk` modules.
A script folder holds a copy, so the folder runs on a computer that does not have this package.
The builder compares each solid and each key point with the part list. A build that stops can continue: each finished part carries a mark, and the next run skips it.

### Only values come back from Fusion

The export holds user parameters and key points. The robot file stays the source of the structure.
This keeps the two sides equal: a design that someone edits by hand in Fusion has no description that MuJoCo can use.

### Benchmark robots keep their axes, masses and centres of mass

The importer takes joint axes, limits, and the mass and centre of mass of each link from a public model
and replaces actuators and links with parametric ones. Every motor stays on its joint: a robot file describes joints,
motors and links, and no drive between a motor and a joint. The importer slides each motor along its axis and centres
the structure of each link until the link has the centre of mass of the source link.
The result is a robot with parameters that starts at the dimensions of the real robot.

### The viewer has no build step

`web/` is plain JavaScript modules with a bundled three.js and the MuJoCo WebAssembly build.
`web/sim.js` also runs in Node.js, so the tests and the tools use the same simulation code as the page.

The page has two languages. A text in `app.js` or `viewer.js` is written in Chinese inside `tr('...')` or a `` tr`...` `` template, and `web/i18n.js` holds its English text under the Chinese text as the key.
A template names its values `{0}`, `{1}` in the English text. Texts in `index.html` carry their English in `data-en` attributes.
`tests/test_i18n.py` fails when a text has no English entry.
