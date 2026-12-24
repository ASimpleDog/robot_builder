# Web viewer

The viewer is a web page that shows a robot, lets you change values and runs a simulation in the browser.
Use it to look at a design. To make many designs, use [Python](python.md).

```bash
bones serve --open
```

The page opens at `http://127.0.0.1:8765`. Use `--port` for a different port.
From Python, `design.view()` opens the viewer with one design.

## Language

The page is in English or in Chinese. It starts in the language of the browser.
The button at the right end of the top bar changes the language, and the page keeps the choice for the next visit.
`?lang=en` or `?lang=zh` in the address selects a language directly.

The robot files are in English. A robot file can give Chinese texts in a `zh` block, see [Robot files](robot-files.md).

## Layout

| Part | Content |
| --- | --- |
| Top bar | The page tabs **Robots** and **Actuators**, the three views, the tour, the **Export** menu, **Open in MuJoCo Studio** and the language button. **Actuators** opens the [motor library](#motor-library). |
| Robot list (left) | **My robots** at the top: one card for each robot of your own, and **New**. Under **Start from a robot**: one card for each robot of the library, with a picture and the name. A robot that has a skin is shown in its skin. The arrow at the top folds the list to a strip of pictures and unfolds it. The list starts folded. |
| 3D view (middle) | Drag to turn, scroll to zoom. Select a motor to see its three key points. The box at the lower left shows the name of your robot, the robot it is based on, mass, degrees of freedom, base height and the number of motors. |
| Panel (right) | The settings of the current view. The arrow at the top folds the panel. A round **?** opens the explanation of the setting above it. |

## Your own robot

The page opens on a robot of your own. It starts as a copy of `asimpledog`.

| To | Do this |
| --- | --- |
| Change the robot | Move a slider in the Parameters tab, or select another motor in the Motors tab. The robot is built again after each change. |
| Name it | Select the name in the box at the lower left and type a new one. |
| Start another one | **New** in the robot list adds a card with another copy of `asimpledog` and keeps the robot in view as a card too. A card under **Start from a robot** starts a copy of that robot. |
| Find it again | The page keeps each robot that you changed, named or made with **New** in the storage of the browser, with a picture. **My robots** lists them, and the next visit opens the last one. The × on a card deletes the robot at the second press. |
| Send it to someone | **Share** in the top bar copies the address of the page. The address holds the base robot, the changed values, the motors and the name. The link opens the same robot in any browser, and that browser adds it to its own list. |

The Variants view samples around your robot, and the design map has your robot in its middle cell.

## Views

| View | Content |
| --- | --- |
| Edit | Sliders for the parameters and the motor dimensions. The model updates after each change. Joint sliders move the robot. |
| Lineup | All robots at the same scale. A slider changes between the parametric shapes and the vendor skins. |
| Variants | A sampled batch near the current values. Select a variant to load its values into the Edit view. This view also has the presets side by side and the design map. |

The Edit view has five tabs:

| Tab | Content |
| --- | --- |
| Parameters | One slider for each parameter of the robot file, in the groups of the file. Select a group title to fold or unfold the group. **Names and formulas** shows the name of each parameter in the robot file and the formula of each derived parameter. |
| Motors | The six dimensions and the properties of each motor of the robot, and the motor library. |
| Joints | The presets and one slider for each joint. |
| Simulation | The controls of the simulation in the browser. |
| Scene | What the view shows, terrain and the phone camera. |

The motor library in the Motors tab lists the motors of `library/motors/`. Two fields filter the list by peak torque and by mass.
Select a row to use that motor in place of the current one. The robot is built again with the new motor.

The **Export** menu saves a picture of the view, the MJCF, the URDF or the robot file as YAML.
The files take the name of your robot: a robot named `Long Legs` gives `long_legs.yaml`, with `name: long_legs` and `label: Long Legs` in the file.
A name without Latin letters or digits gives `my_asimpledog`. [Python](python.md) and `bones build` read the robot file.
Its last entry, **Save robot file**, asks for a name and writes a robot file with the current values.
The file goes to `$BONES_HOME/robots/`. When the variable is not set, it goes to the built-in library, and a save under the name of a built-in robot replaces that file.

The Scene tab has a switch for each of these: motors, links, outlines, the key points with the motor centre lines, the motor frames, the picture of the phone camera and its view cone.
The last four are off when the page opens.
The switch "Contact shapes only" hides each shape that does not collide, such as the clear balls. See [contact](#contact).
The page draws links in the style of the robot file. See [links](links.md).

**Tour** shows eight stations in sequence: motor, links and trunk, presets, benchmark robots, sensors and terrain, simulation, trot of all quadrupeds, design map.

## Simulation in the browser

**Run physics** in the Edit view runs the exported MJCF with the MuJoCo WebAssembly build, at a 2 ms step.

- Keys: W/S or the up and down arrows drive forward and back. A/D or the left and right arrows turn. Space pushes the robot. R resets.
- The panel shows base height, tilt, speed, the normal force at each foot and the torque of each joint as a fraction of the peak torque.
- With a terrain selected, the simulation uses the same height field.

### Record the joints

**Start recording** in the Simulation tab records the run at 100 rows a second. **Stop recording** shows one row for each joint: the torque over time, the largest torque and the root-mean-square torque in N·m.
**Download CSV** saves the recording. Each row has:

| Columns | Content |
| --- | --- |
| `time_s` | Simulation time. |
| `<joint>_torque_Nm` | Torque of the actuator at the joint. |
| `<joint>_angle_rad`, `<joint>_speed_rad_s` | Joint angle and joint speed. |
| `<link>_touch_force_N` | Normal force on the foot. A value of 0 means that the foot is in the air. |
| `base_x_m`, `base_y_m`, `base_z_m` | Position of the base. |

A recording holds 10 minutes at most.

Without the page:

```bash
bones build asimpledog -o out/asimpledog.xml
node tools/trot_log.mjs out/asimpledog.xml out/trot.csv 0.4 8
```

The second command needs the repository and Node.js. The robot trots at 0.4 m/s for 8 s. The command writes the CSV and prints the table of the joints.

### Gait

The gait for quadrupeds is a trot from a hand-written controller in `web/sim.js`. It has two layers:

1. Position layer. Each foot follows a stance and swing path in the base frame. Inverse kinematics gives the joint targets. The touchdown point moves with the speed error.
2. Force layer. Each stance leg adds the torques that carry the weight, level the base and damp horizontal motion. The torques become offsets on the position targets.

All designs run this one controller, so a result compares designs under the same controller.

- Bipeds, the humanoid and the arm hang by their base and hold their joint targets.
- The page selects a servo stiffness multiple for each robot, 2 to 8 times the exported gains. The exported MJCF has the 1× gains.
- On terrain, the trot reads the height field. It walks on rough ground, waves, slopes, stairs and boxes.
- The benchmark robots use motors sized from their peak torque. A ranking of these robots compares geometry and mass distribution.

## Design map

The design map in the Variants view puts two parameters on a grid, N steps each.
Each design trots with the same gait, command and stiffness multiple. The cells show cost of transport, torque use, sway or distance. A design that falls is grey.

Without the page:

```bash
bones designmap asimpledog --x thigh_len --y shank_len -n 7 --spread 0.3 -o designmap.json
node tools/design_map.mjs designmap.json 0.4 8
```

The second command needs the repository and Node.js. It runs each design at 0.4 m/s for 8 s and prints one table for each measure.

(motor-library)=
## The motor library

**Actuators** in the top bar opens a second page, `http://localhost:8765/motors.html`. **Robots** on that page leads back.

| Part | Content |
| --- | --- |
| Filters | Text for the model or the vendor, the smallest peak torque, the largest mass and the largest diameter. The list can be sorted by peak torque, mass, torque density, diameter, length or no-load speed. |
| Cards | One card for each [motor file](motors.md), with its peak torque, mass, diameter and length. All pictures have the same scale. |
| Sheet (right) | The selected motor: a 3D view to turn, a side view with the six dimensions and the three key points, the values the model uses, the data-sheet values, the line for a robot file and the robots that use the motor. In the 3D view, **Simplified**, **Both** and **Real** choose what the view and the cards draw: the cylinders, the cylinders as clear shells over the maker's model, or the maker's model alone. |

The address of a motor is the page address with its name, for example `motors.html#rs06`.
A motor file in `$BONES_HOME/motors/` is listed with the others.

## A page without a server

```bash
bones static public/
bones static public/ --python pyodide/
```

Both commands write the viewer and the motor library as static files, for any web server.

The first copy shows the robots of the library, moves their joints and runs the simulation. It has no Python behind it, so it cannot change a parameter.
It holds prebuilt variants for `asimpledog`, `go2`, `spot` and `g1`.

The second copy builds robots as well. It runs this package in the browser with [Pyodide](https://pyodide.org), and the MuJoCo WebAssembly build of the page compiles the model.
The page fetches Python at the first change, about 10 MB, and then builds a robot in about 0.2 s.
`pyodide/` is a folder with the Pyodide runtime and three wheels. [The project site](../developer/site.md) lists the files, and its build downloads them.

| | `bones serve` | `bones static --python` | `bones static` |
| --- | --- | --- | --- |
| Change parameters and motors, keep robots of your own | yes | yes | no |
| Variants and design map | of the robot on the screen | of the robot on the screen | prebuilt |
| **Export** menu | yes | picture, MJCF, URDF, robot file | no |
| **Save robot file**, **Open in MuJoCo Studio** | yes | no | no |

## MuJoCo's own viewer

```bash
bones view spot --skin
```

The command builds the model and opens it in MuJoCo Studio, the viewer that comes with MuJoCo 4.
