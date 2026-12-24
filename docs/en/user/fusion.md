# Autodesk Fusion

The package builds a robot in Fusion as a parametric design, and it reads the values of a design back.

The robot file is the source. The MJCF for learning and the design in Fusion are both written from it.
After each build, the key points and the frames in Fusion are compared with MuJoCo.

## From a robot file to a design

1. Write the script folder. The robot is a name of the library or the path of a [robot file](robot-files.md):

   ```bash
   bones to-fusion asimpledog -o fusion
   ```

2. In Fusion, open **Utilities > Add-Ins > Scripts and Add-Ins**, select **+**, then **Script or add-in from device**, and select the folder `fusion/asimpledog_build`.
3. Run the script. It builds the robot in a new design and shows the largest distance from MuJoCo.

![asimpledog in Fusion at four stages of the build](../../img/fusion-build.jpg)

The picture shows `asimpledog` in Fusion 2707: the trunk, the first leg, three legs and the finished design. The build of the mechanism takes about 85 s.

There are two ways to build:

- an add-in in Fusion, which builds a robot from its robot file with one command;
- two script folders, which Fusion runs on a computer without this package.

## The add-in

```bash
bones fusion-addin
```

```text
~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/Bones: the Fusion add-in, set to call /path/to/.venv/bin/python
```

The command writes the folder `Bones` into the add-in folder of Fusion.

1. In Fusion, open **Utilities > Add-Ins > Scripts and Add-Ins**.
2. On the tab **Add-Ins**, select **Bones**, then **Run**. Fusion then starts the add-in each time it starts.

The add-in puts two commands into **Utilities > Add-Ins**.

| Command | What it does |
| --- | --- |
| **Build robot from YAML** | Builds a robot in a new design from a robot file. |
| **Export parameter table** | Writes the user parameters and the key points of each configuration row to a JSON file. |

**Build robot from YAML** shows a dialog with these fields:

| Field | Content |
| --- | --- |
| Robot file or name | The path of a [robot file](robot-files.md), or the name of a robot of the library, for example `asimpledog`. |
| Choose a file | Opens a file dialog and fills the field above. |
| Link style | The [link style](links.md) to draw. The first entry keeps the style of the robot file. |
| Presets as configuration rows | Adds each preset of the robot file as a row of the Configurations table. |

The Python of Fusion has no NumPy and no MuJoCo.
Thus the add-in calls the Python that ran `bones fusion-addin`. That Python reads the robot file and writes the part list.
Run `bones fusion-addin` again after you move the environment or update the package.

| Option | Meaning |
| --- | --- |
| `--dir FOLDER` | Write the folder `Bones` into this folder. |
| `--python PATH` | The Python that the add-in calls. |

## The script folders

```bash
bones to-fusion asimpledog --variants 3 -o fusion
```

```text
fusion/asimpledog_build: 17 links, 16 joints, 30 parameters, 13 configuration rows
fusion/robot_export: writes a design's parameters and key points to a file for 'from-fusion'
```

In Python:

```python
from robot_bones import Design

dog = Design.load("asimpledog")
dog.to_fusion("fusion", variants=dog.sample(3, spread=0.25, seed=0))
```

Each folder holds a script, its manifest and a copy of the builder. Thus Fusion can run it on a computer without this package.

| Option | Meaning |
| --- | --- |
| `--set NAME=VALUE`, `--preset NAME` | The design to build. |
| `--variants N`, `--spread`, `--seed`, `--only` | Add N sampled variants as configuration rows. |
| `--no-presets` | Do not add the presets of the robot file as rows. |
| `--link-style NAME` | The [link style](links.md) to draw. |
| `--plan FILE` | Write only the part list to FILE. The add-in uses this option. |

To run a script folder:

1. In Fusion, open **Utilities > Add-Ins > Scripts and Add-Ins**.
2. Select **+**, then **Script or add-in from device**, and select the folder `asimpledog_build`.
3. Run the script. A progress bar shows the joints that are done. You can cancel and run the script again to continue.

## The design in Fusion

For an upright view, set the default modelling orientation of Fusion to Z up.

The add-in and the build script open a new design and make:

- one user parameter for each parameter of the robot file and each motor dimension, for example `thigh_len` and `rs06_d_body`;
- one angle parameter `q_<joint>` for each joint;
- one component for each motor type and one for each link, with the [key points](motors.md) as construction points;
- in each link, its [frames](#fusion-frames) as joint origins;
- for each joint a revolute joint whose angle is `q_<joint>`;
- one component for a [phone](sensors-terrain.md) on a link, with the frames of its cameras;
- one row of the Configurations table for the home pose, the zero pose, each preset and each variant.

Each length in the design is an expression of the user parameters. When you change `thigh_len` in Fusion, the design follows.

A link has the same solids as in MuJoCo: balls, boxes, cylinders and rods.
A rod has a ball of its radius about each end, like the capsule in MuJoCo, so the two pieces of a right-angle rod meet in a round corner.
A rod that bends is one swept body:

- a rod with a [bulge](links.md) follows a circular arc;
- a rod of the style `bent` has straight legs and rounded corners. It is L-shaped, or Z-shaped between two parallel faces.

The points and the corner radii of these rods are expressions too.
Thus the rods follow `shank_bulge`, `shank_bulge_angle` and the lengths.

(fusion-frames)=
### Frames

Each link holds its frames as joint origins, and so does a phone. A frame has the name it has in the MJCF.
Thus a frame in Fusion and the body, site or geom of that name in MuJoCo are the same frame.

| Joint origin | Frame | In the MJCF |
| --- | --- | --- |
| `<link>`, for example `trunk` or `FL_thigh` | The frame of the link. The frame of the base is the frame of the robot. | body |
| `imu` | The IMU, in the base. | site |
| `<joint>_mount` | Centre of the mounting face of the motor, in the link that carries the motor. The z axis is the motor axis and points to the output. The x axis points to the cable outlet. | site |
| `<joint>_back` | Centre of the back of the motor, with the same axes. | site |
| `<joint>_out` | Centre of the output face, in the link that the joint turns. | site |
| `<link>_foot` | Centre of the foot ball, with the axes of the link. | geom |
| `phone_device`, `phone_imu`, `phone_magsafe`, `phone_cam_main_optical` and the frames of the other three cameras | The frames of a [phone](sensors-terrain.md), in the component of the phone. `phone` is the name of the mount in the robot file. | site |

`asimpledog` has 77 frames: 17 links, the IMU, three for each of the 16 motors, 4 feet, and 7 on the phone.

![The frames of the left front leg of asimpledog in Fusion, with their names](../../img/fusion-frames.jpg)

After the build, the frame of the base, the frames of the feet and the frame of the main camera are in view.
The other frames are in the browser, in the folder **Joint Origins** of their link or of the phone. The eye beside a frame shows it.

To place a part on a frame, select the joint origin as a snap of the **Joint** command.
The position of a frame is an expression of the user parameters, like the solids.

The phone is a component of its own. A joint holds it on its link at the angle `phone_pitch`.
When you change `phone_pitch` in Fusion, the phone and the frames of its cameras turn about the centre of the phone, as in MuJoCo.

![The phone on the trunk of asimpledog in Fusion, with its frames](../../img/fusion-phone.jpg)

In a design that an earlier version of the package built, run the build again. It adds the frames and the phone.

### The comparison with MuJoCo

At the end, the build compares each solid with the part list.
Then it activates each configuration row and compares the key points and the frames with MuJoCo:

```text
key points: largest distance from MuJoCo 0.00000 mm over 10 configuration rows
frames: 77 in each row, largest distance 0.00000 mm, largest angle 0.00000 deg
```

The build does not save the design. Save it yourself.

## Read values back from Fusion

1. In Fusion, run the command **Export parameter table**, or run the script in the folder `robot_export`. It asks for a file name and writes a JSON file.
2. Read the file:

```bash
bones from-fusion asimpledog_fusion.json --all -o from_fusion
```

For each configuration row, the command:

- finds the parameter values, motor dimensions and joint angles that differ from the robot file;
- writes the MJCF of that design;
- prints the largest distance between the key points of Fusion and of MuJoCo.

The command returns exit code 1 if a distance is larger than `--tol` (default 0.01 mm).

A design that the add-in built keeps the path of its robot file, and `from-fusion` reads that file.
`--robot` selects a different robot, by name or by file.

In Python:

```python
design = Design.from_fusion("asimpledog_fusion.json", row="home")
print(design.overrides, design.motor_overrides, design.joint_overrides)
```

`from-fusion` reads user parameters and key points.
A parameter in which you typed a number over a formula comes back as a fixed value with a note.

## Results in Fusion

| Robot | Result in Fusion 2707 on macOS |
| --- | --- |
| `motor_demo` (one RS06) | Key points agree to 0 mm. |
| `asimpledog` without its phone | 85 s. 10 rows, 52 key points and 70 frames in each row, largest distance 0.00000 mm, largest angle of a frame 0.00000°. The 28 rods have round ends in every row. Changes to a motor diameter, a flange height, a knee angle and the shank length came back correctly. |
| `asimpledog`, built again in a design without frames | 15 s. The build added the parameter `hip_rotation` and the 70 frames. All 10 rows agree with MuJoCo as above. |
| `asimpledog`, built again in that design for the phone | 53 s. The build added the phone and its 7 frames. 10 rows, 52 key points and 77 frames in each row, largest distance 0.00000 mm, largest angle 0.00000°. With `phone_pitch` at 40° and at -10° in Fusion, the frame of the main camera is where MuJoCo has it. |
| `asimpledog` with curved thighs and shanks | 28 s for 2 rows. 44 solids agree with the part list. The rods followed changes to `shank_bulge`, `shank_bulge_angle` and `shank_len` in Fusion. |
| `asimpledog` in the style `bent` | 56 solids agree with the part list, largest distance of the key points 0.00000 mm. The L-shaped rods followed changes to `thigh_len`, `knee_y`, `hip_offset` and `haa_back`. |
| A robot file that extends `asimpledog`, built by the add-in | 30 s. The part list took 0.8 s. Changes to `thigh_len` and `shank_bulge_angle` came back through **Export parameter table** and `from-fusion`. |
| `g1` (29 joints, tilted axes) | 89 key points, largest distance 0.00001 mm. The build takes about 6 minutes. |

Near the end of the G1 build, one joint takes 10 s to 20 s.
