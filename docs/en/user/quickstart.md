# Quick start

This page builds one robot, changes two lengths, writes the files and shows the result.

## Build a robot in Python

```python
from robot_bones import Design

dog = Design.load("asimpledog")
print(dog.info["ndof"], dog.info["mass"], dog.info["base_height"])
# 16 joints, 15.70 kg, trunk 0.365 m above the ground

longer = dog.set(thigh_len=220, shank_len=290)  # lengths in mm
paths = longer.save("out")
```

`save` writes three files into `out/`:

| File | Content |
| --- | --- |
| `asimpledog.xml` | The MuJoCo model (MJCF) with a floor, sensors and a keyframe for the home pose. |
| `asimpledog.urdf` | The same robot as URDF, made of primitive shapes. |
| `asimpledog.actuators.json` | Gains, limits, armature and home angle for each joint. |

`Design.load` takes the name of a built-in robot or the path of a robot file.
[Built-in robots](robots.md) lists the names.

## Do the same from the command line

```bash
bones build asimpledog --set thigh_len=220 --set shank_len=290 -o out/asimpledog.xml
bones urdf asimpledog --set thigh_len=220 --set shank_len=290 -o out/asimpledog.urdf
```

## Look at the robot

```bash
bones serve --open
```

The command starts the [web viewer](viewer.md) at `http://127.0.0.1:8765` and opens the browser.
To show a design from Python, call `longer.view()`.

## Write a batch of designs

```python
from robot_bones import Design, write_designs

dog = Design.load("asimpledog")
batch = [dog, *dog.sample(16, spread=0.25, seed=0)]
write_designs(batch, "batch")
```

`batch/` then holds 17 models and `params.csv` with one row for each design.
[Build robots in Python](python.md) explains the columns.

## Next steps

- [Build robots in Python](python.md): change values, write batches, read results.
- [Robot files](robot-files.md): write your own robot.
- [Autodesk Fusion](fusion.md): build the same robot in Fusion.
