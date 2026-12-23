<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/design/icons/bones-wordmark-dark.svg">
  <img src="docs/design/icons/bones-wordmark-light.svg" alt="Bones" width="175">
</picture>

# Bones

[中文](README.zh-CN.md)

Bones describes a robot by its mechanism: where each motor sits, where each axis points and how long each link is.
A motor is three coaxial cylinders. A link is a ball and a rod, an L-shaped plate or a box. Each dimension is a parameter.

From one description, the package writes:

- a MuJoCo model (MJCF) and a URDF with an actuator table;
- batches of designs with different dimensions, for learning experiments;
- scripts that build the same robot in Autodesk Fusion, with the same parameters.

The package has a library of motors and robots. You can take an entry by its name, find entries by conditions such as peak torque or number of joints, or make new ones from parameters.

You make and change robots in Python or in a YAML file. The web viewer shows the result.

## Install

You need Python 3.11 or later and [uv](https://docs.astral.sh/uv/).

```bash
git clone https://github.com/ASimpleDog/robot_builder.git
cd robot_builder
uv sync
uv run bones list
```

The last command prints the 11 built-in robots with the number of joints and the mass of each.
The package is not on PyPI before its first release.

## Python

```python
from robot_bones import Design, write_designs

dog = Design.load("asimpledog")
longer = dog.set(thigh_len=220, shank_len=290)  # lengths in mm
longer.save("out")  # MJCF, URDF and the actuator table

batch = [dog, *dog.sample(16, spread=0.25, seed=0)]
write_designs(batch, "batch")  # one model for each design, and params.csv
```

`RobotSpec` makes a new robot in code. `Design.to_fusion` writes the Fusion scripts, and `Design.from_fusion` reads the values back.

## Command line

```bash
uv run bones build asimpledog --set thigh_len=220 --set shank_len=290 -o out/long_dog.xml
uv run bones dataset asimpledog -n 16 --spread 0.25 --seed 0 -o batch
uv run bones to-fusion asimpledog --variants 3 -o fusion
uv run bones fusion-addin
uv run bones motors "tau_peak>=20" "mass<1"
uv run bones serve --open
```

## Built-in robots

| Name | Robot | Joints | Mass |
| --- | --- | --- | --- |
| `motor_demo` | One RS06 motor with an arm | 1 | 1.25 kg |
| `asimpledog` | ASimpleDog | 16 | 15.70 kg |
| `go2`, `b2` | Unitree Go2 and B2 | 12 | 15.21 kg, 83.50 kg |
| `anymal_b`, `anymal_c` | ANYbotics ANYmal B and C | 12 | 33.33 kg, 44.97 kg |
| `mini_cheetah` | MIT Mini Cheetah | 12 | 12.61 kg |
| `spot` | Boston Dynamics Spot | 12 | 50.34 kg |
| `tron1` | LimX Dynamics TRON 1 | 6 | 18.23 kg |
| `g1` | Unitree G1 | 29 | 37.65 kg |
| `ur5e` | Universal Robots UR5e | 6 | 21.00 kg |

The robots of other makers come from public MuJoCo models, with motors sized from the peak torque. [`NOTICE`](NOTICE) lists the sources.

## Documentation

The documentation is in [`docs/en`](docs/en/index.md) (English) and [`docs/zh`](docs/zh/index.md) (Chinese).

| To do this | Read |
| --- | --- |
| Build the first robot | [Quick start](docs/en/user/quickstart.md) |
| Make many designs for a learning experiment | [Build robots in Python](docs/en/user/python.md) |
| Write a robot of your own | [Robot files](docs/en/user/robot-files.md) |
| Build the robot in Fusion and read values back | [Autodesk Fusion](docs/en/user/fusion.md) |
| Change the package | [Developer guide](docs/en/developer/index.md) |
| Let an AI agent use or change the package | [`AGENTS.md`](AGENTS.md), [Agent guide](docs/en/agents/index.md) |

To build the site, run `uv run python docs/build_docs.py` and open `docs/build/html/index.html`.

## Status

This is version 0.1.0. [Status and roadmap](docs/en/developer/roadmap.md) lists what works and what comes next.

## License

Licensed under either of the [MIT license](LICENSE-MIT) or the [Apache License, Version 2.0](LICENSE-APACHE), at your option.
[`NOTICE`](NOTICE) lists the third-party files in this repository and their licenses.
