# Installation

## Requirements

- Python 3.11 or later.
- MuJoCo 4.2 or later. The installation gets it from PyPI.
- Node.js 22 or later, only for the scripts in `tools/` and for the simulation tests.
- Autodesk Fusion, only if you want the robot as a Fusion design.

## Install from PyPI

```bash
python3 -m pip install robot-bones
```

The package is not on PyPI before its first release. Until then, install it from the source.

To use the MCP server for AI agents, install the extra:

```bash
python3 -m pip install "robot-bones[mcp]"
```

## Install from the source

Use [uv](https://docs.astral.sh/uv/) to make the environment.

```bash
git clone https://github.com/ASimpleDog/robot_builder.git
cd robot_builder
uv sync
```

`uv sync` installs the package in editable mode and the development tools.

## Make sure that the installation is correct

```bash
bones list
```

The command prints one line for each robot, with the number of joints and the mass:

```text
asimpledog              16 DoF    15.70 kg  ASimpleDog
go2                     12 DoF    15.21 kg  Unitree Go2
```

If you installed from the source, put `uv run` before each command: `uv run bones list`.
