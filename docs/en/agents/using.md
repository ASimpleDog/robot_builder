# Use the package

This page is for an agent that uses the package for a user.

## Install

```bash
python3 -m pip install "robot-bones[mcp]"
```

The package needs Python 3.11 or later. In a checkout of the repository, run `uv sync` and put `uv run` before each command.

## Entry points

- Python: `from robot_bones import Design, RobotSpec, write_designs`
- Command line: `bones`, or `python -m robot_bones`
- MCP server: `bones mcp`

## MCP server

The server uses standard input and output. Add it to the MCP configuration of your client:

```json
{
  "mcpServers": {
    "bones": {"command": "bones", "args": ["mcp"]}
  }
}
```

| Tool | Result |
| --- | --- |
| `list_docs`, `search_docs`, `read_doc` | The documentation pages in `en` or `zh`. Start with `read_doc("agents/using")`. |
| `python_api` | Signature and docstring of a public Python object, for example `Design.sample`. |
| `list_robots`, `describe_robot` | The robots, and the parameters, motors, joints and presets of one robot. |
| `find_motors` | The motors of the library that meet conditions such as `tau_peak >= 20`. |
| `build_robot` | Writes MJCF, URDF and the actuator table of one design. |
| `sample_designs` | Writes a batch of sampled designs with `params.csv`. |
| `fusion_scripts` | Writes the Fusion script folders. |
| `read_fusion_export` | Reads a Fusion export and compares the key points. |

The three tools that write files need `output_dir`. A relative path starts at the folder in which the server runs.

## Common calls

Build one robot with changed values:

```python
from robot_bones import Design

design = Design.load("asimpledog").set(thigh_len=220, shank_len=290)
paths = design.save("out")  # {"mjcf": ..., "urdf": ..., "actuators": ...}
```

Find the names that you can change:

```python
for p in Design.load("go2").parameters:
    print(p.name, p.value, p.min, p.max, p.unit, p.independent)
```

Write a batch:

```python
from robot_bones import Design, write_designs

base = Design.load("go2")
result = write_designs([base, *base.sample(32, spread=0.2, seed=0)], "batch")
```

Write a robot in code:

```python
from robot_bones import RobotSpec

spec = RobotSpec("one_leg")
spec.param("thigh", 200, min=120, max=300)
spec.motor("rs06")
trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90))
hip.link("thigh", foot={"pos": [0, 0, "-thigh"], "r": 18})
design = spec.design()
```

Write the Fusion scripts and read an export:

```bash
bones to-fusion asimpledog -o fusion
bones from-fusion asimpledog_fusion.json --all
```

## Inputs and outputs

- Lengths are in mm and angles in degrees in robot files, in `Design` methods and in the MCP tools.
- MJCF and URDF use metres and radians. `design.info` gives `mass` in kg and `base_height` in m.
- The frame is x forward, y left, z up.
- A robot is a built-in name from `bones list` or the path of a YAML file.
- A wrong name or a wrong robot file raises `robot_bones.SpecError`. The command line returns exit code 2.
- `Design` methods return new designs. They do not change the design that you call them on.
- `save` and `write_designs` replace files of the same name.

## Limits

- If a task needs a design in Fusion, write the script folders and tell the user to run them. The package cannot start Fusion.
- If `from-fusion` returns exit code 1, do not use the MJCF of that row. Report the key point and the distance.
- If a batch is for training, read `stand_ok` in `params.csv` and report how many designs fail the standing test.
- If you changed a parameter, build without a skin. The skin fits at the dimensions of the source robot.
- If `BONES_HOME` is not set, do not run `bones import`. Without the variable, the files go into the installed package.
- If the user did not ask to look at a robot, do not start `bones serve` or `Design.view()`. These calls do not return.
