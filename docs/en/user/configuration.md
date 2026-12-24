# Commands and settings

## Commands

Each command has `--help`. The commands that take a robot accept `--set NAME=VALUE` (more than one is possible) and `--preset NAME`.

| Command | Result |
| --- | --- |
| `bones list` | The robots with number of joints and mass. |
| `bones build ROBOT -o FILE` | The MJCF. Options: `--skin`, `--terrain TYPE`, `--difficulty`, `--seed`. |
| `bones urdf ROBOT -o FILE` | The URDF and the actuator table. `--isaaclab` adds the Isaac Lab module. |
| `bones keypoints ROBOT` | The key points in mm. `--json` prints JSON. |
| `bones dataset ROBOT -n N -o FOLDER` | A batch of N sampled variants. Options: `--spread`, `--seed`, `--only`, `--no-urdf`. |
| `bones designmap ROBOT -o FILE` | A grid of designs over two parameters. Options: `--x`, `--y`, `-n`, `--spread`. |
| `bones to-fusion ROBOT -o FOLDER` | The Fusion script folders. See [Autodesk Fusion](fusion.md). |
| `bones from-fusion FILE` | The values and the MJCF of a Fusion export. |
| `bones import XML NAME` | A robot file from a MuJoCo model. |
| `bones check [ROBOT]` | Build each robot and report errors. |
| `bones serve` | The [web viewer](viewer.md). Options: `--host`, `--port`, `--open`. |
| `bones view ROBOT` | Build and open in MuJoCo Studio. |
| `bones static FOLDER` | A copy of the viewer as static files. With `--python DIR` the copy builds robots in the browser, see [A page without a server](viewer.md). |
| `bones mcp` | The MCP server for AI agents. See the [agent guide](../agents/using.md). |

A command returns exit code 2 when a robot file has an error. The message names the robot, the entry and the problem.

`python -m robot_bones` is the same program as `bones`.

## Your own robots, motors and skins

Set the environment variable `BONES_HOME` to a folder of your own:

```bash
export BONES_HOME=~/robots-work
```

The package then reads these folders before its built-in library:

| Folder | Content |
| --- | --- |
| `$BONES_HOME/robots/` | Robot files, `<name>.yaml`. |
| `$BONES_HOME/motors/` | Motor files, `<name>.yaml`. |
| `$BONES_HOME/skins/` | Skin packs, `<name>.rgsk`. |
| `$BONES_HOME/motor_skins/` | Meshes of motor models, `<name>.rgsk`. See [motors](motors.md). |
| `$BONES_HOME/phones/` | Phone models written by iMuninn, `<name>.xml`. See [sensors and terrain](sensors-terrain.md). |

- A file in your folder replaces a built-in file of the same name.
- `bones import` and the save button of the viewer write to your folder.

:::{admonition} Without the variable, new files go into the installed package
:class: warning

If `BONES_HOME` is not set, the save button of the viewer and `bones import` write into the library folder of the package.
A new installation of the package can remove these files. Set the variable before you save a robot.
:::

## Default folders

Commands that write files without `-o` use `build/` in the current folder, for example `build/fusion/` and `build/dataset/<robot>/`.
