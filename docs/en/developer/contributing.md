# Contributing

## Set up

Install [uv](https://docs.astral.sh/uv/). Then run these commands in the repository root:

```bash
uv sync
uv run pre-commit install
```

`uv sync` installs the package and the `dev` dependency group into `.venv/`.
Install Node.js 22 or later to run the simulation tests.

## Check your change

```bash
uv run ruff check
uv run ruff format --check
uv run pytest
uv run python docs/build_docs.py --strict
```

All four commands must pass before you open a pull request. `uv run ruff format` formats the code.
The test suite takes about 40 s.

## Tests

| File | Content |
| --- | --- |
| `tests/test_generator.py` | Robot files, motors, shapes, MJCF, URDF, batches, Isaac Lab, importer, terrain. |
| `tests/test_design.py`, `tests/test_compose.py` | `Design`, `write_designs`, `RobotSpec` and the example scripts. |
| `tests/test_fusion.py` | The part list, the script folders and the return path, with an export made in Python. |
| `tests/test_sim.py` | Runs `tests/sim_*.mjs` in Node.js: standing, trot, terrain. |
| `tests/test_mcp.py` | The MCP tools, and one session over standard input and output. |
| `tests/test_docs.py` | The two documentation trees have the same pages. |

No test starts Fusion. After a change to `fusion/builder.py`, build `asimpledog` in Fusion and read the message of the script.

## Common changes

### Add a built-in robot

Put `<name>.yaml` in `src/robot_bones/library/robots/`. Run `uv run bones check <name>`.

### Add a motor

Put `<name>.yaml` in `src/robot_bones/library/motors/` with the eight dimensions and the properties.

### Add a link style

Add the name to `LINK_STYLES` and the drawing to `_styled` in `shapes.py`.
A style must not change mass or inertia: `mjcf.build` writes those from the shapes of the robot file.
If Fusion must draw the style, add it to `fusion/plan.py`.

### Add a command

Add a function `cmd_<name>` and a parser entry in `cli.py`. Describe it in `docs/*/user/configuration.md`.

### Change the simulation of the viewer

Edit `src/robot_bones/web/sim.js`. Gait results are sensitive to small changes,
so compare `tools/sim_sweep.mjs` and `tools/terrain_sweep.mjs` before and after, not one run.

## Third-party material

Add each third-party file to `NOTICE` with its source and licence, and keep its licence text in the repository.
Do not copy code or assets that have no licence.

## Licence of contributions

The project is licensed as `MIT OR Apache-2.0`. A contribution that you submit has the same licence, unless you say otherwise.

## Release

1. Change `version` in `pyproject.toml`. This is the only place that contains the version.
2. Merge the change into `main`.
3. Create the tag `v<version>` on that commit and push the tag.

The workflow `pypi.yml` builds the package and publishes it to PyPI.
The workflow uses [Trusted Publishing](https://docs.pypi.org/trusted-publishers/).
Configure the publisher on PyPI and create the GitHub environment `pypi` before the first release.
