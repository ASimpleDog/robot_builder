# Change the repository

This page is for an agent that changes the code or the documentation in this repository.

## Rules

- Write all comments and docstrings in English. Write docstrings as Markdown with Google-style sections.
- Use type hints in new code.
- When you change a page in `docs/en/`, make the same change in `docs/zh/`. Do the same in the other direction.
- Write the Chinese text as original Chinese. Do not translate sentence by sentence.
- Do not edit `docs/<language>/apidocs/`. The build generates these files.
- Do not commit files from `docs/internal/`.
- Change the version only in `pyproject.toml`.
- In `src/robot_bones/fusion/builder.py` and `fusion/templates/`, import only the standard library and `adsk`. Fusion runs these files without the package.
- Do not edit `src/robot_bones/web/lib/`. These files are third-party bundles.
- When you add a text to the viewer, write it in Chinese inside `tr()` and add its English to `web/i18n.js`. Write robot files in English and put Chinese texts in their `zh` block.
- When you add a third-party file, add it to `NOTICE` and keep its licence text.
- Keep units as they are: mm and degrees in robot files and in the Python interface, metres and radians in MJCF and URDF.
- If you change `fusion/builder.py` and nobody can run Fusion, say in your report that the change was not run in Fusion.

## Code map

| Path | Content |
| --- | --- |
| `src/robot_bones/` | The package. [Design and architecture](../developer/architecture.md) lists the modules. |
| `src/robot_bones/library/` | Built-in robot files, motor files and skins. |
| `src/robot_bones/web/` | The web viewer: `app.js` interface, `viewer.js` 3D view, `sim.js` simulation and gait, `i18n.js` the English of each text. |
| `src/robot_bones/fusion/` | The Fusion side. |
| `tests/` | The tests. `sim_*.mjs` run in Node.js. |
| `tools/` | Scripts for sweeps, for the import of the benchmark robots and for the build of the project site. |
| `site/` | The homepage of the project site. See [The project site](../developer/site.md). |
| `examples/` | Two example scripts. The tests run them. |
| `docs/en/`, `docs/zh/` | The documentation. Same structure in both. |
| `docs/conf.py`, `docs/build_docs.py` | The Sphinx configuration and the script that builds the site. |
| `.github/workflows/` | CI, release and deployment. |

## Checks

Run these commands before you finish. All of them must pass.

```bash
uv run ruff check
uv run ruff format --check
uv run pytest
uv run python docs/build_docs.py --strict
```

After a test fails, run only that test again until it passes: `uv run pytest tests/test_design.py -k name`.

## Common tasks

### Add a feature to the Python interface

1. Add the code in `src/robot_bones/`. Export a new public name in `__init__.py`.
2. Add tests in `tests/`.
3. Describe the feature in `docs/en/user/` and `docs/zh/user/`. Put each limit on the same page, in a warning box.
4. If an agent can use the feature, add a tool to `mcp_server.py` and to `docs/*/agents/using.md`.
5. Run the checks.

### Add a robot, a motor, a link style or a command

Follow [Contributing](../developer/contributing.md), section "Common changes".

### Add a documentation page

1. Create the page with the same file name in `docs/en/` and `docs/zh/`.
2. Add the page to the `toctree` of the section index in both languages.
3. Run `uv run python docs/build_docs.py --strict`.

### Release a version

1. Change `version` in `pyproject.toml`.
2. Run the checks.
3. Tell the user to push the tag `v<version>`. Do not push tags yourself.
