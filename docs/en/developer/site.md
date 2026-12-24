# The project site

The site has three parts. `tools/build_site.py` builds all of them into `site/build/`.

| Address | Content | Source |
| --- | --- | --- |
| `/`, `/zh/` | The homepage in English and in Chinese. | `site/` |
| `/builder/` | The web viewer as static files, with Python in the page. | `bones static --python` |
| `/builder/motors.html` | The motor library, a second page of the viewer. | `bones static` |
| `/docs/` | The documentation. | `docs/` |

Inside the site, the name in the top bar of the builder and of the motor library leads to the homepage, both pages link to the documentation, and the sidebar of the documentation has links to the homepage, the builder and the motor library.

## Build

```bash
uv run python tools/build_site.py
uv run python -m http.server 8000 -d site/build
```

Then open <http://localhost:8000>.

| Option | Effect |
| --- | --- |
| `--skip-docs` | Leave the documentation out. The build then takes about half a minute. |
| `--skip-builder` | Keep the builder that is already in the folder. |
| `--skip-python` | Leave Python out of the builder. The build then downloads nothing, and the builder cannot change a parameter. |
| `--base-url URL` | The public address of the site, for the links in `llms.txt` and for the [link previews](#link-previews). The variable `SITE_BASE_URL` does the same. |
| `-o FOLDER` | Write to another folder. |

## Python in the builder

The builder of the site builds robots in the browser, see [A page without a server](../user/viewer.md).
The build puts a [Pyodide](https://pyodide.org) runtime into `builder/py/`, together with `robot_bones.zip`: the Python files and the library of this package, about 160 kB.

`site/pyodide.json` names the Pyodide version and each file that the build downloads:

| Files | Size | From |
| --- | --- | --- |
| `pyodide.mjs`, `pyodide.asm.mjs`, `pyodide.asm.wasm`, `python_stdlib.zip` | 13.4 MB | The npm package `pyodide`. |
| The wheels of numpy and PyYAML | 3.1 MB | The Pyodide distribution on jsDelivr. |
| The wheel of ruamel.yaml | 0.1 MB | PyPI. |

The build compares each download with the hash in `site/pyodide.json` and stops when one differs.
It keeps the files in `site/.pyodide/<version>/`, a folder that git ignores, so the next build downloads nothing. The variable `BONES_PYODIDE_CACHE` names another folder.
A browser gets these files compressed, about 10 MB in total, at the first change of a parameter.

To move to another Pyodide version, change the version, the addresses and the hashes in `site/pyodide.json`. The `pyodide-lock.json` of that version has the file name and the hash of each wheel.

A change in the page reaches Python in four steps:

| Step | Code |
| --- | --- |
| The page sends the request that `bones serve` would get to a worker. | `pyApi` in `web/app.js` |
| The worker starts Pyodide, unpacks `robot_bones.zip` and loads the MuJoCo WebAssembly build. It does this once. | `web/py.js` |
| The functions of the server answer the request. | `answer_text` in `server.py` |
| The package imports `mujoco` and gets `mujoco_web.py`. Its `MjSpec` writes MJCF, MuJoCo in WebAssembly compiles the text, and the model comes back as numpy arrays. | `mujoco_web.py` |

`tests/test_mujoco_web.py` builds every robot of the library with `mujoco_web.py` and with MuJoCo and compares the two models.

```bash
node tools/py_check.mjs site/build/builder
```

The command runs the Python of a built copy in Node.js. It builds each robot, compares it with the scene that the build wrote, loads the exported MJCF and prints the time of each build.
The deploy workflow runs it before each deployment.

## Sources of the homepage

| File | Content |
| --- | --- |
| `site/home.html` | The page. A `{{name}}` slot takes a text or a value from the build. |
| `site/home.json` | The texts of both languages, one entry for each slot. |
| `site/home.css` | The style. |
| `site/home.js` | The small builder and its physics. |
| `site/blend.js` | The robot between the nodes of the grid: its scene and its MuJoCo model. |
| `site/lineup.js` | The 3D scene with the robots of the library. |
| `site/img/` | The pictures. |
| `site/og.html` | The card that link previews show. It is not a page of the site. |
| `site/paper.html` | The section for the paper. |
| `site/wrangler.jsonc` | The Cloudflare Worker that serves `site/build/`. |

The numbers on the page come from the package at build time: the count of motors and robots, the two tables, and the output of the search command.
The colours are those of `docs/design/tokens.json`; `tests/test_tokens.py` checks `home.css` against it.

When you change a text, change both languages in `home.json`. `tests/test_site.py` fails when a slot has no text or a text has only one language.

## The small builder

The top of the homepage shows `asimpledog` with two sliders and a choice of four motors.
A static page has no Python behind it. The build makes the robot at each node of a 3 × 3 grid of the two lengths, once for each motor, and writes the 36 scenes to `data/hero.json`.
The page mixes the four scenes around the slider position and draws the result with the viewer of the builder (`builder/viewer.js`).

The **Run physics** button starts the simulation of the builder (`builder/sim.js`, MuJoCo in WebAssembly) with the robot on the screen.
The page fetches MuJoCo, about 6 MB, and the model of the chosen motor on the first start.
W A S D and the four keys on the page drive the trot, and R puts the robot back at the start.
A change of a slider or of the motor ends the simulation and starts one with the new robot.

The build writes the models to `data/hero_sim_<motor>.json`, one file of about 63 kB for each motor.
The nine MJCF models of a motor have the same text and differ in about 150 of their numbers. The file holds the text once, cut at those numbers, and the numbers of each node.
`blend.js` mixes the numbers of the four nodes around the slider position and writes the model. At a node, the result is the file that `bones export` writes for that robot.

The constants at the top of `tools/build_site.py` choose what the small builder shows:

| Constant | Meaning |
| --- | --- |
| `HERO_ROBOT` | The robot. |
| `HERO_AXES` | The two parameters, each with the three values of its grid. |
| `HERO_MOTORS` | The motors of the buttons. |
| `HERO_ALIAS` | The motor alias of the robot that a button replaces. |

## The row of robots

The section about the library shows its robots at one scale in a 3D scene.
`site/lineup.js` loads the scenes of the builder (`builder/data/scene_<robot>.json`, about 440 kB together) when the reader comes near the section, and places them with `Viewer.lineup`, the method behind the Lineup view of the builder.
The name under a robot is a link to that robot in the builder.
Until the scene has loaded, and in a browser without WebGL, the page shows the picture `img/lineup-<language>.jpg`.

## Pictures

`tools/site_pictures.cjs` takes the pictures from the built site with Playwright: the still image that the page shows until the small builder has loaded, the picture of the row of robots in both languages, and the card for link previews in both languages.

```bash
uv run python tools/build_site.py --skip-docs
uv run python -m http.server 8000 -d site/build
node tools/site_pictures.cjs http://127.0.0.1:8000 site/img
```

Build the site again afterwards. A third argument takes only some of the pictures: `hero`, `lineup` or `og`, or several with commas between.

## Link previews

A chat app or a social site that shows a link reads the `og:` tags of the page. Each homepage, the builder, the motor page and every page of the documentation carry them.
The picture is `img/og-<language>.jpg`, 1200 × 630 px: the name, one sentence from `home.json` (`og_tagline`, `og_line`) and `asimpledog` drawn by the viewer.
`site/og.html` is the card. `tools/site_pictures.cjs` fills in its texts, opens it under the address of the built site and saves the picture. The Chinese card takes its Chinese typeface from the machine that runs the tool.

Preview services need absolute addresses. With `--base-url` the tags hold `og:url` and the full address of the picture. Without it the homepages and the builder name the picture by a relative path, and the documentation has no tags.

## The paper

`"paper"` in `site/home.json` is `null`, and the homepage has no paper section. To add the section, give the entry three values:

```json
"paper": {
  "title": "The title of the paper",
  "authors": "The authors, as one line",
  "url": "https://arxiv.org/abs/0000.00000"
}
```

## Deploy

The workflow `cloudflare.yml` builds the site and deploys `site/build/` to Cloudflare. [Documentation](documentation.md) lists the repository settings that it needs.
