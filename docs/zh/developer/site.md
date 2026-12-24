# 项目网站

网站分三部分，`tools/build_site.py` 把它们一起构建到 `site/build/`。

| 地址 | 内容 | 来源 |
| --- | --- | --- |
| `/`、`/zh/` | 英文和中文主页。 | `site/` |
| `/builder/` | 网页查看器的静态版本，页面里带 Python。 | `bones static --python` |
| `/builder/motors.html` | 电机库，查看器的另一个页面。 | `bones static` |
| `/docs/` | 文档。 | `docs/` |

在网站里，builder 和电机库顶栏的名字链接到主页，两个页面都有去文档的链接，文档侧栏有回主页、去 builder 和去电机库的链接。

## 构建

```bash
uv run python tools/build_site.py
uv run python -m http.server 8000 -d site/build
```

然后打开 <http://localhost:8000>。

| 选项 | 作用 |
| --- | --- |
| `--skip-docs` | 不构建文档，这样大约半分钟能构建完。 |
| `--skip-builder` | 沿用输出目录里已有的 builder。 |
| `--skip-python` | builder 里不带 Python。这样构建时什么都不用下载，builder 也就不能改参数。 |
| `--base-url URL` | 网站的公开地址，用来生成 `llms.txt` 里的链接和[链接预览](#链接预览)的标签。也可以用环境变量 `SITE_BASE_URL`。 |
| `-o FOLDER` | 写到别的目录。 |

## builder 里的 Python

网站上的 builder 在浏览器里生成机器人，见[不需要服务器的页面](../user/viewer.md)。
构建时会把 [Pyodide](https://pyodide.org) 运行时放进 `builder/py/`，旁边是 `robot_bones.zip`：这个包的 Python 文件和自带的库，约 160 kB。

`site/pyodide.json` 写明用哪个版本的 Pyodide，以及构建时要下载的每个文件：

| 文件 | 大小 | 来源 |
| --- | --- | --- |
| `pyodide.mjs`、`pyodide.asm.mjs`、`pyodide.asm.wasm`、`python_stdlib.zip` | 13.4 MB | npm 上的 `pyodide` 包。 |
| numpy 和 PyYAML 的 wheel | 3.1 MB | jsDelivr 上的 Pyodide 发行文件。 |
| ruamel.yaml 的 wheel | 0.1 MB | PyPI。 |

每个文件下载后都和 `site/pyodide.json` 里的哈希值比对，对不上就停止构建。
文件存在 `site/.pyodide/<版本>/` 里，这个目录不进 git，下次构建不用再下载。想换个目录，设环境变量 `BONES_PYODIDE_CACHE`。
浏览器拿到的是压缩后的文件，合计约 10 MB，在第一次改参数时下载。

换 Pyodide 版本时，改 `site/pyodide.json` 里的版本号、地址和哈希值。每个 wheel 的文件名和哈希值在新版本的 `pyodide-lock.json` 里。

页面上的一次改动，经过四步到达 Python：

| 步骤 | 代码 |
| --- | --- |
| 页面把本来发给 `bones serve` 的请求交给一个 worker。 | `web/app.js` 里的 `pyApi` |
| worker 启动 Pyodide，解开 `robot_bones.zip`，加载 MuJoCo 的 WebAssembly 版。这些只做一次。 | `web/py.js` |
| 服务器用的那些函数处理请求。 | `server.py` 里的 `answer_text` |
| 包里 `import mujoco` 拿到的是 `mujoco_web.py`。它的 `MjSpec` 写出 MJCF，交给 WebAssembly 版的 MuJoCo 编译，编译好的模型以 numpy 数组的形式返回。 | `mujoco_web.py` |

`tests/test_mujoco_web.py` 把库里每台机器人分别用 `mujoco_web.py` 和 MuJoCo 生成一遍，比较两个模型。

```bash
node tools/py_check.mjs site/build/builder
```

这条命令在 Node.js 里运行构建结果中的 Python：生成每台机器人，和构建时写下的场景比较，加载导出的 MJCF，并打印每次生成用的时间。
部署的 workflow 每次部署前都会运行它。

## 主页的源文件

| 文件 | 内容 |
| --- | --- |
| `site/home.html` | 页面。`{{name}}` 这样的位置在构建时填入文字或数值。 |
| `site/home.json` | 中英文文字，每个位置一条。 |
| `site/home.css` | 样式。 |
| `site/home.js` | 小 builder 和它的物理仿真。 |
| `site/blend.js` | 算出网格格点之间的机器人：场景和 MuJoCo 模型。 |
| `site/lineup.js` | 机器人库的 3D 场景。 |
| `site/img/` | 图片。 |
| `site/og.html` | 链接预览用的卡片。它不是网站的页面。 |
| `site/paper.html` | 论文那一节。 |
| `site/wrangler.jsonc` | 托管 `site/build/` 的 Cloudflare Worker。 |

页面上的数字在构建时从包里取：电机和机器人的数量、两张表、检索命令的输出。
颜色用的是 `docs/design/tokens.json` 里的值，`tests/test_tokens.py` 会拿 `home.css` 和它比对。

改文字时，`home.json` 里中英文都要改。哪个位置没有文字，或者哪条文字只有一种语言，`tests/test_site.py` 会报错。

## 小 builder

主页顶部是 `asimpledog`，带两个滑块和四种电机。
静态页面背后没有 Python。构建时，两个长度各取三个值排成 3 × 3 的网格，每种电机在每个格点生成一次机器人，一共 36 个场景，写进 `data/hero.json`。
页面取滑块位置周围的四个场景做插值，再用 builder 的查看器（`builder/viewer.js`）画出来。

点“运行物理仿真”，页面用 builder 的仿真（`builder/sim.js`，WebAssembly 版 MuJoCo）跑屏幕上这台机器人。
MuJoCo 约 6 MB，和所选电机的模型一样，第一次点按钮时才下载。
W A S D 和页面上的四个方向键控制小跑，R 回到起点。
拖滑块或换电机会结束当前仿真，再用新的机器人开始。

构建时每种电机写一个模型文件 `data/hero_sim_<motor>.json`，每个约 63 kB。
同一种电机的九个 MJCF 文字相同，只有 150 个左右的数不一样。文件里文字只存一份，在这些数的位置切开，另存每个格点上的数。
`blend.js` 取滑块位置周围四个格点的数做插值，拼出模型。滑块正好在格点上时，拼出来的就是 `bones export` 给这台机器人写的文件。

小 builder 显示什么，由 `tools/build_site.py` 开头的几个常量决定：

| 常量 | 含义 |
| --- | --- |
| `HERO_ROBOT` | 机器人。 |
| `HERO_AXES` | 两个参数，以及各自网格上的三个值。 |
| `HERO_MOTORS` | 按钮对应的电机。 |
| `HERO_ALIAS` | 按钮替换的是机器人里的哪个电机别名。 |

## 机器人合影

介绍机器人库的那一节，把库里的机器人按同一比例放在一个 3D 场景里。
读者滚动到这一节附近时，`site/lineup.js` 才去取 builder 的场景文件（`builder/data/scene_<robot>.json`，合计约 440 kB），再用 `Viewer.lineup` 摆好位置，builder 的 Lineup 视图用的也是这个方法。
机器人下面的名字是链接，点了在 builder 里打开这台机器人。
场景加载完之前，或者浏览器没有 WebGL 时，页面显示图片 `img/lineup-<language>.jpg`。

## 图片

`tools/site_pictures.cjs` 用 Playwright 从构建好的网站上截图：小 builder 加载完之前页面显示的那张静态图、中英文两张机器人合影、中英文两张链接预览卡片。

```bash
uv run python tools/build_site.py --skip-docs
uv run python -m http.server 8000 -d site/build
node tools/site_pictures.cjs http://127.0.0.1:8000 site/img
```

截完再构建一次网站。第三个参数可以只截其中几种：`hero`、`lineup`、`og`，多个用逗号隔开。

## 链接预览

聊天软件和社交网站显示链接时读页面的 `og:` 标签。两个主页、builder、电机库和文档的每一页都有这些标签。
图片是 `img/og-<language>.jpg`，1200 × 630 px：名字、`home.json` 里的一句话（`og_tagline`、`og_line`），旁边是查看器画的 `asimpledog`。
卡片的源文件是 `site/og.html`。`tools/site_pictures.cjs` 把文字填进去，在构建好的网站地址下打开它，存成图片。中文卡片用的中文字体取自运行工具的那台机器。

预览服务要绝对地址。给了 `--base-url`，标签里有 `og:url` 和图片的完整地址。没给时，主页和 builder 用相对路径指向图片，文档页不带这些标签。

## 论文

`site/home.json` 里的 `"paper"` 是 `null`，主页上没有论文这一节。要加上这一节，给它填三个值：

```json
"paper": {
  "title": "论文标题",
  "authors": "作者，写成一行",
  "url": "https://arxiv.org/abs/0000.00000"
}
```

## 部署

`cloudflare.yml` 这个 workflow 构建网站，并把 `site/build/` 部署到 Cloudflare。它需要的仓库设置列在[文档](documentation.md)里。
