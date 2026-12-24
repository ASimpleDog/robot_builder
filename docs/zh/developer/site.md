# 项目网站

网站分三部分，`tools/build_site.py` 把它们一起构建到 `site/build/`。

| 地址 | 内容 | 来源 |
| --- | --- | --- |
| `/`、`/zh/` | 英文和中文主页。 | `site/` |
| `/builder/` | 网页查看器的静态版本。 | `bones static` |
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
| `--base-url URL` | 网站的公开地址，用来生成 `llms.txt` 里的链接。也可以用环境变量 `SITE_BASE_URL`。 |
| `-o FOLDER` | 写到别的目录。 |

## 主页的源文件

| 文件 | 内容 |
| --- | --- |
| `site/home.html` | 页面。`{{name}}` 这样的位置在构建时填入文字或数值。 |
| `site/home.json` | 中英文文字，每个位置一条。 |
| `site/home.css`、`site/home.js` | 样式，以及小 builder 的脚本。 |
| `site/img/` | 图片。 |
| `site/paper.html` | 论文那一节。 |
| `site/wrangler.jsonc` | 托管 `site/build/` 的 Cloudflare Worker。 |

页面上的数字在构建时从包里取：电机和机器人的数量、两张表、检索命令的输出。
颜色用的是 `docs/design/tokens.json` 里的值，`tests/test_tokens.py` 会拿 `home.css` 和它比对。

改文字时，`home.json` 里中英文都要改。哪个位置没有文字，或者哪条文字只有一种语言，`tests/test_site.py` 会报错。

## 小 builder

主页顶部是 `asimpledog`，带两个滑块和四种电机。
静态页面背后没有 Python。构建时，两个长度各取三个值排成 3 × 3 的网格，每种电机在每个格点生成一次机器人，一共 36 个场景，写进 `data/hero.json`。
页面取滑块位置周围的四个场景做插值，再用 builder 的查看器（`builder/viewer.js`）画出来。

小 builder 显示什么，由 `tools/build_site.py` 开头的几个常量决定：

| 常量 | 含义 |
| --- | --- |
| `HERO_ROBOT` | 机器人。 |
| `HERO_AXES` | 两个参数，以及各自网格上的三个值。 |
| `HERO_MOTORS` | 按钮对应的电机。 |
| `HERO_ALIAS` | 按钮替换的是机器人里的哪个电机别名。 |

## 图片

`tools/site_pictures.cjs` 用 Playwright 从构建好的网站上截图：3D 视图加载完之前页面显示的那张静态图，以及中英文两张机器人合影。

```bash
uv run python tools/build_site.py --skip-docs
uv run python -m http.server 8000 -d site/build
node tools/site_pictures.cjs http://127.0.0.1:8000 site/img
```

截完再构建一次网站。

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
