# 修改本仓库

这一页写给修改本仓库代码或文档的 agent。

## 规则

- 注释和 docstring 一律用英文。docstring 用 Markdown 写，小节按 Google 风格。
- 新代码写类型标注。
- 改了 `docs/en/` 里的页面，`docs/zh/` 里也要做同样的改动；反过来也一样。
- 中文按中文的习惯直接写，不要逐句翻译英文。
- 不要编辑 `docs/<语言>/apidocs/`，这些文件由构建生成。
- 不要提交 `docs/internal/` 里的文件。
- 版本号只在 `pyproject.toml` 里改。
- `src/robot_bones/fusion/builder.py` 和 `fusion/templates/` 里只能导入标准库和 `adsk`。Fusion 运行这些文件时没有本包。
- 不要编辑 `src/robot_bones/web/lib/`，里面是第三方的打包文件。
- 给查看器加文字时，用中文写在 `tr()` 里，再把英文加进 `web/i18n.js`。机器人文件用英文写，中文放在文件的 `zh` 块里。
- 新增第三方文件时，记进 `NOTICE`，并保留它的许可证原文。
- 单位保持不变：机器人文件和 Python 接口用 mm 和度，MJCF 和 URDF 用米和弧度。
- 改了 `fusion/builder.py` 而没有人能运行 Fusion 时，在报告里写明这处改动没有在 Fusion 里运行过。

## 代码地图

| 路径 | 内容 |
| --- | --- |
| `src/robot_bones/` | 包本身。各模块见[设计思路和架构](../developer/architecture.md)。 |
| `src/robot_bones/library/` | 自带的机器人文件、电机文件和外观包。 |
| `src/robot_bones/web/` | 网页查看器：`app.js` 界面，`viewer.js` 三维视图，`sim.js` 仿真和步态，`i18n.js` 每段文字的英文。 |
| `src/robot_bones/fusion/` | Fusion 一侧。 |
| `tests/` | 测试。`sim_*.mjs` 在 Node.js 里运行。 |
| `tools/` | 做扫描、重新导入对标机器人、构建项目网站的脚本。 |
| `site/` | 项目网站的主页，见[项目网站](../developer/site.md)。 |
| `examples/` | 两个示例脚本，测试会运行它们。 |
| `docs/en/`、`docs/zh/` | 文档，两边结构相同。 |
| `docs/conf.py`、`docs/build_docs.py` | Sphinx 配置和构建站点的脚本。 |
| `.github/workflows/` | CI、发布和部署。 |

## 检查命令

结束前运行这些命令，全部要通过。

```bash
uv run ruff check
uv run ruff format --check
uv run pytest
uv run python docs/build_docs.py --strict
```

某个测试失败后，修的过程中只重跑这一个，直到通过：`uv run pytest tests/test_design.py -k name`。

## 常见任务

### 给 Python 接口加功能

1. 在 `src/robot_bones/` 里加代码。新的公开名字在 `__init__.py` 里导出。
2. 在 `tests/` 里加测试。
3. 在 `docs/en/user/` 和 `docs/zh/user/` 里写明这个功能。它的每条局限都写在同一页的警告框里。
4. 如果 agent 用得上这个功能，在 `mcp_server.py` 里加一个工具，并写进 `docs/*/agents/using.md`。
5. 运行检查命令。

### 加机器人、电机、连杆样式或命令

按[参与开发](../developer/contributing.md)里“常见的改动”一节来做。

### 加一个文档页面

1. 在 `docs/en/` 和 `docs/zh/` 里用相同的文件名各建一页。
2. 在两种语言各自的章节索引的 `toctree` 里加上这一页。
3. 运行 `uv run python docs/build_docs.py --strict`。

### 发布新版本

1. 修改 `pyproject.toml` 里的 `version`。
2. 运行检查命令。
3. 请用户推送标签 `v<version>`。不要自己推送标签。
