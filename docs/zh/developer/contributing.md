# 参与开发

## 准备环境

先装好 [uv](https://docs.astral.sh/uv/)，然后在仓库根目录运行：

```bash
uv sync
uv run pre-commit install
```

`uv sync` 把本包和 `dev` 依赖组装进 `.venv/`。
要跑仿真测试，还需要 Node.js 22 或更高版本。

## 检查改动

```bash
uv run ruff check
uv run ruff format --check
uv run pytest
uv run python docs/build_docs.py --strict
```

提 pull request 之前，这四条命令都要通过。`uv run ruff format` 用来格式化代码。
全部测试跑一遍约 40 秒。

## 测试

| 文件 | 内容 |
| --- | --- |
| `tests/test_generator.py` | 机器人文件、电机、形状、MJCF、URDF、批次、Isaac Lab、导入器、地形。 |
| `tests/test_design.py`、`tests/test_compose.py` | `Design`、`write_designs`、`RobotSpec` 和示例脚本。 |
| `tests/test_fusion.py` | 零件清单、脚本文件夹和回读，导出文件是用 Python 造出来的。 |
| `tests/test_sim.py` | 在 Node.js 里跑 `tests/sim_*.mjs`：站立、小跑、地形。 |
| `tests/test_mcp.py` | MCP 的各个工具，以及一次经由标准输入输出的会话。 |
| `tests/test_docs.py` | 两棵文档树的页面一一对应。 |

没有哪个测试会启动 Fusion。改了 `fusion/builder.py` 之后，请在 Fusion 里建一次 `asimpledog`，看脚本最后给出的信息。

## 常见的改动

### 加一台自带的机器人

把 `<名字>.yaml` 放进 `src/robot_bones/library/robots/`，然后运行 `uv run bones check <名字>`。

### 加一台电机

把 `<名字>.yaml` 放进 `src/robot_bones/library/motors/`，写上八个尺寸和各项属性。

### 加一种连杆样式

在 `shapes.py` 的 `LINK_STYLES` 里加名字，在 `_styled` 里加画法。
样式不能改变质量和惯量：这些数由 `mjcf.build` 按机器人文件里的形状写入。
如果 Fusion 里也要画这种样式，还要改 `fusion/plan.py`。

### 加一条命令

在 `cli.py` 里加函数 `cmd_<名字>` 和对应的 parser 条目，并写进 `docs/*/user/configuration.md`。

### 改查看器的仿真

改的是 `src/robot_bones/web/sim.js`。步态结果对很小的改动都敏感，
所以要对比改动前后 `tools/sim_sweep.mjs` 和 `tools/terrain_sweep.mjs` 的整体结果，不能只看一次运行。

## 第三方材料

每个第三方文件都要记进 `NOTICE`，写明来源和许可证，许可证原文留在仓库里。
没有许可证的代码和资源不要复制进来。

## 贡献内容的许可证

本项目的许可证是 `MIT OR Apache-2.0`。你提交的贡献默认采用同样的许可证，另有说明的除外。

## 发布

1. 修改 `pyproject.toml` 里的 `version`。版本号只写在这一处。
2. 把改动合并进 `main`。
3. 在这个提交上打标签 `v<version>` 并推送。

`pypi.yml` 这个 workflow 会构建并发布到 PyPI，用的是 [Trusted Publishing](https://docs.pypi.org/trusted-publishers/)。
第一次发布前，需要在 PyPI 上配置 publisher，并在 GitHub 上建好名为 `pypi` 的 environment。
