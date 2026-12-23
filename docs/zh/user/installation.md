# 安装

## 环境要求

- Python 3.11 或更高版本。
- MuJoCo 4.2 或更高版本，安装时会从 PyPI 自动装上。
- Node.js 22 或更高版本，只有 `tools/` 里的脚本和仿真测试用得到。
- Autodesk Fusion，只有想把机器人建成 Fusion 设计时才需要。

## 从 PyPI 安装

```bash
python3 -m pip install robot-bones
```

第一个版本发布之前，PyPI 上还没有这个包，这段时间请从源码安装。

要给 AI agent 用 MCP server，加上 extra：

```bash
python3 -m pip install "robot-bones[mcp]"
```

## 从源码安装

环境用 [uv](https://docs.astral.sh/uv/) 管理。

```bash
git clone https://github.com/ASimpleDog/robot_builder.git
cd robot_builder
uv sync
```

`uv sync` 以可编辑模式装好本包，同时装上开发工具。

## 确认安装成功

```bash
bones list
```

每台机器人输出一行，列出关节数和质量：

```text
asimpledog              16 DoF    15.70 kg  ASimpleDog
go2                     12 DoF    15.21 kg  Unitree Go2
```

从源码安装时，每条命令前面加 `uv run`，例如 `uv run bones list`。
