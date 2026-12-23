# 使用本包

这一页写给替用户使用本包的 agent。

## 安装

```bash
python3 -m pip install "robot-bones[mcp]"
```

需要 Python 3.11 或更高版本。在仓库的检出目录里，先运行 `uv sync`，之后每条命令前加 `uv run`。

## 入口

- Python：`from robot_bones import Design, RobotSpec, write_designs`
- 命令行：`bones`，或 `python -m robot_bones`
- MCP server：`bones mcp`

## MCP server

server 走标准输入输出。把它加进客户端的 MCP 配置：

```json
{
  "mcpServers": {
    "bones": {"command": "bones", "args": ["mcp"]}
  }
}
```

| 工具 | 结果 |
| --- | --- |
| `list_docs`、`search_docs`、`read_doc` | `en` 或 `zh` 的文档页面。先读 `read_doc("agents/using")`。 |
| `python_api` | 某个公开 Python 对象的签名和 docstring，例如 `Design.sample`。 |
| `list_robots`、`describe_robot` | 机器人列表，以及某一台的参数、电机、关节和预设。 |
| `find_motors` | 电机库里符合条件的电机，条件如 `tau_peak >= 20`。 |
| `build_robot` | 写出一个设计的 MJCF、URDF 和执行器参数表。 |
| `sample_designs` | 写出一批采样的设计，带 `params.csv`。 |
| `fusion_scripts` | 写出 Fusion 脚本文件夹。 |
| `read_fusion_export` | 读 Fusion 导出的文件并对比关键点。 |

三个写文件的工具需要 `output_dir`。相对路径从 server 运行所在的目录算起。

## 常用调用

改几个数值，生成一台机器人：

```python
from robot_bones import Design

design = Design.load("asimpledog").set(thigh_len=220, shank_len=290)
paths = design.save("out")  # {"mjcf": ..., "urdf": ..., "actuators": ...}
```

查有哪些名字可以改：

```python
for p in Design.load("go2").parameters:
    print(p.name, p.value, p.min, p.max, p.unit, p.independent)
```

写一个批次：

```python
from robot_bones import Design, write_designs

base = Design.load("go2")
result = write_designs([base, *base.sample(32, spread=0.2, seed=0)], "batch")
```

在代码里写一台机器人：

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

写 Fusion 脚本，读导出的文件：

```bash
bones to-fusion asimpledog -o fusion
bones from-fusion asimpledog_fusion.json --all
```

## 输入和输出

- 机器人文件、`Design` 的方法和 MCP 工具里，长度单位是 mm，角度单位是度。
- MJCF 和 URDF 用米和弧度。`design.info` 里 `mass` 的单位是 kg，`base_height` 的单位是 m。
- 坐标系：x 向前，y 向左，z 向上。
- 机器人可以写自带的名字（见 `bones list`），也可以写 YAML 文件的路径。
- 名字写错或机器人文件有错时，抛出 `robot_bones.SpecError`；命令行的退出码是 2。
- `Design` 的方法返回新的设计，不改变原来的那个。
- `save` 和 `write_designs` 会覆盖同名文件。

## 限制

- 任务需要 Fusion 里的设计时，写出脚本文件夹，请用户自己运行。本包不能启动 Fusion。
- `from-fusion` 的退出码是 1 时，不要使用那一行的 MJCF，把关键点的名字和距离报告给用户。
- 批次用于训练时，读 `params.csv` 的 `stand_ok` 列，报告有多少个设计没通过站立测试。
- 改过参数以后，生成时不带外观包。外观对应的是原机器人的尺寸。
- 没设 `BONES_HOME` 时，不要运行 `bones import`，否则文件会写进安装好的包里。
- 用户没有要求看机器人时，不要启动 `bones serve` 或 `Design.view()`，这两个调用不会返回。
