<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/design/icons/bones-wordmark-dark.svg">
  <img src="docs/design/icons/bones-wordmark-light.svg" alt="Bones" width="175">
</picture>

# Bones

[English](README.md)

Bones 用机构来描述机器人：每台电机装在哪、轴朝哪个方向、每根连杆多长。
电机画成三个同轴圆柱，连杆是球加杆、L 形板或箱体，所有尺寸都是参数。

同一份描述可以生成：

- MuJoCo 模型（MJCF），以及 URDF 和执行器参数表；
- 一批尺寸各不相同的设计，供 learning 实验使用；
- 在 Autodesk Fusion 里建出同一台机器人的脚本，参数和 MuJoCo 一侧相同。

包里有一个电机和机器人的库：可以按名字选用，可以按峰值扭矩、关节数这样的条件检索，也可以用参数生成新的。

机器人用 Python 或 YAML 文件来写和修改，网页查看器只负责显示结果。

## 安装

需要 Python 3.11 或更高版本，环境用 [uv](https://docs.astral.sh/uv/) 管理。

```bash
git clone https://github.com/ASimpleDog/robot_builder.git
cd robot_builder
uv sync
uv run bones list
```

最后一条命令列出自带的 11 台机器人，每台一行，附关节数和质量。
第一个版本发布之前，PyPI 上还没有这个包。

## Python

```python
from robot_bones import Design, write_designs

dog = Design.load("asimpledog")
longer = dog.set(thigh_len=220, shank_len=290)  # 长度单位是 mm
longer.save("out")  # MJCF、URDF 和执行器参数表

batch = [dog, *dog.sample(16, spread=0.25, seed=0)]
write_designs(batch, "batch")  # 每个设计一个模型，外加 params.csv
```

新机器人可以用 `RobotSpec` 在代码里写。`Design.to_fusion` 生成 Fusion 脚本，`Design.from_fusion` 把 Fusion 里改过的数值读回来。

## 命令行

```bash
uv run bones build asimpledog --set thigh_len=220 --set shank_len=290 -o out/long_dog.xml
uv run bones dataset asimpledog -n 16 --spread 0.25 --seed 0 -o batch
uv run bones to-fusion asimpledog --variants 3 -o fusion
uv run bones fusion-addin
uv run bones motors "tau_peak>=20" "mass<1"
uv run bones serve --open
```

## 自带的机器人

| 名字 | 机器人 | 关节数 | 质量 |
| --- | --- | --- | --- |
| `motor_demo` | 一台 RS06 电机带一根摆臂 | 1 | 1.21 kg |
| `asimpledog` | ASimpleDog | 16 | 15.70 kg |
| `go2`、`b2` | Unitree Go2 和 B2 | 12 | 15.20 kg、83.50 kg |
| `anymal_b`、`anymal_c` | ANYbotics ANYmal B 和 C | 12 | 33.33 kg、44.96 kg |
| `mini_cheetah` | MIT Mini Cheetah | 12 | 12.39 kg |
| `spot` | Boston Dynamics Spot | 12 | 50.34 kg |
| `tron1` | 逐际动力（LimX Dynamics）TRON 1 | 6 | 18.23 kg |
| `g1` | Unitree G1 | 29 | 33.35 kg |
| `ur5e` | Universal Robots UR5e | 6 | 21.00 kg |

其他厂商的机器人取自公开的 MuJoCo 模型，电机按峰值力矩定尺寸。来源列在 [`NOTICE`](NOTICE) 里。

## 文档

文档在 [`docs/zh`](docs/zh/index.md)（中文）和 [`docs/en`](docs/en/index.md)（英文）。

| 想做的事 | 看哪一页 |
| --- | --- |
| 生成第一台机器人 | [快速上手](docs/zh/user/quickstart.md) |
| 为 learning 实验批量生成设计 | [用 Python 生成机器人](docs/zh/user/python.md) |
| 写自己的机器人 | [机器人文件](docs/zh/user/robot-files.md) |
| 在 Fusion 里建出机器人，再把数值读回来 | [Autodesk Fusion](docs/zh/user/fusion.md) |
| 修改这个包 | [开发指南](docs/zh/developer/index.md) |
| 让 AI agent 使用或修改这个包 | [`AGENTS.md`](AGENTS.md)、[Agent 指南](docs/zh/agents/index.md) |

构建文档站点：运行 `uv run python docs/build_docs.py`，然后打开 `docs/build/html/index.html`。

## 现状

当前版本 0.1.0。已经能用的功能和接下来要做的事，列在[现状和路线图](docs/zh/developer/roadmap.md)里。

## 许可证

本项目以 [MIT 许可证](LICENSE-MIT)和 [Apache License 2.0](LICENSE-APACHE) 双协议发布，可任选其一。
仓库里的第三方文件及其许可证列在 [`NOTICE`](NOTICE) 里。
