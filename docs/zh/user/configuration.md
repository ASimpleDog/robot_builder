# 命令和设置

## 命令

每条命令都有 `--help`。带机器人参数的命令都接受 `--set 名字=数值`（可以写多个）和 `--preset 名字`。

| 命令 | 结果 |
| --- | --- |
| `bones list` | 列出机器人，带关节数和质量。 |
| `bones build ROBOT -o FILE` | 写出 MJCF。选项：`--skin`、`--terrain TYPE`、`--difficulty`、`--seed`。 |
| `bones urdf ROBOT -o FILE` | 写出 URDF 和执行器参数表。加 `--isaaclab` 多写一个 Isaac Lab 模块。 |
| `bones keypoints ROBOT` | 打印关键点，单位 mm。加 `--json` 输出 JSON。 |
| `bones dataset ROBOT -n N -o FOLDER` | 写出 N 个采样变体的批次。选项：`--spread`、`--seed`、`--only`、`--no-urdf`。 |
| `bones designmap ROBOT -o FILE` | 两个参数排成的设计网格。选项：`--x`、`--y`、`-n`、`--spread`。 |
| `bones to-fusion ROBOT -o FOLDER` | 写出 Fusion 脚本文件夹，见 [Autodesk Fusion](fusion.md)。 |
| `bones from-fusion FILE` | 读 Fusion 导出的文件，给出数值和 MJCF。 |
| `bones import XML NAME` | 从 MuJoCo 模型生成机器人文件。 |
| `bones check [ROBOT]` | 逐台生成并报告错误。 |
| `bones serve` | 启动[网页查看器](viewer.md)。选项：`--host`、`--port`、`--open`。 |
| `bones view ROBOT` | 生成后用 MuJoCo Studio 打开。 |
| `bones static FOLDER` | 把查看器导出成静态文件。加上 `--python DIR`，导出的页面能在浏览器里生成机器人，见[不需要服务器的页面](viewer.md)。 |
| `bones mcp` | 给 AI agent 用的 MCP server，见 [Agent 指南](../agents/using.md)。 |

机器人文件有错时，命令的退出码是 2，报错信息会指出是哪台机器人、哪一项、什么问题。

`python -m robot_bones` 和 `bones` 是同一个程序。

## 自己的机器人、电机和外观包

把环境变量 `BONES_HOME` 设成自己的一个文件夹：

```bash
export BONES_HOME=~/robots-work
```

之后本包会先读这几个文件夹，再读自带的库：

| 文件夹 | 内容 |
| --- | --- |
| `$BONES_HOME/robots/` | 机器人文件，`<名字>.yaml`。 |
| `$BONES_HOME/motors/` | 电机文件，`<名字>.yaml`。 |
| `$BONES_HOME/skins/` | 外观包，`<名字>.rgsk`。 |
| `$BONES_HOME/motor_skins/` | 电机厂家模型的网格，`<名字>.rgsk`。见[电机](motors.md)。 |
| `$BONES_HOME/phones/` | iMuninn 生成的手机模型，`<名字>.xml`。见[传感器和地形](sensors-terrain.md)。 |

- 自己文件夹里的文件和自带的文件同名时，用自己的那份。
- `bones import` 和查看器的保存按钮都写到自己的文件夹里。

:::{admonition} 没设这个变量时，新文件会写进安装好的包里
:class: warning

没设 `BONES_HOME` 时，查看器的保存按钮和 `bones import` 都把文件写进包的库文件夹。
重新安装本包可能会把这些文件删掉。保存机器人之前，请先设好这个变量。
:::

## 默认的输出位置

写文件的命令不带 `-o` 时，输出到当前目录下的 `build/`，例如 `build/fusion/` 和 `build/dataset/<robot>/`。
