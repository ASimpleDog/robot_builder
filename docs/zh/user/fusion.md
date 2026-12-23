# Autodesk Fusion

本包可以把机器人在 Fusion 里建成参数化设计，也可以把设计里的数值读回来。建模有两种办法：

- Fusion 里的插件，直接从机器人文件建；
- 两个脚本文件夹，没装本包的电脑上 Fusion 也能运行。

Fusion 和 MuJoCo 两侧都从同一份机器人文件生成。

## 插件

```bash
bones fusion-addin
```

```text
~/Library/Application Support/Autodesk/Autodesk Fusion 360/API/AddIns/Bones: the Fusion add-in, set to call /path/to/.venv/bin/python
```

这条命令把 `Bones` 文件夹写进 Fusion 的插件目录。

1. 在 Fusion 里打开 **Utilities > Add-Ins > Scripts and Add-Ins**。
2. 在 **Add-Ins** 页里选 **Bones**，点 **Run**。以后 Fusion 每次启动都会带上它。

插件在 **Utilities > Add-Ins** 里加两个命令：

| 命令 | 作用 |
| --- | --- |
| **Build robot from YAML** | 从一份机器人文件在新设计里建出机器人。 |
| **Export parameter table** | 把用户参数和每个配置行的关键点写成一个 JSON 文件。 |

**Build robot from YAML** 的对话框有这几项：

| 项 | 内容 |
| --- | --- |
| Robot file or name | [机器人文件](robot-files.md)的路径，或者库里机器人的名字，例如 `asimpledog`。 |
| Choose a file | 打开文件选择框，把选中的路径填到上一项。 |
| Link style | 用哪种[连杆样式](links.md)来画。第一项是照机器人文件里的样式。 |
| Presets as configuration rows | 把机器人文件里的每个预设加成 Configurations 表的一行。 |

Fusion 自带的 Python 里没有 NumPy 和 MuJoCo，所以读机器人文件、写零件清单这一步，插件交给运行 `bones fusion-addin` 的那个 Python 去做。
环境换了位置或者升级了本包之后，重新运行一次 `bones fusion-addin`。

| 选项 | 含义 |
| --- | --- |
| `--dir 文件夹` | 把 `Bones` 文件夹写到这个文件夹里。 |
| `--python 路径` | 插件调用哪个 Python。 |

## 脚本文件夹

```bash
bones to-fusion asimpledog --variants 3 -o fusion
```

```text
fusion/asimpledog_build: 17 links, 16 joints, 29 parameters, 13 configuration rows
fusion/robot_export: writes a design's parameters and key points to a file for 'from-fusion'
```

用 Python：

```python
from robot_bones import Design

dog = Design.load("asimpledog")
dog.to_fusion("fusion", variants=dog.sample(3, spread=0.25, seed=0))
```

每个文件夹里有脚本、它的 manifest 和一份 builder 的拷贝，所以没装本包的电脑上，Fusion 也能运行。

| 选项 | 含义 |
| --- | --- |
| `--set 名字=数值`、`--preset 名字` | 要建的是哪个设计。 |
| `--variants N`、`--spread`、`--seed`、`--only` | 加 N 个采样出来的变体，各占一个配置行。 |
| `--no-presets` | 不把机器人文件里的预设加成配置行。 |
| `--link-style 名字` | 用哪种[连杆样式](links.md)来画。 |
| `--plan 文件` | 只把零件清单写到这个文件。插件用的就是这个选项。 |

运行脚本文件夹：

1. 在 Fusion 里打开 **Utilities > Add-Ins > Scripts and Add-Ins**。
2. 点 **+**，选 **Script or add-in from device**，再选 `asimpledog_build` 文件夹。
3. 运行脚本。进度条显示已经建好的关节数，中途可以取消，再运行一次会接着建。

## Fusion 里建出来的设计

想让机器人立着显示，先把 Fusion 的默认建模方向设成 Z 轴向上。

插件和建模脚本都会新开一个设计，在里面建出：

- 机器人文件的每个参数、电机的每个尺寸各一个用户参数，例如 `thigh_len`、`rs06_d_body`；
- 每个关节一个角度参数 `q_<关节名>`；
- 每种电机一个零部件（component），每根连杆一个零部件，[关键点](motors.md)做成构造点；
- 每个关节一个转动关节（revolute joint），角度就是 `q_<关节名>`；
- Configurations 表里的配置行（configuration row）：初始位姿、零位、每个预设、每个变体各一行。

设计里每个长度都是用户参数的表达式。在 Fusion 里改 `thigh_len`，整个设计跟着变。

连杆上的实体和 MuJoCo 一侧相同：球、长方体、圆柱和圆杆。会弯的杆是一个扫掠出来的实体：

- 带 [bulge](links.md) 的杆沿一段圆弧走；
- `bent` 样式的杆是几段直杆加圆角，两个面成角度时是 L 形，两个面平行时是 Z 形。

这些杆的路径点和圆角半径也是表达式，所以改 `shank_bulge`、`shank_bulge_angle` 或者各个长度，杆都跟着变。

建完后，每个实体、每个关键点都和零件清单（part list）逐一对比，并显示结果：

```text
key points: largest distance from MuJoCo 0.00000 mm over 13 configuration rows
```

建模不保存设计，需要保留的话请自己保存。

零件表里只有装在关节上的电机。机器人文件里写了 `motor_at` 时，`bones to-fusion` 和插件会停下来，并列出是哪些关节。
自带的机器人里，`asimpledog`、`motor_demo`、`anymal_b`、`anymal_c`、`ur5e` 可以在 Fusion 里建出来。

## 把数值从 Fusion 读回来

1. 在 Fusion 里运行 **Export parameter table** 命令，或者运行 `robot_export` 文件夹里的脚本。它会问文件名，然后写出一个 JSON 文件。
2. 读这个文件：

```bash
bones from-fusion asimpledog_fusion.json --all -o from_fusion
```

对每个配置行，这条命令会：

- 找出和机器人文件不一样的参数值、电机尺寸和关节角；
- 写出这个设计的 MJCF；
- 打印 Fusion 和 MuJoCo 两边关键点之间的最大距离。

只要有一行的距离超过 `--tol`（默认 0.01 mm），命令的退出码就是 1。

插件建出来的设计记着它的机器人文件在哪，`from-fusion` 读的就是那份文件。要换一个机器人，用 `--robot` 给名字或者文件路径。

用 Python：

```python
design = Design.from_fusion("asimpledog_fusion.json", row="home")
print(design.overrides, design.motor_overrides, design.joint_overrides)
```

`from-fusion` 读的是用户参数和关键点。
在 Fusion 里把公式改成了数字的参数，读回来是一个固定值，并附一条说明。

## 在 Fusion 里的结果

| 机器人 | 在 macOS 的 Fusion 2707 上的结果 |
| --- | --- |
| `motor_demo`（一台 RS06） | 关键点偏差 0 mm。 |
| `asimpledog` | 用时 35 秒。13 个配置行，每行 52 个关键点，最大距离 0.00000 mm。在 Fusion 里改电机直径、法兰高度、一个膝关节角和小腿长度，读回来都正确。 |
| 大腿和小腿带 bulge 的 `asimpledog` | 2 个配置行用时 28 秒，44 个实体和零件清单一致。在 Fusion 里改 `shank_bulge`、`shank_bulge_angle`、`shank_len`，杆都跟着变。 |
| `bent` 样式的 `asimpledog` | 56 个实体和零件清单一致，关键点最大距离 0.00000 mm。改 `thigh_len`、`knee_y`、`hip_offset`、`haa_back`，L 形杆都跟着变。 |
| 一份继承 `asimpledog` 的机器人文件，由插件建出 | 用时 30 秒，其中零件清单 0.8 秒。在 Fusion 里改的 `thigh_len` 和 `shank_bulge_angle`，经 **Export parameter table** 和 `from-fusion` 读回来正确。 |
| `g1`（29 个关节，轴线是斜的） | 89 个关键点，最大距离 0.00001 mm。建一次约 6 分钟。 |

G1 建到后面，一个关节要 10 到 20 秒。
