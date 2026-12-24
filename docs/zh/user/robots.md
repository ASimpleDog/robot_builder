# 自带的机器人

`bones list` 列出包里自带的机器人。

| 名字 | 机器人 | 关节数 | 质量 |
| --- | --- | --- | --- |
| `motor_demo` | 一台 RS06 装在底座上，输出端带一根摆杆。 | 1 | 1.21 kg |
| `asimpledog` | ASimpleDog：四足，每条腿四台 RS06。 | 16 | 15.70 kg |
| `go2`、`b2` | Unitree Go2 和 B2。 | 12 | 15.20 kg、83.50 kg |
| `anymal_b`、`anymal_c` | ANYbotics ANYmal B 和 C。 | 12 | 33.33 kg、44.96 kg |
| `mini_cheetah` | MIT Mini Cheetah。 | 12 | 12.39 kg |
| `spot` | Boston Dynamics Spot。 | 12 | 50.34 kg |
| `tron1` | LimX Dynamics TRON 1，点足双足。 | 6 | 18.23 kg |
| `g1` | Unitree G1，人形。 | 29 | 33.35 kg |
| `ur5e` | Universal Robots UR5e，固定基座的机械臂。 | 6 | 21.00 kg |

## ASimpleDog

每条腿四个关节：髋俯仰（HFE）、髋外展（HAA）、髋旋转（HR）、膝（KFE）。
16 台电机都是 RS06。最主要的两个参数是 `thigh_len`（196.5 mm）和 `shank_len`（268.5 mm）。

文件里有 8 个预设。每个预设把四个 HR 关节锁在某个角度，剩下 12 个关节，
并各有自己的站立位姿，机身离地 350 mm。

| 预设 | 布置 |
| --- | --- |
| `circular_000`、`circular_030`、`circular_060`、`circular_090` | 四个 HR 关节都在 0°、30°、60° 或 90°，右侧两条腿符号相反。 |
| `knees_axial_inward` | 前腿 HR 在 0°，后腿 HR 在 180°。 |
| `knees_axial_outward` | 前腿 HR 在 180°，后腿 HR 在 0°。 |
| `knees_radial_inward` | 前腿 HR 在 38°，后腿 HR 在 142°，每条腿各有正负号。 |
| `knees_radial_outward` | 前腿 HR 在 142°，后腿 HR 在 38°，每条腿各有正负号。 |

```python
from robot_bones import Design

layouts = [Design.load("asimpledog", preset=name) for name in Design.load("asimpledog").presets]
```

(hip-rotation)=
### 髋旋转角

`hip_rotation` 是腿的 twist angle，也就是四个 HR 关节在初始位姿下的角度。
左侧两条腿取 `+hip_rotation`，右侧两条腿取 `-hip_rotation`。正值让膝盖朝外转，负值朝里转。
默认 0°，范围 -90° 到 90°。

脚留在原地：每条腿的 HFE、HAA、KFE 换成能让脚保持原位的角度。
30° 时左前腿站在 HFE 45.75°、HAA 30.96°、KFE -84.35°。
HAA 朝机身中线一侧的限位是 40°，膝盖朝里转超过 45° 就会碰到。
再往里转，HAA 停在限位上，脚落在这条腿够得到的最近位置。
-90° 时每只脚朝外多出 17 mm，机身高 26 mm。

HR 仍然是带电机的关节，所以机器人还是 16 个关节。要 12 个关节的机器人，就把 HR 锁住：

```python
from robot_bones import Design

twisted = Design.load("asimpledog").set(hip_rotation=30)
locked = Design.load("asimpledog").with_joints(
    {"FL_hr": {"locked": 30}, "FR_hr": {"locked": -30}, "RL_hr": {"locked": 30}, "RR_hr": {"locked": -30}}
)
```

这两台机器人的四只脚都和 0° 时站在同样的位置。预设用的是各自写好的站立位姿。

## 对标机器人

其余 9 台来自公开模型。导入器读原模型零位时每个关节轴的位置和方向、限位、初始位姿，以及各连杆的质量和质心，
然后把每个执行器换成[按峰值扭矩定尺寸的电机](motors.md)，把连杆换成圆杆。
互为镜像的肢体合成一个模板，共用一组参数。

导入器把每台电机都放在它的关节上，再让各连杆的质量和质心与原模型一致：

- 电机的输出端面落在关节点上，一条腿的几根杆因此在同一个平面里。
- 电机沿关节轴移动（`motor_shift`），直到承载它的连杆的质心和原模型一致。
- 剩下的差由连杆的 `com` 补上。
- 原模型的连杆比装在它上面的电机部件还轻，或者质心仍然太靠近关节时，电机减轻。

`motor_shift`、`com` 的写法见[机器人文件](robot-files.md)。

关节也可以直接用[电机库](motors.md)里的电机，尺寸、质量和扭矩都按那款电机来。
`go2` 的膝关节装的是 RobStride 10P（42 N·m，0.46 kg）。原模型的膝关节是 45.4 N·m，实机上这台电机在大腿上端。
电机库里 10P 的扭矩最接近，用它之后 `go2` 每根连杆的质心都和原模型一致。

```bash
bones import go2.xml go2 --motor calf=rs10p
```

`calf` 是匹配关节名的正则表达式。Python 里写 `import_model(xml, name, motors={"calf": "rs10p"})`。

关节的阻尼默认取自电机。加上 `--damping source`，每个关节沿用原模型里这个关节的阻尼，
写在机器人文件关节的 `damping` 上。原模型里没有阻尼的关节写成 `damping: 0`。
对标机器人里有五台的原模型写了关节阻尼，它们就是这样导入的：

| 机器人 | 关节阻尼（N·m·s/rad） |
| --- | --- |
| `go2` | 2 |
| `b2`、`anymal_b`、`anymal_c` | 1 |
| `tron1` | 0.01 |

`mini_cheetah`、`spot`、`g1`、`ur5e` 的原模型关节上没有阻尼，这四台用电机的阻尼。

```bash
bones import go2.xml go2 --motor calf=rs10p --damping source
```

Python 里写 `import_model(xml, name, damping="source")`。

关节伺服的增益按电机的峰值扭矩取。`--servo-gain K` 把增益乘 K，并在机器人文件里写上选项 `servo_gain`。
`spot` 导入时用的是 3。下表是各台四足在平地上把伺服目标定在初始姿态、过 5 s 之后的情况。

| 机器人 | `servo_gain` | 机身下沉 | 关节最大扭矩占上限 |
| --- | --- | --- | --- |
| `asimpledog` | 1 | 2.2 cm | 28 % |
| `go2` | 1 | 2.5 cm | 19 % |
| `b2` | 1 | 3.1 cm | 23 % |
| `anymal_b` | 1 | 3.2 cm | 27 % |
| `anymal_c` | 1 | 2.2 cm | 18 % |
| `mini_cheetah` | 1 | 2.1 cm | 22 % |
| `spot` | 3 | 2.3 cm | 42 % |

`servo_gain` 为 1 时，Spot 下沉 12.0 cm，后腿膝关节的电机碰到地面。

```bash
bones import spot.xml spot --servo-gain 3
```

Python 里写 `import_model(xml, name, servo_gain=3)`。

`ur5e` 是关节模组串起来的机械臂，每台电机都装在带它的那根连杆的端头里。
加上 `--slide link`，导入器把每台电机居中放在带它的连杆上，不再为了质心去移动电机，
各连杆的质心由连杆的 `com` 给出。

```bash
bones import ur5e.xml ur5e --slide link
```

Python 里写 `import_model(xml, name, slide="link")`。

| 名字 | 原模型 | 原模型的许可证 | 轴位置最大偏差 | 连杆质心最大偏差 |
| --- | --- | --- | --- | --- |
| `go2` | MuJoCo Menagerie，`unitree_go2` | BSD-3-Clause | 0 mm | 0 mm |
| `b2` | `unitreerobotics/unitree_mujoco` | BSD-3-Clause | 0 mm | 0.3 mm |
| `anymal_b` | MuJoCo Menagerie，`anybotics_anymal_b` | BSD-3-Clause | 0 mm | 0 mm |
| `anymal_c` | MuJoCo Menagerie，`anybotics_anymal_c` | BSD-3-Clause | 0 mm | 0 mm |
| `mini_cheetah` | `Improbable-AI/rapid-locomotion-rl`（URDF） | MIT | 0 mm | 37.6 mm |
| `spot` | MuJoCo Menagerie，`boston_dynamics_spot` | BSD-3-Clause | 0 mm | 0.7 mm |
| `tron1` | `limxdynamics/robot-description`，`PF_TRON1A` | Apache-2.0 | 0 mm | 0.3 mm |
| `g1` | MuJoCo Menagerie，`unitree_g1` | BSD-3-Clause | 0.03 mm | 1 mm |
| `ur5e` | MuJoCo Menagerie，`universal_robots_ur5e` | BSD-3-Clause | 0 mm | 26.7 mm |

轴位置偏差指零位时生成模型和原模型各关节轴线之间的距离。
原模型的数据记在每个文件的 `meta.source_joints` 里，测试每次都会重新核对。
最后一列比的是每根连杆连同电机的质心和原模型连杆的质心。

每台的总质量和原模型一致。
膝电机在膝关节上，腿绕自身各关节轴的转动惯量是原模型的 1.08 到 1.52 倍（`go2`）和 0.97 到 1.96 倍（`b2`）。
Spot 的髋取 45 N·m、膝取 115 N·m，来自 Spot SDK 的 URDF。

## 外观包

外观包（skin）里是原模型的外观网格，每台简化到约 8 万个三角形，不带纹理。
用它可以把真机的样子叠在参数化模型上：

```bash
bones build go2 --skin -o out/go2.xml
```

网格固定在连杆坐标系上，对应原机器人的尺寸。

每个外观包的来源和许可证列在仓库的 `NOTICE` 里。

## 导入自己的模型

```bash
bones import my_robot.xml my_robot --label "My robot"
```

这条命令读一个 MuJoCo 模型，写出 `my_robot.yaml`；模型带网格时，还会写一个外观包。
文件写到 `$BONES_HOME/robots/` 和 `$BONES_HOME/skins/`；没设这个变量时写进包自带的库。
命令会打印原模型和结果之间最大的轴位置偏差和连杆质心偏差。

要重新导入对标机器人，先取回各个原模型仓库，再运行 `tools/import_benchmarks.py`。脚本开头的 docstring 里列了这些仓库。
