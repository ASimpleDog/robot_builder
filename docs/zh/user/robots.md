# 自带的机器人

`bones list` 列出包里自带的机器人。

| 名字 | 机器人 | 关节数 | 质量 |
| --- | --- | --- | --- |
| `motor_demo` | 一台 RS06 装在底座上，输出端带一根摆杆。 | 1 | 1.21 kg |
| `asimpledog` | ASimpleDog：四足，每条腿四台 RS06。 | 16 | 15.70 kg |
| `go2`、`b2` | Unitree Go2 和 B2。 | 12 | 15.21 kg、83.50 kg |
| `anymal_b`、`anymal_c` | ANYbotics ANYmal B 和 C。 | 12 | 33.33 kg、44.97 kg |
| `mini_cheetah` | MIT Mini Cheetah。 | 12 | 12.61 kg |
| `spot` | Boston Dynamics Spot。 | 12 | 50.34 kg |
| `tron1` | LimX Dynamics TRON 1，点足双足。 | 6 | 18.23 kg |
| `g1` | Unitree G1，人形。 | 29 | 37.65 kg |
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

## 对标机器人

其余 9 台来自公开模型。导入器读原模型零位时每个关节轴的位置和方向、限位、初始位姿和各连杆的质量，
然后把每个执行器换成[按峰值扭矩定尺寸的电机](motors.md)，把连杆换成球加杆。
互为镜像的肢体合成一个模板，共用一组参数。

| 名字 | 原模型 | 原模型的许可证 | 轴位置最大偏差 |
| --- | --- | --- | --- |
| `go2` | MuJoCo Menagerie，`unitree_go2` | BSD-3-Clause | 0 mm |
| `b2` | `unitreerobotics/unitree_mujoco` | BSD-3-Clause | 0 mm |
| `anymal_b` | MuJoCo Menagerie，`anybotics_anymal_b` | BSD-3-Clause | 0 mm |
| `anymal_c` | MuJoCo Menagerie，`anybotics_anymal_c` | BSD-3-Clause | 0 mm |
| `mini_cheetah` | `Improbable-AI/rapid-locomotion-rl`（URDF） | MIT | 0 mm |
| `spot` | MuJoCo Menagerie，`boston_dynamics_spot` | BSD-3-Clause | 0 mm |
| `tron1` | `limxdynamics/robot-description`，`PF_TRON1A` | Apache-2.0 | 0 mm |
| `g1` | MuJoCo Menagerie，`unitree_g1` | BSD-3-Clause | 0.03 mm |
| `ur5e` | MuJoCo Menagerie，`universal_robots_ur5e` | BSD-3-Clause | 0 mm |

偏差指零位时生成模型和原模型各关节轴线之间的距离。
原模型的数据记在每个文件的 `meta.source_joints` 里，测试每次都会重新核对。

质量和力矩上限：

- 每台的总质量和原模型一致。`g1` 是 37.7 kg，原模型是 33.3 kg。
- Spot 的髋取 45 N·m、膝取 115 N·m，来自 Spot SDK 的 URDF。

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
命令会打印原模型和结果之间最大的轴位置偏差。

要重新导入对标机器人，先取回各个原模型仓库，再运行 `tools/import_benchmarks.py`。脚本开头的 docstring 里列了这些仓库。
