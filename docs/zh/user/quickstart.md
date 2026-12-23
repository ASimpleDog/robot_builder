# 快速上手

这一页生成一台机器人，改两个长度，把文件写出来，再打开看一眼。

## 用 Python 生成

```python
from robot_bones import Design

dog = Design.load("asimpledog")
print(dog.info["ndof"], dog.info["mass"], dog.info["base_height"])
# 16 个关节，15.70 kg，机身离地 0.365 m

longer = dog.set(thigh_len=220, shank_len=290)  # 长度单位是 mm
paths = longer.save("out")
```

`save` 在 `out/` 里写出三个文件：

| 文件 | 内容 |
| --- | --- |
| `asimpledog.xml` | MuJoCo 模型（MJCF），带地面、传感器和初始位姿的关键帧。 |
| `asimpledog.urdf` | 同一台机器人的 URDF，形状全是基本体。 |
| `asimpledog.actuators.json` | 每个关节的增益、限位、armature 和初始角度。 |

`Design.load` 接受自带机器人的名字，也接受机器人文件的路径。名字见[自带的机器人](robots.md)。

## 用命令行做同样的事

```bash
bones build asimpledog --set thigh_len=220 --set shank_len=290 -o out/asimpledog.xml
bones urdf asimpledog --set thigh_len=220 --set shank_len=290 -o out/asimpledog.urdf
```

## 看一眼机器人

```bash
bones serve --open
```

这条命令在 `http://127.0.0.1:8765` 启动[网页查看器](viewer.md)并打开浏览器。
在 Python 里调用 `longer.view()` 可以直接显示某个设计。

## 写一批设计

```python
from robot_bones import Design, write_designs

dog = Design.load("asimpledog")
batch = [dog, *dog.sample(16, spread=0.25, seed=0)]
write_designs(batch, "batch")
```

`batch/` 里有 17 个模型和一张 `params.csv`，每个设计占一行。各列的含义见[用 Python 生成机器人](python.md)。

## 接下来

- [用 Python 生成机器人](python.md)：改数值、写批次、读结果。
- [机器人文件](robot-files.md)：写一台自己的机器人。
- [Autodesk Fusion](fusion.md)：在 Fusion 里建出同一台机器人。
