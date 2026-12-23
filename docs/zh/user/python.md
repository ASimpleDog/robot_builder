# 用 Python 生成机器人

Python 代码的入口是 `Design`。一个设计（design）就是一台机器人加一组数值。
设计本身不会变：凡是改数值的方法，返回的都是新的设计。

## 读入机器人

```python
from robot_bones import Design

dog = Design.load("asimpledog")  # 自带的机器人
mine = Design.load("robots/my_robot.yaml")  # 机器人文件
```

想在代码里直接写一台机器人，用 `RobotSpec`，见[机器人文件](robot-files.md)。

## 查看一个设计

| 调用 | 结果 |
| --- | --- |
| `design.parameters` | 参数列表，带数值、范围、单位和说明。 |
| `design.params` | 参数名到数值的字典。 |
| `design.joint_names` | 能动的关节的名字，顺序和模型里一致。 |
| `design.presets` | 机器人文件里的预设（preset）名字。 |
| `design.info` | `ndof`、`mass`（kg）、`base_height`（m）和 `nbody`。 |
| `design.keypoints()` | [关键点](motors.md)坐标，单位 mm，在基座坐标系里，取初始位姿。 |

数值不是由公式算出来的参数，`independent` 为真。采样时只有这类参数会变。

## 改数值

```python
longer = dog.set(thigh_len=220, shank_len=290)  # 参数，单位 mm 或度
strong = dog.with_motor("rs06", d_body=95, tau_peak=40)  # 电机的尺寸和属性
crouch = dog.with_joints(FL_kfe=-100, FR_kfe=100)  # 初始角度，单位度
locked = dog.with_joints({"FL_hr": {"locked": 30}})  # 把关节锁在某个角度
preset = dog.with_preset("circular_030")  # 机器人文件里的预设
bent = dog.with_options(link_style="bent")  # 选项
```

名字写错会抛出 `SpecError`，报错信息里列出所有可用的名字。

## 取得输出

```python
model = longer.model()  # mujoco.MjModel
xml = longer.mjcf()  # MJCF 文本
urdf = longer.urdf()  # URDF 文本
table = longer.actuators()  # 每个关节的增益和限位
longer.save("out", isaaclab=True)
```

各个文件的内容见 [MJCF、URDF 和 Isaac Lab](outputs.md)。

## 生成很多设计

`sample` 随机采样，`grid` 把列出的数值两两组合。

```python
batch = dog.sample(64, spread=0.2, seed=1)
legs = dog.sample(64, spread=0.3, seed=1, only=["thigh_len", "shank_len"])
table = dog.grid(thigh_len=[180, 200, 220], shank_len=[250, 280])  # 6 个设计
```

- `spread` 是比例。`spread=0.2` 时每个数值最多变化 20%，并且不会超出参数自己的范围。
- `seed` 相同，得到的设计就相同。
- `only` 把采样限制在列出的几个参数上。

## 写一个批次给 learning 实验用

```python
from robot_bones import write_designs

result = write_designs([dog, *batch], "batch")
```

文件夹里会有这些文件：

| 文件 | 内容 |
| --- | --- |
| `<序号>_<标签>.xml` | 一个设计的 MJCF。 |
| `<序号>_<标签>.urdf`、`.actuators.json` | 一个设计的 URDF 和执行器参数表。 |
| `params.csv` | 每个设计一行。 |
| `dataset.json` | 各列的含义、单位和范围，以及没能生成的设计。 |
| `isaaclab_assets.py` | 每个设计的 Isaac Lab 配置。 |

`params.csv` 的列：

| 列 | 含义 |
| --- | --- |
| `index`、`label`、`file` | 设计的序号、标签和 MJCF 文件名。 |
| 各设计之间有差别的参数，每个一列 | 数值，单位 mm 或度。 |
| `mass_kg`、`base_height_m`、`ndof` | 总质量、初始位姿下基座的高度、关节数。 |
| `stand_ok` | 能把初始位姿保持 2 s 记为 1。 |
| `stand_tilt_deg`、`stand_drop_mm` | 站立测试结束时机身的倾角和下降的高度。 |
| `stand_torque_frac` | 测试中最大的关节力矩占电机峰值力矩的比例。 |

生成失败的设计不进表，`result["failed"]` 和 `dataset.json` 里记着它和报错。

站立测试用导出模型里的伺服增益保持初始位姿。
`asimpledog` 取 `spread=0.25`、`seed=0` 时，17 个设计里有 12 个通过。
训练前可以按 `stand_ok` 这一列筛掉站不住的设计，也可以传 `stand_seconds=0` 跳过测试。

## 送进 Fusion，再读回来

```python
scripts = dog.to_fusion("fusion", variants=dog.sample(3))
back = Design.from_fusion("asimpledog_fusion.json", row="home")
```

这两步的说明见 [Autodesk Fusion](fusion.md)。

## 保存一个设计

```python
longer.save_spec("robots/long_dog.yaml")  # 把这组数值写成机器人文件
same = Design.load("robots/long_dog.yaml")
```

## 显示一个设计

```python
longer.view()  # 启动网页查看器，按 Ctrl+C 结束
```
