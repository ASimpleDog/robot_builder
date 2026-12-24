# 电机

电机（motor）画成三个同轴圆柱：壳体、背部凸起、输出法兰，每个圆柱有一个直径和一个高度。背面没有凸起的电机不写 `d_back` 和 `h_back`。

## 尺寸

| 名字 | 含义 | RS06（mm） |
| --- | --- | --- |
| `d_body`、`h_body` | 壳体的直径和高度。高度从安装面量到背部凸起的根部。 | 88、33 |
| `d_back`、`h_back` | 背部凸起的直径和高度。 | 70、16 |
| `d_flange`、`h_flange` | 输出法兰的直径，以及它的外端面高出安装面多少。 | 37、1.5 |

机器人文件的公式里用 `<别名>_<名字>` 读这些尺寸，例如 `rs06_h_flange`。

## 坐标系和关键点

电机的原点在安装面（mounting face）的中心。安装面是输出轴一侧与固定件贴合的那个面。
z 轴是转轴，指向输出端；x 轴指向出线口。

每台电机有三个关键点（key point）。MuJoCo 模型里每个点上有一个 site，Fusion 设计里是一个构造点。

| 关键点 | 在电机坐标系里的位置 | 含义 |
| --- | --- | --- |
| `<关节名>_mount` | (0, 0, 0) | 安装面中心，设计基准。 |
| `<关节名>_out` | (0, 0, `h_flange`) | 输出法兰外端面的圆心。 |
| `<关节名>_back` | (0, 0, −(`h_body` + `h_back`)) | 背面中心。 |

打印一台机器人的关键点：

```bash
bones keypoints motor_demo
```

```text
# motor_demo: key points in the world frame at the home pose, mm (base at z = 120.0)
motor_mount                       0.000      0.000    120.000
motor_back                        0.000      0.000     71.000
motor_out                         0.000      0.000    121.500
```

在 Python 里，`design.keypoints()` 给出同样的点，坐标在基座坐标系里。

## 哪些部分会转

壳体和背部凸起属于父连杆，法兰和一个绿色标记属于子连杆。
关节转动时，标记会离开壳体上的零位刻线，能直接看出转了多少。

## 属性

| 属性 | 在模型里的用途 | RS06 |
| --- | --- | --- |
| `mass` | 电机质量，kg。其中 `rotor_mass_frac` 这一部分随子连杆转动。 | 0.621 |
| `tau_peak` | 执行器的力矩上限，N·m。 | 36 |
| `tau_rated` | 额定力矩，N·m。 | 11 |
| `gear_ratio`、`rotor_inertia` | 关节的 armature 等于 `rotor_inertia * gear_ratio²`。 | 9、1.02e-4 kg·m² |
| `speed_noload` | 速度上限，rpm。 | 480 |
| `damping`、`frictionloss` | 关节的阻尼和摩擦。 | 0.05 N·m·s/rad、0.15 N·m |

每个关节配一个位置伺服，`kp = 1.43 * tau_peak`，`kd = 0.071 * tau_peak`。
机器人文件的选项 `servo_gain` 把整台机器人每个关节的这两个值都乘上它。
只想改某一个关节，就在这个关节上写 `kp` 和 `kd`。
关节上还可以写 `damping`（N·m·s/rad），这个关节就用它，不用电机的阻尼。

## 电机库

包里自带四个厂家的 47 款电机：

| 厂家 | 款数 | 峰值扭矩 N·m | 质量 kg |
| --- | --- | --- | --- |
| RobStride（灵足时代） | 10 | 5.5 到 120 | 0.191 到 1.42 |
| Damiao（达妙） | 24 | 3 到 400 | 0.15 到 2.7 |
| CubeMars | 12 | 4.1 到 120 | 0.19 到 0.94 |
| Unitree（宇树） | 1 | 23.7 | 0.53 |

`bones motors` 打印全部电机，加一个 `vendor` 条件就只列一家的：

```bash
bones motors vendor=RobStride
```

```text
name         peak N·m  rated   rpm  ratio     kg   D mm   L mm  label
rs05              5.5    1.6   480   7.75  0.191   46.0   47.0  RobStride RS05
edulite05           6    1.8   430      9  0.242   46.0   47.0  RobStride EduLite05
rs00               14      5   315     10  0.310   57.0   52.1  RobStride RS00
rs01               17      6   315   7.75  0.380   78.5   40.5  RobStride RS01
rs02               17      6   410   7.75  0.405   78.5   45.5  RobStride RS02
rs02_ip67          17      6   410   7.75  0.490   81.0   48.0  RobStride RS02 IP67
rs06               36     11   480      9  0.621   88.0   50.5  RobStride RS06
rs10p              42     14   125     25  0.460   57.0   60.6  RobStride 10P
rs03               60     20   200      9  0.880  106.0   56.6  RobStride RS03
rs04              120     40   200      9  1.420  120.0   55.7  RobStride RS04
```

`D` 是三个圆柱里最大的直径，`L` 是从背面到法兰外端面的长度。

查看器里有一个页面把这张表做成了带图片的卡片，可以筛选，每款电机有一页数值，见[电机库](#motor-library)。

电机文件里还有 `vendor`（厂家）和 `catalog` 一栏。`catalog` 放手册上的数据：`voltage`、`voltage_min`、`voltage_max`、`kt`、`current_rated`、`current_peak`、`poles`、`encoders`、`protection`。
这些数据模型用不到，是留给检索用的。

## 厂家模型

RobStride、达妙和 CubeMars 的电机在 `library/motor_skins/` 里各有一份厂家模型的网格，由各家公开的 STEP 文件转成。
网格放在电机坐标系里：安装面在 `z = 0`，输出端朝 `+z`，出线口朝 `+x`。
[电机库](#motor-library)页面把网格和三个圆柱叠在一起画。

| 厂家 | STEP 文件 |
| --- | --- |
| RobStride | [RobStride/Product_Information](https://github.com/RobStride/Product_Information) |
| 达妙 | [dmBots](https://github.com/dmBots)，每款电机一个仓库 |
| CubeMars | [Darrell-Song/CubeMars](https://github.com/Darrell-Song/CubeMars) |

重新生成某一家的网格：

```bash
git clone https://github.com/RobStride/Product_Information
uv run --isolated --with cadquery-ocp python tools/import_motor_skins.py robstride Product_Information --measure
```

第一个参数写 `robstride`、`damiao` 或 `cubemars`，第二个参数是放这家文件的文件夹。
达妙的文件夹里放各个电机仓库的克隆。
加 `--measure` 会把每个模型的外轮廓和电机文件里的尺寸并排打印出来。
自己的电机用 `robot_bones.skins.write_motor_pack` 写网格，文件在 `$BONES_HOME/motor_skins/<名字>.rgsk`。

## 检索电机

在命令后面写条件，电机要同时满足所有条件：

```bash
bones motors "tau_peak>=20" "mass<0.5" --sort=-torque_density
```

```text
name         peak N·m  rated   rpm  ratio     kg   D mm   L mm  label
dm_j4340           40     12    56     40  0.362   57.0   53.3  Damiao DM-J4340-2EC
dm_j4340p          40     12    56     40  0.381   57.0   56.5  Damiao DM-J4340P-2EC
rs10p              42     14   125     25  0.460   57.0   60.6  RobStride 10P
ak45_36            24      8    52     36  0.349   55.0   54.5  CubeMars AK45-36 V3.0 KV80
ak80_9             22      9   570      9  0.490   98.0   38.5  CubeMars AK80-9 V3.0 KV100
```

条件的写法是 `<名字> <运算符> <值>`，运算符有 `>=`、`<=`、`>`、`<`、`=`。
`--sort` 后面跟一个名字，名字前加 `-` 表示从大到小。`--json` 打印每台电机的全部数据。

| 条件里能用的名字 | 含义 |
| --- | --- |
| `d_body`、`h_body`、`d_back`、`h_back`、`d_flange`、`h_flange` | 六个尺寸，mm。 |
| `tau_peak`、`tau_rated`、`mass`、`gear_ratio`、`speed_noload`、`rotor_inertia`、`damping`、`frictionloss` | 属性。 |
| `voltage`、`kt`、`current_peak`、`poles`、`encoders`、`protection` 等 `catalog` 里的项 | 手册数据。 |
| `diameter`、`length` | 最大直径、从背面到法兰端面的长度，mm。 |
| `armature` | `rotor_inertia * gear_ratio²`，kg·m²。 |
| `torque_density` | 峰值扭矩除以质量，N·m/kg。 |
| `name`、`label`、`vendor` | 文字。用 `=` 比较时不分大小写。 |

在 Python 里做同样的检索：

```python
from robot_bones import find_motors

for motor in find_motors("tau_peak >= 20", "mass < 0.5", sort="-torque_density"):
    print(motor.file, motor.properties["tau_peak"], motor.properties["mass"])

light = find_motors(tau_peak=(10, None), vendor="RobStride", sort="mass")
print([motor.file for motor in light])
```

关键字条件可以是一个值、一对 `(下限, 上限)`（不限的一端写 `None`），或者一个判断函数。
`find_robots` 用同样的写法检索机器人，例如 `find_robots("ndof = 12", motor="rs06")`。

## 在机器人里选用库里的电机

机器人文件里写电机文件的名字：

```yaml
motors:
  m: {file: rs03}
```

在 Python 里，`use_motor` 把机器人文件里的电机换成库里的另一台：

```python
from robot_bones import Design

dog = Design.load("asimpledog")
big = dog.use_motor("rs06", "rs03")
print(round(dog.info["mass"], 2), round(big.info["mass"], 2))
```

别名 `rs06` 不变，所以机器人文件里的公式读到的是新电机的尺寸。
在查看器里，**电机**页下方列出了电机库，点一行就换用那台电机。

## 转接盘

机器人可以在电机的输出法兰上装一个转接盘。转接盘是机器人的零件，所以写在机器人文件里、电机的旁边：

```yaml
motors:
  rs06: {file: rs06, adapter: {d: 50, h: 8}}
```

`d` 是直径，`h` 是厚度，单位 mm。转接盘随子连杆转动，子连杆从转接盘的外端面开始。
公式里用 `rs06_d_adapter` 和 `rs06_h_adapter` 读这两个值。

## 按峰值扭矩定一台电机的尺寸

```yaml
motors:
  m45: {generic: {tau_peak: 45, gear_ratio: 6}}
```

这样写的电机按峰值扭矩定尺寸：

- 质量取 `0.0653 * tau_peak ** 0.666` kg，这是从公开的执行器数据拟合出的趋势；
- 体积按 RS06 的平均密度算，各圆柱的比例也照 RS06；
- 转子惯量取 `27.2 * r ** 4`，`r` 是壳体半径，单位 m。

条目里写 `mass` 可以指定质量（kg）：`{generic: {tau_peak: 45, mass: 0.6}}`。
这时电机的尺寸按这个质量算，转子惯量仍按扭矩对应的尺寸算。

[自带的对标机器人](robots.md)用的是这种电机。

## 添加电机文件

在 `$BONES_HOME/motors/` 里放一个 `<名字>.yaml`：

```yaml
name: my_motor
label: My motor
vendor: My company
geometry: {d_body: 60, h_body: 25, d_back: 45, h_back: 10, d_flange: 28, h_flange: 1.5}
properties: {mass: 0.3, tau_peak: 12, gear_ratio: 6, speed_noload: 300}
catalog: {voltage: 24, poles: 14}
```

`vendor` 和 `catalog` 可以不写。放好后，这台电机会出现在 `bones motors` 的表里和查看器的电机库页面上，机器人文件里写 `motors: {m: {file: my_motor}}` 就能用。
