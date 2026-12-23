# 机器人文件

机器人文件（robot file）是一份 YAML，描述一台机器人。同样的内容也可以在 Python 里用 `RobotSpec` 来写，两种写法结果相同。

## 单位和坐标系

- 长度单位是 mm，角度单位是度。
- x 轴向前，y 轴向左，z 轴向上。
- 零位（zero pose）时，每个连杆坐标系都和基座连杆的坐标系平行。
  所以文件里写的位置，就是零位时沿机器人各个方向的偏移，不用算旋转。
- 连杆坐标系的原点，在驱动这根连杆的电机的输出端面中心。

## 一个小例子

```yaml
name: one_leg
label: One leg
params:
  thigh: {value: 200, min: 120, max: 300, desc: hip axis to knee axis}
  shank: {expr: 1.2 * thigh}
motors:
  rs06: {file: rs06}
base:
  name: trunk
  shape: {type: box, size: [200, 120, 80]}
  mass: 2.0
  children:
    - name: hip
      motor: rs06
      out: [0, 75, 0]
      z: [0, 1, 0]
      range: [-90, 90]
      init: 30
      link:
        name: thigh
        children:
          - name: knee
            motor: rs06
            out: [0, 0, -thigh]
            z: [0, 1, 0]
            range: [-150, 0]
            init: -60
            link:
              name: shank
              foot: {pos: [0, 0, -shank], r: 18}
```

同一台机器人用 Python 写：

```python
from robot_bones import RobotSpec

spec = RobotSpec("one_leg", label="One leg")
spec.param("thigh", 200, min=120, max=300, desc="hip axis to knee axis")
spec.param("shank", expr="1.2 * thigh")
spec.motor("rs06")
trunk = spec.base("trunk", shape={"type": "box", "size": [200, 120, 80]}, mass=2.0)
hip = trunk.joint("hip", motor="rs06", out=[0, 75, 0], z=[0, 1, 0], range=(-90, 90), init=30)
thigh = hip.link("thigh")
knee = thigh.joint("knee", motor="rs06", out=[0, 0, "-thigh"], z=[0, 1, 0], range=(-150, 0), init=-60)
knee.link("shank", foot={"pos": [0, 0, "-shank"], "r": 18})

design = spec.design()
print(spec.to_yaml())
```

仓库里的 `examples/make_a_robot.py` 用模板（template）写了一台两条腿的机器人。

## 参数

```yaml
params:
  thigh_len: {value: 196.5, min: 120, max: 300, unit: mm, desc: hip point to knee axis, group: leg}
  body_width: {expr: 2 * (hfe_face_y - rs06_h_flange)}
```

- 写了 `value` 的是独立参数。`min` 和 `max` 是采样和查看器滑块用的范围。
- 写了 `expr` 的是派生参数（derived parameter），数值跟着公式走。
- 公式里可以用前面定义过的参数和电机尺寸（`<别名>_d_body`、`<别名>_h_flange` 等），
  运算符 `+ - * / ** %`，以及函数 `sin cos tan asin acos atan atan2 sqrt abs min max radians degrees hypot`。
- 文件里所有的位置、方向、尺寸和角度，都可以写数字，也可以写公式。

## 电机

```yaml
motors:
  rs06: {file: rs06, adapter: {d: 50, h: 8}}  # 电机库里的电机文件，加上这台机器人的转接盘
  m45: {generic: {tau_peak: 45}}              # 按峰值扭矩定尺寸的电机；加 mass: 0.6 可以指定质量（kg）
  small:
    geometry: {d_body: 60, h_body: 25, d_back: 45, h_back: 10, d_flange: 28, h_flange: 1.5}
    properties: {mass: 0.3, tau_peak: 12}
```

尺寸、属性、电机库和转接盘见[电机](motors.md)。

## 关节和连杆

一条关节条目把一台电机装到父连杆上，并带着子连杆。

| 键 | 含义 |
| --- | --- |
| `name` | 关节名。 |
| `motor` | 电机的别名。 |
| `out`、`pos` 或 `center` | 电机在父连杆坐标系里的位置，三者写一个：输出法兰外端面的圆心、安装面的中心、电机的中心。 |
| `z` | 电机轴的方向，从背面指向输出端。 |
| `x` | 出线口的方向，可以不写。 |
| `sign` | 关节绕 `sign * z` 转，默认 1。 |
| `motor_shift` | 电机沿自己的轴移动多少 mm，正值朝输出端。关节点和子连杆的位置不变。 |
| `motor_at` | 电机不在关节上：这是电机中心的位置，写在承载它的连杆的坐标系里。见[电机不在关节上](#电机不在关节上)。 |
| `motor_on` | 和 `motor_at` 一起用：承载电机的连杆，可以是父连杆，也可以是更靠近机身的某一根。默认是父连杆。 |
| `motor_z`、`motor_x` | 和 `motor_at` 一起用：电机轴和出线口的方向。默认取 `z` 和 `x`。 |
| `range` | 关节限位。不写就没有限位。 |
| `init` | 初始位姿下的角度。 |
| `locked` | 把关节锁在这个角度。锁住的关节不算自由度。 |
| `semantic` | 关节的角色，例如 `hip_pitch`、`knee`，供在不同机器人之间做对应的代码使用。 |
| `link` | 子连杆。 |

连杆的键：

| 键 | 含义 |
| --- | --- |
| `name` | 连杆名。 |
| `shape` 或 `shapes` | 决定质量和惯量的形状，一个或多个，见[连杆](links.md)。 |
| `mass` | 结构质量，单位 kg。不写时按形状和密度计算。 |
| `com` | 结构质量的质心，写在连杆坐标系里。不写时质心在形状所在的位置。 |
| `foot` | `{pos, r}`：带触地传感器的球形足端。`mass` 是球的质量（kg），不写时按 1200 kg/m³ 的实心球计算。 |
| `mounts` | 装在连杆上的东西，例如手机，见[传感器和地形](sensors-terrain.md)。 |
| `children` | 这根连杆带的关节。 |

### 电机不在关节上

`out`、`pos`、`center` 把电机放在关节上，子连杆坐标系在输出端面（`out`、`pos`）或电机中心（`center`）。另有两个键让电机离开这个位置。

`motor_shift` 让电机留在关节轴上，沿轴移动。子连杆坐标系留在关节点，输出端面和关节点之间用一小段沿轴的杆连起来。这个值可以写公式：`motor_shift: 16.4 - thigh_y` 时，`thigh_y` 改变关节点的位置，电机在父连杆上的位置不动。

`motor_at` 让电机离开关节。这时关节是一个销轴，位置是 `out`、`pos` 或 `center` 写的那个点，`z` 是销轴的方向；整台电机连同输出法兰都算在承载它的连杆上。下面是一条腿的膝关节，膝电机在大腿上端，经连杆驱动小腿：

```yaml
- name: calf_joint
  motor: m45
  center: [0, 0, calf_z]      # 膝关节的销轴，大腿坐标系
  z: [0, 1, 0]
  motor_at: [0, -20.3, 0]     # 电机中心，大腿坐标系：在髋关节的轴上
```

查看器在销轴上画一个绿色小球，从电机到它驱动的关节画一根深色细杆。导出的模型里，执行器照样作用在这个关节上，扭矩上限、电枢惯量和阻尼取这台电机的值。

## 模板

一条肢体只写一次，写成模板，每条肢体各用一份。

```yaml
templates:
  leg:
    name: hfe
    motor: rs06
    out: [hip_x, hfe_face_y, 0]
    z: [0, 1, 0]
    link: {name: pitch_link, children: [...]}
base:
  name: trunk
  children:
    - {use: leg, prefix: FL_, reflect: [1, 1, 1]}
    - {use: leg, prefix: FR_, reflect: [1, -1, 1]}
    - {use: leg, prefix: RL_, reflect: [-1, 1, 1]}
    - {use: leg, prefix: RR_, reflect: [-1, -1, 1]}
```

- `prefix` 加在这一份里每个关节名和连杆名的前面。
- `reflect` 做镜像，`[1, -1, 1]` 是关于 xz 平面镜像。
- 在某一份上写 `joints` 可以单独改它的关节设置，例如 `joints: {haa: {range: [-220, 40]}}`。

:::{admonition} 镜像的那一份要单独写限位
:class: warning

选项 `mirror_axes: false` 时，每一份都照模板里写的限位和初始角度来用，不会自动变号。
镜像的那一份需要在 `joints` 里写自己的数值，`asimpledog` 的 HAA 关节就是这样写的。
:::

## 预设

预设是起了名字的一组参数值和关节设置。

```yaml
presets:
  circular_030:
    label: circular 30 deg
    params: {hip_offset: 81}
    joints:
      FL_hr: {locked: 30}
      FR_hr: {locked: -30}
```

使用时写 `Design.load("asimpledog", preset="circular_030")` 或 `--preset circular_030`。

## 选项

| 选项 | 默认值 | 含义 |
| --- | --- | --- |
| `floating` | `true` | 基座带自由关节。固定基座写 `false`。 |
| `mirror_axes` | `true` | 镜像的那一份，关节轴也跟着镜像。 |
| `link_style` | `bone` | 连杆的画法，见[连杆](links.md)。 |
| `link_density` | `1200` | 板和杆的密度，kg/m³。 |
| `body_density` | `654` | 没写 `mass` 的箱体的密度，kg/m³。 |
| `plate_thickness`、`rod_diameter` | `5`、`20` | 连杆形状的尺寸，mm。 |
| `ground_contact` | `true` | 机器人摔倒时，机身、连杆和电机会碰到地面。 |
| `collide_links` | `false` | 机器人自己的零件之间发生碰撞。 |
| `foot_friction` | `0.8` | 足端的摩擦系数。 |

## 可选部件，以及在别的文件基础上改

```yaml
# my_dog.yaml 里：选项 tail 打开时才生成这一项。
options: {tail: false}
params:
  tail_len: {value: 260, min: 100, max: 500, when: tail}
base:
  children:
    - when: tail
      name: tail_yaw
      motor: rs06
```

```yaml
# my_dog_tail.yaml：先读 my_dog.yaml，再把下面这些盖上去。
extends: my_dog
label: My dog with a tail
options: {tail: true}
presets: null
```

## 草稿机器人

```yaml
meta: {draft: true}
```

草稿在 Python 和命令行里按名字照常生成。
`bones list`、查看器、静态网站、`find_robots` 和 MCP 工具 `list_robots` 不列出它。
设环境变量 `BONES_DRAFTS=1` 后，这些列表里也有草稿。静态网站始终不含草稿。

## 中英文文字

```yaml
name: motor_demo
label: Single motor (RS06)
description: "The parametric motor: three coaxial cylinders, three key points and two interfaces."
params:
  arm_len: {value: 120, min: 40, max: 300, desc: Length of the swing arm, group: Link}
zh:
  label: 单电机演示（RS06）
  description: 参数化电机：三个同轴圆柱、三个关键点、两个接口。
  params: {arm_len: 摆杆长度}
  groups: {Link: 连杆}
```

`label`、`description`、参数的 `desc` 和 `group`、预设的 `label` 都用英文写。
中文文字放在 `zh` 块里，[查看器](viewer.md)的语言是中文时显示它们。

| `zh` 的键 | 内容 |
| --- | --- |
| `label`、`description` | 机器人的中文名称和说明。 |
| `params` | 各个参数的中文说明，按参数名给。 |
| `groups` | 各个分组的中文名，按英文组名给。 |
| `presets` | 各个预设的中文标签，按预设名给。 |

`Trunk`、`Hip`、`Leg`、`Arm`、`Torso`、`Chain`、`Sensors`、`Link` 这几个组名自带中文，不用写进 `groups`。
`bones import` 生成的参数说明也自带中文，不用写进 `params`。
用 `extends` 的文件会带上原文件的 `zh` 块，自己写的条目盖在上面。

## 文件放在哪

`bones list` 列出自带的机器人和 `$BONES_HOME/robots/` 里的文件。
这个文件夹的用法见[命令和设置](configuration.md)。
