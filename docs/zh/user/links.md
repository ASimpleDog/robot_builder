# 连杆和连杆样式

连杆（link）有形状和样式两层。形状决定质量和惯量，样式决定画出来的样子。
两层画的都是机构示意：电机在哪里，谁和谁相连。

## 连杆接在哪里

连杆的起点是驱动它的那台电机的输出端面中心。
输出端面是法兰的外端面；机器人装了[转接盘](motors.md)时，是转接盘的外端面。
连杆的终点是它所带的每台电机的安装面中心，或者足端。

## 形状

连杆形状（link shape）写在机器人文件的 `shape`（一个）或 `shapes`（列表）里。

| 类型 | 形状 | 字段 |
| --- | --- | --- |
| `auto` | 两台电机的轴接近垂直时是 L 形板，否则是球加杆。这是默认值。 | `bulge` |
| `l_plate` | L 形板，从驱动电机的输出端面连到所带的每台电机的安装面。 | `bulge` |
| `ball_rod` | 每台电机外面一个球，球之间用杆相连。 | `bulge` |
| `box` | 箱体，一般用作机身。 | `size`、`pos` |
| `sphere` | 球。 | `r`、`pos` |
| `capsule`、`cylinder` | 两点之间的一根杆。 | `p0`、`p1`、`r` |
| `none` | 没有形状。这时要给连杆写 `mass`。 | 无 |

没写 `mass` 时，质量由形状算出：板和杆用 `link_density`，箱体用 `body_density`，球按薄壳计算。

## 样式

选项 `link_style` 决定连杆怎么画，这就是连杆样式（link style）。

| 样式 | 画法 |
| --- | --- |
| `bone` | 半透明的球包住驱动电机，白色圆杆从输出端面中心连到所带每台电机的安装面中心，或连到足端。电机写了 `motor_shift` 时，圆杆连到不移动时端面所在的位置，再用一小段沿轴的杆接到电机。电机装在别的连杆上时，这根连杆从销轴上的绿色小球开始，另有一根深色细杆从电机连到关节。这是默认值。 |
| `bent` | 输出端面上一块薄垫片，下一台电机的安装面上一块垫片，中间一根带圆角的弯杆：两个面成角度时是 L 形，两个面平行时是 Z 形，沿 L 形板的中心线走。 |
| `collar` | 输出端面上一个圆盘，所带的每台电机外面套一个圆环，中间用杆相连。 |
| `mannequin` | 球关节加纺锤形的段。 |
| `line` | 只画细线，端点和 `bone` 相同。 |
| `capsule` | 一段粗胶囊把两端的电机包起来。 |
| `spec` | 照机器人文件里的形状画。 |

```python
from robot_bones import Design

Design.load("asimpledog", options={"link_style": "bent"}).save("out")
```

除 `spec` 以外的样式只改画法。
生成模型时，先按机器人文件里的形状算出每根连杆的质量、质心和惯量，再把这些数写进模型，所以换样式不改变动力学。

## 弯曲的连杆

连杆的杆默认是直的。在形状里写上 `bulge`，杆就变成连接同样两个端点的一段圆弧。

`bulge` 是圆弧的拱高除以弦长的一半：0 是直杆，1 是半圆，负值弯向另一侧，取值范围是 -1 到 1。
它和 DXF 多段线里的 bulge 是同一个量，等于圆弧所对圆心角的四分之一的正切。

```yaml
params:
  shank_bulge: {value: 0.2, min: -0.6, max: 0.6, step: 0.01, unit: "", desc: Bulge of the shank rod}
```

```yaml
link:
  name: shank
  shape: {type: auto, bulge: shank_bulge}
```

| 字段 | 内容 |
| --- | --- |
| `bulge` | 一个数，或者一个用参数写的表达式。 |
| `bulge_dir` | bulge 为正时杆弯向哪一侧，是连杆坐标系里的一个向量。可以不写。 |
| `bulge_angle` | 把这一侧绕杆转过的角度，单位是度。可以不写，默认 0。 |

没写 `bulge_dir` 时，杆在垂直于驱动电机转轴的平面里弯。杆正好沿着这根轴时，改用杆另一端那台电机的转轴。
这样腿就在它摆动的那个平面里弯。镜像出来的连杆弯向镜像的一侧。

`bulge_angle` 让弯曲的朝向绕着杆两端的连线转：

| `bulge_angle` | 杆往哪弯 |
| --- | --- |
| 0 | 在腿摆动的平面里 |
| 90 | 垂直于这个平面 |
| 180 | 弯向反面，和 `bulge` 取负值一样 |

从驱动电机朝杆的另一端看，角度为正时朝向顺时针转。镜像出来的连杆转向相反，左腿和右腿保持镜像。

bulge 对 `auto` 和 `ball_rod` 形状里的杆、`bone` 和 `line` 样式里的杆起作用；`bent` 样式里，通到足端的那根杆也跟着弯。L 形板不变。
在 MJCF、URDF 和查看器里，弯杆由 8 段直杆拼成。
在 Fusion 里它是沿圆弧扫出来的一个实体，`bulge` 和 `bulge_angle` 像其他参数一样可以直接改。
机器人文件里的形状是杆时，质量随弧长增加。

`asimpledog` 带有 `thigh_bulge`、`shank_bulge`、`thigh_bulge_angle`、`shank_bulge_angle` 四个参数：

```python
from robot_bones import Design

Design.load("asimpledog").set(thigh_bulge=0.2, shank_bulge=-0.15, shank_bulge_angle=90).save("out")
```

## 接触

- 机器人自己的零件之间不碰撞，球和杆可以和电机重叠。
- 在平地上走路时，只有球形足端接触地面。
- 机器人摔倒后，机身、连杆和电机会落在地面上，碰到地面的就是画出来的这些形状。
- 选项 `ground_contact: false` 只保留足端的接触，`collide_links: true` 让零件之间也碰撞。
