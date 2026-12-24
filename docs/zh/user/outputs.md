# MJCF、URDF 和 Isaac Lab

## MJCF

```bash
bones build asimpledog -o out/asimpledog.xml
bones build go2 --terrain stairs_up --difficulty 0.6 -o out/go2_stairs.xml
```

```python
design.save("out")  # 写出 <名字>.xml
text = design.mjcf()
model = design.model()  # mujoco.MjModel
```

模型里有：

- 基座上的自由关节，选项 `floating` 为 `false` 时没有；
- 每个关节一个转动关节和一个位置执行器，力矩上限取电机的峰值力矩；
- 每个关节的 armature、阻尼和摩擦，取自电机属性；机器人文件的关节上写了 `damping` 的，阻尼用它；
- 每个[关键点](motors.md)上一个 site，每只脚一个触地传感器，基座上一个 IMU；
- 画出来的形状同时是[碰撞体](#contact)；
- 名为 `home` 的关键帧，是初始位姿，最低的那只脚刚好着地；
- 地面、灯光和相机。`design.build(scene=False)` 不带这些。

MJCF 里用的是米和弧度，需要 MuJoCo 4.2 或更高版本才能读。

## URDF 和执行器参数表

```bash
bones urdf asimpledog -o out/asimpledog.urdf
```

URDF 是从编译好的 MuJoCo 模型写出来的，所以质量、惯量、关节轴和限位都和 MJCF 一致。
同时写出 `asimpledog.actuators.json`，里面是每个关节的刚度、阻尼、力矩上限、速度上限、armature、摩擦和初始角度。

- 按 URDF 的要求，每个连杆坐标系放在它的关节处。
- 每只脚和 IMU 各有一个无质量的连杆，例如 `FL_shank_foot`。
- 没有限位的关节写成 `continuous`。
- 外观形状用 URDF 的基本体：胶囊写成一个圆柱加两个球，椭球写成平均半径的球。
- MJCF 里的每个[碰撞体](#contact)在 URDF 里有一个 `<collision>`，几何和它的 `<visual>` 相同；没有接触的形状只有 `<visual>`。
- URDF 写不出「只碰地面」，要在仿真器里关掉自碰撞。导出的 Isaac Lab 文件已经关掉。

测试会把每份 URDF 读回 MuJoCo，在随机关节角下核对质心、惯量和足端位置，偏差小于 1e-6 m。

## Isaac Lab

```bash
bones urdf asimpledog --isaaclab -o out/asimpledog.urdf
```

这样会多写一个 `asimpledog_isaaclab.py`。[批次](python.md)里则是一个覆盖所有设计的 `isaaclab_assets.py`。
模块里有：

- `articulation_cfg(i)`：第 `i` 个设计的 `ArticulationCfg`。用 `UrdfFileCfg` 导入 URDF，执行器是 `DCMotorCfg`，
  初始状态是初始位姿，从站立高度上方 2 cm 放下。
- `JOINT_NAMES`、`BODY_NAMES`、`BASE_BODY_NAME`、`FOOT_BODY_NAMES`、`STANDING_JOINT_POS`、`ACTUATORS`。
- `VARIANTS`：每个设计的 URDF 文件名、站立高度、质量和参数值。

```python
from isaaclab_assets import articulation_cfg, FOOT_BODY_NAMES, VARIANTS

robot = articulation_cfg(3).replace(prim_path="{ENV_REGEX_NS}/Robot")
```

模块是按 Isaac Lab 2.3.2 的字段名当作文本写出来的，本包不导入 Isaac Lab。

- 想在一个场景里混用多个设计，先把各个 URDF 转成 USD，再用 `MultiUsdFileCfg`。
- MuJoCo 的摩擦损失记在 `ACTUATORS` 的 `friction_loss` 里。
