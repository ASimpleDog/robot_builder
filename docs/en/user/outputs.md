# MJCF, URDF and Isaac Lab

## MJCF

```bash
bones build asimpledog -o out/asimpledog.xml
bones build go2 --terrain stairs_up --difficulty 0.6 -o out/go2_stairs.xml
```

```python
design.save("out")  # writes <name>.xml
text = design.mjcf()
model = design.model()  # mujoco.MjModel
```

The model has:

- a free joint on the base, unless the option `floating` is `false`;
- one hinge joint and one position actuator for each joint, with the torque limit of the motor;
- armature, damping and friction of each joint from the motor properties, or the `damping` that the joint gives in the robot file;
- a site at each [key point](motors.md), a touch sensor at each foot and an IMU on the base;
- the drawn shapes as [contact shapes](#contact);
- a keyframe `home` with the home pose, with the lowest foot on the ground;
- a floor, a light and a camera. `design.build(scene=False)` leaves them out.

The MJCF uses metres and radians. MuJoCo 4.2 or later reads it.

## URDF and the actuator table

```bash
bones urdf asimpledog -o out/asimpledog.urdf
```

The command writes the URDF from the compiled MuJoCo model. Thus masses, inertias, joint axes and limits are those of the MJCF.
It also writes `asimpledog.actuators.json` with stiffness, damping, torque limit, speed limit, armature, friction and home angle for each joint.

- Each link frame is at its joint, as URDF requires.
- Each foot and the IMU get a link without mass, for example `FL_shank_foot`.
- A joint without limits becomes a `continuous` joint.
- The visual shapes are URDF primitives. A capsule becomes a cylinder and two spheres. An ellipsoid becomes a sphere of its mean radius.
- Each [contact shape](#contact) of the MJCF has a `<collision>` with the geometry of its `<visual>`. A shape without contact has only a `<visual>`.
- URDF has no contact that is limited to the ground. Switch self-collision off in the simulator. The Isaac Lab file does so.

The tests read each URDF back into MuJoCo. At random joint angles, centre of mass, inertia and foot positions agree to better than 1e-6 m.

## Isaac Lab

```bash
bones urdf asimpledog --isaaclab -o out/asimpledog.urdf
```

This also writes `asimpledog_isaaclab.py`. A [batch](python.md) gets `isaaclab_assets.py` for all its designs.
The module has:

- `articulation_cfg(i)`: the `ArticulationCfg` of design `i`. It imports the URDF with `UrdfFileCfg` and uses `DCMotorCfg` actuators.
  The start state is the home pose, 2 cm above the standing height.
- `JOINT_NAMES`, `BODY_NAMES`, `BASE_BODY_NAME`, `FOOT_BODY_NAMES`, `STANDING_JOINT_POS` and `ACTUATORS`.
- `VARIANTS`: for each design the URDF file, the standing height, the mass and its parameter values.

```python
from isaaclab_assets import articulation_cfg, FOOT_BODY_NAMES, VARIANTS

robot = articulation_cfg(3).replace(prim_path="{ENV_REGEX_NS}/Robot")
```

The package writes the module as text with the field names of Isaac Lab 2.3.2. It does not import Isaac Lab.

- To mix designs in one scene, convert each URDF to USD and use `MultiUsdFileCfg`.
- The friction loss of MuJoCo is in `ACTUATORS` as `friction_loss`.
