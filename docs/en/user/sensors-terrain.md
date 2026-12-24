# Sensors and terrain

## Feet

```yaml
link:
  name: shank
  foot: {pos: [0, 0, -shank_len], r: 18}
```

A foot is a ball with a touch sensor named `<link>_touch`. Its centre is a [key point](motors.md) named `<link>_foot`.

## Inertial sensor

Each model has a site `imu` at the origin of the base, with an accelerometer `imu_acc` and a gyroscope `imu_gyro`.

## A phone as a sensor

```yaml
mounts:
  - {type: iphone_17_pro, name: phone, pos: [240, 0, 80], pitch: 15, orientation: landscape}
```

The phone is a model file written by [iMuninn](https://github.com/Bardreamaster/imuninn), which makes one for each iPhone from Apple's dimensional drawings.
The file for the iPhone 17 Pro comes with the package. It holds a box of 71.85 × 150.01 × 8.75 mm, a cylinder for each of the three rear lenses, and a site for each frame.
Bones reads the file. It does not need the `imuninn` package.

`pos` is the centre of the box in the link frame. The rear cameras look along the +x axis of the link, tilted down by `pitch`.
With `orientation: landscape`, the top edge of the phone points to the left of the robot, and the picture of the rear cameras is upright.
With `portrait`, the top edge points up.

The sites keep their iMuninn names behind the name of the mount:

| Site | Frame |
| --- | --- |
| `phone_device` | Centre of the display, on the glass. x to the right edge, y to the top edge, z out of the screen. |
| `phone_imu` | The same place and axes. The accelerometer `phone_acc` and the gyroscope `phone_gyro` read here. |
| `phone_magsafe` | Centre of the MagSafe circle on the back. |
| `phone_cam_main_optical` | Main camera, on the lens glass. z along the view, x to the right and y down in the picture. |
| `phone_cam_ultra_wide_optical`, `phone_cam_telephoto_optical`, `phone_cam_front_optical` | The other cameras, with the same axes. |

iMuninn gives the pose and the pictures of a real phone in these frames, so the model and the recorded data use the same ones.
The design in Fusion has the phone as a component with the same frames, see [frames in Fusion](#fusion-frames).

The mount also adds three MuJoCo cameras at the optical frames: `phone_main`, `phone_ultrawide` and `phone_tele`.

| Camera | Equivalent focal length | Field of view |
| --- | --- | --- |
| Main | 24 mm | 71.6° × 56.9° |
| Ultra wide | 13 mm | 106° × 90° |
| Telephoto | 100 mm | 19.6° × 14.8° |

The mass is 206 g. Mass and focal lengths are those of Apple's specification page.
The shape is a box and three lens cylinders.

### Another phone

```bash
pip install imuninn
imuninn hardware export "iPhone 16 Pro" --format mjcf -o "$BONES_HOME/phones/"
```

The command writes `iphone_16_pro.xml`. Use the file name as the `type`. See [your own folder](configuration.md) for `BONES_HOME`.
For such a phone, the mass is the one in the file, and the mount gives the focal length of each camera:

```yaml
mounts:
  - {type: iphone_16_pro, name: phone, pos: [240, 0, 80], focal_35mm: {main: 24, ultrawide: 13, tele: 120}}
```

A front camera is added if the mount gives `focal_35mm: {front: ...}`.

## Terrain

```python
design.build(terrain={"type": "stairs_up", "difficulty": 0.6, "seed": 0})
```

```bash
bones build go2 --terrain stairs_up --difficulty 0.6 -o out/go2_stairs.xml
```

The terrain is a MuJoCo height field. Each tile is square, has a flat pad in the middle for the robot and height 0 at its border.

| Type | Terrain | At difficulty 0.5 |
| --- | --- | --- |
| `flat` | Flat ground. | |
| `rough` | Random bumps. | ±6 cm |
| `wave` | Smooth waves. | ±9 cm |
| `slope_up`, `slope_down` | A slope. | 30 % |
| `stairs_up`, `stairs_down` | Stairs. | 12 cm high, 30 cm deep |
| `boxes` | Blocks at different heights. | −13 cm to +14 cm |
| `stones` | Stepping stones over a pit. | gaps of 15 cm to 20 cm |
| `gaps` | Trenches across the path. | 30 cm wide |
| `curriculum` | A grid of tiles of several types, sorted by difficulty. | |

`difficulty` goes from 0 to 1. The same `seed` gives the same terrain.
