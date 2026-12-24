# 传感器和地形

## 足端

```yaml
link:
  name: shank
  foot: {pos: [0, 0, -shank_len], r: 18}
```

足端是一个球，带一个名为 `<连杆名>_touch` 的触地传感器。球心是一个[关键点](motors.md)，名字是 `<连杆名>_foot`。

## 惯性传感器

每个模型在基座原点有一个名为 `imu` 的 site，上面挂着加速度计 `imu_acc` 和陀螺仪 `imu_gyro`。

## 把手机当传感器

```yaml
mounts:
  - {type: iphone_17_pro, name: phone, pos: [240, 0, 80], pitch: 15, orientation: landscape}
```

手机用的是 [iMuninn](https://github.com/Bardreamaster/imuninn) 生成的模型文件。iMuninn 按 Apple 公布的尺寸图给每款 iPhone 生成一份。
iPhone 17 Pro 的那份随包自带：一个 71.85 × 150.01 × 8.75 mm 的箱体，三个后置镜头各一个圆柱，每个坐标系一个 site。
Bones 只读这个文件，不需要安装 `imuninn`。

`pos` 是箱体中心在连杆坐标系里的位置。后置镜头朝连杆的 +x 方向看，向下倾斜 `pitch` 度。
`orientation: landscape` 时机顶朝机器人左侧，后置镜头拍到的画面是正的；`portrait` 时机顶朝上。

site 的名字是安装件的名字加上 iMuninn 的坐标系名：

| site | 坐标系 |
| --- | --- |
| `phone_device` | 屏幕中心，在玻璃表面。x 指向右边框，y 指向机顶，z 垂直屏幕向外。 |
| `phone_imu` | 位置和轴向同上。加速度计 `phone_acc` 和陀螺仪 `phone_gyro` 在这里读数。 |
| `phone_magsafe` | 背面 MagSafe 圆的圆心。 |
| `phone_cam_main_optical` | 主摄，在镜头玻璃表面。z 沿视线方向，x 是画面的右，y 是画面的下。 |
| `phone_cam_ultra_wide_optical`、`phone_cam_telephoto_optical`、`phone_cam_front_optical` | 其余镜头，轴向相同。 |

iMuninn 输出实机的位姿和画面时用的也是这几个坐标系，所以模型和采到的数据是同一套。
Fusion 里的设计也有这台手机，是一个单独的零部件，带着同样的坐标系，见 [Fusion 里的坐标系](#fusion-frames)。

安装件还会在光学坐标系的位置加三个 MuJoCo 相机：`phone_main`、`phone_ultrawide`、`phone_tele`。

| 镜头 | 等效焦距 | 视场 |
| --- | --- | --- |
| 主摄 | 24 mm | 71.6° × 56.9° |
| 超广角 | 13 mm | 106° × 90° |
| 长焦 | 100 mm | 19.6° × 14.8° |

质量是 206 g。质量和焦距取自 Apple 的规格页。
外形是一个箱体加三个镜头圆柱。

### 换一款手机

```bash
pip install imuninn
imuninn hardware export "iPhone 16 Pro" --format mjcf -o "$BONES_HOME/phones/"
```

这条命令写出 `iphone_16_pro.xml`，`type` 填文件名。`BONES_HOME` 见[自己的文件夹](configuration.md)。
这样加进来的手机，质量用文件里的值，各镜头的焦距写在挂载里：

```yaml
mounts:
  - {type: iphone_16_pro, name: phone, pos: [240, 0, 80], focal_35mm: {main: 24, ultrawide: 13, tele: 120}}
```

挂载里写了 `focal_35mm: {front: ...}` 时，前置镜头也会加一台相机。

## 地形

```python
design.build(terrain={"type": "stairs_up", "difficulty": 0.6, "seed": 0})
```

```bash
bones build go2 --terrain stairs_up --difficulty 0.6 -o out/go2_stairs.xml
```

地形是 MuJoCo 的高度场。每块地形是正方形，中间留一块平地放机器人，边缘高度为 0。

| 类型 | 地形 | 难度 0.5 时 |
| --- | --- | --- |
| `flat` | 平地 | |
| `rough` | 碎石 | 起伏 ±6 cm |
| `wave` | 波浪 | 起伏 ±9 cm |
| `slope_up`、`slope_down` | 上坡、下坡 | 坡度 30% |
| `stairs_up`、`stairs_down` | 上台阶、下台阶 | 台阶高 12 cm，踏面 30 cm |
| `boxes` | 高低不一的方块 | −13 cm 到 +14 cm |
| `stones` | 梅花桩，下面是坑 | 桩间空隙 15 到 20 cm |
| `gaps` | 横在路上的沟 | 宽 30 cm |
| `curriculum` | 几种类型按难度排成的网格 | |

`difficulty` 从 0 到 1。`seed` 相同，地形就相同。
