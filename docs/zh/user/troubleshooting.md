# 排错

## `spec error: ... unknown parameter`

这台机器人没有这个名字的参数。报错信息里列出了它有哪些参数。
`bones list` 可以看有哪些机器人，`Design.load(name).params` 可以看某一台的参数。

## `pip` 找不到合适的 `mujoco` 版本

本包需要 Python 3.11 或更高版本，因为 MuJoCo 4.2 没有给更老的 Python 提供安装包。
换一个新一些的 Python 建环境，例如 `uv venv --python 3.12`。

## `bones serve` 报 "Address already in use"

8765 端口正被别的程序占用。换个端口：`bones serve --port 8770`。

## `bones mcp` 提示需要 "mcp" 包

装上 extra：`python3 -m pip install "robot-bones[mcp]"`。

## 机器人在 Fusion 里是躺着的

设计沿用机器人文件的坐标轴，z 轴向上。把 Fusion 的默认建模方向改成 Z 轴向上，然后在新设计里重新运行脚本。

## Fusion 里没建完就停了

保持这个没建完的设计处于打开状态，再运行一次脚本，它会接着建剩下的关节。
如果弹出的是 "The build stopped" 加一段报错，请把这段文字留下来，里面写着是哪个零件出的错。

## `from-fusion` 的退出码是 1

Fusion 和 MuJoCo 两边的关键点相差超过了容差。常见原因有两个：

- 写出脚本之后又改过机器人文件。重新写脚本，再建一个新设计。
- 在 Fusion 里手工移动过零件。读回来的只有用户参数，所以两边对不上了。

输出里会指出距离最大的那个关键点。

## 外观的位置不对

[外观包](robots.md)只在原机器人的尺寸下对得上。改过参数以后，生成时不要加 `--skin`。

## 有的设计过不了站立测试

站立测试用的是导出的伺服增益，没有平衡控制器，腿长或机身高的设计可能会倒。
按 `stand_ok` 这一列把它们从批次里去掉，或者把 `spread` 调小。

## 仿真测试被跳过

`tests/test_sim.py` 需要 Node.js 22 或更高版本。没装时 pytest 会跳过这些测试。
