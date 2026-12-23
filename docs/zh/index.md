# Bones 文档

Bones 用机构来描述机器人：每台电机装在哪、轴朝哪个方向、每根连杆多长。
电机画成三个同轴圆柱，连杆是球加杆、L 形板或箱体，所有尺寸都是参数。

同一份描述可以生成：

- MuJoCo 模型（MJCF），以及 URDF 和执行器参数表；
- 一批尺寸各不相同的设计，供 learning 实验使用；
- 在 Autodesk Fusion 里建出同一台机器人的脚本，参数和 MuJoCo 一侧相同。

机器人用 Python 或 YAML 文件来写和修改，网页查看器只负责显示结果。

文档分三部分，各自面向一类读者：

- [使用指南](user/index.md)：怎么安装、怎么用。
- [开发指南](developer/index.md)：这个包如何设计，怎样修改它。
- [Agent 指南](agents/index.md)：写给 AI agent，分为“使用本包”和“修改本仓库”两份。

中英文术语的对应关系见[术语表](glossary.md)。

```{toctree}
:hidden:

user/index
developer/index
agents/index
glossary
```

```{toctree}
:hidden:
:caption: 参考

apidocs/index
```
