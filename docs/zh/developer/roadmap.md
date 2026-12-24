# 现状和路线图

## 已经能用的

- 机器人文件、`RobotSpec` 和 `Design`：11 台自带的机器人，公式、模板、预设、可选部件。
- 电机库（RobStride、达妙、CubeMars、宇树共 47 款），以及按条件检索电机和机器人。
- MJCF、URDF、执行器参数表、带站立测试的批次、以文本形式写出的 Isaac Lab 模块。
- Fusion 脚本和 Fusion 插件，直杆、弯杆、L 形杆都能建，数值可以回读。
- 中英文的网页查看器，带四足的浏览器仿真和电机库页面。
- MCP server。

测试约 350 个：逐台生成机器人，把对标机器人和原模型的数据对比，把每份 URDF 读回 MuJoCo，
在 Node.js 里跑浏览器仿真，并在不启动 Fusion 的情况下测试零件清单。

## 运行要求

| 部分 | 需要 |
| --- | --- |
| Python 包 | Python 3.11 及以上，MuJoCo 4.2 及以上。 |
| Fusion 脚本和插件 | Autodesk Fusion。两者都是在 macOS 的 Fusion 2707 上写的。 |
| Isaac Lab 模块 | Isaac Lab。模块用的是 2.3.2 版的字段名。 |
| 查看器 | 支持 WebGL 2 和 WebAssembly 的浏览器。 |

## 接下来

1. 用一个批次训练策略，报告哪些设计参数影响大。
2. Isaac Lab 混合设计场景需要的 USD 转换。
3. 查看器里双足和人形的平衡控制器。
4. 加快多关节机器人在 Fusion 里的构建。
