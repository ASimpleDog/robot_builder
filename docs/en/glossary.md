# Glossary

The English and the Chinese documentation use the same terms.
Add each new term to this table in both languages.

| English | Chinese | Meaning |
| --- | --- | --- |
| robot file | 机器人文件 | A YAML file that describes one robot: parameters, motors, links and joints. The code calls its content a "spec". |
| parameter | 参数 | A named length or angle of a robot. A parameter has a value, a range and a unit. |
| derived parameter | 派生参数 | A parameter that a formula of other parameters gives. You cannot vary it directly. |
| design | 设计 | One robot at one set of values. In Python it is a `Design` object. |
| variant | 变体 | A design that differs from another design only in its values. |
| batch | 批次 | A set of designs written to one folder with a table of their values. |
| preset | 预设 | A named set of values and joint settings in a robot file. |
| option | 选项 | A setting of a robot file that is not a dimension, for example the link style. |
| motor | 电机 | An actuator drawn as three coaxial cylinders: body, back bump and output flange. |
| mounting face | 安装面 | The face on the output side of a motor that bolts to the fixed part. Its centre is the origin of the motor. |
| output flange | 输出法兰 | The part of a motor that turns. Its outer face stands a few millimetres above the mounting face. |
| key point | 关键点 | A named point that MuJoCo and Fusion must agree on: the three points of each motor and the centre of each foot. |
| link | 连杆 | One rigid part between joints. The base link is the trunk of the robot. |
| link shape | 连杆形状 | The shape in the robot file that gives a link its mass and inertia. |
| link style | 连杆样式 | The way links are drawn. A style does not change mass or inertia. |
| template | 模板 | A chain of motors and links that a robot file writes one time and uses for each limb. |
| home pose | 初始位姿 | The joint angles in which the robot starts, usually a standing pose. |
| zero pose | 零位 | The pose with all joint angles at 0. In this pose each link frame is parallel to the base frame. |
| actuator table | 执行器参数表 | A JSON file beside a URDF with gains, limits, armature and home angle for each joint. |
| standing test | 站立测试 | A short simulation that checks if a design holds its home pose. |
| skin | 外观包 | The appearance meshes of a vendor's public robot model, used for display only. |
| part list | 零件清单 | The JSON file that tells the Fusion script what to build. Each length in it is an expression of parameters. |
| configuration row | 配置行 | One row of the Configurations table of a Fusion design: one set of parameter values. |
| viewer | 查看器 | The web page that shows a robot, lets you change values and runs a simulation in the browser. |
| design map | 设计空间图 | A grid of designs over two parameters, each tested with the same gait. |
