# 给 ACETele 接入设备

一个插件可以是独立的 Python 包。机器人实现 `Robot`，输入设备实现 `Input`。如果只需要适配其中一端，可以直接复用另一端。下面的示例是可以安装、检查和运行的完整包。

| 需要开发的部分 | 入口点组 | 可复制的示例 |
| --- | --- | --- |
| 机械臂或机器人控制器 | `acetele.robots` | [example_arm.py](../examples/custom_robot/example_arm.py) · [pyproject.toml](../examples/custom_robot/pyproject.toml) |
| 手柄、追踪器或其他主端 | `acetele.inputs` | [example_input.py](../examples/custom_input/example_input.py) · [pyproject.toml](../examples/custom_input/pyproject.toml) |

## 1. 跑通接口

在仓库根目录已激活的 Python 环境中执行。

~~~bash
python -m pip install -e '.[zmq,web]' ./examples/custom_robot ./examples/custom_input
acetele list
acetele check --config examples/custom_robot/follower.toml --json
acetele check --config examples/custom_input/leader.toml --json
~~~

先按[首页](../README.md#先在本机跑通)打开测试臂和网页输入。也可以在第二个终端运行 `acetele run --config examples/custom_input/leader.toml --web`，测试输入会持续向 **Example Arm** 的两个关节提供小目标，网页只显示状态。两个示例使用真实的入口点发现、子进程、同步协议和本地轨迹计算。内存设备回显目标，不代表实物响应。

## 2. 注册自己的包

复制对应的示例目录，修改分发包名、模块、类名和入口点名称。以下是一个同时提供两类设备的示意片段，实际只保留需要的一组即可。

~~~toml
[project]
name = "my-lab-acetele"
version = "0.1.0"
requires-python = ">=3.10"
dependencies = ["acetele>=0.3,<0.4"]

[project.entry-points."acetele.robots"]
lab_arm = "my_lab.arm:LabArm"

[project.entry-points."acetele.inputs"]
lab_handle = "my_lab.handle:LabHandle"
~~~

将包安装到运行 `acetele` 的同一 Python 环境。修改入口点元数据后要重新安装。发现方式使用 [Python entry points](https://packaging.python.org/en/latest/guides/creating-and-discovering-plugins/)。同组同名的两个插件会导致检查失败。

在从端 TOML 中写入自己的选项。

~~~toml
[session]
role = "follower"
mode = "joint"

[robot]
model = "lab_arm"
address = "local-controller"
~~~

`address` 通过 `self.options["address"]` 传给插件。主端使用 `[input]` 与 `type = "lab_handle"`，并会收到 `self.options["mode"]`。开头带 `_` 的顶层设备选项保留给框架。插件应校验自己的字段、值域和依赖。

## 3. 实现机器人

从 `acetele.sdk` 导入公开类型。构造函数接收单个选项映射，调用 `super().__init__(options)`。使用 `api_version = 1` 的默认值。

| 方法 | 职责 |
| --- | --- |
| `describe() -> RobotInfo` | 返回有序关节名、每轴限位、最大速度和加速度。按需声明夹爪、灵巧手、可用轴、模型与 TCP |
| `connect()` | 此处才初始化厂商 SDK，打开设备并保持在未激活状态 |
| `read() -> RobotState` | 返回实测快照。缓存数据必须保留原始本机单调采样时间 `sampled_ns` |
| `enable()` | 以当前测量作为起点，允许后续运动。已经锁存的停止不能被使能解除 |
| `write(command: RobotCommand)` | 先校验完整指令，再提交到 SDK。未指定的组保持原状。被拒绝时抛出异常 |
| `hold()` | 清除待执行的臂运动，进入受控保持。支持保持时的独立夹爪指令 |
| `stop()` | 执行设备支持的最强停止，锁存并允许重复请求 |
| `close()` | 释放资源，也要能处理连接中途失败 |
| `close_held()` | 可选。需要在强制遥测失败后维持受控保持的设备应覆盖此方法 |

**单位与顺序**　关节按 `joint_names` 的顺序传递，角度为 rad，速度为 rad/s，加速度为 rad/s²，力矩为 N·m，位置为 m。不要把舵机 ID 当作关节顺序。夹爪使用 `0.0` 全开、`1.0` 全闭，灵巧手按 `hand_names` 返回归一化向量。空值 `None` 表示这一组没有更新。传感器不可用时不要用零冒充测量。

**末端能力**　只支持关节时无需模型。声明 `"ee_pose"` 后，若由框架求解 IK，设置 `self.urdf_path` 为本地 `Path`，提供 `tool_frame` 并安装 `.[motion]`。若底层直接接收笛卡尔目标，设 `native_pose=True`，每帧反馈 `state.pose`，并在设备控制器中实现工作空间、速度和加速度限制。位姿四元数顺序为 `(x, y, z, w)`。`translation_axes` 和 `rotation_axes` 决定允许操作的轴。

**工作台适配**　`control_modes` 决定是否显示关节与末端模式切换。轮盘按轴名排布，轴的声明顺序不影响方向。平移优先显示 X、Z，旋转优先显示 Roll、Pitch。若机器人提供第三轴，Y 或 Yaw 使用轮盘下方的独立按键。仅声明实际可点动的轴，其他位姿分量仍可显示读数。参见[末端轮盘](deployment.md#末端轮盘)。

**网页模型**　设置 `RobotInfo.model_id="lab_arm"`，在主端 `[web]` 配置 `model_dir="models"`。放置 `models/lab_arm/lab_arm.urdf` 和同目录下引用的网格。模型 ID 仅用英文字母、数字、下划线或短横线。`VisualJoint(name, opened, closed)` 将夹爪读数映射到可视关节，支持两个镜像手指。参考[示例模型](../examples/custom_robot/models/example_arm/example_arm.urdf)。没有可用模型时，网页仍可显示数据。

## 4. 实现输入

`describe()` 返回 `InputInfo`，`connect()` 打开设备，`close()` 释放。可选的 `feedback(info, state, phase)` 用于获知从端能力和实测姿态。需要完整目标或原因时覆盖 `observe(sample)`。

每次 `read()` 只返回一个新样本，或在没有更新时返回 `None`。下表是相互独立的示例。

| 操作 | 返回值 |
| --- | --- |
| 两个关节跟随 | `InputFrame(names=("base", "elbow"), positions=(0.1, -0.1))` |
| 相对位姿跟随 | `InputFrame(pose=Pose((0.1, 0.0, 0.2), (0, 0, 0, 1), "tracker"))` |
| 单轴短点动 | `InputFrame(jog=Jog("joint", "base", -0.25))` |
| 灵巧手单指点动 | `InputFrame(jog=Jog("hand", "index", 0.25))`，需要声明相应手指并提供实测值 |
| 释放臂，单独闭合夹爪 | `InputFrame(action="hold", gripper=1.0)` |
| 进入保持 | `InputFrame(action="hold")` |
| 锁存停止 | `InputFrame(action="stop")` |

先在输入端将坐标方向转到机器人基座约定。正常跟踪时首个有效位姿建立相对锚点，后续姿态按锚点的变化量映射。不要重复乘平移比例。可主动驱动的输入设备还需实现本地 `hold` 和 `stop`。失去反馈后需清除旧目标，禁止自动重放缓存。

## 5. 提交前验证

~~~python
from acetele.sdk.testing import check_adapter
from my_lab.arm import LabArm

arm = LabArm({"address": "local-controller"})
info = check_adapter(arm)
print(info.joint_names)
~~~

`check_adapter` 只检查静态接口和声明。构造、`describe` 和可选的 `preflight_notes` 只做本地数据和模型校验，不得打开硬件或启动后台线程。设备在 `spawn` 子进程运行，入口点类需可导入。只安装可信插件，进程分离不提供安全沙盒。

在替换真实 SDK 前，先用测试替身覆盖初始化中途失败、陈旧样本、关节错序、独立夹爪、保持、重复停止和清理。参考[跨进程测试](../tests/integration/test_plugins.py)及[会话测试](../tests/test_teleop.py)。
