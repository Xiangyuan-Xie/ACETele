# 部署与操作

每个进程读取一份 TOML，描述这台主机上的角色、一个设备和一条主从链路。首次试用见[无硬件流程](../README.md#先在本机跑通)。以下配置示例用于预检。真机运行前请完成硬件检查。

## 硬件检查

1. 分别确认主端、从端、供电、机械支撑和活动范围。确保现场有能独立于电脑和网络切断危险动作的硬件急停。保持和断电可能产生不同的负载响应。
2. 核对实物型号、固件、串口归属、波特率、关节顺序、方向、零位、限位与夹爪行程。每个串口只交给一个进程。D1-T 还要核对本地控制器的通道和标定。
3. 在两侧分别执行 `acetele check --config 文件.toml`。静态检查会读取配置、加载选中的插件并验证模型，不打开设备、不初始化 ROS 节点。它无法证明实际硬件型号、急停有效性、网络或发布端可用。
4. 核实角色和设备后才使用 `acetele run --config 文件.toml`。从端启动即请求使能并进入保持。带夹爪的 ACE 主端在关节模式下会主动对齐，必须给主臂留出运动空间。
5. 通信异常后先确认实物状态。软件 STOP 发送后需要现场确认，不能仅凭界面判断已停机。排除故障后重新启动受影响的进程并同步。常规退出使用 Ctrl+C。

## 会话参数

~~~toml
[session]
role = "follower"
mode = "ee_pose"
transport = "zmq"
hz = 100
deployment = "standalone"

[robot]
model = "ace_follower"
preset = "feetech_hls_ttl"

[mapping]
translation_scale = 2.0
rotation_scale = 1.0
~~~

- `role` 为 `leader` 或 `follower`。主端指定 `[input].type`，从端指定 `[robot].model`。用 `acetele list` 查看当前环境安装的名称。
- `mode` 默认 `joint`。连续位姿输入使用 `ee_pose`，两端模式需匹配。点动按机器人实际可用的轴校验，网页可以切换关节与末端页签。
- `hz` 默认 100，取值 20 至 250。它描述本机调度周期，实际串口频率独立配置。`[mapping]` 仅在从端设置。ACE 平移默认 2 倍，D1-T 系列默认 0.25 倍，旋转默认 1 倍。点动使用独立的低速增量。
- `transport` 默认 `zmq`。`[controller]` 是 D1-T 从端与本机 C++ 进程的链路，和主从传输分别配置。
- `deployment` 默认 `standalone`，只有从端可设为 `px4_required`。`[px4]` 只在该部署方式下有效。
- `config_path`、`urdf_path`、`model_dir`、密钥路径和 `prefix` 相对所在的 TOML 文件解析。支持 `~`。ACE 硬件描述内的 URDF 路径相对硬件文件解析。

## ACE

[硬件预设目录](../src/acetele/adapters/robots/ace/presets)按主从角色分开。主端提供 `feetech_hls_ttl`，从端还可选 `feetech_sms_rs485` 或 `fashionstar_rs485`。HLS 示例为四个臂关节和一个独立夹爪。其他设备和灵巧手的硬件描述见 [ACE 规格定义](../src/acetele/adapters/robots/ace/spec)。配置文件中只能指定一个 `preset` 或 `config_path`。

为现场设备复制硬件文件后，修正文件中的 `[basic].urdf_path`，并将会话中的设备段改为如下形式。

~~~toml
[robot]
model = "ace_follower"
config_path = "hardware/follower.toml"
~~~

预检会验证 URDF、设备配置、总线归属和最坏情况下的带宽预算，默认允许的总线占用率上限为 70%。`allow_unverified_identity` 表示已由使用者独立核实设备型号。`external_estop` 表示现场配备了独立急停。这两个声明不会改变设备本身的能力。FashionStar 必须匹配配置中的固件版本。

主臂在关节模式下对齐并就绪后，先让夹爪闭合度降至 0.25 或更低，再升至 0.75 或更高以开始跟随。末端模式使用相对锚点。没有启动夹爪时，在主端的本地终端按 `a` 授权对齐、`t` 开始跟踪、空格保持、`!` 停止。

**Home 标定会写入非易失存储。** 仅针对支持的 FEETECH packet 配置。先完成机械定位、支撑、停止其他串口使用者，再在本机运行 `acetele calibrate --config hardware/follower.toml`。这里传入硬件描述文件。逐项检查端口、ID、型号、方向、Home 和 EEPROM 目标值。只有在交互终端输入 `CALIBRATE` 才会继续连接和写入。该操作不通过网页或网络开放。

## 输入与网页

| 输入 | 操作 |
| --- | --- |
| `web` | 默认打开本机 `127.0.0.1:8080`。获取控制权后按住按钮点动，松开或 Esc 保持。微调为标准速度的四分之一 |
| `keyboard` | 本地终端按 `qwerty` 与 `asdfgh` 分别沿前六个可用轴正向和反向点动。`[` 打开夹爪，`]` 闭合，空格保持，`!` 停止 |
| `joystick` | 按住左肩键启用，取偏移最大的有效摇杆轴。关节模式下右肩键切换到后四轴。末端模式下左摇杆控制 Y/X，右摇杆控制 Pitch/Z，右肩键将右摇杆改为 Roll/Yaw。A 闭合、B 打开、Back 停止。请先核实手柄映射 |
| `xr` | 安装 [XRoboToolkit PC Service Python 绑定](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind) 并确保能导入 `xrobotoolkit_sdk`。先释放右手 Grip，再握紧至大于 0.9。释放保持，重新握紧建立新锚点。Trigger 独立控制夹爪 |

XR 输入将坐标 `(x,y,z)` 转为 `(-z,-x,y)` 并同步变换旋转基。重复或倒退的时间戳不会重复发送。Nano 将相对平移投影到基座 XZ 平面，只允许 Roll 和 Pitch。若设备支持的轴更少，界面和点动校验以能力声明为准。

主端可配置以下本机网页选项。`model_dir` 只在使用自定义本地 URDF 时填写。

~~~toml
[web]
port = 8080
camera = false
camera_port = 5562
# model_dir = "models"
~~~

普通夹爪单独显示闭合度。灵巧手按插件声明的 `hand_names` 显示各轴读数，手动模式可以逐轴点动。未收到对应反馈时控件保持禁用。换接不同能力的设备后需要重新获取控制权。

使用主臂、手柄或 XR 设备时，在主端启动命令中加 `--web` 开启只读监视。右上角显示输入设备名称和“只读”。浏览器无法接管控制。切换输入时，先保持并退出原主端，再使用新的会话配置启动。

### 工作台操作

选择 `web` 输入后，在浏览器核对机器人名称和最新读数。确认活动范围内无人员或障碍物，再点击“获取控制权”。同一时间仅一个窗口可以控制。只支持一种点动方式的机器人直接显示相应面板。

以下截图使用 D1-T Nano 简化模型和离线测试数据。

| [关节点动与曲线](assets/workspace-joint.webp) | [末端点动](assets/workspace.webp) | [只读监视](assets/workspace-monitor.webp) |
| --- | --- | --- |
| [![选中 Joint3 并展开关节曲线](assets/workspace-joint.webp)](assets/workspace-joint.webp) | [![按住轮盘上的 +Z](assets/workspace.webp)](assets/workspace.webp) | [![外部输入设备控制时的实时读数与曲线缩略图](assets/workspace-monitor.webp)](assets/workspace-monitor.webp) |

#### 关节与夹爪

1. 在“关节点动”中选择关节。模型上的蓝圈标出所选关节，面板下方的两个按键显示关节名称。选择本身不会触发运动。
2. 按住加号或减号键调节角度。松开按键后保留当前选择。需要精细调整时，可将点动速度从“标准 1×”切换为“微调 0.25×”。切换速度后需重新按下按键。
3. 选择“夹爪闭合度”后，按住“张开”或“闭合”调节夹爪。闭合度为 0% 时夹爪完全张开，100% 时完全闭合。灵巧手各轴按插件提供的名称分别列出。

#### 末端轮盘

点动方向以机器人基座坐标系为准，调整观察视角不会改变按键方向。以 D1-T Nano 为例。

| 运动方式 | 左 | 右 | 上 | 下 |
| --- | --- | --- | --- | --- |
| 平移 | −X | +X | +Z | −Z |
| 旋转 | −Roll | +Roll | −Pitch | +Pitch |

按住方向键时，模型上的箭头表示运动方向，轮盘中央显示对应的实测值。轮盘中心和扇区间隙均不触发运动。松开按键或移出扇区后，本次点动结束。若要从 +Z 转为 +X，请先松开再按住 +X。滑至相邻扇区不会自动换向。

D1-T Nano 的 Y 坐标与偏航角（Yaw）仅供查看。支持三轴平移或三轴旋转的机型会在轮盘下方显示第三轴的两个方向键。松开轮盘后，可在同一面板调节夹爪。[移动端轮盘](assets/workspace-mobile.webp)位于模型下方，手指抬起或滑出扇区时点动结束。

#### 保持、释放与停止

| 操作或状态 | 工作台行为 |
| --- | --- |
| 松开点动键、点击“保持”或按 `Esc` | 结束点动并保留控制权。键盘操作时，按 `Tab` 选中点动键，按住空格键或 `Enter` 点动，移开焦点也会结束点动 |
| 释放控制权、切换窗口或隐藏页面 | 结束点动并释放控制权。其他窗口可以接管，返回后需重新获取控制权 |
| 设备数据未更新 | 保留上次读数，暂停点动。网页与主端的连接仍正常时，可以请求软件停止 |
| 连接已断开 | 无法发送点动或停止指令。工作台自动尝试重连，恢复后需重新获取控制权 |
| 软件停止 | 网页点动模式下，无需获取控制权即可请求停止。状态栏先显示“已请求停止”，收到设备确认后才显示“已收到停止确认”。本次控制无法通过网页恢复 |

> [!WARNING]
> 模型预览、断线前的画面和未更新的读数均不能用于判断机器人当前位置。请在现场确认机械臂是否停稳。软件停止不能替代独立硬件急停。

#### 视图与曲线

- **三维视图**　左键拖动旋转，右键拖动平移，滚轮缩放。用 `Tab` 选中视图后，按方向键平移，按 `Shift` 和方向键旋转。“视图”菜单可重置视角、切换地面网格和坐标系。收到目标关节或末端执行器数据后，可启用“叠加目标姿态”。相机预览和操作说明也在该菜单中。
- **读数与曲线**　末端位置使用毫米，角度使用度，姿态按 ZYX 欧拉角显示。监视页面的缩略图显示最近 10 秒的变化，各图的纵轴独立缩放。展开“关节曲线”后，各关节共用刻度。可选择最近 5、10 或 30 秒，点击图例中的关节名称切换曲线显示。
- **采样与中断**　同一个设备采样时间只记录一次，按主端收到反馈的时间排列。数据中断的时段在曲线中留空。刷新页面会清空历史曲线。
- **布局**　桌面端可以拖动分隔条调整控制面板宽度和曲线高度，浏览器会保存调整结果。窄屏按纵向排列，顶部保留状态与控制权操作。浏览器不支持 WebGL 2 时仍可查看读数和曲线。

## ZeroMQ

默认使用回环地址。跨主机运行时，两端分别设置自己的 `bind_host` 与对侧的 `peer_host`。主端绑定指令端口 5555，从端绑定状态端口 5556。相机独立占用 5562。只在隔离的可信链路上使用明文。

两侧分别在本机生成 CURVE 证书，只交换并核对 `.key` 公钥文件。命令会拒绝覆盖同名身份。

~~~bash
# 只在主端执行
acetele keygen --directory ~/.config/acetele/keys --name leader
# 只在从端执行
acetele keygen --directory ~/.config/acetele/keys --name follower
~~~

假设主端地址是 `192.168.10.10`，从端为 `192.168.10.11`。主端示例如下。从端对调主机地址，使用自己的 `follower.key_secret` 和主端的 `leader.key`。

~~~toml
[zmq]
bind_host = "192.168.10.10"
peer_host = "192.168.10.11"
command_port = 5555
state_port = 5556
curve_secret_key = "~/.config/acetele/keys/leader.key_secret"
curve_peer_key = "~/.config/acetele/keys/follower.key"
~~~

私钥文件只允许本人访问。配置了 CURVE 后只接受指定对端。请勿将网页端口暴露到局域网或公网。

## ROS 2

示例以 Linux 和 Humble 为基准。使用与系统 ROS 2 匹配的 Python 环境，确保可以导入 `rclpy`，并在相同环境安装所选的 ACETele 可选依赖。仓库根目录下构建以下两个包即可使用主从链路。

~~~bash
source /opt/ros/humble/setup.bash
colcon build --base-paths ros2
source install/setup.bash
acetele check --config examples/ace/ros2-follower.toml
acetele check --config examples/ace/ros2-leader.toml
~~~

两端选择 `transport = "ros2"`，可通过 `[ros2].namespace` 更改默认的 `/acetele`。启动方式为相同的 `acetele run` 命令，或在完成硬件检查后使用 `ros2 launch acetele_bringup teleop.launch.py config:=绝对路径 web:=true`。`web:=true` 只用于主端。

| 默认名称 | 类型与作用 |
| --- | --- |
| `/acetele/command`、`/acetele/state` | `acetele_interfaces/msg/TeleopFrame`，控制与反馈使用最新一帧 |
| `/acetele/lifecycle` | 同一消息，可靠传输同步、保持和停止意图 |
| `/acetele/arm/state`、`/acetele/end_effector/state` | `sensor_msgs/msg/JointState`，实测臂与末端分开 |
| `/acetele/leader/stop`、`/acetele/follower/stop` | `std_srvs/srv/Trigger`，返回接收停止请求的结果 |

## PX4

只有 `px4_required` 会启动额外的发布链路。ROS 2 使用项目固定的 `px4_msgs`，启动时等待 `/fmu/in/arm_joint_state` 的读取方。ZeroMQ 从端使用[本机 XRCE 组件](../native/px4_bridge/README.md)。初始化失败时不连接机器人，运行中发布失败时请求保持并退出。该模式只向 PX4 发送 4 至 14 个实测臂关节，夹爪和灵巧手不计入。没有速度测量时设置有效性标记。

需要 ROS 2 PX4 支持或录制时，另行拉取并构建固定的消息仓库。

~~~bash
git submodule update --init third_party/px4_msgs
colcon build --base-paths ros2 third_party/px4_msgs
source install/setup.bash
~~~

## 相机与录制

在主端开启 `[web].camera = true` 并安装 `.[camera,web]`。ZeroMQ 使用 `.[camera,zmq]` 在相机主机上运行 `acetele cameras` 查询序列号，再用 `acetele camera --front-serial 前置序列号 --wrist-serial 腕部序列号` 发布。跨主机时指定 `--bind-host`。启用 CURVE 的相机发布者需传入同一对身份对应的 `--curve-secret-key` 和 `--curve-peer-key`。非 x86_64 主机需自行安装匹配的 RealSense Python 绑定。

ROS 2 预览订阅 `/camera/{front,wrist}/color/image_raw/compressed` 和 `/camera/{front,wrist}/aligned_depth_to_color/image_raw/compressedDepth`。相机驱动由现场环境单独启动。预览不落盘，相机不可用时不延长或终止臂控制租约。

录制通过独立命令 `acetele record --ros-args --params-file ros2/acetele_bringup/config/recorder.yaml` 启动。需要 `px4_msgs` 和 `ros2 bag`。监听 `/fmu/out/manual_control_setpoint`，`aux1 >= 0.9` 开始，`aux1 <= -0.9` 结束。请先核对[保存路径和话题筛选](../ros2/acetele_bringup/config/recorder.yaml)，录制内容可能包含图像及操作数据。
