<div align="center">
  <img src="docs/assets/acetele.svg" width="72" height="72" alt="" />
  <h1>ACETele</h1>
  <p><strong>Robot arm teleoperation with pluggable inputs and drivers</strong></p>
  <p>
    <a href="pyproject.toml"><img src="docs/assets/python.svg" alt="Python 3.10+" /></a>
    <a href="docs/deployment.md#ros-2"><img src="docs/assets/ros.svg" alt="ROS 2 Humble" /></a>
    <a href="docs/deployment.md#zeromq"><img src="docs/assets/transport.svg" alt="ZeroMQ" /></a>
    <a href="LICENSE"><img src="docs/assets/license.svg" alt="Apache-2.0" /></a>
  </p>
  <p>
    <a href="#try-it-locally"><strong>Quick start</strong></a> ·
    <a href="docs/adapters.md">Plugins</a> ·
    <a href="docs/deployment.md">Deploy</a> ·
    <a href="README.md">简体中文</a>
  </p>
  <p><img src="docs/assets/workspace.webp" width="100%" alt="Holding +Z on the ACETele jog wheel shows a direction arrow on the model and the measured Z coordinate in the centre" /></p>
  <p><em>Jogging the D1-T Nano end effector · Simplified model and offline test data</em></p>
</div>

ACETele runs an input plugin on the leader and a robot plugin on the follower. Drive the same arm with a gamepad, an XR controller or a browser, or pair an existing input with a different arm. The two processes exchange commands and measured feedback over ZeroMQ or ROS 2.

<details>
  <summary>Contents</summary>

- [Try it locally](#try-it-locally)
- [Use the workspace](#use-the-workspace)
- [Connect your own device](#connect-your-own-device)
- [Choose a device](#choose-a-device)
- [Development](#development)
- [License and acknowledgments](#license-and-acknowledgments)

</details>

## Try it locally

Start with Linux, Python 3.10+ and Git LFS. The following two independently installed plugins drive **Example Arm** in memory. The workspace is bundled. You can try it without hardware, Node.js, ROS or a vendor SDK.

> [!WARNING]
> The commands below use the example arm. Before switching to hardware, complete the [hardware checklist](docs/deployment.md#硬件检查). A follower started with `run` measures the arm, requests enable and enters hold even without a leader. Check mechanical support, clearance and an independent physical emergency stop. The **软件停止** button only sends a software stop request.

### 1. Install and check

~~~bash
git lfs install
git clone https://github.com/Xiangyuan-Xie/ACETele.git
cd ACETele
git lfs pull
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install -e '.[zmq,web]' ./examples/custom_robot ./examples/custom_input
acetele list
acetele check --config examples/custom_robot/follower.toml
acetele check --config examples/custom_robot/web.toml
~~~

### 2. Start the two processes

Start the example arm in the current terminal.

~~~bash
acetele run --config examples/custom_robot/follower.toml
~~~

Open another terminal in the repository root and start the browser input.

~~~bash
source .venv/bin/activate
acetele run --config examples/custom_robot/web.toml
~~~

### 3. Jog a joint

Open [127.0.0.1:8080](http://127.0.0.1:8080). Confirm that the workspace shows **Example Arm**, then click **获取控制权** to claim control.

1. Select `base` in the list. Check the blue marker on the model. Selecting a joint sends no motion command.
2. Hold **＋ base** at the bottom of the panel and watch the measured angle and model. Release the button or press `Esc` to end the jog.
3. Expand **关节曲线** to review the motion. Press `Ctrl+C` in each terminal when finished.

<details>
  <summary>Drive the same example arm with an external input plugin</summary>

Exit both processes and restart the example follower. Start the leader with the command below. The plugin sends targets for both joints and the browser displays a read-only view.

~~~bash
acetele run --config examples/custom_input/leader.toml --web
~~~

</details>

## Use the workspace

| Task | How |
| --- | --- |
| Take manual control | Set `type = "web"` under `[input]`. Only one window can own control. Reclaim control after the window loses focus or feedback times out. |
| Jog a joint | Select a joint and hold the plus or minus button. Selecting the gripper switches the buttons to **张开** (open) and **闭合** (close). |
| Jog the end effector | Choose **平移** (translation) or **旋转** (rotation) and hold a wheel sector. Releasing or sliding out of that sector ends the jog. Press again to change direction. |
| Inspect the model | Drag to rotate, right-drag to pan and scroll to zoom. Open **视图** to reset the camera or toggle the grid, coordinate axes and target overlay. |
| Review joint angles | Expand **关节曲线** to see the last 5, 10 or 30 seconds. Click a joint name in the legend to toggle its trace. |
| Monitor another input | Add `--web` to a gamepad or leader arm session to monitor feedback and an [optional camera preview](docs/deployment.md#相机与录制). The input device remains in control. |

Controls reflect the capabilities declared by the robot plugin. **Example Arm** supports joint and gripper jogging. **D1-T Nano** also supports X and Z translation, roll and pitch. The [jog wheel](docs/deployment.md#工作台操作) uses the robot base frame. The initial preview and the last frame shown after feedback expires cannot establish the current physical pose.

## Connect your own device

Start from one of the two example packages. Implement the `acetele.sdk` interface, register the Python entry point and install the package on the corresponding host. Check discovery with `acetele list`.

| Plugin | Interface | Entry point group | Runnable example |
| --- | --- | --- | --- |
| Robot | `Robot` | `acetele.robots` | [Implementation](examples/custom_robot/example_arm.py) · [Registration](examples/custom_robot/pyproject.toml) |
| Input | `Input` | `acetele.inputs` | [Implementation](examples/custom_input/example_input.py) · [Registration](examples/custom_input/pyproject.toml) |

The [plugin guide](docs/adapters.md) covers joint order, units, coordinate frames, URDF files and offline validation. The [architecture guide](docs/architecture.md) explains how the processes handle synchronization, motion limits, hardware access and lost connections.

## Choose a device

| Task | Configuration | Installation options and requirements |
| --- | --- | --- |
| ACE joint following | [Leader](examples/ace/leader.toml) · [Follower](examples/ace/follower.toml) | `.[ace,zmq]` and verified local hardware profiles |
| Right-hand XR pose input | [XR leader](examples/xr/leader.toml) · [ACE pose follower](examples/ace/pose-follower.toml) | `.[xr,zmq]` plus XRoboToolkit PC Service and Python bindings |
| Original six-axis D1-T | [Stock](examples/d1t/stock.toml) | Supply the matching six-axis URDF, tool link and [local controller](native/d1t_controller/README.md) |
| Modified five-axis D1-T Nano | [Local IPC](examples/d1t/nano.toml) · [ROS 2](examples/d1t/nano-ros2.toml) | `.[motion,zmq]` or ROS 2 with motion dependencies, a local controller and measured calibration |
| Temporary jogging | [Web](examples/web/leader.toml) · [Keyboard](examples/keyboard/leader.toml) · [Gamepad](examples/joystick/leader.toml) | `.[web,zmq]`, `.[zmq]` or `.[joystick,zmq]` respectively |
| ROS 2 sessions | [Leader](examples/ace/ros2-leader.toml) · [Follower](examples/ace/ros2-follower.toml) | [Build the interfaces and launch package](docs/deployment.md#ros-2) |
| Publish measured arm joints to PX4 | [Required publication](examples/ace/px4-follower.toml) | `standalone` is the default. Configure [XRCE](native/px4_bridge/README.md) or the ROS 2 messages before selecting `px4_required` |

`acetele check --config file.toml --json` reports static capabilities and known limitations without opening hardware. It cannot verify wiring, firmware, controller availability or physical safety. The separate local `calibrate` command can write EEPROM.

## Development

- Read the [0.3 migration notes](CHANGELOG.md) before upgrading. Upgrade both processes together.
- See the [contribution and testing guide](CONTRIBUTING.md), [code of conduct](CODE_OF_CONDUCT.md) and [frontend build instructions](frontend/README.md).
- [Report an issue](https://github.com/Xiangyuan-Xie/ACETele/issues) · [Report a security concern privately](SECURITY.md)

## License and acknowledgments

ACETele is licensed under [Apache-2.0](LICENSE). See [third-party components](docs/third-party.md) for models, libraries and external SDKs.

The workspace draws on [Lichtblick](https://lichtblick-suite.github.io/docs/) and [Viser](https://github.com/viser-project/viser). This page follows [Best-README-Template](https://github.com/othneildrew/Best-README-Template), with an icon from [Tabler](https://tabler.io/icons) and badges generated by [Shields.io](https://shields.io/badges/static-badge).
