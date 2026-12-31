<div align="center">
  <img src="docs/assets/acetele.svg" width="72" height="72" alt="" />
  <h1>ACETele</h1>
  <p><strong>可自由组合输入设备和机械臂的遥操作框架</strong></p>
  <p>
    <a href="pyproject.toml"><img src="docs/assets/python.svg" alt="Python 3.10+" /></a>
    <a href="docs/deployment.md#ros-2"><img src="docs/assets/ros.svg" alt="ROS 2 Humble" /></a>
    <a href="docs/deployment.md#zeromq"><img src="docs/assets/transport.svg" alt="ZeroMQ" /></a>
    <a href="LICENSE"><img src="docs/assets/license.svg" alt="Apache-2.0" /></a>
  </p>
  <p>
    <a href="#先在本机跑通"><strong>快速开始</strong></a> ·
    <a href="docs/adapters.md">开发插件</a> ·
    <a href="docs/deployment.md">部署手册</a> ·
    <a href="README.en.md">English</a>
  </p>
  <p><img src="docs/assets/workspace.webp" width="100%" alt="ACETele 工作台的末端点动轮盘。按住 +Z 时，模型显示移动方向，轮盘中央显示实测 Z 坐标" /></p>
  <p><em>D1-T Nano 末端点动 · 简化模型与离线测试数据</em></p>
</div>

ACETele 把输入设备放在主端，把机械臂控制放在从端。你可以用手柄、XR 控制器或网页操作同一台机器人，也可以给现有输入设备换一台机械臂。两端通过 ZeroMQ 或 ROS 2 交换操作意图和实测状态。

<details>
  <summary>目录</summary>

- [先在本机跑通](#先在本机跑通)
- [使用工作台](#使用工作台)
- [接入自己的设备](#接入自己的设备)
- [选择设备](#选择设备)
- [参与开发](#参与开发)
- [许可与致谢](#许可与致谢)

</details>

## 先在本机跑通

在 Linux 上准备 Python 3.10+ 和 Git LFS。下面用两个独立安装的插件驱动内存里的 **Example Arm**。工作台已随包提供，无需连接设备或安装 Node.js、ROS 和厂商 SDK。

> [!WARNING]
> 以下命令只用于示例机械臂。换成真机配置前请完成[硬件检查](docs/deployment.md#硬件检查)。从端执行 `run` 就会读取位置、请求使能并进入保持，即使没有主端连接。请确认机械支撑、活动范围和独立硬件急停。网页的“软件停止”仅发送停止请求。

### 1. 安装并检查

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

### 2. 启动主端和从端

在当前终端启动示例机械臂。

~~~bash
acetele run --config examples/custom_robot/follower.toml
~~~

在仓库根目录另开一个终端，启动网页输入。

~~~bash
source .venv/bin/activate
acetele run --config examples/custom_robot/web.toml
~~~

### 3. 试一次点动

打开 [127.0.0.1:8080](http://127.0.0.1:8080)。确认设备名称为 **Example Arm** 后，点击**获取控制权**。

1. 在列表中选择 `base`，核对模型上的蓝色标记。选择关节不会触发运动。
2. 按住面板下方的 **＋ base**，观察模型和实测角度。松开按键或按 `Esc` 结束点动。
3. 展开**关节曲线**，查看刚才的角度变化。测试结束后，在两个终端分别按 `Ctrl+C` 退出。

<details>
  <summary>用外部输入插件驱动同一台示例机械臂</summary>

结束刚才的两个进程，重新启动示例从端，再用下面的命令启动主端。输入插件向两个关节提供目标值，网页以只读方式显示反馈。

~~~bash
acetele run --config examples/custom_input/leader.toml --web
~~~

</details>

## 使用工作台

| 功能 | 操作 |
| --- | --- |
| 手动控制 | 在 `[input]` 中设置 `type = "web"`。同一时间仅一个窗口可获取控制权。窗口失焦或反馈超时后，需重新获取控制权 |
| 关节点动 | 选择关节，按住加号或减号键调节角度。选择夹爪后，按键切换为“张开”和“闭合” |
| 末端点动 | 选择“平移”或“旋转”，按住轮盘方向键。松开按键或移出当前扇区即结束点动。换向需重新按下 |
| 三维视图 | 左键拖动旋转，右键拖动平移，滚轮缩放。从“视图”菜单重置视角、切换网格和坐标系，或叠加目标姿态 |
| 关节曲线 | 展开后可查看最近 5、10 或 30 秒的角度变化。点击图例中的关节名切换曲线显示 |
| 只读监视 | 使用手柄、主臂等输入设备时，在主端启动命令中加 `--web`。页面仅显示反馈、曲线和[可选相机预览](docs/deployment.md#相机与录制) |

工作台按插件声明的能力显示控制项。**Example Arm** 只支持关节和夹爪点动。**D1-T Nano** 还可沿 X、Z 轴平移，或调节滚转角（Roll）与俯仰角（Pitch）。点动方向以基座坐标系为准，详见[工作台操作](docs/deployment.md#工作台操作)。未连接时的模型预览和数据中断前的最后一帧均无法反映机器人当前位置。

## 接入自己的设备

从对应的示例包开始，实现 `acetele.sdk` 接口并注册 Python 入口点。安装到主端或从端的环境后，用 `acetele list` 检查发现结果。

| 插件 | 接口 | 入口点组 | 可运行示例 |
| --- | --- | --- | --- |
| 机器人 | `Robot` | `acetele.robots` | [实现](examples/custom_robot/example_arm.py) · [注册](examples/custom_robot/pyproject.toml) |
| 输入设备 | `Input` | `acetele.inputs` | [实现](examples/custom_input/example_input.py) · [注册](examples/custom_input/pyproject.toml) |

[插件指南](docs/adapters.md) 介绍关节顺序、单位、坐标系、URDF 和离线检查。[架构说明](docs/architecture.md) 说明同步、限速、断连处理以及设备进程各自的职责。

## 选择设备

| 任务 | 配置示例 | 安装选项或额外条件 |
| --- | --- | --- |
| ACE 主从关节跟随 | [主端](examples/ace/leader.toml) · [从端](examples/ace/follower.toml) | `.[ace,zmq]`，核对各自的硬件配置 |
| XR 右手柄控制末端 | [XR 输入](examples/xr/leader.toml) · [ACE 末端模式](examples/ace/pose-follower.toml) | 主端 `.[xr,zmq]` 和 XRoboToolkit PC Service 及 Python 绑定 |
| D1-T 原版六轴 | [原版](examples/d1t/stock.toml) | 另备匹配的六轴 URDF、工具坐标系和[本地控制器](native/d1t_controller/README.md) |
| D1-T Nano 改装五轴 | [本机 IPC](examples/d1t/nano.toml) · [ROS 2](examples/d1t/nano-ros2.toml) | `.[motion,zmq]` 或 ROS 2、本地控制器与实测标定 |
| 临时点动 | [网页](examples/web/leader.toml) · [键盘](examples/keyboard/leader.toml) · [手柄](examples/joystick/leader.toml) | 主端分别安装 `.[web,zmq]`、`.[zmq]`、`.[joystick,zmq]` |
| ROS 2 主从 | [主端](examples/ace/ros2-leader.toml) · [从端](examples/ace/ros2-follower.toml) | [构建接口与启动包](docs/deployment.md#ros-2) |
| 向 PX4 发布实测臂状态 | [强制发布](examples/ace/px4-follower.toml) | 默认 `standalone` 不依赖 PX4。启用 `px4_required` 前配置 [XRCE](native/px4_bridge/README.md) 或 ROS 2 消息 |

`acetele check --config 文件.toml --json` 列出静态能力和已知限制。它不会打开硬件，也无法确认接线、固件、控制器可用性或现场安全。`calibrate` 是单独的本地 EEPROM 写入流程。

## 参与开发

- 从旧版本升级请阅读 [0.3 迁移说明](CHANGELOG.md)，主从端需要一起升级。
- 修改代码前请阅读[贡献与验证流程](CONTRIBUTING.md)和[行为准则](CODE_OF_CONDUCT.md)。工作台的构建方式见[前端说明](frontend/README.md)。
- [报告问题](https://github.com/Xiangyuan-Xie/ACETele/issues) · [私下报告安全问题](SECURITY.md)

## 许可与致谢

ACETele 采用 [Apache-2.0](LICENSE) 许可。模型、组件和独立 SDK 的来源见[第三方说明](docs/third-party.md)。

工作台的布局参考 [Lichtblick](https://lichtblick-suite.github.io/docs/) 和 [Viser](https://github.com/viser-project/viser)。本页采用 [Best-README-Template](https://github.com/othneildrew/Best-README-Template) 的结构，图标和徽章来自 [Tabler](https://tabler.io/icons) 和 [Shields.io](https://shields.io/badges/static-badge)。
