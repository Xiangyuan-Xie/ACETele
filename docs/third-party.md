# 依赖、模型与许可

ACETele 的第一方代码采用 [Apache-2.0](../LICENSE) 许可，发行说明见 [NOTICE](../NOTICE)。安装或再分发外部组件时请分别核对其来源与许可。

## 随包提供

| 内容 | 来源与范围 |
| --- | --- |
| ACE Leader / Follower | 沿用 ACETele 的 URDF、XML 与 11 个 Git LFS 网格。源码检出后需运行 `git lfs pull` |
| D1-T Nano | 按本项目五轴改装的关节定义和尺寸制作的简化运动学示意模型，使用基本几何体。未打包厂商外观网格和原版六轴模型 |
| PX4 消息文本 | [固定版本的 ArmJointState.msg](https://github.com/Xiangyuan-Xie/px4_msgs/blob/0a818904dc20bfea06d79991bcde9cd57c9d5183/msg/ArmJointState.msg) 供 Python 与 C 端检查布局 |
| 工作台与图表 | [React](https://react.dev/)、[Mantine](https://mantine.dev/)、[react-resizable-panels](https://github.com/bvaughn/react-resizable-panels) 和 [uPlot](https://github.com/leeoniya/uPlot) |
| 三维视图 | [Three.js](https://github.com/mrdoob/three.js)、[urdf-loader](https://github.com/gkjohnson/urdf-loaders) 与 [three-viewport-gizmo](https://github.com/Fennec-hub/three-viewport-gizmo) |
| 图标和字体 | [Tabler Icons](https://tabler.io/icons) 提供工作台与文档图标，页首和网站图标使用 Hexagon 3D。[Inter](https://github.com/rsms/inter) 的拉丁字符子集由 [Fontsource](https://fontsource.org/fonts/inter) 提供。中文使用系统字体 |

Vite 在构建时生成[浏览器组件的版本与许可清单](../src/acetele/apps/web/static/THIRD_PARTY_LICENSES.md)。[发行包第三方声明](../THIRD_PARTY_NOTICES) 补充了 URDF 加载器的许可出处和字体许可全文。

## 设计与文档参考

工作台借鉴 [Lichtblick](https://lichtblick-suite.github.io/docs/) 的面板布局和 [Viser](https://github.com/viser-project/viser) 的机器人查看器交互。中英文首页采用 [Best-README-Template](https://github.com/othneildrew/Best-README-Template) 的结构。静态徽章由 [Shields.io](https://shields.io/badges/static-badge) 生成。工作台截图来自本地 Chromium 和离线测试反馈。

## 单独获得

- [ROS 2](https://docs.ros.org/en/humble/) 提供消息、中间件和录制工具。[Pinocchio](https://stack-of-tasks.github.io/pinocchio/) 提供运动学和动力学。Python 依赖按 [pyproject.toml](../pyproject.toml) 的可选组安装。
- 真机 D1-T 使用 [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2) 和 [D1 消息定义](https://github.com/Unitree-edu/D1_arm_recordnreplay)。本仓库不分发 SDK2 的预编译库。请阅读[上游许可](https://github.com/unitreerobotics/unitree_sdk2/blob/main/LICENSE)并核实设备和版本。
- XR 使用 [XRoboToolkit PC Service Python 绑定](https://github.com/XR-Robotics/XRoboToolkit-PC-Service-Pybind)。[XRoboToolkit 示例](https://github.com/XR-Robotics/XRoboToolkit-Teleop-Sample-Python) 是独立参考项目，不需要将其加入 Python 导入路径。
- [RealSense ROS](https://github.com/realsenseai/realsense-ros)、[Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)、[Micro XRCE-DDS Client](https://github.com/eProsima/Micro-XRCE-DDS-Client) 和 [px4_msgs](https://github.com/Xiangyuan-Xie/px4_msgs) 按部署需要选择。Git 子模块记录在 [.gitmodules](../.gitmodules)，不会进入 Python wheel。

使用自有 URDF、照片或网格时，请保留原始来源、许可和必要的署名。
