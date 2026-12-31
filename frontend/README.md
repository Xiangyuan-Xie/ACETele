# ACETele 工作台

主端在同一个本机地址提供静态文件、WebSocket、URDF 和相机预览。Python 包内已有完整的离线构建，运行工作台无需启动开发服务器。

![工作台显示 D1-T Nano 模型、末端点动轮盘与关节角度](../docs/assets/workspace.webp)

默认页面显示机器人状态和读数。使用网页输入并获取控制权后，工作台才显示点动面板。关节点动采用先选择、再按住的操作方式。末端点动使用平移和旋转轮盘。完整操作与状态说明见[部署手册](../docs/deployment.md#工作台操作)。

## 开发

使用 Node.js 24 或 22.12+ 和 npm。在仓库根目录执行。

~~~sh
cd frontend
npm ci
npm run lint
npm run build
~~~

`npm run dev` 监听修改并重新打包。按[无硬件示例](../README.md#先在本机跑通)启动主从端，刷新主端页面即可查看修改。提交源文件、锁文件及重新生成的 `src/acetele/apps/web/static/`。CI 会对比构建结果。

## 文件职责

| 文件 | 职责 |
| --- | --- |
| [main.tsx](src/main.tsx) | 组合监视与手动控制页面，保存面板尺寸，管理当前模式和选择 |
| [Status.tsx](src/Status.tsx) | 显示连接、控制权、反馈时效、故障和停止确认 |
| [Inspector.tsx](src/Inspector.tsx) | 根据设备能力显示关节列表、末端执行器和速度选项 |
| [Jog.tsx](src/Jog.tsx) | 处理点动键的鼠标、触屏和键盘事件，统一松开、移出和失焦行为 |
| [Wheel.tsx](src/Wheel.tsx) | 将可用轴映射到轮盘方向，展示当前轴的读数。仅扇区的可见路径接受按压 |
| [Viewport.tsx](src/Viewport.tsx) | 管理视图菜单、操作说明、加载状态和相机预览 |
| [model.ts](src/model.ts) | 加载本地 URDF，按关节名称及夹爪映射更新实测模型与目标模型 |
| [viewer.ts](src/viewer.ts) | 管理三维场景、相机、光照、尺寸变化和 WebGL 资源 |
| [annotations.ts](src/annotations.ts) | 从模型和相机矩阵计算关节标记、平移箭头和旋转弧线 |
| [Readings.tsx](src/Readings.tsx) · [measurements.ts](src/measurements.ts) | 布置实测读数，转换单位和 ZYX 欧拉角，计算行程与提示 |
| [JointPlot.tsx](src/JointPlot.tsx) | 在内存中保存最近 30 秒的实测数据，绘制缩略图和可展开的关节曲线 |
| [connection.ts](src/connection.ts) · [protocol.ts](src/protocol.ts) | 声明会话和反馈类型，管理 WebSocket、控制权、点动续发与释放 |
| [style.css](src/style.css) · [controls.css](src/controls.css) · [readings.css](src/readings.css) | 分别管理工作台布局和视图、点动控件、读数和曲线 |

设备开发者通常只需实现 [Python 插件](../docs/adapters.md)。`RobotInfo` 声明关节名、限位、可操作轴与可视化模型，`RobotState` 提供读数。新增设备沿用同一套界面。模型文件缺失或浏览器不支持 WebGL 2 时，读数和曲线仍可使用。

所有点动键共用一个连接。切换速度、轴或模式会结束当前点动。一次按压仅控制一个方向，指针移出后必须重新按下。控制权和指令时效由主端的 [Controls](../src/acetele/apps/web/controls.py) 校验。

## 组件与验证

面板布局参考 [Lichtblick](https://lichtblick-suite.github.io/docs/)，操作组件参考 [Viser](https://github.com/viser-project/viser)。使用 [Mantine](https://mantine.dev/)、[Tabler Icons](https://tabler.io/icons)、[react-resizable-panels](https://github.com/bvaughn/react-resizable-panels)、[uPlot](https://github.com/leeoniya/uPlot) 和 [three-viewport-gizmo](https://github.com/Fennec-hub/three-viewport-gizmo)。依赖及许可见[第三方说明](../docs/third-party.md)。

安装[开发依赖](../CONTRIBUTING.md#本地环境)后，在仓库根目录运行。

~~~sh
python -m playwright install chromium
ACETELE_BROWSER_TESTS=1 python -m pytest -q tests/apps/web tests/integration/test_plugins.py
~~~

将 `ACETELE_SCREENSHOTS` 设为本地目录可保存浏览器测试截图。测试使用固定反馈、模拟触屏事件和内存中的示例机械臂。相机测试使用浏览器生成的小图，无需物理设备。
