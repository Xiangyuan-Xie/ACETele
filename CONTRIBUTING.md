# 参与 ACETele

新增机器人或输入设备时，优先从[外部插件](docs/adapters.md)开始。独立适配包可以单独发布和维护。提交框架改动前，请先阅读[模块边界](docs/architecture.md)和[行为准则](CODE_OF_CONDUCT.md)。

## 本地环境

使用 Linux、Python 3.10 或更新版本和 Git LFS。在仓库根目录执行。

~~~bash
git lfs pull
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip
python -m pip install -e '.[dev]' ./examples/custom_robot ./examples/custom_input
python -m pip check
ruff check src tests examples ros2
ruff format --check src tests examples ros2
python -m mypy
python -m pytest -q -rs
~~~

以上测试使用替身、固定数据或本机回环链路。无需连接机械臂。两端插件集成测试需要安装示例包。缺少可选组件时请检查 `pytest -rs` 报告的跳过原因。可选的本地提交钩子使用当前环境的 Ruff 和 mypy。

## 按改动范围验证

- **设备接口或会话**　测试正常跟随、保持、过期、旧序号、重新连接、独立夹爪、停止和资源释放。可复用 [tests/integration](tests/integration) 的真实子进程测试。
- **串口和伺服协议**　提供精确型号、协议文档版本、来源和样例字节。先增加编码、解码、错误帧和带宽预算测试。不要猜测机型寄存器、力矩常数或断电能力。
- **D1-T 或 PX4**　执行 [D1-T 的 CTest 和 IPC 测试](native/d1t_controller/README.md) 或 [PX4 的 C 端校验](native/px4_bridge/README.md)。不要在自动测试中连接真实机器人或飞控。
- **ROS 2**　加载 Humble 与本地接口后运行 `python tests/integration/check_ros.py`。该检查使用 CDR 序列化，不启动节点。改动 ROS 2 控制器时另以 `-DACETELE_ROS2=ON` 构建 C++ 目标。

### 浏览器工作台

使用 Node.js 24 与锁文件安装前端开发依赖。发布包已包含静态资源，普通用户无需 npm。

~~~bash
cd frontend
npm ci
npm run lint
npm run build
cd ..
python -m playwright install chromium
ACETELE_BROWSER_TESTS=1 python -m pytest -q tests/apps/web tests/integration/test_plugins.py
~~~

前端职责和组件来源见[工作台说明](frontend/README.md)。提交 TypeScript、样式、锁文件和重新生成的 `src/acetele/apps/web/static`。使用 `npm run format` 整理源码，`npm run dev` 在修改时自动重新打包。设置 `ACETELE_SCREENSHOTS` 可保存浏览器测试截图。涉及控制的更改需要验证按住、释放、失焦、过期、断连和多个标签页。

### 打包

在干净的源码目录构建，避免混入旧产物。

~~~bash
python -m build
python tests/integration/check_distribution.py dist/*.whl dist/*.tar.gz
git diff --check
~~~

检查 wheel 中的入口点、预设、实际网格和浏览器资源。CI 还会在仓库目录以外安装 wheel 和两个外部插件，运行双端测试。源码包包含原生组件、ROS 2 接口和示例。厂商 SDK 与 Git 子模块需单独准备。

## 提交说明

说明用户可观察到的变化、验证命令、结果及未验证的硬件条件。涉及现场测试时写明设备型号、固件、测试时长和急停条件。清除日志中的密钥、现场地址、设备序列号和个人影像。涉及安全风险时使用[私下反馈渠道](SECURITY.md)。更新用户命令时同步中英文首页。
