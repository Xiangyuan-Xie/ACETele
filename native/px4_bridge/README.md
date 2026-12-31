# 可选的 PX4 XRCE 发布组件

只用于同时选择 `transport = "zmq"` 和 `deployment = "px4_required"` 的从端。普通遥操作无需此组件。ROS 2 的 PX4 发布使用 [RosPx4](../../src/acetele/adapters/px4/ros.py)。

## 构建

从 Git 检出目录的根目录运行。此构建需要两个子模块，并会按 [CMake 配置](CMakeLists.txt) 下载指定版本的 Micro-CDR、Fast CDR、Fast DDS 和 foonathan/memory。请使用单独安装目录。

~~~bash
git submodule update --init --recursive third_party/micro_xrce_dds_client third_party/micro_xrce_dds_agent
cmake -S native/px4_bridge -B build/px4 \
  -DACETELE_XRCE_PREFIX="$HOME/.local/lib/acetele/xrce-2.4.2"
cmake --build build/px4 --parallel 2
~~~

目标目录包含 Micro XRCE-DDS Agent 2.4.2、Client 2.4.0、`bin/ace-px4-xrce-publisher` 以及 `share/ace-px4-xrce/manifest.json`。已有符合版本的安装时，可用 `-DACE_PX4_XRCE_PUBLISHER_ONLY=ON` 单独构建发布进程，设置 `CMAKE_PREFIX_PATH` 与 `CMAKE_INSTALL_PREFIX` 指向独立目录。

[从端示例](../../examples/ace/px4-follower.toml)显式设置 `[px4].prefix`。未设置时读取 `ACETELE_XRCE_PREFIX`，再回退至上面的默认目录。默认 Agent UDP 端口为 8888，必须在启动前空闲。桥接进程会管理 Agent 和发布者的启动与退出。

## 数据和测试

[ArmJointState.msg](../../src/acetele/adapters/px4/ArmJointState.msg) 固定为 14 个臂关节槽位。前 `joint_count` 项按配置顺序打包，未用位置补零。时间戳为微秒，速度是否存在由 `arm_velocity_valid` 表示。夹爪和灵巧手不计入。C 端校验固定长度、有效槽位和新鲜度。

~~~bash
mkdir -p build
cc -std=c99 -Wall -Wextra -Werror -Inative/px4_bridge/include \
  native/px4_bridge/src/arm_joint_state.c native/px4_bridge/tests/arm_joint_state_test.c \
  -o build/px4-wire
build/px4-wire
python -m pytest -q tests/adapters/px4
~~~

若已构建上述组件，可在隔离网络中设置 `ACETELE_TEST_XRCE_PREFIX` 指向安装目录后执行同一测试。该选项会启动实际 Agent 和本地发布进程并发送测试状态。测试回执证明本地发布链路工作，不代表飞控已消费数据。可设置 `ACETELE_PX4_SCHEMA` 指向固定版本的 `px4_msgs/msg/ArmJointState.msg` 进行文件一致性检查。
