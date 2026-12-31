# D1-T 本地控制器

[原版 D1-T](https://www.unitree.com/cn/D1-T/) 与改装的 D1-T Nano 共用一套 C++ 控制器，选择各自的标定文件。Nano 是 ACETele 对五轴改装的命名。Python 从端负责会话、运动映射和 IK，C++ 进程独占厂商通道，负责测量、下发、保持和停止。

| 设备 | Python 入口 | 臂关节 | 模型 |
| --- | --- | --- | --- |
| D1-T | `d1t` | 六轴，模板使用 J0 至 J5 | 必须提供与实物相符的本地 URDF 和 TCP |
| D1-T Nano | `d1t_nano` | 五轴，Joint2 至 Joint6 对应逻辑 J1 至 J5，禁止通道 0 | 随包提供[简化 URDF](../../src/acetele/adapters/robots/d1t/assets/d1t_nano/d1t_nano.urdf) |

Nano 的基座是 `Empty_Link1`，TCP 是 `Empty_Link6`。夹爪的 `Joint_L` 和 `Joint_R` 为两个镜像移动关节，显示范围 0 至 0.033 m。可视行程不能直接换算为舵机角度。原版模板中的六轴名和 `tool` 都需要根据本地模型核对，可选的 `gripper_joints` 数组包含 `name`、`opened` 和 `closed`。

## 离线构建和测试

从仓库根目录运行。需要 CMake、C++17、JsonCpp 和 ZeroMQ 开发包。默认构建只生成核心库和测试程序，不需要厂商 SDK。

~~~bash
cmake -S native/d1t_controller -B build/d1 -DBUILD_TESTING=ON
cmake --build build/d1 --parallel
ctest --test-dir build/d1 --output-on-failure
ACETELE_D1_TEST_HOST="$PWD/build/d1/d1_ipc_test_host" python -m pytest -q tests/adapters/test_d1t.py
~~~

`d1_ipc_test_host` 只链接测试替身，不能驱动硬件。Python 测试需安装 `.[dev]`。`acetele check --config examples/d1t/nano.toml` 可单独检查机器人配置，不会连接控制器。

## 构建厂商后端

单独准备 [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2/releases/tag/2.0.2) 的适用平台库、头文件以及 [D1 消息定义](https://github.com/Unitree-edu/D1_arm_recordnreplay/tree/main/src)。`D1_SDK_ROOT` 下应包含 `msg/ArmString_.hpp`、`msg/ArmString_.cpp`、`msg/PubServoInfo_.hpp`、`msg/PubServoInfo_.cpp`。请核对版本和[厂商许可](https://github.com/unitreerobotics/unitree_sdk2/blob/main/LICENSE)。

~~~bash
cmake -S native/d1t_controller -B build/d1-hw \
  -DACETELE_UNITREE=ON -DBUILD_TESTING=OFF \
  -DD1_SDK_ROOT="$HOME/deps/D1_arm_recordnreplay/src" \
  -DUNITREE_SDK2_ROOT="$HOME/deps/unitree_sdk2"
cmake --build build/d1-hw --parallel
~~~

若已安装 SDK2 的 CMake 配置，省略 `UNITREE_SDK2_ROOT` 即可。若需要本地 ROS 2 接口，先[构建并加载 ACETele 接口](../../docs/deployment.md#ros-2)，再配置 `-DACETELE_ROS2=ON`。两个端点共用同一个控制实现。一次启动只选其中一个。

Linux x86_64 环境也可使用 [conda-forge 的 unitree-sdk2 2.0.2](https://anaconda.org/conda-forge/unitree-sdk2)。在该环境中将 `CMAKE_PREFIX_PATH` 指向安装前缀，保留独立的 `D1_SDK_ROOT`。厂商消息定义不会随 Python wheel 安装。

## 标定与预检

复制 [d1t.json](profiles/d1t.json) 或 [d1t_nano.json](profiles/d1t_nano.json) 到现场配置目录。分发模板禁止直接启用。请保留模板原样。

1. 按实物和厂商标定记录核实每轴的 `channel`、`name`、`sign`、`zero_deg` 和弧度 `limits`。逻辑位置为 `sign × (实测角度 − zero_deg) × π / 180`。关节顺序、名称和限位必须与 Python 模型一致。
2. 填入夹爪的实测 `open_deg`、`closed_deg` 和通道。两端点要不同。需要指定网卡时设置 `network_interface`，留空沿用 SDK 选择。
3. 厂商适配文件 [unitree.cpp](unitree.cpp) 从 `current_servo_angle` 接收反馈，向 `rt/arm_Command` 发送 JSON。位置使用功能码 2，使能使用功能码 5。应由设备负责人核实当前固件、角度单位、模式和部分字段更新的行为。只有确认省略的通道不会被改写，才可设置 `partial_updates_verified`。核实整个配置后设置 `confirmed`。
4. `build/d1-hw/acetele-d1t-controller /本机/标定.json --check` 仅执行静态校验，发生在创建厂商通道之前。成功只表示标定文件结构有效。

## 运行边界

完成[硬件检查](../../docs/deployment.md#硬件检查)后，在从端主机启动控制器。选用 IPC 时，命令格式为 `acetele-d1t-controller PROFILE.json --ipc ipc:///tmp/acetele-d1t-nano.sock`，对应 [nano.toml](../../examples/d1t/nano.toml)。选用 ROS 2 时，命令格式为 `acetele-d1t-controller PROFILE.json --ros2 /acetele/d1t_nano`，对应 [nano-ros2.toml](../../examples/d1t/nano-ros2.toml)。ROS 2 使用 `control` 服务和 `command`、`state` 话题。两种方式都使用本机单调时钟，控制器和 Python 从端需在同一主机运行。

进程要求独占控制权。Python 请求的截止时间为 65 ms，控制器以 100 ms 为状态和臂目标看门狗期限。夹爪写入不会刷新臂指令。停止和正常断开已使能的控制器都会锁存停止，需要先检查设备再重新启动控制器。强制 PX4 发布失败采用 `detach` 请求保持，现场仍需确认设备和供电状态。

厂商 DDS 写入成功只代表本地发送结果。目标硬件、固件和急停行为必须在受控环境独立验收。
