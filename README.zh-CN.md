# 👋 hiRobot：控制多种机器人的统一接口层

<div align="center">

**作者：**[人形智能小组](https://humanoidintelligence.github.io)

[OpenMOSS](https://openmoss.ai) / [上海创智学院](https://www.sii.edu.cn/) / [复旦大学](https://www.fudan.edu.cn/)

[English](./README.md) | **简体中文** · **文档：** [支持的机器人](docs/supported_robots.zh-CN.md) · [入门](docs/getting_started.zh-CN.md) · [设置指南](docs/setup/README.zh-CN.md) · [架构](docs/architecture.zh-CN.md) · [API 参考](docs/api.zh-CN.md) · [MCP](docs/mcp.zh-CN.md) · [更新日志](CHANGELOG.zh-CN.md) · [贡献指南](CONTRIBUTING.md) · [PyPI](https://pypi.org/project/hirobot/)

**配套项目：** [hiWBC](https://github.com/humanoidintelligence/hiWBC) · [hiVLA](https://github.com/humanoidintelligence/hiVLA) · [hiTool](https://github.com/humanoidintelligence/hiTool) · [hiAgent](https://github.com/humanoidintelligence/hiAgent) · [hiUI](https://github.com/humanoidintelligence/hiUI)

<!-- hardware-gallery:start -->

<table>
<tr><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_g1.png" width="100" alt="Unitree G1"></a><br><sub>Unitree G1</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_h1.png" width="100" alt="Unitree H1"></a><br><sub>Unitree H1</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_h1_2.png" width="100" alt="Unitree H1-2"></a><br><sub>Unitree H1-2</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_h2.png" width="100" alt="Unitree H2"></a><br><sub>Unitree H2</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/fourier_gr1.png" width="100" alt="Fourier GR1"></a><br><sub>Fourier GR1</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/fourier_gr2.png" width="100" alt="Fourier GR2"></a><br><sub>Fourier GR2</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agibot_x1.png" width="100" alt="AgiBot X1"></a><br><sub>AgiBot X1</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agibot_g1.png" width="100" alt="AgiBot G1"></a><br><sub>AgiBot G1</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agibot_g2.png" width="100" alt="AgiBot G2"></a><br><sub>AgiBot G2</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agilex_aloha.png" width="100" alt="AgileX ALOHA"></a><br><sub>AgileX ALOHA</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/franka_fr3.png" width="100" alt="Franka FR3"></a><br><sub>Franka FR3</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/ur_ur5e.png" width="100" alt="UR5e"></a><br><sub>UR5e</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agilex_piper.png" width="100" alt="AgileX PiPER"></a><br><sub>AgileX PiPER</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/widowx_250s.png" width="100" alt="WidowX 250S"></a><br><sub>WidowX 250S</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_go2.png" width="100" alt="Unitree Go2"></a><br><sub>Unitree Go2</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/unitree_dex3.png" width="100" alt="Unitree Dex3-1"></a><br><sub>Unitree Dex3-1</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/inspire_rh56dfx.png" width="100" alt="Inspire RH56DFX"></a><br><sub>Inspire RH56DFX</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/agibot_omnipicker.png" width="100" alt="AgiBot OmniPicker"></a><br><sub>AgiBot OmniPicker</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/robotiq_2f85.png" width="100" alt="Robotiq 2F-85"></a><br><sub>Robotiq 2F-85</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/realsense_d435i.png" width="100" alt="RealSense D435i"></a><br><sub>RealSense D435i</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/realsense_d457.png" width="100" alt="RealSense D457"></a><br><sub>RealSense D457</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/realsense_d405.png" width="100" alt="RealSense D405"></a><br><sub>RealSense D405</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/realsense_l515.png" width="100" alt="RealSense L515"></a><br><sub>RealSense L515</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/stereolabs_zed.png" width="100" alt="ZED 2i / ZED Mini"></a><br><sub>ZED 2i / ZED Mini</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/pollen_microduck.png" width="100" alt="Pollen microduck"></a><br><sub>Pollen microduck</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/mondo_beni.png" width="100" alt="Mondo Beni"></a><br><sub>Mondo Beni</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/pollen_reachy_mini.png" width="100" alt="Pollen Reachy Mini"></a><br><sub>Pollen Reachy Mini</sub></td><td align="center"><a href="docs/supported_robots.zh-CN.md"><img src="assets/hardware/more.png" width="100" alt="查看全部 →"></a><br><sub>查看全部 →</sub></td></tr>
</table>

<!-- hardware-gallery:end -->

</div>

<!-- toc -->

<details>
<summary><b>目录</b></summary>

- [简介](#简介)
- [架构](#架构)
- [统一接口](#统一接口)
- [支持的机器人](#支持的机器人)
- [仓库结构](#仓库结构)
- [快速开始](#快速开始)
- [下一步](#下一步)
- [联系方式](#联系方式)
- [引用](#引用)
- [许可证](#许可证)

</details>

<!-- /toc -->

## 简介

hiRobot 为模型和 agent 提供一种统一的方式来观测和控制机器人（**人形或机械臂，仿真或真机**），
不论底层是哪家厂商的 SDK。控制代码写一次，就能在任何有驱动的机器人上运行。

- **一个接口，多种机器人**：关节按名字、可选的浮动基座、末端执行器和摄像头都在配置里描述；
  不同厂商的几台机器人可以当作一个 `Robot` 一起驱动。
- **仿真与真机对称**：改配置里的一个字段，就从 MuJoCo 机器人换成真机；仿真模型放在 Hugging Face
  （[hirobot-assets](https://huggingface.co/datasets/humanoidintelligence/hirobot-assets)）。
- **原生 Agent 友好**：`hirobot mcp <config>` 把任何机器人提供给 Claude Code 这样的 LLM agent，
  默认只开观测，命令同样经过 `SafetyGate` 和一个可被遥操作接管的租约。
- **与 VLA 解耦**：VLA 读 `Observation`、出 `ActionChunk`；换模型只改
  [hiVLA](https://github.com/humanoidintelligence/hiVLA) 服务。
- **层次化设计**：每类部件（本体、末端执行器、摄像头、音频）有自己的接口约定和驱动；
  全身控制等控制器以 layer 的形式叠在上面。在已支持的 SDK 上加新型号只需要配置。
- **文档详细**：每台机器人都有设置指南（SDK、网络、上电与安全、第一个动作、常见的坑），每个调用都写明了出错情况。

> [!WARNING]
> **状态：早期开发中。** API 尚不稳定，随时可能变动。
>
> **真机安全。** 受软件控制的机器人可能伤人，也可能损坏自身。在硬件上运行之前，请仔细阅读本仓库，
> 包括你的机器人的[设置指南](docs/setup/README.zh-CN.md)。
> 先在仿真中调试到能用，再一步步转到真机：先只读，再把机器人吊在龙门架上用低增益运行，
> 急停放在手边，机器人够得着的范围内不站人。

## 架构

![hiRobot 架构。顶部、hiRobot 之外：中间是 MCP 客户端（hiAgent、Claude Code、Claude Desktop，以及任何 MCP 客户端），它们通过 MCP 调用左边的 hiTool（感知和规划工具，只读，从不驱动机器人）和右边的 hiVLA（VLA 模型部署）。MCP 客户端通过 stdio 或 HTTP 连到 hirobot.mcp，这是 hiRobot 自带的可选 MCP 服务器，它把一台机器人的工具暴露出去（默认只开 observe；act、skill、episode 需要显式打开），并通过一个名为 "mcp"、优先级最低的租约下发命令，所以遥操作接管可以抢占它。hiVLA 也可以自己驱动机器人：它的 run_episode 在同进程内调用 Robot，读入 Observation，把 ActionChunk 交给 send_action。hiRobot 内部：make_robot 把配置读成 Embodiment，并构建一个栈，从外到内依次是：Robot 接口约定（connect、reset、get_observation、send_action、hold、part(path)、skill）、命令仲裁器（claim 取得租约，TAKEOVER > LAYER_SKILL > CALLER，按部件的租约、包络、审计）、可选的 layer（hiWBC 或你自己的，用 register_layer 注册，可作用于整棵树或某一个部件）、layer 下面的 SafetyGate（一个安全门，按关节的限位沿树向下合并，仿真检查），再到 RobotAssembly 根节点（拆分动作、合并观测、坐标系）直到驱动（body、sim、end_effector、camera、audio，每类设备一个目录）。左侧的 RobotAssembly 树面板给出一个例子：my_lab 下挂一台 g1（本体、两只手、头部摄像头）、一个 arms 节点（两条 UR5e 机械臂）、一个 scene 摄像头和一个麦克风，每一项都标出设备文件和放置方式。右侧：configs 到 Embodiment 到 make_robot，由它构建这个栈，旁边是工具（DofMap、Kinematics、collision）。驱动下方：通过厂商 SDK 连接的真机，以及共用同一套 Robot 约定的仿真器。所有配套项目都是可选的。](assets/architecture.png)

驱动和厂商 SDK 或仿真器通信；`RobotAssembly` 把本体和它的手、摄像头、音频合成一台；`SafetyGate` 挂在这个 assembly 上，
在所有 layer（例如 [hiWBC](https://github.com/humanoidintelligence/hiWBC)）下面；最上面的命令仲裁器决定谁能发命令。
每个 layer 本身也是一个 `Robot`。详见 [docs/architecture.zh-CN.md](docs/architecture.zh-CN.md)。

## 统一接口

每台机器人，不论真机还是仿真、来自哪家厂商，都是从配置构建的一个 `Robot`。控制代码读 `Observation`、发 `Action`；
换机器人只改配置名。

| 名字 | 是什么 |
| --- | --- |
| `make_robot(config)` | 从内置配置（`hirobot configs`）或 YAML 文件构建 `Robot`；`sim=True` 在 MuJoCo 中运行 |
| `Robot` | `connect`、`reset`、`get_observation`、`send_action`、`hold`、`estop`、`disconnect`；`embodiment` 和 `action_modes` 说明机器人有什么、接受什么；`part(path)` 是多机组装中的一个部件 |
| `Observation` | 关节状态、基座 IMU 和里程计、末端位姿、夹爪开度、相机图像和深度 |
| `Action` | 一个 `mode` 加上它的目标：关节（`POSITION`、`VELOCITY`、`TORQUE`、`PD`）、末端位姿（`CARTESIAN`、`CARTESIAN_DELTA`）、基座运动（`BASE_VELOCITY`、`BASE_POSE`）、全身动作（`MOTION_LATENT`、`MOTION_CLIP`）；`gripper` 任何模式下都可以发 |
| `ActionChunk` | VLA 一次推理给出的 `T` 个动作 |
| 技能 | `list_robot_skills`、`run_robot_skill`：机器人自带的技能和各 layer 的技能在同一个列表里 |
| `SafetyGate` | 每个动作交给驱动之前都要经过它的检查（限位、步长、仿真检查） |
| MCP | `hirobot mcp <config>` 把同一套接口以工具的形式提供给 LLM agent（[docs/mcp.zh-CN.md](docs/mcp.zh-CN.md)） |

签名和出错情况见 [API 参考](docs/api.zh-CN.md)。

## 支持的机器人

仿真 / 真机：✅ 已支持并验证 · ⌛ 还没支持，或已支持但还没验证。

| 类别 | 机器人（仿真 / 真机） |
| --- | --- |
| 人形 | Unitree G1 ✅/✅、H1 ⌛/✅、H1-2 ✅/⌛、H2 ✅/⌛；Fourier GR1 ✅/⌛、GR2 ✅/⌛；AgiBot X1 ⌛/⌛；EngineAI PM01 ✅/⌛、T800 ✅/⌛；RoboParty RPO ✅/⌛、RP1 ✅/⌛ |
| 四足 | Unitree Go2 ✅/⌛ |
| 轮式双臂 | AgiBot G1 ⌛/✅、G2 ⌛/⌛；AgileX ALOHA ⌛/✅ |
| 机械臂 | Franka FR3 ⌛/✅；UR5e ✅/✅（也可双臂）；AgileX PiPER ✅/✅；Trossen WidowX 250S ✅/✅；SO-101、SO-100 ✅/⌛ |
| 小型机器人 | Mondo Beni ✅/⌛；Pollen microduck ✅/⌛、Reachy Mini ✅/⌛ |
| 灵巧手、夹爪 | Unitree Dex3-1 ✅/✅；Inspire RH56DFX ⌛/✅；Sharpa Wave ✅/⌛；Wuji 灵巧手 ✅/⌛；Robotiq 2F-85、AgiBot OmniPicker、PiPER 和 WidowX 的夹爪 ⌛/✅ |
| 摄像头 | Intel RealSense D435i、D405、D457、L515 ⌛/✅；Stereolabs ZED 2i、ZED Mini ⌛/✅；Orbbec Dabai DC1 ⌛/✅ |

任何 ROS 2 机器人都可以用通用的 [`ros2` 驱动](docs/setup/ros2.zh-CN.md)；每台机器人的配置、驱动、设置指南和照片见
[docs/supported_robots.zh-CN.md](docs/supported_robots.zh-CN.md)。

## 仓库结构

<details>
<summary><b>显示目录树</b></summary>

```
hiRobot/
├── src/hirobot/
│   ├── __init__.py          # 公开 API：make_robot、Robot、Observation、Action……
│   ├── cli.py               # `hirobot info`、`configs`、`sim`、`view`、`check`、`assets`、`scan`、`init`、`setup`、`mcp`
│   ├── assets.py            # `hirobot assets`：下载仿真模型
│   ├── testing.py           # assert_layer_uses_public_api，给 layer 包用
│   ├── core/                # embodiment、types、robot + robot_skills、dof、stamps
│   ├── devices/             # end_effector、camera、audio：接口约定和注册表
│   ├── geometry/            # transforms、kinematics、collision
│   ├── loading/             # config、tree、layout、legacy、build、registry、sdk
│   ├── assembly/            # RobotAssembly + parts、node、part_layers
│   ├── control/             # safety（安全门）、arbiter、layer、watchdog
│   ├── sim/                 # sim_world、sim_check、check_sim、view
│   ├── layers/              # mink_ik：用 IK 把末端目标变成关节位置
│   ├── record/              # Recorder：把回合录成 LeRobot v3.0 数据集
│   ├── mcp/                 # MCP 服务器：把机器人的工具交给 AI 智能体
│   ├── scan/                # `hirobot scan` / `init`：只读地扫描本机、USB 设备和机器人网络
│   ├── setup/               # `hirobot setup`：安装并检查一份配置需要的东西（读驱动的 manifest）
│   ├── configs/             # 内置配置（随包安装）
│   │   ├── body/ end_effector/ camera/ microphone/ speaker/   # 每个型号一份设备文件，按厂商分目录
│   │   └── robots/          # 整台机器人和多机 assembly（franka_ur5e_dual）；*_mujoco 加 sim: 段
│   └── drivers/             # <part>/<SDK vendor>/<SDK or protocol>/{driver.py, manifest.yaml}
│       ├── body/            # unitree/sdk2, fourier/grx, agibot/gdk, franka/droid, ur/rtde, agilex/piper_sdk, trossen/dynamixel, feetech/sts, pollen/{dynamixel,reachy_mini_sdk}, mondo/nebi, generic/ros2
│       ├── end_effector/    # 手：unitree/sdk2_handcmd (Dex3-1), unitree/sdk2_motorcmds, inspire/sdkpy, robotiq/urcap, sharpa/wave_sdk, wuji/wuji_sdk
│       ├── camera/          # unitree/{sdk2_videohub,image_server}, intel/realsense, orbbec/pyorbbecsdk, stereolabs/zed, agibot/cosine; generic/{video_file,array}
│       ├── audio/           # unitree/sdk2_voice; generic/{wav,sounddevice}
│       ├── sim/             # toy/（`toy`）、mujoco/（`mujoco`）
│       └── _sdk/            # 同一 SDK 内部共享的代码（Unitree DDS 初始化，每个进程一次）
├── examples/                # 可复制的配置：真机、read_only、多机；rehearse_in_sim.py、mink_ik_g1.py、record_g1.py、mcp/
├── scripts/
│   ├── unitree_setup.py          # Unitree 机器人上的 status / hold / move / restore
│   ├── unitree_estop.py          # 软件急停（Ctrl-C 时进入阻尼）
│   ├── dex3_setup.py             # G1 Dex3 手的 status / wiggle（从不控制本体）
│   ├── inspire_serial_to_dds.py  # H1 Inspire 手：RS485 串口 <-> DDS 桥接，运行在 PC2 上
│   ├── inspire_hand_demo.py      # 缓慢张开 Inspire 手，然后复位（不动本体）
│   └── camera_image_server.py    # 通过 ZeroMQ 以 JPEG 发布摄像头画面（image_server 格式）
├── docs/
│   ├── getting_started.md   # README 之后：真机 G1、多台机器人、MCP
│   ├── architecture.md      # 整个栈、核心概念和这棵目录树
│   ├── add_a_robot.md       # 新机器人或 SDK 的配置、驱动、测试
│   ├── mcp.md               # MCP 服务器
│   ├── api.md               # 公开 API 参考（中文：api.zh-CN.md）
│   ├── supported_robots.md  # 真机和仿真机器人：图片、配置、驱动、真机验证
│   └── setup/               # 各机器人的硬件设置指南（中文：<robot>.zh-CN.md）
├── tests/                   # pytest 测试集；仿真器和 SDK 都是假的，不需要 GPU
│   ├── drivers/             # 与 src/hirobot/drivers/ 对应：每个 SDK 一个 fake_sdk.py + test_contract.py
│   └── data/                # expanded_configs.json：每个内置机器人配置的快照
├── assets/                  # README 和文档图片；hardware/：机器人照片
└── CHANGELOG.md             # 每个版本的变化（中文：CHANGELOG.zh-CN.md）
```

</details>

## 快速开始

**安装。** `.[all]` 装上所有可选功能（约 1 GB，不含 GPU 库）；只装核心（numpy、pydantic、pyyaml）约 70 MB：

```bash
pip install 'hirobot[all]'       # 下面列的全部，从 PyPI 安装
# 或者：pip install hirobot      # 核心：接口、toy 驱动、安全门
# 从源码：git clone https://github.com/humanoidintelligence/hiRobot.git && pip install -e './hiRobot[all]'
# extras：sim（MuJoCo 机器人）· assets（仿真模型）· record（LeRobot 数据集）· ik（mink_ik 层）
#         · camera · video · audio · mcp（MCP 服务器）· dev
hirobot info --config unitree_g1  # 一份配置描述的 embodiment（不需要机器人，不需要 GPU）
hirobot setup unitree_g1 --check  # 这台机器还缺什么（SDK、权限、网络）；去掉 --check 就安装
```

**仿真。** 先在 MuJoCo G1 上调试控制代码（需要 Python 3.10+）。获取模型（[详情](docs/setup/unitree.zh-CN.md#5-mujocog1可选)），
然后在查看器中打开：

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch unitree_g1
hirobot sim unitree_g1_mujoco --viewer
```

基本的控制循环：读取观测，发送动作，最后保持。下面这段在 2 秒内把右肘弯到 1 rad：

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("unitree_g1_mujoco")   # 骨盆固定，就像吊在龙门架上的机器人
robot.connect()
robot.reset()
elbow = robot.embodiment.joint_names.index("right_elbow")

for step in range(100):                   # control_hz = 50 时为 2 秒
    obs = robot.get_observation()         # joint_pos、基座 IMU、images["head"]
    target = obs.joint_pos.copy()
    target[elbow] = min(target[elbow] + 0.01, 1.0)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
robot.hold()
robot.disconnect()
```

仿真器每次 `send_action` 推进一步，所以循环不需要计时器；在真机上，要按 `robot.embodiment.control_hz`
控制节奏。其他 `*_mujoco` 配置（UR5e、PiPER、WidowX 250S 等）见[仿真机器人](docs/supported_robots.zh-CN.md#仿真机器人)。

**在浏览器里查看。** [hiUI](https://github.com/humanoidintelligence/hiUI) 能显示任何配置，仿真和真机都行：
3D 模型、相机、关节曲线和健康状态。它的滑条、技能和停止按钮和你自己的代码一样经过命令租约和安全门。

```bash
pip install 'hiui[camera]'
hiui --config unitree_g1_mujoco       # 打开 http://127.0.0.1:8600/
```

远程访问的方法见 hiUI 的 README。

<picture><source media="(prefers-color-scheme: dark)" srcset="assets/hiui/overview-zh-dark.png"><img src="assets/hiui/overview-zh-light.png" alt="hiUI 首页，仿真 Unitree G1：3D 模型、基座姿态和关节滑条、头部相机"></picture>

## 下一步

| 想要 | 看 |
|---|---|
| 接口的每个调用 | [API 参考](docs/api.zh-CN.md#robot-一览) |
| 运行真机 | [入门](docs/getting_started.zh-CN.md#真机unitree-g1)、[设置指南](docs/setup/README.zh-CN.md) |
| 把几台机器人当作一台来驱动 | [入门](docs/getting_started.zh-CN.md#多台机器人作为一个) |
| 把机器人交给 AI agent | [入门](docs/getting_started.zh-CN.md#ai-agentmcp)、[MCP](docs/mcp.zh-CN.md) |
| 添加机器人、手、摄像头或 SDK | [添加新机器人](docs/add_a_robot.zh-CN.md)、[贡献指南](CONTRIBUTING.md) |

## 联系方式

- [Peng Li](https://artpli.github.io): pengli.ds [at] gmail.com
- [Xipeng Qiu](https://xpqiu.github.io): xpqiu [at] fudan.edu.cn

## 引用

如果你在研究中使用了 hiRobot，请引用：

```bibtex
@misc{hirobot,
  title  = {hiRobot: A Unified Interface Layer for Controlling Diverse Robots},
  author = {Li, Peng and Zhang, Yifei and Zhuang, Zihan and Dong, Yi and Gui, Tao and Qiu, Xipeng},
  year   = {2026},
  url    = {https://github.com/humanoidintelligence/hiRobot}
}
```

## 许可证

[Apache License 2.0](LICENSE)。
