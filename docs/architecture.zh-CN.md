# 架构

[English](./architecture.md) | **简体中文**

![hiRobot 架构。顶部、hiRobot 之外：中间是 MCP 客户端（hiAgent、Claude Code、Claude Desktop，以及任何 MCP 客户端），它们通过 MCP 调用左边的 hiTool（感知和规划工具，只读，从不驱动机器人）和右边的 hiVLA（VLA 模型部署）。MCP 客户端通过 stdio 或 HTTP 连到 hirobot.mcp，这是 hiRobot 自带的可选 MCP 服务器，它把一台机器人的工具暴露出去（默认只开 observe；act、skill、episode 需要显式打开），并通过一个名为 "mcp"、优先级最低的租约下发命令，所以遥操作接管可以抢占它。hiVLA 也可以自己驱动机器人：它的 run_episode 在同进程内调用 Robot，读入 Observation，把 ActionChunk 交给 send_action。hiRobot 内部：make_robot 把配置读成 Embodiment，并构建一个栈，从外到内依次是：Robot 接口约定（connect、reset、get_observation、send_action、hold、part(path)、skill）、命令仲裁器（claim 取得租约，TAKEOVER > LAYER_SKILL > CALLER，按部件的租约、包络、审计）、可选的 layer（hiWBC 或你自己的，用 register_layer 注册，可作用于整棵树或某一个部件）、layer 下面的 SafetyGate（一个安全门，按关节的限位沿树向下合并，仿真检查），再到 RobotAssembly 根节点（拆分动作、合并观测、坐标系）直到驱动（body、sim、end_effector、camera、audio，每类设备一个目录）。左侧的 RobotAssembly 树面板给出一个例子：my_lab 下挂一台 g1（本体、两只手、头部摄像头）、一个 arms 节点（两条 UR5e 机械臂）、一个 scene 摄像头和一个麦克风，每一项都标出设备文件和放置方式。右侧：configs 到 Embodiment 到 make_robot，由它构建这个栈，旁边是工具（DofMap、Kinematics、collision）。驱动下方：通过厂商 SDK 连接的真机，以及共用同一套 Robot 约定的仿真器。所有配套项目都是可选的。](../assets/architecture.png)

hiRobot 负责机器人的输入输出。`make_robot` 读取一份配置（一棵设备文件组成的树，变成一个 `Embodiment`），
构建一个由 `Robot` 组成的栈。从下往上：驱动和厂商 SDK 或仿真器通信；一个 `RobotAssembly` 把本体和它的手、
摄像头、音频合成一台；硬件 `SafetyGate` 挂在这个 assembly 上；可选的 layer（用 `register_layer` 注册的插件，
例如负责全身平衡和行走的 [hiWBC](https://github.com/humanoidintelligence/hiWBC)）包在外面；最外层有一个命令仲裁器，决定谁能给这台机器人发命令。`RobotAssembly` 也可以带子部件，
把多台这样的机器人当作一台来驱动：整棵树是一个 `Robot`，共用最外层的安全门和仲裁器，每个部件保留自己的
安全门、layer 和租约。每条命令都经由 `Robot.send_action` 发出，它在驱动接触硬件之前运行安全门，拒绝时抛出
`SafetyError`。硬件安全门在 layer 下面，所以 layer 算出来的关节目标也要过它，任何调用方都无法跳过。

安全门总会检查形状、DoF 数量和数值是否有限；可选地检查关节限位、离上一条目标的步长、离测量位置的距离、电量和
温度，以及在 MuJoCo 里把命令推演一小段（都在配置的 `safety:` 部分设置）。`estop()` 可以从任何线程调用，先直接
到达最底层的驱动，再让每个 layer 停下自己的工作。程序用租约 `robot.claim(name)` 持有命令流；更高的优先级
（遥操作接管）会抢占它，租约还可以带一套更严的安全包络。速度命令在 `command_timeout_s` 内没有刷新就会停下。
`hirobot view` 在栈外以只读方式打开真机，在 MuJoCo 里显示它的姿态。

LLM agent 通过 `hirobot.mcp` 连到机器人 —— 它属于 hiRobot 本身，不是配套项目：
`hirobot mcp <config>` 把一台机器人通过 MCP 暴露出去，agent 的工具调用就变成对 `Robot` 的普通调用。
默认只开 `observe` 一类工具，`act`、`skill`、`episode` 需要显式打开；一次 `send_actions` 最多携带
`max_steps` 个动作（默认 5，上限 50），发完随即 hold。命令会取一个名为 `mcp`、优先级最低的租约，
所以遥操作接管可以抢占这个 agent；和任何其他调用方一样，命令要经过租约的安全包络和 `SafetyGate`。
见 [docs/mcp.zh-CN.md](mcp.zh-CN.md)。

配套项目从外部使用同一个 `Robot`；hiRobot 可以单独工作，不 import 其中任何一个。
[hiWBC](https://github.com/humanoidintelligence/hiWBC)（全身控制）注册一个 layer（在配置中写 `layers: [{type: wbc, ...}]`），
它位于人形机器人的本体之上，每个控制周期把基座速度、motion clip 和 motion latent 转换成保持平衡的
关节目标；这个 layer 本身也是一个 `Robot`，所以它上面的调用方无需改动。[hiVLA](https://github.com/humanoidintelligence/hiVLA) 部署 VLA 模型，
也可以自己驱动机器人：它的 `run_episode` 在同进程内读取 `Observation`，向模型要一个 action chunk，再逐个
`Action` 发给机器人。[hiAgent](https://github.com/humanoidintelligence/hiAgent) 只作为 `hirobot.mcp` 的 MCP 客户端连到机器人；它也可以通过
hiVLA 的 MCP 工具把机器人交给一个 VLA，这些 chunk 仍然经过 hiRobot。[hiTool](https://github.com/humanoidintelligence/hiTool) 把感知和规划模型（分割、检测、深度、抓取候选）作为 MCP 工具，
和 `hirobot.mcp` 并列提供：agent 把从机器人拿到的图像、深度和 `camera_poses` 交给它，拿回可以下发的 3D 目标。
hiTool 从不驱动机器人。

核心概念：

| 概念 | 职责 |
| --- | --- |
| `Embodiment` | 机器人在 policy 眼中的样子：关节（按名称，按 SDK 的顺序）、`floating_base`、末端执行器、摄像头、麦克风 / 扬声器、`control_hz`。由配置构建（一份设备文件或一棵 `assembly:` 树）。 |
| `Observation` / `Action` / `ActionChunk` | 类型化的输入输出。关节空间（通用）+ 可选的基座（人形机器人）+ 可选的任务空间（机械臂）+ 图像。`ControlMode` 选择关节、笛卡尔、基座速度或运动目标；一个 `ActionChunk` 包含多个预测步。 |
| `Robot` | 每个驱动、仿真器和包装器都实现的接口约定：`connect` / `reset` / `get_observation` / `send_action` / `hold` / `set_gains` / `get_status` / `disconnect`，加上 `action_modes`（它接受的模式）和技能 `list_robot_skills` / `run_robot_skill` / `stop_robot_skill`（由机器人控制器或某一层执行、按名字启动的动作）。驱动实现 `_send_action`；`send_action` 先运行安全门。[详情](api.zh-CN.md#robot)。 |
| `SafetyGate` / `SafetyError` | 在 `send_action` 内检查每个动作：形状、DoF 数量和数值是否有限总会检查；配置了时还检查关节限位、步长和跟踪误差上限、电量和温度，以及 MuJoCo 仿真检查。拒绝时抛出 `SafetyError`（`clamp: true` 时改为截断）。由配置的 `safety:` 部分设置。[详情](api.zh-CN.md#safetygate)。 |
| `CommandArbiter` / `CommandLease` | 命令仲裁器和租约。`robot.claim(name, priority)` 让一个程序持有命令流；其他调用方得到 `RobotBusyError`，更高的优先级（`TAKEOVER` > `LAYER_SKILL` > `CALLER`）会抢占。租约可以带一套更严的 `envelope`；claim、抢占和被拒的命令记在审计里（`robot.command_events()`）。没人持有租约时谁都能发命令。[详情](api.zh-CN.md#命令仲裁)。 |
| `Layer` | layer 的基类：包住下面栈的一个 `Robot`（`inner`，只有公开 API）。可以提供层技能（`run_layer_skill`）。[写一个 layer](api.zh-CN.md#编写层)。 |
| `make_robot` / 注册表 | 根据配置名或路径构建栈。驱动和 layer 按名称在注册表中查找（`register_body`、`register_end_effector`、`register_camera`、`register_audio`、`register_layer`）；其他包通过 `hirobot.drivers` entry point 添加自己的驱动。 |
| `RobotAssembly` | `make_robot` 根据配置构建的节点：把设备（摄像头、手、音频）挂接到本体上；带子部件时，把几台完整的机器人当作一个 `Robot` 来驱动，处于共享坐标系中。[详情](api.zh-CN.md#robotassembly)。 |
| `DofMap` / `Kinematics` | 在不同布局之间按名称重排关节向量；MJCF 模型的正向运动学。 |

## 仓库结构

<details open>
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
│       ├── end_effector/    # 手：unitree/sdk2_handcmd (Dex3-1), unitree/sdk2_motorcmds, inspire/sdkpy, robotiq/urcap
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
│   ├── architecture.md      # 本页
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

每个版本改了什么见 [CHANGELOG.zh-CN.md](../CHANGELOG.zh-CN.md)。
