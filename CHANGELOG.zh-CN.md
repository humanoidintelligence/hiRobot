# 更新日志

每个 hiRobot 版本用户看得到的变化，新的在上面。格式参照
[Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)。0.1.0 之前任何版本都可能有不兼容的接口改动，
这类改动列在"移除"或"变更"下，并标 **不兼容**。

## [0.0.21] - 2026-12-23

`mink_ik` 层可以驱动腿和腰归全身控制器管的人形机器人的手臂。

### 新增

- `mink_ik` 的 `base:`（MJCF body 名，例如 `torso_link`）：目标和层报告的 `ee_poses` 相对这个 body。每个 frame 都要在它下面；
  不在它下面的关节不参与求解。
- `mink_ik` 的 `max_ee_speed: [m/s, rad/s]`：末端目标每秒最多移动多远。远的 `CARTESIAN` 目标分几条命令走到，过大的
  `CARTESIAN_DELTA` 被截短。默认不限。

### 变更

- `mink_ik` 不再求解下层机器人 `POSITION` 模式 `ignored_joints` 里的关节，它们保持测量值。以前会解，机器人再丢掉结果。
- `ik` extra 接受 0.0.13 起的 mink（原来要 1.4）和 3.1.6 起的 mujoco，所以 `mink_ik` 能在固定了旧 mujoco 的环境里跑
  （mujoco 3.3.1 上的 mink 0.0.13）。MuJoCo 仿真驱动仍要 mujoco 3.16+。

## [0.0.20] - 2026-12-22

机器人自己声明是什么类型、每个相机从哪里看、每个关节属于哪一肢，用户界面不用再按名字猜。

### 新增

- `EmbodimentKind.QUADRUPED`。body 设备文件可以写 `kind:`（`humanoid`、`arm` 或 `quadruped`）；不写时照旧按浮动基座定。
- `Camera.role`：相机从哪里看（`head`、`wrist`、`chest`、`scene`、`base`），相机键 `role:`，通常在机器人配置的
  `overrides` 里按机器人写。内置机器人配置和 examples 都写了。
- `Joint.group`：关节属于哪一肢（`left_arm`、`right_arm`、`arm`、`left_leg`、`front_left_leg`、……、`waist`、`head`、
  `left_hand`、`gripper`、`wheel`），关节键 `group:`。内置 body 和末端执行器文件的每个关节都写了。
- MCP `describe_robot` 给出每个关节的 `group` 和每个相机的 `role`。hiRobot 自己不读这两个字段，都是自由字符串。

### 变更

- **不兼容** `unitree_go2` 和 `unitree_go2_mujoco` 的 `kind` 是 `quadruped`（原来是 `humanoid`）。

## [0.0.19] - 2026-12-22

驱动可以说明某种动作模式不控制哪些关节。

### 新增

- `ActionModeInfo.ignored_joints`：某种动作模式不下发命令的关节，它们在 `joint_target` 里的值照收但丢掉（比如全身控制器接管时
  `position` 下的腿和腰）。MCP `describe_robot` 会带上它；名字不是机器人的关节时报错。

## [0.0.18] - 2026-12-20

接入 Unitree Go2，MuJoCo 里夹爪和灵巧手能开合，加了两台 PiPER 同桌和带 Franka Hand 的 FR3，Inspire 灵巧手在仿真里有触觉读数。

### 新增

- Unitree Go2（EDU）：真机配置 `unitree_go2`（sport mode 技能和 `SportClient.Move`；还没上过真机）和 `unitree_go2_mujoco`。
- MuJoCo 里夹爪能动：`Action.gripper` 驱动模型的手指执行器，`Observation.gripper` 回报开度，覆盖 PiPER、WidowX 250 S 和带 Robotiq 2F-85 的 UR5e。
  设备文件里写 `model.grippers`（本体）或 `model.gripper`（末端执行器）。
- 灵巧手的设备文件写了 `grasp: {open, closed}` 后，可以用 `Action.gripper`（0 握拳、1 张开）开合，真机和仿真都行；
  Unitree Dex3-1 两只手都有这两个姿态（握拳姿态还没上真机试）。
- MuJoCo 配置 `agilex_piper_dual_mujoco`（两台 PiPER 在同一张桌前）和 `franka_fr3_hand_mujoco`（FR3 加 Franka Hand，DROID 相机布局），
  以及这两份加上 `mink_ik` 层、可以笛卡尔控制的版本（`agilex_piper_dual_mujoco_ik`、`franka_fr3_hand_mujoco_ik`；extra `ik`）。
- 仿真里的 Inspire RH56DFX：`tactile["<hand>_force"]` 读 6 个 MuJoCo touch 球，单位 N（四指末节指腹、拇指尖，以及对应
  `thumb_rotation` 的拇指第一节，是近似值）；还没和真机读数对比过。示例 `examples/unitree_h1_inspire_grip.yaml` 让两只手握住一根 bar。
- `sim.scene` 支持 `pkg://` 路径；桌面场景随包发布。
- 仿真资产 v7：加了 Go2（v6）和 Franka Hand 及 `fr3_hand_hirobot.xml`（v7）。

### 变更

- 仿真机器人里带 `sim:` 的触觉传感器，`units` 是 N；设备文件里写的 `units`（比如 `raw`）是真机的单位。

## [0.0.17] - 2026-12-18

`Observation` 里有了力和触觉读数（仿真、录制、live 和 MCP 都带），接入 Sharpa Wave 和 Wuji 灵巧手，MuJoCo 里多了几台人形，
新的 live 监视器给另一个进程里的查看器用，双臂仿真可以用一个 IK 层控制。

### 新增

- Sharpa Wave 灵巧手（22 关节）：驱动 `sharpa_wave_sdk`（Sharpa 的 Wave SDK）、左右手配置，以及装左手或右手的 UR5e，
  真机（`ur_ur5e_sharpa`、`ur_ur5e_sharpa_left`）和 MuJoCo（`ur_ur5e_sharpa_mujoco`、`ur_ur5e_sharpa_left_mujoco`）都有。
- Wuji 灵巧手一代（20 关节）：驱动 `wuji_sdk`（wuji-sdk，USB，新 extra `wuji`；还没上过真机）、左右手配置，以及装左手或右手的
  UR5e（`ur_ur5e_wuji`、`ur_ur5e_wuji_left` 和它们的 `_mujoco` 配置）。
- Unitree H1-2、H2（`unitree_h1_2_mujoco`、`unitree_h2_mujoco`）和 Fourier GR1T1、GR1T2、GR2（`fourier_gr1t1_mujoco`、
  `fourier_gr1t2_mujoco`、`fourier_gr2_mujoco`）的 MuJoCo 配置。
- 仿真资产 v5（`hirobot assets fetch`）：加入 Sharpa Wave 和 Wuji 灵巧手的模型。
- `hirobot.mcp.serve_while(robot, work)`：`work(url)` 在另一个线程里跑的时候通过 MCP 提供这台机器人，机器人的调用留在调用方线程；
  不管 `work` 怎么结束，服务都会关掉。见 docs/mcp.zh-CN.md。
- MCP over HTTP：可选的 bearer token（`start_mcp`、`serve_mcp`、`serve_while` 的 `token=`；`hirobot mcp` 读 `HIROBOT_MCP_TOKEN`），
  以及错误码 `EPISODE_OVER`：评测结束回合后再发命令时返回。
- `hirobot.record.live`：`LiveMonitor` / `attach()` 在一个 Unix socket 上以 JSON 行的形式提供运行中机器人的
  状态、相机画面（小 JPEG）、命令和调用方发的事件，供另一个进程里的查看器（hiUI）使用。某个客户端连续
  `heartbeat_s`（1 秒）没收到消息时给它发 `heartbeat`。新 extra `live`（Pillow）。见 docs/live.zh-CN.md。
- 本体的 `model: {frictionloss: ...}`：仿真里关节的干摩擦，一个数或逐关节列表，覆盖 MJCF 里的值（和 `armature`
  一样）。H2 保留它 MJCF 里的 0.2；robot config 可以在本体的 `overrides: {model: ...}` 下写 `frictionloss: 0`。
- 力和触觉：`Observation.wrench`（每个传感器 `[fx, fy, fz, tx, ty, tz]`）和 `Observation.tactile`（每个传感器
  一个数组），在 body 和末端的设备文件里用 `force_sensors:` 声明（`ForceSensor`：`kind`、`link` / `pos` / `quat`、
  `shape`、`units`、显示量程、分区 `layout`）。MuJoCo 里六维力是一个 site 加 `force` + `torque`（读的是下面子树作用
  在它上面的力，含工具自重），触觉是 `touch` 小球（`sim:`）。数据集多了 `observation.wrench` 和
  `observation.tactile` 摘要（每个传感器和分区的和 / 最大值），`meta/hi/info.json` 里有 `hi.force_sensors`。
  live：`hello.force_sensors`、`state.wrench`、`state.tactile`（摘要），`tactile_full=True` 时发整个阵列（最多 5 Hz）。
  MCP 观测两个都带。
- UR e 系列：内置六维力传感器是 `wrench["tcp_force"]`（base 系）。Inspire RH56DFX：每指力是 `tactile["<hand>_force"]`。
- `RobotAssembly.model`：在同一个仿真世界里（`sim:`）时是合并后的 `MjModel`，所以根上一个不写 `model:` 的
  `mink_ik` 能解双臂配置（`franka_ur5e_dual`、`ur5e_dual`）的每条臂；`part_frame(path)` 给出部件的 placement
  位姿。layer 都会转发。
- UR e 系列（工具法兰）、PiPER、SO-100、SO-101、WX250s、FR3（DROID，法兰）、GR1T1、GR1T2 的末端补了 frame
  （`link` 和 `pose`），仿真里有 `ee_poses`，`mink_ik` 不写 `frames:` 就能用。

### 变更

- **不兼容** UR（`ur_rtde`）：`joint_torque` 改为 NaN；它原来填的是电机电流，现在在 `extra["joint_current"]`。
- **不兼容** Unitree Dex3：压力阵列从 `extra["<hand>_pressure"]` 移到 `tactile["<hand>_pressure"]`。
- 仿真里的 Unitree H2：逐关节 armature 改为 0.02（头部 0.01），和 H2 行走策略训练时用的值一致，替换 MJCF 里的 0.01。
- `mink_ik`：同一个 link 上的两个末端（UR 的 `tcp` 和装在法兰上的夹爪）现在一起移动，不再互相拉扯。
- 从 PyPI 安装：README 和文档改用 `pip install 'hirobot[...]'`，源码安装留作一行注释。

### 修复

- WX250s 上的 `mink_ik`：MJCF 里手指的初值在关节范围之外，每次求解都失败；起始姿态现在先裁剪进范围。

## [0.0.16] - 2026-12-13

`hirobot setup` 安装并检查一份机器人配置在这台电脑上需要的东西，`hirobot scan` 能认出摄像头、串口适配器和机械臂控制器，
MCP 服务器加了做末端移动的 `move_to_pose` 和 `check_reachable`。

### 新增

- `hirobot setup 配置...`：安装并检查一份机器人配置在这台电脑上需要的东西。它读各驱动的 `manifest.yaml`，
  装进运行它的 Python：hiRobot 的 extras 和 pip 包、要从 git 装的 SDK（按 manifest 的 commit 克隆到
  `~/.local/share/hirobot/src`，再 `pip install -e`）、仿真模型（`hirobot assets fetch`）。用户组、udev 规则、
  机器人网段、CAN 接口和 CycloneDDS C 库只检查，打印修法（常常带 `sudo`），从不执行。机器人那一侧的步骤打印成清单。
  `--check` 只报告，`--dry-run` 再列出命令，`--json` 输出报告；安装前先问，stdin 不是终端又没给 `--yes` 时只检查。
  配置里有 `wbc` layer、装了 hiWBC 时，把这个 layer 交给 hiWBC 的 setup。库：`hirobot.setup.run()`。见 docs/setup/README.zh-CN.md。
- 新 extras：`ur`、`piper`、`franka`、`fourier`、`dynamixel`、`realsense`；驱动的 manifest 加了机器可读的
  `setup`、`system`、`robot`、`probe` 字段。
- `hirobot scan` 还按驱动 manifest 的 `probe:` 认硬件：已知的 USB 设备（RealSense、Orbbec、ZED 摄像头，
  Dynamixel 和 Feetech 机械臂的串口适配器），以及只读地问 UR 控制器的 dashboard 或 DROID 服务器的端口。
  `--host IP`（可以给多次）指定要问的地址。报告多了 `devices` 一部分（`usb`、`network`、`notes`）。
  见 docs/api.zh-CN.md"`hirobot scan` 和 `hirobot init`"。
- `docs/` 可以构建成网站（Jekyll + Just the Docs）：English / 中文切换、搜索，以及链接和锚点检查
  （`docs/_check_links.sh`）。
- MCP 工具 `move_to_pose`（类别 `act`）：把末端移到基座系里的目标位姿，等到位再返回；速度有上限，可设位置和姿态容差、超时。
  返回 `reached`、`stopped`（`reached` / `timeout` / `stalled` / `refused` / `stop`）、每个末端停下时的误差（`reached` 时在容差内）和新的观测。
  只在接受 `cartesian` 的机器人上列出（比如配了 `mink_ik` 层）；`examples/mcp/ur5e_mink_ik_sim.yaml` 是 MuJoCo 里的 UR5e 加这一层。`mcp:` 新增 `move_timeout_max`、`move_max_linear_speed`、
  `move_max_angular_speed`。见 docs/api.zh-CN.md"移动到目标位姿"。
- MCP 工具 `check_reachable`（类别 `observe`）：IK 能不能把末端放到目标位姿，不动机器人。返回 `reachable`，
  以及每个末端的 `reachable`、`position_m` 和 `orientation_rad`（解出的最近位姿的误差）。只检查 IK 是否收敛（不查碰撞、
  不查路径）。只在带有能检查的 IK 层的机器人上列出；库调用是 `MinkIkLayer.check_reachable()`。见 docs/api.zh-CN.md"检查可达性"。
- sdist 带上 `examples/`（给人复制的配置和脚本）；wheel 不带。

### 变更

- **Breaking（SPI，驱动包）**：驱动的 `manifest.yaml` 里有 hiRobot 不认识的键（顶层、`sdk`、`system` 或 `probe` 条目）时，
  现在加载失败，抛出写明文件名的 `ValueError`，不再忽略这个键。

### 修复

- 文档里 `examples/rehearse_in_sim.py` 和 `hirobot view` 写的是 `--body KEY=VALUE`，实际选项是 `--driver KEY=VALUE`。
- `wav_mic`、`wav_speaker` 和 `video_file` 驱动会展开 `path` 里的 `~`，和 MuJoCo、Feetech 驱动一致；`wav_speaker` 会创建输出目录。

## [0.0.15] - 2026-12-12

新机器人：Mondo Beni（MuJoCo 仿真，以及当作底盘的真机）、EngineAI PM01 和 T800、RoboParty RPO 和 RP1 的
MuJoCo 仿真，以及 SO-101 / SO-100 机械臂。动作可以带每关节的速度目标（给轮子用），MCP 服务可以每个回合在后台线程里起一个。

### 新增

- The Robot Studio SO-101 和 SO-100 机械臂：`robotstudio_so101`、`robotstudio_so100`（真机）和
  `robotstudio_so101_mujoco` / `robotstudio_so100_mujoco`（仿真，用 MuJoCo Menagerie 的模型）。新驱动 `feetech_sts`
  通过 `feetech-servo-sdk`（`pip install 'hirobot[feetech]'`）和六个飞特 STS3215 舵机通信。它从舵机里读 lerobot
  的校准，从不写 EEPROM；设了 `lerobot_calibration` 时还会核对舵机和 lerobot 校准文件是否一致。夹爪是
  `Action.gripper["ee"]`，取值 `[0, 1]`。还没在真机上跑过（见 docs/setup/robotstudio_so101.zh-CN.md）。
- `Embodiment.action_mode_info` 和 `hirobot.ActionModeInfo`：驱动可以按动作模式写明这台机器人上数值的含义：取值范围 `range`、
  超出是否裁剪 `clipped`、单位 `units`、坐标系 `frame`，以及自由文本 `notes`。MCP 的 `describe_robot` 新增 `action_mode_info`
  一项，只列这台机器人有的模式；`send_actions` 的动作说明也提示 agent 先读它。**这会改变 agent 看到的内容**：`describe_robot`
  多一个键，没填的机器人（目前 hiRobot 里所有驱动）是 `{}`；`send_actions` 的 schema 说明多一句。
- `hirobot.mcp.start_mcp(robot, ...)`：在后台线程里用 streamable HTTP 跑 MCP 服务，返回一个带 `url`、`port` 和 `close()`
  的句柄，可以每个评测回合起一个服务。默认只监听 127.0.0.1，`port=0` 时由系统挑空闲端口。`close()` 释放 MCP 租约，不断开机器人。
  `serve_mcp` 不变。
- `hirobot.mcp.CallerThreadExecutor`：让 MCP 工具的机器人调用在创建它的线程上执行，这个线程要泵它（`run_until`）。GL 上下文
  绑在创建线程上的仿真器（用 EGL 的 LIBERO、robosuite）需要它：从别的线程调用时返回的图是错的（花屏，或者所有相机都是同一帧），而且不报错。`stop` 照旧立刻
  生效；没人取的调用返回 `TIMEOUT`，`close()` 时还在排队的调用返回 `BACKEND_UNAVAILABLE`，这两种调用都不会执行。
- Mondo Beni 的 MuJoCo 仿真：`mondo_beni_mujoco`（8 个关节：髋、膝、轮、云台），用 Open-Beni `4545b86`（MIT）的模型，
  每个关节一个力矩电机，电枢、摩擦和膝关节弹簧取训练时的值（`beni_hirobot.xml`）。`hirobot assets fetch mondo_beni`
  下载模型。用 Open-Beni 训练好的策略经 hiRobot 驱动检查过。设备文件
  `model.sensors` 里列出的仿真传感器出现在 `Observation.extra` 里；Beni 的头部陀螺是 `extra["head_angular_velocity"]`。
- Mondo Beni 真机：`mondo_beni_real` 和 `mondo_nebi` 驱动，基于非官方的 nebi 库（`pip install 'hirobot[beni]'`，
  Python 3.10+）。Beni 由固件自己平衡，不接受关节命令，所以驱动是没有关节的底盘：接受 `BASE_VELOCITY`
  `[vx, 0, wz]`，上报俯仰、横滚、前进速度和电量。只在 nebi 的模拟器上检查过，没上过真机。
- `Joint.drive`，取 `"position"`（默认）或 `"velocity"`：标出哪些关节跟随
  `Action.joint_velocity`，而不是位置目标。Mondo Beni 的轮子 `LW`、`RW` 在设备文件里写了
  `drive: velocity`；写了 `drive: velocity` 但 `model.kp` 不是 0 的关节，加载时报错。
  **agent 看到的内容有变化**：MCP `describe_robot` 里每个关节多一个 `drive` 键（除 Beni 的轮子外都是
  `"position"`）。`hirobot info` 会列出速度关节。
- `safety.max_base_velocity` `[vx, vy, wz]`：安全闸按轴把 `Action.base_velocity` 裁到这个范围内。
- `Action.joint_velocity`：`POSITION` / `PD` 指令可选的每关节速度目标 `dq*`，用在阻尼项
  `kd (dq* - dq)` 里；`None` 和以前一样是 `dq* = 0`。`kp = 0` 的关节按它跟踪速度，其余关节保持位置
  （腿旁边的轮子）。`mujoco` 仿真和 `unitree_sdk2`（作为 LowCmd `dq`；只有设了 joint_velocity 时 Unitree 才发给定的 dq，否则和以前一样发 0）接受它；其他机器人收到带它的动作时拒绝
  （`SafetyError`），哪些接受看 `Robot.accepts_joint_velocity`。形状不对或有非有限值时安全闸拒绝。MCP 的
  `send_actions` 工具也接受它。
- EngineAI PM01 和 T800 的 MuJoCo 仿真：`engineai_pm01_mujoco`、`engineai_t800_mujoco`（以及跑在 toy 驱动上的
  `engineai_pm01`、`engineai_t800`），用 EngineAI 原生 SDK 的模型，增益和默认姿态取 engineai_rl_lab 训练时的值。
  `hirobot assets fetch engineai_pm01 engineai_t800` 下载模型。用 engineai_rl_lab 的 AMP 行走策略经 hiRobot 驱动检查过：
  两台都能站立、向前走、边走边转，不会摔倒；原地转向（训练从不给这种指令）转不起来。指令 0.5 m/s 时 PM01 走 0.35 m/s
  （见 docs/setup/engineai.zh-CN.md）。真机没有驱动。
- RoboParty RPO（Roboto Origin，23 个关节）和 RP1（28 个关节）的 MuJoCo 仿真：`roboparty_rpo_mujoco`、
  `roboparty_rp1_mujoco`（以及跑在 toy 驱动上的 `roboparty_rpo`、`roboparty_rp1`），增益和默认姿态取 RoboParty
  行走策略的值。`hirobot assets fetch roboparty_rpo` 下载 RPO 的模型（`rpo_description` `9634c8b`，CERN-OHL-W-2.0）。
  RP1 的模型没有许可证文件，所以不在资源数据集里，要自己 clone `rp1_description`（见 docs/setup/roboparty_rp1.zh-CN.md）。
  用 RoboParty 的行走策略经 hiRobot 驱动检查过：指令 0.5 m/s 时 RPO 走 0.48 m/s、RP1 走 0.43 m/s，指令 ±0.5 rad/s
  时两台都能转向，倾角最大 7.3°。只用 PD 保持默认姿态时两台都会摔倒。真机没有驱动。

### 变更

- `hirobot.assets.REVISION` 改为 `v4`。资源数据集的 `v4` 在 `v3` 的文件之外，多了 `mondo/`（Open-Beni `4545b86` 的 MJCF
  和 `beni_hirobot.xml`）、`menagerie/robotstudio_so101` 和 `menagerie/trs_so_arm100`，
  `README.md` 和 `menagerie/SOURCE.md` 里也列上了。
- RoboParty RP1（`roboparty_rp1_mujoco`）的模型缺失时，报错改为说明怎样把 `rp1_description` clone 到
  `~/.cache/hirobot/assets`，并指向 `docs/setup/roboparty_rp1.zh-CN.md`，不再让人看 `hirobot assets list`，
  因为数据集里没有 RP1。这类模型列在 `hirobot.assets.BY_HAND` 里。

## [0.0.14] - 2026-12-11

修复关键帧含自由关节的 MuJoCo 模型；支持的机器人页面分开标真机和仿真。

### 修复

- 带关键帧的模型用 `sim.fixed_base` 时不再报 `invalid qpos size`（例如 `pollen_microduck` 配
  `sim: {fixed_base: [body]}`，hiApp 的仿真模式就是这样设的）。删自由关节时，每个关键帧里它的 7 个 qpos 和 6 个 qvel
  也一起删掉，其它关节的关键帧值不变。

### 变更

- [docs/supported_robots.zh-CN.md](docs/supported_robots.zh-CN.md) 分开标真机和仿真：✅ 表示真机上跑过或有 `*_mujoco` 配置，
  ⌛ 表示真机还没在硬件上跑过。

## [0.0.13] - 2026-12-11

新增两台 Pollen Robotics 的小型机器人：Reachy Mini 头部和 microduck 双足，都支持真机和 MuJoCo。两台都还没在真机上跑过。

### 新增

- **Pollen Reachy Mini**：`pollen_reachy_mini`（真机，经 Pollen 的 SDK）和 `pollen_reachy_mini_mujoco`（仿真），本体模型
  `body/pollen/reachy_mini`（9 个电机关节）。驱动 `pollen_reachy_mini_sdk` 需要新的可选依赖 `reachy_mini`
  （`reachy-mini>=1.16,<1.17`，Python 3.11+）。天线角度的正负号以模型为准，驱动在和 SDK 之间收发时转换。
- **Pollen microduck**：`pollen_microduck`（真机，经 Dynamixel）和 `pollen_microduck_mujoco`（仿真，timestep 0.005 s），
  本体模型 `body/pollen/microduck`（15 个关节）。驱动 `pollen_dynamixel` 一次同步读取全部舵机和 IMU；第一条命令先设增益和目标，
  再上力矩。鸭子要有行走策略才能站住，比如 hiWBC 的 `microduck_loco`。连接前先停掉机器人自己的 `robotd`。
- `hirobot assets fetch pollen_microduck` 下载 microduck 的 MJCF（microduck_rl）。网格是 CC BY-NC-SA 4.0 许可，只能非商业使用。
- 模型路径可以写成 `pkg://<包名>/<路径>`，指向已安装 Python 包里的文件，查找时不导入这个包。Reachy Mini 的 MJCF
  就是这样从已安装的 `reachy_mini` 包里读取的。
- [docs/supported_robots.zh-CN.md](docs/supported_robots.zh-CN.md) 和 README 的硬件墙把两台机器人列在"小型机器人"下。

### 变更

- `hirobot.assets.REVISION` 改为 `v3`。资源数据集的 `v3` 和 `v2` 文件相同，只多了 `pollen/`。

## [0.0.12] - 2026-12-10

ROS 2 驱动断开后不再留下 spin 线程；README 缩短，细节移到 `docs/` 下的三篇新文档。

### 变更

- README 保留简介、架构、支持的机器人、快速开始和"下一步"表，其余移到新文档：
  [docs/getting_started.zh-CN.md](docs/getting_started.zh-CN.md)（真机 Unitree G1 第一个动作、多台机器人作为一台、经 MCP 交给 AI agent）、
  [docs/architecture.zh-CN.md](docs/architecture.zh-CN.md)（整个栈、核心概念和仓库目录树）、
  [docs/add_a_robot.zh-CN.md](docs/add_a_robot.zh-CN.md)（添加机器人、手、摄像头或 SDK）。"Robot 一览"表只留在
  [docs/api.zh-CN.md](docs/api.zh-CN.md#robot-一览) 里。每篇都有英文版。
- [docs/supported_robots.zh-CN.md](docs/supported_robots.zh-CN.md) 里还没上过真机的机器人由目标日期改标"计划中"。

### 修复

- 最后一个 ROS 2 驱动断开时，共用的 ROS 2 spin 线程（`hirobot-ros2`）会停下。以前如果 `rclpy.init()` 是应用自己调的，
  hiRobot 不关 rclpy（这是对的），但这个线程会一直转到进程退出。

## [0.0.11] - 2026-12-08

MCP agent 能拿到深度图，以及拍图那一刻每个相机的位姿；每个 MCP 结果格式统一，并带错误码。观测标明底座位姿所在的坐标系，Unitree G1 报告里程计。
安全闸检查真实的（非对称）关节行程，不再对 PD 目标做行程检查。

### 新增

- **经 MCP 出深度**：`get_observation`、`send_actions`、`reset` 接受 `depth: true`。每个被选中、有深度的相机多一个
  `resource_link`，指向一个 `.npy`（`application/x-npy`）：float32，沿光轴的米制深度，没读数处为 0，保持相机原始分辨率并对齐到
  它的彩色图，所以 `describe_robot` 里的内参直接可用。客户端用 `resources/read` 读取；结果本身从不带数组。链接的 `_meta` 给出
  `camera`、`dtype`、`shape`、`unit`、`frame` 和 `stamp`（`{t, seq}`），用来和彩色图配对。服务器保留最近 `depth_keep` 张
  （`mcp:` 配置，默认 8）。
- **经 MCP 出相机位姿**：带图像或深度的观测结果带 `camera_poses`，`{相机: [x, y, z, qx, qy, qz, qw]}`，即每个相机光学系在
  机器人 base 系下的位姿，在和图像同一个观测上算出。
- **`hirobot.camera_pose_in_base(source, camera, obs)`**：某次观测时相机在机器人 base 系下的位姿，用本体 MJCF 在
  `obs.joint_pos` 上做正运动学，再叠加相机的 mount。返回 `(pos, quat)`，变换 base <- camera，四元数 `[x, y, z, w]`。
  用于装在会动的 link 上的头部或腕部相机。
- **`Observation.base_frame`**：`"world"`（仿真真值）或 `"odom"`（会漂移的里程计，同 ROS REP 105），即 `base_position` 和
  `base_orientation` 所在的坐标系；`BASE_POSE` 目标也在这个系里。所有报告 `base_position` 的驱动同时设 `stamps["odom"]`。
  录制器把每段录制的第一个值写进 `meta/hi/info.json` 的 `hi.base_frame`，MCP 观测里也带它。
- **Unitree G1 里程计**：`unitree_sdk2` 驱动订阅 `rt/odommodestate`，最新读数不超过 0.2 s（`odometry_max_age_s`）时填
  `base_position`、`base_linear_velocity`、`base_frame: "odom"` 和 `stamps["odom"]`，读数原样转发。默认打开，只读模式也打开；
  `odometry: false` 关掉。
- **仿真里程计漂移**：`sim: {odom: {drift: {pos_std, yaw_std, seed}}}`（单独的 `mujoco` 本体用 `odom` 选项）给底座位姿加一个平面随机游走，
  以 `"odom"` 报告，真值放在 `extra["world_base_position"]` / `extra["world_base_orientation"]`。`reset(seed)` 重新开始。默认关。
- **MCP 工具注解**：每个工具都写了四个 MCP 注解（只读、破坏性、幂等、涉及外部世界），也有 `outputSchema`；类别在
  `_meta.category` 里。
- **MuJoCo 深度**：声明 `depth: true` 的相机同时渲染 `Observation.depth`，和彩色图同一个时间戳。G1 仿真配置
  （`unitree_g1_mujoco*`、`unitree_g1_dex3_mujoco`）给头部相机打开了它。

### 变更

- **不兼容**（应用 API）：**MCP 结果格式统一**，用 hi 系列 MCP server 共用的格式。`structuredContent` 成功和失败都是
  `{ok, code, message, data, frames}`；工具原来返回的内容现在放在 `data` 里。失败带 `code`：`INVALID_INPUT`、`BUSY`、
  `LEASE_PREEMPTED`、`SAFETY_REFUSED`、`FAULT`、`SKILL_REFUSED`、`BACKEND_UNAVAILABLE` 或 `INTERNAL`（`hirobot.mcp.ERROR_CODES`）。
  `frames` 标出 `data` 里字段所在的坐标系（`base`、`world`、`odom`、`camera:<相机名>`）。文本块第一行是 `<tool>: ok` 或
  `<tool> failed: <CODE>: <message>`，后面是 `data` 的 JSON。见 docs/api.zh-CN.md "结果和错误码"。
- **不兼容**（应用 API）：`send_actions` 有一步被机器人拒绝时，整个结果是错误（`isError`，带这一步的错误码）；以前它是成功结果，
  带 `stopped: "refused"`。`data` 里仍有 `sent`、`of`、`stopped`、`error` 和新观测。`data.execution_uncertain: true` 表示这次失败
  可能已经让机器人动了。
- MCP 深度图的 `_meta.frame` 改为 `camera:<相机名>`。
- **`safety.joint_limit` 接受真实关节行程**：除了一个对称的数，还可以每个关节一个数、每个关节一对 `[lower, upper]`，或者
  `"embodiment"`，用每个关节自己的 `Joint.position_limit`。G1 MuJoCo 配置用 `"embodiment"`。目标超出关节自身机械限位不到
  0.05 rad（`RANGE_TOLERANCE`）时，被夹回行程内而不是拒绝，所以保持一个略微越过限位的实测姿态也行。你自己写的更紧的限制照原样执行。
  租约的 envelope 可以只收紧非对称行程的一边。
- **不兼容**（应用 API）：`joint_limit` 不再作用于 `PD` 关节目标。PD 目标是拉力，行走策略常态性地把目标指到行程之外来要力矩。
  `max_joint_step` 和 `max_joint_error` 对 PD 照旧生效。
- 标量 `joint_limit` 拒绝时报出超限最多的那个关节。

## [0.0.10] - 2026-11-28

`sim` extra 在它支持的每个 Python 上都能装上了。

### 变更

- **不兼容**：`sim` extra 需要 mujoco 3.16 及以上、Python 3.10 及以上（`mujoco>=3.16; python_version >= '3.10'`；
  `ik` extra 和 MuJoCo 驱动的 `minimum` 跟着改）。以前在 Python 3.9 上 `pip install 'hirobot[sim]'` 会选到没有 3.9 wheel 的
  mujoco 3.5，从源码构建失败。3.16 之前的 mujoco 会去掉 URDF 网格路径里的目录，Fourier GR1 模型加载不了，H1-2 和 GR1T2
  模型保持不住初始姿态。现在 Python 3.9 上这个 extra 什么都不装，仿真以外的功能照旧。

## [0.0.9] - 2026-11-28

组装体里某个部件上的全身控制器在仿真里照常运行，应用也能读到它。插件包可以带自己的配置。
几个机器人在 MuJoCo 里更能保持姿态。

### 新增

- **`Robot.idle_step()`**：仿真里按上一条命令走一个控制周期，每个 layer 推进一拍控制器；真机上什么都不做。
  它不发命令，别的租约占着机器人时也能用。
- **`PartView.layer`**：`robot.part("g1").layer` 是那个部件上 layer（`layers: [{type: ..., part: g1}]`）的只读视图
  （`LayerView`），没有则为 `None`。有 `type`、`action_modes`、`direct_joints`、`motion_spaces`、`cartesian_targets`、
  `fault`、`get_status()`、`list_layer_skills()`、`layer_skill_running`，以及读公开属性的 `get(name)`。它不能发命令。
- **插件包的配置**：在 `hirobot.configs` entry-point 组里注册的包可以带一个配置目录。`available_configs()`、
  `make_robot("名字")` 和 `defaults:` 都能找到其中的配置；和内置配置同名时内置的优先。`available_configs(plugins=False)`
  只列 hiRobot 自己的。
- **`hirobot.testing.assert_forwards(wrapper, inner, *, changes=())`** 和 `FORWARDED`：检查包装器把 `Robot` 的每个公开方法和
  属性原样向上转发。docs/api.zh-CN.md"配置之外的包装器"：把 `Robot` 包一层再交出去的代码（比如评测器）继承 `Layer`。

### 变更

- `unitree_h1_2`（加了转子惯量）、`franka_fr3_droid`（用 MJCF 执行器的增益）和 `fourier_gr1t1` / `fourier_gr1t2`
  有了仿真增益。原来用默认增益时，H1-2 的手腕振荡，FR3 的 joint2 下垂 1.4 rad，GR1 的腰下垂 0.3 rad。
- `Layer` 转发 `accepts_parts`、`command_timeout_s` 和 `part()`。以前组装体外面的整机 layer 会拒绝 `Action.parts`。

### 修复

- 部件上的 layer 在仿真里，动作没提到它的部件时也推进控制器，和 docs/api.zh-CN.md 说的一致；以前直接推进的是它下面的部件。
- 没覆盖 `_idle_step` 的 layer 在仿真里报 `AttributeError`，时间推进不了。
- `sim: {fixed_base: [...]}` 焊住的根 body 和子 body 之间的接触重新排除：Unitree H1 的腰转不动。

## [0.0.8] - 2026-11-27

更多机器人能在仿真里跑：带 Inspire 手的 Unitree H1、Fourier GR2 和 Trossen ALOHA 能在 MuJoCo 里运行，
机械臂、H1 / H2 和 URDF 模型上的相机画面不再是黑的。README 介绍了网页界面 hiApp。

### 新增

- 末端执行器的 **`joint_map`**（只用于仿真）：每个手部关节驱动一组模型关节，各自到 `offset + scale * value`，
  读数取第一个。Inspire RH56DFX 手用上了它，`unitree_h1_inspire` 现在用 `h1_with_hand.xml` 在 MuJoCo 里跑
  （每只手 12 个手指关节，归一化值 0 为握紧、1 为张开）。`safety.sim_check` 目前拒绝带 `joint_map` 的机器人。
- **`model: {joint_names: {旧名: 新名}}`**：在模型编译前给 MJCF 关节（以及引用它们的执行器）改名。
- **`hirobot.sim.world_spec.world_spec(config)`**：一个配置所有本体组合成的未编译 MjSpec（前缀、安装位姿、
  `fixed_base`），不加默认场景，同时返回关节名。给多本体配置的查看器用。
- 新配置 `fourier_gr2` 和 `trossen_aloha`。`agilex_piper`、`franka_fr3_droid`、`franka_ur5e_dual` 和
  `trossen_wx250s`（腕部相机）有了默认的相机安装位姿。
- README 加了"网页界面"一节，介绍 [hiApp](https://github.com/humanoidintelligence/hiApp)：在浏览器里驱动任意 hiRobot 配置。

### 变更

- 模型自己没有地板、灯光或天空的仿真世界会加一个默认场景（`hirobot.sim.stage`）。以前 Menagerie 机械臂、H1 / H2
  和 URDF 模型上的相机画面是黑的。
- 共享仿真世界也能编译只有 URDF 的本体（自动加位置电机）；`safety.sim_check` 仍然需要 MJCF。
- 没有任何视图驱动的执行器（H1 腕部关节、Menagerie 夹爪）用固定 PD 保持初始位置，不再是零力矩。

## [0.0.7] - 2026-11-26

录制成 LeRobot 数据集、末端目标的 IK 层、MCP 服务器、通用 ROS 2 本体驱动、相机内参，以及除 AgiBot 外每个内置本体的仿真模型，
用 `hirobot assets fetch` 下载。机械臂（UR5e、PiPER、WidowX 250S）现在也能在 MuJoCo 里跑。

### 新增

- **录制**（`hirobot.record`，`pip install 'hirobot[record]'`）：`Recorder(robot, root)` 按回合录制（`start(task)` / `stop()` /
  `cancel()`），每个回合写成一个 LeRobot v3.0 数据集（parquet + H.264 视频），不需要导入 `lerobot`。状态、命令和图像对齐到帧网格；
  保存时的质量标记写进 `meta/qc.jsonl`，`append_verdict()` 追加人工判定。回合在子进程里保存，保存时控制循环几乎不受影响。
  示例：`examples/record_g1.py`（MuJoCo G1）。
- **监听器**：`robot.add_listener(on_observation=..., on_command=...)` 报告每次顶层 `get_observation()`，以及每次顶层
  `send_action` / `hold`（一条 `CommandRecord`，被拒绝的也报），不在命令路径上。`hirobot.core.features`（`observation_features`、
  `flatten_observation`、`action_features`、`flatten_action`、`image_features`）把 `Observation` / `Action` 拍平成按 LeRobot
  布局命名的向量。
- **`mink_ik` 层**（`pip install 'hirobot[ik]'`，Python 3.11+）：把基座坐标系里的 `CARTESIAN` / `CARTESIAN_DELTA` 末端目标
  变成一个 `POSITION` 动作，在 MuJoCo 模型（仿真自己的、一个 MJCF 或一个配置名）上用 mink IK 求解。浮动基座保持不动；
  求解失败时重发上一个目标。示例：`examples/mink_ik_g1.py`。
- **MCP 服务器**（`pip install 'hirobot[mcp]'`，服务器需要 Python 3.10+）：`hirobot mcp <config>` 或 `serve_mcp(robot)`
  通过 stdio 或 streamable HTTP 提供机器人的工具（描述、观测、状态、动作、保持、停止、技能、重置），由配置的 `mcp:` 一节设置。
  HTTP 默认只监听 127.0.0.1。示例：`examples/mcp/`；指南：`docs/mcp.md`。
- **通用 ROS 2 本体驱动**（`ros2`）：只靠配置就能驱动一台 ROS 2 机器人。状态组件（`joint_state`、`imu`、`odometry`）和命令组件
  （`joint_trajectory`、`float_array`，或按字段映射填的自定义消息）列出话题；关节按名字匹配。指南：`docs/setup/ros2.md`。
- **相机内参和外参**：`Robot.camera_info(name)` 返回 `CameraInfo`（`CameraIntrinsics`、内参来源、安装位姿、是否有深度）。
  内参依次取相机文件的 `intrinsics:`、驱动（RealSense、Orbbec、ZED 从设备读）、安装位姿 `fovy` 推出的理想针孔，
  并缩放到声明的图像尺寸。
- **扬声器音量**：扬声器可以支持 `volume` / `set_volume(level)`（0-100），由 `supports_volume` 表明。Unitree G1 的扬声器设置
  硬件音量，关闭时恢复；WAV、null 和 sounddevice 扬声器用软件增益。
- **仿真模型**（`pip install 'hirobot[assets]'`）：`hirobot assets list` 和 `hirobot assets fetch NAME | --all` 从
  Hugging Face 上的 `humanoidintelligence/hirobot-assets` 数据集把 MJCF / URDF 模型下载到 `~/.cache/hirobot/assets`。
  `HIROBOT_ASSETS_REPO` 可以换一个目录结构相同的数据集。
- 除 AgiBot G1 和 X1 外，每个内置本体现在都有 `model:`：UR5e、PiPER 和 WidowX 250S（MuJoCo Menagerie），Unitree H1、H1-2 和 H2，
  Franka FR3，以及 Fourier GR1T1 / GR1T2（只有 URDF）。新配置 `ur_ur5e_mujoco`、`agilex_piper_mujoco` 和
  `trossen_wx250s_mujoco` 在 MuJoCo 里跑这几台机械臂（`hirobot sim <config>`）；夹爪在仿真里不动。
  `docs/supported_robots.md` 列出每个模型的来源。
- `all` extra：`pip install 'hirobot[all]'` 装上所有可选功能（约 1 GB）。README 的安装命令改用它；核心安装不变。
- **模型路径**：`Embodiment.model`（一个 `ModelRef`：`kind` 为 mjcf / urdf、`path`、`package_roots`）和
  `hirobot.model_path(config)` 不建机器人就给出本体的模型文件；`hirobot.available_configs(group)` 列出内置配置名。设备文件的
  `model:` 可以写 `urdf:`（带 `package_roots`）代替 `mjcf:`。`hirobot info` 打印模型路径。
- **`hirobot scan` 和 `hirobot init`**：`scan` 只读地查看本机和机器人网络（网卡、Unitree 网段、已装的驱动 SDK、ROS 2、相机、
  音频），打印报告和建议。`init` 先扫描，再为 Unitree 机器人写一份本地配置，并只读地检查它。
- **按机型的健康阈值**：`Joint.temperature_limit` 和 `Embodiment.battery_soc_limit`，都是可选的 `(warn, shutdown)` 两档。
  `safety:` 没写 `max_joint_temperature` / `min_battery_soc` 时，`SafetyGate` 从本体取停机档。
- **Unitree G1 `turn` 技能**：原地转一个角度，用 IMU 偏航角闭环。`walk` 和 `turn` 现在在 `duration_s` 里给出本次运行的预计时长。
  还没在真机 G1 上试过。

### 变更

- **不兼容**：AgiBot X1 改用 `ros2` 驱动；删掉了 `agibot_aimrt` 和 `AgibotX1Robot`。`/joint_states` 按关节名匹配，不再按消息
  顺序；`spin_timeout` 改名为 `connect_timeout_s`。
- **不兼容**：Unitree G1 模型从 `~/.cache/hirobot/unitree_ros/...` 移到 `~/.cache/hirobot/assets/unitree_ros/...`
  （`hirobot assets fetch unitree_g1`）。指向旧路径的本地配置要改。
- 仿真相机按自己的帧率渲染（`Camera.fps`，没有就用 `sim.camera_fps`，默认 30），中间重复上一帧，和真相机一样。相机的
  `stamps[...].seq` 数自己的帧。`camera_fps: null` 和以前一样每次观测都渲染。
- `sim_check` 在建机器人时就拒绝 `model:` 只有 `urdf` 的本体。
- `mink_ik` 层的 `model:` 除了 MJCF 也可以写一个配置（`.yaml`）。
- H1 设置指南不再要求手动改 MJCF：数据集里带了改好腰关节名的 `h1_hirobot.xml`。

### 修复

- MuJoCo 和 toy 仿真器按 IMU 的读法填 `base_linear_acceleration`（基座坐标系里的比力，含重力）；以前没有填。
- Unitree G1 超过 3 秒的手势（比如 `high_wave`）在机器人做动作时不再报 "refused (RPC code 3104)"。
- `unitree_g1_dex3` 改用带两只 Dex3-1 手的 G1 模型。以前用的是不带手的 29 自由度模型，3D 视图里没有手，`make_robot(..., sim=True)` 也因为 43 个关节对不上而失败。

## [0.0.6] - 2026-11-15

支持 Trossen WidowX 250S，带它的夹爪和 RealSense D435i 相机。项目副标题缩短。

### 新增

- **Trossen WidowX 250S 机械臂**（新驱动 `trossen_dynamixel`）：用 Robotis 的 `dynamixel_sdk` 通过 U2D2 直接和机械臂的
  Dynamixel 舵机通信（Protocol 2.0，1 Mbit/s），不需要 ROS，也不需要 Interbotix 软件栈。读取关节位置和速度、夹爪开合、电机温度、
  总线电压，以及每个舵机的力矩和错误状态。用 `ControlMode.POSITION` 控制六个关节，用 `Action.gripper["ee"]` 控制夹爪
  （0 闭合，1 张开）。`connect()` 和读取都不使能力矩、不发目标位置，所以在第一次 `send_action` 之前机械臂一直是软的。
  第一次 `send_action` 在当前位置使能力矩，机械臂不会跳。配置 `body/trossen/wx250s` 和 `robots/trossen_wx250s`（机械臂、夹爪，
  以及腕部和场景两台 RealSense D435i）。已在真机 WidowX 250S 上验证：读数、夹爪标定和控制、单关节 POSITION 运动，以及一台 D435i
  输出彩色和深度。`estop()` 在机械臂运动中保持住还没在真机上试过。
- `docs/setup/trossen_wx250s.md`：WidowX 250S 的设置指南（前置条件、上电与安全、配置和夹爪标定、观测与动作、最小循环、相机、排错）。

### 变更

- 项目副标题改为 "A Unified Interface Layer for Controlling Diverse Robots"（原来是 "... from VLA Models and Agents"），
  README 标题、引用、包描述和 `hirobot --help` 都改了。引用 hiRobot 的请更新标题。
- README 和 `docs/supported_robots.md` 里 WidowX 250S 标为真机验证（✅），并链到它的设置指南。照片墙加了 WidowX 250S 夹爪。
  那里的末端执行器表加了 WidowX 250S 夹爪一行，RealSense D435i 相机那一行加了 `trossen_wx250s`。

## [0.0.5] - 2026-11-14

技能方法改名。关节可以写转轴和挂接的 link，Unitree G1 的关节带上了限位、力矩上限和转轴。

### 新增

- `Joint.axis` 和 `Joint.parent_link`，都可选，本体配置里可以写。`axis` 是关节转轴的单位向量，在该关节带动的 link 的坐标系里
  （同 URDF `<axis>` 和 MJCF `axis`），不是世界坐标系。`parent_link` 是关节挂在哪个 link 上（URDF `<parent>`）。
- Unitree G1 本体（`body/unitree/g1`）的 29 个关节都写上了 `position_limit`、`torque_limit`、`axis` 和 `parent_link`，取自 Unitree
  `unitree_ros` 里的 `g1_29dof_rev_1_0.urdf`。hiRobot 不按这些单关节限位裁剪命令，它们只用来描述机器人。

### 变更

- **不兼容**：技能方法改名。包含全部技能（层技能和机器人控制器自带的）的那个合集现在叫「robot skill」；
  机器人控制器自己运行的技能现在叫「onboard skill」（机载 skill）。层技能和 `RobotSkillSpec` / `RobotSkillResult` /
  `RobotSkillError` 类型名不变。

  | 0.0.4 | 0.0.5 |
  |---|---|
  | `list_skills()` | `list_robot_skills()` |
  | `run_skill(name, args)` | `run_robot_skill(name, args)` |
  | `stop_skill()` | `stop_robot_skill()` |
  | `skill_running` | `robot_skill_running` |
  | `has_robot_skills` | `has_onboard_skills` |
  | `list_robot_skills()` | `list_onboard_skills()` |
  | `run_robot_skill(name, args)` | `run_onboard_skill(name, args)` |
  | `stop_robot_skill()` | `stop_onboard_skill()` |
  | `_run_robot_skill`（驱动 SPI） | `_run_onboard_skill` |

  `CommandLease.run_skill` 改为 `run_robot_skill`，`CommandLease.run_robot_skill` 改为 `run_onboard_skill`。

  **注意：**`list_robot_skills`、`run_robot_skill` 和 `stop_robot_skill` 这三个名字还在，但现在指合集。按 0.0.4 写的代码调用它们
  会连层技能一起拿到，不会报错。覆写了 `list_robot_skills` 或 `_run_robot_skill` 的驱动要改成 `list_onboard_skills` /
  `_run_onboard_skill`，否则它的技能不会再出现。
- `Joint` 现在拒绝下限大于上限的 `position_limit`、不大于 0 的 `torque_limit` 和不是单位向量的 `axis`，带这类值的本体配置会加载失败。
  内置配置都能通过。
- `docs/setup/unitree.md`：G1 机载 skill 要在哪个 FSM 状态下用（手势只在 500、501 或 801）、在一台 G1 上验证过的起身顺序、
  `SetFsmId` 被忽略时也返回 0、机械臂错误码 7400–7404，以及 `videohub_pc4` 启动失败 30 次后头部相机为什么一直不恢复。

## [0.0.4] - 2026-11-13

支持 Franka FR3 和 AgileX PiPER，以及 ZED 和 Orbbec 相机。Franka FR3 改为通过 DROID 机器人服务控制，libfranka 驱动已移除。

### 新增

- **AgileX PiPER 机械臂**（新驱动 `agilex_piper_sdk`）：走 AgileX 的 `piper_sdk`，经 SocketCAN。读关节、法兰位姿和夹爪；
  POSITION 模式的关节运动由机械臂控制器按设定速度规划，夹爪走 `Action.gripper`。`connect()` 和读状态不往总线上发任何帧。
  配置 `body/agilex/piper` 和 `robots/agilex_piper`（机械臂、夹爪和一台 Orbbec 场景相机）。在真机 PiPER 上验证过：读状态、
  上移 10 cm 再回来、夹爪。`estop()` 还没在真机上验证。
- **Orbbec 相机**（新驱动 `orbbec_pyorbbecsdk`）：用 1.x 版 `pyorbbecsdk`，本地 USB，按 USB 端口或序列号选相机；彩色，
  可选对齐到彩色的深度（米）。配置 `camera/orbbec/dabai_dc1`。在 Dabai DC1 上验证过：640x480 和 1280x720，30 fps 带深度。
- **DROID 平台上的 Franka 机械臂**（新驱动 `franka_droid`）：[DROID](https://github.com/droid-dataset/droid) 机器人服务
  （zerorpc，端口 4242）的客户端，只用上游 DROID 就有的服务方法，所以 hiRobot 这边不需要实时内核和 libfranka，只要
  `pip install zerorpc`。读关节、末端位姿和夹爪；POSITION（`update_joints`）和 CARTESIAN（`update_pose`）控制，夹爪走
  `Action.gripper`。配置 `body/franka/fr3_droid` 和 `robots/franka_fr3_droid`（机械臂加三台 ZED 相机）。在带 Robotiq 2F-85
  的真机 FR3 上验证过：读状态、CARTESIAN 末端上移 10 cm 再回来、夹爪。POSITION、`reset(home_q)` 和 `estop` 还没在真机上验证。
- **Stereolabs ZED 相机**（新驱动 `stereolabs_zed`）：走 pyzed，本地 USB，按序列号选相机；左目彩色，可选对齐到它的深度（米）。
  配置 `camera/stereolabs/zed2i` 和 `camera/stereolabs/zed_mini`。在两台 ZED 2i 加一台 ZED Mini 同时运行时验证过
  （HD720、30 fps、带深度）。
- **技能合成一张表**：每个机器人都有 `Robot.list_skills()`、`run_skill(name, args)`、`stop_skill()` 和 `skill_running`，
  机器人技能和层技能一起列、一起调，调用方不用区分。层技能和机器人技能同名时层技能优先；组装里技能名带部件路径。
  `CommandLease.run_skill` 也有。原来按类别分的八个方法保留，给驱动和层用。见 [技能](docs/api.zh-CN.md#技能)。
- `docs/setup/agilex_piper.md`：PiPER 和它的 Orbbec 相机的设置指南。`docs/setup/franka.md` 只讲 DROID 机器人服务。
- `hirobot.geometry.transforms`：`euler_xyz_to_quat` 和 `quat_to_euler_xyz`（外旋 `xyz` 欧拉角，即 scipy 的 `"xyz"`）。

### 变更

- Franka FR3、AgileX PiPER 及其夹爪、Orbbec Dabai DC1、ZED 2i / ZED Mini 在 README 和 `docs/supported_robots.md`
  里标为已验证（✅），照片墙上加了它们的照片。
- `docs/api.zh-CN.md` 调整了小节顺序：新的第一节「Robot 一览」按用途列出 `Robot` 的全部成员；接着是快速示例、`make_robot`、
  `Robot` 和数据类型，给开发者的小节（驱动 SPI、扩展点）放到最后。`Robot` 表里补上了 `cameras` / `microphones` / `speakers`、
  `accepts_parts`、`claim` 和 `command_events`。
- README 顶部加了文档索引，和语言切换在同一行。

### 移除

- **不兼容**：`franka_libfranka` 驱动（`FrankaRobot`，基于 `pylibfranka`）和 `franka_fr3` / `body/franka/fr3`
  配置。它从没在真机上跑过。Franka FR3 通过 DROID 机器人服务控制（`franka_droid`、`franka_fr3_droid`）。
  `franka_ur5e_dual` 的左臂改为 `body/franka/fr3_droid`，名字（`left/joint1`、`left/ee`）不变。

## [0.0.3] - 2026-11-12

支持 UR 机械臂，新增两个驱动：Robotiq 夹爪和 Intel RealSense 相机。没有不兼容的改动。

### 新增

- **UR 机械臂上真机。** `ur_rtde` 驱动在真机 UR5（CB3）上验证过，单臂和双臂组装 `ur5e_dual` 都跑过：读关节和 TCP 位姿，
  CARTESIAN 模式（`servoL`）控制，`control_hz: 125`。`reset` / `estop` 和 POSITION / PD / VELOCITY 模式还没在真机上验证。
- `body/ur/ur5e` 加了 `flange` 挂载点（`wrist_3_link`），给末端执行器用。
- **Robotiq 2F 夹爪**（新驱动 `robotiq_urcap`）：通过 UR 控制箱上 Robotiq URCap 的 socket（端口 63352）通信，不需要额外接线和
  Python 包。`opening` 接口（0 合、1 开）。`activate` 默认关，因为激活时夹爪会完整开合一次。配置
  `end_effector/robotiq/2f85_urcap` 和 `robots/ur_ur5e_robotiq`。在真机 2F-85 上验证过。
- **Intel RealSense 相机**（新驱动 `intel_realsense`）：用 pyrealsense2，本机 USB 连接，输出彩色图和对齐到彩色的深度图。
  `depth_width` / `depth_height` 可以和彩色分辨率分开设（L515 接 USB 2 时深度只有 320×240）。配置
  `camera/intel/d435i_realsense` 和 `camera/intel/l515_realsense`。在 D435i（pyrealsense2 2.59.1）和 L515（2.54.2；更新的 SDK
  列不出 L515）上验证过，两台同时开各 30 fps。
- `RobotStatus.command`（`CommandProgress`：`mode`、`done`、`goal`、`clip_time`、`clip_duration`）：高层命令（BASE_POSE、
  MOTION_CLIP）的进度，由层往上报。组装里只有一个部件报时放在顶层，否则放在 `extra["<part>/command"]`。hiRobot 自带的驱动填 `None`。
- `docs/setup/ur.md`：加了真机验证状态、双臂配置、RealSense 相机、Robotiq 夹爪和 L515。
- `docs/api.md`：加了 `RobotStatus` 一节，`get_status` 列进 `Robot` 的方法表，RealSense 和 Robotiq 列进驱动表。

### 变更

- 层技能的四个方法（`list_layer_skills`、`run_layer_skill`、`stop_layer_skill`、`layer_skill_running`）移到 `Robot` 基类，
  没有层的机器人也能调，返回默认值。
- README 和 `docs/supported_robots.md` 里 UR5e、Robotiq 2F-85、RealSense L515 标为已验证（✅）；那里的相机表把
  "D435i / D405" 和 "L515" 分成两行。
- UR5e 的 MuJoCo 测试兼容新旧两版 MuJoCo Menagerie 模型（关节名和底座朝向不同）。

### 弃用

- 旧的单机配置格式（`embodiment:` + `body:`）还能加载，会发 `DeprecationWarning`；计划下一版删掉。

## [0.0.2] - 2026-11-11

嵌套组装树，重新安排了层次。

### 新增

- **组装树。** 机器人配置是一棵 `assembly:` 树：每个节点是一份设备文件或一份完整的单机配置，`make_robot` 把整棵树建成一个
  `RobotAssembly`。内置配置都改用这种格式；新增配置 `franka_ur5e_dual` 和 `ur5e_dual`。
- `RobotAssembly` 可以带子部件：几台完整的机器人当成一个 `Robot` 驱动，处于同一个坐标系。`robot.part("left")` 取一个部件；
  `placement:` 按部件解析；`overrides={"left/body": ...}` 覆盖一个部件的配置。
- 租约可以只持有某几个部件（`claim(..., parts=[...])`）；层可以只套在一个部件上（`layers: [{part: left, ...}]`）。
- 整棵树放进一个共享的 MuJoCo 世界（`sim:`）；安全门的仿真检查按树建（`safety.sim_check`）；
  `hirobot check --sim [--against-real]`。
- `toy` 本体可以当移动底盘（`mobile_base: true`）。
- **命令仲裁器**，在最外层的机器人上：`robot.claim(name, priority)` 返回租约；`TAKEOVER` > `LAYER_SKILL` > `CALLER`，
  高优先级抢占；租约可以带更严的 `envelope`；claim、抢占和拒绝记进审计（`robot.command_events()`）。
- **命令看门狗**：速度命令超过 `command_timeout_s` 没刷新就停下。
- `Layer` 基类和层技能（`run_layer_skill`，运行时以 `LAYER_SKILL` 持有租约）；文档加了"编写层"。
- 安全门：步长和跟踪误差上限、电量和温度检查、逐关节限位、逐夹爪范围、可选的 MuJoCo 推演检查。
- `hirobot view`：在 MuJoCo 里只读地显示真机的实测姿态。

### 变更

- 栈从下往上：驱动 → 一个 `RobotAssembly` → 硬件 `SafetyGate` → 层 → 命令仲裁器。
- `estop()` 先直接打到最底层驱动，再逐层清理；层只能看到 `inner` 的公开接口。
- **不兼容：** 驱动和层的钩子（SPI）改成 `_` 开头。
- **不兼容：** `src/hirobot` 下的模块分到 `core/`、`devices/`、`geometry/`、`loading/`、`assembly/`、`control/`、`sim/`。
  `from hirobot import ...` 不变；深路径 import 变了（如 `hirobot.kinematics` → `hirobot.geometry.kinematics`）。
- **不兼容：** `Action.members` 改名 `Action.parts`。
- README：加了硬件照片墙；支持的机器人列表移到 `docs/supported_robots.md`；快速开始移到架构前面；重画了架构图。
  `docs/api.md` 分成应用 API 和 SPI 两部分。

### 弃用

- 旧的单机配置格式（`embodiment:` + `body:`）经 `hirobot.loading.legacy` 还能加载，会发 `DeprecationWarning`。

### 移除

- **不兼容：** `RobotGroup` 和 `group:` 配置；改用带子部件的 `RobotAssembly`。
- **不兼容：** sim twin（`TwinRobot`、mirror / shadow、`sim_overrides`）；看真机改用 `hirobot view`。

## [0.0.1] - 2026-11-09

首次对外发布：人形机器人和机械臂、仿真和真机共用一个 `Robot` 接口。控制代码、VLA 和 agent 对着 `Observation` / `Action`
写一次，就能在任何有驱动的机器人上运行。

### 新增

- **Robot 接口约定**：`connect` / `reset` / `get_observation` / `send_action` / `set_gains` / `disconnect`，加上 `get_status`
  （电量、温度、关节故障）、可以从任意线程打断正在运行的 `reset` 或 `connect` 的 `estop()`，以及列出驱动接受什么的
  `action_modes` / `motion_spaces`。`Observation.stamps` 给每个来源（本体、手、相机）单独的时间戳和序号。
- **安全**：每个动作到达驱动之前都经过 `SafetyGate`（形状、有限值、关节和夹爪范围）；被拒绝时抛出 `SafetyError`。
- **配置**：机器人用 YAML 描述（按名字的关节、浮动基座、末端执行器、相机、控制频率），每个部件一个文件，用 `defaults:` 组合。
  `make_robot("unitree_g1")` 建出整个栈。命令行有 `hirobot info`、`hirobot configs` 和 `hirobot sim`。
- **末端执行器**：灵巧手和夹爪共用一个驱动接口约定。手是 `joint_target` 里的关节；夹爪是 [0, 1] 的开合度
  （`Observation.gripper` / `Action.gripper`，0 合、1 开），任何控制模式下都能用。
- **仿真**：MuJoCo 机器人，名字、关节顺序和相机都和真机一致，可以单独用，也可以当真机的 `mirror` 孪生，或者当 `shadow`
  从真机当前姿态预演动作。测试用不依赖任何包的 `toy` 驱动。
- **多台机器人当一台**：`RobotGroup` 把几台完整的机器人（可以是不同厂商）和场景相机组合成一个 `Robot`，处于同一个世界坐标系，
  带成员之间的距离检查。
- **扩展点**：从自己的包通过 `hirobot.drivers` entry point 注册本体驱动、末端执行器、相机、音频设备和 `layers:`（如全身控制器）。
- **机器人技能**：厂商自带的动作（G1 行走、手臂手势）按名字启动，每个带说明和参数的 JSON Schema。
- 真机验证过：Unitree G1 和 H1 本体；Unitree Dex3-1 手（G1）；Inspire RH56DFX 手（H1）；AgiBot G1 本体、两个 Omnipicker 夹爪
  和底盘，以及它的头部（RealSense D457）和腕部（RealSense D405）相机；Unitree G1 和 H1 上的 RealSense D435i 头部相机。
  Fourier GRx、AgiBot X1、Franka FR3 和 UR5e 的驱动已包含，还没在真机上验证。

[0.0.21]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.20...v0.0.21
[0.0.20]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.19...v0.0.20
[0.0.19]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.18...v0.0.19
[0.0.18]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.17...v0.0.18
[0.0.17]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.16...v0.0.17
[0.0.16]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.15...v0.0.16
[0.0.15]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.14...v0.0.15
[0.0.14]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.13...v0.0.14
[0.0.13]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.12...v0.0.13
[0.0.12]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.11...v0.0.12
[0.0.11]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.10...v0.0.11
[0.0.10]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.9...v0.0.10
[0.0.9]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.8...v0.0.9
[0.0.8]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.7...v0.0.8
[0.0.7]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.6...v0.0.7
[0.0.6]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.5...v0.0.6
[0.0.5]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.4...v0.0.5
[0.0.4]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.3...v0.0.4
[0.0.3]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.2...v0.0.3
[0.0.2]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.1...v0.0.2
[0.0.1]: https://github.com/humanoidintelligence/hiRobot/releases/tag/v0.0.1
