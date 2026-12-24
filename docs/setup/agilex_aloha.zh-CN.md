# AgileX ALOHA 设置指南

[English](./agilex_aloha.md) | 简体中文

驱动：双 6 自由度松灵（AgileX）PiPER 机械臂加平行夹爪走 `agilex_pyagxarm`
（`src/hirobot/drivers/body/agilex/pyagxarm/`），松灵 Tracer 差速移动底盘走
`agilex_tracer_can`（`src/hirobot/drivers/body/agilex/tracer_can/`），3 台 Orbbec
Dabai DC1 RGB-D 相机（`front`、`left/wrist`、`right/wrist`）走 `orbbec_pyorbbecsdk`。
机械臂驱动封装了松灵新一代官方 SDK
[`pyAgxArm`](https://github.com/agilexrobotics/pyAgxArm)，同时支持 `piper_h`、`piper_l`、
`piper_x` 和 `nero` 等型号。

## 真机状态

- **双 PiPER 臂 + 双夹爪 + 3 路 Orbbec Dabai DC1 相机（2026-12-23 实测通过）**：
  在一台真实 AgileX ALOHA（Cobot Magic，固件 `S-V1.6-5`）上，使用 `pyAgxArm` 1.0.0
  （`d90e234`）与 `pyorbbecsdk` 1.x（`OrbbecSDK 1.10.16`，`numpy 1.26.4`）验证通过：
  - **只读零发送连接：** 在 `can_left` 与 `can_right` 上同时执行 `connect()`、
    `get_observation()`、`get_status()` 和 `disconnect()`，CAN 发送计数严格不变（TX 增量
    `0 / 0`）。12 个关节角、电机速度与力矩、双法兰位姿（`left/ee`、`right/ee`）、双夹爪开度、
    温度（34–53 °C）、母线电压（23.0 V）与使能状态全部正常读回。
  - **双臂低速 POSITION 运动与夹爪（`speed_percent=15`）：** 左臂单动抬升（Z 轴 +92.3 mm，
    总位移 93.1 mm，MuJoCo 预演预测 93.3 mm）、右臂单动抬升（Z 轴 +87.7 mm，总位移 88.6 mm，
    预演 88.3 mm）以及双臂同步抬升与回位（抬升到位最大误差 0.15°–0.19°）；双夹爪独立及同步开合
    （`0.5`、`0.9`、`0.05`）均正常。
  - **运动中动态换目标与 `estop()`：** 运动未结束时替换目标可平滑收敛（误差 0.071°，状态
    `NORMAL`，`err_code=0`）。运动中途调用 `robot.estop()` 后双臂立即原地停稳（1.0 s 保持漂移仅
    0.062°），保持上电锁止（`enabled=[True]*6`，无阻尼下坠），随后以 `RobotFaultError` 拒绝新命令，
    调用 `robot.reset()` 后正常恢复运动。`_estop()` 在整帧或分帧关节反馈缺失、任一 CAN 分帧过期或
    非有限数值等异常场景下拒绝下发 `move_j` 并抛出 `RuntimeError`（同时保持故障态）的保护逻辑已通过
    假 SDK 单元测试验证。
  - **双臂 + 3 路 Orbbec Dabai DC1 并发：** 通过 `make_robot` 同时连接双臂与 3 台 Dabai DC1
    （按 USB `uid` 绑定，640×480 彩色 + 硬件对齐深度），连续运行 30 s，三路帧率稳定在
    **29.90 / 29.96 / 29.90 fps**，CAN TX 增量为 0、无设备抢占。
- **AgileX Tracer 移动底盘（`agilex_tracer_can`，2026-12-23 实测通过）**：
  在同一台真实 AgileX ALOHA（Tracer 2.0，SocketCAN `can0` @ 500 kbit/s，`python-can 4.7.0`，
  松灵 CAN 协议 V2）上验证通过：
  - **只读零发送连接：** `read_only=True` 下执行 `connect()`、`get_observation()`、
    `get_status()`、`hold()` 与 `disconnect()`，CAN 发送计数严格不变（TX 增量 `0`），
    `send_action` 按预期抛出 `RuntimeError`；完整解码 `0x211`/`0x221`/`0x251`/`0x252`/
    `0x261`/`0x262`/`0x311`/`0x361`（电池 25.69 V / 10% SOC / 25.9 °C / 99% SOH、
    驱动温度 32–33 °C、轮速与轮式里程计），且 `robots/agilex_aloha` 整机装配体在 `can0` 上
    正常连接。
  - **速度控制、差速约束与里程计：** 下发前正确拦截非零 `vy` 与超限线/角速度；后退
    （`-0.08 m/s`，稳态 `-0.0799 m/s`，`dx=-0.0927 m`，`0x311` `-92/-94 mm`）、前进
    （`+0.08 m/s`，稳态 `+0.0802 m/s`，`dx=+0.0682 m`，`0x311` `+68/+69 mm`）与原地
    逆/顺时针转向（`±0.25 rad/s`，`dyaw=+15.36° / -15.36°`，`0x311` `±70 mm`）跟踪准确、
    四元数 `[0, 0, sin(yaw/2), cos(yaw/2)]` 与航向一致，并实测确认 `0x251`/`0x261` 为右轮、
    `0x252`/`0x262` 为左轮。
  - **看门狗与运动中 `estop()`：** 以 `-0.08 m/s` 行进时停止发帧，`CommandWatchdog`
    （`command_timeout_s=0.30`）自动发零速在约 `0.30 s` 内停稳（`0.0000 m/s`）；运动中调用
    `robot.estop()` 立即刹停（0.50 s 保持漂移仅 `0.34 mm`），随后以 `RobotFaultError` 拦截
    新指令，调用 `robot.reset()` 后正常恢复运动。
- **整机三路 CAN 联合实测（`robots/agilex_aloha`，2026-12-24 实测通过）**：
  同时接入 `can0`（Tracer）、`can_left`/`can_right`（双 PiPER 臂）与 3 台 Orbbec Dabai DC1：
  - **三路零发送只读并发与 `SafetyGate`：** `can0`/`can_left`/`can_right` 发送计数增量严格
    为 `0 / 0 / 0`；整机合并 `get_status()` 正常上报底盘电池（`100.0% SOC / 26.54 V`）、
    轮驱温度及双臂状态且无键名冲突；`SafetyGate` 在发帧前直接以 `SafetyError` 拦截超限臂目标
    （`left/joint2 = -0.500 rad`）。
  - **底盘 + 双臂 + 双夹爪同步联合运动：** 单条 `Action(parts={"base": ..., "left": ..., "right": ...})`
    同步驱动底盘后退（`-0.08 m/s` 至 `x=-0.0931 m`）与双臂抬升（到位误差 `0.031° / 0.029°`）、
    原地 CCW/CW 转向（`+8.20°` → `+0.04°`）与双夹爪开合（`0.50 / 0.05`）、以及限位回程
    （`x=-0.0291 m`，双臂回位误差 `0.078° / 0.035°`），全程三路总线零故障码。
  - **联合运动中整机 `estop()` 与 `reset()` 恢复：** 底盘（`-0.075 m/s`）与双臂同时运动中途触发
    `robot.estop()`，底盘立刻刹停至 `0.0000 m/s`（1.0 s 漂移 `0.18 mm`），双臂保持上电锁止
    （两侧 `enabled=[True]*6`，无下坠），随后以 `RobotFaultError` 拦截新指令，调用 `robot.reset()`
    后平滑回位（回位误差 `0.143° / 0.031°`，零故障码）。
- **仿真状态（`Sim ⌛`）：** 因目前暂无可再分发开源许可的准确 Tracer/ALOHA 整机底盘 MJCF 资产，
  本配置暂未纳入整机轮式 MuJoCo 仿真；不含底盘的双臂轨迹预演可直接使用内置的 `agilex_piper_dual_mujoco`
  （MuJoCo Menagerie PiPER 模型）。

## 1. 前置条件

`hirobot setup agilex_aloha --check` 列出本机已满足和仍缺失的依赖；去掉 `--check` 会按锁定 commit
自动克隆并安装 `pyAgxArm` 并检查 `python-can`（[机器人设置](README.zh-CN.md#通用流程)）。

```bash
hirobot setup agilex_aloha --check
sudo apt install can-utils       # candump，用来排查 CAN 总线
```

整机使用 3 路 SocketCAN 总线：

- **Tracer 移动底盘（`can0`，500 kbit/s）：** 松灵 CAN 协议 V2（`0x211` 系统状态、`0x221`
  运动状态、`0x251`/`0x252`/`0x261`/`0x262` 执行器、`0x311` 里程计；控制帧 `0x421` 和 `0x111`）。
- **左右 PiPER 机械臂（`can_left`、`can_right`，1 Mbit/s）：** 建议用松灵的 `can_activate.sh`
  或 `can_config.sh` 按 USB 端口固定命名。

检查三路总线状态：

```bash
ip -details -br link show can0 can_left can_right
candump can0 -n 5                # 0x211（系统状态）、0x221（运动状态）
candump can_left -n 5            # 0x2A1..0x2A8（状态）和 0x251..0x256（电机）
```

3 路 Orbbec Dabai DC1 相机的编译与配置见[第 6 节](#6-三路-orbbec-dabai-dc1-相机)（需
`pyorbbecsdk` 1.x + `numpy<2` + `opencv-python<4.12`）。

## 2. 上电与安全

- 物理硬件急停按钮放在触手可及处，清空底盘周围地面与双臂运动包络内的障碍物。
- **隔离遥操作主臂并停掉后台 ROS 节点：** 若 ALOHA 工位接有遥操作主臂，或后台正在运行 ROS 节点
  （如 `piper_start_ms_node`、`tracer_base_node`、`astra_camera_node`），在发控制命令或打开相机前
  务必先断开主臂航插并停掉这些进程。
- `agilex_pyagxarm` 与 `agilex_tracer_can` 在 `connect()` 和 `get_observation()` 阶段都
  **绝不发送任何 CAN 帧**，发命令前可放心先只读核对关节顺序、左右映射、电池电压与温度。
- **机械臂：** 首次下发命令时驱动会自动使能未使能的电机（`enable(255)`），`connect()` 不会使能。
  首次运动建议限制低速（`speed_percent: 15`–`20`），并先在 MuJoCo 中预演：使用
  `agilex_piper_dual_mujoco` 预演双臂时，应分别对左右子视图调用
  `sim_view(sim.parts["left"]).set_state(q_left, dq_left)` 与
  `sim_view(sim.parts["right"]).set_state(q_right, dq_right)`（`examples/rehearse_in_sim.py`
  直接对顶层单本体调用 `sim_view()`，不适用于双臂多部件装配体；单臂预演可使用
  `agilex_piper_mujoco`）。`robots/agilex_aloha`（以及 `examples/agilex_aloha_real.yaml`）默认开启 `SafetyGate`
  的 `joint_limit: embodiment`（`clamp: false`）与 `gripper_range: [0, 1]`：`get_observation()`
  保留真实实测关节反馈，超出 `SafetyGate` 机械容差 `RANGE_TOLERANCE`（`0.05 rad` ≈ `2.86°`）的
  运动目标会被直接以 `SafetyError` 拒绝。`estop()` 仅在全部关节 CAN 分帧（`joint_12`、`joint_34`、
  `joint_56`，7 轴 Nero 含 `joint_7`）均齐全且新鲜（默认 `feedback_stale_s: 0.5` s）时才向实测关节角
  下发 `move_j`，让双臂保持上电原地停稳、避免阻尼下坠；若任一分帧缺失、过期、前后读取不一致或出现
  非有限值，`_estop()` 会拒绝发送 `move_j` 并抛出 `RuntimeError`（同时保持故障态拦截后续指令；若未来
  新版 `pyAgxArm` 不再提供 `_parser`，驱动会打印告警并降级使用聚合 `get_joint_angles().timestamp`）。
- **Tracer 底盘：** `agilex_tracer_can` 仅在收到第一条 `BASE_VELOCITY` 命令时切换 CAN 控制模式
  （`0x421`），拒绝非零横向速度（`vy`），校核 `max_linear_vel` / `max_angular_vel`，并内置
  `CommandWatchdog`（默认 `command_timeout_s: 0.3` s），超期自动发送零速停车帧。首次真机底盘运动测试前
  请务必先架空底盘驱动轮。

## 3. 配置

`robots/agilex_aloha` 是一个以 Tracer 底盘（`body/agilex/tracer`）为节点坐标系的浮动装配体：

- `base`：`body/agilex/tracer`（0 关节，`floating_base: true`，`BASE_VELOCITY` + 里程计）
- `left`：`body/agilex/piper_pyagxarm` + 左腕 Dabai DC1，挂载于 `base.left_arm_mount`
- `right`：`body/agilex/piper_pyagxarm` + 右腕 Dabai DC1，挂载于 `base.right_arm_mount`
- `front`：机架前置 Dabai DC1，挂载于 `base.front_camera_mount`

所有本体默认使用 `toy` 驱动，不连硬件也能离线运行。复制
[`examples/agilex_aloha_real.yaml`](../../examples/agilex_aloha_real.yaml)，填入你的 SocketCAN
接口名与 3 路相机 USB `uid`：

```yaml
defaults: [robots/agilex_aloha]

assembly:
  parts:
    base: {overrides: {driver: {type: agilex_tracer_can, can: can0, bitrate: 500000}}}
    left:
      assembly:
        parts:
          body: {overrides: {driver: {type: agilex_pyagxarm, robot: piper, can: can_left, speed_percent: 20}}}
          wrist: {overrides: {driver: {uid: "<left-wrist-usb-uid>"}}}
    right:
      assembly:
        parts:
          body: {overrides: {driver: {type: agilex_pyagxarm, robot: piper, can: can_right, speed_percent: 20}}}
          wrist: {overrides: {driver: {uid: "<right-wrist-usb-uid>"}}}
    front: {overrides: {driver: {uid: "<front-usb-uid>"}}}
```

如果只想单测双臂（不开底盘电源），去掉 `base:` 覆盖项即可（底盘保持在离线 `toy` 驱动）。

`body/agilex/tracer.yaml` 内置了实测标称的 AgileX ALOHA（Cobot Magic）
机架几何：安装平台高度 `z = 0.72 m`，两臂基座位于 `x = 0.18 m, y = ±0.25 m`（间距 0.50 m）；
前置相机位于两臂连线后方 0.05 m（`x = 0.13 m`）、高出平台 0.50 m（`z = 1.22 m`）、向下俯仰 50°；
腕部相机采用标称法兰安装位。如需像素级手眼对齐，请在本地配置中覆盖 `placement:`。

`agilex_pyagxarm` 驱动参数：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `robot` | `"piper"` | `pyAgxArm` 机型（`piper`、`piper_h`、`piper_l`、`piper_x`、`nero`） |
| `firmware_version` | `"default"` | `pyAgxArm` 固件档位（PiPER 为 `default` / `v183` / `v188` / `v189`，内部传给上游 `firmeware_version`） |
| `can` | `"can0"` | CAN 通道名（如 `can_left`、`can_right`） |
| `interface` | `"socketcan"` | `python-can` 接口后端 |
| `bitrate` | `1000000` | CAN 波特率（bit/s） |
| `speed_percent` | `30` | `move_j` 运动速度百分比（1–100） |
| `gripper` | `true` | 初始化并控制同总线上的 `agx_gripper` 夹爪 |
| `gripper_max_m` | `0.07` | `Action.gripper = 1.0` 对应的最大开口宽度（m） |
| `gripper_effort_n` | `1.0` | 夹持力（N，0–5） |
| `feedback_timeout_s` | `2.0` | `connect()` 等待首帧关节反馈的超时时间（s） |
| `feedback_stale_s` | `0.5` | `_estop()` 允许的最大关节反馈滞后时间（s），超时则拒绝发 `move_j` 并抛出 `RuntimeError` |

`agilex_tracer_can` 驱动参数：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `can` | `"can0"` | Tracer 底盘对应的 SocketCAN 接口名 |
| `interface` | `"socketcan"` | `python-can` 接口后端 |
| `bitrate` | `500000` | CAN 波特率（bit/s；Tracer V2 为 500 kbit/s） |
| `max_linear_vel` | `1.5` | 允许的最大线速度 `|vx|`（m/s） |
| `max_angular_vel` | `1.0` | 允许的最大角速度 `|wz|`（rad/s） |
| `command_timeout_s` | `0.3` | 看门狗超时时间（s），超时自动发零速停车帧（`None` 关闭） |
| `feedback_timeout_s` | `2.0` | `connect()` 等待首帧 `0x211` / `0x221` 反馈的超时时间（s） |
| `read_only` | `false` | 只读模式，拒绝任何运动控制指令 |

## 4. 观测与动作

机械臂与底盘的所有反馈均已解码为 SI 国际单位：

| 字段 | 键名 / 维度 | 单位 |
| --- | --- | --- |
| `joint_pos` | 12 维（`left/joint1..6`、`right/joint1..6`） | rad |
| `joint_vel` | 12 维 | rad/s |
| `joint_torque` | 12 维 | N·m |
| `base_position` / `base_orientation` | 3 / 4（`[qx, qy, qz, qw]`），`base_frame="odom"` | m / 单位四元数 |
| `base_linear_velocity` / `base_angular_velocity` | `[vx, 0, 0]` / `[0, 0, wz]` | m/s、rad/s |
| `ee_poses` | `"left/ee"`、`"right/ee"`（各 7 维） | m + `[qx, qy, qz, qw]`（底盘坐标系下） |
| `gripper` | `"left/ee"`、`"right/ee"` | `0.0` 闭合 .. `1.0` 张开（`gripper_max_m`） |
| `images` / `depth` | `"left/wrist"`、`"right/wrist"`、`"front"` | `uint8` RGB `(480, 640, 3)` / `float32` 深度（m） |
| `get_status()` | `battery`、`joint_temperature`、`board_temperature`、`extra` | V、°C、轮速/里程计、臂 `enabled`、`fps`、`ctrl_mode`、`arm_status`、`err_code` |

真机（`robots/agilex_aloha`）上机械臂用 `ControlMode.POSITION`（12 维 `joint_target` 及 `gripper`），
底盘用 `ControlMode.BASE_VELOCITY`（`base_velocity=[vx, 0, wz]`），可分开下发，也可以通过
`Action(parts={"base": ..., "left": ..., "right": ...})` 同步下发。

## 5. 最小只读检查与双臂仿真预演

首次连接建议先执行**纯只读检查**（不发送任何运动指令，完整保留原始实测关节角供核对）：

```python
from hirobot import make_robot

robot = make_robot("examples/agilex_aloha_real.yaml")
robot.connect()
obs = robot.get_observation()
status = robot.get_status()
print("joint_pos (rad):", obs.joint_pos)
print("ee_poses:", {k: v[:3].round(4) for k, v in obs.ee_poses.items()})
print("cameras:", list(obs.images), "fault:", status.fault)
robot.disconnect()
```

确认各关节实测角处于预期范围内后再下发显式的安全运动目标（切勿对超限幅度较大的实测角直接做
`np.clip` 后当成“原地保持”下发，否则会造成意料之外的跳变移动）；超出 `SafetyGate` 容差
`RANGE_TOLERANCE`（`0.05 rad` ≈ `2.86°`）的越界指令会被自动以 `SafetyError` 拒绝。

目前暂未提供整机轮式 MuJoCo 仿真（`body/agilex/tracer` 暂无可再分发的准确底盘 MJCF 资产）。
如需离线在 MuJoCo 中预演双 PiPER 机械臂轨迹，可直接使用内置的 `agilex_piper_dual_mujoco` 配置
（基于 MuJoCo Menagerie `agilex_piper`）；若要从真机实测位姿起步，需分别通过
`sim_view(sim.parts["left"]).set_state(q_left, dq_left)` 与
`sim_view(sim.parts["right"]).set_state(q_right, dq_right)`
初始化左右子视图：

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch menagerie_agilex_piper
hirobot sim agilex_piper_dual_mujoco
```

## 6. 三路 Orbbec Dabai DC1 相机

Dabai DC1 只能用 **1.x** 版 Python 绑定（[`orbbec/pyorbbecsdk`](https://github.com/orbbec/pyorbbecsdk)
的 `main` 分支，OrbbecSDK 1.10.x）枚举，2.x（`pyorbbecsdk2`）列不出它。从源码本地编译到 `install/lib` 并加入
`PYTHONPATH`，运行时需搭配 `numpy<2` 和 `opencv-python<4.12`（细节见
[agilex_piper.zh-CN.md](agilex_piper.zh-CN.md#6-orbbec-相机)）。

Dabai DC1 在 `DeviceList` 里序列号为空，多台同时使用时请务必用 USB `uid` 区分，不要用 `serial`：

```bash
PYTHONPATH=/path/to/pyorbbecsdk/install/lib python -c "
import pyorbbecsdk as ob
devs = ob.Context().query_devices()
for i in range(devs.get_count()):
    print(i, devs.get_device_uid_by_index(i))
"
```

在 640×480 @ 30 fps、默认 `align: hw` 下，3 台相机可同时稳定输出约 30 fps 彩色与对齐深度。启动前请先停掉占用相机的其他程序
（如 ROS `astra_camera_node`）。

## 7. 常见问题

- **`no AgileX Tracer CAN feedback on can0`**：Tracer 底盘未上电、`can0` 未拉起，或波特率不是
  500 kbit/s。检查 `ip -details link show can0` 和 `candump can0`。
- **`no AgileX piper joint feedback on can_left`**：SocketCAN 接口未拉起、波特率不是 1 Mbit/s，或机械臂未上电。
  检查 `ip -details link show can_left` 和 `candump can_left`。
- **停放姿态超出 URDF 关节限位**：PiPER 上电停放时可能出现小幅机械微偏（如 `joint2` 约 `-2°`、
  `joint3` 约 `+1°`），若人工摆放到软限位外侧也可能出现更大偏差。`robots/agilex_aloha` 默认启用
  `safety.joint_limit: embodiment`（`clamp: false`）：`get_observation()` 始终保留真实实测角，
  `SafetyGate` 仅对机械限位 `RANGE_TOLERANCE`（`0.05 rad` ≈ `2.86°`）以内的微偏做容错裁切，
  超出该容差的运动指令会被直接以 `SafetyError` 拒绝。请先按[第 5 节](#5-最小只读检查与双臂仿真预演)
  执行纯只读核对，若存在大幅超限关节应先人工确认机械姿态，而不要盲目裁剪为“原地保持”指令下发。
- **左右臂接反**：发命令前先只读一次，确认 `ee_poses["left/ee"]` 在 `y > 0`、`ee_poses["right/ee"]` 在 `y < 0`。
- **MJPEG 解码报错或相机打不开**：确认使用 `numpy<2` 与 `opencv-python<4.12` 运行 `pyorbbecsdk` 1.x，
  并已停掉后台 `astra_camera_node`。
