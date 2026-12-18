# Sharpa Wave 灵巧手设置指南

[English](./sharpa.md) | 简体中文

驱动：`sharpa_wave_sdk`（`src/hirobot/drivers/end_effector/sharpa/wave_sdk/`）。Sharpa Wave 是一只 22 关节的手（拇指 5 个，
食指、中指、无名指各 4 个，小指 5 个），走以太网，通过 Sharpa 自己的 Wave SDK 驱动。hiRobot 把它当作 `joints` 接口的末端执行器，
所以要装在一个本体上：它所在的机械臂或人形。

| 手 | 末端执行器配置 | 整机配置 |
| --- | --- | --- |
| 左手 | `end_effector/sharpa/wave_left` | `ur_ur5e_sharpa_left`（UR5e 机械臂）、`ur_ur5e_sharpa_left_mujoco`（同一台，MuJoCo 里） |
| 右手 | `end_effector/sharpa/wave_right` | `ur_ur5e_sharpa`（UR5e 机械臂）、`ur_ur5e_sharpa_mujoco`（同一台，MuJoCo 里） |

## 真机状态

**没在真手上跑过。** 驱动是照 Sharpa 公开的代码写的（`sharpa-vision-retargeting-sdk`，以及一个包了 `SharpaWaveManager` 的 ROS 节点），
对着假 SDK 通过了手的契约测试。首次上真机要确认：`start()` 会不会让手动起来，`stop()` 之后手处于什么状态，不调 `start()` 能不能读数（`read_only` 依赖这一点）。每一步都先用最低速度试。

## 1. SDK

SDK 是编译好的 `sharpa` Python 模块，闭源，不在 PyPI。装 Sharpa 的 Wave 应用（<https://github.com/sharpa-robotics/sharpa-wave/releases>
上的 `.deb`），它会把 SDK 装到 `/opt/sharpa-wave-sdk/python`。`sharpa` 不能直接 import 时，驱动会把这个目录加进 `sys.path`；
SDK 在别处就设 `driver.sdk_path`。

`hirobot setup ur_ur5e_sharpa --check` 会列出这台机器上还缺什么。

## 2. 手的网络

用以太网接手，启动 hiRobot 之前先确认 Sharpa Wave 应用能看到它。驱动按 `side` 通过设备发现找对应那只手；同一侧有几只手时，设 `driver.serial`。

## 3. 使用

UR5e（臂走 `ur_rtde`，手走 Wave SDK）：

```python
from hirobot import make_robot

robot = make_robot("ur_ur5e_sharpa", overrides={
    "body": {"driver": {"type": "ur_rtde", "ip": "192.168.1.102"}}})
```

关节 0-5 是臂，关节 6-27 是手指，单位弧度，顺序和 SDK 的 22 维向量一致。超出固件软限位（手配置里的 `position_limit`）的目标会被裁剪，
NaN 会被拒绝。固件还会按相邻的屈伸关节收窄每个 `*_AA` 关节的范围；这一步由 SDK 做，hiRobot 不做。

`ur_ur5e_sharpa_left` 是换成左手的同一台。别的本体，自己写一份机器人配置：

```yaml
assembly:
  name: my-arm-sharpa
  parts:
    body: {from: body/ur/ur5e}
    hand: {from: end_effector/sharpa/wave_left}
  placement:
    hand: {on: body.flange}
```

驱动参数：`serial`、`sdk_path`、`speed_coeff`（0.3）和 `current_coeff`（0.6，Sharpa 示例用的值）、`interpolate`（true）、
`discovery_timeout_s`（5）。`read_only` 只连接：不设控制模式、不启动手、不发任何东西。

急停只会停止后续命令。手没有文档记载的被动模式，所以它会停在最后一个目标。

## 仿真

```bash
hirobot assets fetch menagerie_sharpa_wave
hirobot sim ur_ur5e_sharpa_mujoco         # 右手
hirobot sim ur_ur5e_sharpa_left_mujoco    # 左手
```

`menagerie_sharpa_wave` 是 MuJoCo Menagerie 的 `sharpa_wave`（Apache-2.0，左右手）加 UR5e。每台机器人的模型是一份 MJCF，
`ur5e_sharpa_right_hirobot.xml` 或 `ur5e_sharpa_left_hirobot.xml`：UR5e 的 `attachment_site` 上挂了对应的手（没有建模转接板）。手指是这份模型自己的关节，所以仿真里手的驱动不运行。
手指增益用 Menagerie 的 `kp`，`kd` 由它的阻尼比算出。
