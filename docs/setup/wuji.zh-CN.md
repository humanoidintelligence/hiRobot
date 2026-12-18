# Wuji 灵巧手设置指南

[English](./wuji.md) | 简体中文

驱动：`wuji_sdk`（`src/hirobot/drivers/end_effector/wuji/wuji_sdk/`）。Wuji 灵巧手（一代）有 20 个关节（五根手指，每根 4 个，拇指在前），
走 USB，通过 Wuji 的 `wuji-sdk` 驱动。hiRobot 把它当作 `joints` 接口的末端执行器，所以要装在一个本体上：它所在的机械臂或人形。

| 手 | 末端执行器配置 | 整机配置 |
| --- | --- | --- |
| 左手 | `end_effector/wuji/hand_left` | `ur_ur5e_wuji_left`（UR5e 机械臂）、`ur_ur5e_wuji_left_mujoco`（同一台，MuJoCo 里） |
| 右手 | `end_effector/wuji/hand_right` | `ur_ur5e_wuji`（UR5e 机械臂）、`ur_ur5e_wuji_mujoco`（同一台，MuJoCo 里） |

## 真机状态

**没在真手上跑过。** 驱动是照 SDK 的类型存根（`wuji_sdk/__init__.pyi`，2026.12.7 版）写的，对着假 SDK 通过了手的契约测试。
每一步都先在手里不拿东西的情况下试。

首次上真机要确认：

- 你的手 `handedness_name()` 实际返回什么（SDK 文档写的是 `"Right"`、`"Left"` 或 `"Unknown"`；驱动转成小写后和 `side` 比）；
- `read_joint_state()` 返回的位置顺序和配置里的关节名一致（`finger1..5` × `joint1..4`，SDK 文档写的顺序）；
- 默认电流上限（每个电机 1.5 A）和目标上的 5 Hz 低通合不合你的任务。

## 1. SDK

```bash
pip install 'hirobot[wuji]'
```

装的是 [`wuji-sdk`](https://pypi.org/project/wuji-sdk/)（MIT，2026.12.7 及以上）。它替代了 Wuji 已归档的 `wujihandpy`。

`hirobot setup ur_ur5e_wuji --check` 会列出本机还缺什么。

## 2. 手的 USB

手接自己的电源，USB 线插到这台电脑上。它的 USB 设备号是 `0483:2000`：

```bash
lsusb -d 0483:2000
```

不用 `sudo` 打开它，要加 Wuji `wujihandpy` README 里的 udev 规则：

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="0483", MODE="0666"' | \
  sudo tee /etc/udev/rules.d/95-wujihand.rules && \
  sudo udevadm control --reload-rules && sudo udevadm trigger
```

驱动按 `side` 找手，同一侧只能插一只。同一侧插了两只时，把 `driver.serial` 设成那只手的 USB 序列号
（`lsusb -v -d 0483:2000` 里的 `iSerial`）。这时手报的左右仍要和 `side` 一致。

## 3. 使用

装在 UR5e 上（机械臂走 `ur_rtde`，手走 USB）：

```python
from hirobot import make_robot

robot = make_robot("ur_ur5e_wuji", overrides={
    "body": {"driver": {"type": "ur_rtde", "ip": "192.168.1.102"}}})
```

关节 0-5 是机械臂，6-25 是手指，单位弧度。超出关节 `position_limit`（Wuji MJCF 里的范围）的目标会被裁剪；NaN 会被拒绝。

驱动对手做的事：

- **连接**：读一次关节位置。不给电机上电，也不发目标，所以连接不会让手动。`read_only: true` 时就到此为止。
- **第一条命令**（或 `reset()`）：给每个电机设电流上限，打开 SDK 的实时控制器（目标上带低通滤波），把目标设成实测位置，
  然后才给电机上电。上电时手不会跳。
- **damp、急停、断开**：关掉控制器，给电机断电，手指变软。

手自己做位置闭环，所以 `kp` / `kd` 不下发。状态里 `q` 是实测位置；`dq` 是 0（SDK 不报速度）；`tau` 是 NaN，因为 SDK 报的是电机电流（A），
不是力矩。电流在 `extra["effort_a"]` 里。

`ur_ur5e_wuji_left` 是换成左手的同一台（手的部件叫 `left_hand`）。装在别的本体上，自己写一份整机配置：

```yaml
assembly:
  name: my-arm-wuji
  parts:
    body: {from: body/ur/ur5e}
    hand: {from: end_effector/wuji/hand_left}
  placement:
    hand: {on: body.flange}
```

驱动选项：`serial`、`cutoff_hz`（5，目标上低通的截止频率）、`effort_limit_a`（1.5；`null` 保留手自己的上限）、
`connect_timeout_ms`（3000）、`stale_s`（0.5）、`read_only`。

手掌直接贴在法兰面上：手和法兰之间的转接板没有建模。

## 仿真

```bash
hirobot assets fetch wuji_hand
hirobot sim ur_ur5e_wuji_mujoco          # 右手
hirobot sim ur_ur5e_wuji_left_mujoco     # 左手
```

`wuji_hand` 是 Wuji 的 [`wuji-description`](https://github.com/wuji-technology/wuji-description)（MIT，一代手，左右都有），
加左右手各装一只的 UR5e 模型 `wuji/hirobot/ur5e_wuji_right.xml`、`ur5e_wuji_left.xml`；下载它时会一起下 MuJoCo Menagerie 的 UR5e。
手指是这份模型自己的关节，所以仿真里不跑手的驱动。手指增益取自 Wuji `right.xml`、`left.xml` 里的 position 执行器（两只手相同）。
