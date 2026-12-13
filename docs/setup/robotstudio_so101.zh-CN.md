# SO-101 / SO-100 配置

[English](./robotstudio_so101.md) | 简体中文

驱动：`feetech_sts`（`src/hirobot/drivers/body/feetech/sts/`）。The Robot Studio 的
[SO-101](https://github.com/TheRobotStudio/SO-ARM100) 和上一代 SO-100 是 5 关节机械臂，
带一个舵机的夹爪，6 个 Feetech STS3215 舵机接在 USB 转接板后面的同一条串口总线上。
驱动用 Feetech 的 [`feetech-servo-sdk`](https://pypi.org/project/feetech-servo-sdk/)
（模块 `scservo_sdk`，协议 0，1 Mbit/s）和舵机通信，lerobot 用的也是这个 SDK。运行时不需要 lerobot。

| 机械臂 | 配置 | 仿真 |
| --- | --- | --- |
| SO-101 | `robotstudio_so101` | `robotstudio_so101_mujoco` |
| SO-100 | `robotstudio_so100` | `robotstudio_so100_mujoco` |

## 硬件状态

还没在真机上运行过。驱动有基于假 `scservo_sdk` 的测试。关节方向和零点偏移是从 MuJoCo 模型得出的
（见[第 3 节](#3-标定和关节角)），没在硬件上核对过，第一台真机上可能要改。

## 1. 准备

`hirobot setup robotstudio_so101 --check` 列出本页要的东西和这台电脑还缺什么；去掉 `--check` 就装 Python 那部分（[机器人设置](README.zh-CN.md#通用流程)）。

```bash
pip install 'hirobot[feetech]'    # feetech-servo-sdk
```

转接板在 Linux 上是 USB 串口设备 `/dev/ttyACM0`（macOS 上是 `/dev/tty.usbmodem...`）。
lerobot 的 `lerobot-find-port` 能找出是哪一个。Linux 上要给用户串口权限
（`sudo usermod -aG dialout $USER`，然后重新登录）。

舵机 ID 和 lerobot 的 `so_follower` 一致：shoulder_pan 1、shoulder_lift 2、elbow_flex 3、
wrist_flex 4、wrist_roll 5、gripper 6。用 `lerobot-setup-motors` 装好的套件已经是这样。

## 2. 上电和安全

- 给机械臂上电（SO-101 套件的 STS3215 用 5 V，12 V 版本用 12 V）。上电后和驱动 `connect()` 之后
  力矩都是关的，机械臂没有力，让它折叠着放好。
- 串口只能被一个进程占用。运行本驱动前先停掉 lerobot（遥操作、录制）。
- 读数据不会让机械臂动：`connect()`、`get_observation()`、`get_status()` 不开力矩，也不发目标。
- **第一次** `send_action` 开力矩。为了不跳，驱动先把每个舵机的当前位置写成目标，再开力矩，
  所以机械臂停在原处。它还把夹爪的 `Torque_Limit` 设为 500（一半，和 lerobot 一样），
  免得夹爪夹紧时烧舵机；这个寄存器在 RAM 里，断电后恢复。第一个目标仍然要接近当前姿态。
- 舵机全速走到目标。每拍只发小步（50 Hz 下每拍几度），或在机器人配置里设 `safety.max_joint_step`。
- `estop()` 把当前位置写成目标，运动中的机械臂停在原处并保持力矩。它不开力矩：没力的机械臂仍然没力。
- 驱动从不写 EEPROM（ID、限位、偏移）。

## 3. 标定和关节角

hiRobot 自己不存标定文件。先用 lerobot 标定一次，它把标定写进舵机的 EEPROM：

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=my_arm
```

（SO-100 用 `so100_follower`。）它按你扶住的姿态（行程中间）设每个舵机的 `Homing_Offset`，
并把每个关节转过的范围存进 `Min_Position_Limit` / `Max_Position_Limit`。`connect()` 读回这些值；
从没标定过的机械臂（所有舵机都是出厂的 0..4095 范围、偏移 0）会被拒绝。

关节角单位是弧度，按 MuJoCo 模型的约定：

- **0 rad 是每个关节标定范围的中点**，也就是 lerobot 读作 0 的姿态。SO-101 的 MJCF
  （TheRobotStudio 的 `so101_new_calib`）零点也在这里，所以 `joint_signs` 全是 +1，没有偏移。
- **SO-100**：Menagerie 的 MJCF 零点在别处（机械臂向后折叠），所以 body 配置加了 `zero_offsets`
  （Pitch −π/2、Elbow +π/2），并把 Rotation 的方向取反。这些值是把 SO-100 模型的运动学和
  SO-101 模型对齐得出的。
- **夹爪**：`Observation.gripper["ee"]` / `Action.gripper["ee"]`，夹爪舵机的
  `Min_Position_Limit`（闭合）是 0，`Max_Position_Limit` 是 1。`gripper_close_tick` /
  `gripper_open_tick` 可以覆盖。

如果你的机械臂上某个关节方向反了或差一个固定偏移，在本地配置里设 `joint_signs` / `zero_offsets`，并反馈给我们。

要检查舵机里的标定是否还和某个 lerobot 标定文件一致，把驱动指向它。EEPROM 和文件不一致时 `connect()` 会拒绝：

```yaml
defaults: [robotstudio_so101]
assembly:
  parts:
    body:
      overrides:
        driver:
          lerobot_calibration: ~/.cache/huggingface/lerobot/calibration/robots/so101_follower/my_arm.json
```

## 4. 观测和动作

| 字段 | 内容 |
| --- | --- |
| `joint_pos` | 5 个关节（rad），shoulder_pan ... wrist_roll |
| `joint_vel` | 5 个关节（rad/s），来自 `Present_Velocity` |
| `gripper["ee"]` | 开度，[0, 1] |
| `get_status()` | `joint_temperature`（°C）、`joint_faults`（非零的 `Status` 位）、`extra.voltage_v`、`extra.enabled`（每个关节的力矩状态）、`extra.calibration`（舵机里存的标定） |

命令：`ControlMode.POSITION`，带 `joint_target`（5 个值）、`gripper`（`{"ee": 开度}`）或两者都带。
每次观测一次同步读，每个命令一次同步写。

## 5. 运行

本地配置（串口不要写进共享配置）：

```yaml
# my_so101.yaml
defaults: [robots/robotstudio_so101]
assembly:
  parts:
    body: {overrides: {driver: {type: feetech_sts, port: /dev/ttyACM0}}}
```

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("my_so101.yaml")
robot.connect()
obs = robot.get_observation()
print(obs.joint_pos, obs.gripper)
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=obs.joint_pos,
                         gripper={"ee": obs.gripper["ee"]}))
robot.disconnect()
```

第一次 `send_action` 开力矩。只在机械臂能自由保持姿态时运行。

没有真机时，在 MuJoCo 里试（MuJoCo Menagerie 的模型；夹爪在仿真里不动）：

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch menagerie_robotstudio_so101     # SO-100 用 menagerie_trs_so_arm100
hirobot sim robotstudio_so101_mujoco
```

## 排查

- **`could not open /dev/ttyACM0`**：设备名不对、没有权限（`dialout`），或别的进程（lerobot）占着串口。用 `fuser /dev/ttyACM0` 查。
- **`no answer from servo(s) [...]`**：没上电、舵机线松了，或 ID 不是 1-6（运行 `lerobot-setup-motors`）。
- **`not calibrated`**：先运行一次 `lerobot-calibrate`（第 3 节）。
- **某个关节方向反了或有偏移**：设 `joint_signs` / `zero_offsets`（第 3 节）。
