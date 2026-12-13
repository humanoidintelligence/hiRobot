# RoboParty RP1 配置指南

[English](./roboparty_rp1.md) | 简体中文

RP1（[RoboParty](https://github.com/Roboparty)）是一台人形机器人，身高约 1.4 m。
hiRobot 在 MuJoCo 里运行它的 28 关节版本：每条腿 6 个关节，腰部横滚和偏航两个关节，
每条手臂 7 个关节。没有真机驱动。

## 现状

- **仿真：** `roboparty_rp1_mujoco`，用 RoboParty 的模型
  （[Roboparty/rp1_description](https://github.com/Roboparty/rp1_description)，
  commit `93cf6cd`）。用 RoboParty 自己的走路策略通过 hiRobot 驱动检查过。
  每个指令跑 5 s：站立时倾斜最多 0.7°；指令
  0.5 m/s 时前进 0.43 m/s；指令 ±0.5 rad/s 时转向 +0.50 / −0.50 rad/s，倾斜最多
  4.8°。只用 PD 保持默认姿态时，RP1 约 1.5 s 内向前倾倒，在纯 MuJoCo 里也一样。
- **真机：** 没有驱动。`roboparty_rp1` 在 `toy` 驱动上运行这个模型。

## 1. 准备：手动放好模型

`hirobot setup roboparty_rp1_mujoco --check` 列出本页要的东西和这台电脑还缺什么；去掉 `--check` 就装 Python 那部分（[机器人设置](README.zh-CN.md#通用流程)）。

模型不在 hirobot-assets 数据集里，`hirobot assets fetch` 不会下载它。rp1_description
没有 LICENSE 文件，GitHub 也没有识别出许可证。包含它的 RoboParty `roboparty_description`
在 `debian/copyright` 里写的是 GPL-3.0。RoboParty 自己的说明（`roboto_origin/LICENSES.md`）
是：无法确认许可证的文件不要再分发。使用或分享模型前请自己确认条款。把它放到配置读取的位置：

```bash
pip install 'hirobot[sim]'
git clone https://github.com/Roboparty/rp1_description \
    ~/.cache/hirobot/assets/roboparty/rp1_description
git -C ~/.cache/hirobot/assets/roboparty/rp1_description checkout 93cf6cd
```

克隆约 165 MB。配置读取 `mjcf/rp1_flat.xml`，即 RoboParty 的 28 关节 `robot.xml`
加上地面和灯光，没有改动。

## 2. 运行

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("roboparty_rp1_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
home = obs.joint_pos.copy()                  # reset() 之后就是默认姿态
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=home))
robot.disconnect()
```

没有平衡控制器每个控制周期发一次指令，RP1 会倒下。从第一步起就要运行一个，比如一个策略。

## 3. 约定

| | |
|---|---|
| 关节 | MJCF 的电机顺序，也是 RoboParty 策略的顺序：左腿、右腿各 `hip_pitch`、`hip_roll`、`hip_yaw`、`knee`、`ankle_pitch`、`ankle_roll`，`waist_roll`、`waist_yaw`，然后左臂、右臂各 `shoulder_pitch`、`shoulder_roll`、`shoulder_yaw`、`elbow`、`wrist_roll`、`wrist_yaw`、`wrist_pitch`（名字都带 `left_` / `right_` 前缀） |
| 符号 | 好几个轴沿 −y 或 −z，所以左右的限位是镜像的：左膝向负方向弯（限位 [−2.83, 0.06]），右膝向正方向 |
| 踝关节 | 模型里是串联的俯仰、横滚关节；真机上是两个电机驱动的连杆 |
| 控制 | 50 Hz，物理步长 0.005 s（RoboParty 训练时每个策略步 4 个物理步） |
| 增益 | RoboParty 走路策略的：髋俯仰、髋横滚、膝和腰 kp 120、kd 7.5；髋偏航和肩俯仰 kp 35、kd 2.5；踝 kp 25、kd 1.5；手臂其余关节 kp 12.5、kd 0.75 |
| 默认姿态 | 髋俯仰 ∓0.1、膝 ∓0.3、踝俯仰 −0.2、肩俯仰 ±0.2、肩横滚 ±0.2、肘 ∓1.2 rad（左 / 右），其余 0 |
| 力矩上限 | 髋俯仰、髋横滚、膝和腰 140；髋偏航和肩俯仰 55；踝 64；手臂其余关节 32 N·m |

`sim.ramp_seconds` 是 0.02 s，只有一个控制周期，因为增益爬升太久时，控制器接手前
RP1 就会开始倒。

## 4. 运行 RoboParty 的走路策略

RoboParty 在
[Roboparty/roboparty_inference](https://github.com/Roboparty/roboparty_inference)
里发布了训练好的策略（`robots/rp1/models/policy.onnx`，GPL-3.0）。要通过 hiRobot
运行，从 `Observation` 构造它的观测，并按下面的方式发送动作。

- 一帧 93 个值，按 hiRobot 的关节顺序：基座角速度（`base_angular_velocity`）、基座系下
  的重力（由 `base_orientation` 算出）、指令 `[vx, vy, wz]`、关节角减默认姿态、关节速度、
  上一步的原始动作。
- 策略读最近 3 帧，按项分组：先是 3 个角速度读数（最旧的在前），再是 3 个重力向量，依此类推
  （279 个值）。第一步时每一帧都是当前帧。
- 动作：先把 `a` 裁剪到 ±100，再以 `default + 0.25 a`（rad）作为 POSITION 目标。
