# RoboParty RPO 配置指南

[English](./roboparty_rpo.md) | 简体中文

RPO（Roboto Origin，[RoboParty](https://github.com/Roboparty)）是一台 23 关节的人形
机器人，身高约 1.2 m：每条腿 6 个关节，一个腰部偏航关节，每条手臂 5 个关节。hiRobot
在 MuJoCo 里运行它，没有真机驱动。

## 现状

- **仿真：** `roboparty_rpo_mujoco`，用 RoboParty 的模型
  （[Roboparty/rpo_description](https://github.com/Roboparty/rpo_description)，
  CERN-OHL-W-2.0，commit `9634c8b`，即 RoboParty 训练代码锁定的版本）。用 RoboParty
  自己的走路策略通过 hiRobot 驱动检查过。每个指令
  跑 5 s：站立时倾斜最多 1.5°；指令 0.5 m/s 时前进 0.48 m/s；指令 ±0.5 rad/s 时转向
  +0.44 / −0.47 rad/s，倾斜最多 7.3°。只用 PD 保持默认姿态时，RPO 约 1.5 s 内向前
  倾倒，在纯 MuJoCo 里也一样。
- **真机：** 没有驱动。RoboParty 用自己的 ROS 2 栈通过 EtherCAT 和 CAN 驱动它
  （[Roboparty/roboto_origin](https://github.com/Roboparty/roboto_origin)）。
  `roboparty_rpo` 在 `toy` 驱动上运行这个模型。

## 1. 准备

`hirobot setup roboparty_rpo_mujoco --check` 列出本页要的东西和这台电脑还缺什么；去掉 `--check` 就装 Python 那部分（[机器人设置](README.zh-CN.md#通用流程)）。

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch roboparty_rpo    # rpo_description 的 MJCF、URDF 和网格，31 MB
```

## 2. 运行

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("roboparty_rpo_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
home = obs.joint_pos.copy()                  # reset() 之后就是默认姿态
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=home))
robot.disconnect()
```

没有平衡控制器每个控制周期发一次指令，RPO 会倒下。从第一步起就要运行一个，比如一个策略。

## 3. 约定

| | |
|---|---|
| 关节 | MJCF 的电机顺序，也是 RoboParty 真机上的电机顺序：`left_thigh_yaw`、`left_thigh_roll`、`left_thigh_pitch`、`left_knee`、`left_ankle_pitch`、`left_ankle_roll`，右腿同样，`torso`（腰部偏航），然后左臂、右臂各 `arm_pitch`、`arm_roll`、`arm_yaw`、`elbow_pitch`、`elbow_yaw` |
| 策略顺序 | RoboParty 的策略用 Isaac Lab 顺序，左右交替（robolab `RPO_JOINT_ORDER`）。策略下标 `i` 是 hiRobot 关节 `usd2urdf[i]`，`usd2urdf = [0, 6, 12, 1, 7, 13, 18, 2, 8, 14, 19, 3, 9, 15, 20, 4, 10, 16, 21, 5, 11, 17, 22]` |
| 髋关节轴 | 髋偏航和髋横滚轴在矢状面内倾斜 30°（轴 `[-0.5, 0, -0.866]` 和 `[0.866, 0, -0.5]`） |
| 踝关节 | 模型里是串联的俯仰、横滚关节；真机上是两个电机驱动的连杆，由 RoboParty 的部署代码换算 |
| 控制 | 50 Hz，物理步长 0.005 s（RoboParty 训练时每个策略步 4 个物理步） |
| 增益 | RoboParty 走路策略的：髋 kp 100、kd 3.3；膝和腰 kp 150、kd 5；踝 kp 40、kd 2；肩 kp 40、kd 2；肘俯仰 kp 30、kd 1.5；肘偏航 kp 20、kd 1 |
| 默认姿态 | 髋俯仰 −0.1、膝 0.3、踝俯仰 −0.2、臂俯仰 0.18、臂横滚 ±0.06、肘俯仰 0.78 rad，其余 0 |
| 力矩上限 | 髋、膝和腰 120，踝 54，手臂 27 N·m |

模型是 `rpo_hirobot.xml`：rpo_description 的 `rpo.xml`，去掉没用到的高度场和执行器
传感器，每个电机的控制范围改写成力范围。机器人、地面、电枢惯量、关节摩擦和求解器参数
都不变；数据集的 `roboparty/SOURCE.md` 列出了每一处改动。

`sim.ramp_seconds` 是 0.02 s，只有一个控制周期，因为增益爬升太久时，控制器接手前
RPO 就会开始倒。

## 4. 运行 RoboParty 的走路策略

RoboParty 在
[Roboparty/roboparty_inference](https://github.com/Roboparty/roboparty_inference)
里发布了训练好的策略（`robots/rpo/models/policy.onnx`，GPL-3.0）；数据集不包含它们。
要通过 hiRobot 运行，从 `Observation` 构造它的观测，并按下面的方式发送动作。

- 一帧 78 个值，按策略顺序：基座角速度（`base_angular_velocity`）、基座系下的重力
  （由 `base_orientation` 算出）、指令 `[vx, vy, wz]`、关节角减默认姿态、关节速度、
  上一步的原始动作。
- 策略读最近 10 帧，最旧的在前，一整帧接一整帧（780 个值）。第一步时每一帧都是当前帧。
- 动作：`default + 0.25 a`（rad）作为 POSITION 目标，再通过 `usd2urdf` 映射回
  hiRobot 的顺序。
