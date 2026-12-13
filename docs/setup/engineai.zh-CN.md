# EngineAI PM01 和 T800 配置

[English](./engineai.md) | 简体中文

PM01（`pm01_edu` 模型，24 个关节，约 41 kg）和 T800（25 个关节，约 85 kg）是 EngineAI 的人形机器人。hiRobot 在
MuJoCo 里跑这两台，用的是 EngineAI 自己 SDK 里的模型。真机没有驱动。

## 现状

- **仿真：** `engineai_pm01_mujoco` 和 `engineai_t800_mujoco`，模型来自
  [engineai_robotics_native_sdk](https://github.com/engineai-robotics/engineai_robotics_native_sdk)
  （BSD-3-Clause，commit `6065bb2`）。用 [engineai_rl_lab](https://github.com/engineai-robotics/engineai_rl_lab)
  （commit `c53f7ec`）训练的 AMP 行走策略经 hiRobot 驱动检查过。每条指令跑 5 s，
  两台都没摔，倾角都在 7° 以内：

  | 指令 | PM01 | T800 |
  | --- | --- | --- |
  | 站立 (0, 0, 0) | 站住，倾角 ≤ 6.4° | 站住，倾角 ≤ 3.9° |
  | vx 0.5 m/s | 0.35 m/s | 0.47 m/s |
  | vx 0.5 m/s，wz ±0.5 rad/s | 0.36 到 0.38 m/s，±0.31 rad/s | 0.47 到 0.48 m/s，±0.28 到 0.30 rad/s |
  | wz ±0.5 rad/s，vx 0 | 站着，不转（±0.03 rad/s） | 站着，不转（±0.02 rad/s） |

  训练时 vx 在 0.5 到 0.8 m/s、wz 在 -0.6 到 0.6 rad/s 里采样，另有原地站立，所以原地转向不在策略学过的范围里。
  PM01 走得比指令慢。差距的一部分来自 SDK 模型的关节阻尼（0.6）和摩擦（0.8 N·m），训练里的 PM01 没有这两项：
  去掉之后 vx 0.5 时 PM01 走 0.41 m/s。模型保留了它们，因为这是 EngineAI 给的值。
- **真机：** 没有驱动。`engineai_pm01` 和 `engineai_t800` 在 `toy` 驱动上跑同样的关节。

## 1. 准备

`hirobot setup engineai_pm01 --check` 列出本页要的东西和这台电脑还缺什么；去掉 `--check` 就装 Python 那部分（[机器人设置](README.zh-CN.md#通用流程)）。

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch engineai_pm01   # SDK 里 PM01 的 MJCF、URDF 和网格，174 MB
hirobot assets fetch engineai_t800   # T800 的同样内容，62 MB
```

## 2. 运行

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("engineai_pm01_mujoco")
robot.connect()
robot.reset()                      # 基座 0.82 m，关节在默认姿态
home = robot.get_observation().joint_pos
robot.send_action(Action(mode=ControlMode.PD, joint_target=home))
robot.disconnect()
```

只用 PD 保持默认姿态时，机器人能站一会儿，但没有东西让它保持平衡。走路要有策略（第 4 节）。

## 3. 约定

| | PM01 | T800 |
|---|---|---|
| 关节 | `J00_HIP_PITCH_L` ... `J23_HEAD_YAW`：左腿、右腿（各 6 个）、`J12_WAIST_YAW`、左臂、右臂（各 5 个）、头部偏航 | 到 J22 都一样（J12 叫 `J12_TORSO_YAW`），之后是 `J23_HEAD_PITCH`、`J24_HEAD_YAW` |
| 关节顺序 | SDK 的顺序。策略按这个顺序驱动 J00 到 J22，头部关节不在其中 | 同左 |
| 控制 | 100 Hz，物理步长 0.002 s（训练：`sim.dt` 0.002，decimation 5） | 同左 |
| 增益（kp / kd） | 髋俯仰、膝 110 / 5；髋横滚、偏航 70 / 3；踝 30 / 0.3；腰 50 / 3；手臂和头 50 / 0.3 | 髋俯仰、膝 180 / 5；髋横滚、偏航 100 / 3；踝 40 / 0.3；躯干 100 / 5；肩和肘俯仰 60 / 0.3，其他手臂关节 50 / 0.3；头 100 / 1 |
| 默认姿态 | 髋俯仰 -0.06，膝 0.12，踝俯仰 -0.06，肩横滚 ±0.15，肘俯仰 -0.25 rad，其余 0 | 同左 |
| 力矩上限 | 训练的力矩上限：髋俯仰、横滚、膝 164；髋偏航 61；踝 54.9；其余 61 N·m | SDK 电机的：髋俯仰、膝 415；髋横滚 370；髋偏航、躯干 222；踝、肩、肘俯仰 160；肘偏航、头 52 N·m |

增益和默认姿态取自训练（`tasks/locomotion/amp/robots/pm01.py` 和 `t800.py`）；PM01 的这些值也和 SDK 的部署配置
（`assets/config/pm01_edu/rl_lab/default.yaml`）一致。

模型是 `<robot>_hirobot.xml`：把 SDK 的 MuJoCo 场景（`assets/resource/pm01_edu.xml`、`t800.xml`）合成一个文件，
展开它的 `<include>`、并入 SDK 的地面，别的不改，编译出来和 SDK 的场景是同一个 MuJoCo 模型。数据集的
`engineai/SOURCE.md` 写了怎么生成。SDK 的 T800 没有关节阻尼和摩擦；训练加了一些（0.005 到 0.15 N·m），模型里没有。

`sim.ramp_seconds` 是 0.01 s，一个控制周期，这样 `reset()` 之后行走策略马上接手。

## 4. 运行 engineai_rl_lab 的行走策略

engineai_rl_lab 的 AMP 速度任务（`AMP-Velocity-Flat-PM01-v0`、`...-T800-v0`）训练一个 4 层 MLP，导出的 ONNX
里带着观测归一化。数据集不含策略。要经 hiRobot 跑它，按下面的方式从 `Observation` 拼观测、发出 23 个动作。

- 观测（1128 个值）：最近 15 帧的关节角减默认姿态（23）、关节速度（23）、上一步动作（23）、基座陀螺仪
  （`base_angular_velocity`，3）、基座坐标系下的重力方向（由 `base_orientation` 算，3），最后是指令 `[vx, vy, wz]`。
  每一项的 15 帧放在一起，最早的在前，一项接一项。不缩放。第一步用第一帧填满历史（Isaac Lab 和 SDK 的
  `rl_lab_runner` 都这么做）。
- 动作：J00 到 J22 的关节目标 = 默认姿态 + scale × a，按 body 的增益以 `ControlMode.PD` 发出。scale：髋俯仰、膝、
  踝俯仰 0.5，其余 0.2（T800 的肩偏航和肘偏航是 0.05）。头部保持默认姿态。

要发 PD，不要发 POSITION：训练和 SDK 都不把目标裁到关节范围内，策略也确实会瞄到范围外（PM01 的踝俯仰有时瞄到
0.79 rad，超过它 0.72 rad 的上限）。`safety.joint_limit: embodiment` 会拒绝超范围的 POSITION 目标；PD 目标是一个拉力，
不做范围检查。
