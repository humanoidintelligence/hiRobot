# Mondo Robotics Beni 接入

[English](./mondo_beni.md) | 简体中文

Beni（LZ100 / LZ110，Mondo Robotics）是两轮自平衡的轮腿相机机器人：每条腿一个髋、一个膝，
脚上一个轮子，云台（yaw 和 roll）上装相机。hiRobot 在 MuJoCo 里跑 8 关节模型，真机则当作没有关节的底盘来驱动。

## 状态

- **仿真**：`mondo_beni_mujoco`，用 Open-Beni 的模型
  （[Mondo-Robotics/Open-Beni](https://github.com/Mondo-Robotics/Open-Beni)，MIT，commit `4545b86`）。
  用 Open-Beni 自己训练的策略经 hiRobot 驱动检查过：站 10 s，
  最大倾角不到 5°，给速度命令能往前走。只用 PD 保持默认姿态会倒。
- **真机**：`mondo_beni_real`，经非官方的 [nebi](https://github.com/lukaville/nebi) 库
  （驱动 `mondo_nebi`）当作没有关节的底盘。公开接口（Mondo 的 Beni-SDK 文档、nebi）只收摇杆级命令，
  不收关节目标；平衡由机器人固件负责。所以真机收 `BASE_VELOCITY`，不收仿真里的关节命令。
  在 nebi 自带的仿真器（`nebi.sim.MockNebiRobot`）上检查过，
  还没在 Beni 上跑过。`mondo_beni` 在 `toy` 驱动上跑 8 关节模型。

## 1. 准备

`hirobot setup mondo_beni_real --check` 列出本页要的东西和这台电脑还缺什么；去掉 `--check` 就装 Python 那部分（[机器人设置](README.zh-CN.md#通用流程)）。

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch mondo_beni      # Open-Beni 的 MJCF、网格和贴图，22 MB
```

## 2. 运行

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("mondo_beni_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
# 默认姿态走一步；轮子跟速度目标。
robot.send_action(Action(mode=ControlMode.POSITION,
                         joint_target=np.array([0.3, 0.3, 0.5, 0.5, 0, 0, 0, 0]),
                         joint_velocity=np.zeros(8)))
robot.disconnect()
```

没有平衡控制器每个控制周期发命令，Beni 几秒内就会倒。从第一步起就要有控制器在跑，比如一个策略。

## 3. 约定

| | |
|---|---|
| 关节 | `L1`、`R1`（髋），`L2`、`R2`（膝），`LW`、`RW`（轮），`head_yaw_joint`、`head_roll_joint`（云台）。前 7 个是 Open-Beni 策略动作的顺序 |
| 角度 | MJCF 关节 `ref` 取 0，和 Open-Beni 训练时一样。默认姿态：髋 0.3 rad，膝 0.5 rad，其余 0 |
| 控制 | 100 Hz，物理步长 0.002 s（Open-Beni 训练：decimation 5） |
| 增益 | Open-Beni 训练用的 PD：髋、膝 kp 0.5 N·m/rad、kd 0.02；轮 kp 0、kd 0.004；云台 yaw kp 3、kd 0.05；云台 roll kp 2、kd 0 |
| 轮子 | kp 为 0，所以轮子跟 `Action.joint_velocity`（rad/s）走，位置目标不起作用 |
| 力矩上限 | 髋 1.375，膝 4.6，轮 0.6，云台 yaw 0.1，云台 roll 1.0 N·m |

模型是 `beni_hirobot.xml`，在 Open-Beni 的 `beni.xml` 上改了这些：每个关节一个力矩电机（PD 由 hiRobot 算）、
关节 `ref` 设 0、用训练的电机转子惯量和摩擦、膝弹簧换成线性关节弹簧、加地面。
每处改动见数据集里的 `mondo/SOURCE.md`。膝弹簧是在站立姿态附近拟合的，离站姿远了和训练不一样。

`sim.ramp_seconds` 是 0.01 s，即一个控制周期：增益爬升太长的话，控制器接手前 Beni 就开始倒了。
所以 `reset()` 一返回，平衡控制器就要马上发命令，否则 Beni 会倒。

每次观测的 `extra["head_angular_velocity"]` 里有头部陀螺：3 个值，rad/s，头部 IMU 坐标系，
读自 MJCF 的 `head_imu_gyro` 传感器。本体文件用 `model.sensors` 要它（见 [API 参考](../api.zh-CN.md)）。

## 4. 跑 Open-Beni 的策略

Open-Beni 带训练好的策略（`assets/models/policy.onnx`，512 隐藏单元的 GRU），数据集里没有。
要经 hiRobot 跑，用 `Observation` 拼出它的 40 维观测，再按下面发它的 7 个动作。

- 观测：机身陀螺（`base_angular_velocity`）、机身系里的重力（由 `base_orientation` 算）、命令 `[vx, 0, wz]`、
  按策略要的顺序排的关节角减默认姿态和关节速度、上一步动作、姿态和云台命令、头部陀螺（`extra["head_angular_velocity"]`）。
- 动作：髋、膝 `默认值 + 0.25 a`（rad）、云台 yaw `0.5 a`（rad）作 POSITION 目标，
  轮子 `20 a`（rad/s）作 `Action.joint_velocity`。

## 5. 真机

`mondo_beni_real` 经 [nebi](https://github.com/lukaville/nebi)（`nebi-lib`，Apache-2.0）驱动 Beni。
nebi 是非官方库，和 Mondo Robotics 无关。运行时要有人看着机器人。

```bash
pip install 'hirobot[beni]'          # nebi-lib；Python 3.10+
```

连上机器人的 Wi-Fi（热点地址 `192.168.7.1`，即默认的 `driver.host`）或插 USB-C（`192.168.123.1`）。
按 nebi 的 README 用它自己的工具配对一次。先用 Mondo App 或 nebi 让机器人站起来：
机器人没在平衡时驱动不让它走，`reset()` 也不会让它站起来。

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("mondo_beni_real", overrides={"body": {"driver": {"type": "mondo_nebi"}}})
robot.connect()
robot.reset()
robot.send_action(Action(mode=ControlMode.BASE_VELOCITY,
                         base_velocity=np.array([0.2, 0.0, 0.0])))  # 向前 0.2 m/s
robot.disconnect()
```

| | |
|---|---|
| 命令 | `BASE_VELOCITY` `[vx, vy, wz]`：m/s 和 rad/s，机身系。`vy` 必须为 0。至少每 0.3 s 重发一次（`command_timeout_s`），超时后摇杆回中，Beni 停下 |
| 限速 | 配置里的 `safety.max_base_velocity` `[0.5, 0, 1.0]`，更快的命令被截到这个值 |
| 摇杆比例 | `vx` 发成满杆的 `vx / max_speed`，`wz` 发成 `wz / max_yaw_rate`，用连接时读到的机器人 `md_function.max_speed` 和 `max_yaw_rate`。这是 nebi 仿真器用的比例，没在 Beni 上核对过 |
| 观测 | `base_orientation` 由俯仰和横滚算（yaw 为 0：状态里没有航向）；`base_linear_velocity` `[v, 0, 0]`，机身系；没有位置。`extra`：`gimbal_pitch`（rad）、`body_height`（m）、`posture`、`obstacle_distance`（m） |
| 状态 | `battery.soc`；`extra`：`charging`、`docked`、`posture` |
| `estop()` | 摇杆回中，并翻转摇杆字里的急停位（nebi 的 `emergency_stop`）；在 nebi 仿真器里机器人会收腿。`reset()` 清除故障状态，不会让它站起来 |
