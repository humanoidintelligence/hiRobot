# hiRobot：统一控制多种机器人的接口层

[English](./index.md) | **简体中文** · [GitHub](https://github.com/humanoidintelligence/hiRobot) · [更新日志](../CHANGELOG.zh-CN.md)

hiRobot 为模型和 agent 提供一种统一的方式来观测和控制机器人（**人形或机械臂，仿真或真机**），
不论底层是哪家厂商的 SDK。控制代码写一次，就能在任何有驱动的机器人上运行。

![hiRobot 架构：上面是 MCP 客户端和 hiVLA，往下是 Robot 接口、命令仲裁、可选的层、SafetyGate、RobotAssembly，直到驱动，最下面是真机和仿真器。](../assets/architecture.png)

> [!WARNING]
> **状态：早期开发中。** API 尚不稳定，随时可能变动。
>
> **真机安全。** 受软件控制的机器人可能伤人，也可能损坏自身。在硬件上运行之前，请先读你的机器人的
> [设置指南](setup/README.zh-CN.md)。先在仿真中调试到能用，再一步步转到真机：先只读，
> 再把机器人吊在龙门架上用低增益运行，急停放在手边，机器人够得着的范围内不站人。

## 安装

```bash
pip install 'hirobot[all]'       # 所有可选功能，约 1 GB，不含 GPU 库
# 或者：pip install hirobot      # 核心：接口、toy 驱动、安全门
# 从源码：git clone https://github.com/humanoidintelligence/hiRobot.git && pip install -e './hiRobot[all]'
hirobot info --config unitree_g1  # 一份配置描述的 embodiment（不需要机器人，不需要 GPU）
hirobot setup unitree_g1 --check  # 这台机器还缺什么（SDK、权限、网络）
```

## 快速开始

先在 MuJoCo G1 上调试控制代码（需要 Python 3.10+）：

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch unitree_g1
hirobot sim unitree_g1_mujoco --viewer
```

读取观测，发送动作，最后保持。下面这段在 2 秒内把右肘弯到 1 rad：

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("unitree_g1_mujoco")   # 骨盆固定，就像吊在龙门架上的机器人
robot.connect()
robot.reset()
elbow = robot.embodiment.joint_names.index("right_elbow")

for step in range(100):                   # control_hz = 50，共 2 秒
    obs = robot.get_observation()
    target = obs.joint_pos.copy()
    target[elbow] = min(target[elbow] + 0.01, 1.0)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
robot.hold()
robot.disconnect()
```

接下来看[入门](getting_started.zh-CN.md)。

## 页面

| 页面 | 内容 |
| --- | --- |
| [入门](getting_started.zh-CN.md) | 安装，先在仿真里跑第一台机器人，再上真机 |
| [支持的机器人](supported_robots.zh-CN.md) | 每台机器人、末端执行器和相机，仿真和真机的状态 |
| [机器人设置](setup/README.zh-CN.md) | 每台机器人一份指南：SDK、网络、上电与安全、第一个动作、常见的坑 |
| [架构](architecture.zh-CN.md) | 驱动、组装、安全门、层和命令仲裁 |
| [API 参考](api.zh-CN.md) | 每个调用和它的出错情况、配置、命令行 |
| [MCP](mcp.zh-CN.md) | 用 AI agent 控制机器人 |
| [实时查看](live.zh-CN.md) | 把机器人的状态、画面和事件推给查看器 |
| [添加新机器人](add_a_robot.zh-CN.md) | 新机器人、末端执行器或相机 |
