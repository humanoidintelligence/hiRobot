# hiRobot: A Unified Interface Layer for Controlling Diverse Robots

**English** | [简体中文](./index.zh-CN.md) · [GitHub](https://github.com/humanoidintelligence/hiRobot) · [Changelog](../CHANGELOG.md)

hiRobot gives models and agents one way to observe and command a robot,
**humanoid or arm, in simulation or on real hardware**, whatever the vendor SDK
underneath. Control code written once runs on every robot that has a driver.

![hiRobot architecture: MCP clients and hiVLA on top, then the Robot contract, the command arbiter, optional layers, the SafetyGate and the RobotAssembly down to the drivers, over real robots and simulators.](../assets/architecture.png)

> [!WARNING]
> **Status: early development.** APIs are unstable and subject to change.
>
> **Safety on real robots.** A robot under software control can injure people and
> damage itself. Read the [setup guide](setup/README.md) for your robot before running
> on hardware. Debug in simulation first, then move to the real robot step by step:
> read-only first, then the robot hung on a gantry at low gains, with an e-stop
> within reach and nobody inside the robot's reach.

## Install

```bash
pip install 'hirobot[all]'       # every optional feature, about 1 GB, no GPU libraries
# or: pip install hirobot        # core: interface, toy driver, safety gate
# from source: git clone https://github.com/humanoidintelligence/hiRobot.git && pip install -e './hiRobot[all]'
hirobot info --config unitree_g1  # the embodiment a config describes (no robot, no GPU)
hirobot setup unitree_g1 --check  # what a robot needs here (SDKs, permissions, network)
```

## Quick start

Debug control code on a MuJoCo G1 first (Python 3.10+):

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch unitree_g1
hirobot sim unitree_g1_mujoco --viewer
```

Read an observation, send an action, hold at the end. This bends the right elbow
to 1 rad over 2 s:

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("unitree_g1_mujoco")   # pelvis welded, like the robot on its gantry
robot.connect()
robot.reset()
elbow = robot.embodiment.joint_names.index("right_elbow")

for step in range(100):                   # 2 s at control_hz = 50
    obs = robot.get_observation()
    target = obs.joint_pos.copy()
    target[elbow] = min(target[elbow] + 0.01, 1.0)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
robot.hold()
robot.disconnect()
```

[Getting started](getting_started.md) goes on from here.

## Pages

| Page | What is in it |
| --- | --- |
| [Getting started](getting_started.md) | Install, first robot in simulation, then a real one |
| [Supported robots](supported_robots.md) | Every robot, end-effector and camera, sim and real status |
| [Robot setup](setup/README.md) | One guide per robot: SDK, network, power-on and safety, first motion, pitfalls |
| [Architecture](architecture.md) | Drivers, the assembly, the safety gate, layers and the command arbiter |
| [API reference](api.md) | Every call with its failure modes, configs, the CLI |
| [MCP](mcp.md) | Control a robot from an AI agent |
| [Watch live](live.md) | Stream a robot's state, frames and events to a viewer |
| [Add a robot](add_a_robot.md) | A new robot, end-effector or camera |
