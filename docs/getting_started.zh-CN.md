# 入门

[English](./getting_started.md) | **简体中文**

README [快速开始](../README.zh-CN.md#快速开始)之后的内容：真实 Unitree G1 上的第一个动作、多台机器人作为一台、浏览器界面和 AI agent。

## 真机：Unitree G1

从全新克隆到 G1 上的第一个动作：把右前臂抬到水平再放回。完整流程（包括每一步要检查什么，以及一次
真机运行的结果）见 [Unitree 设置指南](setup/unitree.zh-CN.md#6-第一次运动逐步进行g1-肘关节)。

**1. 安装 SDK 并连接。** 安装
[unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)，
用网线连接机器人，把主机网卡设在 `192.168.123.x`
（[网络](setup/unitree.zh-CN.md#2-网络)）。第 4 步的预演还要
`pip install -e '.[sim]'` 并获取 G1 模型
（[MuJoCo 设置](setup/unitree.zh-CN.md#5-mujocog1可选)）。

**2. 写一份本地配置。** 以 `defaults: [unitree_g1]` 开头，这样关节、摄像头和音频都来自内置配置，
然后覆盖 `body` 部件的驱动（`type: unitree_sdk2`、网卡、每个关节的增益）。
[`examples/unitree_g1_real.yaml`](../examples/unitree_g1_real.yaml) 里有可用的 G1 增益；
[`examples/`](../examples/README.md) 里还有只读版本。

**3. 读取机器人（只读）。** 关节角、IMU、温度，以及是否有内置运动服务占用了命令 topic：

```bash
python scripts/unitree_setup.py status --config my_g1.yaml --iface eth0
python scripts/unitree_estop.py --iface eth0     # 第二个终端：软件急停
```

**4. 在仿真中预演（只读）。** 真机以只读方式打开，读取一次姿态，动作在从这个姿态起步的
`unitree_g1_mujoco` 上运行。不向机器人发送任何内容：

```bash
python examples/rehearse_in_sim.py my_g1.yaml unitree_g1_mujoco \
    --body network_interface=eth0 --joint right_elbow --target 0.0
```

**5. 在机器人上运行。** 把机器人吊起来，双脚离地，急停握在手里。前几次运行用低增益；
`examples/unitree_g1_real.yaml` 里的增益就是低增益：

```bash
python scripts/unitree_setup.py move --config my_g1.yaml --iface eth0 \
    --joint right_elbow --target 0.0 --ramp 3 --release-motion-mode
```

任何关节偏离超过 0.3 rad，这个动作就会中止并进入阻尼，而且结束时总是进入阻尼。`restore`
把控制权交还给内置服务。

其他机器人请参考各自的指南：[总览](setup/README.zh-CN.md) ·
[Fourier GR1](setup/fourier.zh-CN.md) ·
[AgiBot G1](setup/agibot_g1.zh-CN.md) · [AgiBot X1](setup/agibot_x1.zh-CN.md) · [ROS 2 机器人](setup/ros2.zh-CN.md) · [Franka FR3](setup/franka.zh-CN.md) ·
[Universal Robots UR5e](setup/ur.zh-CN.md) · [AgileX PiPER](setup/agilex_piper.zh-CN.md)。

## 多台机器人作为一个

一个有多个部件的 `assembly:` 配置会构建一个把它们全部驱动的 `Robot`：每个部件都是一份完整的单机器人配置，
而 assembly 本身也是一个 `Robot`，所以 README [快速开始](../README.zh-CN.md#快速开始)里的循环无需改动就能驱动它。内置的 `franka_ur5e_dual` 在 toy 驱动上运行：

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("franka_ur5e_dual")          # Franka FR3 + UR5e + 一个场景摄像头
robot.connect()
robot.reset()
obs = robot.get_observation()                    # 关节拼接在一起：left/..., right/...
left = robot.part("left").get_observation()      # 单个部件，使用它自己的名称
robot.send_action(Action(parts={                 # 每个部件一个子动作，各用各的模式
    "left": Action(mode=ControlMode.POSITION, joint_target=left.joint_pos + 0.1),
}))                                              # 没有提到 "right"，它保持原目标
robot.disconnect()
```

在硬件上，每台臂的驱动和地址写成它本体的覆盖（`left/body`、`right/body`）
（[`examples/franka_ur5e_dual_real.yaml`](../examples/franka_ur5e_dual_real.yaml)）。
动作的每个部分都先经安全门检查，全部通过后才发送；任何一个部件失败，整台机器人都会进入保持。
扁平动作、部件摆放、世界坐标系和命名规则见 [docs/api.zh-CN.md](api.zh-CN.md#robotassembly)。

## 网页界面（hiApp）

[hiApp](https://github.com/humanoidintelligence/hiApp) 在浏览器里显示任何 hiRobot 配置：选机器人，看它的 3D 模型、相机、关节曲线和健康状态。
它用来查看和调试，不是控制机器人的主要方式；控制代码走 Python 接口或 MCP。它的滑条、技能和停止按钮和你自己的代码一样经过命令租约和安全门。

```bash
git clone https://github.com/humanoidintelligence/hiApp.git && cd hiApp
pip install -e '.[camera]'
hiapp --config unitree_g1_mujoco       # 打开 http://127.0.0.1:8600/
```

界面操作，以及从内网、外网访问的方法，见它的 README。

## AI agent（MCP）

`hirobot mcp` 通过 [MCP](https://modelcontextprotocol.io) 把机器人提供给 Claude Code 这样的
LLM agent；它的命令仍然经过 `SafetyGate` 和命令租约。需要 Python 3.10+：

```bash
pip install -e '.[mcp]'
claude mcp add hirobot -- hirobot mcp ur_ur5e --tools observe act
```

不加 `--tools observe act` 时 agent 只能观测。其他客户端、HTTP 和真机上的用法见
[docs/mcp.zh-CN.md](mcp.zh-CN.md)。
