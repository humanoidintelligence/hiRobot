# Getting started

**English** | [简体中文](./getting_started.zh-CN.md)

What comes after the README's [Quick start](../README.md#quick-start): a first motion on a real
Unitree G1, several robots as one, the browser interface and AI agents.

## Real robot: Unitree G1

From a fresh clone to a first motion on a G1: lift the right forearm to
horizontal and back. The full procedure, with what to check at each step and
the results of a real run, is in
[the Unitree setup guide](setup/unitree.md#6-first-motion-step-by-step-g1-elbow).

**1. Install the SDK and connect.** Install
[unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python),
plug the robot in over Ethernet, and put the host NIC on `192.168.123.x`
([network](setup/unitree.md#2-network)). For the rehearsal in step 4, also
`pip install -e '.[sim]'` and fetch the G1 model
([MuJoCo setup](setup/unitree.md#5-mujoco-g1-optional)).

**2. Write a local config.** Start it with `defaults: [unitree_g1]`, so the
joints, camera and audio come from the built-in config, then override the `body`
part's driver (`type: unitree_sdk2`, the network card, per-joint gains).
[`examples/unitree_g1_real.yaml`](../examples/unitree_g1_real.yaml) has working G1
gains; [`examples/`](../examples/README.md) also has a read-only version.

**3. Read the robot (read-only).** Joint angles, IMU, temperatures, and whether
a built-in motion service owns the command topic:

```bash
python scripts/unitree_setup.py status --config my_g1.yaml --iface eth0
python scripts/unitree_estop.py --iface eth0     # second terminal: software e-stop
```

**4. Rehearse in simulation (read-only).** The real robot is opened read-only,
its pose is read once, and the move runs on `unitree_g1_mujoco` started from
that pose. Nothing is sent to the robot:

```bash
python examples/rehearse_in_sim.py my_g1.yaml unitree_g1_mujoco \
    --body network_interface=eth0 --joint right_elbow --target 0.0
```

**5. Run it on the robot.** Hang the robot with its feet off the ground and keep
the e-stop in hand. Keep the gains low for the first runs; the ones in
`examples/unitree_g1_real.yaml` are:

```bash
python scripts/unitree_setup.py move --config my_g1.yaml --iface eth0 \
    --joint right_elbow --target 0.0 --ramp 3 --release-motion-mode
```

The move aborts to damping if any joint strays more than 0.3 rad, and always
ends in damping. `restore` hands control back to the built-in service.

Other robots follow their own
guides: [overview](setup/README.md) ·
[Fourier GR1](setup/fourier.md) ·
[AgiBot G1](setup/agibot_g1.md) · [AgiBot X1](setup/agibot_x1.md) · [ROS 2 robots](setup/ros2.md) · [Franka FR3](setup/franka.md) ·
[Universal Robots UR5e](setup/ur.md) · [AgileX PiPER](setup/agilex_piper.md).

## Several robots as one

An `assembly:` config with several parts builds one `Robot` that drives them
all: each part is a whole single-robot config, and the assembly is itself a
`Robot`, so the loop in the README's [Quick start](../README.md#quick-start) drives it unchanged. The built-in `franka_ur5e_dual`
runs on toy drivers:

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("franka_ur5e_dual")          # Franka FR3 + UR5e + a scene camera
robot.connect()
robot.reset()
obs = robot.get_observation()                    # joints concatenated: left/..., right/...
left = robot.part("left").get_observation()      # one part, in its own names
robot.send_action(Action(parts={                 # one sub-action per part, each in its own mode
    "left": Action(mode=ControlMode.POSITION, joint_target=left.joint_pos + 0.1),
}))                                              # "right" is not named and keeps its target
robot.disconnect()
```

For hardware, each arm gets its driver and address as overrides of its body
(`left/body`, `right/body`)
([`examples/franka_ur5e_dual_real.yaml`](../examples/franka_ur5e_dual_real.yaml)).
Every piece of an action is checked before anything is sent, and a part that
fails puts the whole robot on hold. Flat actions, placement, world frames and
naming rules are in [docs/api.md](api.md#robotassembly).

## Web interface (hiApp)

[hiApp](https://github.com/humanoidintelligence/hiApp) shows any hiRobot config in a
browser: pick a robot and watch its 3D model, cameras, joint charts and health. It is a
view for watching and debugging, not the main way to control a robot; control code uses
the Python API or MCP. Its sliders, skills and stop button go through the same lease and
safety gate as your own code.

```bash
git clone https://github.com/humanoidintelligence/hiApp.git && cd hiApp
pip install -e '.[camera]'
hiapp --config unitree_g1_mujoco       # opens http://127.0.0.1:8600/
```

Its README covers the interface and access from the local network or the internet.

## AI agents (MCP)

`hirobot mcp` serves a robot over [MCP](https://modelcontextprotocol.io) to an LLM agent
such as Claude Code; its commands still pass the `SafetyGate` and a command lease.
It needs Python 3.10+:

```bash
pip install -e '.[mcp]'
claude mcp add hirobot -- hirobot mcp ur_ur5e --tools observe act
```

Without `--tools observe act` the agent can only observe. Other clients, HTTP and use on
a real robot are in [docs/mcp.md](mcp.md).
