# 👋 hiRobot: A Unified Interface Layer for Controlling Diverse Robots

<div align="center">

**Author:** [The Humanoid Intelligence Team](https://humanoidintelligence.github.io)

[OpenMOSS Group](https://openmoss.ai) / [Shanghai Innovation Institute](https://www.sii.edu.cn/) / [Fudan University](https://www.fudan.edu.cn/en/)

**English** | [简体中文](./README.zh-CN.md) · **Docs:** [Supported robots](docs/supported_robots.md) · [Getting started](docs/getting_started.md) · [Setup guides](docs/setup/README.md) · [Architecture](docs/architecture.md) · [API reference](docs/api.md) · [MCP](docs/mcp.md) · [Changelog](CHANGELOG.md) · [Contributing](CONTRIBUTING.md) · [PyPI](https://pypi.org/project/hirobot/)

**Companions:** [hiWBC](https://github.com/humanoidintelligence/hiWBC) · [hiVLA](https://github.com/humanoidintelligence/hiVLA) · [hiTool](https://github.com/humanoidintelligence/hiTool) · [hiAgent](https://github.com/humanoidintelligence/hiAgent) · [hiUI](https://github.com/humanoidintelligence/hiUI)

<!-- hardware-gallery:start -->

<table>
<tr><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_g1.png" width="100" alt="Unitree G1"></a><br><sub>Unitree G1</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_h1.png" width="100" alt="Unitree H1"></a><br><sub>Unitree H1</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_h1_2.png" width="100" alt="Unitree H1-2"></a><br><sub>Unitree H1-2</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_h2.png" width="100" alt="Unitree H2"></a><br><sub>Unitree H2</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/fourier_gr1.png" width="100" alt="Fourier GR1"></a><br><sub>Fourier GR1</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/fourier_gr2.png" width="100" alt="Fourier GR2"></a><br><sub>Fourier GR2</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agibot_x1.png" width="100" alt="AgiBot X1"></a><br><sub>AgiBot X1</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agibot_g1.png" width="100" alt="AgiBot G1"></a><br><sub>AgiBot G1</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agibot_g2.png" width="100" alt="AgiBot G2"></a><br><sub>AgiBot G2</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agilex_aloha.png" width="100" alt="AgileX ALOHA"></a><br><sub>AgileX ALOHA</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/franka_fr3.png" width="100" alt="Franka FR3"></a><br><sub>Franka FR3</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/ur_ur5e.png" width="100" alt="UR5e"></a><br><sub>UR5e</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agilex_piper.png" width="100" alt="AgileX PiPER"></a><br><sub>AgileX PiPER</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/widowx_250s.png" width="100" alt="WidowX 250S"></a><br><sub>WidowX 250S</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_go2.png" width="100" alt="Unitree Go2"></a><br><sub>Unitree Go2</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/unitree_dex3.png" width="100" alt="Unitree Dex3-1"></a><br><sub>Unitree Dex3-1</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/inspire_rh56dfx.png" width="100" alt="Inspire RH56DFX"></a><br><sub>Inspire RH56DFX</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/agibot_omnipicker.png" width="100" alt="AgiBot OmniPicker"></a><br><sub>AgiBot OmniPicker</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/robotiq_2f85.png" width="100" alt="Robotiq 2F-85"></a><br><sub>Robotiq 2F-85</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/realsense_d435i.png" width="100" alt="RealSense D435i"></a><br><sub>RealSense D435i</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/realsense_d457.png" width="100" alt="RealSense D457"></a><br><sub>RealSense D457</sub></td></tr>
<tr><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/realsense_d405.png" width="100" alt="RealSense D405"></a><br><sub>RealSense D405</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/realsense_l515.png" width="100" alt="RealSense L515"></a><br><sub>RealSense L515</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/stereolabs_zed.png" width="100" alt="ZED 2i / ZED Mini"></a><br><sub>ZED 2i / ZED Mini</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/pollen_microduck.png" width="100" alt="Pollen microduck"></a><br><sub>Pollen microduck</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/mondo_beni.png" width="100" alt="Mondo Beni"></a><br><sub>Mondo Beni</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/pollen_reachy_mini.png" width="100" alt="Pollen Reachy Mini"></a><br><sub>Pollen Reachy Mini</sub></td><td align="center"><a href="docs/supported_robots.md"><img src="assets/hardware/more.png" width="100" alt="See all →"></a><br><sub>See all →</sub></td></tr>
</table>

<!-- hardware-gallery:end -->

</div>

<!-- toc -->

<details>
<summary><b>Contents</b></summary>

- [Introduction](#introduction)
- [Architecture](#architecture)
- [Unified interface](#unified-interface)
- [Supported robots](#supported-robots)
- [Repository structure](#repository-structure)
- [Quick start](#quick-start)
- [Next steps](#next-steps)
- [Contact](#contact)
- [Citation](#citation)
- [License](#license)

</details>

<!-- /toc -->

## Introduction

hiRobot gives models and agents one way to observe and command a robot,
**humanoid or arm, in simulation or on real hardware**, whatever the vendor SDK
underneath. Control code written once runs on every robot that has a driver.

- **One interface, many robots**: joints by name, an optional floating base,
  end-effectors and cameras, all described in config; robots from different
  vendors can be driven together as one `Robot`.
- **Sim and real are symmetric**: one config field swaps a MuJoCo robot for the
  real one; the simulation models are on Hugging Face
  ([hirobot-assets](https://huggingface.co/datasets/humanoidintelligence/hirobot-assets)).
- **Natively agent friendly**: `hirobot mcp <config>` serves any robot to an LLM
  agent such as Claude Code, observe-only by default, through the same
  `SafetyGate` and a lease that teleop can take over.
- **Decoupled from the VLA**: a VLA reads `Observation` and returns
  `ActionChunk`; swapping models changes only the
  [hiVLA](https://github.com/humanoidintelligence/hiVLA) server.
- **Layered by design**: each part (body, end-effector, camera, audio) has its
  own contract and driver; controllers such as whole-body control stack on top
  as layers. A new model on a supported SDK is configs only.
- **Detailed docs**: a setup guide per robot (SDK, network, power-on and safety,
  first motion, pitfalls) and every call documented with its failure modes.

> [!WARNING]
> **Status — early development.** APIs are unstable and subject to change.
>
> **Safety on real robots.** A robot under software control can injure people and
> damage itself. Read this repository carefully before running it on hardware,
> including the [setup guide](docs/setup/README.md) for your robot.
> Debug in simulation until it works, then move to the real robot step by step:
> read-only first, then the robot hung on a gantry at low gains, with an e-stop
> within reach and nobody inside the robot's reach.

## Architecture

![hiRobot architecture. Top, outside hiRobot: MCP clients (hiAgent, Claude Code, Claude Desktop, any MCP client) in the middle call hiTool (perception and planning tools, read-only, never moves the robot) and hiVLA (VLA model serving) over MCP. The MCP clients reach the robot over stdio or HTTP through hirobot.mcp, hiRobot's own optional MCP server, which serves one robot's tools (observe by default; act, skill and episode are opt-in) and commands it through a lowest-priority "mcp" lease, so a takeover preempts it. hiVLA can also drive the robot itself: its run_episode makes in-process Robot calls, Observation in, ActionChunk out to send_action. Inside hiRobot: make_robot reads a config into an Embodiment and builds a stack, outermost first: the Robot contract (connect, reset, get_observation, send_action, hold, part(path), skills), the command arbiter (claim to lease, TAKEOVER > LAYER_SKILL > CALLER, part leases, envelopes, audit), optional layers (hiWBC or your own, registered with register_layer, over the whole tree or one part), the SafetyGate under the layers (one gate, per-joint limits merged down the tree, simulation check), and the RobotAssembly root node (splits actions, merges observations, frames) down to the drivers (body, sim, end_effector, camera, audio; one folder per device kind). On the left, the RobotAssembly tree panel shows an example: my_lab holding a g1 robot with its body, two hands and a head camera, an arms node holding two UR5e arms, a scene camera and a microphone, each entry with its device file and placement. Right: configs to Embodiment to make_robot, which builds the stack, and utilities beside it (DofMap, Kinematics, collision). Below the drivers: real robots over vendor SDKs, and simulators under the same Robot contract. All companions are optional.](assets/architecture.png)

A driver talks to the vendor SDK or simulator; a `RobotAssembly` joins the body
with its hands, cameras and audio; the `SafetyGate` sits on that assembly, under
any layers (such as [hiWBC](https://github.com/humanoidintelligence/hiWBC)); a
command arbiter on top decides who may command. Every layer is itself a `Robot`.
Details are in [docs/architecture.md](docs/architecture.md).

## Unified interface

Every robot, real or simulated and from any vendor, is a `Robot` built from a
config. Control code reads an `Observation` and sends an `Action`; switching
robots changes only the config name.

| Name | What it is |
| --- | --- |
| `make_robot(config)` | Builds a `Robot` from a built-in config (`hirobot configs`) or a YAML file; `sim=True` runs it in MuJoCo |
| `Robot` | `connect`, `reset`, `get_observation`, `send_action`, `hold`, `estop`, `disconnect`; `embodiment` and `action_modes` say what the robot has and takes; `part(path)` is one part of a multi-robot assembly |
| `Observation` | Joint state, base IMU and odometry, end-effector poses, gripper openings, camera images and depth |
| `Action` | A `mode` and its targets: joints (`POSITION`, `VELOCITY`, `TORQUE`, `PD`), end-effector poses (`CARTESIAN`, `CARTESIAN_DELTA`), base motion (`BASE_VELOCITY`, `BASE_POSE`), whole-body motion (`MOTION_LATENT`, `MOTION_CLIP`); `gripper` in any mode |
| `ActionChunk` | `T` actions from one VLA call |
| Skills | `list_robot_skills`, `run_robot_skill`: the robot's onboard skills and its layers' skills in one list |
| `SafetyGate` | Checks every action (limits, step size, simulation check) before a driver sends it |
| MCP | `hirobot mcp <config>` serves the same interface to LLM agents as tools ([docs/mcp.md](docs/mcp.md)) |

Signatures and failure modes are in the [API reference](docs/api.md).

## Supported robots

Sim / Real: ✅ supported and verified · ⌛ not yet supported, or supported but not yet verified.

| Kind | Robots (sim / real) |
| --- | --- |
| Humanoids | Unitree G1 ✅/✅, H1 ⌛/✅, H1-2 ✅/⌛, H2 ✅/⌛; Fourier GR1 ✅/⌛, GR2 ✅/⌛; AgiBot X1 ⌛/⌛; EngineAI PM01 ✅/⌛, T800 ✅/⌛; RoboParty RPO ✅/⌛, RP1 ✅/⌛ |
| Quadrupeds | Unitree Go2 ✅/⌛ |
| Wheeled dual-arm | AgiBot G1 ⌛/✅, G2 ⌛/⌛; AgileX ALOHA ⌛/✅ |
| Arms | Franka FR3 ⌛/✅; UR5e ✅/✅ (also dual); AgileX PiPER ✅/✅; Trossen WidowX 250S ✅/✅; SO-101, SO-100 ✅/⌛ |
| Small robots | Mondo Beni ✅/⌛; Pollen microduck ✅/⌛, Reachy Mini ✅/⌛ |
| Hands, grippers | Unitree Dex3-1 ✅/✅; Inspire RH56DFX ⌛/✅; Sharpa Wave ✅/⌛; Wuji Hand ✅/⌛; Robotiq 2F-85, AgiBot OmniPicker, PiPER and WidowX grippers ⌛/✅ |
| Cameras | Intel RealSense D435i, D405, D457, L515 ⌛/✅; Stereolabs ZED 2i, ZED Mini ⌛/✅; Orbbec Dabai DC1 ⌛/✅ |

Any ROS 2 robot can use the generic [`ros2` driver](docs/setup/ros2.md); configs,
drivers, setup guides and photos for each robot are in [docs/supported_robots.md](docs/supported_robots.md).

## Repository structure

<details>
<summary><b>Show the tree</b></summary>

```
hiRobot/
├── src/hirobot/
│   ├── __init__.py          # the public API: make_robot, Robot, Observation, Action, ...
│   ├── cli.py               # `hirobot info`, `configs`, `sim`, `view`, `check`, `assets`, `scan`, `init`, `setup`, `mcp`
│   ├── assets.py            # `hirobot assets`: download the simulation models
│   ├── testing.py           # assert_layer_uses_public_api, for layer packages
│   ├── core/                # embodiment, types, robot + robot_skills, dof, stamps
│   ├── devices/             # end_effector, camera, audio: contracts and registries
│   ├── geometry/            # transforms, kinematics, collision
│   ├── loading/             # config, tree, layout, legacy, build, registry, sdk
│   ├── assembly/            # RobotAssembly + parts, node, part_layers
│   ├── control/             # safety (gate), arbiter, layer, watchdog
│   ├── sim/                 # sim_world, sim_check, check_sim, view
│   ├── layers/              # mink_ik: end-effector targets to joint positions by IK
│   ├── record/              # Recorder: episodes as LeRobot v3.0 datasets
│   ├── mcp/                 # MCP server: a robot's tools for AI agents
│   ├── scan/                # `hirobot scan` / `init`: read-only scan of the host, USB devices and robot network
│   ├── setup/               # `hirobot setup`: install and check what a config needs (from driver manifests)
│   ├── configs/             # built-in configs (installed with the package)
│   │   ├── body/ end_effector/ camera/ microphone/ speaker/   # one device file per model, by vendor
│   │   └── robots/          # whole robots and multi-robot assemblies (franka_ur5e_dual); *_mujoco add sim:
│   └── drivers/             # <part>/<SDK vendor>/<SDK or protocol>/{driver.py, manifest.yaml}
│       ├── body/            # unitree/sdk2, fourier/grx, agibot/gdk, franka/droid, ur/rtde, agilex/piper_sdk, trossen/dynamixel, feetech/sts, pollen/{dynamixel,reachy_mini_sdk}, mondo/nebi, generic/ros2
│       ├── end_effector/    # hands: unitree/sdk2_handcmd (Dex3-1), unitree/sdk2_motorcmds, inspire/sdkpy, robotiq/urcap, sharpa/wave_sdk, wuji/wuji_sdk
│       ├── camera/          # unitree/{sdk2_videohub,image_server}, intel/realsense, orbbec/pyorbbecsdk, stereolabs/zed, agibot/cosine; generic/{video_file,array}
│       ├── audio/           # unitree/sdk2_voice; generic/{wav,sounddevice}
│       ├── sim/             # toy/ (`toy`), mujoco/ (`mujoco`)
│       └── _sdk/            # code shared inside one SDK (Unitree DDS init, once per process)
├── examples/                # configs to copy: real robot, read_only, multi-robot; rehearse_in_sim.py, mink_ik_g1.py, record_g1.py, mcp/
├── scripts/
│   ├── unitree_setup.py          # status / hold / move / restore on a Unitree robot
│   ├── unitree_estop.py          # software e-stop (damping on Ctrl-C)
│   ├── dex3_setup.py             # status / wiggle on the G1 Dex3 hands (body never commanded)
│   ├── inspire_serial_to_dds.py  # H1 Inspire hands: RS485 serial <-> DDS bridge, runs on PC2
│   ├── inspire_hand_demo.py      # open the Inspire hands slowly, then return (body untouched)
│   └── camera_image_server.py    # serve a camera as JPEG over ZeroMQ (image_server format)
├── docs/
│   ├── getting_started.md   # beyond the README: real G1, several robots, MCP
│   ├── architecture.md      # the stack, core concepts and this tree
│   ├── add_a_robot.md       # configs, drivers, tests for a new robot or SDK
│   ├── mcp.md               # the MCP server
│   ├── api.md               # public API reference (api.zh-CN.md: Chinese)
│   ├── supported_robots.md  # real and sim robots: photos, configs, drivers, hardware checks
│   └── setup/               # per-robot hardware setup guides (<robot>.zh-CN.md: Chinese)
├── tests/                   # pytest suite; simulators and SDKs are faked, no GPU needed
│   ├── drivers/             # mirrors src/hirobot/drivers/: fake_sdk.py + test_contract.py per SDK
│   └── data/                # expanded_configs.json: snapshot of every built-in robot config
├── assets/                  # README and docs images; hardware/: robot photos
└── CHANGELOG.md             # changes in each release (CHANGELOG.zh-CN.md: Chinese)
```

</details>

## Quick start

**Setup.** `.[all]` installs every optional feature (about 1 GB, no GPU
libraries); the core alone (numpy, pydantic, pyyaml) is about 70 MB:

```bash
pip install 'hirobot[all]'       # everything below, from PyPI
# or: pip install hirobot        # core: interface, toy driver, safety gate
# from source: git clone https://github.com/humanoidintelligence/hiRobot.git && pip install -e './hiRobot[all]'
# extras: sim (MuJoCo robot) · assets (sim models) · record (LeRobot datasets) · ik (mink_ik layer)
#         · camera · video · audio · mcp (MCP server) · dev
hirobot info --config unitree_g1  # the embodiment a config describes (no robot, no GPU)
hirobot setup unitree_g1 --check  # what a robot needs here (SDKs, permissions, network); drop --check to install
```

**Simulation.** Debug control code on a MuJoCo G1 first (Python 3.10+). Fetch
the model ([details](docs/setup/unitree.md#5-mujoco-g1-optional)) and open it in the viewer:

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch unitree_g1
hirobot sim unitree_g1_mujoco --viewer
```

The basic control loop: read an observation, send an action, and hold at the
end. This one bends the right elbow to 1 rad over 2 s:

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("unitree_g1_mujoco")   # pelvis welded, like the robot on its gantry
robot.connect()
robot.reset()
elbow = robot.embodiment.joint_names.index("right_elbow")

for step in range(100):                   # 2 s at control_hz = 50
    obs = robot.get_observation()         # joint_pos, base IMU, images["head"]
    target = obs.joint_pos.copy()
    target[elbow] = min(target[elbow] + 0.01, 1.0)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
robot.hold()
robot.disconnect()
```

A simulator steps once per `send_action`, so the loop needs no timer; on a real
robot, pace it at `robot.embodiment.control_hz`. Other `*_mujoco` configs (UR5e,
PiPER, WidowX 250S, ...) are listed under [Sim robots](docs/supported_robots.md#sim-robots).

**Watch it in a browser.** [hiUI](https://github.com/humanoidintelligence/hiUI) shows any
config, sim or real: 3D model, cameras, joint charts and health. Its sliders, skills and stop
button go through the same lease and safety gate as your own code.

```bash
pip install 'hiui[camera]'
hiui --config unitree_g1_mujoco       # opens http://127.0.0.1:8600/
```

Remote access is covered in hiUI's README.

<picture><source media="(prefers-color-scheme: dark)" srcset="assets/hiui/overview-en-dark.png"><img src="assets/hiui/overview-en-light.png" alt="hiUI home page on a simulated Unitree G1: 3D model, base attitude and joint sliders, head camera"></picture>

## Next steps

| To | Read |
|---|---|
| Every call of the interface | [API reference](docs/api.md#robot-at-a-glance) |
| Run a real robot | [Getting started](docs/getting_started.md#real-robot-unitree-g1), [Setup guides](docs/setup/README.md) |
| Drive several robots as one | [Getting started](docs/getting_started.md#several-robots-as-one) |
| Give a robot to an AI agent | [Getting started](docs/getting_started.md#ai-agents-mcp), [MCP](docs/mcp.md) |
| Add a robot, hand, camera or SDK | [Add a new robot](docs/add_a_robot.md), [Contributing](CONTRIBUTING.md) |

## Contact

- [Peng Li](https://artpli.github.io): pengli.ds [at] gmail.com
- [Xipeng Qiu](https://xpqiu.github.io): xpqiu [at] fudan.edu.cn

## Citation

If you use hiRobot in your research, please cite it:

```bibtex
@misc{hirobot,
  title  = {hiRobot: A Unified Interface Layer for Controlling Diverse Robots},
  author = {Li, Peng and Zhang, Yifei and Zhuang, Zihan and Dong, Yi and Gui, Tao and Qiu, Xipeng},
  year   = {2026},
  url    = {https://github.com/humanoidintelligence/hiRobot}
}
```

## License

[Apache License 2.0](LICENSE).
