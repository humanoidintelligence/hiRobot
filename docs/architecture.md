# Architecture

**English** | [简体中文](./architecture.zh-CN.md)

![hiRobot architecture. Top, outside hiRobot: MCP clients (hiAgent, Claude Code, Claude Desktop, any MCP client) in the middle call hiTool (perception and planning tools, read-only, never moves the robot) and hiVLA (VLA model serving) over MCP. The MCP clients reach the robot over stdio or HTTP through hirobot.mcp, hiRobot's own optional MCP server, which serves one robot's tools (observe by default; act, skill and episode are opt-in) and commands it through a lowest-priority "mcp" lease, so a takeover preempts it. hiVLA can also drive the robot itself: its run_episode makes in-process Robot calls, Observation in, ActionChunk out to send_action. Inside hiRobot: make_robot reads a config into an Embodiment and builds a stack, outermost first: the Robot contract (connect, reset, get_observation, send_action, hold, part(path), skills), the command arbiter (claim to lease, TAKEOVER > LAYER_SKILL > CALLER, part leases, envelopes, audit), optional layers (hiWBC or your own, registered with register_layer, over the whole tree or one part), the SafetyGate under the layers (one gate, per-joint limits merged down the tree, simulation check), and the RobotAssembly root node (splits actions, merges observations, frames) down to the drivers (body, sim, end_effector, camera, audio; one folder per device kind). On the left, the RobotAssembly tree panel shows an example: my_lab holding a g1 robot with its body, two hands and a head camera, an arms node holding two UR5e arms, a scene camera and a microphone, each entry with its device file and placement. Right: configs to Embodiment to make_robot, which builds the stack, and utilities beside it (DofMap, Kinematics, collision). Below the drivers: real robots over vendor SDKs, and simulators under the same Robot contract. All companions are optional.](../assets/architecture.png)

hiRobot owns the robot I/O. `make_robot` reads a config (a tree of device files
turned into an `Embodiment`) and builds a stack of `Robot`s. From the bottom
up: a driver talks to the vendor SDK or simulator; one `RobotAssembly` joins
the body with its hands, cameras and audio; the hardware `SafetyGate` sits on
that assembly; optional layers (plugins registered with `register_layer`, such
as [hiWBC](https://github.com/humanoidintelligence/hiWBC) for whole-body balance and walking) wrap it; and a command arbiter on the outermost robot decides who may
command the stack. A `RobotAssembly` can also have child parts, so several such
robots are driven as one: the whole tree is a single `Robot` under one gate and
arbiter, and each part keeps its own gate, layers and lease. Every command
leaves through `Robot.send_action`, which runs the gate before the driver
touches the hardware and raises `SafetyError` on a refusal. Because the hardware
gate is under the layers, the joint targets a layer computes are checked too,
and no caller can skip it.

The gate checks shape, DoF count and finiteness, and optionally joint limits,
the step from the last target, the distance from the measured pose, battery and
temperature, and a short MuJoCo simulation of the command (all set in the
config's `safety:` section). `estop()` reaches the driver at the bottom first,
from any thread, before each layer stops its own work. A program holds the
command stream with a lease, `robot.claim(name)`; a higher priority (teleop
takeover) preempts it, and a lease can carry a stricter safety envelope. A
velocity command that is not refreshed within `command_timeout_s` stops.
`hirobot view` shows a real robot's pose in MuJoCo from outside the stack,
opened read-only.

An LLM agent reaches a robot through `hirobot.mcp`, which is part of hiRobot
rather than a companion: `hirobot mcp <config>` serves one robot over MCP, and
the agent's tool calls become ordinary calls on the `Robot`. Only the `observe`
tools are on by default; `act`, `skill` and `episode` are opt-in, one
`send_actions` call carries at most `max_steps` actions (5 by default, 50 at
most) and is followed by a hold. Commands take a lease named `mcp` at the
lowest priority, so a teleop takeover preempts the agent, and they cross the
lease's envelope and the `SafetyGate` like any other caller's. See
[docs/mcp.md](mcp.md).

The companion projects use the same `Robot` from outside; hiRobot works on its
own and imports none of them. [hiWBC](https://github.com/humanoidintelligence/hiWBC) (whole-body control) registers a layer
(`layers: [{type: wbc, ...}]` in a config) that sits on the humanoid's body and
turns base velocity, motion clips and motion latents into balanced joint
targets every tick; the layer is itself a `Robot`, so callers above it do not
change. [hiVLA](https://github.com/humanoidintelligence/hiVLA) serves VLA models and can drive a robot itself: its
`run_episode` reads an `Observation`, asks the model for an action chunk and
sends it to the robot one `Action` at a time, in-process. [hiAgent](https://github.com/humanoidintelligence/hiAgent)
reaches robots only as an MCP client of `hirobot.mcp`; it can also hand the robot
to a VLA through hiVLA's MCP tools, whose chunks still go through hiRobot.
[hiTool](https://github.com/humanoidintelligence/hiTool) serves perception and planning models (segmentation,
detection, depth, grasp candidates) as MCP tools next to `hirobot.mcp`: an agent
passes it the images, depth and `camera_poses` it got from the robot, and gets back
3D targets to command. hiTool never moves the robot.

Core concepts:

| Concept | Responsibility |
| --- | --- |
| `Embodiment` | What a robot looks like to a policy: joints (by name, in the SDK's order), `floating_base`, end-effectors, cameras, microphones / speakers, `control_hz`. Built from a config (a device file or an `assembly:` tree). |
| `Observation` / `Action` / `ActionChunk` | Typed I/O. Joint space (universal) + optional base (humanoids) + optional task space (arms) + images. `ControlMode` selects joint, Cartesian, base velocity or motion targets; an `ActionChunk` is several predicted steps. |
| `Robot` | The contract every driver, simulator and wrapper implements: `connect` / `reset` / `get_observation` / `send_action` / `hold` / `set_gains` / `get_status` / `disconnect`, plus `action_modes` (the modes it accepts) and skills, `list_robot_skills` / `run_robot_skill` / `stop_robot_skill` (motions the robot's controller or a layer runs, started by name). Drivers implement `_send_action`; `send_action` runs the gate first. [Details](api.md#robot). |
| `SafetyGate` / `SafetyError` | Checks every action inside `send_action`: shape, DoF count and finiteness always; joint limits, step and tracking-error limits, battery and temperature, and a MuJoCo simulation check when configured. A refusal raises `SafetyError` (or clamps, with `clamp: true`). Set by the config's `safety:` section. [Details](api.md#safetygate). |
| `CommandArbiter` / `CommandLease` | `robot.claim(name, priority)` gives one program the command stream; others get `RobotBusyError`, a higher priority (`TAKEOVER` > `LAYER_SKILL` > `CALLER`) preempts. A lease can carry a stricter `envelope`; claims, preemptions and refusals are kept in an audit (`robot.command_events()`). With nobody holding a lease, every caller may command. [Details](api.md#command-arbiter). |
| `Layer` | Base class of a layer: a `Robot` wrapping the stack below (`inner`, public API only). It may offer layer skills (`run_layer_skill`). [Writing a layer](api.md#writing-a-layer). |
| `make_robot` / registries | Builds the stack from a config name or path. Drivers and layers are found by name in registries (`register_body`, `register_end_effector`, `register_camera`, `register_audio`, `register_layer`); packages add their own through the `hirobot.drivers` entry point. |
| `RobotAssembly` | The node `make_robot` builds from a config: it attaches devices (cameras, hands, audio) to a body, or, with child parts, drives several complete robots as one `Robot` in a shared frame. [Details](api.md#robotassembly). |
| `DofMap` / `Kinematics` | Reorder joint vectors by name between layouts; forward kinematics of an MJCF model. |

## Repository structure

<details open>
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
│       ├── end_effector/    # hands: unitree/sdk2_handcmd (Dex3-1), unitree/sdk2_motorcmds, inspire/sdkpy, robotiq/urcap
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
│   ├── architecture.md      # this page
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

What changed in each release is in [CHANGELOG.md](../CHANGELOG.md).
