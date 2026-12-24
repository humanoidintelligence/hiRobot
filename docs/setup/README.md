# Robot setup

English | [简体中文](./README.zh-CN.md)

Steps for each supported robot, from power-on to sending the first command
through hiRobot. Each guide covers prerequisites (SDK, network), power-on and
safety, connection parameters, the minimal hiRobot loop, and common pitfalls.

> Before touching hardware, get the control loop running under `driver: toy`
> (see the Quick start in the main README) to confirm the embodiment and policy
> are wired correctly. Then switch `body.driver` in the config to the hardware
> driver.

## Supported robots

| Robot | Type | Driver | SDK | Config | Guide |
|---|---|---|---|---|---|
| Unitree G1 | humanoid, 29 DoF | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_g1` | [unitree.md](unitree.md) |
| Unitree H1-2 | humanoid, 27 DoF | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_h1_2` | [unitree.md](unitree.md) |
| Unitree H2 | humanoid, 31 DoF | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_h2` | [unitree.md](unitree.md) |
| Unitree H1 | humanoid, 19 DoF | `unitree_sdk2` | unitree_sdk2py (go) | `unitree_h1` | [unitree.md](unitree.md) |
| Unitree Go2 | quadruped, 12 DoF | `unitree_sdk2` | unitree_sdk2py (go) | `unitree_go2` (real robot not tested) | [unitree.md](unitree.md) |
| Fourier GR1T1 | humanoid, 32 DoF | `fourier_grx` | fourier-grx-client | `fourier_gr1t1` | [fourier.md](fourier.md) |
| Fourier GR1T2 | humanoid, 32 DoF | `fourier_grx` | fourier-grx-client | `fourier_gr1t2` | [fourier.md](fourier.md) |
| AgiBot G1 | dual arm on a wheeled base, 18 DoF | `agibot_gdk` | GDK topics (cosine_bus) | `agibot_g1` | [agibot_g1.md](agibot_g1.md) |
| AgiBot X1 | humanoid, 29 DoF | `ros2` | ROS 2 to AimRT | `agibot_x1` | [agibot_x1.md](agibot_x1.md) |
| Any ROS 2 robot | from its config | `ros2` | rclpy | your own body file | [ros2.md](ros2.md) |
| Franka FR3 | arm with gripper, 7 DoF, on a DROID station | `franka_droid` | zerorpc to a DROID robot server | `franka_fr3_droid` | [franka.md](franka.md) |
| UR5e | arm, 6 DoF | `ur_rtde` | ur_rtde | `ur_ur5e` | [ur.md](ur.md) |
| AgileX PiPER | arm with gripper, 6 DoF | `agilex_piper_sdk` | piper_sdk | `agilex_piper` | [agilex_piper.md](agilex_piper.md) |
| AgileX ALOHA | Tracer mobile base + dual PiPER arms with grippers + 3 cameras, 12 DoF | `agilex_pyagxarm`, `agilex_tracer_can` | pyAgxArm, python-can | `agilex_aloha` | [agilex_aloha.md](agilex_aloha.md) |
| Trossen WidowX 250S | arm with gripper, 6 DoF | `trossen_dynamixel` | dynamixel_sdk | `trossen_wx250s` | [trossen_wx250s.md](trossen_wx250s.md) |
| SO-101 / SO-100 | arm with gripper, 5 DoF | `feetech_sts` | feetech-servo-sdk | `robotstudio_so101`, `robotstudio_so100` | [robotstudio_so101.md](robotstudio_so101.md) |
| Mondo Beni | two-wheeled legged robot, base only (no joints) | `mondo_nebi` | nebi-lib (unofficial) | `mondo_beni_real` | [mondo_beni.md](mondo_beni.md) |

## General workflow

`hirobot setup <config>` does step 1 and checks step 2 for any built-in robot
config or your own YAML:

```bash
hirobot setup unitree_g1 --check      # report only; exit 1 if something required is missing
hirobot setup unitree_g1 --dry-run    # also list the commands an install would run
hirobot setup unitree_g1              # install (asks first; --yes to skip the question)
hirobot setup unitree_g1_mujoco       # a sim config: mujoco and the model files
hirobot setup unitree_g1 --all        # both: the real robot's SDKs and the simulation's
```

It reads each driver's `manifest.yaml` and installs into the Python that runs it:
hiRobot's extras and pip packages, SDKs that are a git checkout (cloned at a fixed
commit into `~/.local/share/hirobot/src`, `--src-dir` to change, then
`pip install -e`), and models (`hirobot assets fetch`). Things outside Python
(the `dialout` group, udev rules, an IP address on the robot's network, a CAN
interface, the CycloneDDS C library) are only checked: it prints the command to
run, often with `sudo`, and never runs it. The steps on the robot's side
(e-stop, teach pendant, calibration) are printed as a checklist. A config with a
`wbc` layer also runs hiWBC's setup when hiWBC is installed. `--json` prints the
report as JSON (`hirobot.setup.run()` returns the same dict). For a Unitree robot,
`--init FILE` then writes the local config like `hirobot init`.

1. **Install the SDK.** Every driver imports its vendor SDK **lazily**: the
   driver can be constructed and run in sim without it, and the SDK is only
   needed when `connect()` talks to hardware. Install the SDK listed in each
   guide. `connect()` first checks it against the driver's `manifest.yaml`
   (`src/hirobot/drivers/<part>/<vendor>/<sdk>/`): a missing SDK, or one older than
   the manifest's `minimum`, stops with the install command; one newer than any
   version listed under `verified` logs a warning and runs.
2. **Network and power-on.** See "Power-on and safety" in each guide.
3. **Set connection parameters.** Write a local config that starts with
   `defaults: [<robot>]` (the built-in config name, see `hirobot configs`) and
   set the driver name and connection parameters (network interface / IP /
   `server_ip`) under `body:`. These keys are passed to the driver constructor
   as-is. `hirobot info --config my_robot.yaml --resolved` shows the merged result.
4. **Run the minimal loop.** Open the robot with your config, read an
   observation and send the current joint positions back as a POSITION target
   (the loop is in the [Quick start](../../README.md#quick-start)). Each guide
   shows it for its robot.

> ⚠️ **Safety:** on first power-on a humanoid must be hung or supported. Start
> in damping mode, and always make the control stack's first step a ramp from
> the **measured** pose, never a jump to a target. Each driver's `reset()`
> already ramps, but someone must still stand by the e-stop.
