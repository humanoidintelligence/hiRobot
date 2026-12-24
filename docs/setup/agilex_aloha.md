# AgileX ALOHA setup

English | [简体中文](./agilex_aloha.zh-CN.md)

Drivers: `agilex_pyagxarm` (`src/hirobot/drivers/body/agilex/pyagxarm/`) for
the two 6-DoF PiPER arms with parallel grippers, `agilex_tracer_can`
(`src/hirobot/drivers/body/agilex/tracer_can/`) for the AgileX Tracer
differential-drive mobile base, and `orbbec_pyorbbecsdk` for the three Orbbec
Dabai DC1 RGB-D cameras (`front`, `left/wrist`, `right/wrist`). The arm driver
wraps AgileX's [`pyAgxArm`](https://github.com/agilexrobotics/pyAgxArm) SDK and
also supports other `pyAgxArm` arm models (`piper_h`, `piper_l`, `piper_x`,
`nero`).

## Hardware status

- **Dual PiPER arms + grippers + 3 Orbbec Dabai DC1 cameras (verified
  2026-12-23)** on a real AgileX ALOHA (Cobot Magic, firmware `S-V1.6-5`) with
  `pyAgxArm` 1.0.0 (`d90e234`) and `pyorbbecsdk` 1.x (`OrbbecSDK 1.10.16`,
  `numpy 1.26.4`):
  - **Zero-TX read-only connect:** `connect()`, `get_observation()`,
    `get_status()`, and `disconnect()` on both `can_left` and `can_right` sent
    zero CAN frames (TX packet delta `0 / 0`). All 12 joint angles, motor
    velocities and torques, flange poses (`left/ee`, `right/ee`), gripper
    openings, temperatures (34–53 °C), bus voltage (23.0 V), and enable states
    read back cleanly.
  - **Dual-arm POSITION moves & grippers (`speed_percent=15`):** solo left lift
    (+92.3 mm Z, 93.1 mm total; MuJoCo rehearsal predicted 93.3 mm), solo right
    lift (+87.7 mm Z, 88.6 mm total; rehearsal 88.3 mm), and simultaneous
    dual-arm lift/return (peak tracking error 0.15°–0.19° at lift). Both
    parallel grippers opened and closed independently and together (`0.5`,
    `0.9`, `0.05`).
  - **Mid-motion target replacement & `estop()`:** replacing a target mid-move
    converged smoothly (0.071° error, `NORMAL`, `err_code=0`). Triggering
    `robot.estop()` mid-move stopped both arms immediately in place (0.062°
    drift over 1.0 s) while staying powered (`enabled=[True]*6`, no damped
    sinking), blocked subsequent `send_action` calls with `RobotFaultError`,
    and recovered cleanly after `robot.reset()`. Abnormal `_estop()` failure
    paths (missing or partially missing CAN joint sub-frames, stale joint
    sub-frames, or non-finite values refusing `move_j` and raising
    `RuntimeError` while keeping the fault state) are covered by fake-SDK unit
    tests.
  - **Dual arms + 3 Orbbec Dabai DC1 concurrent:** through `make_robot`, both
    arms and all three cameras (`front`, `left/wrist`, `right/wrist`, selected
    by USB `uid`, 640×480 RGB + hardware-aligned depth) streamed concurrently
    for 30 s at **29.90 / 29.96 / 29.90 fps** with zero CAN TX frames and no
    device contention.
- **AgileX Tracer mobile base (`agilex_tracer_can`, verified 2026-12-23)** on
  the same AgileX ALOHA (Tracer 2.0 over SocketCAN `can0` @ 500 kbit/s,
  `python-can 4.7.0`, CAN Protocol V2):
  - **Zero-TX read-only connect:** `connect()`, `get_observation()`,
    `get_status()`, `hold()`, and `disconnect()` with `read_only=True` sent
    zero CAN frames (TX packet delta `0`) and refused `send_action` with
    `RuntimeError`. Decoded `0x211`/`0x221`/`0x251`/`0x252`/`0x261`/`0x262`/
    `0x311`/`0x361` cleanly (battery 25.69 V / 10% SOC / 25.9 °C / 99% SOH,
    driver temps 32–33 °C, wheel RPMs and odometry); full `robots/agilex_aloha`
    assembly also connected cleanly on `can0`.
  - **Velocity control, differential constraint & odometry:** rejected non-zero
    `vy` and speeds exceeding `max_linear_vel` / `max_angular_vel` before
    sending any frame. Reverse (`-0.08 m/s`, measured `-0.0799 m/s`,
    `dx=-0.0927 m`, CAN `0x311` `-92/-94 mm`), forward (`+0.08 m/s`, measured
    `+0.0802 m/s`, `dx=+0.0682 m`, `0x311` `+68/+69 mm`), and in-place CCW/CW
    turns (`±0.25 rad/s`, `dyaw=+15.36° / -15.36°`, `0x311` `±70 mm`) tracked
    accurately with planar unit quaternion `[0, 0, sin(yaw/2), cos(yaw/2)]` and
    confirmed `0x251`/`0x261` = right wheel, `0x252`/`0x262` = left wheel.
  - **Watchdog & mid-motion `estop()`:** stopping commands at `-0.08 m/s`
    triggered `CommandWatchdog` (`command_timeout_s=0.30`) and halted the base
    to `0.0000 m/s` within `~0.30 s`. Calling `robot.estop()` mid-motion
    stopped immediately (`0.34 mm` drift over `0.50 s`), blocked subsequent
    `send_action` calls with `RobotFaultError`, and recovered cleanly after
    `robot.reset()`.
- **Whole-robot joint verification (`robots/agilex_aloha`, verified 2026-12-24)**
  connecting `can0` (Tracer), `can_left`/`can_right` (dual PiPER arms), and
  three Orbbec Dabai DC1 cameras simultaneously:
  - **3-bus zero-TX read-only connect & `SafetyGate`:** `can0`, `can_left`, and
    `can_right` all recorded zero TX packets (`0 / 0 / 0`); merged
    `get_status()` reported base battery (`100.0% SOC / 26.54 V`), wheel driver
    temperatures, and per-arm states with no key collisions; `SafetyGate`
    rejected an out-of-limit arm target (`left/joint2 = -0.500 rad`) with
    `SafetyError` before sending any frame.
  - **Simultaneous base + dual-arm + gripper motion:** single
    `Action(parts={"base": ..., "left": ..., "right": ...})` ticks drove reverse
    (`-0.08 m/s` to `x=-0.0931 m`) + dual-arm lift (tracking error `0.031°` /
    `0.029°`), in-place CCW/CW turns (`+8.20°` → `+0.04°`) + dual grippers
    (`0.50` / `0.05`), and bounded return (`x=-0.0291 m`, arm return error
    `0.078°` / `0.035°`) with zero CAN errors.
  - **Mid-motion whole-robot `estop()` & `reset()`:** triggering `robot.estop()`
    while both the base (`-0.075 m/s`) and both arms were moving halted the base
    to `0.0000 m/s` (`0.18 mm` drift over `1.0 s`), held both arms powered in
    place (`enabled=[True]*6` on both sides, no damped sinking), blocked further
    commands with `RobotFaultError`, and recovered cleanly after `robot.reset()`
    (return error `0.143°` / `0.031°`, zero fault codes).
- **Simulation status (`Sim ⌛`):** whole-robot MuJoCo simulation is not yet
  included because no redistributable open-license Tracer/ALOHA chassis MJCF
  asset is available. For dual-arm trajectory rehearsal without the mobile base,
  use the built-in `agilex_piper_dual_mujoco` config (MuJoCo Menagerie PiPER).

## 1. Prerequisites

`hirobot setup agilex_aloha --check` lists what is installed and what is still
missing; without `--check` it clones and installs `pyAgxArm` at the pinned
commit and checks `python-can` ([Robot setup](README.md#general-workflow)).

```bash
hirobot setup agilex_aloha --check
sudo apt install can-utils       # candump, to inspect CAN traffic
```

The robot uses three SocketCAN buses:

- **Tracer mobile base (`can0`, 500 kbit/s):** AgileX CAN Protocol V2
  (`0x211` system state, `0x221` motion state, `0x251`/`0x252`/`0x261`/`0x262`
  actuators, `0x311` odometry; commands on `0x421` and `0x111`).
- **Left and right PiPER arms (`can_left`, `can_right`, 1 Mbit/s):** bind them
  to persistent names by USB port using AgileX's `can_activate.sh` or
  `can_config.sh`.

Verify all buses are up:

```bash
ip -details -br link show can0 can_left can_right
candump can0 -n 5                # 0x211 (system state), 0x221 (motion state)
candump can_left -n 5            # 0x2A1..0x2A8 (state) and 0x251..0x256 (motors)
```

For the three Orbbec Dabai DC1 cameras, see
[section 6](#6-three-orbbec-dabai-dc1-cameras) (requires `pyorbbecsdk` 1.x with
`numpy<2` and `opencv-python<4.12`).

## 2. Power-on and safety

- Keep the station's physical emergency-stop button within reach and clear both
  the floor around the Tracer base and the dual-arm workspace.
- **Disconnect teleop leader arms / stop ROS nodes:** if your ALOHA rig has
  teleoperation leader arms or running ROS nodes (`piper_start_ms_node`,
  `tracer_base_node`, `astra_camera_node`), disconnect the leader arms and stop
  those processes before sending commands or opening cameras.
- Both `agilex_pyagxarm` and `agilex_tracer_can` send **zero CAN frames** on
  `connect()` and `get_observation()`, so you can always inspect joint order,
  left/right mapping, battery voltage, and temperatures safely before moving.
- **Arms:** motors are enabled (`enable(255)`) automatically on the first
  command, not on `connect()`. Start with low speed (`speed_percent: 15`–`20`)
  and rehearse moves in MuJoCo first: for dual-arm rehearsal on
  `agilex_piper_dual_mujoco`, initialize each arm's simulation view separately
  via `sim_view(sim.parts["left"]).set_state(q_left, dq_left)` and
  `sim_view(sim.parts["right"]).set_state(q_right, dq_right)`
  (`examples/rehearse_in_sim.py` calls `sim_view()` on a single-body robot and
  does not apply directly to a multi-part assembly; for single-arm rehearsal
  use `agilex_piper_mujoco`).
  `robots/agilex_aloha` (and `examples/agilex_aloha_real.yaml`) enables
  `SafetyGate` with `joint_limit: embodiment` (`clamp: false`) and
  `gripper_range: [0, 1]`, preserving raw joint feedback in `get_observation()`
  while rejecting out-of-range joint targets beyond `SafetyGate`'s
  `RANGE_TOLERANCE` (`0.05 rad` ≈ `2.86°`) with `SafetyError`. `estop()` sends
  `move_j` to the currently measured joint angles only when every CAN joint
  sub-frame (`joint_12`, `joint_34`, `joint_56`, plus `joint_7` on Nero) is
  present and fresh (`feedback_stale_s: 0.5`) so both arms hold their position
  while staying powered; it intentionally avoids `electronic_emergency_stop()` /
  `reset()`, which let the arms sink under damping. If any joint sub-frame is
  missing, stale, inconsistent across before/after reads, or non-finite,
  `_estop()` refuses to send `move_j` and raises `RuntimeError` while the robot
  remains in the fault state. (If a future `pyAgxArm` build omits `_parser`,
  the driver logs a warning and falls back to the aggregated
  `get_joint_angles().timestamp`.)
- **Tracer base:** `agilex_tracer_can` switches to CAN control (`0x421`) only
  on the first `BASE_VELOCITY` command, rejects non-zero sideways speed (`vy`),
  enforces `max_linear_vel` / `max_angular_vel`, and arms a `CommandWatchdog`
  (`command_timeout_s: 0.3`) that sends a zero-velocity stop frame if commands
  stop arriving. Elevate the wheels off the ground before your first real-base
  motion test.

## 3. Configuration

`robots/agilex_aloha` is a floating assembly whose node frame is the Tracer
base (`body/agilex/tracer`):

- `base`: `body/agilex/tracer` (0 joints, `floating_base: true`,
  `BASE_VELOCITY` + odometry)
- `left`: `body/agilex/piper_pyagxarm` + wrist Dabai DC1, mounted on
  `base.left_arm_mount`
- `right`: `body/agilex/piper_pyagxarm` + wrist Dabai DC1, mounted on
  `base.right_arm_mount`
- `front`: rig-mounted Dabai DC1, mounted on `base.front_camera_mount`

All bodies default to the `toy` driver so the built-in config runs offline
without hardware. Copy
[`examples/agilex_aloha_real.yaml`](../../examples/agilex_aloha_real.yaml) and
fill in your SocketCAN interfaces and camera USB `uid`s:

```yaml
defaults: [robots/agilex_aloha]

assembly:
  parts:
    base: {overrides: {driver: {type: agilex_tracer_can, can: can0, bitrate: 500000}}}
    left:
      assembly:
        parts:
          body: {overrides: {driver: {type: agilex_pyagxarm, robot: piper, can: can_left, speed_percent: 20}}}
          wrist: {overrides: {driver: {uid: "<left-wrist-usb-uid>"}}}
    right:
      assembly:
        parts:
          body: {overrides: {driver: {type: agilex_pyagxarm, robot: piper, can: can_right, speed_percent: 20}}}
          wrist: {overrides: {driver: {uid: "<right-wrist-usb-uid>"}}}
    front: {overrides: {driver: {uid: "<front-usb-uid>"}}}
```

To run arms-only without a powered Tracer base, omit the `base:` override (it
stays on the offline `toy` base driver).

The built-in mounts on `body/agilex/tracer.yaml` use
nominal AgileX ALOHA (Cobot Magic) frame geometry: arm deck at `z = 0.72 m`,
arm bases at `x = 0.18 m`, `y = ±0.25 m` (0.50 m spacing); front camera 0.05 m
behind the base line (`x = 0.13 m`), 0.50 m above the deck (`z = 1.22 m`),
pitched 50° down; nominal flange wrist mount. Override `placement:` in a local
config if you need calibrated extrinsics.

Driver arguments for `agilex_pyagxarm`:

| Argument | Default | Meaning |
| --- | --- | --- |
| `robot` | `"piper"` | `pyAgxArm` arm model (`piper`, `piper_h`, `piper_l`, `piper_x`, `nero`) |
| `firmware_version` | `"default"` | `pyAgxArm` firmware profile (`default`, `v183`, `v188`, `v189` for PiPER; passed to upstream `firmeware_version`) |
| `can` | `"can0"` | CAN channel name (`can_left`, `can_right`, ...) |
| `interface` | `"socketcan"` | `python-can` interface backend |
| `bitrate` | `1000000` | CAN bus bitrate (bit/s) |
| `speed_percent` | `30` | Speed of `move_j` commands, 1–100 % |
| `gripper` | `true` | Initialize and control `agx_gripper` on the same bus |
| `gripper_max_m` | `0.07` | Opening width (m) corresponding to `Action.gripper = 1.0` |
| `gripper_effort_n` | `1.0` | Gripping force (N, 0–5) |
| `feedback_timeout_s` | `2.0` | Timeout waiting for the first joint feedback in `connect()` |
| `feedback_stale_s` | `0.5` | Max age (s) of joint feedback accepted by `_estop()` before refusing `move_j` and raising `RuntimeError` |

Driver arguments for `agilex_tracer_can`:

| Argument | Default | Meaning |
| --- | --- | --- |
| `can` | `"can0"` | SocketCAN interface name for the Tracer base |
| `interface` | `"socketcan"` | `python-can` interface backend |
| `bitrate` | `500000` | CAN bus bitrate (bit/s; Tracer V2 is 500 kbit/s) |
| `max_linear_vel` | `1.5` | Maximum allowed `|vx|` (m/s) |
| `max_angular_vel` | `1.0` | Maximum allowed `|wz|` (rad/s) |
| `command_timeout_s` | `0.3` | Watchdog timeout (s) before sending a zero-velocity stop frame (`None` disables) |
| `feedback_timeout_s` | `2.0` | Timeout waiting for the first `0x211` / `0x221` state frame in `connect()` |
| `read_only` | `false` | Read feedback only; refuse any motion command |

## 4. Observation and action

All arm and base feedback is decoded directly in SI units:

| Field | Keys / Shape | Units |
| --- | --- | --- |
| `joint_pos` | 12 (`left/joint1..6`, `right/joint1..6`) | rad |
| `joint_vel` | 12 | rad/s |
| `joint_torque` | 12 | N·m |
| `base_position` / `base_orientation` | 3 / 4 (`[qx, qy, qz, qw]`), `base_frame="odom"` | m / unit quat |
| `base_linear_velocity` / `base_angular_velocity` | `[vx, 0, 0]` / `[0, 0, wz]` | m/s, rad/s |
| `ee_poses` | `"left/ee"`, `"right/ee"` (7-vector each) | m + `[qx, qy, qz, qw]` in the base frame |
| `gripper` | `"left/ee"`, `"right/ee"` | `0.0` closed .. `1.0` open (`gripper_max_m`) |
| `images` / `depth` | `"left/wrist"`, `"right/wrist"`, `"front"` | `uint8` RGB `(480, 640, 3)` / `float32` depth (m) |
| `get_status()` | `battery`, `joint_temperature`, `board_temperature`, `extra` | V, °C, wheel RPM/odometry, arm `enabled`, `fps`, `ctrl_mode`, `arm_status`, `err_code` |

On the real robot (`robots/agilex_aloha`), command the arms with
`ControlMode.POSITION` (12-element `joint_target` and/or `gripper`) and the
base with `ControlMode.BASE_VELOCITY` (`base_velocity=[vx, 0, wz]`), either
separately or together via `Action(parts={"base": ..., "left": ..., "right": ...})`.

## 5. Minimal read-only check and dual-arm rehearsal

First, run a **read-only** check that connects to the base, both arms, and all
three cameras without sending any motion command (`get_observation()` preserves
raw measured angles so you can inspect them against `position_limit` before
enabling motion):

```python
from hirobot import make_robot

robot = make_robot("examples/agilex_aloha_real.yaml")
robot.connect()
obs = robot.get_observation()
status = robot.get_status()
print("joint_pos (rad):", obs.joint_pos)
print("ee_poses:", {k: v[:3].round(4) for k, v in obs.ee_poses.items()})
print("cameras:", list(obs.images), "fault:", status.fault)
robot.disconnect()
```

Once the read-only check confirms all joints are within their expected limits
(avoid blindly clipping a large out-of-range offset and calling it a hold,
since clipping shifts the target away from the arm's actual pose), send
explicit in-range targets; `SafetyGate` rejects out-of-range targets beyond
`RANGE_TOLERANCE` (`0.05 rad` ≈ `2.86°`) with `SafetyError`.

Whole-robot MuJoCo simulation is not yet shipped (`body/agilex/tracer` has no
redistributable chassis MJCF model). To rehearse dual-PiPER arm trajectories in
MuJoCo without hardware, use the built-in `agilex_piper_dual_mujoco` config
(MuJoCo Menagerie `agilex_piper`); when seeding simulation from measured real
poses, call `sim_view(sim.parts["left"]).set_state(q_left, dq_left)` and
`sim_view(sim.parts["right"]).set_state(q_right, dq_right)` on the two child
views separately:

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch menagerie_agilex_piper
hirobot sim agilex_piper_dual_mujoco
```

## 6. Three Orbbec Dabai DC1 cameras

Dabai DC1 cameras enumerate only with the **1.x** Python bindings
([`orbbec/pyorbbecsdk`](https://github.com/orbbec/pyorbbecsdk) `main` branch,
OrbbecSDK 1.10.x), not `pyorbbecsdk2`. Build from source into a local
`install/lib` directory, add it to `PYTHONPATH`, and run with `numpy<2` and
`opencv-python<4.12` (see [agilex_piper.md](agilex_piper.md#6-orbbec-camera)).

Because Dabai DC1 reports an empty serial number in `DeviceList`, always select
each of the three cameras by USB `uid` rather than `serial`:

```bash
PYTHONPATH=/path/to/pyorbbecsdk/install/lib python -c "
import pyorbbecsdk as ob
devs = ob.Context().query_devices()
for i in range(devs.get_count()):
    print(i, devs.get_device_uid_by_index(i))
"
```

At 640×480 @ 30 fps with `align: hw` (default), all three cameras stream colour
and aligned depth concurrently at ~30 fps each. Stop any other process using
the cameras (such as ROS `astra_camera_node`) before starting hiRobot.

## 7. Common pitfalls

- **`no AgileX Tracer CAN feedback on can0`**: the Tracer chassis is powered
  off, `can0` is down, or its bitrate is not 500 kbit/s. Check
  `ip -details link show can0` and `candump can0`.
- **`no AgileX piper joint feedback on can_left`**: the SocketCAN interface is
  down, at the wrong bitrate (must be 1 Mbit/s), or the arm is unpowered.
  Check `ip -details link show can_left` and `candump can_left`.
- **Parked joints outside URDF limits:** a powered PiPER arm at rest can report
  small offsets past its URDF stop (e.g., `joint2` around `-2°`, `joint3`
  around `+1°`), or larger excursions if manually positioned past a soft limit.
  `robots/agilex_aloha` enables `safety.joint_limit: embodiment` (`clamp: false`)
  by default: `get_observation()` always preserves the true measured angles,
  `SafetyGate` tolerates small mechanical rest slack within `RANGE_TOLERANCE`
  (`0.05 rad` ≈ `2.86°`), and targets further outside the limits are rejected
  with `SafetyError`. Inspect the raw angles with the read-only check in
  [section 5](#5-minimal-read-only-check-and-dual-arm-rehearsal) first, and verify
  any joint far past its limit physically before commanding motion rather than
  blindly clipping it into a hold target.
- **Wrong arm moved:** verify `can_left` / `can_right` with a read-only run
  before commanding; check `ee_poses["left/ee"]` (`y > 0`) and
  `ee_poses["right/ee"]` (`y < 0`).
- **MJPEG decode error or camera busy:** ensure `numpy<2` and
  `opencv-python<4.12` with `pyorbbecsdk` 1.x, and stop any running
  `astra_camera_node` processes.
