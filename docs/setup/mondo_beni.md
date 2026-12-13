# Mondo Robotics Beni setup

English | [简体中文](./mondo_beni.zh-CN.md)

Beni (LZ100 / LZ110, Mondo Robotics) is a two-wheeled, self-balancing legged
camera robot: a hip and a knee on each leg, a wheel at each foot, and a gimbal
(yaw and roll) carrying the camera. hiRobot runs the 8-joint model in MuJoCo, and
drives the real robot as a base with no joints.

## Status

- **Simulation:** `mondo_beni_mujoco`, on Open-Beni's model
  ([Mondo-Robotics/Open-Beni](https://github.com/Mondo-Robotics/Open-Beni), MIT,
  commit `4545b86`). Checked with Open-Beni's own trained policy driven through
  hiRobot: it stands for 10 s with at most 5° of
  tilt and drives forward on a velocity command. Holding the default pose with
  PD alone, Beni falls over.
- **Real robot:** `mondo_beni_real`, a base with no joints over the unofficial
  [nebi](https://github.com/lukaville/nebi) library (driver `mondo_nebi`). The
  robot's public interfaces (Mondo's Beni-SDK documentation, nebi) take only
  joystick-level commands and no joint targets; its firmware balances it. So
  the real robot takes `BASE_VELOCITY` and not the joint commands of the
  simulation. Checked against nebi's own simulator (`nebi.sim.MockNebiRobot`),
  not on a Beni yet. `mondo_beni` runs the
  8-joint model on the `toy` driver.

## 1. Prerequisites

`hirobot setup mondo_beni_real --check` lists what this page asks for and what is still missing here; without `--check` it installs the Python parts ([Robot setup](README.md#general-workflow)).

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch mondo_beni      # Open-Beni's MJCF, meshes and textures, 22 MB
```

## 2. Run it

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("mondo_beni_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
# One step of the default pose; the wheels follow a velocity target.
robot.send_action(Action(mode=ControlMode.POSITION,
                         joint_target=np.array([0.3, 0.3, 0.5, 0.5, 0, 0, 0, 0]),
                         joint_velocity=np.zeros(8)))
robot.disconnect()
```

Without a balancing controller sending a command every control period, Beni tips
over within a few seconds. Plan on running one, such as a policy, from the
first step.

## 3. Conventions

| | |
|---|---|
| Joints | `L1`, `R1` (hips), `L2`, `R2` (knees), `LW`, `RW` (wheels), `head_yaw_joint`, `head_roll_joint` (gimbal). The first seven are the order of Open-Beni's policy actions |
| Angles | With the MJCF's joint `ref` at 0, as Open-Beni trains with them. Default pose: hips 0.3 rad, knees 0.5 rad, the rest 0 |
| Control | 100 Hz, physics timestep 0.002 s (Open-Beni's training: decimation 5) |
| Gains | Open-Beni's training PD: hips and knees kp 0.5 N·m/rad, kd 0.02; wheels kp 0, kd 0.004; gimbal yaw kp 3, kd 0.05; gimbal roll kp 2, kd 0 |
| Wheels | kp 0, so a wheel follows `Action.joint_velocity` (rad/s); its position target does nothing |
| Torque limits | Hips 1.375, knees 4.6, wheels 0.6, gimbal yaw 0.1, gimbal roll 1.0 N·m |

The model is `beni_hirobot.xml`, which is Open-Beni's `beni.xml` with these changes:
one torque motor per joint (hiRobot computes the PD), joint `ref` 0, the training
motor armature and friction, the knee spring as a linear joint spring, and a floor.
The dataset's `mondo/SOURCE.md` lists every change. The knee spring is fitted at
the standing pose, so it differs from training far from it.

`sim.ramp_seconds` is 0.01 s, a single control period, because a long gain ramp lets
Beni start to fall before a controller takes over. As a result, a balancing controller
must send commands right after `reset()` returns, or Beni falls.

Each observation carries the head gyro in `extra["head_angular_velocity"]`: 3 values,
rad/s, in the head IMU's frame, read from the MJCF's `head_imu_gyro` sensor. The body
file asks for it with `model.sensors` (see the [API reference](../api.md)).

## 4. Running Open-Beni's policy

Open-Beni ships trained policies (`assets/models/policy.onnx`, a GRU with
512 hidden units). The dataset does not include them. To run one through
hiRobot, build its 40-value observation from `Observation` and send its seven
actions as below.

- Observation: base gyro (`base_angular_velocity`), gravity in the base frame
  (from `base_orientation`), the command `[vx, 0, wz]`, joint angles minus the
  default pose and joint velocities in the order the policy expects, the previous
  action, pose and gimbal commands, and the head gyro (`extra["head_angular_velocity"]`).
- Actions: hips and knees `default + 0.25 a` (rad), gimbal yaw `0.5 a` (rad) as
  POSITION targets, and the wheels `20 a` (rad/s) as `Action.joint_velocity`.

## 5. The real robot

`mondo_beni_real` drives Beni through [nebi](https://github.com/lukaville/nebi)
(`nebi-lib`, Apache-2.0), an unofficial library that is not affiliated with Mondo
Robotics. Supervise the robot while it runs.

```bash
pip install 'hirobot[beni]'          # nebi-lib; Python 3.10+
```

Join the robot's Wi-Fi (its access point answers on `192.168.7.1`, the default
`driver.host`) or connect USB-C (`192.168.123.1`). Pair once with nebi's own tools
as its README describes. Stand the robot up with the Mondo app or nebi:
the driver refuses to move a robot that is not balancing, and `reset()` does
not stand it up.

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("mondo_beni_real", overrides={"body": {"driver": {"type": "mondo_nebi"}}})
robot.connect()
robot.reset()
robot.send_action(Action(mode=ControlMode.BASE_VELOCITY,
                         base_velocity=np.array([0.2, 0.0, 0.0])))  # 0.2 m/s forward
robot.disconnect()
```

| | |
|---|---|
| Commands | `BASE_VELOCITY` `[vx, vy, wz]`: m/s and rad/s, body frame. `vy` must be 0. Resend at least every 0.3 s (`command_timeout_s`); after that the sticks are centred and Beni stops |
| Speed limit | The config's `safety.max_base_velocity` `[0.5, 0, 1.0]` clamps faster commands |
| Stick scale | `vx` goes out as `vx / max_speed` of full stick, `wz` as `wz / max_yaw_rate`, with the robot's `md_function.max_speed` and `max_yaw_rate` read on connect. This is the scale nebi's simulator uses; it is not checked on a Beni |
| Observation | `base_orientation` from pitch and roll (yaw 0: the status carries no heading); `base_linear_velocity` `[v, 0, 0]`, body frame; no position. `extra`: `gimbal_pitch` (rad), `body_height` (m), `posture`, `obstacle_distance` (m) |
| Status | `battery.soc`; `extra`: `charging`, `docked`, `posture` |
| `estop()` | Centres the sticks and toggles the joystick word's e-stop bit (nebi's `emergency_stop`); in nebi's simulator the robot folds. `reset()` clears the fault, not the fold |
