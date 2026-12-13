# RoboParty RPO setup

English | [简体中文](./roboparty_rpo.zh-CN.md)

RPO (Roboto Origin, [RoboParty](https://github.com/Roboparty)) is a 23-joint
humanoid, about 1.2 m tall: 6 joints per leg, a waist yaw joint and 5 joints per
arm. hiRobot runs it in MuJoCo; it has no driver for the real robot.

## Status

- **Simulation:** `roboparty_rpo_mujoco`, on RoboParty's model
  ([Roboparty/rpo_description](https://github.com/Roboparty/rpo_description),
  CERN-OHL-W-2.0, commit `9634c8b`, the one RoboParty's training code pins).
  Checked with RoboParty's own walking policy driven through hiRobot.
  Over 5 s per command, it stands with at most
  1.5° of tilt. It walks at 0.48 m/s for a 0.5 m/s command and turns at
  +0.44 / −0.47 rad/s for ±0.5 rad/s, with at most 7.3° of tilt. Holding the
  default pose with PD alone, RPO tips forward and falls within about 1.5 s, in
  plain MuJoCo too.
- **Real robot:** no driver. RoboParty drives it over EtherCAT and CAN through its
  own ROS 2 stack ([Roboparty/roboto_origin](https://github.com/Roboparty/roboto_origin)).
  `roboparty_rpo` runs the model on the `toy` driver.

## 1. Prerequisites

`hirobot setup roboparty_rpo_mujoco --check` lists what this page asks for and what is still missing here; without `--check` it installs the Python parts ([Robot setup](README.md#general-workflow)).

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch roboparty_rpo    # rpo_description's MJCF, URDF and meshes, 31 MB
```

## 2. Run it

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("roboparty_rpo_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
home = obs.joint_pos.copy()                  # the default pose after reset()
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=home))
robot.disconnect()
```

Without a balancing controller sending a command every control period, RPO falls.
Plan on running one, such as a policy, from the first step.

## 3. Conventions

| | |
|---|---|
| Joints | The MJCF's motor order, RoboParty's motor order on the robot: `left_thigh_yaw`, `left_thigh_roll`, `left_thigh_pitch`, `left_knee`, `left_ankle_pitch`, `left_ankle_roll`, the same for the right leg, `torso` (waist yaw), then `arm_pitch`, `arm_roll`, `arm_yaw`, `elbow_pitch`, `elbow_yaw` for the left and the right arm |
| Policy order | RoboParty's policies use the Isaac Lab order, left and right interleaved (robolab `RPO_JOINT_ORDER`). Policy index `i` is hiRobot joint `usd2urdf[i]`, `usd2urdf = [0, 6, 12, 1, 7, 13, 18, 2, 8, 14, 19, 3, 9, 15, 20, 4, 10, 16, 21, 5, 11, 17, 22]` |
| Hip axes | Hip yaw and roll are tilted 30° in the sagittal plane (axes `[-0.5, 0, -0.866]` and `[0.866, 0, -0.5]`) |
| Ankles | Serial pitch and roll joints in the model; on the robot a two-motor linkage that RoboParty's deploy code maps to them |
| Control | 50 Hz, physics timestep 0.005 s (RoboParty's training: 4 physics steps per policy step) |
| Gains | RoboParty's walking policy's: hips kp 100, kd 3.3; knees and waist kp 150, kd 5; ankles kp 40, kd 2; shoulders kp 40, kd 2; elbow pitch kp 30, kd 1.5; elbow yaw kp 20, kd 1 |
| Default pose | Hip pitch −0.1, knees 0.3, ankle pitch −0.2, arm pitch 0.18, arm roll ±0.06, elbow pitch 0.78 rad, the rest 0 |
| Torque limits | Hips, knees and waist 120, ankles 54, arms 27 N·m |

The model is `rpo_hirobot.xml`, which is rpo_description's `rpo.xml` with its unused
height field and actuator sensors removed and each motor's control range stated as a
force range. The robot, floor, armature, joint friction and solver options are
unchanged; the dataset's `roboparty/SOURCE.md` lists every change.

`sim.ramp_seconds` is 0.02 s, a single control period, because a long gain ramp lets
RPO start to fall before a controller takes over.

## 4. Running RoboParty's walking policy

RoboParty ships trained policies in
[Roboparty/roboparty_inference](https://github.com/Roboparty/roboparty_inference)
(`robots/rpo/models/policy.onnx`, GPL-3.0); the dataset does not include them. To
run one through hiRobot, build its observation from `Observation` and send its
actions as below.

- One frame, 78 values, in policy order: base gyro (`base_angular_velocity`),
  gravity in the base frame (from `base_orientation`), the command `[vx, vy, wz]`,
  joint angles minus the default pose, joint velocities, the previous raw action.
- The policy reads the last 10 frames, oldest first, whole frames one after another
  (780 values). On the first step every frame is the current one.
- Actions: `default + 0.25 a` (rad) as POSITION targets, mapped back to hiRobot's
  order through `usd2urdf`.
