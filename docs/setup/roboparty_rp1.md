# RoboParty RP1 setup

English | [简体中文](./roboparty_rp1.zh-CN.md)

RP1 ([RoboParty](https://github.com/Roboparty)) is a humanoid, about 1.4 m tall.
hiRobot runs the 28-joint version in MuJoCo: 6 joints per leg, a waist roll and
yaw joint and 7 joints per arm. It has no driver for the real robot.

## Status

- **Simulation:** `roboparty_rp1_mujoco`, on RoboParty's model
  ([Roboparty/rp1_description](https://github.com/Roboparty/rp1_description),
  commit `93cf6cd`). Checked with RoboParty's own walking policy driven through
  hiRobot. Over 5 s per command, it stands with
  at most 0.7° of tilt. It walks at 0.43 m/s for a 0.5 m/s command and turns at
  +0.50 / −0.50 rad/s for ±0.5 rad/s, with at most 4.8° of tilt. Holding the
  default pose with PD alone, RP1 tips forward and falls within about 1.5 s, in
  plain MuJoCo too.
- **Real robot:** no driver. `roboparty_rp1` runs the model on the `toy` driver.

## 1. Prerequisites: the model, by hand

`hirobot setup roboparty_rp1_mujoco --check` lists what this page asks for and what is still missing here; without `--check` it installs the Python parts ([Robot setup](README.md#general-workflow)).

The model is not in the hirobot-assets dataset, and `hirobot assets fetch` does not
download it. rp1_description has no LICENSE file and GitHub reports no license for it.
RoboParty's `roboparty_description`, which includes it, says GPL-3.0 in its
`debian/copyright`. RoboParty's own guidance (`roboto_origin/LICENSES.md`) is not to
redistribute a file whose license cannot be identified. Check the terms yourself
before you use or share the model. To put it where the config looks:

```bash
pip install 'hirobot[sim]'
git clone https://github.com/Roboparty/rp1_description \
    ~/.cache/hirobot/assets/roboparty/rp1_description
git -C ~/.cache/hirobot/assets/roboparty/rp1_description checkout 93cf6cd
```

The clone is about 165 MB. The config reads `mjcf/rp1_flat.xml`, RoboParty's
28-joint `robot.xml` with a floor and a light, unchanged.

## 2. Run it

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("roboparty_rp1_mujoco")
robot.connect()
robot.reset()
obs = robot.get_observation()
home = obs.joint_pos.copy()                  # the default pose after reset()
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=home))
robot.disconnect()
```

Without a balancing controller sending a command every control period, RP1 falls.
Plan on running one, such as a policy, from the first step.

## 3. Conventions

| | |
|---|---|
| Joints | The MJCF's motor order, which is also RoboParty's policy order: `hip_pitch`, `hip_roll`, `hip_yaw`, `knee`, `ankle_pitch`, `ankle_roll` for the left then the right leg, `waist_roll`, `waist_yaw`, then `shoulder_pitch`, `shoulder_roll`, `shoulder_yaw`, `elbow`, `wrist_roll`, `wrist_yaw`, `wrist_pitch` for the left then the right arm (each name with the `left_` / `right_` prefix) |
| Signs | Several axes point along −y or −z, so left and right limits mirror: the left knee bends negative (limit [−2.83, 0.06]), the right knee positive |
| Ankles | Serial pitch and roll joints in the model; on the robot a two-motor linkage |
| Control | 50 Hz, physics timestep 0.005 s (RoboParty's training: 4 physics steps per policy step) |
| Gains | RoboParty's walking policy's: hip pitch, hip roll, knees and waist kp 120, kd 7.5; hip yaw and shoulder pitch kp 35, kd 2.5; ankles kp 25, kd 1.5; the other arm joints kp 12.5, kd 0.75 |
| Default pose | Hip pitch ∓0.1, knees ∓0.3, ankle pitch −0.2, shoulder pitch ±0.2, shoulder roll ±0.2, elbow ∓1.2 rad (left / right), the rest 0 |
| Torque limits | Hip pitch, hip roll, knees and waist 140; hip yaw and shoulder pitch 55; ankles 64; the other arm joints 32 N·m |

`sim.ramp_seconds` is 0.02 s, a single control period, because a long gain ramp lets
RP1 start to fall before a controller takes over.

## 4. Running RoboParty's walking policy

RoboParty ships trained policies in
[Roboparty/roboparty_inference](https://github.com/Roboparty/roboparty_inference)
(`robots/rp1/models/policy.onnx`, GPL-3.0). To run one through hiRobot, build its
observation from `Observation` and send its actions as below.

- One frame, 93 values, in hiRobot's joint order: base gyro (`base_angular_velocity`),
  gravity in the base frame (from `base_orientation`), the command `[vx, vy, wz]`,
  joint angles minus the default pose, joint velocities, the previous raw action.
- The policy reads the last 3 frames grouped by term: the 3 gyro readings oldest
  first, then the 3 gravity vectors, and so on (279 values). On the first step every
  frame is the current one.
- Actions: `default + 0.25 a` (rad) as POSITION targets, after clipping `a` to ±100.
