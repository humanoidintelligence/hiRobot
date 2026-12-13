# EngineAI PM01 and T800 setup

English | [简体中文](./engineai.zh-CN.md)

PM01 (the `pm01_edu` model, 24 joints, about 41 kg) and T800 (25 joints, about
85 kg) are EngineAI humanoids. hiRobot runs both in MuJoCo, on the models of
EngineAI's own SDK. It has no driver for the real robots.

## Status

- **Simulation:** `engineai_pm01_mujoco` and `engineai_t800_mujoco`, on the MJCFs of
  [engineai_robotics_native_sdk](https://github.com/engineai-robotics/engineai_robotics_native_sdk)
  (BSD-3-Clause, commit `6065bb2`). Checked with the AMP walking policies trained by
  [engineai_rl_lab](https://github.com/engineai-robotics/engineai_rl_lab)
  (commit `c53f7ec`), driven through hiRobot. Over
  5 s per command, neither robot fell, and tilt stayed under 7°:

  | Command | PM01 | T800 |
  | --- | --- | --- |
  | stand (0, 0, 0) | stands, tilt ≤ 6.4° | stands, tilt ≤ 3.9° |
  | vx 0.5 m/s | 0.35 m/s | 0.47 m/s |
  | vx 0.5 m/s, wz ±0.5 rad/s | 0.36 to 0.38 m/s, ±0.31 rad/s | 0.47 to 0.48 m/s, ±0.28 to 0.30 rad/s |
  | wz ±0.5 rad/s, vx 0 | stands, does not turn (±0.03 rad/s) | stands, does not turn (±0.02 rad/s) |

  Training samples vx from 0.5 to 0.8 m/s with wz from -0.6 to 0.6 rad/s, plus
  standing still, so turning in place is outside what the policies learned.
  PM01 walks slower than commanded. Part of the gap is the SDK model's joint
  damping (0.6) and friction (0.8 N·m), which training's PM01 does not have:
  without them PM01 walks 0.41 m/s at vx 0.5.
  The model keeps them, since they are EngineAI's.
- **Real robot:** no driver. `engineai_pm01` and `engineai_t800` run the same joints
  on the `toy` driver.

## 1. Prerequisites

`hirobot setup engineai_pm01 --check` lists what this page asks for and what is still missing here; without `--check` it installs the Python parts ([Robot setup](README.md#general-workflow)).

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch engineai_pm01   # the SDK's PM01 MJCF, URDF and meshes, 174 MB
hirobot assets fetch engineai_t800   # the same for T800, 62 MB
```

## 2. Run it

```python
import numpy as np
from hirobot import Action, ControlMode, make_robot

robot = make_robot("engineai_pm01_mujoco")
robot.connect()
robot.reset()                      # base at 0.82 m, joints at the default pose
home = robot.get_observation().joint_pos
robot.send_action(Action(mode=ControlMode.PD, joint_target=home))
robot.disconnect()
```

With PD alone at the default pose, the robot stands for a while but nothing keeps
it balanced. Walking needs a policy (section 4).

## 3. Conventions

| | PM01 | T800 |
|---|---|---|
| Joints | `J00_HIP_PITCH_L` ... `J23_HEAD_YAW`: left leg, right leg (6 each), `J12_WAIST_YAW`, left arm, right arm (5 each), head yaw | The same up to J22 (J12 is `J12_TORSO_YAW`), then `J23_HEAD_PITCH`, `J24_HEAD_YAW` |
| Joint order | The SDK's. The policies drive J00 to J22 in this order; the head joints are not in them | The same |
| Control | 100 Hz, physics timestep 0.002 s (training: `sim.dt` 0.002, decimation 5) | The same |
| Gains (kp / kd) | Hip pitch, knee 110 / 5; hip roll, yaw 70 / 3; ankles 30 / 0.3; waist 50 / 3; arms and head 50 / 0.3 | Hip pitch, knee 180 / 5; hip roll, yaw 100 / 3; ankles 40 / 0.3; torso 100 / 5; shoulder and elbow pitch 60 / 0.3, other arm joints 50 / 0.3; head 100 / 1 |
| Default pose | Hip pitch -0.06, knee 0.12, ankle pitch -0.06, shoulder roll ±0.15, elbow pitch -0.25 rad, the rest 0 | The same |
| Torque limits | Training's effort limits: hip pitch, roll, knee 164; hip yaw 61; ankles 54.9; the rest 61 N·m | The SDK motors': hip pitch, knee 415; hip roll 370; hip yaw, torso 222; ankles, shoulders, elbow pitch 160; elbow yaw, head 52 N·m |

The gains and the default pose are training's (`tasks/locomotion/amp/robots/pm01.py`
and `t800.py`); for PM01 they are also those of the SDK's deploy config
(`assets/config/pm01_edu/rl_lab/default.yaml`).

The model is `<robot>_hirobot.xml`, the SDK's MuJoCo scene (`assets/resource/pm01_edu.xml`,
`t800.xml`) in one file: its `<include>`s inlined and the SDK's floor merged in.
Nothing else changes, and it compiles to the same MuJoCo model as the SDK's scene.
The dataset's `engineai/SOURCE.md` says how it is made. The SDK's T800 has no joint
damping or friction; training adds some (0.005 to 0.15 N·m), the model does not.

`sim.ramp_seconds` is 0.01 s, one control period, so a walking policy takes over at
once after `reset()`.

## 4. Running engineai_rl_lab's walking policy

engineai_rl_lab's AMP velocity task (`AMP-Velocity-Flat-PM01-v0`, `...-T800-v0`)
trains a 4-layer MLP whose ONNX export includes its observation normaliser. The
dataset does not include policies. To run one through hiRobot, build its observation
from `Observation` and send its 23 actions as below.

- Observation (1128 values): the last 15 frames of joint angles minus the default
  pose (23), joint velocities (23), the previous action (23), the base gyro
  (`base_angular_velocity`, 3) and gravity in the base frame (from `base_orientation`,
  3), then the command `[vx, vy, wz]`. Each term's 15 frames come together, oldest
  first, term after term. No scaling. On the first step, fill the history with the
  first frame (as Isaac Lab and the SDK's `rl_lab_runner` do).
- Actions: joint target = default + scale × a for J00 to J22, sent as
  `ControlMode.PD` at the body's gains. Scales: hip pitch, knee and ankle pitch 0.5;
  the rest 0.2 (T800: shoulder yaw and elbow yaw 0.05). The head holds the default pose.

Send PD, not POSITION: neither training nor the SDK clips the target to the joint
range, and the policy aims past it (PM01's ankle pitch at times aims at 0.79 rad,
past its 0.72 rad limit). With `safety.joint_limit: embodiment` a POSITION target
out of range is refused; a PD target is a pull and is not range-checked.
