# SO-101 / SO-100 setup

English | [简体中文](./robotstudio_so101.zh-CN.md)

Driver: `feetech_sts` (`src/hirobot/drivers/body/feetech/sts/`). The Robot
Studio [SO-101](https://github.com/TheRobotStudio/SO-ARM100) and its
predecessor SO-100 are 5-joint arms with a one-servo gripper, six Feetech
STS3215 servos on one serial bus behind a USB adapter. The driver talks to the
servos with Feetech's
[`feetech-servo-sdk`](https://pypi.org/project/feetech-servo-sdk/) (module
`scservo_sdk`, protocol 0 at 1 Mbit/s), the SDK lerobot uses. It needs no
lerobot at run time.

| Arm | Config | Simulation |
| --- | --- | --- |
| SO-101 | `robotstudio_so101` | `robotstudio_so101_mujoco` |
| SO-100 | `robotstudio_so100` | `robotstudio_so100_mujoco` |

## Hardware status

Not run on a real arm yet. The driver is covered by tests against a fake
`scservo_sdk`. Joint signs and zero offsets come from the MuJoCo models
(see [section 3](#3-calibration-and-joint-angles)) and have not been checked on
hardware. Expect to correct them on the first real arm.

## 1. Prerequisites

`hirobot setup robotstudio_so101 --check` lists what this page asks for and what is still missing here; without `--check` it installs the Python parts ([Robot setup](README.md#general-workflow)).

```bash
pip install 'hirobot[feetech]'    # feetech-servo-sdk
```

The bus adapter shows up as a USB serial device, `/dev/ttyACM0` on Linux
(`/dev/tty.usbmodem...` on macOS). lerobot's `lerobot-find-port` tells which
one it is. On Linux, give your user access to it (`sudo usermod -aG dialout $USER`,
then log in again).

Servo IDs follow lerobot's `so_follower`: shoulder_pan 1, shoulder_lift 2,
elbow_flex 3, wrist_flex 4, wrist_roll 5, gripper 6. A kit assembled with
`lerobot-setup-motors` already has them.

## 2. Power-on and safety

- Power the arm (5 V for the SO-101 kit's STS3215 servos, 12 V for the 12 V
  variant). With torque off, the state after power-on and after this driver's
  `connect()`, the arm is limp; let it rest folded.
- Only one process may hold the serial port. Stop lerobot (teleoperation,
  recording) before running this driver.
- Reading never moves the arm: `connect()`, `get_observation()` and
  `get_status()` enable no torque and send no goal.
- The **first** `send_action` enables torque. To avoid a jump, the driver first
  writes each servo's measured position as its goal, then enables torque, so the
  arm holds where it is. It also sets the gripper's `Torque_Limit` to 500 (half,
  as lerobot does) so a closed gripper does not burn its servo. That register is
  RAM: a power cycle restores it. Make the first commanded target near the
  current pose anyway.
- The servos move to a goal at full speed. Send small steps (a few degrees per
  tick at 50 Hz), or set `safety.max_joint_step` in the robot config.
- `estop()` writes the measured positions as the goal, so a moving arm stops
  where it is and stays powered. It does not enable torque: a limp arm stays
  limp.
- The driver never writes EEPROM (IDs, limits, offsets).

## 3. Calibration and joint angles

hiRobot keeps no calibration file of its own. Calibrate the arm once with
lerobot, which writes the calibration into the servos' EEPROM:

```bash
lerobot-calibrate --robot.type=so101_follower --robot.port=/dev/ttyACM0 --robot.id=my_arm
```

(`so100_follower` for an SO-100.) It sets each servo's `Homing_Offset` from
the pose you hold the arm in, the middle of its travel, and stores the range
you move each joint through in `Min_Position_Limit` / `Max_Position_Limit`.
`connect()` reads them back and refuses an arm that was never calibrated (every
servo at the factory range 0..4095 with offset 0).

Joint angles are in radians, in the MuJoCo model's convention:

- **0 rad is the middle of each joint's calibrated range**, the pose lerobot
  reads as 0. On the SO-101 this is also the zero of the MJCF (TheRobotStudio's
  `so101_new_calib`), so `joint_signs` are all +1 and there are no offsets.
- **SO-100**: the Menagerie MJCF puts its zero elsewhere (the arm folded back),
  so the body config adds `zero_offsets` (Pitch −π/2, Elbow +π/2) and turns
  Rotation's sign. They were found by matching the SO-100 model's kinematics
  to the SO-101 model's.
- **Gripper**: `Observation.gripper["ee"]` / `Action.gripper["ee"]`, 0 at the
  gripper servo's `Min_Position_Limit` (closed) and 1 at its
  `Max_Position_Limit`. `gripper_close_tick` / `gripper_open_tick` override them.

If a joint turns the wrong way or sits at a constant offset on your arm, set
`joint_signs` / `zero_offsets` in your local config and report it.

To check that the servos still hold a lerobot calibration file, point the
driver at it. `connect()` then refuses an arm whose EEPROM disagrees with the file:

```yaml
defaults: [robotstudio_so101]
assembly:
  parts:
    body:
      overrides:
        driver:
          lerobot_calibration: ~/.cache/huggingface/lerobot/calibration/robots/so101_follower/my_arm.json
```

## 4. Observation and action

| Field | Contents |
| --- | --- |
| `joint_pos` | 5 joints (rad), shoulder_pan ... wrist_roll |
| `joint_vel` | 5 joints (rad/s), from `Present_Velocity` |
| `gripper["ee"]` | Opening in [0, 1] |
| `get_status()` | `joint_temperature` (°C), `joint_faults` (nonzero `Status` bits), `extra.voltage_v`, `extra.enabled` (torque per joint), `extra.calibration` (what the servos hold) |

Commands: `ControlMode.POSITION` with `joint_target` (5 values), `gripper`
(`{"ee": opening}`), or both. One sync read per observation, one sync write per
command.

## 5. Run it

Local config (keep the port out of shared configs):

```yaml
# my_so101.yaml
defaults: [robots/robotstudio_so101]
assembly:
  parts:
    body: {overrides: {driver: {type: feetech_sts, port: /dev/ttyACM0}}}
```

```python
from hirobot import Action, ControlMode, make_robot

robot = make_robot("my_so101.yaml")
robot.connect()
obs = robot.get_observation()
print(obs.joint_pos, obs.gripper)
robot.send_action(Action(mode=ControlMode.POSITION, joint_target=obs.joint_pos,
                         gripper={"ee": obs.gripper["ee"]}))
robot.disconnect()
```

The first `send_action` enables torque. Run it only when the arm is free to
hold its pose.

Without the arm, try the loop in MuJoCo (MuJoCo Menagerie's models; the
gripper does not move there):

```bash
pip install 'hirobot[sim,assets]'
hirobot assets fetch menagerie_robotstudio_so101     # menagerie_trs_so_arm100 for the SO-100
hirobot sim robotstudio_so101_mujoco
```

## Troubleshooting

- **`could not open /dev/ttyACM0`**: wrong device, no permission (`dialout`), or
  another process (lerobot) holds the port. Check with `fuser /dev/ttyACM0`.
- **`no answer from servo(s) [...]`**: the arm is unpowered, a servo cable is
  loose, or the IDs are not 1-6 (run `lerobot-setup-motors`).
- **`not calibrated`**: run `lerobot-calibrate` once (section 3).
- **A joint reads the wrong way or offset**: set `joint_signs` / `zero_offsets`
  (section 3).
