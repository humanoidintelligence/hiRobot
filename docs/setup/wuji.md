# Wuji Hand setup

English | [简体中文](./wuji.zh-CN.md)

Driver: `wuji_sdk` (`src/hirobot/drivers/end_effector/wuji/wuji_sdk/`). The Wuji Hand (first
generation) is a 20-joint hand (five fingers, four joints each, thumb first), on USB, driven
through Wuji's `wuji-sdk`. hiRobot treats it as an end effector on the `joints` interface, so
it rides on a body: the arm or humanoid it is mounted on.

| Hand | End-effector config | Whole robot |
| --- | --- | --- |
| left | `end_effector/wuji/hand_left` | `ur_ur5e_wuji_left` (UR5e arm), `ur_ur5e_wuji_left_mujoco` (same in MuJoCo) |
| right | `end_effector/wuji/hand_right` | `ur_ur5e_wuji` (UR5e arm), `ur_ur5e_wuji_mujoco` (same in MuJoCo) |

## Hardware status

**Not run on a hand.** The driver was written from the SDK's type stubs
(`wuji_sdk/__init__.pyi`, version 2026.12.7) and passes the hand contract against a fake SDK.
Try each step with the hand free of any object first.

What the first run on a real hand has to settle:

- what `handedness_name()` returns for your hand (the SDK documents `"Right"`, `"Left"` or
  `"Unknown"`; the driver compares it, lower-cased, with `side`);
- that `read_joint_state()` returns positions in the order the configs name them
  (`finger1..5` x `joint1..4`, the order the SDK documents);
- whether the default current limit (1.5 A on every motor) and the 5 Hz low-pass on the
  targets suit your task.

## 1. The SDK

```bash
pip install 'hirobot[wuji]'
```

This installs [`wuji-sdk`](https://pypi.org/project/wuji-sdk/) (MIT, 2026.12.7 or later).
It replaces Wuji's `wujihandpy`, which is archived upstream.

`hirobot setup ur_ur5e_wuji --check` lists what is missing here.

## 2. The hand on USB

Power the hand from its own supply and plug its USB cable into this computer. It shows up as
USB device `0483:2000`:

```bash
lsusb -d 0483:2000
```

To open it without `sudo`, add the udev rule from Wuji's `wujihandpy` README:

```bash
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="0483", MODE="0666"' | \
  sudo tee /etc/udev/rules.d/95-wujihand.rules && \
  sudo udevadm control --reload-rules && sudo udevadm trigger
```

The driver finds the hand of its `side`; exactly one such hand must be plugged in. With two
hands of one side, set `driver.serial` to the hand's USB serial number (`iSerial` in
`lsusb -v -d 0483:2000`). The hand's reported side must then still match `side`.

## 3. Use it

On a UR5e (`ur_rtde` arm, hand over USB):

```python
from hirobot import make_robot

robot = make_robot("ur_ur5e_wuji", overrides={
    "body": {"driver": {"type": "ur_rtde", "ip": "192.168.1.102"}}})
```

Joints 0-5 are the arm, joints 6-25 the fingers, radians. A target outside a joint's
`position_limit` (the ranges of Wuji's MJCF) is clipped; a NaN is refused.

What the driver does with the hand:

- **Connect** reads the joint positions once. It does not power the motors or send a target,
  so connecting never moves the hand. With `read_only: true` it stops there.
- **First command** (or `reset()`): sets the current limit on every motor, opens the SDK's
  realtime controller with a low-pass filter on the targets, sets the target to the measured
  pose, and only then powers the motors. The hand does not jump when it powers up.
- **Damp, e-stop, disconnect**: close the controller and power the motors off. The fingers
  go limp.

The hand runs its own position loop, so `kp` / `kd` are not sent. State: `q` is the measured
position; `dq` is 0 (the SDK reports no velocity); `tau` is NaN, since the SDK reports motor
current in amps, not torque. The currents are in `extra["effort_a"]`.

`ur_ur5e_wuji_left` is the same with the left hand (its hand part is `left_hand`). For
another body, write a robot config of your own:

```yaml
assembly:
  name: my-arm-wuji
  parts:
    body: {from: body/ur/ur5e}
    hand: {from: end_effector/wuji/hand_left}
  placement:
    hand: {on: body.flange}
```

Driver options: `serial`, `cutoff_hz` (5, the low-pass cut-off on the targets),
`effort_limit_a` (1.5; `null` keeps the hand's own limit), `connect_timeout_ms` (3000),
`stale_s` (0.5), `read_only`.

The palm sits on the flange face: an adapter plate between hand and flange is not modelled.

## Simulation

```bash
hirobot assets fetch wuji_hand
hirobot sim ur_ur5e_wuji_mujoco          # right hand
hirobot sim ur_ur5e_wuji_left_mujoco     # left hand
```

`wuji_hand` is Wuji's [`wuji-description`](https://github.com/wuji-technology/wuji-description)
(MIT, first-generation hand, both sides) plus a UR5e model with each hand attached,
`wuji/hirobot/ur5e_wuji_right.xml` and `ur5e_wuji_left.xml`; fetching it also fetches the MuJoCo Menagerie UR5e. The
fingers are joints of that model, so the hand driver does not run in simulation. Finger gains
come from the position actuators of Wuji's `right.xml` and `left.xml`, which have the same
gains.
