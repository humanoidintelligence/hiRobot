# Sharpa Wave hand setup

English | [简体中文](./sharpa.zh-CN.md)

Driver: `sharpa_wave_sdk` (`src/hirobot/drivers/end_effector/sharpa/wave_sdk/`). The Sharpa
Wave is a 22-joint hand (thumb 5, index / middle / ring 4 each, pinky 5), on Ethernet, driven
through Sharpa's own Wave SDK. hiRobot treats it as an end effector on the `joints`
interface, so it rides on a body: the arm or humanoid it is mounted on.

| Hand | End-effector config | Whole robot |
| --- | --- | --- |
| left | `end_effector/sharpa/wave_left` | `ur_ur5e_sharpa_left` (UR5e arm), `ur_ur5e_sharpa_left_mujoco` (same in MuJoCo) |
| right | `end_effector/sharpa/wave_right` | `ur_ur5e_sharpa` (UR5e arm), `ur_ur5e_sharpa_mujoco` (same in MuJoCo) |

## Hardware status

**Not run on a hand.** The driver was written from Sharpa's published code
(`sharpa-vision-retargeting-sdk`, and a ROS node that wraps `SharpaWaveManager`), and passes
the hand contract against a fake SDK. The first run on a real hand has to settle whether `start()` moves the hand,
what `stop()` leaves it doing, and whether reading works without `start()` (`read_only` relies on it).
Try each step at the lowest speed first.

## 1. The SDK

The SDK is a compiled `sharpa` Python module, closed source and not on PyPI. Install Sharpa's
Wave application (the `.deb` on <https://github.com/sharpa-robotics/sharpa-wave/releases>);
it puts the SDK in `/opt/sharpa-wave-sdk/python`. The driver adds that folder to `sys.path`
when `sharpa` is not importable; to use another folder, set `driver.sdk_path`.

`hirobot setup ur_ur5e_sharpa --check` lists what is missing here.

## 2. The hand on the network

Connect the hand over Ethernet and check that the Sharpa Wave application sees it before
starting hiRobot. The driver finds the hand of its `side` by discovery; with several hands of
one side, set `driver.serial`.

## 3. Use it

On a UR5e (`ur_rtde` arm, hand over the Wave SDK):

```python
from hirobot import make_robot

robot = make_robot("ur_ur5e_sharpa", overrides={
    "body": {"driver": {"type": "ur_rtde", "ip": "192.168.1.102"}}})
```

Joints 0-5 are the arm, joints 6-27 the fingers, radians, in the order of the SDK's 22-value
vector. A target outside the firmware soft limit (`position_limit` in the hand's config) is
clipped; a NaN is refused. The firmware also narrows each `*_AA` joint by its neighbouring
flexion joint; the SDK applies that and hiRobot does not.

`ur_ur5e_sharpa_left` is the same with the left hand. For another body, write a robot
config of your own:

```yaml
assembly:
  name: my-arm-sharpa
  parts:
    body: {from: body/ur/ur5e}
    hand: {from: end_effector/sharpa/wave_left}
  placement:
    hand: {on: body.flange}
```

Driver options: `serial`, `sdk_path`, `speed_coeff` (0.3) and `current_coeff` (0.6), the
values Sharpa's examples use, `interpolate` (true), `discovery_timeout_s` (5). `read_only`
connects without setting a control mode, starting the hand or sending anything.

An e-stop stops further commands. The hand has no documented passive mode, so it keeps its
last target.

## Simulation

```bash
hirobot assets fetch menagerie_sharpa_wave
hirobot sim ur_ur5e_sharpa_mujoco         # right hand
hirobot sim ur_ur5e_sharpa_left_mujoco    # left hand
```

`menagerie_sharpa_wave` is MuJoCo Menagerie's `sharpa_wave` (Apache-2.0, both hands) and the
UR5e. Each robot's model is one MJCF, `ur5e_sharpa_right_hirobot.xml` or
`ur5e_sharpa_left_hirobot.xml`: the UR5e with that hand attached at its `attachment_site`
(no adapter plate is modelled). The fingers are joints of that model, so the hand driver
does not run in simulation. Finger gains are Menagerie's `kp`, with `kd` from its damping ratio.
