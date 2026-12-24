# Supported robots

English | [简体中文](./supported_robots.zh-CN.md)

Simulators and hardware are different drivers behind the same `Robot` contract,
so one control stack moves from sim to real by swapping the driver. Simulator
and vendor SDKs are imported lazily inside each driver; the core never depends
on them.

- [Real robots](#real-robots)
  - [Photos](#photos)
  - [Robot bodies](#robot-bodies)
  - [Mobile bases](#mobile-bases)
  - [End effectors](#end-effectors)
  - [Cameras](#cameras)
- [Sim robots](#sim-robots)

## Real robots

Each robot has an embodiment config and a vendor driver. The shipped configs
default to the `toy` driver; set `body.driver` once the robot is set up per its
setup guide. Simulation and real are marked apart. Sim ✅ means the robot has
a `*_mujoco` config that runs in MuJoCo (see [Sim robots](#sim-robots)). Real ✅
means the driver has run on the real robot. ⌛ means not yet supported, or
supported (a driver covered by tests, or a model) but not yet verified.

### Photos

Click a photo for its setup guide.

<!-- hardware-wall:start -->
<table>
<tr><td colspan="5"><b>Humanoids</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.md"><img src="../assets/hardware/unitree_g1.png" width="150" alt="Unitree G1"></a><br><b>Unitree G1</b><br><sub>29 DoF</sub><br><sub>Sim ✅ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.md"><img src="../assets/hardware/unitree_h1.png" width="150" alt="Unitree H1"></a><br><b>Unitree H1</b><br><sub>19 DoF</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.md"><img src="../assets/hardware/unitree_h1_2.png" width="150" alt="Unitree H1-2"></a><br><b>Unitree H1-2</b><br><sub>27 DoF</sub><br><sub>Sim ⌛ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/unitree.md"><img src="../assets/hardware/unitree_h2.png" width="150" alt="Unitree H2"></a><br><b>Unitree H2</b><br><sub>31 DoF</sub><br><sub>Sim ⌛ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/fourier.md"><img src="../assets/hardware/fourier_gr1.png" width="150" alt="Fourier GR1"></a><br><b>Fourier GR1</b><br><sub>32 DoF</sub><br><sub>Sim ⌛ · Real ⌛</sub></td></tr>
<tr><td align="center" valign="top"><img src="../assets/hardware/fourier_gr2.png" width="150" alt="Fourier GR2"><br><b>Fourier GR2</b><br><sub>29 DoF</sub><br><sub>Sim ✅ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/agibot_x1.md"><img src="../assets/hardware/agibot_x1.png" width="150" alt="AgiBot X1"></a><br><b>AgiBot X1</b><br><sub>29 DoF</sub><br><sub>Sim ⌛ · Real ⌛</sub></td></tr>
<tr><td colspan="5"><b>Quadrupeds</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.md#simulated-go2-no-robot"><img src="../assets/hardware/unitree_go2.png" width="150" alt="Unitree Go2"></a><br><b>Unitree Go2</b><br><sub>12 DoF quadruped</sub><br><sub>Sim ✅ · Real ⌛</sub></td></tr>
<tr><td colspan="5"><b>Dual arms on a wheeled base</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/agibot_g1.md"><img src="../assets/hardware/agibot_g1.png" width="150" alt="AgiBot G1"></a><br><b>AgiBot G1</b><br><sub>18 DoF</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><img src="../assets/hardware/agibot_g2.png" width="150" alt="AgiBot G2"><br><b>AgiBot G2</b><br><sub>22 DoF</sub><br><sub>Sim ⌛ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/agilex_aloha.md"><img src="../assets/hardware/agilex_aloha.png" width="150" alt="AgileX ALOHA"></a><br><b>AgileX ALOHA</b><br><sub>12 DoF</sub><br><sub>Sim ⌛ · Real ✅</sub></td></tr>
<tr><td colspan="5"><b>Arms</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/franka.md"><img src="../assets/hardware/franka_fr3.png" width="150" alt="Franka FR3"></a><br><b>Franka FR3</b><br><sub>7 DoF</sub><br><sub>Sim ✅ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/ur.md"><img src="../assets/hardware/ur_ur5e.png" width="150" alt="UR5e"></a><br><b>UR5e</b><br><sub>6 DoF</sub><br><sub>Sim ✅ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/agilex_piper.md"><img src="../assets/hardware/agilex_piper.png" width="150" alt="AgileX PiPER"></a><br><b>AgileX PiPER</b><br><sub>6 DoF</sub><br><sub>Sim ✅ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/trossen_wx250s.md"><img src="../assets/hardware/widowx_250s.png" width="150" alt="WidowX 250S"></a><br><b>WidowX 250S</b><br><sub>6 DoF</sub><br><sub>Sim ✅ · Real ✅</sub></td></tr>
<tr><td colspan="5"><b>Hands and grippers</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.md#dex3-hands-g1"><img src="../assets/hardware/unitree_dex3.png" width="150" alt="Unitree Dex3-1"></a><br><b>Unitree Dex3-1</b><br><sub>7 DoF hand, on Unitree G1</sub><br><sub>Sim ✅ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.md#inspire-hands-h1"><img src="../assets/hardware/inspire_rh56dfx.png" width="150" alt="Inspire RH56DFX"></a><br><b>Inspire RH56DFX</b><br><sub>6 DoF hand, on Unitree H1</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/sharpa.md"><img src="../assets/hardware/sharpa_wave.png" width="150" alt="Sharpa Wave"></a><br><b>Sharpa Wave</b><br><sub>22 DoF hand, on UR5e</sub><br><sub>Sim ✅ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/wuji.md"><img src="../assets/hardware/wuji_hand.png" width="150" alt="Wuji Hand"></a><br><b>Wuji Hand</b><br><sub>20 DoF hand, on UR5e</sub><br><sub>Sim ✅ · Real ⌛</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.md#4-observation-and-action"><img src="../assets/hardware/agibot_omnipicker.png" width="150" alt="AgiBot OmniPicker"></a><br><b>AgiBot OmniPicker</b><br><sub>Gripper, on AgiBot G1</sub><br><sub>Sim ⌛ · Real ✅</sub></td></tr>
<tr><td align="center" valign="top"><a href="setup/ur.md#8-gripper-robotiq-2f"><img src="../assets/hardware/robotiq_2f85.png" width="150" alt="Robotiq 2F-85"></a><br><b>Robotiq 2F-85</b><br><sub>Gripper, on UR / Franka FR3</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/agilex_piper.md#4-observation-and-action"><img src="../assets/hardware/agilex_piper_gripper.png" width="150" alt="AgileX PiPER gripper"></a><br><b>AgileX PiPER gripper</b><br><sub>Gripper, on AgileX PiPER</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/trossen_wx250s.md#4-observation-and-action"><img src="../assets/hardware/widowx_250s_gripper.png" width="150" alt="WidowX 250S gripper"></a><br><b>WidowX 250S gripper</b><br><sub>Gripper, on WidowX 250S</sub><br><sub>Sim ⌛ · Real ✅</sub></td></tr>
<tr><td colspan="5"><b>Cameras</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.md#head-camera-g1"><img src="../assets/hardware/realsense_d435i.png" width="150" alt="RealSense D435i"></a><br><b>RealSense D435i</b><br><sub>Head, Unitree G1 / H1</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.md#3-configuration"><img src="../assets/hardware/realsense_d457.png" width="150" alt="RealSense D457"></a><br><b>RealSense D457</b><br><sub>Head, AgiBot G1</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.md#3-configuration"><img src="../assets/hardware/realsense_d405.png" width="150" alt="RealSense D405"></a><br><b>RealSense D405</b><br><sub>Wrist, AgiBot G1</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/ur.md#l515"><img src="../assets/hardware/realsense_l515.png" width="150" alt="RealSense L515"></a><br><b>RealSense L515</b><br><sub>Lidar depth, any robot</sub><br><sub>Sim ⌛ · Real ✅</sub></td><td align="center" valign="top"><a href="setup/franka.md"><img src="../assets/hardware/stereolabs_zed.png" width="150" alt="ZED 2i / ZED Mini"></a><br><b>ZED 2i / ZED Mini</b><br><sub>Stereo depth, any robot</sub><br><sub>Sim ⌛ · Real ✅</sub></td></tr>
<tr><td align="center" valign="top"><a href="setup/agilex_piper.md#6-orbbec-camera"><img src="../assets/hardware/orbbec_dabai_dc1.png" width="150" alt="Orbbec Dabai DC1"></a><br><b>Orbbec Dabai DC1</b><br><sub>Depth, any robot</sub><br><sub>Sim ⌛ · Real ✅</sub></td></tr>
<tr><td colspan="5"><b>Small robots</b></td></tr>
<tr><td align="center" valign="top"><img src="../assets/hardware/pollen_microduck.png" width="150" alt="Pollen microduck"><br><b>Pollen microduck</b><br><sub>15 DoF biped</sub><br><sub>Sim ✅ · Real ⌛</sub></td><td align="center" valign="top"><img src="../assets/hardware/mondo_beni.png" width="150" alt="Mondo Beni"><br><b>Mondo Beni</b><br><sub>8 DoF wheel-legged</sub><br><sub>Sim ✅ · Real ⌛</sub></td><td align="center" valign="top"><img src="../assets/hardware/pollen_reachy_mini.png" width="150" alt="Pollen Reachy Mini"><br><b>Pollen Reachy Mini</b><br><sub>9 DoF head</sub><br><sub>Sim ✅ · Real ⌛</sub></td></tr>
</table>
<!-- hardware-wall:end -->

### Robot bodies

| Robot | DoF | Configs | Driver | Vendor SDK | Setup guide | Sim | Real robot |
| --- | --- | --- | --- | --- | --- | :---: | :---: |
| Unitree G1 | 29 | `unitree_g1` | `unitree_sdk2` | unitree_sdk2py | [unitree.md](setup/unitree.md) | ✅ | ✅ |
| Unitree H1 | 19 | `unitree_h1` | `unitree_sdk2` | unitree_sdk2py | [unitree.md](setup/unitree.md) | ⌛ | ✅ |
| Unitree H1-2 | 27 | `unitree_h1_2`, `unitree_h1_2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.md](setup/unitree.md#simulated-h1-2-and-h2-no-robot) | ✅ | ⌛ |
| Unitree H2 | 31 | `unitree_h2`, `unitree_h2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.md](setup/unitree.md#simulated-h1-2-and-h2-no-robot) | ✅ | ⌛ |
| Unitree Go2 (EDU) | 12 | `unitree_go2`, `unitree_go2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.md](setup/unitree.md#simulated-go2-no-robot) | ✅ | ⌛ |
| Fourier GR1 | 32 | `fourier_gr1t2`, `fourier_gr1t1` | `fourier_grx` | fourier-grx-client | [fourier.md](setup/fourier.md) | ✅ | ⌛ |
| Fourier GR2 | 29 | `fourier_gr2` | — (sim only) | fourier_aurora_client | [fourier.md](setup/fourier.md#7-mujoco-simulation-gr1-gr2) | ✅ | ⌛ |
| AgiBot G1 | 18 | `agibot_g1` | `agibot_gdk` | GDK topics (cosine_bus) | [agibot_g1.md](setup/agibot_g1.md) | ⌛ | ✅ |
| AgiBot G2 | 22 | — | — | agibot_gdk (GDK 2.1) | — | ⌛ | ⌛ |
| AgiBot X1 | 29 | `agibot_x1` | `ros2` | ROS 2 to AimRT | [agibot_x1.md](setup/agibot_x1.md) | ⌛ | ⌛ |
| AgileX ALOHA | 12 | `agilex_aloha` | `agilex_pyagxarm`, `agilex_tracer_can` | pyAgxArm, python-can | [agilex_aloha.md](setup/agilex_aloha.md) | ⌛ | ✅ |
| AgileX PiPER | 6 | `agilex_piper` | `agilex_piper_sdk` | piper_sdk | [agilex_piper.md](setup/agilex_piper.md) | ✅ | ✅ |
| Mondo Beni | 8 (real: base only) | `mondo_beni`, `mondo_beni_real` | `mondo_nebi` | nebi-lib (unofficial): base velocity, no joints | [mondo_beni.md](setup/mondo_beni.md) | ✅ | ⌛ |
| EngineAI PM01 | 24 | `engineai_pm01` | — (sim only) | — | [engineai.md](setup/engineai.md) | ✅ | ⌛ |
| EngineAI T800 | 25 | `engineai_t800` | — (sim only) | — | [engineai.md](setup/engineai.md) | ✅ | ⌛ |
| RoboParty RPO | 23 | `roboparty_rpo` | — | — (RoboParty's own ROS 2 stack) | [roboparty_rpo.md](setup/roboparty_rpo.md) | ✅ | ⌛ |
| RoboParty RP1 | 28 | `roboparty_rp1` | — | — | [roboparty_rp1.md](setup/roboparty_rp1.md) | ✅ | ⌛ |
| Pollen microduck | 15 | `pollen_microduck` | `pollen_dynamixel` | dynamixel_sdk (stop the robot's `robotd` first) | — | ✅ | ⌛ |
| Pollen Reachy Mini | 9 | `pollen_reachy_mini` | `pollen_reachy_mini_sdk` | reachy_mini (daemon) | — | ✅ | ⌛ |
| Franka FR3 | 7 | `franka_fr3_droid`, `franka_fr3_hand_mujoco`, `franka_fr3_hand_mujoco_ik` | `franka_droid` | zerorpc to a DROID robot server | [franka.md](setup/franka.md) | ✅ | ✅ |
| Universal Robots UR5e | 6 | `ur_ur5e`, `ur5e_dual` | `ur_rtde` | ur_rtde | [ur.md](setup/ur.md) | ✅ | ✅ |
| Trossen WidowX 250S | 6 | `trossen_wx250s` | `trossen_dynamixel` | dynamixel_sdk | [trossen_wx250s.md](setup/trossen_wx250s.md) | ✅ | ✅ |
| The Robot Studio SO-101 / SO-100 | 5 | `robotstudio_so101`, `robotstudio_so100` | `feetech_sts` | feetech-servo-sdk | [robotstudio_so101.md](setup/robotstudio_so101.md) | ✅ | ⌛ |

Joint names and ordering in each config come from the vendor SDK, so they line
up 1:1 with the hardware. Robot differences live in config and hardware
differences in the driver: the Unitree configs, humanoids and the Go2, share one `unitree_sdk2` driver.

### Mobile bases

A wheeled base is driven by its body's driver and commanded with
`BASE_VELOCITY` (`[vx, vy, wz]`, m/s and rad/s); its odometer fills
`Observation.base_position` / `base_orientation`.

| Base | Under | Configs | Driver | Transport | Commands | Setup guide | Hardware-verified |
| --- | --- | --- | --- | --- | --- | --- | :---: |
| AgiBot G1 chassis | AgiBot G1 | `agibot_g1` with `chassis_host` | `agibot_gdk` (body driver) | HTTP + WebSocket to the chassis controller box | `[vx, 0, wz]`, in soft-manual mode only | [agibot_g1.md](setup/agibot_g1.md#2-power-on-and-safety) | ✅ |
| AgileX Tracer | AgileX ALOHA | `agilex_aloha` | `agilex_tracer_can` | SocketCAN (`can0`, 500 kbit/s, AgileX CAN V2) | `[vx, 0, wz]` (differential drive) | [agilex_aloha.md](setup/agilex_aloha.md) | ✅ |

### End effectors

A dexterous hand, or a gripper with an SDK of its own, has its own end-effector
driver, attached to a body through the `driver:` key of an `end_effectors` entry
in the config; each hand config below is a body plus both hands. A hand lists its
joints and is commanded through `joint_target`. A gripper lists none and is read
and commanded through `Observation.gripper` / `Action.gripper` (0 closed, 1 open),
in any control mode. A gripper the body's own SDK drives has no `driver:` key, and
the body driver handles `gripper` itself.

| End effector | DoF each | Mounts on | Configs | Driver | Interface | Vendor SDK | Setup guide | Hardware-verified |
| --- | --- | --- | --- | --- | --- | --- | --- | :---: |
| Unitree Dex3-1 | 7 | Unitree G1 (×2) | `unitree_g1_dex3` | `unitree_handcmd` | `joints` | unitree_sdk2py | [unitree.md](setup/unitree.md#dex3-hands-g1) | ✅ |
| Inspire RH56DFX | 6 | Unitree H1 (×2) | `unitree_h1_inspire` | `unitree_motorcmds` (h1_inspire_service 1.0.1) or `inspire_sdkpy` | `joints` | unitree_sdk2py | [unitree.md](setup/unitree.md#inspire-hands-h1) | ✅ |
| AgiBot OmniPicker | 1 | AgiBot G1 (×2) | `agibot_g1` | `agibot_gdk` (body driver) | `gripper` | GDK topics (cosine_bus) | [agibot_g1.md](setup/agibot_g1.md#4-observation-and-action) | ✅ |
| AgileX PiPER gripper | 1 | AgileX PiPER / ALOHA | `agilex_piper`, `agilex_aloha` | `agilex_piper_sdk`, `agilex_pyagxarm` (body driver) | `gripper` | piper_sdk / pyAgxArm | [agilex_piper.md](setup/agilex_piper.md#4-observation-and-action), [agilex_aloha.md](setup/agilex_aloha.md#4-observation-and-action) | ✅ |
| WidowX 250S gripper | 1 | Trossen WidowX 250S | `trossen_wx250s` | `trossen_dynamixel` (body driver) | `gripper` | dynamixel_sdk | [trossen_wx250s.md](setup/trossen_wx250s.md#4-observation-and-action) | ✅ |
| Robotiq 2F-85 | 1 | Universal Robots arms | `ur_ur5e_robotiq` | `robotiq_urcap` | `opening` | none (UR URCap socket, port 63352) | [ur.md](setup/ur.md#8-gripper-robotiq-2f) | ✅ |
| Robotiq 2F-85 | 1 | Franka FR3 on a DROID station | `franka_fr3_droid` | `franka_droid` (body driver) | `gripper` | DROID robot server | [franka.md](setup/franka.md) | ✅ |
| Sharpa Wave | 22 | Universal Robots arms (left and right hand) | `ur_ur5e_sharpa_mujoco`, `ur_ur5e_sharpa_left_mujoco` (Sim ✅), `ur_ur5e_sharpa`, `ur_ur5e_sharpa_left` (Real ⌛) | `sharpa_wave_sdk` | `joints` | Sharpa Wave SDK (`sharpa`, closed source) | [sharpa.md](setup/sharpa.md) | ⌛ |
| Wuji Hand (first generation) | 20 | Universal Robots UR5e (left and right hand) | `ur_ur5e_wuji`, `ur_ur5e_wuji_left` | `wuji_sdk` | `joints` | wuji-sdk (USB; `pip install 'hirobot[wuji]'`) | [wuji.md](setup/wuji.md) | ❌ |

### Cameras

A camera is a `cameras` entry in the config with a `driver:`; with a real body
driver, each frame lands in `Observation.images[<name>]`. Sources only read, so
they also run in `read_only`. Stand-ins for tests and
simulation (`video_file`, `array`) are in [api.md](api.md#extension-points-cameras-end-effectors-and-audio).

| Camera | Mounted on | Configs | Source | Transport | Setup guide | Hardware-verified |
| --- | --- | --- | --- | --- | --- | :---: |
| Intel RealSense D435i / D405 | Anywhere, USB to the hiRobot computer | `intel/d435i_realsense`, `trossen_wx250s` | `intel_realsense` | pyrealsense2, local USB; colour + depth aligned to colour | [ur.md](setup/ur.md#7-realsense-camera-optional), [trossen_wx250s.md](setup/trossen_wx250s.md#6-realsense-cameras) | ✅ (D435i) |
| Intel RealSense L515 | Anywhere, USB to the hiRobot computer | `intel/l515_realsense` | `intel_realsense` | pyrealsense2 2.54.2, local USB; colour + depth aligned to colour | [ur.md](setup/ur.md#l515) | ✅ |
| Orbbec Dabai DC1 | Anywhere, USB to the hiRobot computer | `orbbec/dabai_dc1`, `agilex_piper`, `agilex_aloha` | `orbbec_pyorbbecsdk` | pyorbbecsdk 1.x (OrbbecSDK 1.10), local USB; colour + depth aligned to colour | [agilex_piper.md](setup/agilex_piper.md#6-orbbec-camera), [agilex_aloha.md](setup/agilex_aloha.md#6-three-orbbec-dabai-dc1-cameras) | ✅ |
| Stereolabs ZED 2i / ZED Mini | Anywhere, USB to the hiRobot computer | `stereolabs/zed2i`, `stereolabs/zed_mini`, `franka_fr3_droid` | `stereolabs_zed` | pyzed (ZED SDK, NVIDIA GPU), local USB; left colour + depth registered to it | [franka.md](setup/franka.md) | ✅ |
| Intel RealSense D435i | Unitree G1, head | `unitree_g1`, `unitree_g1_dex3` | `unitree_videohub` | unitree_sdk2py videohub (`videohub_pc4` on PC2) | [unitree.md](setup/unitree.md#head-camera-g1) | ✅ |
| Intel RealSense D435i | Unitree H1, head | `unitree_h1`, `unitree_h1_inspire` | `unitree_image_server` | JPEG over ZeroMQ (Unitree `image_server`, or `scripts/camera_image_server.py`) | [unitree.md](setup/unitree.md#head-camera-h1) | ✅ |
| Intel RealSense D457 | AgiBot G1, head | `agibot_g1` | `agibot_cosine` | cosine_bus topics on the robot's computer | [agibot_g1.md](setup/agibot_g1.md#3-configuration) | ✅ |
| Intel RealSense D405 | AgiBot G1, wrists (×2) | `agibot_g1` | `agibot_cosine` | cosine_bus topics on the robot's computer | [agibot_g1.md](setup/agibot_g1.md#3-configuration) | ✅ |

## Sim robots

A MuJoCo robot runs the same `Robot` interface, safety gate and `layers:` as
the real one, with names, joint order and cameras taken from the real robot's
config. It is used in two ways:

| Use | How | Real robot |
| --- | --- | --- |
| On its own | A `*_mujoco` config (`unitree_g1_mujoco`, `unitree_g1_mujoco_standing`, `unitree_g1_dex3_mujoco`, `ur_ur5e_mujoco`, `agilex_piper_mujoco`, `agilex_piper_dual_mujoco`, `agilex_piper_dual_mujoco_ik`, `franka_fr3_hand_mujoco`, `franka_fr3_hand_mujoco_ik`, `trossen_wx250s_mujoco`, `robotstudio_so101_mujoco`, `robotstudio_so100_mujoco`, `fourier_gr1t1_mujoco`, `fourier_gr1t2_mujoco`, `fourier_gr2_mujoco`, `pollen_microduck_mujoco`, `pollen_reachy_mini_mujoco`, `mondo_beni_mujoco`, `engineai_pm01_mujoco`, `engineai_t800_mujoco`, `roboparty_rpo_mujoco`, `roboparty_rp1_mujoco`, `ur_ur5e_wuji_mujoco`, `ur_ur5e_wuji_left_mujoco`, `ur_ur5e_sharpa_mujoco`, `ur_ur5e_sharpa_left_mujoco`), or your config plus a `sim/mujoco/...` overlay | None |
| Rehearsal | [`examples/rehearse_in_sim.py`](../examples/rehearse_in_sim.py): read the real robot's pose once, start a `*_mujoco` robot from it with `set_state`, and run the motion there before it is sent | Read-only |

The models are not shipped with hiRobot. `hirobot assets fetch NAME` (`pip install
'hirobot[assets]'`) downloads them, with their licenses, from the Hugging
Face dataset `humanoidintelligence/hirobot-assets` into `~/.cache/hirobot/assets`, where
the built-in configs look for them. `hirobot assets list` shows each one and whether it
is downloaded:

| Source | Names | Models |
| --- | --- | --- |
| [unitree_ros](https://github.com/unitreerobotics/unitree_ros), [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) | `unitree_g1`, `unitree_h1`, `unitree_h1_2`, `unitree_h2`, `unitree_go2`, `unitree_dex3` | G1 (with Dex3-1 and Inspire hands), H1, H1-2, H2, Go2, Dex3-1 |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) | `menagerie_<directory>` | `unitree_g1`, `unitree_h1`, `agilex_piper`, `aloha`, `franka_fr3`, `franka_fr3_v2`, `franka_emika_panda` (the Franka Hand, and an FR3 with it), `universal_robots_ur5e`, `trossen_wx250s`, `robotstudio_so101`, `trs_so_arm100`, `robotiq_2f85`, `robotiq_2f85_v4`, `realsense_d435i`, `sharpa_wave` (the Sharpa Wave hands, and a UR5e with each) |
| [Wiki-GRx-Models](https://github.com/FFTAI/Wiki-GRx-Models) | `fourier_gr1`, `fourier_gr2` | Fourier GR1T1, GR1T2, GR2 (GPL-3.0) |
| Inspire | `inspire_rh56dfx` | RH56DFX hands (URDF) |
| Camera vendors | `camera_zed`, `camera_realsense`, `camera_orbbec` | Camera meshes |
| [microduck_rl](https://github.com/pollen-robotics/microduck_rl) | `pollen_microduck` | Pollen microduck (MJCF Apache-2.0; meshes CC BY-NC-SA 4.0, non-commercial) |
| [Open-Beni](https://github.com/Mondo-Robotics/Open-Beni) | `mondo_beni` | Mondo Beni (MIT) |
| [engineai_robotics_native_sdk](https://github.com/engineai-robotics/engineai_robotics_native_sdk) | `engineai_pm01`, `engineai_t800` | EngineAI PM01, T800 (BSD-3-Clause) |
| [rpo_description](https://github.com/Roboparty/rpo_description) | `roboparty_rpo` | RoboParty RPO (CERN-OHL-W-2.0) |
| [wuji-description](https://github.com/wuji-technology/wuji-description) | `wuji_hand` | Wuji Hand, first generation (MIT), and the UR5e with it attached |

Every built-in body except the AgiBot ones names its model in its device file
(`model:`), so `hirobot.model_path` finds it after the download:

| Body | Model | `*_mujoco` config |
| --- | --- | --- |
| Unitree G1 | unitree_ros `g1_29dof_rev_1_0.xml` | `unitree_g1_mujoco` and others ([setup](setup/unitree.md#5-mujoco-g1-optional)) |
| Unitree H1 | unitree_ros MJCF, a copy with the waist joint renamed to `waist_yaw_joint` (`*_hirobot.xml`) | None yet |
| Unitree H1-2 | unitree_ros `h1_2_handless.xml`, a copy with the waist joint renamed to `waist_yaw_joint` (`h1_2_handless_hirobot.xml`) | `unitree_h1_2_mujoco`, pelvis welded; it needs a balancing controller to stand ([setup](setup/unitree.md#simulated-h1-2-and-h2-no-robot)) |
| Unitree H2 | unitree_mujoco `h2_mujoco.xml` | `unitree_h2_mujoco`, pelvis welded; it needs a balancing controller to stand ([setup](setup/unitree.md#simulated-h1-2-and-h2-no-robot)) |
| UR5e, AgileX PiPER, WidowX 250 S, SO-101, SO-100 | MuJoCo Menagerie | `ur_ur5e_mujoco`, `agilex_piper_mujoco`, `agilex_piper_dual_mujoco`, `agilex_piper_dual_mujoco_ik`, `trossen_wx250s_mujoco`, `robotstudio_so101_mujoco`, `robotstudio_so100_mujoco` |
| Unitree Go2 | unitree_mujoco `go2.xml` on a flat floor, joint sensors and keyframe removed (`go2_hirobot.xml`) | `unitree_go2_mujoco`, free base; PD holds the stand, walking needs a policy layer ([setup](setup/unitree.md#simulated-go2-no-robot)) |
| Franka FR3 | MuJoCo Menagerie `franka_fr3`, a copy with the joints renamed to `joint1`...`joint7` (`fr3_hirobot.xml`); with Menagerie's Franka Hand attached at the flange (`franka_emika_panda/fr3_hand_hirobot.xml`) | `franka_fr3_hand_mujoco`, `franka_fr3_hand_mujoco_ik` |
| UR5e with a Sharpa Wave hand | One MJCF per side: MuJoCo Menagerie's UR5e with `sharpa_wave/right_hand.xml` or `left_hand.xml` attached at its `attachment_site` (`ur5e_sharpa_right_hirobot.xml`, `ur5e_sharpa_left_hirobot.xml`); the 22 finger joints are joints of the model ([sharpa.md](setup/sharpa.md#simulation)) | `ur_ur5e_sharpa_mujoco`, `ur_ur5e_sharpa_left_mujoco` |
| UR5e with a Wuji hand | Menagerie `ur5e.xml` with wuji-description `right.xml` or `left.xml` attached at the flange (`ur5e_wuji_right.xml`, `ur5e_wuji_left.xml`; `wuji_hand` also fetches the UR5e) | `ur_ur5e_wuji_mujoco`, `ur_ur5e_wuji_left_mujoco` |
| Unitree H1 with Inspire hands | unitree_ros `h1_with_hand.xml`, the waist renamed at load (`model: joint_names`); the hands' `joint_map` drives the 12 finger joints of each | None yet |
| Fourier GR1T1, GR1T2 | Fourier's URDF (no MJCF exists), compiled by MuJoCo with a PD motor per joint | `fourier_gr1t1_mujoco`, `fourier_gr1t2_mujoco`; fixed in the world (a URDF has no free joint); `safety.sim_check` needs an MJCF ([fourier.md](setup/fourier.md#7-mujoco-simulation-gr1-gr2)) |
| Fourier GR2 | Wiki-GRx-Models `gr2v3_8_7.xml`, no actuators: a PD motor per joint is added | `fourier_gr2_mujoco`; fixed in the world (the MJCF has no free joint) ([fourier.md](setup/fourier.md#7-mujoco-simulation-gr1-gr2)) |
| Pollen microduck | microduck_rl `scene.xml` (robot with its floor) | `pollen_microduck_mujoco`; it needs a walking policy to stand, e.g. hiWBC's `microduck_loco` |
| Mondo Beni | Open-Beni `beni.xml`, a copy with one torque motor per joint and the training motor parameters (`beni_hirobot.xml`) | `mondo_beni_mujoco`; it needs a balancing controller to stay up, e.g. Open-Beni's policy ([mondo_beni.md](setup/mondo_beni.md)) |
| EngineAI PM01, T800 | The SDK's MuJoCo scene in one file, includes inlined and its floor merged in (`pm01_edu_hirobot.xml`, `t800_hirobot.xml`) | `engineai_pm01_mujoco`, `engineai_t800_mujoco`; they need a walking controller to stay up, e.g. engineai_rl_lab's AMP policy ([engineai.md](setup/engineai.md)) |
| RoboParty RPO | rpo_description `rpo.xml`, a copy without its unused height field and actuator sensors (`rpo_hirobot.xml`) | `roboparty_rpo_mujoco`; it needs a balancing controller to stay up, e.g. RoboParty's walking policy ([roboparty_rpo.md](setup/roboparty_rpo.md)) |
| RoboParty RP1 | rp1_description `rp1_flat.xml`, put in place by hand (no LICENSE file upstream), not in the asset dataset | `roboparty_rp1_mujoco`; it needs a balancing controller to stay up, e.g. RoboParty's walking policy ([roboparty_rp1.md](setup/roboparty_rp1.md)) |
| Pollen Reachy Mini | Pollen's `reachy_mini.xml`, read from the installed `reachy_mini` package (`pkg://`), not in the asset dataset | `pollen_reachy_mini_mujoco` (`pip install reachy-mini`) |
| AgiBot G1, X1 | None: no model whose license allows redistribution | None |

The other humanoids have no `*_mujoco` config because no source gives gains that hold them up.
In the arm configs the gripper is not commanded: the simulation holds gripper joints at
their start pose.
The dependency-free
`toy` driver, which every shipped config defaults to, integrates joint targets
in-process for tests.
