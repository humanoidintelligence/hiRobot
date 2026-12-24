# 支持的机器人

[English](./supported_robots.md) | 简体中文

仿真器和硬件是同一 `Robot` 接口约定背后的不同驱动，所以一套控制栈只需换驱动就能从仿真转到真机。
仿真器和厂商 SDK 都在各自的驱动内部延迟 import；核心从不依赖它们。

- [真机](#真机)
  - [图片](#图片)
  - [机器人本体](#机器人本体)
  - [移动底盘](#移动底盘)
  - [末端执行器](#末端执行器)
  - [摄像头](#摄像头)
- [仿真机器人](#仿真机器人)

## 真机

每台机器人都有一份 embodiment 配置和一个厂商驱动。随附的配置默认使用 `toy` 驱动；按设置指南
把机器人配置好之后，再设置 `body.driver`。仿真和真机分开标。仿真 ✅ 表示有能在 MuJoCo 里运行的 `*_mujoco` 配置（见[仿真机器人](#仿真机器人)）；
真机 ✅ 表示驱动已在真机上运行过；⌛ 表示还没支持，或已支持（驱动有测试覆盖、或有模型）但还没验证。

### 图片

点击图片打开对应的设置指南。

<!-- hardware-wall:start -->
<table>
<tr><td colspan="5"><b>人形机器人</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.zh-CN.md"><img src="../assets/hardware/unitree_g1.png" width="150" alt="Unitree G1"></a><br><b>Unitree G1</b><br><sub>29 自由度</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.zh-CN.md"><img src="../assets/hardware/unitree_h1.png" width="150" alt="Unitree H1"></a><br><b>Unitree H1</b><br><sub>19 自由度</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.zh-CN.md"><img src="../assets/hardware/unitree_h1_2.png" width="150" alt="Unitree H1-2"></a><br><b>Unitree H1-2</b><br><sub>27 自由度</sub><br><sub>仿真 ⌛ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/unitree.zh-CN.md"><img src="../assets/hardware/unitree_h2.png" width="150" alt="Unitree H2"></a><br><b>Unitree H2</b><br><sub>31 自由度</sub><br><sub>仿真 ⌛ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/fourier.zh-CN.md"><img src="../assets/hardware/fourier_gr1.png" width="150" alt="Fourier GR1"></a><br><b>Fourier GR1</b><br><sub>32 自由度</sub><br><sub>仿真 ⌛ · 真机 ⌛</sub></td></tr>
<tr><td align="center" valign="top"><img src="../assets/hardware/fourier_gr2.png" width="150" alt="Fourier GR2"><br><b>Fourier GR2</b><br><sub>29 自由度</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/agibot_x1.zh-CN.md"><img src="../assets/hardware/agibot_x1.png" width="150" alt="AgiBot X1"></a><br><b>AgiBot X1</b><br><sub>29 自由度</sub><br><sub>仿真 ⌛ · 真机 ⌛</sub></td></tr>
<tr><td colspan="5"><b>四足</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.zh-CN.md#仿真-go2无机器人"><img src="../assets/hardware/unitree_go2.png" width="150" alt="Unitree Go2"></a><br><b>Unitree Go2</b><br><sub>12 自由度四足</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td></tr>
<tr><td colspan="5"><b>轮式双臂</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/agibot_g1.zh-CN.md"><img src="../assets/hardware/agibot_g1.png" width="150" alt="AgiBot G1"></a><br><b>AgiBot G1</b><br><sub>18 自由度</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><img src="../assets/hardware/agibot_g2.png" width="150" alt="AgiBot G2"><br><b>AgiBot G2</b><br><sub>22 自由度</sub><br><sub>仿真 ⌛ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/agilex_aloha.zh-CN.md"><img src="../assets/hardware/agilex_aloha.png" width="150" alt="AgileX ALOHA"></a><br><b>AgileX ALOHA</b><br><sub>12 自由度</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td></tr>
<tr><td colspan="5"><b>机械臂</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/franka.zh-CN.md"><img src="../assets/hardware/franka_fr3.png" width="150" alt="Franka FR3"></a><br><b>Franka FR3</b><br><sub>7 自由度</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/ur.zh-CN.md"><img src="../assets/hardware/ur_ur5e.png" width="150" alt="UR5e"></a><br><b>UR5e</b><br><sub>6 自由度</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/agilex_piper.zh-CN.md"><img src="../assets/hardware/agilex_piper.png" width="150" alt="AgileX PiPER"></a><br><b>AgileX PiPER</b><br><sub>6 自由度</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/trossen_wx250s.zh-CN.md"><img src="../assets/hardware/widowx_250s.png" width="150" alt="WidowX 250S"></a><br><b>WidowX 250S</b><br><sub>6 自由度</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td></tr>
<tr><td colspan="5"><b>灵巧手与夹爪</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.zh-CN.md#dex3-灵巧手g1"><img src="../assets/hardware/unitree_dex3.png" width="150" alt="Unitree Dex3-1"></a><br><b>Unitree Dex3-1</b><br><sub>7 自由度灵巧手，用于 Unitree G1</sub><br><sub>仿真 ✅ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/unitree.zh-CN.md#inspire-灵巧手h1"><img src="../assets/hardware/inspire_rh56dfx.png" width="150" alt="Inspire RH56DFX"></a><br><b>Inspire RH56DFX</b><br><sub>6 自由度灵巧手，用于 Unitree H1</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/sharpa.zh-CN.md"><img src="../assets/hardware/sharpa_wave.png" width="150" alt="Sharpa Wave"></a><br><b>Sharpa Wave</b><br><sub>22 自由度灵巧手，用于 UR5e</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/wuji.zh-CN.md"><img src="../assets/hardware/wuji_hand.png" width="150" alt="Wuji Hand"></a><br><b>Wuji Hand</b><br><sub>20 自由度灵巧手，用于 UR5e</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.zh-CN.md#4-观测与动作"><img src="../assets/hardware/agibot_omnipicker.png" width="150" alt="AgiBot OmniPicker"></a><br><b>AgiBot OmniPicker</b><br><sub>夹爪，用于 AgiBot G1</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td></tr>
<tr><td align="center" valign="top"><a href="setup/ur.zh-CN.md#8-夹爪robotiq-2f"><img src="../assets/hardware/robotiq_2f85.png" width="150" alt="Robotiq 2F-85"></a><br><b>Robotiq 2F-85</b><br><sub>夹爪，用于 UR / Franka FR3</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/agilex_piper.zh-CN.md#4-观测与动作"><img src="../assets/hardware/agilex_piper_gripper.png" width="150" alt="AgileX PiPER gripper"></a><br><b>AgileX PiPER gripper</b><br><sub>夹爪，用于 AgileX PiPER</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/trossen_wx250s.zh-CN.md#4-观测与动作"><img src="../assets/hardware/widowx_250s_gripper.png" width="150" alt="WidowX 250S gripper"></a><br><b>WidowX 250S gripper</b><br><sub>夹爪，用于 WidowX 250S</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td></tr>
<tr><td colspan="5"><b>摄像头</b></td></tr>
<tr><td align="center" valign="top"><a href="setup/unitree.zh-CN.md#头部相机g1"><img src="../assets/hardware/realsense_d435i.png" width="150" alt="RealSense D435i"></a><br><b>RealSense D435i</b><br><sub>头部，Unitree G1 / H1</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.zh-CN.md#3-配置"><img src="../assets/hardware/realsense_d457.png" width="150" alt="RealSense D457"></a><br><b>RealSense D457</b><br><sub>头部，AgiBot G1</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/agibot_g1.zh-CN.md#3-配置"><img src="../assets/hardware/realsense_d405.png" width="150" alt="RealSense D405"></a><br><b>RealSense D405</b><br><sub>腕部，AgiBot G1</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/ur.zh-CN.md#l515"><img src="../assets/hardware/realsense_l515.png" width="150" alt="RealSense L515"></a><br><b>RealSense L515</b><br><sub>激光雷达深度，任意机器人</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td><td align="center" valign="top"><a href="setup/franka.zh-CN.md"><img src="../assets/hardware/stereolabs_zed.png" width="150" alt="ZED 2i / ZED Mini"></a><br><b>ZED 2i / ZED Mini</b><br><sub>双目深度，任意机器人</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td></tr>
<tr><td align="center" valign="top"><a href="setup/agilex_piper.zh-CN.md#6-orbbec-相机"><img src="../assets/hardware/orbbec_dabai_dc1.png" width="150" alt="Orbbec Dabai DC1"></a><br><b>Orbbec Dabai DC1</b><br><sub>深度，任意机器人</sub><br><sub>仿真 ⌛ · 真机 ✅</sub></td></tr>
<tr><td colspan="5"><b>小型机器人</b></td></tr>
<tr><td align="center" valign="top"><img src="../assets/hardware/pollen_microduck.png" width="150" alt="Pollen microduck"><br><b>Pollen microduck</b><br><sub>15 自由度双足</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td><td align="center" valign="top"><img src="../assets/hardware/mondo_beni.png" width="150" alt="Mondo Beni"><br><b>Mondo Beni</b><br><sub>8 自由度轮腿</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td><td align="center" valign="top"><img src="../assets/hardware/pollen_reachy_mini.png" width="150" alt="Pollen Reachy Mini"><br><b>Pollen Reachy Mini</b><br><sub>9 自由度头部</sub><br><sub>仿真 ✅ · 真机 ⌛</sub></td></tr>
</table>
<!-- hardware-wall:end -->

### 机器人本体

| 机器人 | DoF | 配置 | 驱动 | 厂商 SDK | 设置指南 | 仿真 | 真机 |
| --- | --- | --- | --- | --- | --- | :---: | :---: |
| Unitree G1 | 29 | `unitree_g1` | `unitree_sdk2` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md) | ✅ | ✅ |
| Unitree H1 | 19 | `unitree_h1` | `unitree_sdk2` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md) | ⌛ | ✅ |
| Unitree H1-2 | 27 | `unitree_h1_2`、`unitree_h1_2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md#仿真-h1-2-和-h2无机器人) | ✅ | ⌛ |
| Unitree H2 | 31 | `unitree_h2`、`unitree_h2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md#仿真-h1-2-和-h2无机器人) | ✅ | ⌛ |
| Unitree Go2（EDU） | 12 | `unitree_go2`、`unitree_go2_mujoco` | `unitree_sdk2` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md#仿真-go2无机器人) | ✅ | ⌛ |
| Fourier GR1 | 32 | `fourier_gr1t2`、`fourier_gr1t1` | `fourier_grx` | fourier-grx-client | [fourier.zh-CN.md](setup/fourier.zh-CN.md) | ✅ | ⌛ |
| Fourier GR2 | 29 | `fourier_gr2` | —（只有仿真） | fourier_aurora_client | [fourier.zh-CN.md](setup/fourier.zh-CN.md#7-mujoco-仿真gr1gr2) | ✅ | ⌛ |
| AgiBot G1 | 18 | `agibot_g1` | `agibot_gdk` | GDK topics (cosine_bus) | [agibot_g1.zh-CN.md](setup/agibot_g1.zh-CN.md) | ⌛ | ✅ |
| AgiBot G2 | 22 | — | — | agibot_gdk (GDK 2.1) | — | ⌛ | ⌛ |
| AgiBot X1 | 29 | `agibot_x1` | `ros2` | ROS 2 连到 AimRT | [agibot_x1.zh-CN.md](setup/agibot_x1.zh-CN.md) | ⌛ | ⌛ |
| AgileX ALOHA | 12 | `agilex_aloha` | `agilex_pyagxarm`、`agilex_tracer_can` | pyAgxArm、python-can | [agilex_aloha.zh-CN.md](setup/agilex_aloha.zh-CN.md) | ⌛ | ✅ |
| AgileX PiPER | 6 | `agilex_piper` | `agilex_piper_sdk` | piper_sdk | [agilex_piper.zh-CN.md](setup/agilex_piper.zh-CN.md) | ✅ | ✅ |
| Mondo Beni | 8（真机：只有底盘） | `mondo_beni`、`mondo_beni_real` | `mondo_nebi` | nebi-lib（非官方）：底盘速度，无关节 | [mondo_beni.zh-CN.md](setup/mondo_beni.zh-CN.md) | ✅ | ⌛ |
| EngineAI PM01 | 24 | `engineai_pm01` | —（只有仿真） | — | [engineai.zh-CN.md](setup/engineai.zh-CN.md) | ✅ | ⌛ |
| EngineAI T800 | 25 | `engineai_t800` | —（只有仿真） | — | [engineai.zh-CN.md](setup/engineai.zh-CN.md) | ✅ | ⌛ |
| RoboParty RPO | 23 | `roboparty_rpo` | — | —（RoboParty 自己的 ROS 2 栈） | [roboparty_rpo.zh-CN.md](setup/roboparty_rpo.zh-CN.md) | ✅ | ⌛ |
| RoboParty RP1 | 28 | `roboparty_rp1` | — | — | [roboparty_rp1.zh-CN.md](setup/roboparty_rp1.zh-CN.md) | ✅ | ⌛ |
| Pollen microduck | 15 | `pollen_microduck` | `pollen_dynamixel` | dynamixel_sdk（先停掉机器人上的 `robotd`） | — | ✅ | ⌛ |
| Pollen Reachy Mini | 9 | `pollen_reachy_mini` | `pollen_reachy_mini_sdk` | reachy_mini（daemon） | — | ✅ | ⌛ |
| Franka FR3 | 7 | `franka_fr3_droid`、`franka_fr3_hand_mujoco`、`franka_fr3_hand_mujoco_ik` | `franka_droid` | zerorpc 连 DROID 机器人服务 | [franka.zh-CN.md](setup/franka.zh-CN.md) | ✅ | ✅ |
| Universal Robots UR5e | 6 | `ur_ur5e`, `ur5e_dual` | `ur_rtde` | ur_rtde | [ur.zh-CN.md](setup/ur.zh-CN.md) | ✅ | ✅ |
| Trossen WidowX 250S | 6 | `trossen_wx250s` | `trossen_dynamixel` | dynamixel_sdk | [trossen_wx250s.zh-CN.md](setup/trossen_wx250s.zh-CN.md) | ✅ | ✅ |
| The Robot Studio SO-101 / SO-100 | 5 | `robotstudio_so101`、`robotstudio_so100` | `feetech_sts` | feetech-servo-sdk | [robotstudio_so101.zh-CN.md](setup/robotstudio_so101.zh-CN.md) | ✅ | ⌛ |

每份配置中的关节名称和顺序都来自厂商 SDK，所以与硬件一一对应。机器人之间的差异放在配置中，
硬件之间的差异放在驱动中：Unitree 的人形和 Go2 配置共用一个 `unitree_sdk2` 驱动。

### 移动底盘

轮式底盘由其本体的驱动驱动，用 `BASE_VELOCITY`（`[vx, vy, wz]`，单位 m/s 和 rad/s）控制；
它的里程计填充 `Observation.base_position` / `base_orientation`。

| 底盘 | 所属机器人 | 配置 | 驱动 | 传输 | 命令 | 设置指南 | 真机验证 |
| --- | --- | --- | --- | --- | --- | --- | :---: |
| AgiBot G1 底盘 | AgiBot G1 | `agibot_g1`，需设置 `chassis_host` | `agibot_gdk`（本体驱动） | 通过 HTTP + WebSocket 连接底盘控制盒 | `[vx, 0, wz]`，仅在软手动模式下 | [agibot_g1.zh-CN.md](setup/agibot_g1.zh-CN.md#2-上电与安全) | ✅ |
| AgileX Tracer | AgileX ALOHA | `agilex_aloha` | `agilex_tracer_can` | SocketCAN（`can0`，500 kbit/s，AgileX CAN V2） | `[vx, 0, wz]`（差速驱动） | [agilex_aloha.zh-CN.md](setup/agilex_aloha.zh-CN.md) | ✅ |

### 末端执行器

灵巧手，以及有自己 SDK 的夹爪，各有一个末端执行器驱动，通过配置中 `end_effectors` 条目的
`driver:` 键挂接到本体上；下面每份手的配置都是一个本体加两只手。手列出它的关节，通过
`joint_target` 控制。夹爪不列关节，通过 `Observation.gripper` / `Action.gripper`（0 为闭合，
1 为张开）读取和控制，任何控制模式下都可以发。由本体自身 SDK 驱动的夹爪没有 `driver:` 键，
`gripper` 由本体驱动自己处理。

| 末端执行器 | 每只 DoF | 安装在 | 配置 | 驱动 | 接口 | 厂商 SDK | 设置指南 | 真机验证 |
| --- | --- | --- | --- | --- | --- | --- | --- | :---: |
| Unitree Dex3-1 | 7 | Unitree G1（×2） | `unitree_g1_dex3` | `unitree_handcmd` | `joints` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md#dex3-灵巧手g1) | ✅ |
| Inspire RH56DFX | 6 | Unitree H1（×2） | `unitree_h1_inspire` | `unitree_motorcmds`（h1_inspire_service 1.0.1）或 `inspire_sdkpy` | `joints` | unitree_sdk2py | [unitree.zh-CN.md](setup/unitree.zh-CN.md#inspire-灵巧手h1) | ✅ |
| AgiBot OmniPicker | 1 | AgiBot G1（×2） | `agibot_g1` | `agibot_gdk`（本体驱动） | `gripper` | GDK topics (cosine_bus) | [agibot_g1.zh-CN.md](setup/agibot_g1.zh-CN.md#4-观测与动作) | ✅ |
| AgileX PiPER 夹爪 | 1 | AgileX PiPER / ALOHA | `agilex_piper`、`agilex_aloha` | `agilex_piper_sdk`、`agilex_pyagxarm`（本体驱动） | `gripper` | piper_sdk / pyAgxArm | [agilex_piper.zh-CN.md](setup/agilex_piper.zh-CN.md#4-观测与动作)、[agilex_aloha.zh-CN.md](setup/agilex_aloha.zh-CN.md#4-观测与动作) | ✅ |
| WidowX 250S 夹爪 | 1 | Trossen WidowX 250S | `trossen_wx250s` | `trossen_dynamixel`（本体驱动） | `gripper` | dynamixel_sdk | [trossen_wx250s.zh-CN.md](setup/trossen_wx250s.zh-CN.md#4-观测与动作) | ✅ |
| Robotiq 2F-85 | 1 | Universal Robots 机械臂 | `ur_ur5e_robotiq` | `robotiq_urcap` | `opening` | 无（UR URCap socket，端口 63352） | [ur.zh-CN.md](setup/ur.zh-CN.md#8-夹爪robotiq-2f) | ✅ |
| Sharpa Wave | 22 | Universal Robots 机械臂（左右手） | `ur_ur5e_sharpa_mujoco`、`ur_ur5e_sharpa_left_mujoco`（仿真 ✅），`ur_ur5e_sharpa`、`ur_ur5e_sharpa_left`（真机 ⌛） | `sharpa_wave_sdk` | `joints` | Sharpa Wave SDK（`sharpa`，闭源） | [sharpa.zh-CN.md](setup/sharpa.zh-CN.md) | ⌛ |
| Robotiq 2F-85 | 1 | DROID 平台上的 Franka FR3 | `franka_fr3_droid` | `franka_droid`（本体驱动） | `gripper` | DROID 机器人服务 | [franka.zh-CN.md](setup/franka.zh-CN.md) | ✅ |
| Wuji 灵巧手（一代） | 20 | Universal Robots UR5e（左右手） | `ur_ur5e_wuji`、`ur_ur5e_wuji_left` | `wuji_sdk` | `joints` | wuji-sdk（USB；`pip install 'hirobot[wuji]'`） | [wuji.zh-CN.md](setup/wuji.zh-CN.md) | ❌ |

### 摄像头

摄像头是配置中带 `driver:` 的 `cameras` 条目；使用真机本体驱动时，每一帧都会进入
`Observation.images[<name>]`。摄像头源只读，所以在 `read_only` 下也能运行。
用于测试和仿真的替身（`video_file`、`array`）见 [api.zh-CN.md](api.zh-CN.md#扩展点相机末端执行器与音频)。

| 摄像头 | 安装位置 | 配置 | 源 | 传输 | 设置指南 | 真机验证 |
| --- | --- | --- | --- | --- | --- | :---: |
| Intel RealSense D435i / D405 | 任意位置，USB 接跑 hiRobot 的计算机 | `intel/d435i_realsense`, `trossen_wx250s` | `intel_realsense` | pyrealsense2，本地 USB；彩色 + 对齐到彩色的深度 | [ur.zh-CN.md](setup/ur.zh-CN.md#7-realsense-相机可选)、[trossen_wx250s.zh-CN.md](setup/trossen_wx250s.zh-CN.md#6-realsense-相机) | ✅（D435i） |
| Intel RealSense L515 | 任意位置，USB 接跑 hiRobot 的计算机 | `intel/l515_realsense` | `intel_realsense` | pyrealsense2 2.54.2，本地 USB；彩色 + 对齐到彩色的深度 | [ur.zh-CN.md](setup/ur.zh-CN.md#l515) | ✅ |
| Orbbec Dabai DC1 | 任意位置，USB 接跑 hiRobot 的计算机 | `orbbec/dabai_dc1`、`agilex_piper`、`agilex_aloha` | `orbbec_pyorbbecsdk` | pyorbbecsdk 1.x（OrbbecSDK 1.10），本地 USB；彩色 + 对齐到彩色的深度 | [agilex_piper.zh-CN.md](setup/agilex_piper.zh-CN.md#6-orbbec-相机)、[agilex_aloha.zh-CN.md](setup/agilex_aloha.zh-CN.md#6-三路-orbbec-dabai-dc1-相机) | ✅ |
| Stereolabs ZED 2i / ZED Mini | 任意位置，USB 接跑 hiRobot 的计算机 | `stereolabs/zed2i`、`stereolabs/zed_mini`、`franka_fr3_droid` | `stereolabs_zed` | pyzed（ZED SDK，NVIDIA GPU），本地 USB；左目彩色 + 对齐到它的深度 | [franka.zh-CN.md](setup/franka.zh-CN.md) | ✅ |
| Intel RealSense D435i | Unitree G1 头部 | `unitree_g1`, `unitree_g1_dex3` | `unitree_videohub` | unitree_sdk2py videohub（PC2 上的 `videohub_pc4`） | [unitree.zh-CN.md](setup/unitree.zh-CN.md#头部相机g1) | ✅ |
| Intel RealSense D435i | Unitree H1 头部 | `unitree_h1`, `unitree_h1_inspire` | `unitree_image_server` | 基于 ZeroMQ 的 JPEG（Unitree `image_server`，或 `scripts/camera_image_server.py`） | [unitree.zh-CN.md](setup/unitree.zh-CN.md#头部相机h1) | ✅ |
| Intel RealSense D457 | AgiBot G1 头部 | `agibot_g1` | `agibot_cosine` | 机器人计算机上的 cosine_bus topics | [agibot_g1.zh-CN.md](setup/agibot_g1.zh-CN.md#3-配置) | ✅ |
| Intel RealSense D405 | AgiBot G1 腕部（×2） | `agibot_g1` | `agibot_cosine` | 机器人计算机上的 cosine_bus topics | [agibot_g1.zh-CN.md](setup/agibot_g1.zh-CN.md#3-配置) | ✅ |

## 仿真机器人

MuJoCo 机器人运行与真机相同的 `Robot` 接口、安全门和 `layers:`，其名称、关节顺序和摄像头都取自
真机的配置。它有两种用法：

| 用法 | 方式 | 真机 |
| --- | --- | --- |
| 单独运行 | 一份 `*_mujoco` 配置（`unitree_g1_mujoco`、`unitree_g1_mujoco_standing`、`unitree_g1_dex3_mujoco`、`ur_ur5e_mujoco`、`agilex_piper_mujoco`、`agilex_piper_dual_mujoco`、`agilex_piper_dual_mujoco_ik`、`franka_fr3_hand_mujoco`、`franka_fr3_hand_mujoco_ik`、`trossen_wx250s_mujoco`、`robotstudio_so101_mujoco`、`robotstudio_so100_mujoco`、`fourier_gr1t1_mujoco`、`fourier_gr1t2_mujoco`、`fourier_gr2_mujoco`、`pollen_microduck_mujoco`、`pollen_reachy_mini_mujoco`、`mondo_beni_mujoco`、`engineai_pm01_mujoco`、`engineai_t800_mujoco`、`roboparty_rpo_mujoco`、`roboparty_rp1_mujoco`、`ur_ur5e_wuji_mujoco`、`ur_ur5e_wuji_left_mujoco`、`ur_ur5e_sharpa_mujoco`、`ur_ur5e_sharpa_left_mujoco`），或你的配置加一个 `sim/mujoco/...` 覆盖层 | 无 |
| 预演 | [`examples/rehearse_in_sim.py`](../examples/rehearse_in_sim.py)：读取一次真机姿态，用 `set_state` 让一个 `*_mujoco` 机器人从这个姿态起步，动作发出之前先在那里运行 | 只读 |

模型不随 hiRobot 发布。`hirobot assets fetch NAME`（`pip install 'hirobot[assets]'`）从
Hugging Face 数据集 `humanoidintelligence/hirobot-assets` 把它们连同许可证下载到
`~/.cache/hirobot/assets`，内置配置就在那里找。`hirobot assets list` 列出每一项以及是否已下载：

| 来源 | 名字 | 模型 |
| --- | --- | --- |
| [unitree_ros](https://github.com/unitreerobotics/unitree_ros)、[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco) | `unitree_g1`、`unitree_h1`、`unitree_h1_2`、`unitree_h2`、`unitree_go2`、`unitree_dex3` | G1（带 Dex3-1 和 Inspire 手）、H1、H1-2、H2、Go2、Dex3-1 |
| [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) | `menagerie_<目录名>` | `unitree_g1`、`unitree_h1`、`agilex_piper`、`aloha`、`franka_fr3`、`franka_fr3_v2`、`franka_emika_panda`（Franka Hand，以及装了它的 FR3）、`universal_robots_ur5e`、`trossen_wx250s`、`robotstudio_so101`、`trs_so_arm100`、`robotiq_2f85`、`robotiq_2f85_v4`、`realsense_d435i`、`sharpa_wave`（Sharpa Wave 双手，以及左右手各装一只的 UR5e） |
| [Wiki-GRx-Models](https://github.com/FFTAI/Wiki-GRx-Models) | `fourier_gr1`、`fourier_gr2` | Fourier GR1T1、GR1T2、GR2（GPL-3.0） |
| Inspire | `inspire_rh56dfx` | RH56DFX 灵巧手（URDF） |
| 相机厂商 | `camera_zed`、`camera_realsense`、`camera_orbbec` | 相机网格 |
| [microduck_rl](https://github.com/pollen-robotics/microduck_rl) | `pollen_microduck` | Pollen microduck（MJCF 是 Apache-2.0；网格是 CC BY-NC-SA 4.0，不可商用） |
| [Open-Beni](https://github.com/Mondo-Robotics/Open-Beni) | `mondo_beni` | Mondo Beni（MIT） |
| [engineai_robotics_native_sdk](https://github.com/engineai-robotics/engineai_robotics_native_sdk) | `engineai_pm01`、`engineai_t800` | EngineAI PM01、T800（BSD-3-Clause） |
| [rpo_description](https://github.com/Roboparty/rpo_description) | `roboparty_rpo` | RoboParty RPO（CERN-OHL-W-2.0） |
| [wuji-description](https://github.com/wuji-technology/wuji-description) | `wuji_hand` | Wuji 灵巧手一代（MIT），以及装了它的 UR5e |

除 AgiBot 外，每个内置 body 都在设备文件里写了模型（`model:`），下载后
`hirobot.model_path` 就能找到：

| Body | 模型 | `*_mujoco` 配置 |
| --- | --- | --- |
| Unitree G1 | unitree_ros `g1_29dof_rev_1_0.xml` | `unitree_g1_mujoco` 等（[配置方法](setup/unitree.zh-CN.md#5-mujocog1可选)） |
| Unitree H1 | unitree_ros 的 MJCF，腰关节改名为 `waist_yaw_joint` 的副本（`*_hirobot.xml`） | 暂无 |
| Unitree H1-2 | unitree_ros 的 `h1_2_handless.xml`，腰关节改名为 `waist_yaw_joint` 的副本（`h1_2_handless_hirobot.xml`） | `unitree_h1_2_mujoco`，骨盆固定；要有平衡控制器才站得住（[设置](setup/unitree.zh-CN.md#仿真-h1-2-和-h2无机器人)） |
| Unitree H2 | unitree_mujoco `h2_mujoco.xml` | `unitree_h2_mujoco`，骨盆固定；要有平衡控制器才站得住（[设置](setup/unitree.zh-CN.md#仿真-h1-2-和-h2无机器人)） |
| UR5e、AgileX PiPER、WidowX 250 S、SO-101、SO-100 | MuJoCo Menagerie | `ur_ur5e_mujoco`、`agilex_piper_mujoco`、`agilex_piper_dual_mujoco`、`agilex_piper_dual_mujoco_ik`、`trossen_wx250s_mujoco`、`robotstudio_so101_mujoco`、`robotstudio_so100_mujoco` |
| Unitree Go2 | unitree_mujoco `go2.xml` 放在平地上，去掉关节传感器和 keyframe（`go2_hirobot.xml`） | `unitree_go2_mujoco`，base 不固定；PD 能保持站姿，走路要叠策略 layer（[设置](setup/unitree.zh-CN.md#仿真-go2无机器人)） |
| Franka FR3 | MuJoCo Menagerie `franka_fr3`，关节改名为 `joint1`…`joint7` 的副本（`fr3_hirobot.xml`）；在法兰上装了 Menagerie 的 Franka Hand（`franka_emika_panda/fr3_hand_hirobot.xml`） | `franka_fr3_hand_mujoco`、`franka_fr3_hand_mujoco_ik` |
| 装 Sharpa Wave 手的 UR5e | 每只手一份 MJCF：MuJoCo Menagerie 的 UR5e，把 `sharpa_wave/right_hand.xml` 或 `left_hand.xml` 挂在它的 `attachment_site` 上（`ur5e_sharpa_right_hirobot.xml`、`ur5e_sharpa_left_hirobot.xml`）；22 个手指关节是模型自己的关节（[sharpa.zh-CN.md](setup/sharpa.zh-CN.md#仿真)） | `ur_ur5e_sharpa_mujoco`、`ur_ur5e_sharpa_left_mujoco` |
| UR5e 加 Wuji 手 | Menagerie `ur5e.xml`，法兰上装 wuji-description 的 `right.xml` 或 `left.xml`（`ur5e_wuji_right.xml`、`ur5e_wuji_left.xml`；`wuji_hand` 会一起下 UR5e） | `ur_ur5e_wuji_mujoco`、`ur_ur5e_wuji_left_mujoco` |
| Unitree H1（带 Inspire 手） | unitree_ros `h1_with_hand.xml`，加载时把腰关节改名（`model: joint_names`）；手的 `joint_map` 驱动每只手的 12 个手指关节 | 暂无 |
| Fourier GR1T1、GR1T2 | Fourier 的 URDF（没有 MJCF），由 MuJoCo 编译，每个关节加一个 PD 电机 | `fourier_gr1t1_mujoco`、`fourier_gr1t2_mujoco`；固定在世界里（URDF 没有自由关节）；`safety.sim_check` 需要 MJCF（[fourier.zh-CN.md](setup/fourier.zh-CN.md#7-mujoco-仿真gr1gr2)） |
| Fourier GR2 | Wiki-GRx-Models 的 `gr2v3_8_7.xml`，没有执行器：每个关节加一个 PD 电机 | `fourier_gr2_mujoco`；固定在世界里（MJCF 没有自由关节）（[fourier.zh-CN.md](setup/fourier.zh-CN.md#7-mujoco-仿真gr1gr2)） |
| Pollen microduck | microduck_rl 的 `scene.xml`（机器人带地面） | `pollen_microduck_mujoco`；要有走路策略才站得住，比如 hiWBC 的 `microduck_loco` |
| Mondo Beni | Open-Beni 的 `beni.xml`，每个关节一个力矩电机、用训练电机参数的副本（`beni_hirobot.xml`） | `mondo_beni_mujoco`；要有平衡控制器才站得住，比如 Open-Beni 的策略（[mondo_beni.zh-CN.md](setup/mondo_beni.zh-CN.md)） |
| EngineAI PM01、T800 | SDK 的 MuJoCo 场景合成一个文件：展开 include、并入它的地面（`pm01_edu_hirobot.xml`、`t800_hirobot.xml`） | `engineai_pm01_mujoco`、`engineai_t800_mujoco`；要有走路控制器才站得住，比如 engineai_rl_lab 的 AMP 策略（[engineai.zh-CN.md](setup/engineai.zh-CN.md)） |
| RoboParty RPO | rpo_description 的 `rpo.xml`，去掉没用到的高度场和执行器传感器的副本（`rpo_hirobot.xml`） | `roboparty_rpo_mujoco`；要有平衡控制器才站得住，比如 RoboParty 的走路策略（[roboparty_rpo.zh-CN.md](setup/roboparty_rpo.zh-CN.md)） |
| RoboParty RP1 | rp1_description 的 `rp1_flat.xml`，要手动放好（上游没有 LICENSE 文件），不在资产数据集里 | `roboparty_rp1_mujoco`；要有平衡控制器才站得住，比如 RoboParty 的走路策略（[roboparty_rp1.zh-CN.md](setup/roboparty_rp1.zh-CN.md)） |
| Pollen Reachy Mini | Pollen 的 `reachy_mini.xml`，从已安装的 `reachy_mini` 包里读取（`pkg://`），不在资源数据集里 | `pollen_reachy_mini_mujoco`（`pip install reachy-mini`） |
| AgiBot G1、X1 | 无：没有许可证允许转载的模型 | 无 |

其他人形机器人没有 `*_mujoco` 配置，因为没有哪个来源给出能让它们站住的增益。机械臂配置里夹爪不受指令控制：
仿真把夹爪关节保持在初始位置。
无依赖的 `toy` 驱动是所有随附配置的默认驱动，
它在进程内对关节目标做积分，用于测试。
