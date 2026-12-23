# Changelog

User-facing changes in each hiRobot release, newest first. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Before 0.1.0, any
release may change the API incompatibly; such changes are listed under
"Removed" or "Changed" and marked **breaking**.

## [0.0.21] - 2026-12-23

The `mink_ik` layer can drive the arms of a humanoid whose legs and waist a
whole-body controller owns.

### Added

- `mink_ik` `base:` (an MJCF body name, e.g. `torso_link`): targets and the
  `ee_poses` the layer reports are relative to that body. Every frame must be
  below it; the joints not below it are not solved for.
- `mink_ik` `max_ee_speed: [m/s, rad/s]`: how far an end-effector target may
  move per second. A far `CARTESIAN` target is approached over several commands
  and a large `CARTESIAN_DELTA` is cut short. Off by default.

### Changed

- `mink_ik` no longer solves for the joints the robot below lists in its
  `POSITION` mode's `ignored_joints`; they stay where they were measured.
  Before, it solved for them and the robot dropped the result.
- The `ik` extra accepts any mink from 0.0.13 (it required 1.4) and any mujoco
  from 3.1.6, so `mink_ik` runs in an environment pinned to an older mujoco
  (mink 0.0.13 on mujoco 3.3.1). The MuJoCo simulation driver still needs
  mujoco 3.16+.

## [0.0.20] - 2026-12-22

A robot says what kind it is, what each camera looks from and which limb each
joint belongs to, so a user interface can lay it out without guessing from names.

### Added

- `EmbodimentKind.QUADRUPED`. A body device file may set `kind:` (`humanoid`,
  `arm` or `quadruped`); without it the floating base decides, as before.
- `Camera.role`: where a camera looks from (`head`, `wrist`, `chest`, `scene`,
  `base`), the camera key `role:`, usually set per robot in `overrides`. The
  built-in robot configs and the examples set it.
- `Joint.group`: the limb a joint belongs to (`left_arm`, `right_arm`, `arm`,
  `left_leg`, `front_left_leg`, ..., `waist`, `head`, `left_hand`, `gripper`,
  `wheel`), the joint key `group:`. Every joint of the built-in body and
  end-effector files has one.
- MCP `describe_robot` gives each joint's `group` and each camera's `role`.
  hiRobot itself reads neither; both are free strings.

### Changed

- **breaking** `unitree_go2` and `unitree_go2_mujoco` report `kind`
  `quadruped` (they reported `humanoid`).

## [0.0.19] - 2026-12-22

A driver can say which joints an action mode does not command.

### Added

- `ActionModeInfo.ignored_joints`: the joints an action mode takes no command
  for; their `joint_target` values are accepted and dropped (e.g. the leg and
  waist joints under `position` when a whole-body controller owns them). MCP
  `describe_robot` shows it; a name that is not one of the robot's joints is
  an error.

## [0.0.18] - 2026-12-20

The Unitree Go2, grippers and dexterous hands that open and close in MuJoCo,
two PiPERs at one table, the FR3 with the Franka Hand, and simulated touch on
the Inspire hands.

### Added

- Unitree Go2 (EDU): `unitree_go2` on hardware (sport mode skills and
  `SportClient.Move`; not yet run on hardware) and `unitree_go2_mujoco`.
- Grippers move in MuJoCo: `Action.gripper` drives the model's finger
  actuator and `Observation.gripper` reports the opening, for the PiPER,
  WidowX 250 S and the UR5e with the Robotiq 2F-85. Device files give this as
  `model.grippers` (body) or `model.gripper` (end effector).
- Dexterous hands open and close through `Action.gripper` (0 fist, 1 open)
  when their device file gives `grasp: {open, closed}`, on hardware and in
  simulation; the Unitree Dex3-1 hands have both poses (the fist is not yet
  tried on hardware).
- MuJoCo configs `agilex_piper_dual_mujoco` (two PiPERs at one table) and
  `franka_fr3_hand_mujoco` (FR3 with the Franka Hand, DROID camera layout),
  and the same two with the `mink_ik` layer for Cartesian control
  (`agilex_piper_dual_mujoco_ik`, `franka_fr3_hand_mujoco_ik`; extra `ik`).
- Inspire RH56DFX in simulation: `tactile["<hand>_force"]` reads six MuJoCo
  touch spheres, in N (the four finger pads, the thumb tip, and the thumb's
  first segment for `thumb_rotation`, an approximation); not yet compared with
  the hardware readings. Example `examples/unitree_h1_inspire_grip.yaml` closes
  both hands on a bar.
- `sim.scene` accepts `pkg://` paths; the table scene ships with the package.
- Simulation assets v7: adds the Go2 (v6) and the Franka Hand with
  `fr3_hand_hirobot.xml` (v7).

### Changed

- In a simulated robot, a tactile sensor with `sim:` sites reports `units` N;
  the device file's `units` (such as `raw`) is the hardware's.

## [0.0.17] - 2026-12-18

Force and tactile readings in `Observation` (simulation, recording, live and
MCP), the Sharpa Wave and Wuji hands, more humanoids in MuJoCo, a live monitor
for viewers in another process, and one IK layer over a dual-arm simulation.

### Added

- Sharpa Wave hand (22 joints): driver `sharpa_wave_sdk` (Sharpa's Wave SDK),
  left and right hand configs, and a UR5e with either hand on hardware
  (`ur_ur5e_sharpa`, `ur_ur5e_sharpa_left`) and in MuJoCo
  (`ur_ur5e_sharpa_mujoco`, `ur_ur5e_sharpa_left_mujoco`).
- Wuji Hand, first generation (20 joints): driver `wuji_sdk` (wuji-sdk over
  USB, new extra `wuji`; not yet run on hardware), left and right hand configs,
  and a UR5e with either hand (`ur_ur5e_wuji`, `ur_ur5e_wuji_left` and their
  `_mujoco` configs).
- MuJoCo configs for Unitree H1-2 and H2 (`unitree_h1_2_mujoco`,
  `unitree_h2_mujoco`) and Fourier GR1T1, GR1T2 and GR2
  (`fourier_gr1t1_mujoco`, `fourier_gr1t2_mujoco`, `fourier_gr2_mujoco`).
- Simulation assets v5 (`hirobot assets fetch`): adds the Sharpa Wave and Wuji
  hand models.
- `hirobot.mcp.serve_while(robot, work)`: serve a robot over MCP while
  `work(url)` runs on another thread, with the robot's calls on the calling
  thread; the server closes however `work` ends. See docs/mcp.md.
- MCP over HTTP: an optional bearer token (`token=` on `start_mcp`,
  `serve_mcp`, `serve_while`; `hirobot mcp` reads `HIROBOT_MCP_TOKEN`), and the
  error code `EPISODE_OVER` for a command after a benchmark ended the episode.
- `hirobot.record.live`: `LiveMonitor` / `attach()` serve a running robot's
  state, camera frames (small JPEGs), commands and caller events as JSON lines
  on a Unix socket, for a viewer in another process (hiUI). A `heartbeat` goes
  to a client sent nothing for `heartbeat_s` (1 s). New extra `live` (Pillow).
  See docs/live.md.
- `model: {frictionloss: ...}` on a body: the joints' dry friction in simulation,
  one number or one per joint, over the MJCF's own (like `armature`). H2 keeps
  its MJCF's 0.2; a robot config can set `frictionloss: 0` under the body's
  `overrides: {model: ...}`.
- Force and tactile sensing: `Observation.wrench` (`[fx, fy, fz, tx, ty, tz]`
  per sensor) and `Observation.tactile` (an array per sensor), declared as
  `force_sensors:` in body and end-effector device files (`ForceSensor`:
  `kind`, `link` / `pos` / `quat`, `shape`, `units`, display ranges, `layout`
  of pads). In MuJoCo a wrench sensor is a site with `force` + `torque` (it
  reads what the subtree exerts on it, tool weight included) and a tactile
  sensor is `touch` spheres (`sim:`). Datasets get `observation.wrench` and a
  `observation.tactile` summary (sum / max per sensor and pad), and
  `hi.force_sensors` in `meta/hi/info.json`. Live: `hello.force_sensors`,
  `state.wrench`, `state.tactile` (summary), whole arrays with
  `tactile_full=True` (at most 5 Hz). MCP observations carry both.
- UR e-Series: the built-in F/T sensor is `wrench["tcp_force"]` (base frame).
  Inspire RH56DFX: the finger forces are `tactile["<hand>_force"]`.
- `RobotAssembly.model`: in one simulation world (`sim:`) the merged
  `MjModel`, so one root `mink_ik` with no `model:` solves every arm of a dual-arm
  config (`franka_ur5e_dual`, `ur5e_dual`); `part_frame(path)` gives a part's
  placement pose. Layers forward both.
- End-effector frames (`link` and `pose`) for UR e-Series (the tool flange),
  PiPER, SO-100, SO-101, WX250s, FR3 (DROID, the flange), GR1T1 and GR1T2, so
  they report `ee_poses` in simulation and `mink_ik` works on them with no
  `frames:`.

### Changed

- **breaking** UR (`ur_rtde`): `joint_torque` is NaN; it held the motor
  currents, which are now `extra["joint_current"]`.
- **breaking** Unitree Dex3: the pressure arrays moved from
  `extra["<hand>_pressure"]` to `tactile["<hand>_pressure"]`.
- Unitree H2 in simulation: per-joint armature 0.02 (head 0.01), the values the
  H2 walking policies are trained with, over the MJCF's 0.01.
- `mink_ik`: two end-effectors on one link (a UR's `tcp` and the gripper on its
  flange) move together instead of pulling against each other.
- Install from PyPI: the README and docs now use `pip install 'hirobot[...]'`;
  the source install is kept as a comment.

### Fixed

- `mink_ik` on WX250s: the fingers start outside their joint range in the MJCF,
  which made every solve fail; the start pose is clipped into range.

## [0.0.16] - 2026-12-13

`hirobot setup` installs and checks what a robot config needs on this computer,
`hirobot scan` recognises cameras, serial adapters and arm controllers, and the
MCP server gains `move_to_pose` and `check_reachable` for end-effector moves.

### Added

- `hirobot setup CONFIG...`: install and check what a robot config needs on this
  computer. It reads each driver's `manifest.yaml` and installs into the running
  Python: hiRobot extras and pip packages, SDKs that are a git checkout (cloned
  at the manifest's commit into `~/.local/share/hirobot/src`, then
  `pip install -e`), and sim models (`hirobot assets fetch`). Groups, udev rules,
  the robot network, CAN interfaces and the CycloneDDS C library are only
  checked; the fix is printed (often with `sudo`) and never run. Robot-side
  steps are printed as a checklist. `--check` reports only, `--dry-run` also
  lists the commands, `--json` prints the report; it asks before installing and
  only checks when stdin is not a terminal and `--yes` is not given. A config
  with a `wbc` layer hands that layer to hiWBC's setup when hiWBC is installed.
  Library: `hirobot.setup.run()`. See docs/setup/README.md.
- New extras `ur`, `piper`, `franka`, `fourier`, `dynamixel`, `realsense`;
  driver manifests gain machine-readable `setup`, `system`, `robot` and `probe`
  fields.
- `hirobot scan` also recognises hardware from the driver manifests' `probe:`:
  known USB devices (RealSense, Orbbec and ZED cameras, serial adapters of
  Dynamixel and Feetech arms) and, read-only, a UR controller's dashboard or a
  DROID server's ports. `--host IP` (repeatable) names addresses to ask. The
  report gains a `devices` part (`usb`, `network`, `notes`). See docs/api.md,
  "`hirobot scan` and `hirobot init`".
- `docs/` builds as a website (Jekyll + Just the Docs) with an English / 中文
  switch, search, and a link and anchor check (`docs/_check_links.sh`).
- MCP tool `move_to_pose` (category `act`): move end effectors to target poses
  in the base frame and wait until they are there, at a capped speed, with
  position and orientation tolerances and a timeout. Returns `reached`,
  `stopped` (`reached` / `timeout` / `stalled` / `refused` / `stop`), the
  error per end effector when it stopped (within tolerance when `reached`),
  and the new observation. Listed only on a robot that takes `cartesian` (e.g.
  with the `mink_ik` layer); `examples/mcp/ur5e_mink_ik_sim.yaml` is the MuJoCo
  UR5e with that layer. New `mcp:` keys `move_timeout_max`,
  `move_max_linear_speed`, `move_max_angular_speed`. See docs/api.md, "Moving
  to a pose".
- MCP tool `check_reachable` (category `observe`): whether the IK can put end
  effectors at target poses, without moving the robot. Returns `reachable` and,
  per end effector, `reachable`, `position_m` and `orientation_rad` of the
  closest solved pose. It checks IK convergence only (no collisions, no path).
  Listed only on a robot with an IK layer that can check; the library call is
  `MinkIkLayer.check_reachable()`. See docs/api.md, "Checking reachability".
- The sdist includes `examples/` (configs and scripts to copy); the wheel does not.

### Changed

- **Breaking (SPI, driver packages)**: a driver's `manifest.yaml` with a key
  hiRobot does not know (top level, `sdk`, `system` or `probe` entries) now fails
  to load with a `ValueError` naming the file, instead of the key being ignored.

### Fixed

- The docs gave `--body KEY=VALUE` for `examples/rehearse_in_sim.py` and
  `hirobot view`; the option is `--driver KEY=VALUE`.
- The `wav_mic`, `wav_speaker` and `video_file` drivers expand `~` in `path`, like the
  MuJoCo and Feetech drivers; `wav_speaker` creates the output directory.

## [0.0.15] - 2026-12-12

New robots: Mondo Beni (in MuJoCo, and the real robot as a base), EngineAI PM01
and T800, RoboParty RPO and RP1 in MuJoCo, and the SO-101 / SO-100 arms. Actions
can carry per-joint velocity targets for wheels, and the MCP server can run in a
background thread per episode.

### Added

- The Robot Studio SO-101 and SO-100 arms: `robotstudio_so101` and
  `robotstudio_so100` (real robot) and `robotstudio_so101_mujoco` /
  `robotstudio_so100_mujoco` (simulation, on the MuJoCo Menagerie models). The
  new driver `feetech_sts` talks to the six Feetech STS3215 servos over
  `feetech-servo-sdk` (`pip install 'hirobot[feetech]'`). It reads the lerobot
  calibration from the servos and never writes EEPROM; `lerobot_calibration`
  checks the servos against a lerobot calibration file. The gripper is
  `Action.gripper["ee"]` in `[0, 1]`. Not run on a real arm yet
  (docs/setup/robotstudio_so101.md).
- `Embodiment.action_mode_info` and `hirobot.ActionModeInfo`: a driver can say,
  per action mode, what its values mean on that robot: `range`, whether values
  outside it are `clipped`, `units`, `frame` and free-text `notes`. MCP
  `describe_robot` now returns an `action_mode_info` key with this, for the
  robot's own modes, and the `send_actions` action description tells the agent
  to read it. **This changes what an agent sees**: `describe_robot` has one more
  key, `{}` for every robot that sets nothing (all drivers in hiRobot today),
  and the `send_actions` schema text has one more sentence.
- Mondo Beni in MuJoCo: `mondo_beni_mujoco` (8 joints: hips, knees, wheels, gimbal),
  on Open-Beni's model at `4545b86` (MIT) with one torque motor per joint, the
  training armature and friction, and the knee spring (`beni_hirobot.xml`). `hirobot assets fetch
  mondo_beni` downloads it. Checked with Open-Beni's trained policy driven through
  hiRobot. Simulated sensors that the body's
  `model.sensors` names appear in `Observation.extra`; Beni's head gyro is
  `extra["head_angular_velocity"]`.
- Mondo Beni on the real robot: `mondo_beni_real` and the `mondo_nebi` driver,
  over the unofficial nebi library (`pip install 'hirobot[beni]'`, Python
  3.10+). Beni's firmware balances it and takes no joint commands, so the
  driver is a base with no joints: it takes `BASE_VELOCITY` `[vx, 0, wz]` and
  reports pitch, roll, forward speed and battery. Checked against nebi's
  simulator only, not on a Beni.
- EngineAI PM01 and T800 in MuJoCo: `engineai_pm01_mujoco` and `engineai_t800_mujoco`
  (with `engineai_pm01`, `engineai_t800` on the toy driver), on the models of
  EngineAI's native SDK, with engineai_rl_lab's training gains and default pose.
  `hirobot assets fetch engineai_pm01 engineai_t800` downloads the models. Checked
  with engineai_rl_lab's AMP walking policies driven through hiRobot: both stand and
  walk forward and turning while walking without falling. They do not turn in
  place, a command training never gives. PM01 walks 0.35 m/s on a 0.5 m/s
  command (docs/setup/engineai.md). There is no driver for the real robots.
- RoboParty RPO (Roboto Origin, 23 joints) and RP1 (28 joints) in MuJoCo:
  `roboparty_rpo_mujoco` and `roboparty_rp1_mujoco` (with `roboparty_rpo`,
  `roboparty_rp1` on the toy driver), with the gains and default pose of
  RoboParty's walking policies. `hirobot assets fetch roboparty_rpo` downloads
  RPO's model (`rpo_description` at `9634c8b`, CERN-OHL-W-2.0). RP1's model has
  no license file, so it is not in the asset dataset: clone `rp1_description`
  yourself (docs/setup/roboparty_rp1.md). Checked with RoboParty's walking
  policies driven through hiRobot: on a 0.5 m/s command RPO walks 0.48 m/s and
  RP1 0.43 m/s, and both turn on a ±0.5 rad/s command, tilting at most 7.3°.
  Holding the default pose with PD alone, both fall. There is no driver for the
  real robots.
- `Joint.drive`, `"position"` (default) or `"velocity"`: which joints follow
  `Action.joint_velocity` instead of a position target. Mondo Beni's wheels
  `LW` and `RW` say `drive: velocity` in the device file; loading refuses a
  `drive: velocity` joint whose `model.kp` is not 0. **This changes what an agent
  sees**: every joint in MCP `describe_robot` has one more key, `drive`
  (`"position"` for every joint but Beni's wheels). `hirobot info` lists the
  velocity joints.
- `safety.max_base_velocity` `[vx, vy, wz]`: the gate clips `Action.base_velocity`
  to it, one axis at a time.
- `hirobot.mcp.start_mcp(robot, ...)` runs the MCP server over streamable HTTP in
  a background thread and returns a handle with `url`, `port` and `close()`,
  so you can run one server per benchmark episode. It listens on 127.0.0.1 only
  by default, and `port=0` lets the system pick a free port. `close()` releases
  the MCP lease and does not disconnect the robot. `serve_mcp` is unchanged.
- `hirobot.mcp.CallerThreadExecutor` runs the robot calls of the MCP tools on
  the thread that creates it, while that thread pumps it (`run_until`). A
  simulator whose GL context belongs to the thread that created it (LIBERO and
  robosuite with EGL) needs this. Called from another thread, such a simulator
  returns wrong images (garbled pixels, or the same frame for every camera)
  and raises nothing. `stop` still acts at once. A call
  nobody picks up fails with `TIMEOUT`, and calls queued at `close()` fail with
  `BACKEND_UNAVAILABLE`. In both cases the call never runs.
- `Action.joint_velocity`: an optional per-joint velocity target `dq*` for
  `POSITION` / `PD` commands, used in the damping term
  `kd (dq* - dq)`; `None` keeps `dq* = 0` as before. A joint with `kp = 0` tracks
  it as a velocity while the others hold positions (a wheel beside legs). The
  `mujoco` simulation and `unitree_sdk2` (as LowCmd `dq`; Unitree sends the given dq
  only when joint_velocity is set, else 0 as before) take it; every other
  robot refuses an action that carries it (`SafetyError`), and
  `Robot.accepts_joint_velocity` says which. The safety gate refuses a wrong shape
  or non-finite values. The MCP `send_actions` tool takes it too.

### Changed

- `hirobot.assets.REVISION` is `v4`. The asset dataset at `v4` has the files of
  `v3` plus `mondo/` (Open-Beni's MJCF at `4545b86` and `beni_hirobot.xml`),
  `menagerie/robotstudio_so101` and `menagerie/trs_so_arm100`; `README.md` and
  `menagerie/SOURCE.md` list them.
- A missing RoboParty RP1 model (`roboparty_rp1_mujoco`) now says how to clone
  `rp1_description` into `~/.cache/hirobot/assets` and points to
  `docs/setup/roboparty_rp1.md`, instead of pointing to `hirobot assets list`: the
  dataset does not carry RP1. `hirobot.assets.BY_HAND` lists such models.

## [0.0.14] - 2026-12-11

A fix for MuJoCo models whose keyframes include the free joint, and the supported
robots page marks real robot and simulation support apart.

### Fixed

- `sim.fixed_base` on a model with keyframes no longer fails with `invalid qpos
  size` (`pollen_microduck` with `sim: {fixed_base: [body]}`, as hiApp's simulation
  mode sets it). The free joint's 7 qpos and 6 qvel values are now cut out of each
  keyframe with the joint; the other joints keep their keyframe values.

### Changed

- [docs/supported_robots.md](docs/supported_robots.md) marks the real robot and
  the simulation apart: ✅ for run on hardware or a `*_mujoco` config, ⌛ for a
  real robot not yet run on hardware.

## [0.0.13] - 2026-12-11

Two small Pollen Robotics robots: the Reachy Mini head and the microduck biped,
each on real hardware and in MuJoCo. Neither has been run on hardware yet.

### Added

- **Pollen Reachy Mini**: `pollen_reachy_mini` (real robot, through Pollen's SDK)
  and `pollen_reachy_mini_mujoco` (simulation), with the body model
  `body/pollen/reachy_mini` (9 motor joints). The driver `pollen_reachy_mini_sdk`
  needs the new `reachy_mini` extra (`reachy-mini>=1.16,<1.17`, Python 3.11+).
  Antenna angles use the model's sign; the driver converts to and from the SDK's.
- **Pollen microduck**: `pollen_microduck` (real robot, over Dynamixel) and
  `pollen_microduck_mujoco` (simulation, timestep 0.005 s), with the body model
  `body/pollen/microduck` (15 joints). The driver `pollen_dynamixel` reads all
  servos and the IMU in one sync read, and the first command sets gains and goals
  before torque is turned on. The duck needs a walking policy to stand, for
  example hiWBC's `microduck_loco`. Stop the robot's own `robotd` before connecting.
- `hirobot assets fetch pollen_microduck` downloads the microduck MJCF
  (microduck_rl). Its meshes are CC BY-NC-SA 4.0, for non-commercial use only.
- Model paths can be `pkg://<package>/<path>`: a file inside an installed Python
  package, found without importing it. Reachy Mini's MJCF is read this way from the
  installed `reachy_mini` package.
- [docs/supported_robots.md](docs/supported_robots.md) and the README hardware wall
  list both robots under "Small robots".

### Changed

- `hirobot.assets.REVISION` is `v3`. The asset dataset at `v3` has the same files
  as `v2`, plus `pollen/`.

## [0.0.12] - 2026-12-10

The ROS 2 driver no longer leaves its spin thread running after it disconnects,
and the README is shorter, with the details in three new pages under `docs/`.

### Changed

- The README keeps the introduction, architecture, supported robots, quick start
  and a table of next steps. The rest moved to new pages:
  [docs/getting_started.md](docs/getting_started.md) (first motion on a real
  Unitree G1, several robots as one, AI agents over MCP),
  [docs/architecture.md](docs/architecture.md) (the stack, core concepts and the
  repository tree) and [docs/add_a_robot.md](docs/add_a_robot.md) (adding a robot,
  hand, camera or SDK). The "Robot at a glance" table is only in
  [docs/api.md](docs/api.md#robot-at-a-glance). Each page has a Simplified Chinese version.
- [docs/supported_robots.md](docs/supported_robots.md) marks the robots not yet run
  on hardware as "Planned" instead of a target date.

### Fixed

- The shared ROS 2 spin thread (`hirobot-ros2`) stops when the last ROS 2 driver
  disconnects. When the application had called `rclpy.init()` itself, hiRobot
  rightly left the context running, but the thread kept spinning until the process exited.

## [0.0.11] - 2026-12-08

An MCP agent gets depth images and the pose of each camera at the moment of
the images, and every MCP result has one shape with an error code. Observations say which frame the base pose is in, and the Unitree
G1 reports its odometry. The safety gate checks real, asymmetric joint ranges
and no longer range-checks PD targets.

### Added

- **Depth over MCP**: `get_observation`, `send_actions` and `reset` take
  `depth: true`. Each included camera with depth adds a `resource_link` to a
  `.npy` (`application/x-npy`): float32 metres along the optical axis, 0 where
  there is no reading, at the camera's full resolution and registered to its
  colour image, so the intrinsics from `describe_robot` apply. Clients read it
  with `resources/read`; the result itself never carries the array. The link's
  `_meta` gives `camera`, `dtype`, `shape`, `unit`, `frame` and `stamp`
  (`{t, seq}`) to pair it with its colour image. The server keeps the last
  `depth_keep` depth images (`mcp:` config, default 8).
- **Camera poses over MCP**: an observation result with images or depth carries
  `camera_poses`, `{camera: [x, y, z, qx, qy, qz, qw]}`, each camera's optical
  frame in the robot's base frame, computed on the same observation as the images.
- **`hirobot.camera_pose_in_base(source, camera, obs)`**: a camera's pose in the
  robot's base frame at an observation, from forward kinematics of the body's
  MJCF at `obs.joint_pos` and the camera's mount. Returns `(pos, quat)`, the
  transform base <- camera, quaternion `[x, y, z, w]`. For a head or wrist
  camera whose link moves.
- **`Observation.base_frame`**: `"world"` (simulator ground truth) or `"odom"`
  (drifting odometry, as in ROS REP 105), the frame of `base_position` and
  `base_orientation`; `BASE_POSE` targets are in the same frame. Every driver
  that reports `base_position` also sets `stamps["odom"]`. The recorder writes the
  episode's first value as `hi.base_frame` in `meta/hi/info.json`, and MCP
  observations include it.
- **Unitree G1 odometry**: the `unitree_sdk2` driver subscribes to
  `rt/odommodestate` and, while the newest reading is at most 0.2 s old
  (`odometry_max_age_s`), fills `base_position`, `base_linear_velocity`,
  `base_frame: "odom"` and `stamps["odom"]`. It forwards the reading as is. On by
  default, read-only mode included; `odometry: false` turns it off.
- **Simulated odometry drift**: `sim: {odom: {drift: {pos_std, yaw_std, seed}}}`
  (the `odom` option of a standalone `mujoco` body) adds a planar random walk to
  the base pose, reported as `"odom"`, with the truth in
  `extra["world_base_position"]` / `extra["world_base_orientation"]`.
  `reset(seed)` restarts it. Off by default.
- **MCP tool annotations**: every tool sets all four MCP hints (read-only,
  destructive, idempotent, open-world) and has an `outputSchema`; its category
  is in `_meta.category`.
- **Depth in MuJoCo**: a camera declared `depth: true` also renders
  `Observation.depth` with the same stamp as its colour image. The G1 sim configs
  (`unitree_g1_mujoco*`, `unitree_g1_dex3_mujoco`) turn it on for the head camera.

### Changed

- **breaking** (application API): **MCP results have one shape**, the one the
  hi* MCP servers share. `structuredContent` is `{ok, code, message, data,
  frames}` on success and on failure; what a tool returned before is now
  `data`. A failure has a `code`: `INVALID_INPUT`, `BUSY`, `LEASE_PREEMPTED`,
  `SAFETY_REFUSED`, `FAULT`, `SKILL_REFUSED`, `BACKEND_UNAVAILABLE` or
  `INTERNAL` (`hirobot.mcp.ERROR_CODES`). `frames` names the frame of a `data`
  field (`base`, `world`, `odom`, `camera:<name>`). The text block starts with
  `<tool>: ok` or `<tool> failed: <CODE>: <message>`, then `data` as JSON.
  See docs/api.md "Results and error codes".
- **breaking** (application API): a `send_actions` step the robot refused makes
  the whole result an error (`isError`, the step's code), where it used to be a
  success with `stopped: "refused"`. `data` still has `sent`, `of`, `stopped`,
  `error` and the new observation. `data.execution_uncertain: true` marks a
  failure that may have moved the robot.
- The `_meta.frame` of an MCP depth image is `camera:<name>`.
- **`safety.joint_limit` takes a real joint range**: besides one symmetric
  number, it takes one number per joint, a `[lower, upper]` pair per joint, or
  `"embodiment"` for each joint's own `Joint.position_limit`. The G1 MuJoCo configs
  use `"embodiment"`. A target up to 0.05 rad (`RANGE_TOLERANCE`) past a joint's
  own mechanical limit is clipped into the range instead of refused, so holding
  a measured pose that rests slightly past a stop works. A tighter bound you
  write yourself is enforced exactly. A lease envelope can tighten one side of
  an asymmetric range.
- **breaking** (application API): `joint_limit` no longer applies to `PD` joint
  targets. A PD target is a pull, and a walking policy routinely aims past the
  joint range to ask for torque. `max_joint_step` and `max_joint_error` still
  apply to PD.
- A scalar `joint_limit` refusal names the joint that is furthest over.

## [0.0.10] - 2026-11-28

The `sim` extra installs again on every Python it supports.

### Changed

- **breaking**: the `sim` extra needs mujoco 3.16 or newer and Python 3.10 or newer
  (`mujoco>=3.16; python_version >= '3.10'`; the `ik` extra and the MuJoCo driver's
  `minimum` follow). On Python 3.9, `pip install 'hirobot[sim]'` picked mujoco 3.5,
  which has no 3.9 wheel, and failed building it from source. Before 3.16, mujoco
  dropped the directories from URDF mesh paths, so the Fourier GR1 models did not
  load, and the H1-2 and GR1T2 models did not hold their home pose. On Python 3.9
  the extra now installs nothing; everything except simulation works as before.

## [0.0.9] - 2026-11-28

Whole-body controllers on a part of an assembly keep running in simulation, and
an app can read them. Plugin packages can ship their own configs. Several robots
hold their pose better in MuJoCo.

### Added

- **`Robot.idle_step()`**: in simulation, one control period passes under the last
  command and each layer steps its controller; on a real robot it does nothing. It
  sends no command, so it works while another lease holds the robot.
- **`PartView.layer`**: `robot.part("g1").layer` is a read-only view (`LayerView`) of
  the layer on that part (`layers: [{type: ..., part: g1}]`), or `None`. It has
  `type`, `action_modes`, `direct_joints`, `motion_spaces`, `cartesian_targets`,
  `fault`, `get_status()`, `list_layer_skills()`, `layer_skill_running` and
  `get(name)` for a public attribute. It cannot command.
- **Configs from plugin packages**: a package registered under the `hirobot.configs`
  entry-point group ships a config directory. `available_configs()`, `make_robot("name")`
  and `defaults:` find its configs; a built-in config with the same name wins.
  `available_configs(plugins=False)` lists only hiRobot's own.
- **`hirobot.testing.assert_forwards(wrapper, inner, *, changes=())`** and `FORWARDED`:
  checks that a wrapper passes every public `Robot` method and property up
  unchanged. docs/api.md, "Wrappers outside a config": code that wraps a `Robot`
  to hand it on (a benchmark's evaluator) subclasses `Layer`.

### Changed

- Simulation gains for `unitree_h1_2` (with rotor inertia), `franka_fr3_droid` (the
  MJCF's actuator gains) and `fourier_gr1t1` / `fourier_gr1t2`. Under the defaults
  H1-2's wrists oscillated, FR3's joint2 sagged 1.4 rad and the GR1 waists 0.3 rad.
- `Layer` forwards `accepts_parts`, `command_timeout_s` and `part()`. A whole-robot
  layer over an assembly refused `Action.parts` before.

### Fixed

- A layer on a part now steps its controller in simulation when an action does not
  name its part, as docs/api.md says; the part below it was stepped directly before.
- A layer that does not override `_idle_step` raised `AttributeError` in simulation
  instead of letting time pass.
- With `sim: {fixed_base: [...]}`, the welded root's contacts with its child bodies
  are excluded again: the Unitree H1's waist could not turn.

## [0.0.8] - 2026-11-27

Simulation for more robots: the Unitree H1 with its Inspire hands, the Fourier
GR2 and the Trossen ALOHA run in MuJoCo, and cameras on arm, H1 / H2 and URDF
models no longer render black. The README introduces hiApp, the web interface.

### Added

- **`joint_map`** on an end-effector (simulation only): each hand joint drives a list of
  model joints, each to `offset + scale * value`, and reads back from the first. The
  Inspire RH56DFX hands use it, so `unitree_h1_inspire` runs in MuJoCo with
  `h1_with_hand.xml` (12 finger joints per hand, normalised 0 = closed, 1 = open).
  `safety.sim_check` refuses a robot with a `joint_map` for now.
- **`model: {joint_names: {old: new}}`** renames MJCF joints (and the actuators naming
  them) before the model compiles.
- **`hirobot.sim.world_spec.world_spec(config)`**: the composed, uncompiled MjSpec of every
  body of a config (prefixes, placement poses, `fixed_base`), without the default stage,
  plus its joint names. For viewers of multi-body configs.
- New configs `fourier_gr2` and `trossen_aloha`. Default camera placements for
  `agilex_piper`, `franka_fr3_droid`, `franka_ur5e_dual` and `trossen_wx250s` (wrist camera).
- README: a Web interface section on
  [hiApp](https://github.com/humanoidintelligence/hiApp), which drives any hiRobot
  config from a browser.

### Changed

- A simulation world whose models bring no floor, light or sky gets a default stage
  (`hirobot.sim.stage`). Cameras on Menagerie arms, H1 / H2 and URDF models rendered
  black before.
- The shared simulation world compiles a URDF-only body too (adding position motors);
  `safety.sim_check` still needs an MJCF.
- Actuators no view drives (H1 wrist joints, Menagerie grippers) hold their start pose with
  a fixed PD instead of getting zero torque.

## [0.0.7] - 2026-11-26

Episode recording as LeRobot datasets, an IK layer for end-effector targets, an
MCP server, a generic ROS 2 body driver, camera intrinsics, and simulation
models for every built-in body except AgiBot, downloaded with
`hirobot assets fetch`. Arms (UR5e, PiPER, WidowX 250S) can now run in MuJoCo.

### Added

- **Recording** (`hirobot.record`, `pip install 'hirobot[record]'`):
  `Recorder(robot, root)` records episodes (`start(task)` / `stop()` /
  `cancel()`) and writes each one as a LeRobot v3.0 dataset (parquet + H.264
  video) without importing `lerobot`. State, commands and images are aligned to
  a frame grid; save-time quality flags go to `meta/qc.jsonl`, and
  `append_verdict()` adds a human verdict. Episodes are saved in a child
  process, so the control loop is barely slowed while one saves. Example:
  `examples/record_g1.py` on the MuJoCo G1.
- **Listeners**: `robot.add_listener(on_observation=..., on_command=...)`
  reports every top-level `get_observation()` and every top-level
  `send_action` / `hold` as a `CommandRecord`, refusals included, without
  sitting in the command path. `hirobot.core.features` (`observation_features`,
  `flatten_observation`, `action_features`, `flatten_action`,
  `image_features`) flattens `Observation` / `Action` into named vectors in the
  LeRobot layout.
- **`mink_ik` layer** (`pip install 'hirobot[ik]'`, Python 3.11+): turns
  `CARTESIAN` / `CARTESIAN_DELTA` end-effector targets in the base frame into
  one `POSITION` action, solved by mink IK on a MuJoCo model (the
  simulation's own, an MJCF, or a config name). The floating base stays
  frozen; a solver failure resends the previous target. Example:
  `examples/mink_ik_g1.py`.
- **MCP server** (`pip install 'hirobot[mcp]'`, the server needs Python 3.10+):
  `hirobot mcp <config>` or `serve_mcp(robot)` serves a robot's tools
  (describe, observe, status, act, hold, stop, skills, reset) over stdio or streamable HTTP, set up
  by the config's `mcp:` section. HTTP listens on 127.0.0.1 by default.
  Example: `examples/mcp/`; guide: `docs/mcp.md`.
- **Generic ROS 2 body driver** (`ros2`): a ROS 2 robot is driven from its
  config alone. State components (`joint_state`, `imu`, `odometry`) and command
  components (`joint_trajectory`, `float_array`, or a custom message filled
  from a field map) list the topics; joints are matched by name. Guide:
  `docs/setup/ros2.md`.
- **Camera intrinsics and extrinsics**: `Robot.camera_info(name)` returns a
  `CameraInfo` (`CameraIntrinsics`, where they came from, the mount pose,
  depth). Intrinsics come from the camera file's `intrinsics:`, else the
  driver (RealSense, Orbbec and ZED read them from the device), else an ideal
  pinhole from the mount's `fovy`, rescaled to the declared image size.
- **Speaker volume**: speakers may support `volume` / `set_volume(level)`
  (0-100), shown by `supports_volume`. The Unitree G1 speaker sets the
  hardware volume and restores it on close; the WAV, null and sounddevice
  speakers apply a software gain.
- **Simulation models** (`pip install 'hirobot[assets]'`):
  `hirobot assets list` and `hirobot assets fetch NAME | --all` download the
  MJCF / URDF models from the `humanoidintelligence/hirobot-assets` dataset on
  Hugging Face into `~/.cache/hirobot/assets`. `HIROBOT_ASSETS_REPO` picks
  another dataset with the same layout.
- Every built-in body except the AgiBot G1 and X1 now has a `model:`: UR5e,
  PiPER and WidowX 250S (MuJoCo Menagerie), Unitree H1, H1-2 and H2, Franka
  FR3, and Fourier GR1T1 / GR1T2 (URDF only). New configs `ur_ur5e_mujoco`,
  `agilex_piper_mujoco` and `trossen_wx250s_mujoco` run those arms in MuJoCo
  (`hirobot sim <config>`); the gripper does not move in simulation.
  `docs/supported_robots.md` lists where each model comes from.
- An `all` extra: `pip install 'hirobot[all]'` installs every optional feature
  (about 1 GB). The README's install line uses it; the core install is
  unchanged.
- **Model paths**: `Embodiment.model` (a `ModelRef`: `kind` mjcf / urdf,
  `path`, `package_roots`) and `hirobot.model_path(config)` give a body's model
  file without building the robot; `hirobot.available_configs(group)` lists the
  built-in config names. A device file's `model:` may give a `urdf:` (with
  `package_roots`) instead of an `mjcf:`. `hirobot info` prints the model path.
- **`hirobot scan` and `hirobot init`**: `scan` looks at this computer and the
  robot network read-only (network cards, the Unitree subnet, installed driver
  SDKs, ROS 2, cameras, audio) and prints a report with suggestions. `init`
  scans, writes a local config for a Unitree robot and checks it read-only.
- **Per-model health thresholds**: `Joint.temperature_limit` and
  `Embodiment.battery_soc_limit`, each an optional `(warn, shutdown)` pair. When
  `safety:` sets no `max_joint_temperature` / `min_battery_soc`, the
  `SafetyGate` takes the shutdown value from the embodiment.
- **Unitree G1 `turn` skill**: turns on the spot by an angle, closed-loop on
  the IMU yaw. `walk` and `turn` now report the expected duration of each run
  in `duration_s`. Not yet tried on a real G1.

### Changed

- **Breaking**: the AgiBot X1 now uses the `ros2` driver; `agibot_aimrt` and
  `AgibotX1Robot` are removed. `/joint_states` is matched by joint name
  instead of message order, and `spin_timeout` is now `connect_timeout_s`.
- **Breaking**: the Unitree G1 model moved from
  `~/.cache/hirobot/unitree_ros/...` to `~/.cache/hirobot/assets/unitree_ros/...`
  (`hirobot assets fetch unitree_g1`). Local configs that point at the old
  path need updating.
- Simulated cameras render at their own frame rate (`Camera.fps`, else
  `sim.camera_fps`, default 30) and repeat the last image in between, as a real
  camera does. A camera's `stamps[...].seq` counts its own frames.
  `camera_fps: null` renders on every observation, as before.
- `sim_check` refuses a body whose `model:` has only a `urdf`, when the robot
  is built.
- The `mink_ik` layer's `model:` may name a config (`.yaml`) as well as an MJCF.
- The H1 setup guide no longer asks you to edit the MJCF by hand: the dataset
  ships `h1_hirobot.xml` with the waist joint renamed.

### Fixed

- The MuJoCo and toy simulators fill `base_linear_acceleration` as an IMU
  reads it (specific force in the base frame, gravity included); it was
  missing.
- Unitree G1 gestures longer than 3 s (such as `high_wave`) no longer report
  "refused (RPC code 3104)" while the robot performs them.
- `unitree_g1_dex3` now carries the G1 model with both Dex3-1 hands. It had
  the bare 29-DoF model, so the 3D view drew no hands and
  `make_robot(..., sim=True)` failed on the 43 joints.

## [0.0.6] - 2026-11-15

Trossen WidowX 250S support, with its gripper and RealSense D435i cameras. The
project subtitle is shorter.

### Added

- **Trossen WidowX 250S arm** (new driver `trossen_dynamixel`): talks to the
  arm's Dynamixel servos directly with Robotis' `dynamixel_sdk` over a U2D2
  (Protocol 2.0, 1 Mbit/s), with no ROS and no Interbotix stack. It reads
  joint positions and velocities, the gripper opening, motor temperatures, bus
  voltage and per-servo torque and error state. It commands the six joints in
  `ControlMode.POSITION` and the gripper through `Action.gripper["ee"]` (0
  closed, 1 open). `connect()` and reading enable no torque and send no goal,
  so the arm stays limp until the first `send_action`. That call enables torque
  at the current position, so the arm does not jump. Configs
  `body/trossen/wx250s` and `robots/trossen_wx250s` (the arm, its gripper and
  two RealSense D435i cameras, wrist and scene). Verified on a real WidowX
  250S: readout, gripper calibration and commands, POSITION moves of single
  joints, and one D435i streaming colour and depth. `estop()` holding a moving
  arm has not been tried on hardware.
- `docs/setup/trossen_wx250s.md`: a setup guide for the WidowX 250S
  (prerequisites, power-on and safety, configuration and gripper calibration,
  observation and action, a minimal loop, cameras, troubleshooting).

### Changed

- The project subtitle is now "A Unified Interface Layer for Controlling
  Diverse Robots" (it was "... from VLA Models and Agents"), in the README
  title, the citation, the package description and `hirobot --help`. Update
  the title if you cite hiRobot.
- The WidowX 250S is marked hardware-verified (✅) in the README and
  `docs/supported_robots.md`, and links to its setup guide. The photo wall gets
  the WidowX 250S gripper. The end-effector table there gets a WidowX 250S
  gripper row, and the RealSense D435i camera row lists `trossen_wx250s`.

## [0.0.5] - 2026-11-14

The skill methods are renamed. Joints can describe their rotation axis and
parent link, and the Unitree G1's joints now carry limits, torque limits and
axes.

### Added

- `Joint.axis` and `Joint.parent_link`, both optional and allowed in body
  configs. `axis` is the unit vector the joint turns about, in the frame of the
  link the joint moves (as URDF `<axis>` and MJCF `axis`), not the world frame.
  `parent_link` is the link the joint hangs from (URDF `<parent>`).
- The Unitree G1 body (`body/unitree/g1`) gives every one of its 29 joints a
  `position_limit`, `torque_limit`, `axis` and `parent_link`, taken from
  `g1_29dof_rev_1_0.urdf` in Unitree's `unitree_ros`. Nothing in hiRobot clips
  commands to these per-joint limits; they describe the robot.

### Changed

- **breaking**: the skill methods are renamed. The one list of every skill
  (layer skills and the robot controller's own) is now "robot skills"; the
  skills the robot's own controller runs are now "onboard skills". Layer
  skills and the `RobotSkillSpec` / `RobotSkillResult` / `RobotSkillError`
  types keep their names.

  | 0.0.4 | 0.0.5 |
  |---|---|
  | `list_skills()` | `list_robot_skills()` |
  | `run_skill(name, args)` | `run_robot_skill(name, args)` |
  | `stop_skill()` | `stop_robot_skill()` |
  | `skill_running` | `robot_skill_running` |
  | `has_robot_skills` | `has_onboard_skills` |
  | `list_robot_skills()` | `list_onboard_skills()` |
  | `run_robot_skill(name, args)` | `run_onboard_skill(name, args)` |
  | `stop_robot_skill()` | `stop_onboard_skill()` |
  | `_run_robot_skill` (driver SPI) | `_run_onboard_skill` |

  `CommandLease.run_skill` is now `run_robot_skill`, and
  `CommandLease.run_robot_skill` is now `run_onboard_skill`.

  **Watch out:** `list_robot_skills`, `run_robot_skill` and `stop_robot_skill`
  still exist but now mean the whole list. Code written for 0.0.4 that calls
  them gets layer skills too, with no error. A driver that overrides
  `list_robot_skills` or `_run_robot_skill` must rename them to
  `list_onboard_skills` / `_run_onboard_skill`; otherwise its skills no longer
  show up.
- `Joint` now refuses a `position_limit` whose lower bound is above the upper,
  a `torque_limit` that is not above 0, and an `axis` that is not a unit
  vector, so a body config with such values fails to load. Every built-in
  config passes.
- `docs/setup/unitree.md`: which FSM state the G1 onboard skills need (gestures
  only in 500, 501 or 801), a stand-up sequence verified on one G1, that
  `SetFsmId` returns 0 even when ignored, the arm error codes 7400-7404, and
  why the head camera stays down after `videohub_pc4` fails to start 30 times.

## [0.0.4] - 2026-11-13

Franka FR3 and AgileX PiPER support, with ZED and Orbbec cameras. The Franka
FR3 now runs through a DROID robot server; the libfranka driver is removed.

### Added

- **AgileX PiPER arm** (new driver `agilex_piper_sdk`): AgileX's `piper_sdk`
  over SocketCAN. Joints, the flange pose and the gripper; POSITION joint moves
  planned by the arm's controller at a set speed, `Action.gripper` for the
  gripper. `connect()` and reading send nothing on the bus. Configs
  `body/agilex/piper` and `robots/agilex_piper` (arm, gripper and an Orbbec
  scene camera). Verified on a real PiPER: readout, a 10 cm lift and back, and
  the gripper. `estop()` is not yet checked on hardware.
- **Orbbec cameras** (new driver `orbbec_pyorbbecsdk`): the 1.x `pyorbbecsdk`
  bindings over local USB, picked by USB port or serial; colour, with optional
  depth in metres aligned to colour. Config `camera/orbbec/dabai_dc1`. Verified
  on a Dabai DC1 at 640x480 and 1280x720, 30 fps with depth.
- **Franka arms on a DROID station** (new driver `franka_droid`): a client of
  [DROID](https://github.com/droid-dataset/droid)'s robot server (zerorpc,
  port 4242), using only the server methods upstream DROID has, so it needs no
  RT kernel or libfranka on the hiRobot side, only `pip install zerorpc`.
  Joints, end-effector pose and gripper readout; POSITION (`update_joints`) and
  CARTESIAN (`update_pose`) control, `Action.gripper` for the gripper. Configs
  `body/franka/fr3_droid` and `robots/franka_fr3_droid` (arm plus three ZED
  cameras). Verified on a real FR3 with a Robotiq 2F-85: readout, a CARTESIAN
  move 10 cm up and back, and the gripper. POSITION, `reset(home_q)` and
  `estop` are not yet checked on hardware.
- **Stereolabs ZED cameras** (new driver `stereolabs_zed`): pyzed over local
  USB, picked by serial number; the left camera's colour, with optional depth
  in metres registered to it. Configs `camera/stereolabs/zed2i` and
  `camera/stereolabs/zed_mini`. Verified on two ZED 2i and a ZED Mini running
  at once (HD720 at 30 fps with depth).
- **Skills in one list**: `Robot.list_skills()`, `run_skill(name, args)`,
  `stop_skill()` and `skill_running`, on every robot, list and run robot skills
  and layer skills together, so a caller need not tell them apart. A layer
  skill hides a robot skill of the same name; in an assembly names carry the
  part path. `CommandLease.run_skill` too. The eight per-kind methods stay,
  for drivers and layers. See [Skills](docs/api.md#skills).
- `docs/setup/agilex_piper.md`: a setup guide for the PiPER and its Orbbec
  camera. `docs/setup/franka.md` now covers only the DROID robot server.
- `hirobot.geometry.transforms`: `euler_xyz_to_quat` and `quat_to_euler_xyz`
  (extrinsic `xyz` Euler angles, scipy's `"xyz"`).

### Changed

- Franka FR3, AgileX PiPER and its gripper, the Orbbec Dabai DC1 and the ZED
  2i / ZED Mini are marked verified (✅) in the README and
  `docs/supported_robots.md`, with photos on the hardware wall.
- `docs/api.md` is reordered: a new first section, "Robot at a glance", groups
  every `Robot` member by use; then the quick example, `make_robot`, `Robot`
  and the data types, the developer sections (driver SPI, extension points)
  last. The `Robot` table also lists `cameras` / `microphones` / `speakers`,
  `accepts_parts`, `claim` and `command_events`.
- The README has a doc index at the top, next to the language switch.

### Removed

- **breaking**: the `franka_libfranka` driver (`FrankaRobot`, over
  `pylibfranka`) and the `franka_fr3` / `body/franka/fr3` configs. It never ran
  on a real arm. A Franka FR3 is driven through a DROID robot server
  (`franka_droid`, `franka_fr3_droid`). The left arm of `franka_ur5e_dual` is now
  `body/franka/fr3_droid`; its names (`left/joint1`, `left/ee`) are unchanged.

## [0.0.3] - 2026-11-12

UR arm support, with two new drivers: Robotiq grippers and Intel RealSense
cameras. No breaking changes.

### Added

- **UR arms on hardware.** The `ur_rtde` driver is verified on real UR5 (CB3)
  arms, both a single arm and the two-arm `ur5e_dual` assembly: joint and TCP
  pose readout, and CARTESIAN control (`servoL`) at `control_hz: 125`.
  `reset` / `estop` and the POSITION / PD / VELOCITY modes are not yet checked
  on hardware.
- `body/ur/ur5e` has a `flange` mount (`wrist_3_link`) for end-effectors.
- **Robotiq 2F grippers** (new driver `robotiq_urcap`): talks to the Robotiq
  URCap on the UR control box over its socket (port 63352), so it needs no
  extra wiring or Python package. `opening` interface (0 closed, 1 open).
  `activate` is off by default, since activation runs the gripper through a
  full open-close cycle. Configs `end_effector/robotiq/2f85_urcap` and
  `robots/ur_ur5e_robotiq`. Verified on a real 2F-85.
- **Intel RealSense cameras** (new driver `intel_realsense`): pyrealsense2 over
  local USB, color plus depth aligned to color. `depth_width` /
  `depth_height` can differ from the color resolution (an L515 on USB 2 gives
  only 320×240 depth). Configs `camera/intel/d435i_realsense` and
  `camera/intel/l515_realsense`. Verified on a D435i (pyrealsense2 2.59.1)
  and an L515 (2.54.2; newer SDKs do not list the L515), both at 30 fps at
  the same time.
- `RobotStatus.command` (`CommandProgress`: `mode`, `done`, `goal`,
  `clip_time`, `clip_duration`): progress of a high-level command
  (BASE_POSE, MOTION_CLIP), reported up by a layer. In an assembly it sits at
  the top level when only one part reports it, otherwise in
  `extra["<part>/command"]`. hiRobot's own drivers leave it `None`.
- `docs/setup/ur.md`: hardware status, the two-arm config, RealSense cameras,
  the Robotiq gripper and the L515.
- `docs/api.md`: a `RobotStatus` section, `get_status` in the `Robot` table,
  RealSense and Robotiq in the driver tables.

### Changed

- The four layer-skill methods (`list_layer_skills`, `run_layer_skill`,
  `stop_layer_skill`, `layer_skill_running`) are on the `Robot` base class, so
  a robot without layers answers them with defaults.
- UR5e, Robotiq 2F-85 and RealSense L515 are marked verified (✅) in the
  README and `docs/supported_robots.md`; the camera table there lists
  "D435i / D405" and "L515" as separate rows.
- The UR5e MuJoCo tests work with both the old and the current MuJoCo
  Menagerie model (joint names and base orientation differ).

### Deprecated

- The old single-robot config format (`embodiment:` + `body:`) still loads
  with a `DeprecationWarning`; it is planned to go in the next release.

## [0.0.2] - 2026-11-11

Nested assembly trees and a reworked layer stack.

### Added

- **Assembly trees.** A robot config is an `assembly:` tree: each node is a
  device file or a complete single-robot config, and `make_robot` builds the
  whole tree as one `RobotAssembly`. All built-in configs use it; new configs
  `franka_ur5e_dual` and `ur5e_dual`.
- A `RobotAssembly` can have child parts: several complete robots driven as
  one `Robot` in a shared frame. `robot.part("left")` returns one part;
  `placement:` is resolved per part; `overrides={"left/body": ...}` overrides
  one part's config.
- Leases on parts (`claim(..., parts=[...])`) and layers on one part
  (`layers: [{part: left, ...}]`).
- The whole tree in one shared MuJoCo world (`sim:`); the safety gate's
  simulation check is built from the tree (`safety.sim_check`);
  `hirobot check --sim [--against-real]`.
- The `toy` body can act as a mobile base (`mobile_base: true`).
- **Command arbiter** on the outermost robot: `robot.claim(name, priority)`
  returns a lease; `TAKEOVER` > `LAYER_SKILL` > `CALLER`, a higher one
  preempts; a lease may carry a tighter `envelope`; claims, preemptions and
  refusals are audited (`robot.command_events()`).
- **Command watchdog**: a velocity command not refreshed within
  `command_timeout_s` is stopped.
- `Layer` base class and layer skills (`run_layer_skill`, which holds the
  lease at `LAYER_SKILL` while it runs); "Writing a layer" in the docs.
- Safety gate: step and tracking-error limits, battery and temperature
  checks, per-joint limits, per-gripper ranges, optional MuJoCo look-ahead
  check.
- `hirobot view`: shows a real robot's measured pose in MuJoCo, read-only.

### Changed

- The stack, bottom up: drivers → one `RobotAssembly` → hardware
  `SafetyGate` → layers → command arbiter.
- `estop()` reaches the bottom driver first, then each layer cleans up; a
  layer sees only the public API of its `inner`.
- **Breaking:** driver and layer hooks (SPI) are `_`-prefixed.
- **Breaking:** the modules under `src/hirobot` are grouped into `core/`,
  `devices/`, `geometry/`, `loading/`, `assembly/`, `control/`, `sim/`.
  `from hirobot import ...` is unchanged; deep imports moved (for example
  `hirobot.kinematics` → `hirobot.geometry.kinematics`).
- **Breaking:** `Action.members` is renamed `Action.parts`.
- README: a hardware photo wall; the supported-robot list moved to
  `docs/supported_robots.md`; quick start before the architecture; a new
  architecture diagram. `docs/api.md` is split into the application API and
  the SPI.

### Deprecated

- The old single-robot config format (`embodiment:` + `body:`) still loads
  through `hirobot.loading.legacy` with a `DeprecationWarning`.

### Removed

- **Breaking:** `RobotGroup` and `group:` configs; use a `RobotAssembly` with
  child parts.
- **Breaking:** the sim twin (`TwinRobot`, mirror / shadow, `sim_overrides`);
  use `hirobot view` to watch a real robot.

## [0.0.1] - 2026-11-09

First public release: one `Robot` interface for humanoids and arms, in
simulation and on real hardware. Control code, VLAs and agents are written
once against `Observation` / `Action` and run on any robot with a driver.

### Added

- **Robot contract**: `connect` / `reset` / `get_observation` /
  `send_action` / `set_gains` / `disconnect`, plus `get_status` (battery,
  temperatures, joint faults), `estop()` that interrupts a running `reset` or
  `connect` from any thread, and `action_modes` / `motion_spaces` listing
  what a driver accepts. `Observation.stamps` gives each source (body, hands,
  cameras) its own timestamp and sequence number.
- **Safety**: every action passes a `SafetyGate` (shapes, finite values,
  joint and gripper ranges) before it reaches a driver; a refused action
  raises `SafetyError`.
- **Configs**: robots described in YAML (joints by name, floating base,
  end-effectors, cameras, control rate), composed from one file per part
  with `defaults:`. `make_robot("unitree_g1")` builds the full stack.
  `hirobot info`, `hirobot configs` and `hirobot sim` on the command line.
- **End-effectors**: dexterous hands and grippers share one driver contract.
  Hands are joints in `joint_target`; grippers are an opening in [0, 1]
  (`Observation.gripper` / `Action.gripper`, 0 closed, 1 open) in any
  control mode.
- **Simulation**: a MuJoCo robot with the real robot's names, joint order and
  cameras, on its own, as a `mirror` twin of a real robot, or as a `shadow`
  that rehearses a motion from the real robot's current pose. A
  dependency-free `toy` driver for tests.
- **Several robots as one**: `RobotGroup` combines complete robots (different
  vendors) and scene cameras into one `Robot` in a shared world frame, with a
  distance check between members.
- **Extension points**: register body drivers, end-effectors, cameras, audio
  devices and `layers:` (such as a whole-body controller) from your own
  package through the `hirobot.drivers` entry point.
- **Robot skills**: built-in vendor motions (G1 walking, arm gestures)
  started by name, each with a description and a JSON Schema for its
  arguments.
- Verified on real robots: Unitree G1 and H1 bodies; Unitree Dex3-1 hands
  (G1); Inspire RH56DFX hands (H1); AgiBot G1 body, both Omnipicker grippers
  and chassis, its head (RealSense D457) and wrist (RealSense D405) cameras;
  RealSense D435i head cameras on the Unitree G1 and H1. Drivers for Fourier
  GRx, AgiBot X1, Franka FR3 and UR5e are included but not yet checked on
  hardware.

[0.0.21]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.20...v0.0.21
[0.0.20]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.19...v0.0.20
[0.0.19]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.18...v0.0.19
[0.0.18]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.17...v0.0.18
[0.0.17]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.16...v0.0.17
[0.0.16]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.15...v0.0.16
[0.0.15]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.14...v0.0.15
[0.0.14]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.13...v0.0.14
[0.0.13]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.12...v0.0.13
[0.0.12]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.11...v0.0.12
[0.0.11]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.10...v0.0.11
[0.0.10]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.9...v0.0.10
[0.0.9]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.8...v0.0.9
[0.0.8]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.7...v0.0.8
[0.0.7]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.6...v0.0.7
[0.0.6]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.5...v0.0.6
[0.0.5]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.4...v0.0.5
[0.0.4]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.3...v0.0.4
[0.0.3]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.2...v0.0.3
[0.0.2]: https://github.com/humanoidintelligence/hiRobot/compare/v0.0.1...v0.0.2
[0.0.1]: https://github.com/humanoidintelligence/hiRobot/releases/tag/v0.0.1
