"""MuJoCo physics driver.

Simulates a robot from an MJCF model behind the :class:`~hirobot.core.robot.Robot`
contract, so control code written for real hardware runs unchanged in sim.
Joints are matched to the embodiment by name (``<name>`` or ``<name>_joint``),
so the model's joint order does not have to match the embodiment's. A hand
joint with an entry in its end-effector's ``joint_map`` drives every model joint
listed there instead, each to ``offset + scale * value`` (an Inspire hand's
normalised finger value to its two or three finger joints, in radians); its
reading comes back from the first one, ``(q - offset) / scale``.

The driver mirrors how a PD-controlled motor behaves: ``send_action`` stores the
command, then advances physics by one control period, recomputing
``tau = kp * (q* - q) + kd * (dq* - dq) + tau_ff`` at every physics step (the
real motors run their PD loop much faster than the control rate too). Torques
are clamped by the model's ``actuatorfrcrange``. ``dq*`` is 0 for a ``POSITION`` /
``PD`` command unless the action carries ``Action.joint_velocity``; a joint with
``kp = 0`` then tracks that velocity (a wheel beside position-held legs).

Embodiment cameras with a ``mount`` are added to the model on :meth:`connect`
(fixed to ``mount.body``) and rendered offscreen in :meth:`get_observation`,
from the state at that moment, into ``Observation.images``. A camera renders a
new frame when simulated time reaches its next frame time, every ``1 / fps``:
its ``Camera.fps``, else ``camera_fps`` (30; ``None`` renders every
observation). In between an observation carries the same image object and
stamp, as a real camera delivers at its own rate. A frame's stamp in
``Observation.stamps`` is the simulated time it was rendered at (``data.time``,
also :meth:`now`) and the camera's frame count; when it is new it matches the
body's time. The first observation after :meth:`connect`, :meth:`reset` or
:meth:`set_state` renders. Images are the camera's full resolution,
unprocessed; treat them as read-only, since a repeated frame is the same array.
A camera with ``depth: true`` also fills ``Observation.depth``, rendered from
the same state with each frame and sharing its stamp: HxW float32 metres along
the optical axis (z, as an RGB-D sensor reports), 0 where nothing is hit.

End-effectors with a ``frame`` get ``Observation.ee_poses``: the pose of
``frame.body`` (plus the frame's offset) in the robot's base frame, the root
body of the model (the pelvis of a humanoid, the base link of an arm), as
``[x, y, z, qx, qy, qz, qw]``. Base frame, like the CARTESIAN targets a
whole-body controller takes; with a floating base, compose with
``base_position`` / ``base_orientation`` for the world pose.

With a floating base, ``base_linear_acceleration`` is what the real robot's IMU
accelerometer reports: specific force (acceleration minus gravity) in the base
frame, m/s^2, so a body at rest upright reads about ``[0, 0, 9.81]``. With a free
joint it comes from the joint's acceleration in the last physics step; a welded
base reads the reaction to gravity, ``-model.opt.gravity``. The rendering backend
follows ``MUJOCO_GL`` (``glfw`` needs a display; ``egl`` / ``osmesa`` run headless);
without a working one the robot runs without images and logs a warning.

:meth:`set_state` puts the model in a measured pose, so a rehearsal can start
from where the real robot stands (``examples/rehearse_in_sim.py``).

MuJoCo is imported lazily: install it with ``pip install mujoco`` (or the
``[sim]`` extra). Models are not shipped with hiRobot; see
``docs/setup/unitree.md`` for fetching the Unitree G1 MJCF.
"""

from __future__ import annotations

import atexit
import logging
import math
import os
import threading
import time
import zlib
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple, Union

import numpy as np

from hirobot.core.embodiment import Embodiment
from hirobot.loading.registry import register_body
from hirobot.core.robot import Robot
from hirobot.loading.sdk import require_sdk
from hirobot.core.stamps import Stamp
from hirobot.geometry.transforms import (pose_compose, pose_inverse, quat_multiply,
                                         quat_to_matrix)
from hirobot.core.types import Action, ControlMode, Observation
from hirobot.devices.end_effector import Grasps, check_opening
from hirobot.sim.force_sensors import add_force_sensors
from hirobot.sim.force_sensors import reader as force_reader
from hirobot.sim.sim_world import (SIM_CAMERA_FPS, FrameClock, camera_fps_option,
                                   exclude_hand_contacts, rename_joints, render_rgbd)
from hirobot.control.watchdog import DEFAULT_COMMAND_TIMEOUT_S, CommandWatchdog

logger = logging.getLogger(__name__)

#: Why offscreen rendering failed in this process, or None (see _open_renderers).
_GL_ERROR: Optional[BaseException] = None

_VIEWER_HZ = 60.0
#: Half a turn about x, ``[x, y, z, w]``: OpenCV optical frame -> MuJoCo camera frame.
_OPTICAL_TO_MUJOCO = np.array([1.0, 0.0, 0.0, 0.0])
#: Keys of the ``odom.drift`` option.
ODOM_DRIFT_KEYS = ("pos_std", "yaw_std", "seed")


def odom_option(value: Any, where: str = "odom") -> Optional[Dict[str, Any]]:
    """``value`` checked as the ``odom`` option: ``{"drift": {...}}``, or ``None`` (no drift).

    Returns the drift's ``{"pos_std", "yaw_std", "seed"}`` with defaults filled
    in (``0``, ``0``, ``None``), or ``None`` without a ``drift``.
    """
    if value is None:
        return None
    if not isinstance(value, Mapping):
        raise ValueError(f"{where} must be a mapping with drift:, got {value!r}")
    unknown = sorted(set(value) - {"drift"})
    if unknown:
        raise ValueError(f"{where}: unknown key(s) {unknown}; it takes ['drift']")
    drift = value.get("drift")
    if drift is None:
        return None
    if not isinstance(drift, Mapping):
        raise ValueError(f"{where}.drift must be a mapping of {list(ODOM_DRIFT_KEYS)}, "
                         f"got {drift!r}")
    unknown = sorted(set(drift) - set(ODOM_DRIFT_KEYS))
    if unknown:
        raise ValueError(f"{where}.drift: unknown key(s) {unknown}; it takes "
                         f"{list(ODOM_DRIFT_KEYS)}")
    out: Dict[str, Any] = {}
    for key in ("pos_std", "yaw_std"):
        v = drift.get(key, 0.0)
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) \
                or v < 0:
            raise ValueError(f"{where}.drift.{key} must be a number >= 0, got {v!r}")
        out[key] = float(v)
    seed = drift.get("seed")
    if seed is not None and (isinstance(seed, bool) or not isinstance(seed, int) or seed < 0):
        raise ValueError(f"{where}.drift.seed must be an integer >= 0 or null, got {seed!r}")
    out["seed"] = seed
    return out


class OdomDrift:
    """Simulated odometry drift: a planar random walk ``T_drift`` in x, y and yaw.

    The reported base pose is ``T_drift ∘ true pose``: the position is turned
    by the drift's yaw about z and shifted by its ``(x, y)``, the orientation
    turned by its yaw; z, roll and pitch are untouched. :meth:`step` adds
    Gaussian increments of ``pos_std * sqrt(dt)`` (m) to x and y and
    ``yaw_std * sqrt(dt)`` (rad) to yaw. :meth:`restart` goes back to identity
    with the generator reseeded, so the same seed gives the same drift.

    Args:
        pos_std: Position noise density, m/√s.
        yaw_std: Yaw noise density, rad/√s.
        seed: Seed of the walk; ``None`` draws one from the OS.
        key: Mixed into the seed, so bodies sharing a world drift apart.
    """

    def __init__(self, pos_std: float = 0.0, yaw_std: float = 0.0,
                 seed: Optional[int] = None, key: int = 0) -> None:
        self.pos_std, self.yaw_std = float(pos_std), float(yaw_std)
        self.seed, self.key = seed, int(key)
        self.restart()

    def restart(self, seed: Optional[int] = None) -> None:
        """Identity again, the generator reseeded with ``seed`` (default: the configured one)."""
        seed = self.seed if seed is None else seed
        self._rng = np.random.default_rng(None if seed is None else [int(seed), self.key])
        self.x = self.y = self.yaw = 0.0

    def step(self, dt: float) -> None:
        """Advance the walk by ``dt`` seconds."""
        s = math.sqrt(max(0.0, float(dt)))
        dx, dy, dyaw = self._rng.standard_normal(3)
        self.x += self.pos_std * s * dx
        self.y += self.pos_std * s * dy
        self.yaw += self.yaw_std * s * dyaw

    def apply(self, obs: Observation) -> None:
        """Move ``obs``'s base pose and linear velocity into the drifted ``odom`` frame.

        The truth goes to ``extra["world_base_position"]`` / ``["world_base_orientation"]``.
        """
        obs.extra["world_base_position"] = obs.base_position.copy()
        obs.extra["world_base_orientation"] = obs.base_orientation.copy()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        obs.base_position = rot @ obs.base_position + np.array([self.x, self.y, 0.0])
        q_yaw = np.array([0.0, 0.0, math.sin(self.yaw / 2), math.cos(self.yaw / 2)])
        obs.base_orientation = quat_multiply(q_yaw, obs.base_orientation)
        if obs.base_linear_velocity is not None:
            obs.base_linear_velocity = rot @ obs.base_linear_velocity
        obs.base_frame = "odom"


@register_body("mujoco")
class MujocoRobot(Robot):
    """A MuJoCo-simulated robot.

    Args:
        embodiment: The embodiment; every joint must exist in the model.
        model_path: Path to the MJCF (``.xml``) file; ``~`` is expanded.
        fixed_base: Remove the model's free joint and weld the root body in
            place, e.g. to match a humanoid hung on a gantry.
        base_height: Root body height (m). With ``fixed_base`` it keeps the
            feet off the floor; ``None`` keeps the model's default.
        viewer: Open an interactive MuJoCo viewer window on :meth:`connect`.
        realtime: Sleep in :meth:`reset` so its gain ramp plays at wall-clock
            speed. ``send_action`` never sleeps; the caller sets the pace.
        default_kp / default_kd: Gains used when an action does not carry its
            own; scalar or one value per joint (embodiment order).
        ramp_seconds: Duration of the gain ramp performed by :meth:`reset`.
        damping_kd: Damping used by :meth:`damp` (kp = 0).
        initial_joint_pos: Joint pose (embodiment order) at connect; defaults
            to the model's zero pose.
        armature: Reflected rotor inertia added to each joint (kg m^2), scalar
            or per joint; ``None`` keeps the model's values. Models exported
            from URDF often have none, which makes light links (wrists) unstable
            under PD at a 2 ms timestep.
        frictionloss: Dry joint friction (N m, MuJoCo ``frictionloss``), scalar or
            per joint; ``None`` keeps the model's values.
        command_timeout_s: Simulated seconds without a new ``VELOCITY``
            command before the held velocity is dropped (the joints then hold
            where they are, damped); ``None`` turns it off.
        camera_fps: Frame rate (simulated time) of a mounted camera without
            ``fps`` of its own; ``None`` renders it on every observation.
        joint_names: Model joint -> new name, applied before the model compiles
            (``model.joint_names``: H1's MJCF calls the waist ``torso_joint``).
        sensors: ``Observation.extra`` key -> MJCF sensor name (``model.sensors``):
            each observation carries that sensor's reading under the key, as the
            sensor reports it (a gyro: rad/s in its site's frame). Beni's head
            gyro: ``{"head_angular_velocity": "head_imu_gyro"}``. A sensor that is
            not in the model fails at connect.
        odom: Simulated odometry drift, off by default:
            ``{"drift": {"pos_std": m/√s, "yaw_std": rad/√s, "seed": int}}``
            (:class:`OdomDrift`). With it the base pose is reported in a drifting
            ``"odom"`` frame and the truth goes to ``extra["world_base_position"]``
            / ``["world_base_orientation"]``; without it the base pose is the
            world truth (``base_frame="world"``). :meth:`reset` restarts the
            drift from identity, reseeded by its ``seed`` (else the configured
            one); a real robot's reset does not touch its odometry.
    """

    simulated = True
    accepts_joint_velocity = True
    #: Prefix of this robot's names in the model (``left/`` for a view of a shared world).
    _prefix = ""

    def __init__(
        self,
        embodiment: Embodiment,
        model_path: str,
        fixed_base: bool = False,
        base_height: Optional[float] = None,
        viewer: bool = False,
        realtime: bool = True,
        default_kp: Union[float, Sequence[float]] = 60.0,
        default_kd: Union[float, Sequence[float]] = 1.0,
        ramp_seconds: float = 2.0,
        damping_kd: float = 8.0,
        initial_joint_pos: Optional[Sequence[float]] = None,
        armature: Union[None, float, Sequence[float]] = None,
        frictionloss: Union[None, float, Sequence[float]] = None,
        command_timeout_s: Optional[float] = DEFAULT_COMMAND_TIMEOUT_S,
        camera_fps: Optional[float] = SIM_CAMERA_FPS,
        joint_names: Optional[Mapping[str, str]] = None,
        odom: Optional[Mapping[str, Any]] = None,
        sensors: Optional[Mapping[str, str]] = None,
    ) -> None:
        self._embodiment = embodiment
        self._sensors = dict(sensors or {})
        self._sensor_adr: Dict[str, Tuple[int, int]] = {}
        self._forces = None
        drift = odom_option(odom)
        self._drift = None if drift is None else OdomDrift(**drift, key=self._drift_key())
        self._joint_names = dict(joint_names or {})
        self._camera_fps = camera_fps_option(camera_fps)
        self._n = embodiment.num_dofs
        self._model_path = os.path.expanduser(model_path)
        self._fixed_base = fixed_base
        self._base_height = base_height
        self._use_viewer = viewer
        self._realtime = realtime
        self._kp = self._per_joint(default_kp, "default_kp")
        self._kd = self._per_joint(default_kd, "default_kd")
        self._ramp_seconds = float(ramp_seconds)
        self._damping_kd = float(damping_kd)
        self._armature = None if armature is None else self._per_joint(armature, "armature")
        self._frictionloss = (None if frictionloss is None
                              else self._per_joint(frictionloss, "frictionloss"))
        self._initial = (None if initial_joint_pos is None
                         else self._per_joint(initial_joint_pos, "initial_joint_pos"))

        self._mj = None
        self.model = None
        self.data = None
        #: Control periods stepped since connect (the ``seq`` of every stamp).
        self._ticks = 0
        self._viewer = None
        self._last_sync = 0.0
        # A lock shared by everything that touches mjData (physics, viewer sync,
        # a mirroring thread); falls back to a plain lock without a viewer.
        self._lock = threading.RLock()
        self.command_timeout_s = command_timeout_s
        self._watchdog = CommandWatchdog(type(self).__name__, command_timeout_s,
                                         self._stop_velocity, clock=self.now)
        # Command held between control ticks.
        self._cmd_q = np.zeros(self._n)
        self._cmd_dq = np.zeros(self._n)
        self._cmd_tau = np.zeros(self._n)
        self._cmd_kp = np.zeros(self._n)
        self._cmd_kd = np.zeros(self._n)
        self._connected = False
        self._cameras: list = []
        self._renderers: dict = {}
        self._clocks: dict = {}      # camera name -> FrameClock
        self._ee_frames: list = []   # (name, body id, offset pose) per end-effector with a frame
        #: Per simulated gripper (EndEffector.sim): (name, actuator id, ctrl line, qpos adr, qpos line).
        self._grippers: list = []
        #: Hands with grasp poses (EndEffector.grasp): Action.gripper -> their joint targets.
        self._grasps = Grasps(embodiment)
        self._root = 0

    # ------------------------------------------------------------------ setup

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    def _drift_key(self) -> int:
        """Mixed into the drift's seed (a view of a shared world: its prefix)."""
        return 0

    def _step_drift(self) -> None:
        """One control period of odometry drift (after each physics period)."""
        if self._drift is not None:
            self._drift.step(self.control_period)

    def _restart_drift(self, seed: Optional[int] = None) -> None:
        if self._drift is not None:
            self._drift.restart(seed)

    def _per_joint(self, value, name: str) -> np.ndarray:
        arr = np.asarray(value, dtype=float)
        if arr.ndim == 0:
            return np.full(self._n, float(arr))
        if arr.shape != (self._n,):
            raise ValueError(f"{name} has {arr.size} values, embodiment expects {self._n}")
        return arr.copy()

    def _import_mujoco(self):
        require_sdk(__package__, "MujocoRobot")
        import mujoco

        return mujoco

    def _build_model(self):
        mj = self._mj
        if not os.path.isfile(self._model_path):
            from hirobot.assets import fetch_hint

            raise FileNotFoundError(
                f"MJCF model not found: {self._model_path}. {fetch_hint(self._model_path)}")
        spec = mj.MjSpec.from_file(self._model_path)
        rename_joints(mj, spec, self._joint_names, self._model_path)
        free = [j for j in spec.joints if j.type == mj.mjtJoint.mjJNT_FREE]
        root = free[0].parent if free else None
        if self._fixed_base:
            for j in free:
                spec.delete(j)
        if self._base_height is not None and root is not None:
            root.pos = [root.pos[0], root.pos[1], float(self._base_height)]
        from hirobot.sim.stage import add_default_stage

        add_default_stage(mj, spec)
        exclude_hand_contacts(mj, spec, self._mapped_hands())
        self._add_cameras(spec)
        add_force_sensors(mj, spec, self._embodiment.force_sensors, where=self._model_path)
        return spec.compile()

    def _add_cameras(self, spec) -> None:
        """Fix each embodiment camera that has a ``mount`` to its link in the model."""
        self._cameras = [c for c in self._embodiment.cameras if c.mount is not None]
        if not self._cameras:
            return
        bodies = {b.name for b in spec.bodies}
        for cam in self._cameras:
            mount = cam.mount
            if mount.body not in bodies:
                raise ValueError(f"camera {cam.name!r}: mount.body {mount.body!r} is not a body "
                                 f"of {self._model_path}")
            # mount.quat is the OpenCV optical frame (z forward, y down); a MuJoCo
            # camera looks along its -z with y up, i.e. the optical frame turned
            # half a turn about x.
            q = quat_multiply(np.asarray(mount.quat, dtype=float), _OPTICAL_TO_MUJOCO)
            spec.body(mount.body).add_camera(
                name=f"hirobot_{cam.name}", pos=list(mount.pos),
                quat=[q[3], q[0], q[1], q[2]],  # MuJoCo is [w, x, y, z]
                fovy=float(mount.fovy))
        g = spec.visual.global_
        g.offwidth = max(int(g.offwidth), *(c.width for c in self._cameras))
        g.offheight = max(int(g.offheight), *(c.height for c in self._cameras))

    def _open_renderers(self) -> None:
        """One offscreen renderer per mounted camera; none if no GL context can be made.

        Physics does not need OpenGL, so a headless machine without a working
        ``MUJOCO_GL`` backend still runs the robot, only without images. After
        one failure no further context is attempted in this process: with the
        ``glfw`` backend a second attempt aborts the interpreter (seen with
        mujoco 3.17, no display).
        """
        global _GL_ERROR
        if not self._cameras:
            return
        if _GL_ERROR is None:
            try:
                for cam in self._cameras:
                    self._renderers[cam.name] = self._mj.Renderer(self.model, cam.height,
                                                                  cam.width)
                return
            except Exception as exc:  # noqa: BLE001 - mujoco.FatalError, backend import errors
                self._close_renderers()
                _GL_ERROR = exc
        logger.warning(
            "MuJoCo cannot render cameras %s (%s); running without images. Set MUJOCO_GL "
            "to egl or osmesa on a machine without a display.",
            [c.name for c in self._cameras], _GL_ERROR)

    def _close_renderers(self) -> None:
        renderers, self._renderers = self._renderers, {}
        for r in renderers.values():
            r.close()

    def _render(self, name: str, depth: bool):
        r = self._renderers[name]
        r.update_scene(self.data, camera=f"hirobot_{name}")
        return render_rgbd(r, self.model, depth)

    def _render_images(self, obs: Observation) -> None:
        """Every mounted camera's frame, new when due at its fps (caller holds the lock)."""
        t = float(self.data.time)
        depth = {c.name for c in self._cameras if c.depth}
        for name in self._renderers:
            frame = self._clocks[name].rgbd(t, lambda: self._render(name, name in depth))
            if frame is not None:
                obs.images[name], d, obs.stamps[name] = frame
                if d is not None:
                    obs.depth[name] = d

    def _restart_cameras(self) -> None:
        """The state jumped (reset, set_state): every camera renders on its next frame."""
        for clock in self._clocks.values():
            clock.restart()

    def _joint_targets(self) -> List[List[Tuple[Tuple[str, ...], float, float]]]:
        """Per embodiment joint, its model joints: ``(candidate names, scale, offset)``.

        A joint is ``<name>`` or ``<name>_joint`` in the model (prefixed in a shared
        world); a hand joint in its end-effector's ``joint_map`` is the listed model
        joints instead.
        """
        pre = self._prefix
        mapped = {k: v for ee in self._embodiment.end_effectors for k, v in ee.joint_map.items()}
        out = []
        for name in self._embodiment.joint_names:
            if name in mapped:
                out.append([((pre + e.joint,), float(e.scale), float(e.offset))
                            for e in mapped[name]])
            else:
                out.append([((pre + name, f"{pre}{name}_joint"), 1.0, 0.0)])
        return out

    def _mapped_hands(self) -> List[List[str]]:
        """Per end-effector with a ``joint_map``, the model joints it drives (prefixed)."""
        return [[self._prefix + e.joint for v in ee.joint_map.values() for e in v]
                for ee in self._embodiment.end_effectors if ee.joint_map]

    def _map_joints(self) -> None:
        """Find each joint's model joints and actuators.

        The model side (``_mq``, ``_mv``, ``_mact``, ``_mjid``, ``_scale``, ``_offset``,
        and ``_src``, the embodiment joint each one comes from) has one entry per
        driven model joint. ``_qadr`` / ``_vadr`` / ``_act`` / ``_jid`` are the first
        model joint of each embodiment joint, which the readings come from.
        """
        m, mj = self.model, self._mj
        joint_to_act = {int(m.actuator_trnid[a, 0]): a for a in range(m.nu)
                        if m.actuator_trntype[a] == mj.mjtTrn.mjTRN_JOINT}
        mq, mv, mact, mjid, scale, offset, src, first = [], [], [], [], [], [], [], []
        owner: dict = {}
        names = self._embodiment.joint_names
        for i, (name, targets) in enumerate(zip(names, self._joint_targets())):
            first.append(len(mjid))
            for cands, sc, off in targets:
                jid = -1
                for cand in cands:
                    jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, cand)
                    if jid >= 0:
                        break
                if jid < 0:
                    if len(cands) > 1:
                        raise ValueError(f"Joint {name!r} (or {name}_joint) not found in "
                                         f"{self._model_path}")
                    raise ValueError(f"Joint {cands[0][len(self._prefix):]!r} (joint_map of "
                                     f"{name!r}) not found in {self._model_path}")
                if jid not in joint_to_act:
                    raise ValueError(f"Joint {name!r} has no joint actuator in {self._model_path}")
                if jid in owner:
                    raise ValueError(f"Model joint {mj.mj_id2name(m, mj.mjtObj.mjOBJ_JOINT, jid)!r} "
                                     f"is driven by both {owner[jid]!r} and {name!r} in "
                                     f"{self._model_path}")
                owner[jid] = name
                mjid.append(jid)
                mq.append(int(m.jnt_qposadr[jid]))
                mv.append(int(m.jnt_dofadr[jid]))
                mact.append(joint_to_act[jid])
                scale.append(sc)
                offset.append(off)
                src.append(i)
        self._mq, self._mv = np.array(mq, dtype=int), np.array(mv, dtype=int)
        self._mact, self._mjid = np.array(mact, dtype=int), np.array(mjid, dtype=int)
        self._scale, self._offset = np.array(scale, dtype=float), np.array(offset, dtype=float)
        self._src = np.array(src, dtype=int)
        self._first = np.array(first, dtype=int)
        self._qadr, self._vadr = self._mq[self._first], self._mv[self._first]
        self._act, self._jid = self._mact[self._first], self._mjid[self._first]
        jids = list(self._jid)
        # The free joint of the tree these joints are on (its own in a shared world).
        root = int(m.body_rootid[m.jnt_bodyid[jids[0]]]) if jids else 0
        free = [j for j in range(m.njnt) if m.jnt_type[j] == mj.mjtJoint.mjJNT_FREE
                and int(m.body_rootid[m.jnt_bodyid[j]]) == root]
        self._has_free = bool(free)
        self._fq = int(m.jnt_qposadr[free[0]]) if free else 0   # [x y z | w x y z]
        self._fv = int(m.jnt_dofadr[free[0]]) if free else 0    # [v | omega]
        self._substeps = max(1, round(self.control_period / m.opt.timestep))
        self._sensor_adr = {}
        for key, name in self._sensors.items():
            sid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SENSOR, self._prefix + name)
            if sid < 0:
                raise ValueError(f"Sensor {name!r} (model.sensors {key!r}) not found in "
                                 f"{self._model_path}")
            self._sensor_adr[key] = (int(m.sensor_adr[sid]), int(m.sensor_dim[sid]))
        self._forces = force_reader(mj, m, self._embodiment.force_sensors, self._prefix, root)
        if self._armature is not None:
            m.dof_armature[self._mv] = self._armature[self._src]
        if self._frictionloss is not None:
            m.dof_frictionloss[self._mv] = self._frictionloss[self._src]
        # Torque limits per model joint: the joint's actuatorfrcrange, else the
        # actuator's forcerange/ctrlrange, else unlimited. Clamped in _advance so
        # the reported joint_torque is the torque actually applied.
        k = len(self._mjid)
        lo, hi = np.full(k, -np.inf), np.full(k, np.inf)
        for i, (a, jid) in enumerate(zip(self._mact, self._mjid)):
            if m.jnt_actfrclimited[jid]:
                lo[i], hi[i] = m.jnt_actfrcrange[jid]
            elif m.actuator_forcelimited[a]:
                lo[i], hi[i] = m.actuator_forcerange[a]
            elif m.actuator_ctrllimited[a]:
                lo[i], hi[i] = m.actuator_ctrlrange[a]
        self._mtau_lo, self._mtau_hi = lo, hi
        # Per embodiment joint, in its own units (hand torque = model torque * scale):
        # the first model joint's limits, which the simulation check reads.
        s = self._scale[self._first]
        a, b = lo[self._first] * s, hi[self._first] * s
        self._tau_lo, self._tau_hi = np.minimum(a, b), np.maximum(a, b)
        # Base frame for ee_poses: the root body of the tree the joints are on.
        self._root = int(m.body_rootid[m.jnt_bodyid[self._jid[0]]]) if self._n else 0
        self._ee_frames = []
        for ee in self._embodiment.end_effectors:
            if ee.frame is None:
                continue
            bid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, ee.frame.body)  # links are prefixed
            if bid < 0:
                raise ValueError(f"end-effector {ee.name!r}: frame.body {ee.frame.body!r} is not a "
                                 f"body of {self._model_path}")
            offset = np.array([*ee.frame.pos, *ee.frame.quat], dtype=float)
            self._ee_frames.append((ee.name, bid, offset))
        self._map_grippers()

    def _map_grippers(self) -> None:
        """Find each simulated gripper's actuator and joint (``EndEffector.sim``).

        The names are as in the model (prefixed in a shared world); a missing one is an
        error, except for a gripper with a driver of its own in a single-robot
        model, which has only the body.
        """
        m, mj = self.model, self._mj
        self._grippers = []
        for ee in self._embodiment.end_effectors:
            g = ee.sim
            if g is None:
                continue
            aid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_ACTUATOR, g.actuator)
            jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, g.joint)
            if aid < 0 and jid < 0 and ee.driver and not isinstance(self, MujocoView):
                # A gripper with a driver and a model of its own (a Robotiq on a UR
                # flange) is attached only in the shared world (sim:).
                logger.warning("gripper %r: %s has no %r; it moves only in the shared "
                               "simulation (sim:)", ee.name, self._model_path, g.actuator)
                continue
            if aid < 0 or jid < 0:
                what = (f"actuator {g.actuator!r}" if aid < 0 else f"joint {g.joint!r}")
                raise ValueError(f"gripper {ee.name!r}: {what} (its sim) not found in "
                                 f"{self._model_path}")
            self._grippers.append((ee.name, aid, g.ctrl, int(m.jnt_qposadr[jid]), g.qpos))

    def _gripper_openings(self) -> Dict[str, float]:
        """Each simulated gripper's measured opening, 0 closed .. 1 open (caller holds the lock)."""
        out = {}
        for name, _, _, adr, (q0, q1) in self._grippers:
            out[name] = float(np.clip((float(self.data.qpos[adr]) - q0) / (q1 - q0), 0.0, 1.0))
        return out

    def _command_grippers(self, openings: Mapping[str, float]) -> None:
        """Set each named simulated gripper's actuator to its opening (0 .. 1)."""
        with self._lock:
            for name, aid, (c0, c1), _, _ in self._grippers:
                if name in openings:
                    self.data.ctrl[aid] = c0 + float(openings[name]) * (c1 - c0)

    def _hold_grippers(self) -> None:
        """Every simulated gripper stays at the opening it has now (connect, set_state)."""
        if self._grippers:
            self._command_grippers(self._gripper_openings())

    def _read_q(self) -> np.ndarray:
        """Joint positions in embodiment units, from each joint's first model joint."""
        f = self._first
        return (self.data.qpos[self._qadr] - self._offset[f]) / self._scale[f]

    def _write_q(self, q, dq=None) -> None:
        """Put every model joint at ``offset + scale * q`` (and ``scale * dq``)."""
        q = np.asarray(q, dtype=float)
        self.data.qpos[self._mq] = self._offset + self._scale * q[self._src]
        if dq is not None:
            self.data.qvel[self._mv] = self._scale * np.asarray(dq, dtype=float)[self._src]

    def _model_pd(self):
        """The held command on the model side: ``(q*, dq*, tau_ff, kp, kd)`` per model joint.

        ``kp / scale^2`` keeps the torque per unit of error the user set, in the
        joint's own units (a hand joint's torque is the model torque times ``scale``).
        """
        src, s = self._src, self._scale
        s2 = s * s
        kp = np.broadcast_to(self._cmd_kp, (self._n,))[src] / s2
        kd = np.broadcast_to(self._cmd_kd, (self._n,))[src] / s2
        return (self._offset + s * self._cmd_q[src], s * self._cmd_dq[src],
                self._cmd_tau[src] / s, kp, kd)

    @property
    def control_period(self) -> float:
        hz = self._embodiment.control_hz
        return 1.0 / hz if hz else 0.02

    def connect(self) -> None:
        self._mj = self._import_mujoco()
        self.model = self._build_model()
        self.data = self._mj.MjData(self.model)
        from hirobot.sim.stage import into_joint_ranges

        into_joint_ranges(self._mj, self.model, self.data)
        self._map_joints()
        if self._initial is not None:
            self._write_q(self._initial)
        self._mj.mj_forward(self.model, self.data)
        self._ticks = 0
        self._restart_drift()
        self._cmd_q = self._read_q()
        self._clocks = {c.name: FrameClock(c.fps if c.fps else self._camera_fps)
                        for c in self._cameras}
        self._open_renderers()
        if self._use_viewer:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)
            self._lock = self._viewer.lock()
            atexit.register(self._close_viewer)  # scripts that never disconnect()
        self._hold_grippers()
        self._connected = True
        self.render(force=True)

    # --------------------------------------------------------------- control

    def reset(self, seed: Optional[int] = None) -> None:
        """Ramp kp from 0 while holding the current pose (mirrors the Unitree driver).

        An :meth:`estop` from another thread ends the ramp at the next step
        (:class:`~hirobot.core.robot.RobotStoppedError`), damped. With ``odom``
        drift, the drift starts again from identity once the ramp is done,
        reseeded with ``seed`` (else the configured one), so runs reproduce.
        """
        token = self._stop_token()
        self._restart_cameras()
        start = self._read_q()
        steps = max(1, int(self._ramp_seconds / self.control_period))
        for s in range(steps + 1):
            ratio = min(1.0, s / steps)
            with self._commanding(token):
                self._set_command(start, self._kp * ratio, self._kd, None, None)
                self._advance()
            if self._realtime:
                self._wait(self.control_period, token)
        self._restart_drift(seed)

    def _set_command(self, q, kp, kd, dq, tau) -> None:
        z = np.zeros(self._n)
        self._cmd_q = z if q is None else np.asarray(q, dtype=float).copy()
        self._cmd_dq = z if dq is None else np.asarray(dq, dtype=float).copy()
        self._cmd_tau = z if tau is None else np.asarray(tau, dtype=float).copy()
        self._cmd_kp = np.asarray(kp, dtype=float).copy()
        self._cmd_kd = np.asarray(kd, dtype=float).copy()

    def _advance(self) -> None:
        """Step physics for one control period under the held PD command."""
        m, d, mj = self.model, self.data, self._mj
        with self._lock:
            qs, dqs, tau_ff, kp, kd = self._model_pd()
            for _ in range(self._substeps):
                q = d.qpos[self._mq]
                dq = d.qvel[self._mv]
                tau = kp * (qs - q) + kd * (dqs - dq) + tau_ff
                d.ctrl[self._mact] = np.clip(tau, self._mtau_lo, self._mtau_hi)
                mj.mj_step(m, d)
            self._ticks += 1
            self._step_drift()
        self.render()

    def _send_action(self, action: Action) -> None:
        openings = {k: check_opening(v) for k, v in (action.gripper or {}).items()
                    if any(k == g[0] for g in self._grippers)}
        if openings:
            # In every mode, as a real arm's gripper; it moves under its own actuator.
            self._command_grippers(openings)
        hands = self._grasps.targets(action.gripper) if self._grasps else {}
        if action.joint_target is None:
            if hands:
                self._hold_hands(hands)
            if openings or hands:
                self._idle_step()  # the joints hold their command for the period
            return
        target = np.asarray(action.joint_target, dtype=float)
        kp = self._kp if action.kp is None else np.asarray(action.kp, dtype=float)
        kd = self._kd if action.kd is None else np.asarray(action.kd, dtype=float)
        if action.mode in (ControlMode.POSITION, ControlMode.PD):
            dq = None if action.joint_velocity is None else np.asarray(action.joint_velocity,
                                                                       dtype=float)
            self._set_command(target, kp, kd, dq, None)
        elif action.mode == ControlMode.VELOCITY:
            self._set_command(None, np.zeros(self._n), kd, target, None)
        elif action.mode == ControlMode.TORQUE:
            self._set_command(None, np.zeros(self._n), np.zeros(self._n), None, target)
        else:
            raise ValueError(f"MujocoRobot does not support mode {action.mode!r}")
        if hands:
            self._hold_hands(hands)
        self._watchdog.feed(action.mode)
        self._advance()

    def _hold_hands(self, hands) -> None:
        """Put each hand's joints on position targets under the default gains, in any mode.

        ``hands`` is :meth:`~hirobot.devices.end_effector.Grasps.targets`'s output; the
        other joints keep the command just set.
        """
        kp = np.broadcast_to(self._kp, (self._n,))
        kd = np.broadcast_to(self._kd, (self._n,))
        for buf in ("_cmd_q", "_cmd_dq", "_cmd_tau", "_cmd_kp", "_cmd_kd"):
            setattr(self, buf, np.array(np.broadcast_to(getattr(self, buf), (self._n,)),
                                        dtype=float))
        for idx, q in hands.values():
            self._cmd_q[idx] = q
            self._cmd_dq[idx] = 0.0
            self._cmd_tau[idx] = 0.0
            self._cmd_kp[idx] = kp[idx]
            self._cmd_kd[idx] = kd[idx]

    def _idle_step(self) -> None:
        """Step physics one control period under the held command (no new target)."""
        if self.data is not None:
            self._watchdog.check()
            self._advance()

    def _stop_velocity(self, mode: ControlMode) -> None:
        """Watchdog: drop a stale velocity command, damping the joints to rest."""
        self._cmd_dq = np.zeros(self._n)

    def set_gains(self, kp: Optional[np.ndarray], kd: Optional[np.ndarray]) -> None:
        if kp is not None:
            self._kp = self._per_joint(kp, "kp")
        if kd is not None:
            self._kd = self._per_joint(kd, "kd")

    def damp(self) -> None:
        """Switch the held command to damping (kp = 0, kd = ``damping_kd``)."""
        z = np.zeros(self._n)
        self._set_command(z, z, np.full(self._n, self._damping_kd), None, None)

    # ----------------------------------------------------------- observation

    def get_observation(self) -> Observation:
        if self.data is None:
            raise RuntimeError("Not connected; call connect() first.")
        d = self.data
        with self._lock:
            s = self._scale[self._first]
            obs = Observation(
                joint_pos=self._read_q(),
                joint_vel=d.qvel[self._vadr] / s,
                joint_torque=d.actuator_force[self._act] * s,
            )
            if self._embodiment.floating_base:
                gravity = np.asarray(self.model.opt.gravity, dtype=float)
                if self._has_free:
                    # MuJoCo stores [w, x, y, z]; Observation is [x, y, z, w].
                    fq, fv = self._fq, self._fv
                    obs.base_orientation = d.qpos[[fq + 4, fq + 5, fq + 6, fq + 3]].copy()
                    obs.base_angular_velocity = d.qvel[fv + 3:fv + 6].copy()
                    obs.base_position = d.qpos[fq:fq + 3].copy()
                    obs.base_linear_velocity = d.qvel[fv:fv + 3].copy()
                    # What an IMU's accelerometer reads: specific force (acceleration
                    # minus gravity) in the base frame. qacc of the free joint is the
                    # world-frame acceleration of its body's origin in the last physics
                    # step (mj_step / mj_forward computed it; no extra pass). It is
                    # rotated by the orientation this observation reports, so repeated
                    # calls agree. MuJoCo's accelerometer sensor uses the orientation
                    # at the start of that step: same length, one step of turn apart.
                    rot = quat_to_matrix(obs.base_orientation)
                    obs.base_linear_acceleration = rot.T @ (d.qacc[fv:fv + 3] - gravity)
                    obs.base_frame = "world"
                    if self._drift is not None:
                        self._drift.apply(obs)  # -> "odom", the truth in extra
                else:
                    obs.base_orientation = np.array([0.0, 0.0, 0.0, 1.0])
                    obs.base_angular_velocity = np.zeros(3)
                    # Welded in place: the reaction to gravity, [0, 0, 9.81] upright.
                    obs.base_linear_acceleration = -gravity
            if self._ee_frames:
                # mj_step leaves body poses one physics step behind qpos; bring them level
                # so ee_poses match joint_pos (mj_kinematics only touches derived positions).
                self._mj.mj_kinematics(self.model, d)
                obs.ee_poses = self._ee_poses()
            obs.gripper.update(self._gripper_openings())
            if self._grasps:
                obs.gripper.update(self._grasps.openings(obs.joint_pos))
            for key, (adr, dim) in self._sensor_adr.items():
                # Filled by the last mj_step / mj_forward, with the body state above.
                obs.extra[key] = d.sensordata[adr:adr + dim].copy()
            obs.stamps["body"] = Stamp(float(d.time), self._ticks + 1)
            if self._forces is not None:
                obs.wrench, obs.tactile = self._forces.read(d)
                for name in self._forces.names:
                    obs.stamps[name] = obs.stamps["body"]  # read with the body state
            if obs.base_position is not None:
                obs.stamps["odom"] = obs.stamps["body"]  # read with the body state
            self._render_images(obs)
        return obs

    def now(self) -> float:
        """Simulated time (``data.time``); 0 before :meth:`connect`."""
        return 0.0 if self.data is None else float(self.data.time)

    def _body_pose(self, bid: int) -> np.ndarray:
        d = self.data
        return np.concatenate([d.xpos[bid], d.xquat[bid][[1, 2, 3, 0]]])  # MuJoCo quat is [w,x,y,z]

    def _ee_poses(self) -> dict:
        """End-effector poses in the base frame (caller holds the lock)."""
        to_base = pose_inverse(self._body_pose(self._root))
        return {name: pose_compose(to_base, pose_compose(self._body_pose(bid), offset))
                for name, bid, offset in self._ee_frames}

    # ------------------------------------------------------ state sync / view

    def set_state(self, joint_pos: np.ndarray, joint_vel: Optional[np.ndarray] = None,
                  base_orientation: Optional[np.ndarray] = None) -> None:
        """Overwrite the simulated state (kinematic: no physics step).

        Used to start a simulation from a measured pose (the real robot's,
        for a rehearsal), or to show a measured state in the viewer. ``base_orientation`` is ``[x, y, z, w]`` and is
        ignored when the base is fixed. The held command is reset to hold this
        pose with zero gains, so nothing jumps when physics resumes.
        """
        d, mj = self.data, self._mj
        with self._lock:
            self._write_q(joint_pos, np.zeros(self._n) if joint_vel is None else joint_vel)
            if self._has_free:
                d.qvel[self._fv:self._fv + 6] = 0.0
            if self._has_free and base_orientation is not None:
                q = np.asarray(base_orientation, dtype=float)
                norm = np.linalg.norm(q)
                if norm > 0:
                    d.qpos[self._fq + 3:self._fq + 7] = q[[3, 0, 1, 2]] / norm  # MuJoCo [w,x,y,z]
            mj.mj_forward(self.model, d)
        self._hold_grippers()
        self._restart_cameras()
        z = np.zeros(self._n)
        self._set_command(np.asarray(joint_pos, dtype=float), z, z, None, None)
        self.render()

    def render(self, force: bool = False) -> None:
        """Push the current state to the viewer, at most ``_VIEWER_HZ``."""
        v = self._viewer
        if v is None or not v.is_running():
            return
        now = time.time()
        if force or now - self._last_sync >= 1.0 / _VIEWER_HZ:
            v.sync()
            self._last_sync = now

    @property
    def viewer_running(self) -> bool:
        return self._viewer is not None and self._viewer.is_running()

    def disconnect(self) -> None:
        if self._connected:
            self.damp()
        self._connected = False
        self._close_renderers()
        self._close_viewer()

    def _close_viewer(self, timeout: float = 3.0) -> None:
        """Close the viewer and wait for its render thread to stop.

        Exiting the process while that thread is still tearing down (or never
        closing it) segfaults inside GLFW, so this blocks until it is gone.
        """
        v, self._viewer = self._viewer, None
        if v is None:
            return
        # The viewer's lock dies with it; later reads (e.g. after disconnect) need a live one.
        self._lock = threading.RLock()
        v.close()
        deadline = time.time() + timeout
        while v.is_running() and time.time() < deadline:
            time.sleep(0.02)
        time.sleep(0.2)  # let GLFW finish destroying the window


class MujocoView(MujocoRobot):
    """One body's view of a shared :class:`~hirobot.sim.sim_world.SimWorld`.

    Reads and writes only its own joints (the world's names start with
    ``prefix``); the world steps once every view has its command for the
    period. Everything else is as :class:`MujocoRobot`: gains, the reset ramp,
    :meth:`damp`, :meth:`set_state`, the velocity watchdog. ``ee_poses`` are in
    the frame of the body's own root link. The mounted cameras of the body's
    node come in its observation (the world renders them); the world owns the
    viewer.

    Args:
        embodiment: The body's embodiment (unprefixed names, no cameras).
        world: The shared world.
        prefix: This body's prefix in the world (``left/``; ``""`` for the root's body).
        path: Its part path, for messages.
    """

    def __init__(self, embodiment: Embodiment, world, prefix: str = "", path: str = "body",
                 default_kp: Union[float, Sequence[float]] = 60.0,
                 default_kd: Union[float, Sequence[float]] = 1.0,
                 ramp_seconds: float = 2.0, damping_kd: float = 8.0,
                 initial_joint_pos: Optional[Sequence[float]] = None,
                 armature: Union[None, float, Sequence[float]] = None,
                 frictionloss: Union[None, float, Sequence[float]] = None,
                 command_timeout_s: Optional[float] = DEFAULT_COMMAND_TIMEOUT_S,
                 odom: Optional[Mapping[str, Any]] = None,
                 sensors: Optional[Mapping[str, str]] = None) -> None:
        self._path = path
        super().__init__(embodiment, model_path=path,
                         realtime=world.realtime, default_kp=default_kp,
                         default_kd=default_kd, ramp_seconds=ramp_seconds,
                         damping_kd=damping_kd, initial_joint_pos=initial_joint_pos,
                         armature=armature, frictionloss=frictionloss,
                         command_timeout_s=command_timeout_s, odom=odom,
                         sensors=sensors)
        self.world = world
        self._prefix = prefix
        self._path = path
        self._model_path = f"the simulation world ({path})"
        world.add_view(self)

    # The world owns these; the view reads them from it.
    @property
    def _lock(self):  # type: ignore[override]
        return self.world.lock

    @_lock.setter
    def _lock(self, value) -> None:  # MujocoRobot.__init__ sets one
        pass

    @property
    def _ticks(self) -> int:  # type: ignore[override]
        return self.world.ticks

    @_ticks.setter
    def _ticks(self, value: int) -> None:
        pass

    @property
    def control_period(self) -> float:
        return self.world.period

    @property
    def viewer_running(self) -> bool:
        return self.world.viewer_running

    def render(self, force: bool = False) -> None:
        self.world.render(force)

    # ----------------------------------------------------------- lifecycle

    def connect(self) -> None:
        self.world.connect()  # builds the model and binds every view, once
        self._restart_drift()
        self._connected = True

    def _bind(self, world) -> None:
        """Map this body's joints in the world's model (``SimWorld.connect``)."""
        self._mj, self.model, self.data = world.mj, world.model, world.data
        self._map_joints()
        self._substeps = world.substeps
        if self._initial is not None:
            self._write_q(self._initial)

    def _hold_here(self) -> None:
        """Hold the pose at connect with the default gains.

        In a shared world one body's reset ramp steps the others too; holding
        keeps them where they are meanwhile (a body alone in its world is never
        stepped before its reset, as with :class:`MujocoRobot`).
        """
        z = np.zeros(self._n)
        self._set_command(self._read_q(), self._kp, self._kd, z, z)
        self._hold_grippers()

    def disconnect(self) -> None:
        if self._connected:
            self.damp()
        self._connected = False
        self.world.disconnect()

    # ------------------------------------------------------------- physics

    def _advance(self) -> None:
        """This body has its command for the period; the world steps when all have."""
        self.world.ready(self)

    def _apply_torque(self) -> None:
        """Set this body's PD for one physics step (``SimWorld.step``).

        The world's actuators compute ``ctrl - kp q - kd dq`` (``SimWorld._as_motors``),
        so ``ctrl = kp q* + kd dq* + tau_ff`` gives
        ``tau = kp (q* - q) + kd (dq* - dq) + tau_ff``, clamped by the actuator's
        force range; the damping is integrated implicitly when the model's
        integrator is.
        """
        m, d, a = self.model, self.data, self._mact
        qs, dqs, tau_ff, kp, kd = self._model_pd()  # per model joint (joint_map)
        m.actuator_biasprm[a, 1] = -kp
        m.actuator_biasprm[a, 2] = -kd
        d.ctrl[a] = kp * qs + kd * dqs + tau_ff

    def _drift_key(self) -> int:
        return zlib.crc32(self._path.encode())

    def _after_step(self) -> None:
        """After each world step: one period of odometry drift."""
        self._step_drift()

    def reset(self, seed: Optional[int] = None) -> None:
        """Ramp kp from 0 holding the current pose; the world steps with it.

        The other bodies keep their commands for the ramp's steps (their
        simulated time passes with this one's).
        """
        token = self._stop_token()
        self._restart_cameras()
        start = self._read_q()
        steps = max(1, int(self._ramp_seconds / self.control_period))
        for s in range(steps + 1):
            ratio = min(1.0, s / steps)
            with self._commanding(token):
                self._set_command(start, self._kp * ratio, self._kd, None, None)
                self.world.step()
            if self._realtime:
                self._wait(self.control_period, token)
        self._restart_drift(seed)

    def _open_renderers(self) -> None:
        """Nothing: the world renders every camera."""

    def _close_renderers(self) -> None:
        """Nothing: the world closes its renderers."""

    def _render_images(self, obs: Observation) -> None:
        """The mounted cameras of this body's node, from the world (caller holds the lock)."""
        for cam in self._embodiment.cameras:
            if cam.mount is None:
                continue
            frame = self.world.camera_rgbd(self._prefix + cam.name)
            if frame is not None:
                obs.images[cam.name], d, obs.stamps[cam.name] = frame
                if d is not None:
                    obs.depth[cam.name] = d

    def _restart_cameras(self) -> None:
        """The world's state jumped: every camera in it renders on its next frame."""
        self.world.restart_cameras()
