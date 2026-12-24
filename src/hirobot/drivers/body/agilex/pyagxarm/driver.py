"""AgileX arms over ``pyAgxArm`` (registered as ``agilex_pyagxarm``).

Wraps AgileX's next-generation `pyAgxArm <https://github.com/agilexrobotics/pyAgxArm>`_
SDK over SocketCAN (or another ``python-can`` backend supported by ``pyAgxArm``).
Supports the 6-DoF PiPER family (``piper``, ``piper_h``, ``piper_l``, ``piper_x``)
and the 7-DoF ``nero``, with an optional ``agx_gripper`` parallel gripper on the
same CAN bus.

``connect()`` initializes the arm (and optional gripper parser) and starts the
SDK's background reader thread without transmitting any CAN frames, so reading
never moves or enables the arm. Motors are enabled on the first command, not
before.

``pyAgxArm`` decodes feedback directly into SI units: joint angles in rad, motor
velocities in rad/s, motor torques in N*m, flange poses as ``[x, y, z, roll,
pitch, yaw]`` in m / rad (extrinsic XYZ: ``R = Rz(yaw) Ry(pitch) Rx(roll)``),
gripper width in m, driver voltages in V, and temperatures in deg C.

Commands use joint-space moves (``move_j``): :meth:`send_action` with a
``POSITION`` ``joint_target`` sets ``speed_percent`` once and sends ``move_j``.
``Action.gripper`` (0 closed, 1 open) maps linearly onto ``[0, gripper_max_m]``
and is sent via ``move_gripper_m``.

``estop()`` commands ``move_j`` to the currently measured joint angles so the
arm holds where it is and stays powered. It intentionally avoids the controller's
damped quick stop (``electronic_emergency_stop`` / ``reset``), which lets the arm
sink under damping and requires a manual recovery sequence. Because ``pyAgxArm``
(pinned at ``d90e234``) merges per-pair CAN frames inside ``get_joint_angles()``
while reporting only the last frame's timestamp, ``connect()`` and ``_estop()``
inspect the SDK's ``_parser`` sub-frames (``joint_12``, ``joint_34``,
``joint_56``, plus ``joint_7`` on Nero) using a before/after consistency check.
If a future ``pyAgxArm`` release omits ``_parser``, the driver logs a warning
and falls back to the aggregated ``get_joint_angles().timestamp``. If joint
feedback is missing, stale (older than ``feedback_stale_s``), inconsistent, or
non-finite, ``_estop()`` refuses to send ``move_j`` and raises ``RuntimeError``
while the robot remains in the fault state.
"""

from __future__ import annotations

import logging
import math
import time
from typing import Any, Optional, Tuple

import numpy as np

from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import StampCounter
from hirobot.core.types import Action, ControlMode, Observation, RobotStatus
from hirobot.geometry.transforms import euler_xyz_to_quat
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import require_sdk

logger = logging.getLogger(__name__)

_SUPPORTED_MODELS = {
    "piper": 6,
    "piper_h": 6,
    "piper_l": 6,
    "piper_x": 6,
    "nero": 7,
}

_FRAME_JOINT_FIELDS = {
    "joint_12": ("joint_1", "joint_2"),
    "joint_34": ("joint_3", "joint_4"),
    "joint_56": ("joint_5", "joint_6"),
    "joint_7": ("joint_7",),
}

_ESTOP_SNAPSHOT_ATTEMPTS = 3


@register_body("agilex_pyagxarm")
class AgxArmRobot(Robot):
    """An AgileX arm (PiPER series or Nero) and optional gripper over ``pyAgxArm``.

    Args:
        embodiment: The arm embodiment (6 DoFs for PiPER models, 7 for Nero).
            Its first end-effector is the flange frame reported in ``ee_poses``,
            and its first end-effector with a gripper is the ``Observation.gripper``
            / ``Action.gripper`` key.
        robot: Model identifier passed to ``pyAgxArm`` (``"piper"``, ``"piper_h"``,
            ``"piper_l"``, ``"piper_x"``, or ``"nero"``).
        firmware_version: Firmware profile passed to ``create_agx_arm_config``
            (upstream spells the parameter ``firmeware_version``), e.g.
            ``"default"``, ``"v183"``, ``"v188"``, ``"v189"`` for PiPER.
        can: CAN channel name (e.g. ``"can0"``, ``"can_left"``).
        interface: ``python-can`` backend interface (default ``"socketcan"``).
        bitrate: CAN bus bitrate in bit/s (default ``1000000``).
        speed_percent: Speed of joint moves, 1-100 % of maximum.
        gripper: Read and command the ``agx_gripper`` effector on the same bus.
            ``False`` leaves it uninitialized and reports no gripper.
        gripper_max_m: Stroke (m) that ``Action.gripper = 1`` opens to (0.07 m
            on the standard PiPER parallel gripper).
        gripper_effort_n: Gripping force for gripper commands (N, 0-5).
        feedback_timeout_s: How long ``connect()`` waits for the first joint
            feedback before raising ``ConnectionError``.
        feedback_stale_s: Maximum age (s) of joint feedback accepted by
            ``_estop()`` before refusing to send ``move_j`` and raising
            ``RuntimeError``.
        network_interface: Ignored (filled in by ``make_robot`` for hardware).
    """

    action_modes = (ControlMode.POSITION,)

    def __init__(
        self,
        embodiment: Embodiment,
        robot: str = "piper",
        firmware_version: str = "default",
        can: str = "can0",
        interface: str = "socketcan",
        bitrate: int = 1000000,
        speed_percent: int = 30,
        gripper: bool = True,
        gripper_max_m: float = 0.07,
        gripper_effort_n: float = 1.0,
        feedback_timeout_s: float = 2.0,
        feedback_stale_s: float = 0.5,
        network_interface: Optional[str] = None,
    ) -> None:
        self._embodiment = embodiment
        model = str(robot).strip().lower()
        if model not in _SUPPORTED_MODELS:
            supported = ", ".join(sorted(_SUPPORTED_MODELS))
            raise ValueError(f"unsupported pyAgxArm robot {robot!r}; expected one of: {supported}")
        expected_dofs = _SUPPORTED_MODELS[model]
        if embodiment.num_dofs != expected_dofs:
            raise ValueError(
                f"AgxArmRobot(robot={model!r}) drives {expected_dofs} joints; "
                f"the embodiment has {embodiment.num_dofs}"
            )
        if not 1 <= int(speed_percent) <= 100:
            raise ValueError(f"speed_percent must be in 1..100, got {speed_percent}")
        gripper_max = float(gripper_max_m)
        if not math.isfinite(gripper_max) or gripper_max <= 0.0:
            raise ValueError(f"gripper_max_m must be finite and positive, got {gripper_max_m}")
        gripper_effort = float(gripper_effort_n)
        if not math.isfinite(gripper_effort) or not 0.0 <= gripper_effort <= 5.0:
            raise ValueError(
                f"gripper_effort_n must be finite and in 0..5 N, got {gripper_effort_n}"
            )
        if int(bitrate) <= 0:
            raise ValueError(f"bitrate must be positive, got {bitrate}")
        feedback_timeout = float(feedback_timeout_s)
        if not math.isfinite(feedback_timeout) or feedback_timeout <= 0.0:
            raise ValueError(
                f"feedback_timeout_s must be finite and positive, got {feedback_timeout_s}"
            )
        feedback_stale = float(feedback_stale_s)
        if not math.isfinite(feedback_stale) or feedback_stale <= 0.0:
            raise ValueError(
                f"feedback_stale_s must be finite and positive, got {feedback_stale_s}"
            )

        self._robot_model = model
        self._firmware_version = str(firmware_version)
        self.can = str(can)
        self._interface = str(interface)
        self._bitrate = int(bitrate)
        self._speed = int(speed_percent)
        self._gripper_max = gripper_max
        self._gripper_effort = gripper_effort
        self._feedback_timeout_s = feedback_timeout
        self._feedback_stale_s = feedback_stale

        ees = list(embodiment.end_effectors)
        self._ee = ees[0].name if ees else "ee"
        with_gripper = [ee.name for ee in ees if ee.has_gripper]
        self._gripper = (with_gripper[0] if with_gripper else self._ee) if gripper else None

        self._arm: Any = None
        self._effector: Any = None
        self._connected = False
        self._speed_configured = False
        self._stamps = StampCounter()

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ lifecycle

    def connect(self) -> None:
        require_sdk(__package__, "AgxArmRobot")
        try:
            from pyAgxArm import AgxArmFactory, create_agx_arm_config
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError(
                "AgxArmRobot needs pyAgxArm; install it with 'hirobot setup' "
                "or from https://github.com/agilexrobotics/pyAgxArm."
            ) from exc

        cfg = create_agx_arm_config(
            robot=self._robot_model,
            comm="can",
            firmeware_version=self._firmware_version,
            channel=self.can,
            interface=self._interface,
            bitrate=self._bitrate,
        )
        arm = AgxArmFactory.create_arm(cfg)
        if getattr(arm, "_parser", None) is None:
            logger.warning(
                "AgxArmRobot(%s): pyAgxArm instance has no '_parser' sub-frame cache; "
                "per-frame joint freshness checks will fall back to aggregated "
                "get_joint_angles().timestamp",
                self.can,
            )
        effector = arm.init_effector("agx_gripper") if self._gripper is not None else None
        arm.connect(start_read_thread=True)

        self._arm = arm
        self._effector = effector
        self._connected = True
        self._speed_configured = False

        deadline = time.monotonic() + self._feedback_timeout_s
        while not self._joint_feedback_complete(arm):
            if time.monotonic() > deadline:
                self.disconnect()
                raise ConnectionError(
                    f"no AgileX {self._robot_model} joint feedback on {self.can} within "
                    f"{self._feedback_timeout_s} s; is the arm powered and the CAN interface "
                    f"up at {self._bitrate} bit/s?"
                )
            time.sleep(0.01)

        # Low-speed driver status (enable, voltage, temperature) arrives at 20 Hz,
        # one motor per frame; wait briefly so get_status() sees all joints.
        n = self._embodiment.num_dofs
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline and not all(
            arm.get_driver_states(i) is not None for i in range(1, n + 1)
        ):
            time.sleep(0.01)

    def disconnect(self) -> None:
        if self._arm is not None:
            try:
                self._arm.disconnect()
            except Exception:  # noqa: BLE001 - closing anyway
                pass
        self._arm = None
        self._effector = None
        self._connected = False
        self._speed_configured = False

    def _require(self) -> Any:
        if not self._connected or self._arm is None:
            raise RuntimeError("Not connected; call connect() first.")
        return self._arm

    # ------------------------------------------------------------ reading

    def get_observation(self) -> Observation:
        arm = self._require()
        ja = arm.get_joint_angles()
        if ja is None:
            raise RuntimeError(f"no joint angle feedback on {self.can}")
        n = self._embodiment.num_dofs
        stamp = self._stamps.tick()

        joint_pos = np.asarray(ja.msg, dtype=float)
        motors = [arm.get_motor_states(i) for i in range(1, n + 1)]
        if all(ms is not None for ms in motors):
            joint_vel = np.array([float(ms.msg.velocity) for ms in motors], dtype=float)
            joint_torque = np.array([float(ms.msg.torque) for ms in motors], dtype=float)
        else:
            joint_vel = None
            joint_torque = None

        obs = Observation(
            joint_pos=joint_pos,
            joint_vel=joint_vel,
            joint_torque=joint_torque,
        )

        fp = arm.get_flange_pose()
        if fp is not None:
            vals = fp.msg
            xyz = np.asarray(vals[:3], dtype=float)
            obs.ee_poses[self._ee] = np.concatenate([xyz, euler_xyz_to_quat(vals[3:6])])

        if self._gripper is not None and self._effector is not None:
            gs = self._effector.get_gripper_status()
            if gs is not None:
                stroke = float(gs.msg.value)
                obs.gripper[self._gripper] = float(np.clip(stroke / self._gripper_max, 0.0, 1.0))
                obs.stamps[self._gripper] = stamp

        obs.stamps["body"] = stamp
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if not self._connected:
            return status
        arm = self._require()
        n = self._embodiment.num_dofs
        names = self._embodiment.joint_names

        drivers = [arm.get_driver_states(i) for i in range(1, n + 1)]
        if all(d is not None for d in drivers):
            status.joint_temperature = np.array([float(d.msg.motor_temp) for d in drivers])
            status.board_temperature = {
                f"{name}_driver": float(d.msg.foc_temp) for name, d in zip(names, drivers)
            }
            status.extra["voltage_v"] = float(drivers[0].msg.vol)

        status.extra["enabled"] = [bool(v) for v in arm.get_joints_enable_status_list()]

        fps = arm.get_fps()
        if fps is not None:
            status.extra["fps"] = float(fps)

        arm_st = arm.get_arm_status()
        if arm_st is not None:
            msg = arm_st.msg
            err = int(getattr(msg, "err_code", 0) or 0)
            if err:
                status.extra["err_code"] = err
            status.extra.update({
                "ctrl_mode": str(msg.ctrl_mode),
                "arm_status": str(msg.arm_status),
                "mode_feedback": str(msg.mode_feedback),
                "motion_status": str(msg.motion_status),
            })
        return status

    # ------------------------------------------------------------ commands

    def reset(self, seed: Optional[int] = None) -> None:
        """Nothing to do: the arm stays where it is (there is no home pose to go to)."""

    def _joint_frame_names(self) -> Tuple[str, ...]:
        """Per-CAN-frame parser attributes backing ``pyAgxArm`` joint angles.

        In ``pyAgxArm`` (pinned at ``d90e234``), ``get_joint_angles()`` merges
        ``_parser.joint_12``, ``joint_34``, ``joint_56`` (and ``joint_7`` on
        7-DoF Nero), leaves missing sub-frames at ``0.0``, and overwrites the
        combined ``timestamp`` with only the last non-None sub-frame. Checking
        every sub-frame avoids accepting partially missing or stale joints.
        """
        if self._embodiment.num_dofs == 7:
            return ("joint_12", "joint_34", "joint_56", "joint_7")
        return ("joint_12", "joint_34", "joint_56")

    def _joint_feedback_complete(self, arm: Any) -> bool:
        if arm.get_joint_angles() is None:
            return False
        parser = getattr(arm, "_parser", None)
        if parser is not None:
            return all(getattr(parser, name, None) is not None for name in self._joint_frame_names())
        return True

    def _check_feedback_timestamp(self, ts: Any, label: str, now: float) -> float:
        try:
            ts_val = float(ts) if ts is not None else float("nan")
        except (TypeError, ValueError):
            ts_val = float("nan")
        if not math.isfinite(ts_val) or ts_val <= 0.0:
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                f"invalid {label} feedback timestamp {ts!r}"
            )
            logger.error(msg)
            raise RuntimeError(msg)

        age = now - ts_val
        if age > self._feedback_stale_s or age < -self._feedback_stale_s:
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                f"stale or abnormal {label} feedback (age={age:.3f} s, "
                f"limit=±{self._feedback_stale_s:.3f} s)"
            )
            logger.error(msg)
            raise RuntimeError(msg)
        return ts_val

    def _read_parser_joint_frames(
        self, parser: Any, now: float
    ) -> Tuple[Tuple[float, ...], np.ndarray]:
        names = self._joint_frame_names()
        frames = [getattr(parser, name, None) for name in names]
        if all(frame is None for frame in frames):
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                "no joint angle feedback available"
            )
            logger.error(msg)
            raise RuntimeError(msg)

        timestamps = []
        frame_values = []
        for name, frame in zip(names, frames):
            if frame is None:
                msg = (
                    f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                    f"missing joint feedback frame {name!r}"
                )
                logger.error(msg)
                raise RuntimeError(msg)
            timestamps.append(
                self._check_feedback_timestamp(getattr(frame, "timestamp", None), name, now)
            )
            fmsg = getattr(frame, "msg", None)
            fields = _FRAME_JOINT_FIELDS[name]
            if fmsg is None or not all(hasattr(fmsg, fld) for fld in fields):
                msg = (
                    f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                    f"abnormal joint feedback frame {name!r}: {fmsg!r}"
                )
                logger.error(msg)
                raise RuntimeError(msg)
            for fld in fields:
                raw_val = getattr(fmsg, fld)
                try:
                    val = float(raw_val)
                except (TypeError, ValueError) as exc:
                    msg = (
                        f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                        f"abnormal joint feedback in {name}.{fld}: {raw_val!r}"
                    )
                    logger.error(msg)
                    raise RuntimeError(msg) from exc
                if not math.isfinite(val):
                    msg = (
                        f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                        f"abnormal joint feedback in {name}.{fld}: {raw_val!r}"
                    )
                    logger.error(msg)
                    raise RuntimeError(msg)
                frame_values.append(val)

        expected = self._embodiment.num_dofs
        frame_q = np.asarray(frame_values, dtype=float)
        if frame_q.shape != (expected,):
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                f"abnormal joint feedback frame count (expected {expected}, got {frame_q.shape[0]})"
            )
            logger.error(msg)
            raise RuntimeError(msg)
        return tuple(timestamps), frame_q

    def _read_joint_angles_vector(self, ja: Any) -> np.ndarray:
        raw = getattr(ja, "msg", None)
        try:
            q = np.asarray(raw, dtype=float)
        except (TypeError, ValueError) as exc:
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                f"unreadable joint feedback: {raw!r}"
            )
            logger.error(msg)
            raise RuntimeError(msg) from exc

        expected = self._embodiment.num_dofs
        if q.ndim != 1 or q.shape[0] != expected or not bool(np.all(np.isfinite(q))):
            msg = (
                f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                f"abnormal joint feedback (expected {expected} finite values, got {raw!r})"
            )
            logger.error(msg)
            raise RuntimeError(msg)
        return q

    def _estop(self) -> None:
        """Hold the measured joint positions without disabling or damping the arm.

        Raises ``RuntimeError`` without sending ``move_j`` if live joint
        feedback is missing, partially missing, stale, inconsistent across
        before/after timestamp reads, or malformed (wrong length or non-finite).
        """
        if not self._connected:
            return
        arm = self._require()
        parser = getattr(arm, "_parser", None)

        if parser is not None:
            q: Optional[np.ndarray] = None
            for _ in range(_ESTOP_SNAPSHOT_ATTEMPTS):
                ts_before, _ = self._read_parser_joint_frames(parser, time.time())
                ja = arm.get_joint_angles()
                if ja is None:
                    msg = (
                        f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                        "no joint angle feedback available"
                    )
                    logger.error(msg)
                    raise RuntimeError(msg)
                q_cand = self._read_joint_angles_vector(ja)
                now_after = time.time()
                ts_after, frame_q = self._read_parser_joint_frames(parser, now_after)
                self._check_feedback_timestamp(
                    getattr(ja, "timestamp", None), "joint_angles", now_after
                )
                if ts_after == ts_before and bool(
                    np.allclose(q_cand, frame_q, rtol=0.0, atol=1e-9)
                ):
                    q = q_cand
                    break
            if q is None:
                msg = (
                    f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                    "inconsistent joint angle and timestamp feedback across retries"
                )
                logger.error(msg)
                raise RuntimeError(msg)
        else:
            logger.warning(
                "AgxArmRobot(%s): estop() falling back to aggregated "
                "get_joint_angles().timestamp because '_parser' is unavailable",
                self.can,
            )
            ja = arm.get_joint_angles()
            if ja is None:
                msg = (
                    f"AgxArmRobot({self.can}): cannot hold position in estop(); "
                    "no joint angle feedback available"
                )
                logger.error(msg)
                raise RuntimeError(msg)
            self._check_feedback_timestamp(
                getattr(ja, "timestamp", None), "joint_angles", time.time()
            )
            q = self._read_joint_angles_vector(ja)

        arm.move_j([float(v) for v in q])

    def _enable(self, arm: Any) -> None:
        if not all(arm.get_joints_enable_status_list()):
            arm.enable(255)

    def _send_action(self, action: Action) -> None:
        arm = self._require()
        if action.mode != ControlMode.POSITION:
            raise ValueError(f"AgxArmRobot does not support mode {action.mode!r}")

        opening = action.gripper.get(self._gripper) if (action.gripper and self._gripper) else None
        if opening is not None:
            opening = float(opening)
            if not 0.0 <= opening <= 1.0:
                raise ValueError(f"gripper {self._gripper!r}: {opening} is outside [0, 1]")

        if action.joint_target is None and opening is None:
            return

        self._enable(arm)

        if action.joint_target is not None:
            q = [float(v) for v in np.asarray(action.joint_target, dtype=float)]
            if not self._speed_configured:
                arm.set_speed_percent(self._speed)
                self._speed_configured = True
            arm.move_j(q)

        if opening is not None and self._effector is not None:
            width_m = opening * self._gripper_max
            self._effector.move_gripper_m(value=width_m, force=self._gripper_effort)
