"""Pollen Robotics Reachy Mini over the ``reachy_mini`` SDK (registered as ``pollen_reachy_mini_sdk``).

**Not run on hardware.** Written against reachy_mini 1.16.0's source and tested only
against a fake SDK (``tests/drivers/body/pollen/reachy_mini_sdk/``).

Reachy Mini is a desktop head on a turning body: 9 motors, ``yaw_body``, the six
horns ``stewart_1..6`` of the Stewart platform that holds the head, and the two
antennas. The SDK (``pip install 'hirobot[reachy_mini]'``, Python 3.11+) does not talk
to the motors itself; it is a client of the Reachy Mini daemon over WebSocket. Start
the daemon first (``reachy-mini-daemon``; on a Reachy Mini Wireless it runs on the
robot), and give ``host`` when it is not on this computer.

Joint targets use the SDK's private ``ReachyMini._set_joint_positions`` (the daemon's
``set_head_joints`` / ``set_antennas`` commands). The public API takes a head *pose*
(4x4) and solves the stewart angles with its own inverse kinematics; it has no
joint-level setter, and hiRobot's joints are the motor angles. That call is the
risk: Pollen may change or drop it in any release. It is made in one place
(:class:`_Sdk`), and the driver refuses SDK versions from :data:`SDK_BELOW` on until
someone checks it again and raises the bound (with ``pyproject``'s ``reachy_mini``
extra). Reading uses the public ``get_current_joint_positions``.

Order and sign. The SDK reads and commands ``[yaw_body, stewart_1..6]`` and
``[right_antenna, left_antenna]``, the embodiment's order. The antennas' sign is the
MJCF's, the negative of the SDK's (Pollen's own MuJoCo backend negates them too), so
one value means one pose in simulation and on the robot: :data:`SIGN` flips them both
ways. ``yaw_body`` and the stewart joints keep the SDK's sign.

``connect()`` opens the client with ``media_backend="no_media"`` (no camera or audio
pipeline) and sends nothing: it does not enable the motors or wake the robot up. The
first command enables them (``enable_motors``, which first pins every target to the
present pose, so nothing jumps). ``estop()`` holds the measured joint positions if
the driver has enabled the motors, and otherwise leaves them off; it never calls
``disable_motors``, which would let the head drop.
"""

from __future__ import annotations

import time
from typing import Any, Optional, Sequence, Tuple

import numpy as np

from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import StampCounter
from hirobot.core.types import Action, ControlMode, Observation, RobotStatus
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import parse_version, require_sdk

JOINTS = ("yaw_body", "stewart_1", "stewart_2", "stewart_3", "stewart_4", "stewart_5",
          "stewart_6", "right_antenna", "left_antenna")
#: Per joint, embodiment value = SIGN * SDK value: the antennas are negated.
SIGN = np.array([1, 1, 1, 1, 1, 1, 1, -1, -1], dtype=float)
#: First reachy_mini version the driver refuses (the private call is unchecked there).
SDK_BELOW = "1.17"


class _Sdk:
    """The one place that touches ``reachy_mini.ReachyMini``, in SDK order and sign."""

    def __init__(self, mini: Any) -> None:
        self.mini = mini

    def read(self) -> Tuple[Sequence[float], Sequence[float]]:
        """``(head [yaw_body, stewart_1..6], antennas [right, left])``, SDK sign."""
        return self.mini.get_current_joint_positions()

    def command(self, head: Sequence[float], antennas: Sequence[float]) -> None:
        # Private in reachy_mini 1.16 ("[Internal]"); see the module docstring.
        self.mini._set_joint_positions(head_joint_positions=list(head),
                                       antennas_joint_positions=list(antennas))

    def enable(self) -> None:
        self.mini.enable_motors()

    def status(self) -> Any:
        """The daemon's last ``DaemonStatus``, or ``None`` before the first one."""
        try:
            return self.mini.client.get_status(wait=False)
        except AssertionError:  # the SDK asserts until a status message arrived
            return None

    def close(self) -> None:
        self.mini.client.disconnect()


def _check_below(version: Optional[str]) -> None:
    if version is not None and parse_version(version) >= parse_version(SDK_BELOW):
        raise ImportError(
            f"ReachyMiniRobot was written against reachy-mini < {SDK_BELOW} (it calls the "
            f"private ReachyMini._set_joint_positions); found {version}. Install "
            f"'reachy-mini<{SDK_BELOW}' (pip install 'hirobot[reachy_mini]').")


@register_body("pollen_reachy_mini_sdk")
class ReachyMiniRobot(Robot):
    """A Pollen Robotics Reachy Mini through its daemon, joints only.

    Args:
        embodiment: The 9-joint body (``body/pollen/reachy_mini``), joints named as
            in :data:`JOINTS`.
        host: The daemon's host. The SDK tries ``localhost`` first, then this.
        port: The daemon's port.
        connection_mode: The SDK's ``"auto"`` (default), ``"localhost_only"`` or
            ``"network"``.
        robot_name: The SDK's ``robot_name`` (a non-default one is found by mDNS).
        timeout_s: How long ``connect()`` waits for the daemon and the first joint
            reading.
        network_interface: Ignored (filled in by ``make_robot`` for hardware).
    """

    action_modes = (ControlMode.POSITION,)

    def __init__(
        self,
        embodiment: Embodiment,
        host: str = "reachy-mini.local",
        port: int = 8000,
        connection_mode: str = "auto",
        robot_name: str = "reachy_mini",
        timeout_s: float = 5.0,
        network_interface: Optional[str] = None,
    ) -> None:
        if tuple(embodiment.joint_names) != JOINTS:
            raise ValueError(f"ReachyMiniRobot drives the joints {list(JOINTS)} in that order; "
                             f"the embodiment has {list(embodiment.joint_names)}")
        self._embodiment = embodiment
        self.host = str(host)
        self.port = int(port)
        self._mode = str(connection_mode)
        self._robot_name = str(robot_name)
        self._timeout_s = float(timeout_s)
        self._sdk: Optional[_Sdk] = None
        self._enabled = False
        self._stamps = StampCounter()

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ lifecycle

    def connect(self) -> None:
        found = require_sdk(__package__, "ReachyMiniRobot")
        _check_below(found.get("reachy-mini"))
        try:
            from reachy_mini import ReachyMini
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError("ReachyMiniRobot needs reachy_mini; install it with "
                              "pip install 'hirobot[reachy_mini]' (Python 3.11+).") from exc
        try:
            mini = ReachyMini(robot_name=self._robot_name, host=self.host, port=self.port,
                              connection_mode=self._mode, timeout=self._timeout_s,
                              media_backend="no_media")
        except Exception as exc:  # noqa: BLE001 - the SDK raises several kinds
            raise ConnectionError(
                f"no Reachy Mini daemon at localhost or {self.host}:{self.port} ({exc}); "
                "is reachy-mini-daemon running?") from exc
        self._sdk = _Sdk(mini)
        self._enabled = False
        deadline = time.monotonic() + self._timeout_s
        while True:
            try:
                self._sdk.read()
                break
            except AssertionError:  # the SDK asserts until the first joint message
                if time.monotonic() > deadline:
                    self.disconnect()
                    raise ConnectionError(
                        f"no joint positions from the Reachy Mini daemon within "
                        f"{self._timeout_s} s") from None
                time.sleep(0.02)

    def disconnect(self) -> None:
        if self._sdk is not None:
            try:
                self._sdk.close()
            except Exception:  # noqa: BLE001 - closing anyway
                pass
        self._sdk = None
        self._enabled = False

    def _require(self) -> _Sdk:
        if self._sdk is None:
            raise RuntimeError("Not connected; call connect() first.")
        return self._sdk

    # ------------------------------------------------------------ reading

    def _joint_pos(self) -> np.ndarray:
        head, antennas = self._require().read()
        return SIGN * np.asarray(list(head) + list(antennas), dtype=float)

    def get_observation(self) -> Observation:
        obs = Observation(joint_pos=self._joint_pos())
        obs.stamps["body"] = self._stamps.tick()
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if self._sdk is None:
            return status
        daemon = self._sdk.status()
        if daemon is None:
            return status
        backend = getattr(daemon, "backend_status", None)
        status.extra["daemon_state"] = str(getattr(daemon.state, "value", daemon.state))
        if backend is not None:
            mode = backend.motor_control_mode
            status.extra["motor_control_mode"] = str(getattr(mode, "value", mode))
            if getattr(backend, "error", None):
                status.extra["backend_error"] = str(backend.error)
        if getattr(daemon, "error", None):
            status.extra["daemon_error"] = str(daemon.error)
        return status

    # ------------------------------------------------------------ commands

    def reset(self, seed: Optional[int] = None) -> None:
        """Nothing to do: the robot stays where it is."""

    def _send(self, q: np.ndarray) -> None:
        sdk = self._require()
        if not self._enabled:
            sdk.enable()  # pins every target to the present pose first
            self._enabled = True
        raw = SIGN * np.asarray(q, dtype=float)
        sdk.command(raw[:7].tolist(), raw[7:].tolist())

    def _estop(self) -> None:
        """Hold the measured joint positions. Motors this driver has not enabled stay
        as they are: enabling them would move a robot that was not moving."""
        if self._sdk is None or not self._enabled:
            return
        self._send(self._joint_pos())

    def _send_action(self, action: Action) -> None:
        if action.mode != ControlMode.POSITION:
            raise ValueError(f"ReachyMiniRobot does not support mode {action.mode!r}")
        if action.joint_target is None:
            return
        self._send(np.asarray(action.joint_target, dtype=float))
