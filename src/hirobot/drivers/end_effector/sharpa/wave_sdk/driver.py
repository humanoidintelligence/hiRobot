"""Sharpa Wave 22-DoF hand over Sharpa's Wave SDK (the ``sharpa`` Python module).

The SDK is closed source and not on PyPI. The Sharpa Wave application's ``.deb`` installs
it to ``/opt/sharpa-wave-sdk/python`` (a compiled ``sharpa`` module); the driver adds that
folder to ``sys.path`` when ``sharpa`` is not importable (``sdk_path`` changes it). The
hand is on Ethernet and found by serial number.

The calls are the ones in Sharpa's published examples (``sharpa-vision-retargeting-sdk``,
``supplements/teleop_hand.py``, and the ``simtoolreal`` ``sharpa_node.py``): ``SharpaWaveManager.get_instance()``, ``get_all_devices()`` /
``get_all_device_sn()``, ``connect(sn)``, then on the hand ``set_control_mode(POSITION)``,
``set_speed_coeff``, ``set_current_coeff``, ``set_control_source(SDK)``, ``start()``,
``set_joint_position(rad, interpolate)`` and ``get_joint_position_degree()`` (degrees,
returned with an error object whose ``code`` is 0 on success). Every call that returns an
error is checked. Joint order is the SDK's 22-value vector: thumb CMC FE / CMC AA / MCP FE /
MCP AA / IP, then index, middle and ring MCP FE / MCP AA / PIP / DIP, then pinky CMC / MCP FE
/ MCP AA / PIP / DIP.

Not run on a hand. What the examples do not say, and the first hardware run has to settle:
whether ``start()`` moves the hand, what
``stop()`` leaves it doing, whether reading works without ``start()`` (``read_only``
relies on it), and the SDK's velocity or torque readings (none are used here).

The hand has no documented passive mode, so :meth:`SharpaWaveHand.damp` sends nothing: an
e-stop stops further commands and the hand keeps its last target.
"""

from __future__ import annotations

import os
import sys
import threading
import time
from typing import Any, List, Optional, Sequence

import numpy as np

from hirobot.core.embodiment import Joint
from hirobot.core.stamps import Stamp, StampCounter
from hirobot.devices.end_effector import EndEffectorDriver, JointsState, register_end_effector
from hirobot.loading.sdk import require_sdk

NUM_JOINTS = 22
DEFAULT_SDK_PATH = "/opt/sharpa-wave-sdk/python"

_lock = threading.Lock()
_connected = 0  # hands this process has open; the last one to leave disconnects the manager


def _add_sdk_path(path: Optional[str]) -> None:
    """Put the SDK's Python folder on ``sys.path`` unless ``sharpa`` is importable already."""
    if "sharpa" in sys.modules:
        return
    import importlib.util

    if importlib.util.find_spec("sharpa") is not None:
        return
    folder = os.path.expanduser(path or DEFAULT_SDK_PATH)
    if os.path.isdir(folder) and folder not in sys.path:
        sys.path.insert(0, folder)


def _check(error: Any, what: str) -> None:
    """Raise ``RuntimeError`` when an SDK call returned an error (``code != 0``)."""
    code = getattr(error, "code", 0)
    if code != 0:
        raise RuntimeError(f"Sharpa Wave: {what} failed: {getattr(error, 'message', error)} "
                           f"(code {code})")


@register_end_effector("sharpa_wave_sdk")
class SharpaWaveHand(EndEffectorDriver):
    """One Sharpa Wave hand (see the module docstring).

    Args:
        name: End-effector name.
        joints: The hand's 22 embodiment joints, in the SDK's order (radians).
        side: ``"left"`` or ``"right"``; picks the device when several hands are
            connected, and is checked against the device's own side.
        serial: Serial number of the hand; default: the one hand of this ``side``.
        sdk_path: Folder with the SDK's ``sharpa`` module (default
            ``/opt/sharpa-wave-sdk/python``).
        speed_coeff / current_coeff: The SDK's speed and current coefficients, set on
            connect. The defaults (0.3, 0.6) are the ones Sharpa's examples use.
        interpolate: Pass ``enable_interpolation_mode`` to ``set_joint_position``; the
            SDK then moves smoothly to each target.
        discovery_timeout_s: How long :meth:`connect` waits for the hand to show up.
        read_only: Only read: no control mode or source is set, the hand is not started
            and no command goes out.
        network_interface / default_kp / default_kd: Accepted for config compatibility
            and ignored (the hand runs its own position loop on its Ethernet link).
    """

    def __init__(
        self,
        name: str,
        joints: Sequence[Joint],
        side: str,
        serial: Optional[str] = None,
        sdk_path: Optional[str] = None,
        speed_coeff: float = 0.3,
        current_coeff: float = 0.6,
        interpolate: bool = True,
        discovery_timeout_s: float = 5.0,
        read_only: bool = False,
        network_interface: Optional[str] = None,
        default_kp=None,
        default_kd=None,
    ) -> None:
        super().__init__(name, joints, read_only=read_only)
        if side not in ("left", "right"):
            raise ValueError(f"{name}: side must be 'left' or 'right', got {side!r}")
        if self.num_joints != NUM_JOINTS:
            raise ValueError(f"{name}: Sharpa Wave has {NUM_JOINTS} joints, got {self.num_joints}")
        for label, v in (("speed_coeff", speed_coeff), ("current_coeff", current_coeff)):
            if not 0.0 < float(v) <= 1.0:
                raise ValueError(f"{name}: {label} must be in (0, 1], got {v!r}")
        self.side = side
        self.serial = serial
        self._sdk_path = sdk_path
        self._speed_coeff = float(speed_coeff)
        self._current_coeff = float(current_coeff)
        self._interpolate = bool(interpolate)
        self._discovery_timeout_s = float(discovery_timeout_s)
        self._hand: Any = None
        self._started = False
        self._stamps = StampCounter()

    # ------------------------------------------------------------ lifecycle

    def _find_serial(self, manager: Any, sdk: Any) -> str:
        """The serial of the hand of ``self.side``, waiting for discovery."""
        want = sdk.HandSide.LEFT if self.side == "left" else sdk.HandSide.RIGHT
        deadline = time.monotonic() + self._discovery_timeout_s
        while True:
            infos = [i for i in (manager.get_all_devices() or [])
                     if getattr(i, "device_type", None) == sdk.DeviceType.HAND]
            mine = [i.sn for i in infos if getattr(i, "hand_side", None) == want]
            if mine:
                return mine[0]
            if time.monotonic() >= deadline:
                seen = [(getattr(i, "sn", "?"), str(getattr(i, "hand_side", "?"))) for i in infos]
                raise TimeoutError(f"{self.name}: no {self.side} Sharpa Wave hand found within "
                                   f"{self._discovery_timeout_s:.0f} s (hands seen: {seen}); is "
                                   "it on the network (docs/setup/sharpa.md)?")
            time.sleep(0.1)

    def connect(self) -> None:
        global _connected
        _add_sdk_path(self._sdk_path)
        require_sdk(__package__, "SharpaWaveHand")
        import sharpa as sdk

        manager = sdk.SharpaWaveManager.get_instance()
        serial = self.serial or self._find_serial(manager, sdk)
        hand = manager.connect(serial)
        if hand is None:
            raise RuntimeError(f"{self.name}: SharpaWaveManager.connect({serial!r}) gave no hand")
        side = getattr(hand, "get_hand_side", lambda: None)()
        if side is not None and side != (sdk.HandSide.LEFT if self.side == "left"
                                         else sdk.HandSide.RIGHT):
            raise ValueError(f"{self.name}: device {serial} is not a {self.side} hand")
        with _lock:
            _connected += 1
        self._hand = hand
        self.serial = serial
        if not self.read_only:
            _check(hand.set_control_mode(sdk.ControlMode.POSITION), "set_control_mode")
            _check(hand.set_speed_coeff(self._speed_coeff), "set_speed_coeff")
            _check(hand.set_current_coeff(self._current_coeff), "set_current_coeff")
            _check(hand.set_control_source(sdk.ControlSource.SDK), "set_control_source")
            hand.start()
            self._started = True
        self.get_state()  # fails now when the hand does not answer

    def _read_rad(self) -> np.ndarray:
        if self._hand is None:
            raise RuntimeError(f"{self.name}: not connected; call connect() first")
        error, degrees = self._hand.get_joint_position_degree()
        _check(error, "get_joint_position_degree")
        q = np.deg2rad(np.asarray(list(degrees), dtype=float))
        if q.shape != (NUM_JOINTS,):
            raise RuntimeError(f"{self.name}: the hand reported {q.size} joints, need {NUM_JOINTS}")
        return q

    def get_state(self) -> JointsState:
        q = self._read_rad()
        stamp: Stamp = self._stamps.tick()
        return JointsState(q=q, dq=np.zeros(NUM_JOINTS), tau=np.full(NUM_JOINTS, np.nan),
                           stamp=stamp)

    # ------------------------------------------------------------- commands

    def command(self, q: np.ndarray, kp: Optional[np.ndarray] = None,
                kd: Optional[np.ndarray] = None) -> None:
        if self.read_only or not self._started:
            raise RuntimeError(f"{self.name}: not commanding (read_only or not connected)")
        q = np.asarray(q, dtype=float)
        if q.shape != (NUM_JOINTS,) or not np.all(np.isfinite(q)):
            raise ValueError(f"{self.name}: need {NUM_JOINTS} finite targets, got {q!r}")
        targets: List[float] = [float(v) for v in self.clip(q)]
        _check(self._hand.set_joint_position(targets, self._interpolate), "set_joint_position")

    def reset(self) -> None:
        """Command the measured pose, so the hand holds where it is."""
        if self.read_only:
            raise RuntimeError(f"{self.name} is read_only; reset() would command the hand")
        self.command(self.get_state().q)

    def damp(self) -> None:
        """No-op: the hand has no documented passive mode and keeps its last target."""

    def disconnect(self) -> None:
        """Stop the hand's running mode and release it (the way Sharpa's examples end)."""
        global _connected
        hand, self._hand = self._hand, None
        if hand is None:
            return
        try:
            if self._started:
                hand.stop()
        finally:
            self._started = False
            with _lock:
                _connected -= 1
                last = _connected <= 0
            if last:
                import sharpa as sdk

                sdk.SharpaWaveManager.get_instance().disconnect_all()
