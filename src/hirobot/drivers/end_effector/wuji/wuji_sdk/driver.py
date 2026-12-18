"""Wuji Hand (first generation, 20 joints) over ``wuji-sdk`` (registered as ``wuji_sdk``).

The hand is a USB device (CANopen over USB, VID 0483 PID 2000). Wuji's Python
SDK, `wuji-sdk <https://pypi.org/project/wuji-sdk/>`_ (``pip install
'hirobot[wuji]'``, MIT), finds it by its USB serial number or by its side:
``SdkManager.instance().connect(sn=...)`` or ``connect(handedness=Handedness.Right,
device_type=DeviceType.WujiHand)``. It replaces ``wujihandpy``, archived upstream.

Joints are finger-major, thumb first: ``finger1..5`` x ``joint1..4``, the order of
the SDK's 20-element lists and of Wuji's MJCF / URDF joint names
(``right_finger1_joint1`` ... ``right_finger5_joint4``), in radians.

* :meth:`connect` connects and reads the joint positions once
  (``read_joint_state()``); it neither enables the motors nor sends a target, so
  connecting never moves the hand. A read-only hand stops there.
* The first command (or :meth:`reset`) enables the motors, sets
  ``effort_limit_a`` on all of them, and opens the SDK's realtime controller
  (``realtime_controller(LowPass(cutoff_hz))``), which streams the latest target
  to the hand and keeps the actual positions and efforts cached. Commands write
  ``set_target_position`` (20 radians, clipped to the joints' ``position_limit``)
  and return at once.
* :meth:`get_state` reads that cache: ``q`` from ``get_actual_position``, ``tau``
  NaN (``get_actual_effort`` is motor current in A, not torque), ``dq`` 0 (the
  controller reports none); the currents are in ``extra["effort_a"]``. Before the
  controller is open, ``read_joint_state()`` is read instead.
* :meth:`damp` closes the controller and disables the motors; the fingers go
  limp. Safe when nothing was enabled.

The hand runs its own position loop: ``kp`` / ``kd`` (per command or
:meth:`set_gains`) are not sent. The SDK's low-pass filter on the targets is the
only smoothing; ``cutoff_hz`` sets how fast a step target is followed.
"""

from __future__ import annotations

import threading
from typing import Any, Optional, Sequence

import numpy as np

from hirobot.core.embodiment import Joint
from hirobot.core.stamps import Stamp, StampCounter
from hirobot.devices.end_effector import EndEffectorDriver, JointsState, register_end_effector
from hirobot.loading.sdk import require_sdk

NUM_JOINTS = 20
SIDES = ("left", "right")


def _sdk() -> Any:
    require_sdk(__package__, "WujiHand")
    import wuji_sdk

    return wuji_sdk


@register_end_effector("wuji_sdk")
class WujiHand(EndEffectorDriver):
    """One first-generation Wuji Hand (see the module docstring).

    Args:
        name: End-effector name.
        joints: The hand's 20 embodiment joints, finger1..5 x joint1..4.
        side: ``"left"`` or ``"right"``. Without ``serial`` the hand is found by
            this side (exactly one such hand must be plugged in); with it, the
            hand's own reported side must match.
        serial: USB serial number of the hand (``lsusb -v -d 0483:2000``,
            iSerial); needed when two hands of one side are plugged in.
        cutoff_hz: Cut-off of the SDK's low-pass filter on the targets (Hz).
        effort_limit_a: Motor current limit set on every joint (A) before the
            motors are enabled. ``None`` keeps the hand's own.
        connect_timeout_ms: Timeout of the SDK's connect (ms).
        stale_s: :meth:`get_state` raises if the newest reading is older.
        read_only: Never enable the motors or send a target.
        default_kp / default_kd: Accepted for config compatibility and ignored;
            the hand runs its own position loop.
    """

    def __init__(
        self,
        name: str,
        joints: Sequence[Joint],
        side: str,
        serial: Optional[str] = None,
        cutoff_hz: float = 5.0,
        effort_limit_a: Optional[float] = 1.5,
        connect_timeout_ms: int = 3000,
        stale_s: float = 0.5,
        read_only: bool = False,
        default_kp=None,
        default_kd=None,
    ) -> None:
        super().__init__(name, joints, read_only=read_only)
        if side not in SIDES:
            raise ValueError(f"{name}: side must be 'left' or 'right', got {side!r}")
        if self.num_joints != NUM_JOINTS:
            raise ValueError(f"{name}: a Wuji hand has {NUM_JOINTS} joints, "
                             f"got {self.num_joints}")
        if not cutoff_hz > 0:
            raise ValueError(f"{name}: cutoff_hz must be > 0, got {cutoff_hz!r}")
        self.side = side
        self.serial = serial
        self._cutoff_hz = float(cutoff_hz)
        self._effort_limit_a = None if effort_limit_a is None else float(effort_limit_a)
        self._connect_timeout_ms = int(connect_timeout_ms)
        self._stale_s = float(stale_s)
        self._lock = threading.Lock()
        self._stamps = StampCounter()
        self._sdk_mod: Any = None
        self._hand: Any = None
        self._controller: Any = None
        self._device_name = f"hirobot_{name}"

    # ------------------------------------------------------------ lifecycle

    def connect(self) -> None:
        sdk = self._sdk_mod = _sdk()
        manager = sdk.SdkManager.instance()
        options = sdk.ConnectOptions(timeout_ms=self._connect_timeout_ms)
        if self.serial:
            hand = manager.connect(sn=self.serial, device_name=self._device_name,
                                   options=options)
        else:
            side = sdk.Handedness.Right if self.side == "right" else sdk.Handedness.Left
            hand = manager.connect(handedness=side, device_type=sdk.DeviceType.WujiHand,
                                   device_name=self._device_name, options=options)
        if not isinstance(hand, sdk.WujiHand):
            manager.disconnect(self._device_name)
            raise RuntimeError(f"{self.name}: the device found is a {type(hand).__name__}, "
                               "not a first-generation WujiHand")
        reported = hand.handedness_name().lower()
        if reported in SIDES and reported != self.side:
            manager.disconnect(self._device_name)
            raise RuntimeError(f"{self.name}: configured as the {self.side} hand, but the "
                               f"hand reports {reported}")
        self._hand = hand
        self._read_once()

    def _read_once(self) -> JointsState:
        """One synchronous joint read (before the controller runs)."""
        msg = self._hand.read_joint_state()
        q = np.asarray(msg.position, dtype=float)
        if q.shape != (NUM_JOINTS,):
            raise RuntimeError(f"{self.name}: the hand reported {q.size} joint positions, "
                               f"expected {NUM_JOINTS}")
        return JointsState(q=q, dq=np.zeros(NUM_JOINTS), tau=np.full(NUM_JOINTS, np.nan),
                           stamp=self._stamps.tick())

    def get_state(self) -> JointsState:
        if self._hand is None:
            raise RuntimeError(f"{self.name}: not connected; call connect() first")
        with self._lock:
            ctrl = self._controller
            if ctrl is None:
                return self._read_once()
            q = np.asarray(ctrl.get_actual_position(), dtype=float)
            amps = np.asarray(ctrl.get_actual_effort(), dtype=float)
            stamp: Stamp = self._stamps.tick()
        if q.shape != (NUM_JOINTS,):
            raise RuntimeError(f"{self.name}: the controller reported {q.size} positions")
        return JointsState(q=q, dq=np.zeros(NUM_JOINTS), tau=np.full(NUM_JOINTS, np.nan),
                           stamp=stamp, extra={"effort_a": amps})

    # ------------------------------------------------------------- commands

    def _start(self) -> Any:
        """Enable the motors and open the realtime controller (once); return it."""
        if self.read_only:
            raise RuntimeError(f"{self.name} is read_only; it never commands the hand")
        if self._hand is None:
            raise RuntimeError(f"{self.name}: not connected; call connect() first")
        with self._lock:
            if self._controller is None:
                hold = self.clip(self._read_once().q)
                if self._effort_limit_a is not None:
                    self._hand.set_all_effort_limit(self._effort_limit_a)
                ctrl = self._hand.realtime_controller(
                    self._sdk_mod.LowPass(cutoff_hz=self._cutoff_hz))
                ctrl.__enter__()
                # The first target is the measured pose, so enabling does not move it.
                ctrl.set_target_position([float(v) for v in hold])
                self._hand.enable()
                self._controller = ctrl
            return self._controller

    def command(self, q: np.ndarray, kp: Optional[np.ndarray] = None,
                kd: Optional[np.ndarray] = None) -> None:
        if self.read_only:
            raise RuntimeError(f"{self.name} is read_only; it never commands the hand")
        q = np.asarray(q, dtype=float)
        if q.shape != (NUM_JOINTS,) or not np.all(np.isfinite(q)):
            raise ValueError(f"{self.name}: need {NUM_JOINTS} finite targets, got {q!r}")
        ctrl = self._start()
        ctrl.set_target_position([float(v) for v in self.clip(q)])

    def reset(self) -> None:
        """Enable the motors holding the measured pose (no jump)."""
        if self.read_only:
            raise RuntimeError(f"{self.name} is read_only; reset() would command the hand")
        self._start()

    def damp(self) -> None:
        """Close the controller and disable the motors (the fingers go limp)."""
        with self._lock:
            ctrl, self._controller = self._controller, None
        if ctrl is None:
            return
        try:
            ctrl.__exit__(None, None, None)
        finally:
            self._hand.disable()

    def disconnect(self) -> None:
        self.damp()
        hand, self._hand = self._hand, None
        if hand is not None:
            try:
                self._sdk_mod.SdkManager.instance().disconnect(self._device_name)
            except Exception:  # noqa: BLE001 - wuji_sdk.WujiException; already gone
                pass
