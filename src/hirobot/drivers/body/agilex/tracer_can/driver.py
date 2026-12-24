"""AgileX Tracer differential-drive mobile base over SocketCAN (``agilex_tracer_can``).

Implements AgileX CAN Protocol V2 (500 kbit/s on ``can0`` by default) directly
over ``python-can``, matching ``ugv_sdk`` (``TracerBaseV2``):

- **RX feedback** (passive background reader thread; ``connect()`` sends no CAN
  frames):
  - ``0x211`` (SystemState): vehicle state, control mode, battery voltage
    (0.1 V), error code.
  - ``0x221`` (MotionState): linear velocity (0.001 m/s) and angular velocity
    (0.001 rad/s), integrated in-driver into planar ``odom`` pose.
  - ``0x251`` / ``0x252`` (ActuatorHSState): right/left drive motor RPM
    (motor 0 = right, motor 1 = left), current (0.1 A), and encoder pulse count.
  - ``0x261`` / ``0x262`` (ActuatorLSState): driver voltage (0.1 V), driver
    and motor temperatures (deg C), driver fault flags (motor 0 = right,
    motor 1 = left).
  - ``0x311`` (Odometry): left/right cumulative wheel travel (mm).
- **TX commands** (sent only on ``send_action()``, ``estop()``, or watchdog
  timeout):
  - ``0x421`` (ControlModeConfig): ``[0x01, 0, ...]`` once before the first
    motion command to enable CAN command control.
  - ``0x111`` (MotionCommand): big-endian ``int16(vx * 1000)``,
    ``int16(wz * 1000)``, ``0``, ``0``.

Tracer is differential-drive: ``Action.base_velocity`` is ``[vx, 0, wz]`` in
the base frame (m/s and rad/s); non-zero lateral velocity ``vy`` is rejected.
A :class:`~hirobot.control.watchdog.CommandWatchdog` automatically sends a
zero-velocity stop frame if commands stop arriving within ``command_timeout_s``.
"""

from __future__ import annotations

import math
import struct
import threading
import time
from typing import Any, Optional, Tuple

import numpy as np

from hirobot.control.watchdog import CommandWatchdog
from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import StampCounter
from hirobot.core.types import Action, BatteryState, ControlMode, Observation, RobotStatus
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import require_sdk

WHO = "TracerRobot"

# AgileX CAN Protocol V2 arbitration IDs
CAN_ID_MOTION_CMD = 0x111
CAN_ID_SYSTEM_STATE = 0x211
CAN_ID_MOTION_STATE = 0x221
CAN_ID_ACTUATOR1_HS = 0x251
CAN_ID_ACTUATOR2_HS = 0x252
CAN_ID_ACTUATOR1_LS = 0x261
CAN_ID_ACTUATOR2_LS = 0x262
CAN_ID_ODOMETRY = 0x311
CAN_ID_BMS_BASIC = 0x361
CAN_ID_CTRL_MODE_CFG = 0x421

CTRL_MODE_STANDBY = 0x00
CTRL_MODE_CAN = 0x01

DEFAULT_MAX_LINEAR_VEL = 1.5   # m/s (Tracer specification)
DEFAULT_MAX_ANGULAR_VEL = 1.0  # rad/s


def encode_ctrl_mode(mode: int = CTRL_MODE_CAN) -> bytes:
    """Encode CAN frame ``0x421`` (ControlModeConfig)."""
    return bytes([int(mode) & 0xFF, 0, 0, 0, 0, 0, 0, 0])


def encode_motion_command(linear_mps: float, angular_rps: float) -> bytes:
    """Encode CAN frame ``0x111`` (MotionCommand, big-endian 0.001 SI units)."""
    lin = int(round(float(linear_mps) * 1000.0))
    ang = int(round(float(angular_rps) * 1000.0))
    lin = max(-32768, min(32767, lin))
    ang = max(-32768, min(32767, ang))
    return struct.pack(">hhhh", lin, ang, 0, 0)


@register_body("agilex_tracer_can")
class TracerRobot(Robot):
    """AgileX Tracer mobile base (no joints, ``floating_base: true``) over SocketCAN.

    Args:
        embodiment: A base-only embodiment with ``joints: []`` and
            ``floating_base: true`` (``body/agilex/tracer.yaml``).
        can: SocketCAN interface name (default ``"can0"``).
        interface: ``python-can`` backend interface (default ``"socketcan"``).
        bitrate: CAN bus bitrate in bit/s (default ``500000``).
        max_linear_vel: Maximum allowed ``|vx|`` (m/s).
        max_angular_vel: Maximum allowed ``|wz|`` (rad/s).
        command_timeout_s: Seconds without a ``BASE_VELOCITY`` command before
            the watchdog sends a zero-velocity stop frame (``None`` disables).
        feedback_timeout_s: Seconds ``connect()`` waits for the first state
            frame (``0x211`` or ``0x221``) before raising ``ConnectionError``.
        read_only: If ``True``, ``connect()`` reads feedback normally and any
            command raises ``RuntimeError``.
        network_interface: Ignored (filled in by ``make_robot`` for hardware).
    """

    action_modes: Tuple[ControlMode, ...] = (ControlMode.BASE_VELOCITY,)

    def __init__(
        self,
        embodiment: Embodiment,
        can: str = "can0",
        interface: str = "socketcan",
        bitrate: int = 500000,
        max_linear_vel: float = DEFAULT_MAX_LINEAR_VEL,
        max_angular_vel: float = DEFAULT_MAX_ANGULAR_VEL,
        command_timeout_s: Optional[float] = 0.3,
        feedback_timeout_s: float = 2.0,
        read_only: bool = False,
        network_interface: Optional[str] = None,
    ) -> None:
        if embodiment.num_dofs != 0 or not embodiment.floating_base:
            raise ValueError(
                f"{WHO} expects a floating mobile base with 0 joints "
                f"(body/agilex/tracer.yaml), got num_dofs={embodiment.num_dofs}, "
                f"floating_base={embodiment.floating_base}"
            )
        if int(bitrate) <= 0:
            raise ValueError(f"bitrate must be positive, got {bitrate}")
        if float(max_linear_vel) <= 0.0:
            raise ValueError(f"max_linear_vel must be positive, got {max_linear_vel}")
        if float(max_angular_vel) <= 0.0:
            raise ValueError(f"max_angular_vel must be positive, got {max_angular_vel}")
        if float(feedback_timeout_s) <= 0.0:
            raise ValueError(f"feedback_timeout_s must be positive, got {feedback_timeout_s}")

        self._embodiment = embodiment
        self.can = str(can)
        self._interface = str(interface)
        self._bitrate = int(bitrate)
        self._max_linear_vel = float(max_linear_vel)
        self._max_angular_vel = float(max_angular_vel)
        self._feedback_timeout_s = float(feedback_timeout_s)
        self._read_only = bool(read_only)

        self._can_mod: Any = None
        self._bus: Any = None
        self._connected = False
        self._cmd_mode_enabled = False
        self._stop_event = threading.Event()
        self._rx_thread: Optional[threading.Thread] = None
        self._state_lock = threading.Lock()
        self._stamps = StampCounter()

        # Latest decoded CAN feedback
        self._has_feedback = False
        self._vehicle_state: Optional[int] = None
        self._control_mode: Optional[int] = None
        self._battery_v: Optional[float] = None
        self._battery_soc: Optional[float] = None
        self._battery_soh: Optional[float] = None
        self._battery_current_a: Optional[float] = None
        self._battery_temp_c: Optional[float] = None
        self._error_code: int = 0
        self._vx: float = 0.0
        self._wz: float = 0.0
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._odom_yaw: float = 0.0
        self._last_motion_t: Optional[float] = None
        self._wheel_rpm: dict[int, int] = {}
        self._wheel_current_a: dict[int, float] = {}
        self._driver_temp: dict[int, float] = {}
        self._motor_temp: dict[int, float] = {}
        self._wheel_odom_mm: Optional[Tuple[int, int]] = None

        self.command_timeout_s = command_timeout_s
        self._watchdog = CommandWatchdog(
            WHO,
            command_timeout_s,
            self._watchdog_stop,
            thread=True,
            lock=self._estop_signal.lock,
        )

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ lifecycle

    def connect(self) -> None:
        if self._connected:
            return
        require_sdk(__package__, WHO)
        try:
            import can as can_mod
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError(
                f"{WHO} needs python-can; install it with \"pip install 'python-can>=3.3.4'\"."
            ) from exc

        bus = can_mod.Bus(
            channel=self.can,
            interface=self._interface,
            bitrate=self._bitrate,
        )
        self._can_mod = can_mod
        self._bus = bus
        self._connected = True
        self._cmd_mode_enabled = False
        self._has_feedback = False
        self._last_motion_t = None
        self._stop_event.clear()

        self._rx_thread = threading.Thread(
            target=self._rx_loop, name=f"tracer-can-{self.can}", daemon=True
        )
        self._rx_thread.start()

        deadline = time.monotonic() + self._feedback_timeout_s
        while time.monotonic() < deadline:
            with self._state_lock:
                if self._has_feedback:
                    return
            time.sleep(0.01)

        self.disconnect()
        raise ConnectionError(
            f"no AgileX Tracer CAN feedback (0x211/0x221) on {self.can} within "
            f"{self._feedback_timeout_s} s; is the base powered on and {self.can} up at "
            f"{self._bitrate} bit/s?"
        )

    def disconnect(self) -> None:
        self._watchdog.close()
        if self._connected and self._bus is not None and not self._read_only and self._cmd_mode_enabled:
            try:
                self._send_zero_velocity()
            except Exception:  # noqa: BLE001 - closing anyway
                pass
        self._stop_event.set()
        thread, self._rx_thread = self._rx_thread, None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        bus, self._bus = self._bus, None
        if bus is not None:
            try:
                bus.shutdown()
            except Exception:  # noqa: BLE001 - closing anyway
                pass
        self._connected = False
        self._cmd_mode_enabled = False

    def _require(self) -> Any:
        if not self._connected or self._bus is None:
            raise RuntimeError("Not connected; call connect() first.")
        return self._bus

    # ------------------------------------------------------------ RX decode

    def _rx_loop(self) -> None:
        while not self._stop_event.is_set():
            bus = self._bus
            if bus is None:
                break
            try:
                msg = bus.recv(timeout=0.05)
            except Exception:  # noqa: BLE001 - shutdown or transient bus error
                if self._stop_event.is_set():
                    break
                time.sleep(0.01)
                continue
            if msg is None:
                continue
            self._handle_frame(int(msg.arbitration_id), bytes(msg.data))

    def _handle_frame(self, arb_id: int, data: bytes) -> None:
        if len(data) < 8:
            return
        now = time.monotonic()
        with self._state_lock:
            if arb_id == CAN_ID_SYSTEM_STATE:
                self._vehicle_state = data[0]
                self._control_mode = data[1]
                raw_v, err = struct.unpack(">hH", data[2:6])
                # Tracer V2 reports battery voltage in 0.1 V (e.g. 257 -> 25.7 V) on
                # Tracer 1.x and in 0.01 V (e.g. 2570 -> 25.70 V) on Tracer 2.0.
                self._battery_v = float(raw_v) * (0.01 if abs(raw_v) > 600 else 0.1)
                self._error_code = int(err)
                self._has_feedback = True
            elif arb_id == CAN_ID_MOTION_STATE:
                lin_raw, ang_raw = struct.unpack(">hh", data[0:4])
                vx = float(lin_raw) / 1000.0
                wz = float(ang_raw) / 1000.0
                if self._last_motion_t is not None:
                    dt = max(0.0, min(now - self._last_motion_t, 0.5))
                    self._odom_x += vx * math.cos(self._odom_yaw) * dt
                    self._odom_y += vx * math.sin(self._odom_yaw) * dt
                    self._odom_yaw += wz * dt
                self._last_motion_t = now
                self._vx = vx
                self._wz = wz
                self._has_feedback = True
            elif arb_id in (CAN_ID_ACTUATOR1_HS, CAN_ID_ACTUATOR2_HS):
                idx = arb_id - CAN_ID_ACTUATOR1_HS
                rpm, cur_raw, _pulse = struct.unpack(">hHi", data)
                self._wheel_rpm[idx] = int(rpm)
                self._wheel_current_a[idx] = float(cur_raw) * 0.1
            elif arb_id in (CAN_ID_ACTUATOR1_LS, CAN_ID_ACTUATOR2_LS):
                idx = arb_id - CAN_ID_ACTUATOR1_LS
                _vol_raw, drv_temp, mot_temp = struct.unpack(">Hhb", data[0:5])
                self._driver_temp[idx] = float(drv_temp)
                self._motor_temp[idx] = float(mot_temp)
            elif arb_id == CAN_ID_ODOMETRY:
                left_mm, right_mm = struct.unpack(">ii", data)
                self._wheel_odom_mm = (int(left_mm), int(right_mm))
            elif arb_id == CAN_ID_BMS_BASIC:
                soc, soh, raw_v, raw_i, raw_t = struct.unpack(">BBhhh", data)
                self._battery_soc = float(soc)
                self._battery_soh = float(soh)
                self._battery_v = float(raw_v) * (0.01 if abs(raw_v) > 600 else 0.1)
                self._battery_current_a = float(raw_i) * 0.1
                self._battery_temp_c = float(raw_t) * 0.1

    # ------------------------------------------------------------ reading

    def get_observation(self) -> Observation:
        self._require()
        stamp = self._stamps.tick()
        with self._state_lock:
            x, y, yaw = self._odom_x, self._odom_y, self._odom_yaw
            vx, wz = self._vx, self._wz
        half = 0.5 * yaw
        obs = Observation(
            joint_pos=np.zeros(0, dtype=float),
            joint_vel=np.zeros(0, dtype=float),
            base_position=np.array([x, y, 0.0], dtype=float),
            base_orientation=np.array([0.0, 0.0, math.sin(half), math.cos(half)], dtype=float),
            base_linear_velocity=np.array([vx, 0.0, 0.0], dtype=float),
            base_angular_velocity=np.array([0.0, 0.0, wz], dtype=float),
            base_frame="odom",
        )
        obs.stamps["body"] = stamp
        obs.stamps["odom"] = stamp
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if not self._connected:
            return status
        with self._state_lock:
            if self._battery_v is not None or self._battery_soc is not None:
                status.battery = BatteryState(
                    soc=self._battery_soc,
                    voltage=self._battery_v,
                    current=self._battery_current_a,
                    temperature=self._battery_temp_c,
                    health=self._battery_soh,
                )
            if self._driver_temp:
                # On AgileX Tracer V2, 0x251/0x261 (index 0) is right wheel and
                # 0x252/0x262 (index 1) is left wheel (matching tracer_msgs).
                names = {0: "right_wheel_driver", 1: "left_wheel_driver"}
                status.board_temperature = {
                    names.get(k, f"wheel{k}_driver"): v for k, v in self._driver_temp.items()
                }
            if self._vehicle_state is not None:
                status.extra["vehicle_state"] = self._vehicle_state
            if self._control_mode is not None:
                status.extra["control_mode"] = self._control_mode
            if self._error_code:
                status.extra["error_code"] = self._error_code
            if 0 in self._wheel_rpm:
                status.extra["right_rpm"] = self._wheel_rpm[0]
            if 1 in self._wheel_rpm:
                status.extra["left_rpm"] = self._wheel_rpm[1]
            if self._wheel_odom_mm is not None:
                status.extra["left_odom_mm"] = self._wheel_odom_mm[0]
                status.extra["right_odom_mm"] = self._wheel_odom_mm[1]
        return status

    # ------------------------------------------------------------ commands

    def _send_can(self, arb_id: int, data: bytes) -> None:
        bus = self._require()
        msg = self._can_mod.Message(arbitration_id=arb_id, data=data, is_extended_id=False)
        bus.send(msg)

    def _send_zero_velocity(self) -> None:
        if not self._connected or self._bus is None or self._read_only:
            return
        self._send_can(CAN_ID_MOTION_CMD, encode_motion_command(0.0, 0.0))

    def _watchdog_stop(self, mode: ControlMode) -> None:
        self._send_zero_velocity()

    def hold(self) -> None:
        """Stop the base in place (zero linear and angular velocity)."""
        if self._read_only:
            return
        self.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3)))

    def reset(self, seed: Optional[int] = None) -> None:
        """Send a zero-velocity frame (if writable) and clear any e-stop fault."""
        self._watchdog.disarm()
        if self._connected and not self._read_only and self._cmd_mode_enabled:
            self._send_zero_velocity()

    def _estop(self) -> None:
        """Stop the base immediately by commanding zero linear and angular velocity."""
        self._watchdog.disarm()
        self._send_zero_velocity()

    def _send_action(self, action: Action) -> None:
        self._require()
        if self._read_only:
            raise RuntimeError(f"{WHO}: opened read_only; refusing command")
        if action.mode != ControlMode.BASE_VELOCITY:
            raise ValueError(f"{WHO} does not support mode {action.mode!r}")
        if action.base_velocity is None:
            raise ValueError(f"{WHO}: BASE_VELOCITY action needs base_velocity = [vx, 0, wz]")
        vel = np.asarray(action.base_velocity, dtype=float)
        if vel.shape != (3,) or not np.all(np.isfinite(vel)):
            raise ValueError(f"{WHO}: base_velocity must be finite [vx, vy, wz], got {vel!r}")
        vx, vy, wz = float(vel[0]), float(vel[1]), float(vel[2])
        if abs(vy) > 1e-6:
            raise ValueError(
                f"{WHO}: Tracer is differential-drive and cannot move sideways (vy={vy})"
            )
        if abs(vx) > self._max_linear_vel:
            raise ValueError(
                f"{WHO}: |vx|={abs(vx):.3f} exceeds max_linear_vel={self._max_linear_vel}"
            )
        if abs(wz) > self._max_angular_vel:
            raise ValueError(
                f"{WHO}: |wz|={abs(wz):.3f} exceeds max_angular_vel={self._max_angular_vel}"
            )

        if not self._cmd_mode_enabled:
            self._send_can(CAN_ID_CTRL_MODE_CFG, encode_ctrl_mode(CTRL_MODE_CAN))
            self._cmd_mode_enabled = True
        self._send_can(CAN_ID_MOTION_CMD, encode_motion_command(vx, wz))
        self._watchdog.feed(action.mode)
