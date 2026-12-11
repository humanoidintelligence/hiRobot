"""Pollen Robotics microduck over its Dynamixel bus (registered as ``pollen_dynamixel``).

The microduck is a 15-joint biped built from Dynamixel XL330 servos, with an
``imu_to_dxl`` IMU board on the same serial bus (Protocol 2.0, 1 Mbit/s,
``/dev/ttyS2`` on the Radxa Zero 3W). This driver talks to the bus directly with
Robotis' `dynamixel_sdk <https://pypi.org/project/dynamixel-sdk/>`_, in place of
the robot's own daemon ``robotd`` (pollen-robotics/microduck). ``robotd`` holds the
port while it runs, so stop it first (``sudo systemctl stop robotd``).

Servo IDs, home pose, units and register values follow ``duck-control`` in
pollen-robotics/microduck (commit f18bcba):

- IDs in embodiment order: left leg 20-24, neck / head / mouth 30-34, right leg 10-14.
- Positions: ``rad = (tick - 2048) * 2*pi / 4096``. The knees carry a firmware
  ``homing_offset`` of -512 ticks, set when the servos were flashed, so no
  joint needs an offset here.
- One sync read per observation of 12 bytes at address 124 from all 16
  devices: a servo answers ``present_pwm``, ``present_current``,
  ``present_velocity``, ``present_position``; the IMU board (ID 200) answers its
  gyro and fused quaternion at the same address.

``connect()`` opens the port, pings every device and reads them; it enables no
torque and sends no goal, so reading never moves the robot. The first
:meth:`send_action` writes ``position_p_gain`` (and I and D gains of 0, as
``robotd`` does), sets each servo's goal to its measured position and enables
torque, so the robot does not jump. ``estop()`` writes the measured positions as
the goal (the robot holds where it is) and does not enable torque. A duck holding
a pose without a policy does not stay balanced: it will sit down or fall.

The IMU (an LSM6DSV16X) fuses its own orientation (game rotation vector, no
magnetometer, so yaw drifts). ``imu_mount`` is the board's sensor-to-trunk rotation:
the default is the ``zero3`` robot's; a ``beta`` robot's board lies flat
(``[1, 0, 0, 0]``).
"""

from __future__ import annotations

import math
import struct
import time
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import StampCounter
from hirobot.core.types import Action, ControlMode, Observation, RobotStatus
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import require_sdk

PROTOCOL = 2.0
BAUD = 1_000_000

# XL330 control table (Protocol 2.0): address (length in bytes).
ADDR_OPERATING_MODE = 11      # 1
ADDR_TORQUE_ENABLE = 64       # 1
ADDR_HARDWARE_ERROR = 70      # 1
ADDR_POSITION_D_GAIN = 80     # 2
ADDR_POSITION_I_GAIN = 82     # 2
ADDR_POSITION_P_GAIN = 84     # 2
ADDR_GOAL_POSITION = 116      # 4
ADDR_PRESENT_VOLTAGE = 144    # 2, 0.1 V
ADDR_PRESENT_TEMPERATURE = 146  # 1, degC
# The per-tick block: present_pwm(2) current(2) velocity(4) position(4) on a servo;
# gyro x/y/z (3 x i16) and quaternion x/y/z (3 x half float) on the IMU board.
READ_ADDR = 124
READ_LEN = 12
OFF_CURRENT, OFF_VELOCITY, OFF_POSITION = 2, 4, 8
LEN_GOAL_POSITION = 4

MODE_POSITION = 3
TORQUE_ON = 1
TORQUE_OFF = 0

TICKS_PER_REV = 4096
CENTER_TICK = 2048
VEL_RAD_PER_S = 0.229 * 2.0 * math.pi / 60.0      # 0.229 rev/min per count
GYRO_RAD_PER_LSB = 0.0175 * math.pi / 180.0       # +-500 dps, 17.5 mdps/LSB

#: Dynamixel IDs in embodiment order (duck-ipc-proto JOINT_IDS).
SERVO_IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
IMU_ID = 200
#: The zero3 robot's IMU mount, [w, x, y, z]: +90 deg about y (duck-control SflpDecoder).
ZERO3_IMU_MOUNT = (math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)


def rad_to_tick(rad: float) -> int:
    return int(round(float(rad) * TICKS_PER_REV / (2.0 * math.pi))) + CENTER_TICK


def tick_to_rad(tick: int) -> float:
    return (int(tick) - CENTER_TICK) * (2.0 * math.pi) / TICKS_PER_REV


def _qmul(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """Hamilton product, scalar first."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def _rotate(q: Sequence[float], v: Sequence[float]) -> np.ndarray:
    """Rotate vector ``v`` by unit quaternion ``q`` (scalar first)."""
    qv = _qmul(_qmul(q, [0.0, *v]), [q[0], -q[1], -q[2], -q[3]])
    return qv[1:]


def decode_imu(raw: bytes, mount: Sequence[float]):
    """The IMU board's 12-byte block -> (gyro in the trunk frame, trunk quaternion [w, x, y, z]).

    The quaternion is ``None`` when the board has not produced one yet (all-zero
    bytes, right after power-up) or the bytes are not a unit quaternion.
    """
    gx, gy, gz = struct.unpack_from("<3h", raw, 0)
    gyro = _rotate(mount, [gx * GYRO_RAD_PER_LSB, gy * GYRO_RAD_PER_LSB, gz * GYRO_RAD_PER_LSB])
    if raw[6:12] == b"\x00" * 6:
        return gyro, None
    x, y, z = struct.unpack_from("<3e", raw, 6)
    norm_sq = x * x + y * y + z * z
    if not all(math.isfinite(c) for c in (x, y, z)) or norm_sq > 1.02:
        return gyro, None
    w = math.sqrt(max(0.0, 1.0 - norm_sq))
    q = _qmul([w, x, y, z], [mount[0], -mount[1], -mount[2], -mount[3]])
    n = float(np.linalg.norm(q))
    return gyro, (q / n if n > 0.5 else None)


@register_body("pollen_dynamixel")
class MicroduckRobot(Robot):
    """A Pollen Robotics microduck over ``dynamixel_sdk``, without ``robotd``.

    Args:
        embodiment: The 15-joint microduck embodiment (``body/pollen/microduck``),
            joints in servo order.
        port: Serial device of the servo bus (``/dev/ttyS2`` on the Radxa Zero 3W).
        servo_ids: Dynamixel ID of each joint, in embodiment order.
        position_p_gain: Servo ``position_p_gain`` register written when torque
            comes on. 200 is what ``robotd`` walks with and what the simulation
            model's kp (0.55 N·m/rad) was fitted to.
        imu: Read the ``imu_to_dxl`` board (ID ``imu_id``) in the same sync read
            and report ``base_orientation`` / ``base_angular_velocity``.
        imu_id: Dynamixel ID of the IMU board.
        imu_mount: The board's sensor-to-trunk rotation ``[w, x, y, z]``; the
            default is the zero3 robot's, ``[1, 0, 0, 0]`` is the beta's.
        fast_sync_read: Use fast sync read (instruction 0x8A, one status packet
            for all devices). Needs XL330 firmware v46+ and an IMU board that
            implements it.
        feedback_timeout_s: How long ``connect()`` waits for every device to
            answer a ping before it raises.
        network_interface: Ignored (filled in by ``make_robot`` for hardware).
    """

    action_modes = (ControlMode.POSITION,)

    def __init__(
        self,
        embodiment: Embodiment,
        port: str = "/dev/ttyS2",
        servo_ids: Sequence[int] = SERVO_IDS,
        position_p_gain: int = 200,
        imu: bool = True,
        imu_id: int = IMU_ID,
        imu_mount: Sequence[float] = ZERO3_IMU_MOUNT,
        fast_sync_read: bool = False,
        feedback_timeout_s: float = 2.0,
        network_interface: Optional[str] = None,
    ) -> None:
        self._embodiment = embodiment
        self._ids = [int(i) for i in servo_ids]
        if embodiment.num_dofs != len(self._ids):
            raise ValueError(f"MicroduckRobot drives {len(self._ids)} joints; the embodiment has "
                             f"{embodiment.num_dofs}")
        if len(set(self._ids)) != len(self._ids):
            raise ValueError(f"servo_ids has duplicates: {self._ids}")
        if not 0 <= int(position_p_gain) <= 16383:
            raise ValueError(f"position_p_gain must be in 0..16383, got {position_p_gain}")
        mount = np.asarray(imu_mount, dtype=float)
        if mount.shape != (4,) or abs(np.linalg.norm(mount) - 1.0) > 1e-3:
            raise ValueError(f"imu_mount must be a unit quaternion [w, x, y, z], got {imu_mount!r}")
        self.port = str(port)
        self._kp = int(position_p_gain)
        self._imu_id = int(imu_id) if imu else None
        self._mount = mount
        self._fast = bool(fast_sync_read)
        self._feedback_timeout_s = float(feedback_timeout_s)
        self._sdk: Any = None
        self._port_handler: Any = None
        self._packet_handler: Any = None
        self._reader: Any = None
        self._writer: Any = None
        self._quat: Optional[np.ndarray] = None   # last good trunk quaternion [w, x, y, z]
        self._torque_on = False
        self._connected = False
        self._stamps = StampCounter()

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ lifecycle

    def _devices(self) -> List[int]:
        return self._ids + ([self._imu_id] if self._imu_id is not None else [])

    def connect(self) -> None:
        require_sdk(__package__, "MicroduckRobot")
        try:
            import dynamixel_sdk as dxl
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError("MicroduckRobot needs dynamixel_sdk; install it with "
                              "'pip install dynamixel_sdk'.") from exc
        self._sdk = dxl
        ph = dxl.PortHandler(self.port)
        if not ph.openPort():
            raise ConnectionError(f"could not open {self.port}; is robotd still running "
                                  "(sudo systemctl stop robotd)?")
        if not ph.setBaudRate(BAUD):
            ph.closePort()
            raise ConnectionError(f"could not set {BAUD} baud on {self.port}")
        self._port_handler = ph
        self._packet_handler = dxl.PacketHandler(PROTOCOL)
        self._reader = dxl.GroupSyncRead(ph, self._packet_handler, READ_ADDR, READ_LEN)
        for sid in self._devices():
            self._reader.addParam(sid)
        self._writer = dxl.GroupSyncWrite(ph, self._packet_handler, ADDR_GOAL_POSITION,
                                          LEN_GOAL_POSITION)
        self._connected = True
        deadline = time.monotonic() + self._feedback_timeout_s
        missing = self._ping_missing()
        while missing and time.monotonic() < deadline:
            time.sleep(0.05)
            missing = self._ping_missing()
        if missing:
            self.disconnect()
            raise ConnectionError(
                f"no answer from device(s) {missing} on {self.port} within "
                f"{self._feedback_timeout_s} s; is the robot powered and robotd stopped?")

    def disconnect(self) -> None:
        if self._port_handler is not None:
            try:
                self._port_handler.closePort()
            except Exception:  # noqa: BLE001 - closing anyway
                pass
        self._port_handler = None
        self._packet_handler = None
        self._reader = None
        self._writer = None
        self._quat = None
        self._torque_on = False
        self._connected = False

    def _require(self) -> Any:
        if not self._connected or self._packet_handler is None:
            raise RuntimeError("Not connected; call connect() first.")
        return self._packet_handler

    def _ping_missing(self) -> List[int]:
        pk, ph = self._require(), self._port_handler
        missing = []
        for sid in self._devices():
            _, res, _ = pk.ping(ph, sid)
            if res != self._sdk.COMM_SUCCESS:
                missing.append(sid)
        return missing

    # ------------------------------------------------------------ reading

    def _read_blocks(self) -> Dict[int, bytes]:
        """One sync read of the 12-byte block from every device."""
        self._require()
        reader, dxl = self._reader, self._sdk
        res = reader.fastSyncRead() if self._fast else reader.txRxPacket()
        if res != dxl.COMM_SUCCESS:
            raise ConnectionError(f"sync read failed on {self.port} (result {res})")
        return {sid: bytes(reader.getData(sid, READ_ADDR + i, 1) for i in range(READ_LEN))
                for sid in self._devices()}

    def _present_ticks(self, blocks: Dict[int, bytes]) -> Dict[int, int]:
        return {sid: struct.unpack_from("<i", blocks[sid], OFF_POSITION)[0] for sid in self._ids}

    def get_observation(self) -> Observation:
        blocks = self._read_blocks()
        stamp = self._stamps.tick()
        pos, vel = [], []
        for sid in self._ids:
            b = blocks[sid]
            vel.append(struct.unpack_from("<i", b, OFF_VELOCITY)[0] * VEL_RAD_PER_S)
            pos.append(tick_to_rad(struct.unpack_from("<i", b, OFF_POSITION)[0]))
        obs = Observation(joint_pos=np.array(pos), joint_vel=np.array(vel))
        if self._imu_id is not None:
            gyro, quat = decode_imu(blocks[self._imu_id], self._mount)
            if quat is not None:
                self._quat = quat
            obs.base_angular_velocity = gyro
            if self._quat is not None:
                w, x, y, z = self._quat
                obs.base_orientation = np.array([x, y, z, w])
            else:
                obs.extra["imu_ready"] = False   # no fused orientation from the board yet
        obs.stamps["body"] = stamp
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if not self._connected:
            return status
        pk, ph = self._require(), self._port_handler
        temps, volts, errors, enabled = [], [], {}, []
        for name, sid in zip(self._embodiment.joint_names, self._ids):
            temp, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_PRESENT_TEMPERATURE)
            temps.append(float(temp))
            volt, _, _ = pk.read2ByteTxRx(ph, sid, ADDR_PRESENT_VOLTAGE)
            volts.append(float(volt) / 10.0)
            hw, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_HARDWARE_ERROR)
            if hw:
                errors[name] = int(hw)
            torque, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_TORQUE_ENABLE)
            enabled.append(bool(torque))
        status.joint_temperature = np.array(temps, dtype=float)
        status.joint_faults = errors
        status.extra["enabled"] = enabled
        status.extra["voltage_v"] = min(volts)   # servo input voltage, lowest of the 15
        return status

    # ------------------------------------------------------------ commands

    def reset(self, seed: Optional[int] = None) -> None:
        """Nothing to move: the robot stays where it is (no home pose is commanded)."""

    def _enable(self) -> None:
        """Gains, then each servo's goal at its measured position, then torque on."""
        if self._torque_on:
            return
        pk, ph = self._require(), self._port_handler
        present = self._present_ticks(self._read_blocks())
        for sid in self._ids:
            pk.write1ByteTxRx(ph, sid, ADDR_OPERATING_MODE, MODE_POSITION)
            pk.write2ByteTxRx(ph, sid, ADDR_POSITION_P_GAIN, self._kp)
            pk.write2ByteTxRx(ph, sid, ADDR_POSITION_I_GAIN, 0)
            pk.write2ByteTxRx(ph, sid, ADDR_POSITION_D_GAIN, 0)
        self._write_goals(present)
        for sid in self._ids:
            pk.write1ByteTxRx(ph, sid, ADDR_TORQUE_ENABLE, TORQUE_ON)
        self._torque_on = True

    def _write_goals(self, ticks: Dict[int, int]) -> None:
        """One sync write of goal positions (ticks) to the given servos."""
        w, dxl = self._writer, self._sdk
        w.clearParam()
        for sid, tick in ticks.items():
            w.addParam(sid, list(struct.pack("<i", int(tick))))
        res = w.txPacket()
        if res != dxl.COMM_SUCCESS:
            raise ConnectionError(f"sync write of goal positions failed on {self.port} (result {res})")

    def _estop(self) -> None:
        """Hold the measured positions. Does not enable torque: a limp robot stays limp."""
        if not self._connected or not self._torque_on:
            return
        self._write_goals(self._present_ticks(self._read_blocks()))

    def _send_action(self, action: Action) -> None:
        if action.mode != ControlMode.POSITION:
            raise ValueError(f"MicroduckRobot does not support mode {action.mode!r}")
        if action.joint_target is None:
            return
        self._enable()
        q = np.asarray(action.joint_target, dtype=float)
        self._write_goals({sid: rad_to_tick(rad) for sid, rad in zip(self._ids, q)})
