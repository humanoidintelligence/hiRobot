"""SO-101 / SO-100 arms over their Feetech STS3215 servos (registered as ``feetech_sts``).

The Robot Studio SO-101 (and its predecessor SO-100) is a 5-joint arm with a
one-servo gripper, six Feetech STS3215 servos on one serial bus behind a USB
adapter (``/dev/ttyACM0``). This driver talks to them with Feetech's
`feetech-servo-sdk <https://pypi.org/project/feetech-servo-sdk/>`_ (module
``scservo_sdk``, the SDK lerobot uses), protocol 0 at 1 Mbit/s. Servo IDs follow
lerobot's ``so_follower``: shoulder_pan 1, shoulder_lift 2, elbow_flex 3,
wrist_flex 4, wrist_roll 5, gripper 6.

**Calibration lives in the servos.** hiRobot keeps no calibration file. lerobot's
``lerobot-calibrate`` writes each servo's ``Homing_Offset`` so that the pose the
arm was held in (the middle of its travel) reads tick 2047, and writes the
measured travel into ``Min_Position_Limit`` / ``Max_Position_Limit`` (EEPROM).
lerobot reads a joint as 0 at the middle of that range, ``(min + max) / 2``, in
both its normalised (-100..100) and its degree units; the SO-101 MJCF
(``so101_new_calib``) puts each joint's zero at the middle of its range too. So
the driver converts with no per-robot file::

    rad = sign * (tick - (min + max) / 2) * 2*pi / 4096 + zero_offset

and ``rad = 0`` is lerobot's 0. ``joint_signs`` and ``zero_offsets`` come from the
body config (the SO-100 MJCF has its zero elsewhere, so it has offsets).
``connect()`` reads the EEPROM limits and offsets and refuses an arm that was
never calibrated (every servo at the factory 0..4095 range with homing offset 0).
It never writes EEPROM. With ``lerobot_calibration`` set to a lerobot
calibration JSON it also checks that the servos hold that calibration, and
refuses on a mismatch.

The gripper is read and commanded as an opening in ``[0, 1]``: 0 at the servo's
``Min_Position_Limit`` (closed, as lerobot's ``RANGE_0_100`` reads 0 there), 1 at
``Max_Position_Limit``. ``gripper_close_tick`` / ``gripper_open_tick`` override
those ends.

``connect()`` opens the port, pings the servos and reads their state; it enables
no torque and sends no goal, so reading never moves the arm. The first
:meth:`send_action` writes each servo's measured position as its goal and turns
torque on, so the arm does not jump. With torque it also lowers the gripper's
``Torque_Limit`` to ``gripper_torque_limit`` (lerobot lowers the gripper's torque
so a closed gripper does not burn its servo): that register is RAM, so a power
cycle restores the EEPROM default. No other register (PID gains, EEPROM torque
limits) is changed. ``estop()`` writes the measured positions as the goal, so the
arm holds where it is; it does not enable torque (a limp arm stays limp).

Present position, velocity and load are sign-magnitude numbers on the STS series
(bit 15 for position and velocity, bit 10 for load); ``Homing_Offset`` has its
sign on bit 11.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import StampCounter
from hirobot.core.types import Action, ControlMode, Observation, RobotStatus
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import require_sdk

PROTOCOL = 0
BAUD = 1_000_000

# STS3215 control table (protocol 0): address, length in bytes.
ADDR_MIN_POSITION_LIMIT = 9      # 2, EEPROM
ADDR_MAX_POSITION_LIMIT = 11     # 2, EEPROM
ADDR_HOMING_OFFSET = 31          # 2, EEPROM, sign on bit 11
ADDR_TORQUE_ENABLE = 40          # 1
ADDR_GOAL_POSITION = 42          # 2
ADDR_TORQUE_LIMIT = 48           # 2, RAM (0..1000, 0.1 % of max torque)
ADDR_PRESENT_POSITION = 56       # 2, sign on bit 15; position, velocity, load are
ADDR_PRESENT_VELOCITY = 58       # 2, sign on bit 15; contiguous 56..61, read in one block
ADDR_PRESENT_LOAD = 60           # 2, sign on bit 10
ADDR_PRESENT_VOLTAGE = 62        # 1, 0.1 V
ADDR_PRESENT_TEMPERATURE = 63    # 1, degC
ADDR_STATUS = 65                 # 1, error bits
PRESENT_BLOCK = (ADDR_PRESENT_POSITION, 6)
LEN_GOAL_POSITION = 2

SIGN_BIT_POSITION = 15
SIGN_BIT_VELOCITY = 15
SIGN_BIT_LOAD = 10
SIGN_BIT_HOMING = 11

TORQUE_ON = 1
TICKS_PER_REV = 4096
CENTER_TICK = 2048
MAX_TICK = TICKS_PER_REV - 1
RAD_PER_TICK = 2.0 * math.pi / TICKS_PER_REV
# Present_Velocity counts ticks per second (lerobot's "Present_Velocity" unit).
VEL_RAD_PER_S = RAD_PER_TICK


def decode_sign_magnitude(value: int, sign_bit: int) -> int:
    """A sign-magnitude register value as a signed int (sign on ``sign_bit``)."""
    magnitude = int(value) & ((1 << sign_bit) - 1)
    return -magnitude if (int(value) >> sign_bit) & 1 else magnitude


def encode_sign_magnitude(value: int, sign_bit: int) -> int:
    """A signed int as a sign-magnitude register value; ``ValueError`` if it does not fit."""
    magnitude = abs(int(value))
    if magnitude >= 1 << sign_bit:
        raise ValueError(f"{value} does not fit a sign-magnitude value with its sign on bit {sign_bit}")
    return ((1 << sign_bit) if value < 0 else 0) | magnitude


@register_body("feetech_sts")
class FeetechArmRobot(Robot):
    """An SO-101 / SO-100 arm and its gripper over ``feetech-servo-sdk``.

    Args:
        embodiment: The 5-joint arm embodiment, joints in servo order
            (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll).
            Its first end-effector with a gripper is the ``Observation.gripper``
            / ``Action.gripper`` key.
        port: Serial device of the bus adapter (``/dev/ttyACM0``).
        servo_ids: Feetech IDs of the arm joints, in embodiment order.
        joint_signs: ``+1`` / ``-1`` per joint: the direction a positive tick
            count turns the model's joint.
        zero_offsets: Model joint angle (rad) at the middle of each servo's
            calibrated range; zeros when the model's zero is mid-range (SO-101).
        gripper: Read and command the gripper. ``False`` leaves it alone and
            reports no gripper.
        gripper_id: Feetech ID of the gripper servo.
        gripper_close_tick: Servo position (ticks) of opening 0; default the
            servo's ``Min_Position_Limit``.
        gripper_open_tick: Servo position (ticks) of opening 1; default its
            ``Max_Position_Limit``.
        gripper_torque_limit: ``Torque_Limit`` (RAM, 0..1000) written to the
            gripper servo when torque comes on; ``None`` leaves it.
        lerobot_calibration: Path to a lerobot calibration JSON
            (``~/.cache/huggingface/lerobot/calibration/robots/so_follower/<id>.json``).
            ``connect()`` refuses the arm if its servos do not hold it.
        feedback_timeout_s: How long ``connect()`` waits for every servo to
            answer a ping before it raises.
        network_interface: Ignored (filled in by ``make_robot`` for hardware).
    """

    action_modes = (ControlMode.POSITION,)

    def __init__(
        self,
        embodiment: Embodiment,
        port: str = "/dev/ttyACM0",
        servo_ids: Sequence[int] = (1, 2, 3, 4, 5),
        joint_signs: Optional[Sequence[float]] = None,
        zero_offsets: Optional[Sequence[float]] = None,
        gripper: bool = True,
        gripper_id: int = 6,
        gripper_close_tick: Optional[int] = None,
        gripper_open_tick: Optional[int] = None,
        gripper_torque_limit: Optional[int] = 500,
        lerobot_calibration: Optional[str] = None,
        feedback_timeout_s: float = 2.0,
        network_interface: Optional[str] = None,
    ) -> None:
        self._embodiment = embodiment
        self._ids = [int(i) for i in servo_ids]
        n = len(self._ids)
        if embodiment.num_dofs != n:
            raise ValueError(f"FeetechArmRobot drives {n} joints; the embodiment has "
                             f"{embodiment.num_dofs}")
        self._signs = np.ones(n) if joint_signs is None else np.asarray(joint_signs, dtype=float)
        self._offsets = np.zeros(n) if zero_offsets is None else np.asarray(zero_offsets, dtype=float)
        if self._signs.shape != (n,) or not np.all(np.isin(self._signs, (1.0, -1.0))):
            raise ValueError(f"joint_signs must be {n} values of +1 or -1, got {joint_signs!r}")
        if self._offsets.shape != (n,) or not np.all(np.isfinite(self._offsets)):
            raise ValueError(f"zero_offsets must be {n} finite angles (rad), got {zero_offsets!r}")
        self.port = str(port)
        self._gripper_id = int(gripper_id)
        if self._gripper_id in self._ids:
            raise ValueError(f"gripper_id {self._gripper_id} is also an arm servo")
        if (gripper_close_tick is not None and gripper_open_tick is not None
                and int(gripper_close_tick) == int(gripper_open_tick)):
            raise ValueError("gripper_close_tick and gripper_open_tick must differ")
        self._g_close_cfg = None if gripper_close_tick is None else int(gripper_close_tick)
        self._g_open_cfg = None if gripper_open_tick is None else int(gripper_open_tick)
        self._g_close = self._g_open = 0
        if gripper_torque_limit is not None and not 0 <= int(gripper_torque_limit) <= 1000:
            raise ValueError(f"gripper_torque_limit must be in 0..1000, got {gripper_torque_limit}")
        self._g_torque = None if gripper_torque_limit is None else int(gripper_torque_limit)
        self._lerobot_calibration = None if lerobot_calibration is None else str(lerobot_calibration)
        self._feedback_timeout_s = float(feedback_timeout_s)
        ees = list(embodiment.end_effectors)
        with_gripper = [ee.name for ee in ees if ee.has_gripper]
        fallback = ees[0].name if ees else "ee"
        self._gripper = (with_gripper[0] if with_gripper else fallback) if gripper else None
        self._sdk: Any = None
        self._port_handler: Any = None
        self._packet_handler: Any = None
        self._reader: Any = None
        self._writer: Any = None
        self._calibration: Dict[int, Dict[str, int]] = {}
        # Middle of each arm servo's calibrated range (ticks): read at connect().
        self._mid = np.full(n, float(CENTER_TICK))
        self._torque_on = False
        self._connected = False
        self._stamps = StampCounter()

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ conversions

    def ticks_to_rad(self, ticks: Sequence[int]) -> np.ndarray:
        """Arm servo positions (ticks, embodiment order) as model joint angles (rad)."""
        t = np.asarray(ticks, dtype=float)
        return self._signs * (t - self._mid) * RAD_PER_TICK + self._offsets

    def rad_to_ticks(self, q: Sequence[float]) -> List[int]:
        """Model joint angles (rad) as servo goal ticks, clipped to 0..4095."""
        t = (np.asarray(q, dtype=float) - self._offsets) / (self._signs * RAD_PER_TICK) + self._mid
        return [int(v) for v in np.clip(np.round(t), 0, MAX_TICK)]

    # ------------------------------------------------------------ lifecycle

    def _all_ids(self) -> List[int]:
        return self._ids + ([self._gripper_id] if self._gripper is not None else [])

    def connect(self) -> None:
        require_sdk(__package__, "FeetechArmRobot")
        try:
            import scservo_sdk as scs
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError("FeetechArmRobot needs feetech-servo-sdk; install it with "
                              "'pip install feetech-servo-sdk' (or 'hirobot[feetech]').") from exc
        expected = None if self._lerobot_calibration is None else self._read_lerobot_json()
        self._sdk = scs
        ph = scs.PortHandler(self.port)
        if not ph.openPort():
            raise ConnectionError(f"could not open {self.port}")
        if not ph.setBaudRate(BAUD):
            ph.closePort()
            raise ConnectionError(f"could not set {BAUD} baud on {self.port}")
        self._port_handler = ph
        self._packet_handler = scs.PacketHandler(PROTOCOL)
        self._reader = scs.GroupSyncRead(ph, self._packet_handler, *PRESENT_BLOCK)
        for sid in self._all_ids():
            self._reader.addParam(sid)
        self._writer = scs.GroupSyncWrite(ph, self._packet_handler, ADDR_GOAL_POSITION,
                                          LEN_GOAL_POSITION)
        self._connected = True
        try:
            deadline = time.monotonic() + self._feedback_timeout_s
            missing = self._ping_missing()
            while missing and time.monotonic() < deadline:
                time.sleep(0.05)
                missing = self._ping_missing()
            if missing:
                raise ConnectionError(
                    f"no answer from servo(s) {missing} on {self.port} within "
                    f"{self._feedback_timeout_s} s; is the arm powered and the adapter connected?")
            self._calibration = self._read_calibration()
            self._check_calibrated()
            if expected is not None:
                self._check_matches(expected)
            self._mid = np.array([(self._calibration[i]["range_min"]
                                   + self._calibration[i]["range_max"]) / 2.0 for i in self._ids])
            if self._gripper is not None:
                cal = self._calibration[self._gripper_id]
                self._g_close = cal["range_min"] if self._g_close_cfg is None else self._g_close_cfg
                self._g_open = cal["range_max"] if self._g_open_cfg is None else self._g_open_cfg
                if self._g_close == self._g_open:
                    raise ConnectionError(f"gripper servo {self._gripper_id}: closed and open "
                                          f"ticks are both {self._g_close}")
        except Exception:
            self.disconnect()
            raise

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
        self._torque_on = False
        self._connected = False

    def _require(self) -> Any:
        if not self._connected or self._packet_handler is None:
            raise RuntimeError("Not connected; call connect() first.")
        return self._packet_handler

    def _ping_missing(self) -> List[int]:
        pk, ph = self._require(), self._port_handler
        missing = []
        for sid in self._all_ids():
            _, res, _ = pk.ping(ph, sid)
            if res != self._sdk.COMM_SUCCESS:
                missing.append(sid)
        return missing

    def _read2(self, sid: int, addr: int) -> int:
        pk, ph = self._require(), self._port_handler
        value, res, _ = pk.read2ByteTxRx(ph, sid, addr)
        if res != self._sdk.COMM_SUCCESS:
            raise ConnectionError(f"reading address {addr} of servo {sid} failed on {self.port}")
        return int(value)

    # ------------------------------------------------------------ calibration

    def _read_calibration(self) -> Dict[int, Dict[str, int]]:
        """Each servo's EEPROM calibration: ``homing_offset``, ``range_min``, ``range_max``."""
        out = {}
        for sid in self._all_ids():
            out[sid] = {
                "homing_offset": decode_sign_magnitude(self._read2(sid, ADDR_HOMING_OFFSET),
                                                       SIGN_BIT_HOMING),
                "range_min": self._read2(sid, ADDR_MIN_POSITION_LIMIT),
                "range_max": self._read2(sid, ADDR_MAX_POSITION_LIMIT),
            }
        return out

    def _check_calibrated(self) -> None:
        factory = [sid for sid, c in self._calibration.items()
                   if c["homing_offset"] == 0 and c["range_min"] == 0 and c["range_max"] == MAX_TICK]
        if len(factory) == len(self._calibration):
            raise ConnectionError(
                f"the arm on {self.port} is not calibrated: every servo has the factory range "
                f"0..{MAX_TICK} and homing offset 0. Calibrate it once with lerobot "
                "('lerobot-calibrate --robot.type=so101_follower --robot.port=... "
                "--robot.id=...'), which writes the calibration into the servos.")
        flat = [sid for sid, c in self._calibration.items() if c["range_min"] >= c["range_max"]]
        if flat:
            raise ConnectionError(f"servo(s) {flat} on {self.port} have Min_Position_Limit >= "
                                  "Max_Position_Limit; recalibrate with lerobot-calibrate")

    def _read_lerobot_json(self) -> Dict[int, Dict[str, int]]:
        path = Path(self._lerobot_calibration).expanduser()
        try:
            data = json.loads(path.read_text())
        except OSError as exc:
            raise FileNotFoundError(f"lerobot_calibration: cannot read {path}: {exc}") from None
        out = {}
        for motor, cal in data.items():
            try:
                out[int(cal["id"])] = {"name": str(motor),
                                       "homing_offset": int(cal["homing_offset"]),
                                       "range_min": int(cal["range_min"]),
                                       "range_max": int(cal["range_max"])}
            except (KeyError, TypeError, ValueError):
                raise ValueError(f"lerobot_calibration {path}: motor {motor!r} needs id, "
                                 "homing_offset, range_min and range_max") from None
        return out

    def _check_matches(self, expected: Dict[int, Dict[str, int]]) -> None:
        missing = sorted(set(self._calibration) - set(expected))
        if missing:
            raise ConnectionError(f"lerobot_calibration {self._lerobot_calibration} has no "
                                  f"entry for servo(s) {missing}")
        diffs = []
        for sid, have in self._calibration.items():
            want = expected[sid]
            for key in ("homing_offset", "range_min", "range_max"):
                if have[key] != want[key]:
                    diffs.append(f"servo {sid} ({want['name']}) {key}: servo {have[key]}, "
                                 f"file {want[key]}")
        if diffs:
            raise ConnectionError(
                f"the servos on {self.port} do not hold the calibration in "
                f"{self._lerobot_calibration}: " + "; ".join(diffs)
                + ". Re-run lerobot-calibrate, or point lerobot_calibration at this arm's file.")

    # ------------------------------------------------------------ reading

    def _read_present(self) -> Dict[int, Dict[str, int]]:
        """One GroupSyncRead of position / velocity / load for every servo (signed)."""
        self._require()
        reader, scs = self._reader, self._sdk
        res = reader.txRxPacket()
        if res != scs.COMM_SUCCESS:
            raise ConnectionError(f"GroupSyncRead failed on {self.port} (result {res})")
        out: Dict[int, Dict[str, int]] = {}
        for sid in self._all_ids():
            out[sid] = {
                "position": decode_sign_magnitude(
                    reader.getData(sid, ADDR_PRESENT_POSITION, 2), SIGN_BIT_POSITION),
                "velocity": decode_sign_magnitude(
                    reader.getData(sid, ADDR_PRESENT_VELOCITY, 2), SIGN_BIT_VELOCITY),
                "load": decode_sign_magnitude(
                    reader.getData(sid, ADDR_PRESENT_LOAD, 2), SIGN_BIT_LOAD),
            }
        return out

    def _opening(self, tick: int) -> float:
        return float(np.clip((tick - self._g_close) / float(self._g_open - self._g_close), 0.0, 1.0))

    def get_observation(self) -> Observation:
        present = self._read_present()
        stamp = self._stamps.tick()
        pos = self.ticks_to_rad([present[i]["position"] for i in self._ids])
        vel = self._signs * np.array([present[i]["velocity"] for i in self._ids],
                                     dtype=float) * VEL_RAD_PER_S
        obs = Observation(joint_pos=pos, joint_vel=vel)
        if self._gripper is not None:
            obs.gripper[self._gripper] = self._opening(present[self._gripper_id]["position"])
            obs.stamps[self._gripper] = stamp
        obs.stamps["body"] = stamp
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if not self._connected:
            return status
        pk, ph = self._require(), self._port_handler
        temps, errors, enabled = [], {}, []
        names = self._embodiment.joint_names
        for name, sid in zip(names, self._ids):
            temp, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_PRESENT_TEMPERATURE)
            temps.append(float(temp))
            err, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_STATUS)
            if err:
                errors[name] = int(err)
            torque, _, _ = pk.read1ByteTxRx(ph, sid, ADDR_TORQUE_ENABLE)
            enabled.append(bool(torque))
        volt, _, _ = pk.read1ByteTxRx(ph, self._ids[0], ADDR_PRESENT_VOLTAGE)
        status.joint_temperature = np.array(temps, dtype=float)
        status.extra["enabled"] = enabled
        status.extra["voltage_v"] = float(volt) / 10.0
        status.extra["calibration"] = {sid: dict(c) for sid, c in self._calibration.items()}
        if errors:
            status.joint_faults = errors
        return status

    # ------------------------------------------------------------ commands

    def reset(self, seed: Optional[int] = None) -> None:
        """Nothing to move: the arm stays where it is (there is no home pose to go to)."""

    def _enable(self) -> None:
        """Torque on for every servo, each holding its measured position first."""
        if self._torque_on:
            return
        pk, ph = self._require(), self._port_handler
        present = self._read_present()
        self._write_goals({sid: present[sid]["position"] for sid in self._all_ids()})
        if self._gripper is not None and self._g_torque is not None:
            pk.write2ByteTxRx(ph, self._gripper_id, ADDR_TORQUE_LIMIT, self._g_torque)
        for sid in self._all_ids():
            pk.write1ByteTxRx(ph, sid, ADDR_TORQUE_ENABLE, TORQUE_ON)
        self._torque_on = True

    def _write_goals(self, ticks: Dict[int, int]) -> None:
        """One GroupSyncWrite of goal positions (ticks, 0..4095) to the given servos."""
        w, scs = self._writer, self._sdk
        w.clearParam()
        for sid, tick in ticks.items():
            value = encode_sign_magnitude(int(tick), SIGN_BIT_POSITION)
            w.addParam(sid, [value & 0xFF, (value >> 8) & 0xFF])
        res = w.txPacket()
        if res != scs.COMM_SUCCESS:
            raise ConnectionError(f"sync write of goal positions failed on {self.port} (result {res})")

    def _estop(self) -> None:
        """Hold the measured positions. Does not enable torque: a limp arm stays limp."""
        if not self._connected or not self._torque_on:
            return
        present = self._read_present()
        self._write_goals({sid: present[sid]["position"] for sid in self._all_ids()})

    def _send_action(self, action: Action) -> None:
        if action.mode != ControlMode.POSITION:
            raise ValueError(f"FeetechArmRobot does not support mode {action.mode!r}")
        opening = action.gripper.get(self._gripper) if (action.gripper and self._gripper) else None
        if opening is not None:
            opening = float(opening)
            if not 0.0 <= opening <= 1.0:
                raise ValueError(f"gripper {self._gripper!r}: {opening} is outside [0, 1]")
        if action.joint_target is None and opening is None:
            return
        self._enable()
        goals: Dict[int, int] = {}
        if action.joint_target is not None:
            goals.update(zip(self._ids, self.rad_to_ticks(action.joint_target)))
        if opening is not None:
            goals[self._gripper_id] = int(round(self._g_close + opening * (self._g_open - self._g_close)))
        self._write_goals(goals)
