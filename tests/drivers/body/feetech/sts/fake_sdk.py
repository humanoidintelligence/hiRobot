"""Fake ``scservo_sdk``: handlers that answer like six calibrated STS3215 servos.

Models the reads the driver makes (present position / velocity / load via
GroupSyncRead, EEPROM limits and homing offset, temperature / voltage / status /
torque via single reads) and records every write (``Bus.writes``). A goal-position
write moves that servo's present position straight to the goal. Multi-byte
values are little-endian, as protocol 0 sends them; position, velocity and load
are sign-magnitude.
"""

from __future__ import annotations

import sys
import types

COMM_SUCCESS = 0

ADDR_MIN_POSITION_LIMIT = 9
ADDR_MAX_POSITION_LIMIT = 11
ADDR_HOMING_OFFSET = 31
ADDR_TORQUE_ENABLE = 40
ADDR_GOAL_POSITION = 42
ADDR_TORQUE_LIMIT = 48
ADDR_PRESENT_POSITION = 56
ADDR_PRESENT_VELOCITY = 58
ADDR_PRESENT_LOAD = 60
ADDR_PRESENT_VOLTAGE = 62
ADDR_PRESENT_TEMPERATURE = 63
ADDR_STATUS = 65

# A calibrated arm, servo id -> (homing_offset, range_min, range_max), in the
# shape lerobot-calibrate writes (one entry per servo, gripper 6).
CALIBRATION = {1: (-1260, 760, 3290), 2: (180, 820, 3210), 3: (-1180, 880, 3110),
               4: (-1, 850, 3200), 5: (905, 0, 4095), 6: (1300, 2030, 3500)}
START_POS = {1: 2025, 2: 1015, 3: 3100, 4: 2400, 5: 2048, 6: 2100}


def lerobot_json(cal=CALIBRATION):
    """A lerobot calibration file's content for ``cal``."""
    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    return {name: {"id": sid, "drive_mode": 0, "homing_offset": cal[sid][0],
                   "range_min": cal[sid][1], "range_max": cal[sid][2]}
            for name, sid in zip(names, sorted(cal))}


def _sm(value: int, bit: int) -> int:
    return ((1 << bit) | -value) if value < 0 else value


class Bus:
    """The servos' state (ticks, torque, registers) and every write they received."""

    def __init__(self):
        ids = sorted(START_POS)
        self.pos = dict(START_POS)
        self.velocity = {sid: 0 for sid in ids}
        self.load = {sid: 0 for sid in ids}
        self.torque = {sid: 0 for sid in ids}
        self.torque_limit = {sid: 1000 for sid in ids}
        self.cal = dict(CALIBRATION)
        self.temp = {sid: 31 for sid in ids}
        self.voltage = {sid: 121 for sid in ids}   # 0.1 V units
        self.status = {sid: 0 for sid in ids}
        self.present = True                        # whether servos answer a ping
        self.writes = []                           # (sid, addr, value)
        self.sync_reads = 0
        self.opened = 0
        self.closed = 0
        self.ports = []
        self.protocols = []


def install(monkeypatch) -> Bus:
    bus = Bus()

    class PortHandler:
        def __init__(self, port):
            bus.ports.append(port)

        def openPort(self):
            bus.opened += 1
            return True

        def setBaudRate(self, baud):
            return baud == 1_000_000

        def closePort(self):
            bus.closed += 1

    def _read(sid, addr):
        homing, lo, hi = bus.cal[sid]
        table = {ADDR_MIN_POSITION_LIMIT: lo, ADDR_MAX_POSITION_LIMIT: hi,
                 ADDR_HOMING_OFFSET: _sm(homing, 11), ADDR_TORQUE_ENABLE: bus.torque[sid],
                 ADDR_TORQUE_LIMIT: bus.torque_limit[sid],
                 ADDR_PRESENT_VOLTAGE: bus.voltage[sid],
                 ADDR_PRESENT_TEMPERATURE: bus.temp[sid], ADDR_STATUS: bus.status[sid]}
        return table[addr]

    class PacketHandler:
        def ping(self, ph, sid):
            if bus.present and sid in bus.pos:
                return (777, COMM_SUCCESS, 0)
            return (0, -6, 0)

        def read1ByteTxRx(self, ph, sid, addr):
            return (_read(sid, addr), COMM_SUCCESS, 0)

        def read2ByteTxRx(self, ph, sid, addr):
            return (_read(sid, addr), COMM_SUCCESS, 0)

        def write1ByteTxRx(self, ph, sid, addr, value):
            bus.writes.append((sid, addr, value))
            if addr == ADDR_TORQUE_ENABLE:
                bus.torque[sid] = value
            return (COMM_SUCCESS, 0)

        def write2ByteTxRx(self, ph, sid, addr, value):
            bus.writes.append((sid, addr, value))
            if addr == ADDR_TORQUE_LIMIT:
                bus.torque_limit[sid] = value
            return (COMM_SUCCESS, 0)

    def packet_handler(protocol_end):
        bus.protocols.append(protocol_end)
        return PacketHandler()

    class GroupSyncRead:
        def __init__(self, ph, pk, start_addr, length):
            assert (start_addr, length) == (ADDR_PRESENT_POSITION, 6)
            self.ids = []

        def addParam(self, sid):
            self.ids.append(sid)
            return True

        def txRxPacket(self):
            bus.sync_reads += 1
            return COMM_SUCCESS if bus.present else -6

        def getData(self, sid, addr, length):
            assert length == 2
            if addr == ADDR_PRESENT_POSITION:
                return _sm(bus.pos[sid], 15)
            if addr == ADDR_PRESENT_VELOCITY:
                return _sm(bus.velocity[sid], 15)
            if addr == ADDR_PRESENT_LOAD:
                return _sm(bus.load[sid], 10)
            raise AssertionError(f"unexpected getData addr {addr}")

    class GroupSyncWrite:
        def __init__(self, ph, pk, start_addr, length):
            assert (start_addr, length) == (ADDR_GOAL_POSITION, 2)
            self.data = {}

        def clearParam(self):
            self.data.clear()

        def addParam(self, sid, data):
            if sid in self.data:
                return False
            self.data[sid] = list(data)
            return True

        def txPacket(self):
            if not self.data:
                return -9
            for sid, (lo, hi) in self.data.items():
                value = lo | (hi << 8)
                bus.writes.append((sid, ADDR_GOAL_POSITION, value))
                bus.pos[sid] = -(value & 0x7FFF) if value & 0x8000 else value
            return COMM_SUCCESS

    mod = types.ModuleType("scservo_sdk")
    mod.PortHandler = PortHandler
    mod.PacketHandler = packet_handler
    mod.GroupSyncRead = GroupSyncRead
    mod.GroupSyncWrite = GroupSyncWrite
    mod.COMM_SUCCESS = COMM_SUCCESS
    monkeypatch.setitem(sys.modules, "scservo_sdk", mod)
    return bus


def goal_writes(bus: Bus):
    """Goal-position writes only, as (sid, tick)."""
    return [(sid, val) for sid, addr, val in bus.writes if addr == ADDR_GOAL_POSITION]


def eeprom_writes(bus: Bus):
    """Writes to EEPROM registers (addresses below 40): the driver must make none."""
    return [w for w in bus.writes if w[1] < ADDR_TORQUE_ENABLE]
