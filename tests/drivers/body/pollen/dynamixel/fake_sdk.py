"""Fake ``dynamixel_sdk``: a microduck's 15 XL330 servos and its imu_to_dxl board (ID 200).

Every device answers the 12-byte block at address 124 the driver sync-reads: a
servo its present pwm / current / velocity / position, the IMU board its gyro
(3 x i16) and quaternion x / y / z (3 x half float). Single reads cover
temperature, voltage, hardware error and torque. Every write is recorded
(``Bus.writes``); a goal-position sync write moves those servos straight to the goal.
"""

from __future__ import annotations

import struct
import sys
import types

COMM_SUCCESS = 0

IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
IMU_ID = 200
# Present positions (ticks) near the home pose.
START_POS = {sid: 2048 + 10 * k for k, sid in enumerate(IDS)}

ADDR_TORQUE_ENABLE = 64
ADDR_GOAL_POSITION = 116
READ_ADDR = 124


class Bus:
    def __init__(self):
        self.pos = dict(START_POS)
        self.velocity = {sid: 0 for sid in IDS}
        self.torque = {sid: 0 for sid in IDS}
        self.temp = {sid: 36 for sid in IDS}
        self.voltage = {sid: 78 for sid in IDS}       # 0.1 V
        self.hw_error = {sid: 0 for sid in IDS}
        self.gyro = (0, 0, 0)                          # raw i16 counts, sensor frame
        self.quat_xyz = (0.0, 0.0, 0.0)                # board quaternion, sensor frame
        self.present = True
        self.writes = []                               # (sid, addr, value)
        self.goal_syncs = 0
        self.ports = []
        self.closed = 0

    def block(self, sid: int) -> bytes:
        if sid == IMU_ID:
            return struct.pack("<3h3e", *self.gyro, *self.quat_xyz)
        return struct.pack("<hhii", 0, 0, self.velocity[sid], self.pos[sid])


def install(monkeypatch) -> Bus:
    bus = Bus()

    class PortHandler:
        def __init__(self, port):
            bus.ports.append(port)

        def openPort(self):
            return True

        def setBaudRate(self, baud):
            return True

        def closePort(self):
            bus.closed += 1

    class PacketHandler:
        def __init__(self, protocol):
            self.protocol = protocol

        def ping(self, ph, sid):
            if bus.present and (sid in bus.pos or sid == IMU_ID):
                return (1200, COMM_SUCCESS, 0)
            return (0, -1000, 0)

        def read1ByteTxRx(self, ph, sid, addr):
            table = {ADDR_TORQUE_ENABLE: bus.torque, 146: bus.temp, 70: bus.hw_error}
            return (table[addr][sid], COMM_SUCCESS, 0)

        def read2ByteTxRx(self, ph, sid, addr):
            assert addr == 144
            return (bus.voltage[sid], COMM_SUCCESS, 0)

        def write1ByteTxRx(self, ph, sid, addr, value):
            bus.writes.append((sid, addr, value))
            if addr == ADDR_TORQUE_ENABLE:
                bus.torque[sid] = value
            return (COMM_SUCCESS, 0)

        def write2ByteTxRx(self, ph, sid, addr, value):
            bus.writes.append((sid, addr, value))
            return (COMM_SUCCESS, 0)

    class GroupSyncRead:
        def __init__(self, ph, pk, start, length):
            assert (start, length) == (READ_ADDR, 12)
            self.ids = []
            self.data = {}

        def addParam(self, sid):
            self.ids.append(sid)
            return True

        def txRxPacket(self):
            if not bus.present:
                return -3001
            self.data = {sid: bus.block(sid) for sid in self.ids}
            return COMM_SUCCESS

        fastSyncRead = txRxPacket

        def getData(self, sid, addr, length):
            assert length == 1
            return self.data[sid][addr - READ_ADDR]

    class GroupSyncWrite:
        def __init__(self, ph, pk, start, length):
            assert (start, length) == (ADDR_GOAL_POSITION, 4)
            self.params = {}

        def clearParam(self):
            self.params = {}

        def addParam(self, sid, data):
            self.params[sid] = bytes(data)
            return True

        def txPacket(self):
            bus.goal_syncs += 1
            for sid, data in self.params.items():
                tick = struct.unpack("<i", data)[0]
                bus.writes.append((sid, ADDR_GOAL_POSITION, tick))
                bus.pos[sid] = tick
            return COMM_SUCCESS

    mod = types.ModuleType("dynamixel_sdk")
    mod.PortHandler = PortHandler
    mod.PacketHandler = PacketHandler
    mod.GroupSyncRead = GroupSyncRead
    mod.GroupSyncWrite = GroupSyncWrite
    mod.COMM_SUCCESS = COMM_SUCCESS
    monkeypatch.setitem(sys.modules, "dynamixel_sdk", mod)
    return bus
