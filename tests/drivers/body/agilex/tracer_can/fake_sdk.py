"""Minimal fake ``python-can`` bus for testing :mod:`hirobot.drivers.body.agilex.tracer_can`."""

from __future__ import annotations

import queue
import struct
import sys
import types
from dataclasses import dataclass
from typing import List, Optional, Tuple

from hirobot.drivers.body.agilex.tracer_can.driver import (
    CAN_ID_ACTUATOR1_HS,
    CAN_ID_ACTUATOR1_LS,
    CAN_ID_ACTUATOR2_HS,
    CAN_ID_ACTUATOR2_LS,
    CAN_ID_BMS_BASIC,
    CAN_ID_MOTION_CMD,
    CAN_ID_MOTION_STATE,
    CAN_ID_ODOMETRY,
    CAN_ID_SYSTEM_STATE,
)


@dataclass
class FakeMessage:
    arbitration_id: int
    data: bytes
    is_extended_id: bool = False


def pack_system_state(
    vehicle_state: int = 0,
    control_mode: int = 1,
    battery_v: float = 25.4,
    error_code: int = 0,
) -> FakeMessage:
    raw_v = int(round(battery_v * 10.0))
    data = struct.pack(">BBhHH", vehicle_state, control_mode, raw_v, error_code, 0)
    return FakeMessage(CAN_ID_SYSTEM_STATE, data)


def pack_motion_state(vx_mps: float = 0.0, wz_rps: float = 0.0) -> FakeMessage:
    data = struct.pack(">hhhh", int(round(vx_mps * 1000)), int(round(wz_rps * 1000)), 0, 0)
    return FakeMessage(CAN_ID_MOTION_STATE, data)


def pack_actuator_hs(idx: int, rpm: int, current_a: float, pulse: int = 0) -> FakeMessage:
    arb = CAN_ID_ACTUATOR1_HS if idx == 0 else CAN_ID_ACTUATOR2_HS
    data = struct.pack(">hHi", rpm, int(round(current_a * 10.0)), pulse)
    return FakeMessage(arb, data)


def pack_actuator_ls(idx: int, voltage_v: float, drv_temp: int, mot_temp: int) -> FakeMessage:
    arb = CAN_ID_ACTUATOR1_LS if idx == 0 else CAN_ID_ACTUATOR2_LS
    data = struct.pack(">HhbBBB", int(round(voltage_v * 10.0)), drv_temp, mot_temp, 0, 0, 0)
    return FakeMessage(arb, data)


def pack_odometry(left_mm: int, right_mm: int) -> FakeMessage:
    return FakeMessage(CAN_ID_ODOMETRY, struct.pack(">ii", left_mm, right_mm))


def pack_bms_basic(
    soc: int = 85,
    soh: int = 99,
    voltage_v: float = 25.8,
    current_a: float = -0.6,
    temp_c: float = 25.7,
    centivolts: bool = True,
) -> FakeMessage:
    raw_v = int(round(voltage_v * (100.0 if centivolts else 10.0)))
    raw_i = int(round(current_a * 10.0))
    raw_t = int(round(temp_c * 10.0))
    return FakeMessage(CAN_ID_BMS_BASIC, struct.pack(">BBhhh", soc, soh, raw_v, raw_i, raw_t))


class FakeCanBus:
    """In-memory SocketCAN double with RX queue and TX log."""

    def __init__(self, state: "FakeCanState", channel: str, interface: str, bitrate: int) -> None:
        self._state = state
        self.channel = channel
        self.interface = interface
        self.bitrate = bitrate
        self.closed = False
        state.buses.append(self)

    def recv(self, timeout: Optional[float] = None) -> Optional[FakeMessage]:
        if self.closed:
            return None
        try:
            return self._state.rx.get(timeout=0.01 if timeout is None else min(timeout, 0.02))
        except queue.Empty:
            return None

    def send(self, msg: FakeMessage) -> None:
        self._state.tx.append((int(msg.arbitration_id), bytes(msg.data)))

    def shutdown(self) -> None:
        self.closed = True
        self._state.shutdowns += 1


class FakeCanState:
    """Shared fixture state captured by :func:`install`."""

    def __init__(self, seed_feedback: bool = True) -> None:
        self.rx: "queue.Queue[FakeMessage]" = queue.Queue()
        self.tx: List[Tuple[int, bytes]] = []
        self.buses: List[FakeCanBus] = []
        self.shutdowns = 0
        if seed_feedback:
            self.push(pack_system_state())
            self.push(pack_motion_state(0.0, 0.0))

    def push(self, msg: FakeMessage) -> None:
        self.rx.put(msg)

    def motion_cmds(self) -> List[Tuple[float, float]]:
        out: List[Tuple[float, float]] = []
        for arb, data in self.tx:
            if arb == CAN_ID_MOTION_CMD:
                vx, wz, _, _ = struct.unpack(">hhhh", data)
                out.append((vx / 1000.0, wz / 1000.0))
        return out


def install(monkeypatch, seed_feedback: bool = True) -> FakeCanState:
    """Install a fake ``can`` module in ``sys.modules`` and bypass ``require_sdk``."""
    state = FakeCanState(seed_feedback=seed_feedback)
    fake_can = types.ModuleType("can")
    fake_can.Message = FakeMessage  # type: ignore[attr-defined]
    fake_can.Bus = lambda channel="can0", interface="socketcan", bitrate=500000: FakeCanBus(  # type: ignore[attr-defined]
        state, channel, interface, bitrate
    )
    monkeypatch.setitem(sys.modules, "can", fake_can)
    monkeypatch.setattr(
        "hirobot.drivers.body.agilex.tracer_can.driver.require_sdk", lambda *a, **kw: None
    )
    return state
