"""Fake ``nebi``: an ``AsyncNebiClient`` whose motion controller records stick calls."""

from __future__ import annotations

import sys
import time
import types
from dataclasses import dataclass, field


@dataclass
class Telemetry:
    robot_state: int = 3
    robot_state_ts: float = field(default_factory=time.monotonic)
    topic_ts: dict = field(default_factory=lambda: {"/status/pmu/osd_status": 1.0})
    posture_name: str = "BALANCING"
    velocity_mps: float = 0.0
    pitch_deg: float = 2.0
    roll_deg: float = -1.0
    gimbal_pitch_deg: float = 10.0
    height_cm: int = 11
    obstacle_cm: int = 250
    battery_soc: int = 80
    charging: bool = False
    docked: bool = False


class Beni:
    """Shared state of one fake robot: its telemetry and every call it got."""

    def __init__(self):
        self.telemetry = Telemetry()
        self.calls = []
        self.params = {"md_function.max_speed": 2.0, "md_function.max_yaw_rate": 90.0}

    def sticks(self):
        """The stick commands (``set_axes`` and ``neutral``) it got, in order."""
        return [c for c in self.calls if c[0] in ("set_axes", "neutral")]


def install(monkeypatch):
    beni = Beni()

    class Motion:
        def set_axes(self, **axes):
            beni.calls.append(("set_axes", axes))
            return 1

        def neutral(self):
            beni.calls.append(("neutral",))
            return 1

        async def emergency_stop(self):
            beni.calls.append(("emergency_stop",))
            beni.telemetry.robot_state, beni.telemetry.posture_name = 0, "FOLDED"
            return 1

    class System:
        async def get_parameters(self, keys=None):
            return {"ok": True, "values": {k: beni.params[k] for k in keys or beni.params}}

    class AsyncNebiClient:
        def __init__(self, host="192.168.7.1", **kwargs):
            beni.calls.append(("client", host, kwargs))
            self.telemetry = beni.telemetry
            self.motion = Motion()
            self.system = System()

        async def connect(self, timeout=4.0, start_joystick_stream=True, auto_start_video=True):
            beni.calls.append(("connect", auto_start_video))

        async def close(self):
            beni.calls.append(("close",))

    mod = types.ModuleType("nebi")
    mod.AsyncNebiClient = AsyncNebiClient
    monkeypatch.setitem(sys.modules, "nebi", mod)
    return beni
