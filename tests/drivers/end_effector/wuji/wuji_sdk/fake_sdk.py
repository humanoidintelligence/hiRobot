"""A fake ``wuji_sdk`` with the calls ``wuji_sdk`` (the driver) makes, never the USB bus."""

from __future__ import annotations

import sys
import types
from typing import List


class FakeHand:
    """A first-generation hand: 20 joints, one controller, logs every call."""

    def __init__(self, side: str = "Right", q=None) -> None:
        self.side = side
        self.q: List[float] = list(q) if q is not None else [0.1] * 20
        self.calls: List[tuple] = []
        self.targets: List[List[float]] = []
        self.enabled = False
        self.controller_open = False

    def handedness_name(self) -> str:
        return self.side

    def read_joint_state(self):
        self.calls.append(("read_joint_state",))
        return types.SimpleNamespace(position=list(self.q), velocity=[0.0] * 20,
                                     effort=[0.0] * 20)

    def set_all_effort_limit(self, amps: float) -> None:
        self.calls.append(("set_all_effort_limit", amps))

    def enable(self) -> None:
        self.calls.append(("enable",))
        self.enabled = True

    def disable(self) -> None:
        self.calls.append(("disable",))
        self.enabled = False

    def realtime_controller(self, filt):
        self.calls.append(("realtime_controller", filt.cutoff_hz))
        return _Controller(self)


class _Controller:
    def __init__(self, hand: FakeHand) -> None:
        self.hand = hand

    def __enter__(self):
        self.hand.controller_open = True
        return self

    def __exit__(self, *exc) -> bool:
        self.hand.controller_open = False
        self.hand.calls.append(("controller_exit",))
        return False

    def set_target_position(self, position) -> None:
        if len(position) != 20:
            raise ValueError("20 targets")
        self.hand.targets.append([float(v) for v in position])
        self.hand.q = list(position)  # the fake follows at once

    def get_actual_position(self):
        return list(self.hand.q)

    def get_actual_effort(self):
        return [0.01] * 20


def install(monkeypatch, hand: FakeHand):
    """Put a fake ``wuji_sdk`` in ``sys.modules`` whose manager hands out ``hand``."""
    mod = types.ModuleType("wuji_sdk")
    connects = []

    class Handedness:
        Left = "Left"
        Right = "Right"

    class DeviceType:
        WujiHand = "WujiHand"

    class ConnectOptions:
        def __init__(self, timeout_ms=1000, **_):
            self.timeout_ms = timeout_ms

    class LowPass:
        def __init__(self, cutoff_hz=5.0):
            self.cutoff_hz = cutoff_hz

    class Manager:
        def connect(self, **kwargs):
            connects.append(kwargs)
            if kwargs.get("handedness") not in (None, hand.side):
                raise RuntimeError("DeviceNotFound")
            return hand

        def disconnect(self, name):
            connects.append({"disconnect": name})

    manager = Manager()

    class SdkManager:
        @staticmethod
        def instance():
            return manager

    mod.Handedness, mod.DeviceType, mod.ConnectOptions = Handedness, DeviceType, ConnectOptions
    mod.LowPass, mod.SdkManager, mod.WujiHand = LowPass, SdkManager, FakeHand
    monkeypatch.setitem(sys.modules, "wuji_sdk", mod)
    return connects
