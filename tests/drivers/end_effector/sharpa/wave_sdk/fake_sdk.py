"""A fake ``sharpa`` module (Sharpa's Wave SDK), as far as the driver calls it."""

from __future__ import annotations

import sys
import types

import numpy as np

from hirobot.drivers.end_effector.sharpa.wave_sdk import driver as wave


class _Err:
    def __init__(self, code=0, message=""):
        self.code, self.message = code, message


class _Hand:
    def __init__(self, bus, side):
        self.bus, self.side = bus, side
        self.deg = np.zeros(22)

    def get_hand_side(self):
        return self.side

    def set_control_mode(self, mode):
        self.bus.calls.append(("set_control_mode", mode))
        return _Err()

    def set_speed_coeff(self, v):
        self.bus.calls.append(("set_speed_coeff", v))
        return _Err()

    def set_current_coeff(self, v):
        self.bus.calls.append(("set_current_coeff", v))
        return _Err()

    def set_control_source(self, src):
        self.bus.calls.append(("set_control_source", src))
        return _Err()

    def start(self):
        self.bus.calls.append(("start",))

    def stop(self):
        self.bus.calls.append(("stop",))

    def set_joint_position(self, rad, interpolate):
        if self.bus.fail_command:
            return _Err(7, "busy")
        self.bus.sent.append(list(rad))
        self.deg = np.rad2deg(np.asarray(rad, dtype=float))
        return _Err()

    def get_joint_position_degree(self):
        return _Err(), list(self.deg)


class _Info:
    def __init__(self, sn, side, kind):
        self.sn, self.hand_side, self.device_type = sn, side, kind


class Bus:
    def __init__(self, hands=(("SN-R", "right"),), fail_command=False):
        self.calls, self.sent, self.fail_command = [], [], fail_command
        self.hands = {}
        self._wanted = list(hands)


def install(monkeypatch, bus):
    """Put a fake ``sharpa`` module in ``sys.modules``; ``bus`` records what the driver does."""
    mod = types.ModuleType("sharpa")
    mod.HandSide = types.SimpleNamespace(LEFT="L", RIGHT="R")
    mod.DeviceType = types.SimpleNamespace(HAND="hand")
    mod.ControlMode = types.SimpleNamespace(POSITION="position")
    mod.ControlSource = types.SimpleNamespace(SDK="sdk")
    side = {"left": "L", "right": "R"}

    class Manager:
        _inst = None

        @classmethod
        def get_instance(cls):
            if cls._inst is None:
                cls._inst = cls()
            return cls._inst

        def get_all_devices(self):
            return [_Info(sn, side[s], "hand") for sn, s in bus._wanted]

        def connect(self, sn):
            s = dict(bus._wanted)[sn]
            bus.hands[sn] = _Hand(bus, side[s])
            return bus.hands[sn]

        def disconnect_all(self):
            bus.calls.append(("disconnect_all",))

    mod.SharpaWaveManager = Manager
    monkeypatch.setitem(sys.modules, "sharpa", mod)
    monkeypatch.setattr(wave, "_connected", 0)
    return mod
