"""Fake ``reachy_mini``: a ``ReachyMini`` that answers like the daemon's client.

Models what the driver calls on reachy_mini 1.16: ``get_current_joint_positions``
(head ``[yaw_body, stewart_1..6]``, antennas ``[right, left]``, SDK sign),
``_set_joint_positions``, ``enable_motors`` and ``client.get_status`` /
``client.disconnect``. A joint command sets the joints straight to the target.
Every command is recorded (``Mini.calls``).
"""

from __future__ import annotations

import sys
import types
from types import SimpleNamespace as NS

COMMANDS = ("_set_joint_positions", "enable_motors", "disable_motors", "set_target",
            "goto_target", "wake_up", "goto_sleep")


class Mini:
    """The robot's state (SDK order and sign) and the commands it got."""

    def __init__(self):
        self.head = [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7]
        self.antennas = [-0.1745, 0.1745]            # the SDK's INIT pose
        self.reads_before_data = 0                   # get_current_joints asserts this many times
        self.fail_connect = False
        self.status = NS(state=NS(value="running"), error=None,
                         backend_status=NS(motor_control_mode=NS(value="disabled"), error=None))
        self.calls = []
        self.init_kwargs = []
        self.disconnected = 0

    def commands(self):
        return [c for c in self.calls if c[0] in COMMANDS]


def install(monkeypatch) -> Mini:
    mini = Mini()

    class _Client:
        def get_status(self, wait=True, timeout=5.0):
            return mini.status

        def disconnect(self):
            mini.disconnected += 1

    class ReachyMini:  # reachy_mini's name
        def __init__(self, robot_name="reachy_mini", host="reachy-mini.local", port=8000,
                     connection_mode="auto", spawn_daemon=False, use_sim=False, timeout=5.0,
                     automatic_body_yaw=True, log_level="INFO", media_backend="default",
                     localhost_only=None):
            mini.init_kwargs.append(dict(robot_name=robot_name, host=host, port=port,
                                         connection_mode=connection_mode,
                                         media_backend=media_backend))
            if mini.fail_connect:
                raise ConnectionError("Could not connect to the daemon")
            self.client = _Client()

        def get_current_joint_positions(self):
            if mini.reads_before_data > 0:
                mini.reads_before_data -= 1
                raise AssertionError("No joint positions received yet.")
            return list(mini.head), list(mini.antennas)

        def _set_joint_positions(self, head_joint_positions=None, antennas_joint_positions=None):
            assert len(head_joint_positions) == 7 and len(antennas_joint_positions) == 2
            assert all(isinstance(v, float) for v in head_joint_positions + antennas_joint_positions)
            mini.calls.append(("_set_joint_positions",
                               (list(head_joint_positions), list(antennas_joint_positions))))
            mini.head, mini.antennas = list(head_joint_positions), list(antennas_joint_positions)

        def enable_motors(self, ids=None):
            mini.calls.append(("enable_motors", (ids,)))
            mini.status.backend_status.motor_control_mode = NS(value="enabled")

        def disable_motors(self, ids=None):
            mini.calls.append(("disable_motors", (ids,)))

    mod = types.ModuleType("reachy_mini")
    mod.ReachyMini = ReachyMini
    monkeypatch.setitem(sys.modules, "reachy_mini", mod)
    return mini
