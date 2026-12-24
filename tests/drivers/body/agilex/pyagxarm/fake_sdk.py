"""Fake ``pyAgxArm``: config factory, arm driver and ``agx_gripper`` effector.

Models the SI-unit getters the driver reads (joint angles, motor states,
driver states, flange pose, arm status, gripper status) and records every
mutating command in ``Arm.calls``. A joint move updates ``Arm.joint_angles``
directly to the target.
"""

from __future__ import annotations

import math
import sys
import time
import types
from types import SimpleNamespace as NS

COMMANDS = (
    "enable",
    "disable",
    "electronic_emergency_stop",
    "reset",
    "set_speed_percent",
    "set_motion_mode",
    "move_j",
    "move_js",
    "move_p",
    "move_gripper_m",
    "move_gripper_deg",
)

_MODEL_DOFS = {
    "piper": 6,
    "piper_h": 6,
    "piper_l": 6,
    "piper_x": 6,
    "nero": 7,
}

_AUTO_TS = object()


class Arm:
    """Simulated arm state in SI units and recorded SDK interactions."""

    def __init__(self, num_dofs: int = 6):
        self.num_dofs = num_dofs
        self.joint_angles = [math.radians(-0.116), math.radians(0.12)] + [0.0] * (num_dofs - 2)
        self.motor_vel = [0.1 * (i + 1) for i in range(num_dofs)]
        self.motor_torque = [0.25 * (i + 1) for i in range(num_dofs)]
        self.flange_pose = [
            0.056316,
            -0.000114,
            0.213148,
            0.0,
            math.radians(85.12),
            math.radians(-0.116),
        ]
        self.gripper_m = 0.0602
        self.gripper_force_n = 0.2
        self.voltage_v = 23.4
        self.motor_temp = 33.0
        self.foc_temp = 39.0
        self.enabled = [True] * num_dofs
        self.err_code = 0
        self.fps = 200.0

        self.feedback = True
        self.joint_timestamp = _AUTO_TS
        self._auto_ts_value = time.time()
        self.frame_timestamps = {}
        self.frame_overrides = {}
        self.missing_frames = set()
        self.expose_parser = True
        self.on_get_joint_angles = None
        self.move_j_error = None
        self.motor_feedback = True
        self.channel_joint_angles = {}
        self.channel_gripper_m = {}
        self.channel_calls = {}
        self.driver_feedback = True
        self.flange_feedback = True
        self.arm_status_feedback = True
        self.gripper_feedback = True

        self.configs = []
        self.effectors = []
        self.connect_kwargs = []
        self.calls = []
        self.disconnected = 0

    def commands(self):
        return [c for c in self.calls if c[0] in COMMANDS]

    def commands_for(self, channel: str):
        return [c for c in self.channel_calls.get(channel, []) if c[0] in COMMANDS]

    def _record(self, channel: str, name: str, args) -> None:
        entry = (name, args)
        self.calls.append(entry)
        self.channel_calls.setdefault(channel, []).append(entry)

    def _angles_for(self, channel: str):
        return self.channel_joint_angles.get(channel, self.joint_angles)

    def _set_angles_for(self, channel: str, values) -> None:
        if channel in self.channel_joint_angles:
            self.channel_joint_angles[channel] = values
        else:
            self.joint_angles = values

    def _gripper_for(self, channel: str) -> float:
        return self.channel_gripper_m.get(channel, self.gripper_m)

    def _set_gripper_for(self, channel: str, value: float) -> None:
        if channel in self.channel_gripper_m:
            self.channel_gripper_m[channel] = value
        else:
            self.gripper_m = value

    def auto_timestamp(self) -> float:
        now = time.time()
        if now - self._auto_ts_value > 0.05:
            self._auto_ts_value = now
        return self._auto_ts_value


def install(monkeypatch, num_dofs: int = 6) -> Arm:
    arm = Arm(num_dofs=num_dofs)

    def create_agx_arm_config(robot, comm="can", firmeware_version="default", **kwargs):
        cfg = {
            "robot": robot,
            "comm": {"type": comm, "can": dict(kwargs)},
            "firmeware_version": firmeware_version,
        }
        arm.configs.append(cfg)
        return cfg

    class FakeGripper:
        def __init__(self, channel: str):
            self._channel = channel

        def get_gripper_status(self):
            if not arm.gripper_feedback:
                return None
            return NS(
                timestamp=1.0,
                hz=100.0,
                msg=NS(
                    value=arm._gripper_for(self._channel),
                    force=arm.gripper_force_n,
                    mode="width",
                    foc_status=NS(driver_enable_status=True),
                ),
            )

        def move_gripper_m(self, value=0.0, force=1.0):
            arm._record(self._channel, "move_gripper_m", (float(value), float(force)))
            arm._set_gripper_for(self._channel, float(value))

    class FakeParser:
        """Mirrors ``pyAgxArm``'s per-CAN-frame parser cache (``joint_12``, etc.)."""

        def __init__(self, num_dofs: int, channel: str):
            self._num_dofs = num_dofs
            self._channel = channel

        def _frame(self, name: str, indices):
            if name in arm.frame_overrides:
                return arm.frame_overrides[name]
            if not arm.feedback or name in arm.missing_frames:
                return None
            if name in arm.frame_timestamps:
                ts = arm.frame_timestamps[name]
            elif arm.joint_timestamp is _AUTO_TS:
                ts = arm.auto_timestamp()
            else:
                ts = arm.joint_timestamp
            vals = {}
            angles = arm._angles_for(self._channel)
            if isinstance(angles, list):
                for idx in indices:
                    if idx < len(angles):
                        vals[f"joint_{idx + 1}"] = angles[idx]
            return NS(timestamp=ts, hz=arm.fps, msg=NS(**vals))

        @property
        def joint_12(self):
            return self._frame("joint_12", (0, 1))

        @property
        def joint_34(self):
            return self._frame("joint_34", (2, 3))

        @property
        def joint_56(self):
            return self._frame("joint_56", (4, 5))

        @property
        def joint_7(self):
            if self._num_dofs < 7:
                return None
            return self._frame("joint_7", (6,))

    class FakeArmDriver:
        OPTIONS = NS(EFFECTOR=NS(AGX_GRIPPER="agx_gripper"))

        def __init__(self, config):
            self._config = config
            robot = config["robot"]
            self._channel = config["comm"]["can"].get("channel", "can0")
            self.joint_nums = _MODEL_DOFS.get(robot, arm.num_dofs)
            self._parser_obj = FakeParser(self.joint_nums, self._channel)
            if arm.expose_parser:
                self._parser = self._parser_obj

        def init_effector(self, effector):
            arm.effectors.append(effector)
            if str(effector).strip().lower() != "agx_gripper":
                raise ValueError(f"Unsupported effector kind: {effector}")
            return FakeGripper(self._channel)

        def connect(self, start_read_thread=True):
            arm.connect_kwargs.append({"start_read_thread": start_read_thread})

        def disconnect(self, join_timeout=1.0):
            arm.disconnected += 1

        def get_fps(self):
            return arm.fps

        def get_joint_angles(self):
            if not arm.feedback:
                return None
            # Faithfully mirror pyAgxArm@d90e234: missing sub-frames stay at 0.0
            # and the combined timestamp takes only the last non-None sub-frame.
            frame_names = (
                ("joint_12", "joint_34", "joint_56", "joint_7")
                if self.joint_nums == 7
                else ("joint_12", "joint_34", "joint_56")
            )
            last_frame = None
            for name in frame_names:
                frame = getattr(self._parser_obj, name, None)
                if frame is not None:
                    last_frame = frame
            if last_frame is None:
                return None
            ts = last_frame.timestamp
            angles = arm._angles_for(self._channel)
            if isinstance(angles, list):
                msg = list(angles)
                for idx, name in (
                    (0, "joint_12"),
                    (1, "joint_12"),
                    (2, "joint_34"),
                    (3, "joint_34"),
                    (4, "joint_56"),
                    (5, "joint_56"),
                    (6, "joint_7"),
                ):
                    if idx < len(msg) and name in arm.missing_frames:
                        msg[idx] = 0.0
            else:
                msg = angles
            result = NS(timestamp=ts, hz=arm.fps, msg=msg)
            if arm.on_get_joint_angles is not None:
                arm.on_get_joint_angles(result)
            return result

        def get_flange_pose(self):
            if not arm.flange_feedback:
                return None
            return NS(timestamp=1.0, hz=arm.fps, msg=list(arm.flange_pose))

        def get_motor_states(self, joint_index):
            if not arm.motor_feedback:
                return None
            idx = joint_index - 1
            angles = arm._angles_for(self._channel)
            return NS(
                timestamp=1.0,
                hz=arm.fps,
                msg=NS(
                    position=angles[idx],
                    velocity=arm.motor_vel[idx],
                    current=0.5,
                    torque=arm.motor_torque[idx],
                ),
            )

        def get_driver_states(self, joint_index):
            if not arm.driver_feedback:
                return None
            idx = joint_index - 1
            return NS(
                timestamp=1.0,
                hz=20.0,
                msg=NS(
                    vol=arm.voltage_v,
                    foc_temp=arm.foc_temp,
                    motor_temp=arm.motor_temp,
                    bus_current=0.5,
                    foc_status=NS(driver_enable_status=arm.enabled[idx]),
                ),
            )

        def get_joints_enable_status_list(self):
            return list(arm.enabled)

        def get_arm_status(self):
            if not arm.arm_status_feedback:
                return None
            return NS(
                timestamp=1.0,
                hz=arm.fps,
                msg=NS(
                    ctrl_mode="CAN_CTRL",
                    arm_status="NORMAL",
                    mode_feedback="MOVE_J",
                    motion_status="REACH_TARGET_POS_SUCCESSFULLY",
                    err_code=arm.err_code,
                ),
            )

        def enable(self, joint_index=255):
            arm._record(self._channel, "enable", (joint_index,))
            if joint_index == 255:
                arm.enabled = [True] * len(arm.enabled)
            else:
                arm.enabled[joint_index - 1] = True
            return True

        def disable(self, joint_index=255):
            arm._record(self._channel, "disable", (joint_index,))
            if joint_index == 255:
                arm.enabled = [False] * len(arm.enabled)
            else:
                arm.enabled[joint_index - 1] = False
            return True

        def set_speed_percent(self, percent=100):
            arm._record(self._channel, "set_speed_percent", (percent,))

        def move_j(self, joints):
            if arm.move_j_error is not None:
                raise arm.move_j_error
            angles = arm._angles_for(self._channel)
            assert len(joints) == len(angles)
            arm._record(self._channel, "move_j", tuple(float(v) for v in joints))
            arm._set_angles_for(self._channel, [float(v) for v in joints])

        def electronic_emergency_stop(self):
            arm._record(self._channel, "electronic_emergency_stop", ())

        def reset(self):
            arm._record(self._channel, "reset", ())

    class AgxArmFactory:
        @classmethod
        def create_arm(cls, config, **kwargs):
            return FakeArmDriver(config)

    mod = types.ModuleType("pyAgxArm")
    mod.create_agx_arm_config = create_agx_arm_config
    mod.AgxArmFactory = AgxArmFactory
    monkeypatch.setitem(sys.modules, "pyAgxArm", mod)
    return arm
