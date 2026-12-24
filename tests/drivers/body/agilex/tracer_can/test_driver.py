"""Unit tests for ``agilex_tracer_can`` (AgileX CAN Protocol V2)."""

from __future__ import annotations

import math
import time

import numpy as np
import pytest

from hirobot import Action, ControlMode, RobotFaultError, get_body
from hirobot.core.embodiment import Embodiment
from hirobot.drivers.body.agilex.tracer_can.driver import (
    CAN_ID_CTRL_MODE_CFG,
    CAN_ID_MOTION_CMD,
    CTRL_MODE_CAN,
    encode_ctrl_mode,
    encode_motion_command,
)
from tests.drivers.body.agilex.tracer_can import fake_sdk


def _base_embodiment() -> Embodiment:
    return Embodiment(name="agilex-tracer", control_hz=50, floating_base=True, joints=[])


def _make(**kwargs):
    return get_body("agilex_tracer_can")(_base_embodiment(), **kwargs)


def test_connect_and_read_sends_zero_can_frames(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(can="can0", command_timeout_s=None)
    robot.connect()
    try:
        obs = robot.get_observation()
        assert obs.joint_pos.shape == (0,)
        assert obs.joint_vel.shape == (0,)
        assert obs.base_frame == "odom"
        assert "odom" in obs.stamps and "body" in obs.stamps
        assert state.tx == []
        assert state.buses[0].channel == "can0"
        assert state.buses[0].bitrate == 500000
    finally:
        robot.disconnect()
    assert state.tx == []
    assert state.shutdowns == 1


def test_connect_times_out_without_feedback(monkeypatch):
    fake_sdk.install(monkeypatch, seed_feedback=False)
    robot = _make(feedback_timeout_s=0.08)
    with pytest.raises(ConnectionError, match="no AgileX Tracer CAN feedback"):
        robot.connect()


def test_decodes_status_actuators_odometry_and_integrates_pose(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(command_timeout_s=None)
    robot.connect()
    try:
        state.push(fake_sdk.pack_system_state(vehicle_state=0, control_mode=1, battery_v=26.3, error_code=0))
        state.push(fake_sdk.pack_actuator_hs(0, rpm=120, current_a=2.5, pulse=1000))
        state.push(fake_sdk.pack_actuator_hs(1, rpm=-120, current_a=2.7, pulse=-1000))
        state.push(fake_sdk.pack_actuator_ls(0, voltage_v=26.3, drv_temp=37, mot_temp=31))
        state.push(fake_sdk.pack_actuator_ls(1, voltage_v=26.3, drv_temp=39, mot_temp=32))
        state.push(fake_sdk.pack_odometry(left_mm=450, right_mm=455))
        state.push(fake_sdk.pack_bms_basic(soc=11, soh=99, voltage_v=25.79, current_a=-0.6, temp_c=25.7))
        # Drive forward at 0.5 m/s for ~0.06 s, then yaw at 1.0 rad/s
        state.push(fake_sdk.pack_motion_state(0.5, 0.0))
        time.sleep(0.06)
        state.push(fake_sdk.pack_motion_state(0.5, 1.0))
        time.sleep(0.06)
        state.push(fake_sdk.pack_motion_state(0.0, 0.0))
        time.sleep(0.04)

        obs = robot.get_observation()
        assert obs.base_position[0] > 0.02
        qx, qy, qz, qw = obs.base_orientation
        assert qx == 0.0 and qy == 0.0
        yaw = 2.0 * math.atan2(qz, qw)
        assert yaw > 0.02

        status = robot.get_status()
        assert status.battery is not None
        assert status.battery.voltage == pytest.approx(25.79)
        assert status.battery.soc == pytest.approx(11.0)
        assert status.battery.health == pytest.approx(99.0)
        assert status.battery.current == pytest.approx(-0.6)
        assert status.battery.temperature == pytest.approx(25.7)
        assert status.board_temperature == {
            "right_wheel_driver": 37.0,
            "left_wheel_driver": 39.0,
        }
        assert status.extra["right_rpm"] == 120
        assert status.extra["left_rpm"] == -120
        assert status.extra["left_odom_mm"] == 450
        assert status.extra["right_odom_mm"] == 455
    finally:
        robot.disconnect()


def test_motion_command_enables_can_mode_once_and_encodes_v2_frames(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(command_timeout_s=None)
    robot.connect()
    try:
        robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.25, 0.0, -0.5])))
        robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.1, 0.0, 0.2])))
        mode_frames = [f for f in state.tx if f[0] == CAN_ID_CTRL_MODE_CFG]
        assert mode_frames == [(CAN_ID_CTRL_MODE_CFG, encode_ctrl_mode(CTRL_MODE_CAN))]
        assert state.motion_cmds() == [(0.25, -0.5), (0.1, 0.2)]
        assert state.tx[1] == (CAN_ID_MOTION_CMD, encode_motion_command(0.25, -0.5))

        robot.hold()
        assert state.motion_cmds()[-1] == (0.0, 0.0)
    finally:
        robot.disconnect()
    # disconnect() sends a final zero-velocity stop frame after commands were issued
    assert state.motion_cmds()[-1] == (0.0, 0.0)


def test_rejects_sideways_velocity_and_speed_limits(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(max_linear_vel=0.5, max_angular_vel=0.8, command_timeout_s=None)
    robot.connect()
    try:
        with pytest.raises(ValueError, match="differential-drive"):
            robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.0, 0.1, 0.0])))
        with pytest.raises(ValueError, match="max_linear_vel"):
            robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.6, 0.0, 0.0])))
        with pytest.raises(ValueError, match="max_angular_vel"):
            robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.0, 0.0, 0.9])))
        assert state.tx == []
    finally:
        robot.disconnect()


def test_read_only_refuses_commands(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(read_only=True, command_timeout_s=None)
    robot.connect()
    try:
        assert robot.get_observation().base_frame == "odom"
        with pytest.raises(RuntimeError, match="read_only"):
            robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3)))
        robot.hold()
        assert state.tx == []
    finally:
        robot.disconnect()
    assert state.tx == []


def test_watchdog_and_estop_send_zero_velocity(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    robot = _make(command_timeout_s=0.05)
    robot.connect()
    try:
        robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.3, 0.0, 0.1])))
        time.sleep(0.25)
        assert robot._watchdog.timeouts >= 1
        assert state.motion_cmds()[-1] == (0.0, 0.0)

        robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.2, 0.0, 0.0])))
        robot.estop()
        assert robot.fault is not None
        assert state.motion_cmds()[-1] == (0.0, 0.0)
        with pytest.raises(RobotFaultError):
            robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3)))
        robot.reset()
        assert robot.fault is None
    finally:
        robot.disconnect()


def test_bad_constructor_arguments():
    arm_emb = Embodiment(name="arm", floating_base=False, joints=[{"name": "j1"}])
    with pytest.raises(ValueError, match="floating mobile base with 0 joints"):
        get_body("agilex_tracer_can")(arm_emb)
    with pytest.raises(ValueError, match="bitrate"):
        _make(bitrate=0)
    with pytest.raises(ValueError, match="max_linear_vel"):
        _make(max_linear_vel=0.0)
    with pytest.raises(ValueError, match="max_angular_vel"):
        _make(max_angular_vel=-1.0)
    with pytest.raises(ValueError, match="feedback_timeout_s"):
        _make(feedback_timeout_s=0.0)


def test_agilex_aloha_toy_assembly_drives_base_and_arms():
    from hirobot import make_robot

    robot = make_robot("robots/agilex_aloha")
    assert robot.embodiment.floating_base
    assert robot.embodiment.num_dofs == 12
    robot.connect()
    try:
        robot.reset()
        robot.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([0.5, 0.0, 0.0])))
        obs = robot.get_observation()
        assert obs.base_position[0] > 0.0
        assert obs.base_frame == "odom"
    finally:
        robot.disconnect()


def test_agilex_aloha_three_driver_assembly_and_estop(monkeypatch):
    from hirobot import SafetyError, make_robot
    from tests.drivers.body.agilex.pyagxarm import fake_sdk as arm_fake

    monkeypatch.setattr(
        "hirobot.drivers.body.agilex.pyagxarm.driver.require_sdk",
        lambda *a, **k: {},
    )
    base_state = fake_sdk.install(monkeypatch)
    base_state.push(fake_sdk.pack_actuator_ls(0, 26.5, 29, 31))
    base_state.push(fake_sdk.pack_actuator_ls(1, 26.5, 30, 32))
    arm_state = arm_fake.install(monkeypatch)
    q_left_init = [0.1, 0.2, -0.2, 0.05, 0.1, -0.1]
    q_right_init = [-0.15, 0.35, -0.45, -0.05, 0.2, 0.15]
    arm_state.channel_joint_angles["can_left"] = list(q_left_init)
    arm_state.channel_joint_angles["can_right"] = list(q_right_init)
    arm_state.channel_gripper_m["can_left"] = 0.021
    arm_state.channel_gripper_m["can_right"] = 0.049

    robot = make_robot(
        "robots/agilex_aloha",
        overrides={
            "base": {"driver": {"type": "agilex_tracer_can", "can": "can0", "bitrate": 500000}},
            "left/body": {"driver": {"type": "agilex_pyagxarm", "robot": "piper", "can": "can_left"}},
            "right/body": {"driver": {"type": "agilex_pyagxarm", "robot": "piper", "can": "can_right"}},
            "front": {"driver": None},
            "left/wrist": {"driver": None},
            "right/wrist": {"driver": None},
        },
    )
    robot.connect()
    try:
        deadline = time.monotonic() + 1.0
        status = robot.get_status()
        while "left_wheel_driver" not in status.board_temperature and time.monotonic() < deadline:
            time.sleep(0.01)
            status = robot.get_status()
        obs = robot.get_observation()
        assert obs.joint_pos.shape == (12,)
        assert np.allclose(obs.joint_pos[:6], q_left_init)
        assert np.allclose(obs.joint_pos[6:], q_right_init)
        assert obs.base_frame == "odom"
        assert status.battery is not None
        assert "left_wheel_driver" in status.board_temperature
        assert "left/joint1_driver" in status.board_temperature
        assert "right/joint1_driver" in status.board_temperature
        assert base_state.tx == []
        assert arm_state.commands() == []

        # SafetyGate rejects out-of-limit arm target before touching any bus.
        with pytest.raises(SafetyError, match="joint_limit"):
            robot.send_action(
                Action(
                    parts={
                        "base": Action(
                            mode=ControlMode.BASE_VELOCITY,
                            base_velocity=np.array([-0.08, 0.0, 0.0]),
                        ),
                        "left": Action(
                            mode=ControlMode.POSITION,
                            joint_target=np.array([0.0, -0.5, 0.0, 0.0, 0.0, 0.0]),
                        ),
                    }
                )
            )
        assert base_state.tx == []
        assert arm_state.commands() == []

        # Simultaneous base + distinct left/right arm & gripper commands reach each channel accurately.
        q_left_cmd = np.array([0.15, 0.45, -0.35, 0.1, 0.2, -0.15])
        q_right_cmd = np.array([-0.25, 0.65, -0.75, -0.1, 0.3, 0.25])
        robot.send_action(
            Action(
                parts={
                    "base": Action(
                        mode=ControlMode.BASE_VELOCITY,
                        base_velocity=np.array([-0.08, 0.0, 0.1]),
                    ),
                    "left": Action(
                        mode=ControlMode.POSITION,
                        joint_target=q_left_cmd,
                        gripper={"ee": 0.3},
                    ),
                    "right": Action(
                        mode=ControlMode.POSITION,
                        joint_target=q_right_cmd,
                        gripper={"ee": 0.8},
                    ),
                }
            )
        )
        assert base_state.motion_cmds()[-1] == (pytest.approx(-0.08), pytest.approx(0.1))
        assert arm_state.commands_for("can_left") == [
            ("set_speed_percent", (30,)),
            ("move_j", tuple(float(v) for v in q_left_cmd)),
            ("move_gripper_m", (pytest.approx(0.021), 1.0)),
        ]
        assert arm_state.commands_for("can_right") == [
            ("set_speed_percent", (30,)),
            ("move_j", tuple(float(v) for v in q_right_cmd)),
            ("move_gripper_m", (pytest.approx(0.056), 1.0)),
        ]

        # Whole-robot estop halts base and holds each arm at its own current pose.
        robot.estop()
        assert base_state.motion_cmds()[-1] == (0.0, 0.0)
        assert arm_state.commands_for("can_left")[-1] == (
            "move_j",
            tuple(float(v) for v in q_left_cmd),
        )
        assert arm_state.commands_for("can_right")[-1] == (
            "move_j",
            tuple(float(v) for v in q_right_cmd),
        )
        with pytest.raises(RobotFaultError):
            robot.send_action(
                Action(parts={"base": Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3))})
            )
        robot.reset()
        assert robot.fault is None
    finally:
        robot.disconnect()
