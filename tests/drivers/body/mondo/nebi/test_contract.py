"""``mondo_nebi`` passes the body contract against a fake ``nebi``, and maps base velocity to sticks."""

import math

import numpy as np
import pytest

from hirobot import Action, ControlMode, SafetyGate, get_body, load_embodiment
from tests.drivers.body.mondo.nebi import fake_sdk
from tests.drivers.contract import check_robot


def _robot(**kwargs):
    return get_body("mondo_nebi")(load_embodiment("body/mondo/beni_base"), **kwargs)


def test_contract(monkeypatch):
    beni = fake_sdk.install(monkeypatch)
    check_robot("mondo_nebi", _robot, lambda: len(beni.sticks()))


def _send(robot, vx, vy=0.0, wz=0.0):
    robot.send_action(Action(mode=ControlMode.BASE_VELOCITY,
                             base_velocity=np.array([vx, vy, wz], float)))


def test_base_velocity_to_sticks(monkeypatch):
    beni = fake_sdk.install(monkeypatch)
    beni.params["md_function.max_speed"] = 1.0
    robot = _robot(command_timeout_s=None)
    robot.connect()
    try:
        assert ("connect", False) in beni.calls  # no video stream
        _send(robot, 0.5, wz=math.radians(45))
        # ly = vx / max_speed; rx = -wz / max_yaw_rate (left turn is stick left).
        assert beni.sticks()[-1] == ("set_axes", {"ly": 0.5, "rx": -0.5, "lx": 0.0})
        _send(robot, 3.0)  # past full stick: clipped to 1
        assert beni.sticks()[-1][1]["ly"] == 1.0
        with pytest.raises(ValueError, match="sideways"):
            _send(robot, 0.0, vy=0.2)
        beni.telemetry.robot_state, beni.telemetry.posture_name = 0, "FOLDED"
        with pytest.raises(ValueError, match="stand it up"):
            _send(robot, 0.2)
        _send(robot, 0.0)  # standing still is fine while folded
        robot.hold()
        assert beni.sticks()[-1] == ("set_axes", {"ly": 0.0, "rx": -0.0, "lx": 0.0})
    finally:
        robot.disconnect()
    assert beni.calls[-2:] == [("neutral",), ("close",)]


def test_reading(monkeypatch):
    beni = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    try:
        beni.telemetry.velocity_mps = 0.3
        obs = robot.get_observation()
        assert obs.joint_pos.shape == (0,) and obs.base_frame is None
        assert np.allclose(obs.base_linear_velocity, [0.3, 0, 0])
        # pitch 2 deg nose down (about +y), roll -1 deg: no yaw.
        x, y, z, w = obs.base_orientation
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(2 * (w * y - z * x))
        assert math.isclose(math.degrees(roll), -1.0, abs_tol=1e-6)
        assert math.isclose(math.degrees(pitch), 2.0, abs_tol=1e-6)
        assert math.isclose(obs.extra["gimbal_pitch"], math.radians(10))
        assert obs.extra["body_height"] == 0.11 and obs.extra["posture"] == "BALANCING"
        seq = obs.stamps["body"].seq
        assert robot.get_observation().stamps["body"].seq == seq  # no new status: same reading
        beni.telemetry.robot_state_ts += 0.02
        assert robot.get_observation().stamps["body"].seq == seq + 1
        status = robot.get_status()
        assert status.battery.soc == 80 and status.extra["posture"] == "BALANCING"
    finally:
        robot.disconnect()


def test_estop_and_watchdog(monkeypatch):
    import time

    beni = fake_sdk.install(monkeypatch)
    robot = _robot(command_timeout_s=0.05)
    robot.connect()
    try:
        _send(robot, 0.4)
        time.sleep(0.3)
        assert robot._watchdog.timeouts == 1 and beni.sticks()[-1] == ("neutral",)
        robot.estop()
        assert ("emergency_stop",) in beni.calls
    finally:
        robot.disconnect()


def test_refuses_a_body_with_joints():
    with pytest.raises(ValueError, match="no joints"):
        get_body("mondo_nebi")(load_embodiment("body/mondo/beni"))


def test_gate_clamps_base_velocity():
    gate = SafetyGate(max_base_velocity=[0.5, 0, 1.0])
    verdict = gate.check(Action(mode=ControlMode.BASE_VELOCITY,
                                base_velocity=np.array([2.0, 0.3, -3.0])))
    assert verdict.allowed and np.allclose(verdict.action.base_velocity, [0.5, 0, -1.0])
    assert not gate.check(Action(mode=ControlMode.BASE_VELOCITY,
                                 base_velocity=np.zeros(2))).allowed
    with pytest.raises(ValueError, match="max_base_velocity"):
        SafetyGate(max_base_velocity=[1.0, -1.0, 0.0])
