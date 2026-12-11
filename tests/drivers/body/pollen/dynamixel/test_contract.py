"""``pollen_dynamixel`` passes the body contract against a fake dynamixel_sdk."""

import math

import numpy as np
import pytest

from hirobot import Action, ControlMode, get_body, load_embodiment
from hirobot.drivers.body.pollen.dynamixel.driver import decode_imu
from tests.drivers.body.pollen.dynamixel import fake_sdk
from tests.drivers.contract import check_robot

HOME = [0.0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0.0, 0.0, 0.0,
        0.0, 0.0873, 0.4579, 0.0049, -0.4530]


@pytest.fixture(autouse=True)
def _sdk_found(monkeypatch):
    # The fake has no package metadata; skip the manifest version check.
    monkeypatch.setattr("hirobot.drivers.body.pollen.dynamixel.driver.require_sdk",
                        lambda *a, **k: {})


def _robot(**kw):
    return get_body("pollen_dynamixel")(load_embodiment("body/pollen/microduck"), **kw)


def test_contract(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    check_robot("pollen_dynamixel", _robot, lambda: bus.goal_syncs)
    assert bus.ports[0] == "/dev/ttyS2"


def test_connect_sends_nothing(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot(port="/dev/ttyUSB0")
    robot.connect()
    robot.get_observation()
    robot.get_status()
    robot.disconnect()
    assert bus.writes == []
    assert bus.ports == ["/dev/ttyUSB0"] and bus.closed == 1


def test_connect_without_devices_raises(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    bus.present = False
    with pytest.raises(ConnectionError, match="no answer from device"):
        _robot(feedback_timeout_s=0.05).connect()
    assert bus.closed == 1


def test_observation_units(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    bus.velocity[22] = 10
    robot = _robot()
    robot.connect()
    obs = robot.get_observation()
    expected = [(fake_sdk.START_POS[i] - 2048) * 2 * np.pi / 4096 for i in fake_sdk.IDS]
    assert np.allclose(obs.joint_pos, expected)
    assert obs.joint_vel[2] == pytest.approx(10 * 0.229 * 2 * np.pi / 60)
    # IMU not fused yet (all-zero quaternion): no orientation, flagged.
    assert obs.base_orientation is None and obs.extra["imu_ready"] is False
    status = robot.get_status()
    assert status.joint_temperature.tolist() == [36.0] * 15
    assert status.extra["voltage_v"] == pytest.approx(7.8)
    assert status.extra["enabled"] == [False] * 15
    robot.disconnect()


def test_first_command_sets_gains_then_holds_then_torques(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot(position_p_gain=150)
    robot.connect()
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.array(HOME)))
    sid = 20
    mine = [(a, v) for s, a, v in bus.writes if s == sid]
    # mode, P, I, D, hold-at-present goal, torque on, then the commanded goal.
    assert mine == [(11, 3), (84, 150), (82, 0), (80, 0), (116, fake_sdk.START_POS[sid]),
                    (64, 1), (116, 2048)]
    assert bus.pos[22] == 2048 + round(-0.4579 * 4096 / (2 * np.pi))
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.array(HOME)))
    assert sum(1 for _, a, _ in bus.writes if a == 64) == 15     # torque enabled once
    robot.disconnect()


def test_estop_holds_present_and_leaves_limp_robot_limp(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    robot.estop()
    assert bus.writes == []
    robot.reset()
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.array(HOME)))
    before = dict(bus.pos)
    robot.estop()
    assert {s: v for s, a, v in bus.writes[-15:]} == {s: before[s] for s in fake_sdk.IDS}
    robot.disconnect()


def test_imu_upright_zero3_mount(monkeypatch):
    # On the zero3 the board stands on edge, mount +90 deg about y. The trunk is
    # q_board * mount^-1 (duck-control's SflpDecoder), so an upright trunk reads
    # q_board = mount on the board.
    bus = fake_sdk.install(monkeypatch)
    bus.quat_xyz = (0.0, math.sqrt(0.5), 0.0)
    bus.gyro = (0, 0, 1000)                         # sensor z -> trunk x under the mount
    robot = _robot()
    robot.connect()
    obs = robot.get_observation()
    assert np.allclose(np.abs(obs.base_orientation), [0, 0, 0, 1], atol=1e-3)
    assert obs.base_angular_velocity == pytest.approx(
        [1000 * 0.0175 * math.pi / 180, 0, 0], abs=1e-6)
    robot.disconnect()


def test_decode_imu_rejects_bad_quaternions():
    import struct
    mount = (1.0, 0.0, 0.0, 0.0)
    assert decode_imu(bytes(12), mount)[1] is None
    assert decode_imu(struct.pack("<3h3e", 0, 0, 0, 0.9, 0.9, 0.0), mount)[1] is None
    _, q = decode_imu(struct.pack("<3h3e", 0, 0, 0, 0.0, 0.0, 0.5), mount)
    assert q == pytest.approx([math.sqrt(0.75), 0, 0, 0.5], abs=1e-3)


def test_wrong_embodiment_size_raises():
    emb = load_embodiment("body/trossen/wx250s")
    with pytest.raises(ValueError, match="drives 15 joints"):
        get_body("pollen_dynamixel")(emb)
