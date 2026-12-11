"""``pollen_reachy_mini_sdk`` passes the body contract against a fake reachy_mini."""

import numpy as np
import pytest

from hirobot import Action, ControlMode, get_body, load_embodiment
from hirobot.drivers.body.pollen.reachy_mini_sdk import driver as reachy_driver
from tests.drivers.body.pollen.reachy_mini_sdk import fake_sdk
from tests.drivers.contract import check_robot


@pytest.fixture(autouse=True)
def _sdk_found(monkeypatch):
    # The fake has no package metadata; skip the manifest version check.
    monkeypatch.setattr(reachy_driver, "require_sdk", lambda *a, **k: {})


def _robot(**kw):
    return get_body("pollen_reachy_mini_sdk")(load_embodiment("body/pollen/reachy_mini"), **kw)


def test_contract(monkeypatch):
    mini = fake_sdk.install(monkeypatch)
    check_robot("pollen_reachy_mini_sdk", _robot, lambda: len(mini.commands()))


def test_connect_sends_nothing_and_skips_media(monkeypatch):
    mini = fake_sdk.install(monkeypatch)
    robot = _robot(host="10.0.0.5", port=8001, connection_mode="network")
    robot.connect()
    robot.get_observation()
    robot.get_status()
    robot.disconnect()
    assert mini.commands() == []
    assert mini.init_kwargs == [dict(robot_name="reachy_mini", host="10.0.0.5", port=8001,
                                     connection_mode="network", media_backend="no_media")]
    assert mini.disconnected == 1


def test_connect_waits_for_first_joint_reading(monkeypatch):
    mini = fake_sdk.install(monkeypatch)
    mini.reads_before_data = 3
    robot = _robot()
    robot.connect()
    assert robot.get_observation().joint_pos.shape == (9,)
    robot.disconnect()


def test_connect_errors(monkeypatch):
    mini = fake_sdk.install(monkeypatch)
    mini.fail_connect = True
    with pytest.raises(ConnectionError, match="reachy-mini-daemon running"):
        _robot().connect()
    mini.fail_connect = False
    mini.reads_before_data = 10 ** 6
    with pytest.raises(ConnectionError, match="no joint positions"):
        _robot(timeout_s=0.05).connect()
    assert mini.disconnected == 1


def test_order_and_antenna_sign(monkeypatch):
    # Embodiment order = SDK order; antennas negated both ways (the MJCF's sign).
    mini = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    obs = robot.get_observation()
    assert np.allclose(obs.joint_pos, [0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7, 0.1745, -0.1745])
    q = np.array([0.3, 0.2, -0.2, 0.2, -0.2, 0.2, -0.2, 3.05, -3.05])
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q))
    assert mini.commands() == [
        ("enable_motors", (None,)),
        ("_set_joint_positions", ([0.3, 0.2, -0.2, 0.2, -0.2, 0.2, -0.2], [-3.05, 3.05])),
    ]
    assert mini.antennas == [-3.05, 3.05]  # the SDK's sleep pose
    assert np.allclose(robot.get_observation().joint_pos, q)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q))
    assert [c[0] for c in mini.commands()].count("enable_motors") == 1
    robot.disconnect()


def test_status(monkeypatch):
    fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    st = robot.get_status()
    assert st.extra == {"daemon_state": "running", "motor_control_mode": "disabled"}
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(9)))
    assert robot.get_status().extra["motor_control_mode"] == "enabled"
    robot.disconnect()


def test_estop_holds_only_motors_it_enabled(monkeypatch):
    mini = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    robot.estop()
    assert mini.commands() == []  # motors off: estop does not switch them on
    robot.disconnect()

    mini = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(9)))
    mini.head = [0.05] * 7
    robot.estop()
    assert mini.commands()[-1] == ("_set_joint_positions", ([0.05] * 7, [0.0, 0.0]))
    assert "disable_motors" not in [c[0] for c in mini.commands()]
    robot.disconnect()


def test_refuses_unchecked_sdk_versions(monkeypatch):
    fake_sdk.install(monkeypatch)
    monkeypatch.setattr(reachy_driver, "require_sdk", lambda *a, **k: {"reachy-mini": "1.17.0"})
    with pytest.raises(ImportError, match="private ReachyMini._set_joint_positions"):
        _robot().connect()
    monkeypatch.setattr(reachy_driver, "require_sdk", lambda *a, **k: {"reachy-mini": "1.16.2"})
    _robot().connect()


def test_wrong_embodiment():
    with pytest.raises(ValueError, match="drives the joints"):
        get_body("pollen_reachy_mini_sdk")(load_embodiment("body/agilex/piper"))
