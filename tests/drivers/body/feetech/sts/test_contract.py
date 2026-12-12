"""``feetech_sts`` passes the body contract against a fake scservo_sdk (SO-101 / SO-100)."""

import json
from pathlib import Path

import numpy as np
import pytest
import yaml

import hirobot
from hirobot import Action, ControlMode, get_body, load_embodiment
from hirobot.drivers.body.feetech.sts.driver import (decode_sign_magnitude,
                                                     encode_sign_magnitude)
from hirobot.loading.config import load_config
from tests.drivers.body.feetech.sts import fake_sdk
from tests.drivers.contract import check_robot

RAD = 2.0 * np.pi / 4096
ARM = (1, 2, 3, 4, 5)


@pytest.fixture(autouse=True)
def _sdk_found(monkeypatch):
    # The fake has no package metadata; skip the manifest version check.
    monkeypatch.setattr("hirobot.drivers.body.feetech.sts.driver.require_sdk",
                        lambda *a, **k: {})


def _driver_kwargs(body):
    """The body file's ``driver:`` section without its ``type``."""
    path = Path(hirobot.__file__).parent / "configs" / f"{body}.yaml"
    drv = dict(yaml.safe_load(path.read_text())["driver"])
    drv.pop("type")
    return drv


def _robot(body="body/robotstudio/so101", **kw):
    args = {**_driver_kwargs(body), **kw}
    return get_body("feetech_sts")(load_embodiment(body), **args)


def _mid(sid):
    _, lo, hi = fake_sdk.CALIBRATION[sid]
    return (lo + hi) / 2.0


def test_contract(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    check_robot("feetech_sts", _robot, lambda: len(fake_sdk.goal_writes(bus)))
    assert bus.ports[0] == "/dev/ttyACM0" and bus.protocols == [0]
    assert fake_sdk.eeprom_writes(bus) == []


def test_connect_sends_nothing(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot(port="/dev/ttyUSB1")
    robot.connect()
    robot.get_observation()
    robot.get_status()
    robot.disconnect()
    assert bus.writes == []                    # no torque, no goal while only reading
    assert bus.torque == {sid: 0 for sid in fake_sdk.START_POS}
    assert bus.ports == ["/dev/ttyUSB1"] and bus.closed == 1


def test_connect_without_servos_raises(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    bus.present = False
    robot = _robot(feedback_timeout_s=0.05)
    with pytest.raises(ConnectionError, match="no answer from servo"):
        robot.connect()
    assert bus.closed == 1


def test_an_uncalibrated_arm_is_refused(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    bus.cal = {sid: (0, 0, 4095) for sid in bus.cal}
    with pytest.raises(ConnectionError, match="not calibrated.*lerobot-calibrate"):
        _robot().connect()
    assert bus.closed == 1 and bus.writes == []


def test_observation_units_so101(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    bus.velocity[2] = -100
    robot = _robot()
    robot.connect()
    obs = robot.get_observation()
    # 0 rad is the middle of each servo's calibrated range (lerobot's 0).
    expected = [(fake_sdk.START_POS[i] - _mid(i)) * RAD for i in ARM]
    assert np.allclose(obs.joint_pos, expected)
    assert obs.joint_vel[1] == pytest.approx(-100 * RAD)
    _, lo, hi = fake_sdk.CALIBRATION[6]
    assert obs.gripper["ee"] == pytest.approx((fake_sdk.START_POS[6] - lo) / (hi - lo))
    assert obs.stamps["ee"] == obs.stamps["body"]
    assert bus.sync_reads == 1                 # one bus transaction per observation
    status = robot.get_status()
    assert status.joint_temperature.tolist() == [31.0] * 5
    assert status.extra["voltage_v"] == pytest.approx(12.1)
    assert status.extra["enabled"] == [False] * 5
    assert status.extra["calibration"][1] == {"homing_offset": -1260, "range_min": 760,
                                              "range_max": 3290}
    robot.disconnect()


def test_so100_signs_and_offsets(monkeypatch):
    fake_sdk.install(monkeypatch)
    robot = _robot("body/robotstudio/so100")
    robot.connect()
    q = robot.get_observation().joint_pos
    ticks = np.array([fake_sdk.START_POS[i] - _mid(i) for i in ARM])
    expected = np.array([-1, 1, 1, 1, 1]) * ticks * RAD + np.array([0, -np.pi / 2, np.pi / 2, 0, 0])
    assert np.allclose(q, expected, atol=1e-4)
    robot.disconnect()


def test_first_command_holds_then_moves(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    start = robot.get_observation().joint_pos.copy()
    target = start + np.array([0.1, -0.1, 0.05, 0.0, 0.2])
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
    goals = fake_sdk.goal_writes(bus)
    # First the measured pose of all six servos, then the target: no jump.
    assert goals[:6] == [(sid, fake_sdk.START_POS[sid]) for sid in sorted(fake_sdk.START_POS)]
    assert bus.torque == {sid: 1 for sid in fake_sdk.START_POS}
    assert bus.torque_limit[6] == 500 and all(bus.torque_limit[i] == 1000 for i in ARM)
    assert np.allclose(robot.get_observation().joint_pos, target, atol=RAD)
    assert fake_sdk.eeprom_writes(bus) == []
    robot.disconnect()


def test_gripper_opening(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    _, lo, hi = fake_sdk.CALIBRATION[6]
    robot.send_action(Action(mode=ControlMode.POSITION, gripper={"ee": 0.25}))
    assert bus.pos[6] == round(lo + 0.25 * (hi - lo))
    assert robot.get_observation().gripper["ee"] == pytest.approx(0.25, abs=1e-3)
    assert {sid for sid, _ in fake_sdk.goal_writes(bus)[6:]} == {6}   # arm left alone
    robot.disconnect()


def test_gripper_ticks_override_the_limits(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot(gripper_close_tick=3400, gripper_open_tick=2100)
    robot.connect()
    assert robot.get_observation().gripper["ee"] == pytest.approx(1.0)   # START_POS[6] is 2100
    robot.send_action(Action(mode=ControlMode.POSITION, gripper={"ee": 0.0}))
    assert bus.pos[6] == 3400
    robot.disconnect()


def test_without_gripper(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot(gripper=False)
    robot.connect()
    assert robot.get_observation().gripper == {}
    robot.send_action(Action(mode=ControlMode.POSITION,
                             joint_target=robot.get_observation().joint_pos))
    assert bus.torque[6] == 0 and 6 not in {sid for sid, _ in fake_sdk.goal_writes(bus)}
    robot.disconnect()


def test_estop_holds_without_enabling(monkeypatch):
    bus = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    robot.estop()                                  # limp: nothing written
    assert bus.writes == []
    robot.reset()
    robot.send_action(Action(mode=ControlMode.POSITION,
                             joint_target=robot.get_observation().joint_pos + 0.05))
    bus.pos[2] += 30                               # the arm is pushed
    n = len(fake_sdk.goal_writes(bus))
    robot.estop()
    held = dict(fake_sdk.goal_writes(bus)[n:])
    assert held[2] == bus.pos[2] and set(held) == set(fake_sdk.START_POS)
    robot.disconnect()


def test_lerobot_calibration_file(monkeypatch, tmp_path):
    bus = fake_sdk.install(monkeypatch)
    path = tmp_path / "follower.json"
    path.write_text(json.dumps(fake_sdk.lerobot_json()))
    robot = _robot(lerobot_calibration=str(path))
    robot.connect()
    robot.disconnect()
    other = fake_sdk.lerobot_json()
    other["elbow_flex"]["range_max"] = 3000
    path.write_text(json.dumps(other))
    with pytest.raises(ConnectionError, match=r"servo 3 \(elbow_flex\) range_max: servo 3110, file 3000"):
        _robot(lerobot_calibration=str(path)).connect()
    assert bus.writes == []
    with pytest.raises(FileNotFoundError, match="lerobot_calibration"):
        _robot(lerobot_calibration=str(tmp_path / "missing.json")).connect()


def test_bad_arguments():
    emb = load_embodiment("body/robotstudio/so101")
    cls = get_body("feetech_sts")
    with pytest.raises(ValueError, match="joint_signs"):
        cls(emb, joint_signs=[1, 1, 0, 1, 1])
    with pytest.raises(ValueError, match="drives 4 joints"):
        cls(emb, servo_ids=[1, 2, 3, 4])
    with pytest.raises(ValueError, match="also an arm servo"):
        cls(emb, gripper_id=5)
    with pytest.raises(ValueError, match="gripper_torque_limit"):
        cls(emb, gripper_torque_limit=2000)


def test_sign_magnitude_round_trip():
    for v, bit in ((0, 15), (2047, 15), (-300, 15), (-1260, 11), (1023, 10), (-5, 10)):
        assert decode_sign_magnitude(encode_sign_magnitude(v, bit), bit) == v
    assert decode_sign_magnitude(0x8000 | 12, 15) == -12
    with pytest.raises(ValueError):
        encode_sign_magnitude(2048, 11)


def test_shipped_configs_build_the_driver():
    for name in ("robotstudio_so101", "robotstudio_so100"):
        body = load_config(name)["assembly"]["parts"]["body"]
        assert body["overrides"]["driver"]["type"] == "toy"
    assert _driver_kwargs("body/robotstudio/so101")["joint_signs"] == [1, 1, 1, 1, 1]
