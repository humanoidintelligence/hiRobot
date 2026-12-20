"""Go2 on the ``unitree_sdk2`` driver, against the fake SDK: sport mode, foot force, motion check."""

from __future__ import annotations

import numpy as np
import pytest

import hirobot.drivers  # noqa: F401 (registers built-in drivers)
from hirobot import (
    Action,
    ControlMode,
    RobotAssembly,
    RobotFaultError,
    RobotSkillError,
    SafetyError,
    SafetyGate,
    get_body,
    load_embodiment,
)
from hirobot.drivers.body.unitree.sdk2.go2_skills import SKILLS, Go2Sport
from tests.drivers.body.unitree.sdk2 import fake_sdk
from tests.drivers.contract import check_stamps

GO2 = "unitree_go2"
SPORT = {"msg_family": "go", "builtin_skills": "go2"}


def _state(**kw):
    return fake_sdk.low_state([0.1] * 12, slots=20, reporting=range(12), **kw)


def _go2(monkeypatch, mode="", **kw):
    bus = fake_sdk.install(monkeypatch, _state(), mode=mode)
    robot = get_body("unitree_sdk2")(load_embodiment(GO2), ramp_seconds=0.0, **kw)
    return robot, bus


def _move(vx=0.0, vy=0.0, wz=0.0):
    return Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.array([vx, vy, wz]))


# ------------------------------------------------------------------ the skill list


def test_go2_skill_list_is_fixed_and_matches_the_sdk():
    names = [s.name for s in SKILLS]
    assert names == ["stand_up", "stand_down", "recovery_stand", "balance_stand",
                     "stop_move", "damp"]
    for spec in SKILLS:
        # Every skill has a JSON Schema: an object that takes no arguments.
        assert spec.parameters == {"type": "object", "properties": {}}
        assert spec.description
    from hirobot.drivers.body.unitree.sdk2 import go2_skills

    methods = {name: method for name, (_, method) in go2_skills._SKILLS.items()}
    assert methods == {"stand_up": "StandUp", "stand_down": "StandDown",
                       "recovery_stand": "RecoveryStand", "balance_stand": "BalanceStand",
                       "stop_move": "StopMove", "damp": "Damp"}
    # The method names exist on the SDK's SportClient (when the SDK is installed).
    sport = pytest.importorskip("unitree_sdk2py.go2.sport.sport_client")
    for method in [*methods.values(), "Move"]:
        assert callable(getattr(sport.SportClient, method)), method


def test_go2_errors_say_why():
    calls = []

    class Client:
        code = 3102

        def SetTimeout(self, t):
            pass

        def Init(self):
            pass

        def StandUp(self):
            calls.append("StandUp")
            return self.code

    spec = {s.name: s for s in SKILLS}["stand_up"]
    sport = Go2Sport(Client)
    with pytest.raises(RobotSkillError, match="sport mode not running.*3102"):
        sport.run(spec, {})
    Client.code = 4
    with pytest.raises(RobotSkillError, match="refused.*4"):
        sport.run(spec, {})
    assert calls == ["StandUp", "StandUp"]


# ------------------------------------------------------------------ sport mode


def test_go2_sport_mode_lists_skills_without_a_robot():
    robot = get_body("unitree_sdk2")(load_embodiment(GO2), **SPORT)  # not connected
    assert robot.has_onboard_skills
    assert [s.name for s in robot.list_onboard_skills()] == [s.name for s in SKILLS]
    assert robot.action_modes == (ControlMode.BASE_VELOCITY,)
    with pytest.raises(RobotSkillError, match="connect"):
        robot.run_onboard_skill("stand_up")


def test_go2_sport_mode_runs_skills_and_moves(monkeypatch):
    robot, bus = _go2(monkeypatch, mode="normal", **SPORT)
    robot.connect()
    # Sport mode owns rt/lowcmd: no publisher, and the switcher is left alone.
    assert "rt/lowcmd" not in bus.publishers and bus.switcher_calls == []
    for name, method in (("recovery_stand", "RecoveryStand"), ("balance_stand", "BalanceStand"),
                         ("stand_up", "StandUp"), ("stand_down", "StandDown"),
                         ("stop_move", "StopMove"), ("damp", "Damp")):
        assert robot.run_onboard_skill(name).name == name
        assert bus.sport_calls[-1] == (method,)
    with pytest.raises(RobotSkillError, match="unknown argument"):
        robot.run_onboard_skill("stand_up", {"height": 1})
    with pytest.raises(RobotSkillError, match="no onboard skill|unknown|not"):
        robot.run_onboard_skill("front_flip")

    robot.send_action(_move(0.4, -0.1, 0.5))
    assert bus.sport_calls[-1] == ("Move", 0.4, -0.1, 0.5)
    assert isinstance(bus.sport_calls[-1][1], float)
    robot.hold()  # sport mode balances: hold is standing still
    assert bus.sport_calls[-1] == ("Move", 0.0, 0.0, 0.0)
    with pytest.raises(SafetyError, match="takes base_velocity"):
        robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(12)))
    robot.reset()  # nothing to ramp: sport mode holds the robot
    assert bus.commands() == []
    robot.disconnect()
    assert bus.sport_calls[-1] == ("StopMove",)
    assert bus.commands() == []  # never a LowCmd in sport mode


def test_go2_sport_mode_through_the_gate_and_estop(monkeypatch):
    robot, bus = _go2(monkeypatch, **SPORT)
    robot.connect()
    try:
        obs = robot.get_observation()
        assert obs.joint_pos.shape == (12,)
        check_stamps(robot, obs, "go2 sport")
        gate = SafetyGate.from_embodiment(robot.embodiment)
        gate.max_base_velocity = np.array([1.0, 0.5, 1.5])
        robot._set_safety(gate)
        robot.send_action(_move(3.0, -2.0, 0.2))  # clamped, not refused
        assert bus.sport_calls[-1] == ("Move", 1.0, -0.5, 0.2)
        before = len(bus.sport_calls)
        with pytest.raises(SafetyError):
            robot.send_action(_move(np.nan))
        assert len(bus.sport_calls) == before, "a refused action must not reach the robot"
        robot._set_safety(None)

        robot.estop()
        assert robot.fault is not None and bus.sport_calls[-1] == ("StopMove",)
        before = len(bus.sport_calls)
        with pytest.raises(RobotFaultError):
            robot.send_action(_move(0.2))
        assert len(bus.sport_calls) == before
        robot.reset()
        assert robot.fault is None
        robot.send_action(_move(0.2))
        assert bus.sport_calls[-1] == ("Move", 0.2, 0.0, 0.0)
    finally:
        robot.disconnect()
    robot.disconnect()


def test_go2_sport_mode_watchdog_stops_a_stale_move(monkeypatch):
    import time

    robot, bus = _go2(monkeypatch, command_timeout_s=0.05, **SPORT)
    robot.connect()
    robot.send_action(_move(0.3))
    deadline = time.monotonic() + 2.0
    while bus.sport_calls[-1] != ("StopMove",) and time.monotonic() < deadline:
        time.sleep(0.01)
    assert bus.sport_calls[-1] == ("StopMove",)
    robot.disconnect()


def test_go2_sport_mode_through_an_assembly(monkeypatch):
    robot, bus = _go2(monkeypatch, **SPORT)
    robot.connect()
    assert RobotAssembly(robot).run_onboard_skill("balance_stand").name == "balance_stand"
    assert bus.sport_calls[-1] == ("BalanceStand",)
    robot.disconnect()


def test_go2_builtin_skills_need_the_go_family_and_exclude_lowcmd_modes():
    emb = load_embodiment(GO2)
    with pytest.raises(ValueError, match="msg_family: go"):
        get_body("unitree_sdk2")(emb, builtin_skills="go2", msg_family="hg")
    for kw in ({"read_only": True}, {"release_motion_mode": True}):
        with pytest.raises(ValueError, match="builtin_skills"):
            get_body("unitree_sdk2")(emb, **SPORT, **kw)


# ------------------------------------------------------------------ low level vs sport mode


def test_go2_low_level_refuses_while_sport_mode_runs(monkeypatch):
    robot, bus = _go2(monkeypatch, mode="normal", msg_family="go", check_motion_mode=True)
    with pytest.raises(RuntimeError, match="'normal'.*owns rt/lowcmd"):
        robot.connect()
    assert bus.publishers == [] and bus.switcher_calls == ["CheckMode"]


def test_go2_low_level_refuses_when_the_switcher_is_silent(monkeypatch):
    robot, bus = _go2(monkeypatch, mode=None, msg_family="go", check_motion_mode=True)
    with pytest.raises(RuntimeError, match="did not answer CheckMode"):
        robot.connect()
    assert bus.publishers == []


def test_go2_low_level_runs_with_sport_mode_off(monkeypatch):
    robot, bus = _go2(monkeypatch, mode="", msg_family="go", check_motion_mode=True,
                      go_weak_motors=range(12))
    robot.connect()
    assert bus.publishers == ["rt/lowcmd"] and bus.switcher_calls == ["CheckMode"]
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.full(12, 0.1)))
    sent = bus.commands()[-1]
    assert [slot for slot, *_ in sent[:12]] == list(range(12))  # slots 0-11
    assert all(mode == 0x01 for _, mode, *_ in sent[:12])  # go_weak_motors: all legs
    robot.disconnect()


def test_go2_release_motion_mode_skips_the_check(monkeypatch):
    robot, bus = _go2(monkeypatch, mode="", msg_family="go", check_motion_mode=True,
                      release_motion_mode=True)
    robot.connect()
    # CheckMode only from the release loop, which finds nothing to release.
    assert bus.switcher_calls == ["CheckMode"] and bus.publishers == ["rt/lowcmd"]
    robot.disconnect()


# ------------------------------------------------------------------ foot force


@pytest.mark.parametrize("sport", [False, True])
def test_go2_foot_force_is_read_raw(monkeypatch, sport):
    kw = SPORT if sport else {"msg_family": "go"}
    bus = fake_sdk.install(monkeypatch, _state(foot_force=(130, -2, 0, 4095)))
    robot = get_body("unitree_sdk2")(load_embodiment(GO2), foot_force_sensor="foot_force",
                                     ramp_seconds=0.0, **kw)
    robot.connect()
    obs = robot.get_observation()
    np.testing.assert_array_equal(obs.tactile["foot_force"], [130.0, -2.0, 0.0, 4095.0])
    assert obs.stamps["foot_force"] == obs.stamps["body"]
    bus.subscribers["rt/lowstate"](_state(foot_force=(1, 2, 3, 4)))
    obs2 = robot.get_observation()
    np.testing.assert_array_equal(obs2.tactile["foot_force"], [1, 2, 3, 4])
    assert obs2.stamps["foot_force"].seq > obs.stamps["foot_force"].seq
    robot.disconnect()


def test_go2_foot_force_off_by_default_and_checked(monkeypatch):
    fake_sdk.install(monkeypatch, _state())
    emb = load_embodiment(GO2)
    robot = get_body("unitree_sdk2")(emb, msg_family="go", ramp_seconds=0.0)
    robot.connect()
    assert "foot_force" not in robot.get_observation().tactile
    robot.disconnect()
    with pytest.raises(ValueError, match="msg_family: go"):
        get_body("unitree_sdk2")(emb, msg_family="hg", foot_force_sensor="foot_force")
    with pytest.raises(ValueError, match="tactile sensor of shape"):
        get_body("unitree_sdk2")(emb, msg_family="go", foot_force_sensor="nope")


# ------------------------------------------------------------------ the shipped config


def test_go2_config_drives_the_real_robot_in_sport_mode(monkeypatch):
    from hirobot import make_robot

    bus = fake_sdk.install(monkeypatch, _state(foot_force=(5, 6, 7, 8)), mode="normal")
    # The real body driver from the config; the camera swapped for frames in memory.
    robot = make_robot(GO2, overrides={
        "body": {"driver": {"type": "unitree_sdk2", "network_interface": "eth0"}},
        "front": {"driver": {"type": "array",
                             "frames": [np.zeros((720, 1280, 3), np.uint8)]}}})
    assert [s.name for s in robot.list_onboard_skills()] == [s.name for s in SKILLS]
    robot.connect()
    try:
        assert robot.run_onboard_skill("recovery_stand").name == "recovery_stand"
        robot.send_action(_move(2.0, 0.0, 0.0))  # the config's gate clamps vx to 1.0
        assert bus.sport_calls[-1] == ("Move", 1.0, 0.0, 0.0)
        np.testing.assert_array_equal(robot.get_observation().tactile["foot_force"],
                                      [5, 6, 7, 8])
    finally:
        robot.disconnect()
    assert bus.commands() == []


def test_go2_config_opens_read_only_for_init_and_view(monkeypatch, tmp_path):
    from hirobot.scan.init_config import open_read_only, render_config

    bus = fake_sdk.install(monkeypatch, _state(), mode="normal")
    path = tmp_path / "go2.yaml"
    path.write_text(render_config("robots/unitree_go2", "eth0", {}))
    robot = open_read_only(path, drop=["front"])  # builtin_skills dropped with read_only
    robot.connect()
    try:
        assert robot.get_observation().joint_pos.shape == (12,)
        assert not robot.has_onboard_skills
    finally:
        robot.disconnect()
    assert bus.publishers == [] and bus.sport_calls == []
