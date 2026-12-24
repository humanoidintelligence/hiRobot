"""Unit tests for ``agilex_pyagxarm`` (``AgxArmRobot``)."""

import math
import time

import numpy as np
import pytest

from hirobot import (
    Action,
    ControlMode,
    Embodiment,
    RobotFaultError,
    SafetyError,
    get_body,
    load_embodiment,
    make_robot,
)
from hirobot.core.embodiment import Joint
from hirobot.geometry.transforms import quat_to_matrix
from tests.drivers.body.agilex.pyagxarm import fake_sdk


@pytest.fixture(autouse=True)
def _sdk_found(monkeypatch):
    monkeypatch.setattr(
        "hirobot.drivers.body.agilex.pyagxarm.driver.require_sdk",
        lambda *a, **k: {},
    )


def _robot(**kw):
    return get_body("agilex_pyagxarm")(load_embodiment("body/agilex/piper"), **kw)


def test_connect_sends_nothing_and_passes_config(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(
        robot="piper_h",
        firmware_version="v188",
        can="can_left",
        interface="socketcan",
        bitrate=1000000,
    )
    robot.connect()
    robot.get_observation()
    robot.get_status()
    robot.disconnect()

    assert arm.configs == [
        {
            "robot": "piper_h",
            "comm": {
                "type": "can",
                "can": {
                    "channel": "can_left",
                    "interface": "socketcan",
                    "bitrate": 1000000,
                },
            },
            "firmeware_version": "v188",
        }
    ]
    assert arm.effectors == ["agx_gripper"]
    assert arm.connect_kwargs == [{"start_read_thread": True}]
    assert arm.commands() == []
    assert arm.disconnected == 1


def test_connect_without_feedback_raises(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.feedback = False
    robot = _robot(can="can_right", feedback_timeout_s=0.05)
    with pytest.raises(ConnectionError, match="no AgileX piper joint feedback on can_right"):
        robot.connect()
    assert arm.disconnected == 1


def test_connect_with_partial_joint_frames_raises(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    # Only joint_56 arrives; joint_12 and joint_34 are missing (pyAgxArm still
    # returns a combined joint_angles message with 0.0s and age 0s).
    arm.missing_frames = {"joint_12", "joint_34"}
    robot = _robot(can="can_left", feedback_timeout_s=0.05)
    with pytest.raises(ConnectionError, match="no AgileX piper joint feedback on can_left"):
        robot.connect()
    assert arm.disconnected == 1


def test_observation_and_status_si_units(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.err_code = 0x0102
    robot = _robot()
    robot.connect()

    obs = robot.get_observation()
    assert np.allclose(obs.joint_pos, np.radians([-0.116, 0.12, 0, 0, 0, 0]))
    assert np.allclose(obs.joint_vel, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert np.allclose(obs.joint_torque, [0.25, 0.5, 0.75, 1.0, 1.25, 1.5])

    pose = obs.ee_poses["ee"]
    assert np.allclose(pose[:3], [0.056316, -0.000114, 0.213148])
    m = quat_to_matrix(pose[3:])
    ry, rz = math.radians(85.12), math.radians(-0.116)
    assert np.isclose(m[2, 0], -math.sin(ry))
    assert np.isclose(math.atan2(m[1, 0], m[0, 0]), rz)

    assert obs.gripper["ee"] == pytest.approx(0.0602 / 0.07)
    assert obs.stamps["ee"] == obs.stamps["body"]

    status = robot.get_status()
    assert status.joint_temperature.tolist() == [33.0] * 6
    assert status.board_temperature == {f"joint{i}_driver": 39.0 for i in range(1, 7)}
    assert status.extra["voltage_v"] == pytest.approx(23.4)
    assert status.extra["enabled"] == [True] * 6
    assert status.extra["fps"] == pytest.approx(200.0)
    assert status.extra["err_code"] == 0x0102
    assert status.extra["ctrl_mode"] == "CAN_CTRL"
    assert status.extra["arm_status"] == "NORMAL"
    assert status.extra["mode_feedback"] == "MOVE_J"
    assert status.extra["motion_status"] == "REACH_TARGET_POS_SUCCESSFULLY"
    robot.disconnect()


def test_partial_feedback_leaves_optional_fields_empty(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.motor_feedback = False
    arm.flange_feedback = False
    arm.gripper_feedback = False
    arm.arm_status_feedback = False
    robot = _robot()
    robot.connect()

    obs = robot.get_observation()
    assert obs.joint_vel is None
    assert obs.joint_torque is None
    assert obs.ee_poses == {}
    assert obs.gripper == {}

    status = robot.get_status()
    assert "ctrl_mode" not in status.extra
    assert status.extra["enabled"] == [True] * 6
    robot.disconnect()


def test_joint_move_sets_speed_once_and_moves_gripper(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(speed_percent=15, gripper_effort_n=1.5)
    robot.connect()

    q1 = np.radians([10.0, 20.0, -30.0, 0.5, -1.0, 2.0])
    q2 = np.radians([5.0, 15.0, -25.0, 0.0, 0.0, 0.0])
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q1, gripper={"ee": 0.5}))
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q2))

    assert arm.commands() == [
        ("set_speed_percent", (15,)),
        ("move_j", tuple(float(v) for v in q1)),
        ("move_gripper_m", (pytest.approx(0.035), 1.5)),
        ("move_j", tuple(float(v) for v in q2)),
    ]
    robot.disconnect()


def test_enables_disabled_arm_before_moving(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.enabled = [False] * 6
    robot = _robot()
    robot.connect()
    assert arm.commands() == []

    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(6)))
    assert [c[0] for c in arm.commands()] == ["enable", "set_speed_percent", "move_j"]
    assert arm.commands()[0] == ("enable", (255,))
    robot.disconnect()


def test_gripper_only_and_empty_action(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(gripper_effort_n=1.2)
    robot.connect()

    robot.send_action(Action(mode=ControlMode.POSITION))
    assert arm.commands() == []

    robot.send_action(Action(mode=ControlMode.POSITION, gripper={"ee": 1.0}))
    assert arm.commands() == [("move_gripper_m", (pytest.approx(0.07), 1.2))]
    robot.disconnect()


def test_gripper_out_of_range_sends_nothing(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.enabled = [False] * 6
    robot = _robot()
    robot.connect()
    with pytest.raises(ValueError, match="outside"):
        robot.send_action(
            Action(
                mode=ControlMode.POSITION,
                joint_target=np.zeros(6),
                gripper={"ee": 1.2},
            )
        )
    assert arm.commands() == []
    robot.disconnect()


def test_gripper_off_leaves_effector_uninitialized(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(gripper=False)
    robot.connect()
    assert arm.effectors == []
    assert robot.get_observation().gripper == {}
    robot.send_action(
        Action(mode=ControlMode.POSITION, joint_target=np.zeros(6), gripper={"ee": 0.0})
    )
    assert [c[0] for c in arm.commands()] == ["set_speed_percent", "move_j"]
    robot.disconnect()


def test_unsupported_mode_raises_without_sending(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    with pytest.raises(ValueError, match="does not support mode"):
        robot.send_action(Action(mode=ControlMode.VELOCITY, joint_target=np.zeros(6)))
    assert arm.commands() == []
    robot.disconnect()


def test_estop_holds_measured_position_without_damping(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    expected = tuple(arm.joint_angles)
    robot = _robot()
    robot.connect()
    robot.estop()

    assert arm.commands() == [("move_j", expected)]
    assert "electronic_emergency_stop" not in [c[0] for c in arm.commands()]
    assert "reset" not in [c[0] for c in arm.commands()]
    robot.disconnect()


def test_estop_does_not_enable(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    arm.enabled = [False] * 6
    robot = _robot()
    robot.connect()
    robot.estop()
    assert "enable" not in [c[0] for c in arm.commands()]
    assert arm.enabled == [False] * 6
    robot.disconnect()


def test_estop_when_disconnected_sets_fault_without_sending(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.estop()
    assert robot.fault == "estop()"
    assert arm.commands() == []


def test_estop_without_feedback_raises_and_sets_fault(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    arm.feedback = False

    with pytest.raises(RuntimeError, match="no joint angle feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    with pytest.raises(RobotFaultError):
        robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(6)))
    robot.disconnect()


def test_estop_with_stale_feedback_raises_without_moving(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.2)
    robot.connect()
    arm.joint_timestamp = time.time() - 1.0

    with pytest.raises(RuntimeError, match="stale or abnormal"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_with_partially_stale_joint_frames_raises_without_moving(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    stale = time.time() - 10.0
    # J1-J4 are 10s stale while J5-J6 are fresh: pyAgxArm's combined
    # get_joint_angles().timestamp reports ~0s age, yet _estop() must reject.
    arm.frame_timestamps = {"joint_12": stale, "joint_34": stale}
    ja = robot._arm.get_joint_angles()
    assert abs(time.time() - ja.timestamp) < 0.2

    with pytest.raises(RuntimeError, match="stale or abnormal joint_12 feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_with_partially_missing_joint_frames_raises_without_moving(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    # J1-J4 missing while J5-J6 are fresh: pyAgxArm fills 0.0 and age 0s.
    arm.missing_frames = {"joint_12", "joint_34"}
    ja = robot._arm.get_joint_angles()
    assert ja is not None

    with pytest.raises(RuntimeError, match="missing joint feedback frame 'joint_12'"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def _nero_robot(**kw):
    emb = Embodiment(
        name="agilex-nero",
        joints=[Joint(name=f"joint{i}") for i in range(1, 8)],
    )
    return get_body("agilex_pyagxarm")(emb, robot="nero", gripper=False, **kw)


def test_estop_nero_rejects_stale_joint_7(monkeypatch):
    arm = fake_sdk.install(monkeypatch, num_dofs=7)
    robot = _nero_robot(feedback_stale_s=0.5)
    robot.connect()
    arm.frame_timestamps = {"joint_7": time.time() - 10.0}

    with pytest.raises(RuntimeError, match="stale or abnormal joint_7 feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_nero_rejects_missing_joint_7(monkeypatch):
    arm = fake_sdk.install(monkeypatch, num_dofs=7)
    robot = _nero_robot(feedback_stale_s=0.5)
    robot.connect()
    arm.missing_frames = {"joint_7"}

    with pytest.raises(RuntimeError, match="missing joint feedback frame 'joint_7'"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_nero_rejects_stale_joint_12_even_when_joint_7_is_fresh(monkeypatch):
    arm = fake_sdk.install(monkeypatch, num_dofs=7)
    robot = _nero_robot(feedback_stale_s=0.5)
    robot.connect()
    arm.frame_timestamps = {"joint_12": time.time() - 10.0}
    ja = robot._arm.get_joint_angles()
    assert abs(time.time() - ja.timestamp) < 0.2

    with pytest.raises(RuntimeError, match="stale or abnormal joint_12 feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_rejects_stale_to_fresh_race_during_read(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    # Frames are stale before get_joint_angles(); even if a new CAN frame would
    # arrive right inside get_joint_angles(), the pre-check rejects immediately.
    stale_ts = time.time() - 10.0
    arm.frame_timestamps = {"joint_12": stale_ts, "joint_34": stale_ts, "joint_56": stale_ts}
    arm.on_get_joint_angles = lambda _res: arm.frame_timestamps.clear()

    with pytest.raises(RuntimeError, match="stale or abnormal joint_12 feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_retries_transient_mid_read_update_and_holds_new_pose(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    t0 = time.time()
    q_old = [0.1, 0.2, -0.3, 0.0, 0.0, 0.0]
    q_new = [0.2, 0.3, -0.4, 0.0, 0.0, 0.0]
    arm.joint_angles = list(q_old)
    arm.frame_timestamps = {"joint_12": t0 - 0.02, "joint_34": t0 - 0.02, "joint_56": t0 - 0.02}

    calls = {"n": 0}

    def _tick_once(_res):
        calls["n"] += 1
        if calls["n"] == 1:
            # Simulate a fresh CAN frame arriving mid-read on attempt 1.
            arm.joint_angles = list(q_new)
            arm.frame_timestamps = {
                "joint_12": t0 - 0.005,
                "joint_34": t0 - 0.005,
                "joint_56": t0 - 0.005,
            }

    arm.on_get_joint_angles = _tick_once
    robot.estop()

    assert calls["n"] == 2
    assert arm.commands() == [("move_j", tuple(q_new))]
    robot.disconnect()


def test_estop_rejects_persistent_angle_timestamp_inconsistency(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    t0 = time.time()
    arm.frame_timestamps = {"joint_12": t0 - 0.03, "joint_34": t0 - 0.03, "joint_56": t0 - 0.03}

    step = {"i": 0}

    def _always_shift(_res):
        step["i"] += 1
        ts = t0 - 0.03 + 0.001 * step["i"]
        arm.frame_timestamps = {"joint_12": ts, "joint_34": ts, "joint_56": ts}

    arm.on_get_joint_angles = _always_shift

    with pytest.raises(RuntimeError, match="inconsistent joint angle and timestamp feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


@pytest.mark.parametrize(
    "bad_frame_msg",
    [
        None,
        fake_sdk.NS(joint_1=0.0),  # missing joint_2 field
        fake_sdk.NS(joint_1="not-a-number", joint_2=0.0),
        fake_sdk.NS(joint_1=float("nan"), joint_2=0.0),
    ],
)
def test_estop_rejects_malformed_parser_subframe_angles(monkeypatch, bad_frame_msg):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    ts = arm.auto_timestamp()
    arm.frame_overrides["joint_12"] = fake_sdk.NS(timestamp=ts, hz=200.0, msg=bad_frame_msg)

    with pytest.raises(RuntimeError, match="abnormal joint feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_rejects_subframe_vs_aggregated_angle_mismatch(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.5)
    robot.connect()
    ts = arm.auto_timestamp()
    # Timestamps match and are fresh, but parser joint_12 disagrees with get_joint_angles().msg.
    arm.frame_overrides["joint_12"] = fake_sdk.NS(
        timestamp=ts, hz=200.0, msg=fake_sdk.NS(joint_1=0.5, joint_2=0.5)
    )

    with pytest.raises(RuntimeError, match="inconsistent joint angle and timestamp feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_parser_missing_warns_and_falls_back_to_aggregated_timestamp(monkeypatch, caplog):
    arm = fake_sdk.install(monkeypatch)
    arm.expose_parser = False
    robot = _robot(feedback_stale_s=0.5)

    with caplog.at_level("WARNING"):
        robot.connect()
    assert "no '_parser' sub-frame cache" in caplog.text

    caplog.clear()
    expected = tuple(arm.joint_angles)
    with caplog.at_level("WARNING"):
        robot.estop()
    assert "falling back to aggregated get_joint_angles().timestamp" in caplog.text
    assert arm.commands() == [("move_j", expected)]

    # Fallback still rejects stale aggregated timestamps.
    robot.reset()
    arm.calls.clear()
    arm.joint_timestamp = time.time() - 10.0
    with pytest.raises(RuntimeError, match="stale or abnormal joint_angles feedback"):
        robot.estop()
    assert arm.commands() == []
    robot.disconnect()


@pytest.mark.parametrize(
    "bad_ts",
    [None, 0.0, -1.0, float("nan"), float("inf"), "not-a-ts"],
)
def test_estop_with_invalid_timestamp_raises_without_moving(monkeypatch, bad_ts):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    arm.joint_timestamp = bad_ts

    with pytest.raises(RuntimeError, match="invalid .* feedback timestamp"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_with_future_timestamp_raises_without_moving(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot(feedback_stale_s=0.2)
    robot.connect()
    arm.joint_timestamp = time.time() + 5.0

    with pytest.raises(RuntimeError, match="stale or abnormal"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


@pytest.mark.parametrize(
    "bad_joints",
    [
        [float("nan"), 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, float("inf"), 0.0, 0.0, 0.0, 0.0],
        [0.0, 0.0],
        None,
    ],
)
def test_estop_with_abnormal_joint_feedback_raises_without_moving(monkeypatch, bad_joints):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    arm.joint_angles = bad_joints

    with pytest.raises(RuntimeError, match="abnormal joint feedback"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_estop_propagates_sdk_error_while_keeping_fault(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    robot = _robot()
    robot.connect()
    arm.move_j_error = OSError("CAN TX failed")

    with pytest.raises(OSError, match="CAN TX failed"):
        robot.estop()

    assert robot.fault == "estop()"
    assert arm.commands() == []
    robot.disconnect()


def test_aloha_config_enforces_joint_limits_and_preserves_raw_feedback(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    # Parked arm slightly outside URDF limits (joint2 ~ -2 deg, joint3 ~ +1 deg).
    parked = [0.0, math.radians(-2.0), math.radians(1.0), 0.0, 0.0, 0.0]
    arm.joint_angles = list(parked)

    robot = make_robot(
        "robots/agilex_aloha",
        overrides={
            "left/body": {"driver": {"type": "agilex_pyagxarm", "can": "can_left"}},
            "right/body": {"driver": {"type": "agilex_pyagxarm", "can": "can_right"}},
            "left/wrist": {"driver": None},
            "right/wrist": {"driver": None},
            "front": {"driver": None},
        },
    )
    assert robot.safety is not None
    assert robot.safety.clamp is False
    assert robot.safety.joint_limit is not None

    robot.connect()
    try:
        obs = robot.get_observation()
        # Raw measured angles remain unclipped.
        assert np.allclose(obs.joint_pos[:6], parked)
        assert np.allclose(obs.joint_pos[6:], parked)

        # Clearly out-of-range joint target is rejected before reaching the SDK.
        bad_q = np.zeros(6)
        bad_q[1] = -0.5  # joint2 limit is [0.0, 3.14]
        with pytest.raises(SafetyError, match="joint_limit"):
            robot.send_action(
                Action(
                    parts={
                        "left": Action(mode=ControlMode.POSITION, joint_target=bad_q),
                    }
                )
            )
        assert arm.commands() == []

        # Valid target inside position_limit succeeds.
        good_q = np.array([0.0, 0.5, -0.5, 0.0, 0.0, 0.0])
        robot.send_action(
            Action(
                parts={
                    "left": Action(mode=ControlMode.POSITION, joint_target=good_q),
                }
            )
        )
        assert arm.commands()[-1] == ("move_j", tuple(float(v) for v in good_q))
    finally:
        robot.disconnect()


def test_nero_seven_dof_model(monkeypatch):
    arm = fake_sdk.install(monkeypatch, num_dofs=7)
    emb = Embodiment(
        name="agilex-nero",
        joints=[Joint(name=f"joint{i}") for i in range(1, 8)],
    )
    robot = get_body("agilex_pyagxarm")(emb, robot="nero", gripper=False)
    robot.connect()
    obs = robot.get_observation()
    assert obs.joint_pos.shape == (7,)
    assert obs.joint_vel.shape == (7,)
    assert obs.joint_torque.shape == (7,)
    robot.send_action(Action(mode=ControlMode.POSITION, joint_target=np.zeros(7)))
    assert arm.commands()[-1] == ("move_j", (0.0,) * 7)
    robot.disconnect()


def test_bad_arguments():
    emb = load_embodiment("body/agilex/piper")
    cls = get_body("agilex_pyagxarm")
    with pytest.raises(ValueError, match="unsupported pyAgxArm robot"):
        cls(emb, robot="unknown_arm")
    with pytest.raises(ValueError, match="6 joints"):
        cls(load_embodiment("body/franka/fr3_droid"))
    with pytest.raises(ValueError, match="speed_percent"):
        cls(emb, speed_percent=0)
    with pytest.raises(ValueError, match="gripper_max_m"):
        cls(emb, gripper_max_m=0.0)
    with pytest.raises(ValueError, match="gripper_max_m"):
        cls(emb, gripper_max_m=float("nan"))
    with pytest.raises(ValueError, match="gripper_max_m"):
        cls(emb, gripper_max_m=float("inf"))
    with pytest.raises(ValueError, match="gripper_effort_n"):
        cls(emb, gripper_effort_n=6.0)
    with pytest.raises(ValueError, match="gripper_effort_n"):
        cls(emb, gripper_effort_n=float("nan"))
    with pytest.raises(ValueError, match="gripper_effort_n"):
        cls(emb, gripper_effort_n=float("inf"))
    with pytest.raises(ValueError, match="bitrate"):
        cls(emb, bitrate=0)
    with pytest.raises(ValueError, match="feedback_timeout_s"):
        cls(emb, feedback_timeout_s=0.0)
    with pytest.raises(ValueError, match="feedback_timeout_s"):
        cls(emb, feedback_timeout_s=float("nan"))
    with pytest.raises(ValueError, match="feedback_timeout_s"):
        cls(emb, feedback_timeout_s=float("inf"))
    for bad_stale in (0.0, -0.5, float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError, match="feedback_stale_s"):
            cls(emb, feedback_stale_s=bad_stale)
