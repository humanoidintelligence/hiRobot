"""``move_to_pose``: the MCP tool that moves end effectors to poses and waits until they are there.

Most tests run on a fake robot that takes ``CARTESIAN`` and follows each target
with a first-order lag (no assets, fake clock); the last one runs the real
``mink_ik`` layer on the small MuJoCo arm of ``tests/test_mink_ik.py``.
"""

from __future__ import annotations

import threading

import numpy as np
import pytest

from hirobot import ControlMode, Embodiment, Observation
from hirobot.control.safety import SafetyError
from hirobot.core.robot import Robot
from hirobot.mcp import McpSettings
from hirobot.mcp.config import parse_mcp_config
from hirobot.mcp.tools import RobotTools, ToolError, tool_specs

from tests.test_mcp_tools import FakeClock, _robot

ALL = ("observe", "act", "skill", "episode")
START = np.array([0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0])


class CartesianArm(Robot):
    """Takes CARTESIAN for ``tcp``; each command moves the pose ``gain`` of the way to it.

    ``reach`` caps the x coordinate (a wall); ``refuse_after`` refuses commands
    after that many; ``on_send`` runs before each command.
    """

    simulated = True
    action_modes = (ControlMode.POSITION, ControlMode.CARTESIAN)

    def __init__(self, gain=0.5, reach=None, refuse_after=None):
        self._emb = Embodiment(name="cart", kind="arm", control_hz=50,
                               joints=[{"name": "j1"}, {"name": "j2"}],
                               end_effectors=[{"name": "tcp", "has_gripper": True},
                                              {"name": "aux"}])
        self.pose = {"tcp": START.copy(), "aux": np.array([0.0, 0.2, 0.3, 0, 0, 0, 1.0])}
        self.gain, self.reach, self.refuse_after = gain, reach, refuse_after
        self.sent, self.holds, self.on_send = [], 0, None

    @property
    def embodiment(self):
        return self._emb

    def connect(self):
        pass

    def reset(self, seed=None):
        pass

    def get_observation(self):
        return Observation(joint_pos=np.zeros(2), joint_vel=np.zeros(2),
                           ee_poses={k: v.copy() for k, v in self.pose.items()})

    def hold(self):
        self.holds += 1

    def _send_action(self, action):
        if self.on_send is not None:
            self.on_send()
        if self.refuse_after is not None and len(self.sent) >= self.refuse_after:
            raise SafetyError("workspace: tcp outside the box")
        self.sent.append(action)
        for ee, target in action.ee_targets.items():
            cur = self.pose[ee]
            cur[:3] += self.gain * (np.asarray(target[:3]) - cur[:3])
            if self.reach is not None:
                cur[0] = min(cur[0], self.reach)
            cur[3:] = target[3:]  # orientation tracks at once


def _tools(robot, **settings):
    clock = FakeClock()
    settings.setdefault("tools", ALL)
    return RobotTools(robot, McpSettings(**settings), sleep=clock.sleep, clock=clock), clock


def _goal(dx=0.0, dy=0.0, dz=0.0, quat=(0, 0, 0, 1)):
    return list(START[:3] + [dx, dy, dz]) + list(quat)


def _move(tools, **args):
    args.setdefault("images", False)
    return tools.call("move_to_pose", args)


# ------------------------------------------------------------------ listed


def test_listed_on_a_cartesian_robot_only():
    with _tools(CartesianArm())[0] as tools:
        d = tools.call("describe_robot").data
        assert "move_to_pose" in d["tools"]
        assert d["tools"].index("move_to_pose") == d["tools"].index("send_actions") + 1
    with _tools(_robot())[0] as tools:  # joint modes only
        assert "move_to_pose" not in tools.call("describe_robot").data["tools"]
        with pytest.raises(ToolError, match="no cartesian pose targets") as e:
            _move(tools, targets={"tcp": _goal()})
        assert e.value.code == "INVALID_INPUT"


def test_not_listed_without_act():
    with _tools(CartesianArm(), tools=("observe",))[0] as tools:
        with pytest.raises(ToolError, match="not enabled"):
            _move(tools, targets={"tcp": _goal()})


def test_schema_states_the_limits():
    spec = next(s for s in tool_specs(McpSettings(tools=ALL, move_timeout_max=9))
                if s.name == "move_to_pose")
    props = spec.schema["properties"]
    assert spec.category == "act" and spec.schema["required"] == ["targets"]
    assert "at most 9" in props["timeout"]["description"]
    assert props["orientation_tolerance"]["type"] == ["number", "null"]
    assert set(spec.output["properties"]["stopped"]["enum"]) == {
        "reached", "timeout", "stalled", "refused", "stop"}


# ------------------------------------------------------------------ outcomes


def test_reaches_the_target_and_holds():
    robot = CartesianArm()
    tools, clock = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.05)})
    assert r.ok and r.data["reached"] is True and r.data["stopped"] == "reached"
    assert r.data["errors"]["tcp"]["position_m"] <= 0.01
    assert "orientation_rad" in r.data["errors"]["tcp"]
    assert "execution_uncertain" not in r.data
    assert robot.holds == 1 and r.data["ticks"] == len(robot.sent)
    # 5 cm at 0.1 m/s is 0.5 s of path (25 ticks at 50 Hz); it reaches near its end.
    assert 15 <= r.data["ticks"] <= 40
    assert r.data["elapsed_s"] == pytest.approx(clock.t, abs=1e-6)
    assert r.frames.get("observation.ee_poses") == "base"


def test_errors_agree_with_reached_when_the_robot_settles_after():
    # The robot keeps moving a little after the move is decided (a real arm
    # settling under the hold): errors are the ones reached was decided on.
    robot = CartesianArm()
    tools, _ = _tools(robot)

    def drift():
        robot.holds += 1
        robot.pose["tcp"][0] -= 0.015  # 15 mm back after the hold

    robot.hold = drift
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.05)}, position_tolerance=0.01)
    assert r.data["reached"] is True
    assert r.data["errors"]["tcp"]["position_m"] <= 0.01
    # The returned observation is read after the hold; it shows the drift.
    final = np.asarray(r.data["observation"]["ee_poses"]["tcp"][:3])
    assert np.linalg.norm(final - np.asarray(_goal(dx=0.05)[:3])) > 0.01


def test_interpolates_at_the_speed_limit_from_the_measured_start():
    robot = CartesianArm(gain=1.0)  # follows each command exactly
    tools, _ = _tools(robot)
    with tools:
        _move(tools, targets={"tcp": _goal(dx=0.1)}, max_linear_speed=0.1)
    xs = [a.ee_targets["tcp"][0] for a in robot.sent]
    steps = np.diff([START[0]] + xs)
    assert np.all(steps <= 0.1 / 50 + 1e-9)  # never faster than 0.1 m/s at 50 Hz
    assert xs[0] == pytest.approx(START[0] + 0.002)
    assert set(robot.sent[0].ee_targets) == {"tcp"}  # aux not named: not sent, it stays


def test_slerps_the_orientation():
    robot = CartesianArm(gain=1.0)
    tools, _ = _tools(robot)
    half = np.sin(np.pi / 4), np.cos(np.pi / 4)  # 90 deg about z
    with tools:
        r = _move(tools, targets={"tcp": _goal(quat=(0, 0, half[0], half[1]))},
                  max_angular_speed=0.5)
    assert r.data["reached"]
    # pi/2 rad at 0.5 rad/s is 157 ticks; within 0.1 rad about 147 ticks in. The
    # first steps turn ~0.01 rad each.
    assert 140 <= len(robot.sent) <= 160
    q = robot.sent[0].ee_targets["tcp"][3:]
    assert 2 * np.arcsin(q[2]) == pytest.approx(0.5 / 50, rel=0.05)


def test_timeout_is_not_an_error():
    tools, _ = _tools(CartesianArm(gain=0.01))  # very slow
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.1)}, timeout=0.5)
    assert r.ok and r.data["stopped"] == "timeout" and r.data["reached"] is False
    assert "execution_uncertain" not in r.data and "error" not in r.data
    assert r.data["elapsed_s"] == pytest.approx(0.5, abs=0.03)
    assert r.data["errors"]["tcp"]["position_m"] > 0.05


def test_timeout_then_call_again_to_keep_going():
    tools, _ = _tools(CartesianArm(gain=0.05))
    with tools:
        first = _move(tools, targets={"tcp": _goal(dx=0.1)}, timeout=0.3)
        again = _move(tools, targets={"tcp": _goal(dx=0.1)}, timeout=5)
    assert first.data["stopped"] == "timeout" and again.data["reached"]


def test_stalls_on_an_unreachable_target():
    tools, _ = _tools(CartesianArm(reach=0.42))  # x cannot pass 0.42
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.1)}, timeout=10)
    assert r.ok and r.data["stopped"] == "stalled" and r.data["reached"] is False
    assert r.data["errors"]["tcp"]["position_m"] == pytest.approx(0.08, abs=1e-3)
    # path 1 s, then 0.5 s without progress
    assert 1.4 < r.data["elapsed_s"] < 2.0


def test_a_refused_step_stops_and_holds():
    robot = CartesianArm(refuse_after=3)
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.1)})
    assert r.code == "SAFETY_REFUSED" and r.data["stopped"] == "refused"
    assert r.data["ticks"] == 3 and "workspace" in r.data["error"]
    assert r.data["reached"] is False and "execution_uncertain" not in r.data
    assert robot.holds == 1


def test_the_episode_ends_mid_move():
    class EpisodeOver(RuntimeError):  # stands in for hiBench's, matched by class name
        reason = "max_steps"

    robot = CartesianArm()

    def over():
        if len(robot.sent) >= 2:
            raise EpisodeOver("episode over (max_steps)")
    robot.on_send = over
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.1)})
    assert r.code == "EPISODE_OVER" and r.data["stopped"] == "refused"
    assert r.data["ticks"] == 2 and r.data["reason"] == "max_steps"
    assert "execution_uncertain" not in r.data and robot.holds == 1


def test_an_internal_error_is_uncertain():
    robot = CartesianArm()

    def boom():
        raise RuntimeError("bus timeout")
    robot.on_send = boom
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.1)})
    assert r.code == "INTERNAL" and r.data["stopped"] == "refused"
    assert r.data["execution_uncertain"] is True


def test_stop_interrupts_a_move():
    robot = CartesianArm(gain=0.01)
    tools, clock = _tools(robot)
    started, release = threading.Event(), threading.Event()

    def slow_sleep(dt):
        started.set()
        release.wait(5)
        clock.t += dt
    tools._sleep = slow_sleep
    out = {}
    with tools:
        t = threading.Thread(target=lambda: out.update(
            r=_move(tools, targets={"tcp": _goal(dx=0.1)})))
        t.start()
        assert started.wait(5)
        stopper = threading.Thread(target=lambda: out.update(s=tools.call("stop")))
        stopper.start()
        release.set()
        t.join(5)
        stopper.join(5)
    assert out["r"].data["stopped"] == "stop" and out["r"].data["reached"] is False
    assert out["r"].data["ticks"] <= 1 and out["s"].data == {"stopped": True}


def test_already_there_sends_nothing():
    robot = CartesianArm()
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": list(START)})
    assert r.data["reached"] and r.data["ticks"] == 0 and robot.sent == []


def test_gripper_rides_on_every_tick_and_is_not_waited_for():
    robot = CartesianArm()
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.02)}, gripper={"tcp": 0.0})
    assert r.data["reached"]
    assert robot.sent and all(a.gripper == {"tcp": 0.0} for a in robot.sent)


def test_null_orientation_tolerance_still_reports_the_error():
    class SlowTurn(CartesianArm):
        def _send_action(self, action):  # position tracks, orientation never turns
            keep = self.pose["tcp"][3:].copy()
            super()._send_action(action)
            self.pose["tcp"][3:] = keep

    tools, _ = _tools(SlowTurn())
    q = (0, 0, np.sin(0.25), np.cos(0.25))  # 0.5 rad about z
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.02, quat=q)}, orientation_tolerance=None)
        strict = _move(tools, targets={"tcp": _goal(dx=0.02, quat=q)}, timeout=2)
    assert r.data["reached"] and r.data["errors"]["tcp"]["orientation_rad"] == pytest.approx(0.5)
    assert not strict.data["reached"]


def test_two_end_effectors_must_both_arrive():
    robot = CartesianArm()
    tools, _ = _tools(robot)
    aux = [0.0, 0.25, 0.3, 0, 0, 0, 1]
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.02), "aux": aux})
    assert r.data["reached"] and set(r.data["errors"]) == {"tcp", "aux"}
    assert all(e["position_m"] <= 0.01 for e in r.data["errors"].values())


def test_the_quaternion_is_normalised():
    robot = CartesianArm(gain=1.0)
    tools, _ = _tools(robot)
    with tools:
        r = _move(tools, targets={"tcp": _goal(dx=0.01, quat=(0, 0, 0, 2))})
    assert r.data["reached"]
    assert np.linalg.norm(robot.sent[-1].ee_targets["tcp"][3:]) == pytest.approx(1.0)


# ------------------------------------------------------------------ arguments


@pytest.mark.parametrize("args, match", [
    ({"targets": {}}, "at least one"),
    ({"targets": {"head": list(START)}}, "unknown end effector 'head'"),
    ({"targets": {"tcp": [0.1, 0.2, 0.3]}}, "7 finite numbers"),
    ({"targets": {"tcp": [0, 0, 0, 0, 0, 0, float("nan")]}}, "7 finite numbers"),
    ({"targets": {"tcp": ["a"] * 7}}, "7 numbers"),
    ({"targets": {"tcp": [0.4, 0, 0.3, 0, 0, 0, 0]}}, "quaternion is .close to. zero"),
    ({"targets": {"tcp": list(START)}, "gripper": {"head": 1.0}}, "gripper: unknown"),
    ({"targets": {"tcp": list(START)}, "gripper": {"tcp": "open"}}, "gripper.tcp"),
    ({"targets": {"tcp": list(START)}, "position_tolerance": 0}, "position_tolerance: must be"),
    ({"targets": {"tcp": list(START)}, "orientation_tolerance": -1}, "orientation_tolerance"),
    ({"targets": {"tcp": list(START)}, "max_linear_speed": True}, "max_linear_speed must be number"),
    ({"targets": {"tcp": list(START)}, "timeout": 0}, "timeout: must be"),
    ({"targets": {"tcp": list(START)}, "timeout": 20}, "above this server's limit 15.0 "
                                                       r"\(mcp: move_timeout_max\)"),
    ({"targets": {"tcp": list(START)}, "max_linear_speed": 0.5},
     r"limit 0.25 \(mcp: move_max_linear_speed\)"),
    ({"targets": {"tcp": list(START)}, "max_angular_speed": 3},
     r"limit 1.0 \(mcp: move_max_angular_speed\)"),
    ({"targets": {"tcp": list(START)}, "speed": 1}, "unknown argument"),
])
def test_bad_arguments(args, match):
    robot = CartesianArm()
    with _tools(robot)[0] as tools:
        with pytest.raises(ToolError, match=match) as e:
            tools.call("move_to_pose", args)
    assert e.value.code == "INVALID_INPUT" and robot.sent == [] and robot.holds == 0


def test_config_raises_the_limits():
    # Gain 0.0005: still 60 % away after 20 s, and still closing faster than a stall.
    with _tools(CartesianArm(gain=0.0005), move_timeout_max=30, move_max_linear_speed=1.0)[0] as t:
        r = _move(t, targets={"tcp": _goal(dx=0.1)}, timeout=20, max_linear_speed=0.8)
    assert r.data["stopped"] == "timeout" and r.data["elapsed_s"] == pytest.approx(20, abs=0.05)


@pytest.mark.parametrize("key, bad", [("move_timeout_max", 0), ("move_timeout_max", 601),
                                      ("move_max_linear_speed", -1), ("move_max_linear_speed", 3),
                                      ("move_max_angular_speed", 7), ("move_timeout_max", True)])
def test_config_limits_are_checked(key, bad):
    with pytest.raises(ValueError, match=f"mcp: {key}"):
        parse_mcp_config({key: bad})


def test_config_parses_the_move_keys():
    s = parse_mcp_config({"move_timeout_max": 30, "move_max_linear_speed": 0.5,
                          "move_max_angular_speed": 2})
    assert (s.move_timeout_max, s.move_max_linear_speed, s.move_max_angular_speed) == (30.0, 0.5, 2.0)
    assert McpSettings().move_timeout_max == 15.0


# ------------------------------------------------------------------ mink_ik


def test_with_the_mink_ik_layer(tmp_path):
    pytest.importorskip("mink")
    from tests.test_mink_ik import _layer

    layer = _layer(tmp_path)
    start = layer.get_observation().ee_poses["tcp"]
    goal = start.copy()
    goal[:3] += [-0.04, 0.05, 0.03]
    # The real clock: the simulation steps once per send, the fake clock keeps the pace.
    tools, _ = _tools(layer)
    with tools:
        r = _move(tools, targets={"tcp": [float(v) for v in goal]}, position_tolerance=0.005)
        far = list(map(float, start))
        far[0] += 2.0  # 2 m out: beyond the arm's reach
        out = _move(tools, targets={"tcp": far}, max_linear_speed=0.25, timeout=15)
    assert r.ok and r.data["reached"], r.data
    assert r.data["errors"]["tcp"]["position_m"] <= 0.005
    assert out.data["stopped"] == "stalled" and not out.data["reached"]


def test_the_example_config_lists_move_to_pose():
    # examples/mcp/ur5e_mink_ik_sim.yaml: the MuJoCo UR5e with mink_ik.
    pytest.importorskip("mink")
    pytest.importorskip("mujoco")
    from pathlib import Path

    from hirobot import make_robot
    from hirobot.assets import is_fetched
    from hirobot.loading.config import load_config

    if not is_fetched("menagerie_universal_robots_ur5e"):
        pytest.skip("UR5e model not present (hirobot assets fetch menagerie_universal_robots_ur5e)")
    path = Path(__file__).resolve().parents[1] / "examples/mcp/ur5e_mink_ik_sim.yaml"
    config = load_config(str(path))
    robot = make_robot(config, sim={"realtime": False})
    robot.connect()
    try:
        robot.reset()
        with RobotTools(robot, parse_mcp_config(config.get("mcp"))) as tools:
            d = tools.call("describe_robot").data
            assert "move_to_pose" in d["tools"] and "check_reachable" in d["tools"]
            assert [e["name"] for e in d["end_effectors"]] == ["tcp"]
    finally:
        robot.disconnect()
