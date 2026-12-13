"""``check_reachable``: the MCP tool that asks the IK layer whether a pose is reachable.

Listing and argument checks run on fake robots; the rest on the real ``mink_ik``
layer and the small MuJoCo arm of ``tests/test_mink_ik.py``.
"""

from __future__ import annotations

import numpy as np
import pytest

from hirobot.control.layer import Layer
from hirobot.mcp import McpSettings
from hirobot.mcp.tools import RobotTools, ToolError

from tests.test_mcp_move_to_pose import CartesianArm
from tests.test_mcp_tools import FakeClock, _robot


def _tools(robot, tools=("observe", "act")):
    clock = FakeClock()
    return RobotTools(robot, McpSettings(tools=tools), sleep=clock.sleep, clock=clock)


class FakeChecker(Layer):
    """A layer with ``check_reachable`` over a cartesian arm; records the calls."""

    def __init__(self, inner):
        super().__init__(inner)
        self.calls = []

    def check_reachable(self, targets, *, position_tolerance=0.01, orientation_tolerance=0.1):
        self.calls.append((targets, position_tolerance, orientation_tolerance))
        ends = {ee: {"reachable": pose[0] < 1.0, "position_m": max(0.0, pose[0] - 1.0),
                     "orientation_rad": 0.0} for ee, pose in targets.items()}
        return {"reachable": all(e["reachable"] for e in ends.values()), "iterations": 3,
                "end_effectors": ends}


POSE = [0.4, 0.0, 0.3, 0.0, 0.0, 0.0, 1.0]


def test_listed_only_with_a_checking_layer():
    with _tools(FakeChecker(CartesianArm())) as tools:
        d = tools.call("describe_robot").data
        assert "check_reachable" in d["tools"]
        assert tools._by_name["check_reachable"].read_only
    with _tools(FakeChecker(CartesianArm()), tools=("observe",)) as tools:
        assert "check_reachable" in tools.call("describe_robot").data["tools"]  # observe is enough
    # A robot that takes cartesian itself (no IK layer to ask) and one with joints only.
    for robot in (CartesianArm(), _robot()):
        with _tools(robot) as tools:
            assert "check_reachable" not in tools.call("describe_robot").data["tools"]
            with pytest.raises(ToolError, match="no IK layer") as e:
                tools.call("check_reachable", {"targets": {"tcp": POSE}})
            assert e.value.code == "INVALID_INPUT"


def test_not_listed_without_observe():
    with _tools(FakeChecker(CartesianArm()), tools=("act",)) as tools:
        with pytest.raises(ToolError, match="not enabled"):
            tools.call("check_reachable", {"targets": {"tcp": POSE}})


def test_found_under_other_layers():
    class Outer(Layer):
        pass

    checker = FakeChecker(CartesianArm())
    with _tools(Outer(checker)) as tools:
        r = tools.call("check_reachable", {"targets": {"tcp": POSE}})
    assert r.ok and r.data["reachable"] and checker.calls


def test_passes_arguments_and_returns_the_result():
    checker = FakeChecker(CartesianArm())
    arm = checker._inner
    with _tools(checker) as tools:
        far = [2.0, 0.0, 0.3, 0.0, 0.0, 0.0, 2.0]  # the quaternion is normalised by the layer
        r = tools.call("check_reachable", {"targets": {"tcp": POSE, "aux": far},
                                           "position_tolerance": 0.02,
                                           "orientation_tolerance": None})
    assert r.ok and not r.data["reachable"] and r.data["iterations"] == 3
    assert r.data["end_effectors"]["tcp"] == {"reachable": True, "position_m": 0.0,
                                              "orientation_rad": 0.0}
    assert r.data["end_effectors"]["aux"]["position_m"] == pytest.approx(1.0)
    targets, pos_tol, ori_tol = checker.calls[0]
    assert set(targets) == {"tcp", "aux"} and (pos_tol, ori_tol) == (0.02, None)
    assert arm.sent == [] and arm.holds == 0  # nothing moved, no lease taken
    assert tools._lease is None


@pytest.mark.parametrize("args, match", [
    ({"targets": {}}, "at least one"),
    ({"targets": {"nope": POSE}}, "unknown end effector"),
    ({"targets": {"tcp": POSE[:6]}}, "7 finite"),
    ({"targets": {"tcp": ["a"] * 7}}, "7 finite"),
    ({"targets": {"tcp": [0.4, 0, 0.3, 0, 0, 0, 0]}}, "quaternion"),
    ({"targets": {"tcp": POSE}, "position_tolerance": 0}, "position_tolerance"),
    ({"targets": {"tcp": POSE}, "orientation_tolerance": -1}, "orientation_tolerance"),
    ({"targets": {"tcp": POSE}, "images": False}, "unknown argument"),
])
def test_bad_arguments(args, match):
    checker = FakeChecker(CartesianArm())
    with _tools(checker) as tools:
        with pytest.raises(ToolError, match=match) as e:
            tools.call("check_reachable", args)
    assert e.value.code == "INVALID_INPUT" and checker.calls == []


# ------------------------------------------------------------------ mink_ik


def test_with_the_mink_ik_layer(tmp_path):
    pytest.importorskip("mink")
    from tests.test_mink_ik import _layer

    layer = _layer(tmp_path)
    start = layer.get_observation()
    near = start.ee_poses["tcp"].copy()
    near[:3] += [-0.04, 0.05, 0.03]
    far = start.ee_poses["tcp"].copy()
    far[0] += 2.0
    with _tools(layer, tools=("observe",)) as tools:
        assert "check_reachable" in tools.call("describe_robot").data["tools"]
        ok = tools.call("check_reachable", {"targets": {"tcp": [float(v) for v in near]}})
        out = tools.call("check_reachable", {"targets": {"tcp": [float(v) for v in far]}})
    assert ok.ok and ok.data["reachable"], ok.data
    assert ok.data["end_effectors"]["tcp"]["position_m"] <= 0.01
    assert out.ok and not out.data["reachable"]
    assert out.data["end_effectors"]["tcp"]["position_m"] > 1.0
    np.testing.assert_allclose(layer.get_observation().joint_pos, start.joint_pos)
