"""``unitree_sdk2`` forwards ``rt/odommodestate`` into the base fields while it is fresh."""

from __future__ import annotations

import numpy as np
import pytest

import hirobot.drivers  # noqa: F401 (registers built-in drivers)
from hirobot import get_body, load_embodiment
from tests.drivers.body.unitree.sdk2 import fake_sdk

G1 = "unitree_g1"


def _robot(monkeypatch, odom, **kw):
    bus = fake_sdk.install(monkeypatch, fake_sdk.low_state([0.0] * 35), odom=odom)
    robot = get_body("unitree_sdk2")(load_embodiment(G1), **kw)
    robot.connect()
    return robot, bus


def _assert_no_odom(obs):
    assert obs.base_position is None and obs.base_linear_velocity is None
    assert "odom" not in obs.stamps
    assert obs.base_frame is None


@pytest.mark.parametrize("read_only", [False, True])
def test_fresh_odometry_fills_the_base(monkeypatch, read_only):
    robot, bus = _robot(monkeypatch, fake_sdk.odom_state(), read_only=read_only)
    assert ("rt/odommodestate", fake_sdk.SportModeState_) in bus.subscribed
    obs = robot.get_observation()
    np.testing.assert_allclose(obs.base_position, [1.0, 2.0, 0.75])
    np.testing.assert_allclose(obs.base_linear_velocity, [0.3, -0.1, 0.0])
    assert obs.base_position.dtype == float
    assert obs.base_frame == "odom"
    stamp = obs.stamps["odom"]
    assert stamp.seq == 1 and stamp.t <= robot.now()
    # Orientation still comes from the LowState IMU, not the odometer.
    np.testing.assert_allclose(obs.base_orientation, [0.0, 0.0, 0.0, 1.0])

    bus.subscribers["rt/odommodestate"](fake_sdk.odom_state(position=(1.5, 2.0, 0.75)))
    obs = robot.get_observation()
    assert obs.stamps["odom"].seq == 2
    np.testing.assert_allclose(obs.base_position, [1.5, 2.0, 0.75])
    robot.disconnect()


def test_stale_odometry_fills_nothing(monkeypatch):
    robot, _ = _robot(monkeypatch, fake_sdk.odom_state(), odometry_max_age_s=0.05)
    t = robot.now()
    monkeypatch.setattr(type(robot), "now", lambda self: t + 1.0)
    _assert_no_odom(robot.get_observation())
    robot.disconnect()


@pytest.mark.parametrize("read_only", [False, True])
def test_no_odometry_topic_fills_nothing(monkeypatch, read_only):
    robot, bus = _robot(monkeypatch, None, read_only=read_only)
    assert "rt/odommodestate" in bus.subscribers  # subscribed, but nothing arrives
    _assert_no_odom(robot.get_observation())
    robot.disconnect()


def test_odometry_off_does_not_subscribe(monkeypatch):
    robot, bus = _robot(monkeypatch, fake_sdk.odom_state(), odometry=False)
    assert "rt/odommodestate" not in bus.subscribers
    _assert_no_odom(robot.get_observation())
    robot.disconnect()


def test_go_family_subscribes_too(monkeypatch):
    fake_sdk.install(monkeypatch, fake_sdk.low_state([0.0] * 20, slots=20),
                     odom=fake_sdk.odom_state())
    robot = get_body("unitree_sdk2")(load_embodiment("unitree_h1"), msg_family="go")
    robot.connect()
    np.testing.assert_allclose(robot.get_observation().base_position, [1.0, 2.0, 0.75])
    robot.disconnect()
