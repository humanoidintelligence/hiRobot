"""``mujoco`` base pose: ``base_frame``, ``stamps["odom"]`` and the simulated odometry drift."""

import numpy as np
import pytest

from hirobot import Embodiment, get_body, make_robot
from hirobot.drivers.sim.mujoco.driver import OdomDrift, odom_option
from tests.drivers.contract import check_base_frame, check_sim

pytest.importorskip("mujoco")

# A box on a free joint with one hinge; zero gravity so it floats in place.
FREE_XML = """
<mujoco>
  <option gravity="0 0 0"/>
  <worldbody>
    <body name="base" pos="0.3 -0.2 0.5">
      <freejoint name="root"/>
      <geom type="box" size="0.1 0.1 0.1" mass="1"/>
      <body name="arm" pos="0 0 0.1">
        <joint name="j0" axis="0 0 1"/>
        <geom size="0.05" mass="0.2"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor joint="j0"/>
  </actuator>
</mujoco>
"""

DRIFT = {"drift": {"pos_std": 0.05, "yaw_std": 0.02, "seed": 7}}


def _emb():
    return Embodiment(name="floater", kind="humanoid", floating_base=True, control_hz=50,
                      joints=[{"name": "j0"}])


def _robot(tmp_path, **kw):
    path = tmp_path / "free.xml"
    path.write_text(FREE_XML)
    return get_body("mujoco")(_emb(), model_path=str(path), realtime=False,
                              ramp_seconds=0.04, **kw)


def test_contract_floating_base(tmp_path):
    made = []

    def make():
        robot = _robot(tmp_path)
        made.append(robot)
        return robot

    def sent():
        return sum(r.data.time for r in made if r.data is not None)

    check_sim("mujoco", make, sent)


def test_contract_floating_base_with_drift(tmp_path):
    made = []

    def make():
        robot = _robot(tmp_path, odom=DRIFT)
        made.append(robot)
        return robot

    check_sim("mujoco", make, lambda: sum(r.data.time for r in made if r.data is not None))


def _run(robot, steps):
    obs = []
    for _ in range(steps):
        robot._idle_step()
        obs.append(robot.get_observation())
    return obs


def test_world_by_default(tmp_path):
    robot = _robot(tmp_path)
    robot.connect()
    try:
        robot.reset()
        obs = robot.get_observation()
        check_base_frame(obs)
        assert obs.base_frame == "world"
        assert obs.stamps["odom"] == obs.stamps["body"]
        assert np.allclose(obs.base_position, [0.3, -0.2, 0.5], atol=1e-3)
        assert "world_base_position" not in obs.extra
    finally:
        robot.disconnect()


def test_drift_labels_odom_grows_and_keeps_the_truth(tmp_path):
    robot = _robot(tmp_path, odom={"drift": {"pos_std": 0.2, "yaw_std": 0.1, "seed": 3}})
    robot.connect()
    try:
        robot.reset()
        first = robot.get_observation()
        # Just after reset the drift is identity: the reported pose is the truth.
        assert first.base_frame == "odom"
        assert np.allclose(first.base_position, first.extra["world_base_position"])
        errors = []
        for obs in _run(robot, 500):  # 10 s
            check_base_frame(obs)
            truth = obs.extra["world_base_position"]
            assert np.isclose(obs.base_position[2], truth[2])  # z untouched
            q = obs.base_orientation
            assert np.isclose(np.linalg.norm(q), 1.0)
            errors.append(np.linalg.norm(obs.base_position[:2] - truth[:2]))
        assert np.mean(errors[-100:]) > np.mean(errors[:100])
        assert errors[-1] > 0.01
        assert "world_base_orientation" in obs.extra
    finally:
        robot.disconnect()


def test_drift_is_planar(tmp_path):
    """Yaw only: roll and pitch of the reported orientation match the truth."""
    drift = OdomDrift(pos_std=0.0, yaw_std=1.0, seed=1)
    for _ in range(50):
        drift.step(0.02)
    from hirobot.core.types import Observation
    from hirobot.geometry.transforms import quat_to_matrix

    tilt = np.array([np.sin(0.2), 0.0, 0.0, np.cos(0.2)])  # 0.4 rad roll
    obs = Observation(base_position=np.array([1.0, 0.0, 0.7]), base_orientation=tilt,
                      base_linear_velocity=np.array([1.0, 0.0, 0.3]))
    drift.apply(obs)
    rz = quat_to_matrix(obs.base_orientation)
    rt = quat_to_matrix(tilt)
    assert np.isclose(rz[2, 2], rt[2, 2])  # same tilt from vertical
    assert np.isclose(obs.base_position[2], 0.7)
    c, s = np.cos(drift.yaw), np.sin(drift.yaw)
    assert np.allclose(obs.base_linear_velocity, [c, s, 0.3])
    assert obs.base_frame == "odom"


def test_same_seed_same_drift(tmp_path):
    def track(seed=None, **drift):
        robot = _robot(tmp_path, odom={"drift": {"pos_std": 0.1, "yaw_std": 0.05, **drift}})
        robot.connect()
        try:
            robot.reset(seed=seed)
            return np.array([o.base_position for o in _run(robot, 50)])
        finally:
            robot.disconnect()

    assert np.allclose(track(**{"seed": 5}), track(**{"seed": 5}))
    assert not np.allclose(track(**{"seed": 5}), track(**{"seed": 6}))
    # reset(seed) reseeds the walk, whatever the configured seed.
    assert np.allclose(track(seed=11), track(seed=11))
    assert not np.allclose(track(seed=11), track(seed=12))


def test_reset_restarts_the_drift(tmp_path):
    robot = _robot(tmp_path, odom=DRIFT)
    robot.connect()
    try:
        robot.reset()
        a = np.array([o.base_position for o in _run(robot, 30)])
        robot.reset()
        obs = robot.get_observation()
        assert np.allclose(obs.base_position, obs.extra["world_base_position"])
        b = np.array([o.base_position for o in _run(robot, 30)])
        # Same walk from identity; the body barely moves without gravity.
        assert np.allclose(a - a[0], b - b[0], atol=1e-6)
    finally:
        robot.disconnect()


@pytest.mark.parametrize("bad, match", [
    ({"drift": {"pos_std": 0.1, "speed": 1}}, r"unknown key\(s\) \['speed'\]"),
    ({"drfit": {}}, r"unknown key\(s\) \['drfit'\]"),
    ({"drift": {"pos_std": -1}}, "pos_std must be a number >= 0"),
    ({"drift": {"seed": 1.5}}, "seed must be an integer"),
    ({"drift": 0.1}, "drift must be a mapping"),
    ("on", "must be a mapping"),
])
def test_unknown_or_bad_keys_are_rejected(tmp_path, bad, match):
    with pytest.raises(ValueError, match=match):
        odom_option(bad)
    with pytest.raises(ValueError, match=match):
        _robot(tmp_path, odom=bad)


def test_driver_option_in_a_config(tmp_path):
    """A plain mujoco body takes ``odom`` as a driver option."""
    path = tmp_path / "free.xml"
    path.write_text(FREE_XML)
    cfg = {"device": "body", "control_hz": 50, "floating_base": True,
           "joints": [{"name": "j0"}],
           "driver": {"type": "mujoco", "model_path": str(path), "realtime": False,
                      "ramp_seconds": 0.04, "odom": DRIFT}}
    robot = make_robot(cfg)
    robot.connect()
    try:
        robot.reset()
        obs = robot.get_observation()
        assert obs.base_frame == "odom"
        assert "world_base_position" in obs.extra
    finally:
        robot.disconnect()


# ------------------------------------------------------------ shared world (sim:)


def _body_part(tmp_path):
    path = tmp_path / "free.xml"
    path.write_text(FREE_XML)
    return {"device": "body", "control_hz": 50, "floating_base": True,
            "joints": [{"name": "j0"}], "model": {"mjcf": str(path)}}


def _world(tmp_path, parts=None, **sim):
    parts = parts or {"body": _body_part(tmp_path)}
    return make_robot({"assembly": {"parts": parts},
                       "sim": {"realtime": False, "ramp_seconds": 0.04, **sim}})


def test_shared_world_reports_world_by_default(tmp_path):
    robot = _world(tmp_path)
    robot.connect()
    try:
        robot.reset()
        obs = robot.get_observation()
        check_base_frame(obs)
        assert obs.base_frame == "world"
        assert obs.stamps["odom"] == obs.stamps["body"]
        assert "world_base_position" not in obs.extra
    finally:
        robot.disconnect()


def test_shared_world_drift(tmp_path):
    def track(seed):
        robot = _world(tmp_path, odom={"drift": {"pos_std": 0.2, "yaw_std": 0.1, "seed": seed}})
        robot.connect()
        try:
            robot.reset()
            out = []
            for _ in range(200):
                robot.idle_step()
                obs = robot.get_observation()
                check_base_frame(obs)
                assert obs.base_frame == "odom"
                out.append((obs.base_position, obs.extra["world_base_position"]))
            return out
        finally:
            robot.disconnect()

    a = track(4)
    err = [np.linalg.norm(p[:2] - t[:2]) for p, t in a]
    assert np.mean(err[-50:]) > np.mean(err[:50])
    assert np.allclose([p for p, _ in a], [p for p, _ in track(4)])
    assert not np.allclose([p for p, _ in a], [p for p, _ in track(5)])


def test_shared_world_two_bodies_drift_apart(tmp_path):
    node = {"assembly": {"parts": {"body": _body_part(tmp_path)}}}
    robot = _world(tmp_path, parts={"a": node, "b": node},
                   odom={"drift": {"pos_std": 0.2, "seed": 1}})
    robot.connect()
    try:
        robot.reset()
        for _ in range(50):
            robot.idle_step()
        obs = robot.get_observation()
        assert obs.extra["a/base_frame"] == obs.extra["b/base_frame"] == "odom"
        assert "a/odom" in obs.stamps and "b/odom" in obs.stamps
        da = obs.extra["a/base_position"] - obs.extra["a/world_base_position"]
        db = obs.extra["b/base_position"] - obs.extra["b/world_base_position"]
        assert not np.allclose(da, db)  # each body walks its own drift
    finally:
        robot.disconnect()


def test_shared_world_rejects_unknown_odom_keys(tmp_path):
    with pytest.raises(ValueError, match=r"sim.odom.drift: unknown key\(s\) \['bias'\]"):
        _world(tmp_path, odom={"drift": {"pos_std": 0.1, "bias": 1}})
    with pytest.raises(ValueError, match=r"sim.odom: unknown key\(s\)"):
        _world(tmp_path, odom={"noise": {}})

