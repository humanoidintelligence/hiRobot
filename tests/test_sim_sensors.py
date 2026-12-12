"""``model.sensors``: an MJCF sensor's reading in ``Observation.extra`` (Beni's head gyro)."""

from __future__ import annotations

import textwrap

import numpy as np
import pytest

from hirobot import Action, ControlMode, load_embodiment, make_robot

mujoco = pytest.importorskip("mujoco")

# A head on a yaw joint, with a gyro on a site turned 90 deg about x: the site's y
# axis is the joint's z axis, so the yaw rate shows on y. The reading is in the
# sensor's own frame, not the body's.
HEAD_XML = """
<mujoco>
  <option timestep="0.002" gravity="0 0 0"/>
  <worldbody>
    <body name="head">
      <joint name="yaw" axis="0 0 1" armature="0.01"/>
      <geom size="0.05" mass="1"/>
      <site name="head_imu_site" euler="90 0 0"/>
    </body>
  </worldbody>
  <actuator><motor joint="yaw"/></actuator>
  <sensor><gyro name="head_imu_gyro" site="head_imu_site"/></sensor>
</mujoco>
"""


def _write(tmp_path, sensors):
    (tmp_path / "head.xml").write_text(HEAD_XML)
    body = tmp_path / "body/head.yaml"
    body.parent.mkdir(parents=True, exist_ok=True)
    body.write_text(textwrap.dedent(f"""\
        device: body
        control_hz: 100
        floating_base: false
        joints: [{{name: yaw}}]
        model:
          mjcf: {tmp_path / "head.xml"}
          kp: 0
          kd: 0.2
        """) + (f"  sensors: {sensors}\n" if sensors else ""))
    return body


def _spin(robot, rate=2.0, steps=100):
    robot.connect()
    act = Action(mode=ControlMode.PD, joint_target=np.zeros(1), kp=np.zeros(1),
                 kd=np.array([0.2]), joint_velocity=np.array([rate]))
    for _ in range(steps):
        robot.send_action(act)
    return robot.get_observation()


def _one(body, **sim):
    return make_robot({"assembly": {"name": "one", "parts": {"body": {"from": str(body)}}},
                       "sim": {"realtime": False, "ramp_seconds": 0.01, **sim}})


def test_the_sensor_reading_is_in_extra_in_its_own_frame(tmp_path):
    robot = _one(_write(tmp_path, "{head_angular_velocity: head_imu_gyro}"))
    try:
        obs = _spin(robot)
        gyro = obs.extra["head_angular_velocity"]
        assert gyro.shape == (3,)
        assert obs.joint_vel[0] == pytest.approx(2.0, rel=0.02)
        assert gyro == pytest.approx([0.0, obs.joint_vel[0], 0.0], abs=1e-6)
    finally:
        robot.disconnect()


def test_each_body_in_a_shared_world_reads_its_own_sensor(tmp_path):
    # Two bodies from the same file: the world prefixes their sensors (left/, right/).
    body = _write(tmp_path, "{head_angular_velocity: head_imu_gyro}")
    robot = make_robot({
        "assembly": {"name": "two", "parts": {
            "left": {"assembly": {"name": "l", "parts": {"body": {"from": str(body)}}}},
            "right": {"assembly": {"name": "r", "parts": {"body": {"from": str(body)}}}}},
            "placement": {"right": {"pose": [1.0, 0, 0, 0, 0, 0, 1]}}},
        "sim": {"realtime": False, "ramp_seconds": 0.01}})
    try:
        robot.connect()
        assert robot.embodiment.joint_names == ["left/yaw", "right/yaw"]
        # A node with parts takes joint_velocity only per part.
        spin = {m: Action(mode=ControlMode.PD, joint_target=np.zeros(1), kp=np.zeros(1),
                          kd=np.array([0.2]), joint_velocity=np.array([v]))
                for m, v in (("left", 2.0), ("right", -1.0))}
        act = Action(parts=spin)
        for _ in range(100):
            robot.send_action(act)
        extra = robot.get_observation().extra
        left = extra.get("left/head_angular_velocity")
        right = extra.get("right/head_angular_velocity")
        assert left is not None and right is not None, sorted(extra)
        assert left[1] == pytest.approx(2.0, rel=0.02)
        assert right[1] == pytest.approx(-1.0, rel=0.02)
    finally:
        robot.disconnect()


def test_without_sensors_there_is_no_reading(tmp_path):
    body = _write(tmp_path, None)
    robot = _one(body)
    try:
        assert "head_angular_velocity" not in _spin(robot, steps=2).extra
    finally:
        robot.disconnect()


def test_a_sensor_missing_from_the_model_fails_at_connect(tmp_path):
    body = _write(tmp_path, "{head_angular_velocity: no_such_gyro}")
    robot = _one(body)
    with pytest.raises(ValueError, match="no_such_gyro"):
        robot.connect()


@pytest.mark.parametrize("sensors", ["[head_imu_gyro]", "{head_angular_velocity: 3}"])
def test_sensors_must_map_keys_to_names(tmp_path, sensors):
    with pytest.raises(ValueError, match="sensors must map"):
        load_embodiment(_write(tmp_path, sensors))
