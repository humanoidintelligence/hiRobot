"""In the simulation, each robot holds its home pose under its body config's gains.

A robot config built with ``sim=True`` is sent its own measured pose after
``reset`` for 3 s. After the first second every joint must stay within
:data:`MAX_ERROR` of that target and move slower than :data:`MAX_SPEED`. This
catches gains too soft to hold the robot against gravity (Franka FR3 joint2
sagged 1.36 rad under the driver's default kp 60) and too stiff for light links
(Unitree H1-2's wrists oscillated at up to 264 rad/s). Configs whose model is not
downloaded (``hirobot assets fetch --all``) are skipped.
"""

import logging
from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, make_robot
from hirobot.loading.config import load_config

pytest.importorskip("mujoco")

MAX_ERROR = 0.05  # rad
MAX_SPEED = 1.0  # rad/s
SECONDS = 3.0

# Robot configs checked here, by the body they use.
CONFIGS = ["fourier_gr1t1_mujoco", "fourier_gr1t2_mujoco", "fourier_gr2_mujoco",
           "franka_fr3_droid", "unitree_h1_2", "unitree_h1_2_mujoco", "unitree_h2_mujoco",
           "robotstudio_so101_mujoco", "robotstudio_so100_mujoco"]


@pytest.fixture(autouse=True)
def _quiet_hirobot_logs():
    """Keep hirobot's warnings out of these tests' output, then restore the level so
    later tests that read log records (caplog in test_record) still see them."""
    log = logging.getLogger("hirobot")
    level = log.level
    log.setLevel(logging.ERROR)
    yield
    log.setLevel(level)


def _models(config):
    """The model files of the config's bodies (``model.mjcf`` or ``model.urdf``)."""
    from hirobot.loading.tree import load_robot

    out = []

    def walk(node):
        for dev in node.parts.values():
            if hasattr(dev, "parts"):
                walk(dev)
            elif getattr(dev, "kind", None) == "body":
                model = dev.fields.get("model") or {}
                path = model.get("mjcf") or model.get("urdf")
                if path:
                    out.append(Path(path).expanduser())

    walk(load_robot(load_config(config)).root)
    return out


@pytest.mark.parametrize("config", CONFIGS)
def test_holds_home_pose_in_sim(config):
    missing = [p for p in _models(config) if not p.is_file()]
    if missing:
        pytest.skip(f"{missing[0]} not downloaded (hirobot assets fetch --all)")
    robot = make_robot(config, sim=True)
    robot.connect()
    try:
        robot.reset()
        emb = robot.embodiment
        target = robot.get_observation().joint_pos.copy()
        error = np.zeros(emb.num_dofs)
        speed = np.zeros(emb.num_dofs)
        for i in range(int(SECONDS * emb.control_hz)):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
            obs = robot.get_observation()
            if i >= emb.control_hz:
                error = np.maximum(error, np.abs(obs.joint_pos - target))
                speed = np.maximum(speed, np.abs(obs.joint_vel))
    finally:
        robot.disconnect()
    names = emb.joint_names
    bad = [f"{names[k]}: error {error[k]:.3f} rad, speed {speed[k]:.1f} rad/s"
           for k in range(emb.num_dofs) if error[k] > MAX_ERROR or speed[k] > MAX_SPEED]
    assert not bad, f"{config} does not hold its home pose: " + "; ".join(bad)


@pytest.mark.parametrize("config", ["fourier_gr1t2_mujoco", "fourier_gr2_mujoco"])
def test_fourier_arms_follow_a_target(config):
    """A 0.3 rad step on a shoulder and an elbow is reached within 0.05 rad in 2 s
    (measured: 0.26-0.29 rad moved), the rest of the robot holding still."""
    missing = [p for p in _models(config) if not p.is_file()]
    if missing:
        pytest.skip(f"{missing[0]} not downloaded (hirobot assets fetch --all)")
    body = load_config(f"body/fourier/{config.split('_')[1]}")
    robot = make_robot(config, sim={"realtime": False})
    robot.connect()
    try:
        robot.reset()
        emb = robot.embodiment
        assert list(emb.joint_names) == [j["name"] for j in body["joints"]]
        start = robot.get_observation().joint_pos.copy()
        target = start.copy()
        moved = [emb.joint_names.index(n)
                 for n in ("left_shoulder_pitch_joint", "right_elbow_pitch_joint")]
        target[moved] -= 0.3
        for _ in range(int(2 * emb.control_hz)):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
        end = robot.get_observation().joint_pos
    finally:
        robot.disconnect()
    np.testing.assert_allclose(end[moved], target[moved], atol=0.05)
    rest = np.setdiff1d(np.arange(emb.num_dofs), moved)
    assert np.max(np.abs(end[rest] - start[rest])) < 0.05


@pytest.mark.parametrize("config", ["unitree_h1_2_mujoco", "unitree_h2_mujoco"])
def test_a_welded_humanoid_raises_its_arm(config):
    """A 0.3 rad step on left_shoulder_roll reaches its target within MAX_ERROR in 2 s."""
    missing = [p for p in _models(config) if not p.is_file()]
    if missing:
        pytest.skip(f"{missing[0]} not downloaded (hirobot assets fetch --all)")
    robot = make_robot(config, sim=True)
    robot.connect()
    try:
        robot.reset()
        emb = robot.embodiment
        k = emb.joint_names.index("left_shoulder_roll")
        target = robot.get_observation().joint_pos.copy()
        target[k] += 0.3
        for _ in range(int(2 * emb.control_hz)):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
        assert abs(robot.get_observation().joint_pos[k] - target[k]) < MAX_ERROR
    finally:
        robot.disconnect()


def test_a_welded_humanoid_still_turns_its_waist():
    """``sim.fixed_base`` welds the pelvis to the world; MuJoCo then no longer filters
    its contacts with its children, and H1's overlapping pelvis / torso_link meshes
    locked waist_yaw (it stayed at 0 against a target of 0.5)."""
    config = "unitree_h1_inspire"
    missing = [p for p in _models(config) if not p.is_file()]
    if missing:
        pytest.skip(f"{missing[0]} not downloaded (hirobot assets fetch --all)")
    robot = make_robot(config, sim={"fixed_base": ["body"]})
    robot.connect()
    try:
        robot.reset()
        emb = robot.embodiment
        target = robot.get_observation().joint_pos.copy()
        waist = emb.joint_names.index("waist_yaw")
        target[waist] = 0.5
        for _ in range(int(2 * emb.control_hz)):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
        assert abs(robot.get_observation().joint_pos[waist] - 0.5) < MAX_ERROR
    finally:
        robot.disconnect()
