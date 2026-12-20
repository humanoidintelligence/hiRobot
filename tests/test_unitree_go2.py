"""Unitree Go2: the device file follows the rt/lowcmd motor order and, when the model is
downloaded (`hirobot assets fetch unitree_go2`), unitree_go2_mujoco stands on the floor,
reads every joint by name, and renders its front camera.
"""

from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, make_robot, model_path
from hirobot.loading.config import load_config

# rt/lowcmd motors 0-11 (unitree_sdk2_python example/go2/low_level): FR, FL, RR, RL.
LEGS = ["FR", "FL", "RR", "RL"]
NAMES = [f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "calf")]
# unitree_rl_gym's Go2 default pose.
HOME = [-0.1, 0.8, -1.5, 0.1, 0.8, -1.5, -0.1, 1.0, -1.5, 0.1, 1.0, -1.5]


def test_body_follows_the_lowcmd_order():
    body = load_config("body/unitree/go2")
    assert [j["name"] for j in body["joints"]] == NAMES
    assert body["control_hz"] == 50 and body["floating_base"] is True
    assert [f["name"] for f in body["frames"]] == ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
    np.testing.assert_allclose(body["model"]["home"], HOME)
    limits = {j["name"]: j["torque_limit"] for j in body["joints"]}
    assert all(limits[n] == (45.43 if "calf" in n else 23.7) for n in NAMES)
    for j, q in zip(body["joints"], HOME):
        lo, hi = j["position_limit"]
        assert lo <= q <= hi, j["name"]
    driver = body["driver"]
    assert driver["msg_family"] == "go" and driver["damping_kd"] == 3.0
    # The sim allows what hiWBC's fast walking policy reached there; the real robot stays cautious.
    for name, limit in (("unitree_go2", [1.0, 0.5, 1.5]), ("unitree_go2_mujoco", [3.0, 1.0, 2.0])):
        cfg = load_config(name)
        assert cfg["safety"]["max_base_velocity"] == limit
        assert "layers" not in cfg


@pytest.fixture
def go2():
    pytest.importorskip("mujoco")
    path = Path(model_path("unitree_go2_mujoco").path)
    if not path.is_file():
        pytest.skip(f"{path} not downloaded; hirobot assets fetch unitree_go2")
    r = make_robot("unitree_go2_mujoco", sim={"realtime": False})
    r.connect()
    try:
        r.reset()
        yield r
    finally:
        r.disconnect()


def _hold(robot, target, steps, **gains):
    for _ in range(steps):
        robot.send_action(Action(mode=ControlMode.PD, joint_target=np.asarray(target), **gains))
    return robot.get_observation()


def test_stands_free_on_the_floor(go2):
    obs = _hold(go2, HOME, 100)  # 2 s at the default pose
    assert go2.embodiment.joint_names == NAMES
    np.testing.assert_allclose(obs.joint_pos, HOME, atol=0.1)
    assert obs.base_frame == "world"
    assert 0.27 < float(obs.base_position[2]) < 0.32
    x, y = obs.base_orientation[:2]
    assert 1 - 2 * (x * x + y * y) > np.cos(np.radians(3))  # upright within 3 deg
    # IMU sensors of go2.xml: quaternion [w, x, y, z], the same attitude as the free joint.
    w, *xyz = obs.extra["imu_quat"]
    np.testing.assert_allclose(np.abs(np.dot([*xyz, w], obs.base_orientation)), 1.0, atol=1e-3)
    assert obs.extra["imu_acc"][2] == pytest.approx(9.81, abs=0.2)
    # The four feet carry the weight (~15 kg).
    force = obs.tactile["foot_force"]
    assert np.all(force > 10) and float(force.sum()) == pytest.approx(15.0 * 9.81, rel=0.1)
    assert set(obs.ee_poses) == {"FL_foot", "FR_foot", "RL_foot", "RR_foot"}


@pytest.mark.parametrize("leg", LEGS)
def test_a_joint_named_moves_its_own_leg(go2, leg):
    # go2.xml declares its legs FL, FR, RL, RR: qpos order is not the motor order. Fold
    # one leg's calf by name for 0.1 s (longer, PD alone tips over on three legs); that
    # leg's foot, and only it, leaves the floor.
    before = _hold(go2, HOME, 50)
    k = LEGS.index(leg)
    i = NAMES.index(f"{leg}_calf_joint")
    target = np.array(HOME)
    target[i] -= 0.9
    after = _hold(go2, target, 5)
    assert before.joint_pos[i] - after.joint_pos[i] > 0.5
    others = [j for j in range(12) if j != i]
    np.testing.assert_allclose(after.joint_pos[others], before.joint_pos[others], atol=0.15)
    force = after.tactile["foot_force"]
    assert force[k] == 0.0 and all(force[j] > 5 for j in range(4) if j != k), force
    rise = {f: after.ee_poses[f"{f}_foot"][2] - before.ee_poses[f"{f}_foot"][2] for f in LEGS}
    assert rise[leg] > 0.1 and all(abs(rise[f]) < 0.02 for f in LEGS if f != leg), rise


def test_action_gains_apply_each_step(go2):
    # The policy's kp 20 / kd 0.5 sent with the action: softer, so the legs sag more.
    stiff = _hold(go2, HOME, 50)
    soft = _hold(go2, HOME, 50, kp=np.full(12, 20.0), kd=np.full(12, 0.5))
    err = lambda o: np.abs(o.joint_pos - HOME).max()  # noqa: E731
    assert err(soft) > err(stiff)


def test_front_camera_sees_the_floor_ahead(go2):
    import mujoco

    _hold(go2, HOME, 25)
    assert go2.get_observation().images["front"].shape == (720, 1280, 3)
    # Rays through the lower half of the view, from the left edge to the right: each
    # hits the floor ahead of the robot, none a part of the robot.
    m, d = go2.model, go2.data
    cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "hirobot/front")
    pos, rot = d.cam_xpos[cam], d.cam_xmat[cam].reshape(3, 3)  # looks along its -z, y up
    floor = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    half = np.tan(np.radians(m.cam_fovy[cam] / 2))
    aspect = 1280 / 720
    # The camera sits inside the head shell (a base_link geom); rays skip that body.
    base = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    gid = np.array([-1], dtype=np.int32)
    for u in (-0.9, 0.0, 0.9):
        for v in (-0.2, -0.6, -0.95):
            ray = rot @ np.array([u * half * aspect, v * half, -1.0])
            dist = mujoco.mj_ray(m, d, pos, ray / np.linalg.norm(ray), None, 1, base, gid)
            hit = pos + dist * ray / np.linalg.norm(ray)
            assert gid[0] == floor and hit[0] > pos[0] + 0.05, (u, v, gid[0], hit)
