"""EngineAI PM01 and T800: the device files match engineai_rl_lab's training values, and,
when the model is downloaded (`hirobot assets fetch engineai_pm01 engineai_t800`), the
MuJoCo configs load and stand on the floor at the default pose.
"""

from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, make_robot, model_path
from hirobot.loading.config import load_config

# Training values, engineai_rl_lab@c53f7ec tasks/locomotion/amp/robots/pm01.py and
# t800.py: the default pose and joint PD gains, in the SDK's joint order.
_ARMS = [0, 0.15, 0, -0.25, 0, 0, -0.15, 0, -0.25, 0]
_LEGS = [-0.06, 0, 0, 0.12, -0.06, 0] * 2
TRAINING = {
    "pm01": dict(
        n=24, head=["J23_HEAD_YAW"], waist="J12_WAIST_YAW",
        home=_LEGS + [0] + _ARMS + [0],
        kp=[110, 70, 70, 110, 30, 30] * 2 + [50] + [50] * 10 + [50],
        kd=[5, 3, 3, 5, 0.3, 0.3] * 2 + [3] + [0.3] * 10 + [0.3]),
    "t800": dict(
        n=25, head=["J23_HEAD_PITCH", "J24_HEAD_YAW"], waist="J12_TORSO_YAW",
        home=_LEGS + [0] + _ARMS + [0, 0],
        kp=[180, 100, 100, 180, 40, 40] * 2 + [100] + [60, 50, 50, 60, 50] * 2 + [100, 100],
        kd=[5, 3, 3, 5, 0.3, 0.3] * 2 + [5] + [0.3] * 10 + [1, 1]),
}


@pytest.mark.parametrize("robot", sorted(TRAINING))
def test_body_matches_training(robot):
    t = TRAINING[robot]
    body = load_config(f"body/engineai/{robot}")
    names = [j["name"] for j in body["joints"]]
    assert len(names) == t["n"]
    # The policy's 23 joints come first, in the SDK order (J00..J22); the head last.
    assert [int(n[1:3]) for n in names] == list(range(t["n"]))
    assert names[12] == t["waist"] and names[23:] == t["head"]
    assert body["control_hz"] == 100 and body["floating_base"] is True
    model = body["model"]
    np.testing.assert_allclose(model["home"], t["home"])
    np.testing.assert_allclose(model["kp"], t["kp"])
    np.testing.assert_allclose(model["kd"], t["kd"])
    for j in body["joints"]:
        lo, hi = j["position_limit"]
        assert lo < hi and j["torque_limit"] > 0, j["name"]
    home = dict(zip(names, model["home"]))
    for j in body["joints"]:
        lo, hi = j["position_limit"]
        assert lo <= home[j["name"]] <= hi, j["name"]


@pytest.mark.parametrize("robot", sorted(TRAINING))
def test_mujoco_config_stands_on_the_floor(robot):
    pytest.importorskip("mujoco")
    name = f"engineai_{robot}_mujoco"
    path = Path(model_path(name).path)
    if not path.is_file():
        pytest.skip(f"{path} not downloaded; hirobot assets fetch engineai_{robot}")
    t = TRAINING[robot]
    r = make_robot(name, sim={"realtime": False})
    r.connect()
    try:
        r.reset()
        assert r.embodiment.num_dofs == t["n"]
        hold = Action(mode=ControlMode.PD, joint_target=np.asarray(t["home"], float))
        for _ in range(20):  # 0.2 s holding the default pose
            r.send_action(hold)
        obs = r.get_observation()
        # PD alone sags under the weight: the knees by ~0.06 rad, T800's shoulder roll
        # by ~0.09 rad (its arm's ~4 N·m against kp 50).
        np.testing.assert_allclose(obs.joint_pos, t["home"], atol=0.1)
        base = load_config(name)["sim"]["base_height"]["body"]
        assert abs(float(obs.base_position[2]) - base) < 0.03
        x, y = obs.base_orientation[:2]
        assert 1 - 2 * (x * x + y * y) > np.cos(np.radians(5))  # upright within 5 deg
    finally:
        r.disconnect()
