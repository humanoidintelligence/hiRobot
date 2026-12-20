"""The shared MuJoCo world (hirobot.sim.sim_world): several bodies in one model.

Uses the UR5e MJCF from MuJoCo Menagerie (universal_robots_ur5e/ur5e.xml) at
$HIROBOT_UR5E_MJCF, default ~/.cache/hirobot/assets/menagerie/; skipped when it or
mujoco is missing.
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, make_robot

mujoco = pytest.importorskip("mujoco")

UR5E = Path(os.environ.get("HIROBOT_UR5E_MJCF", Path.home() / ".cache/hirobot/assets/menagerie"
                           "/universal_robots_ur5e/ur5e.xml")).expanduser()
pytestmark = pytest.mark.skipif(not UR5E.is_file(), reason=f"UR5e MJCF not found at {UR5E}")

HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]
MODEL = {"model": {"mjcf": str(UR5E), "kp": [2000, 2000, 2000, 500, 500, 500],
                   "kd": [100, 100, 100, 20, 20, 20], "home": HOME}}


def _dual(**sim):
    cfg = {"defaults": ["robots/ur5e_dual"],
           "sim": {"realtime": False, "ramp_seconds": 0.2, **sim},
           "assembly": {"parts": {"left": {"overrides": {"body": MODEL}},
                                  "right": {"overrides": {"body": MODEL}}}}}
    return make_robot(cfg)


def _mj_joint(m, name):
    """The MJCF joint the driver maps ``name`` to: ``name`` or ``name_joint``.

    Menagerie renamed the UR5e joints (``shoulder_pan`` -> ``shoulder_pan_joint``);
    the driver accepts both (MujocoView._map_joints), so the test does too.
    """
    try:
        return m.joint(name)
    except KeyError:
        return m.joint(f"{name}_joint")


def _views(robot):
    from hirobot.drivers.sim.mujoco.driver import MujocoView

    return {p: r for p, r in _walk(robot) if isinstance(r, MujocoView)}


def _walk(robot, path=""):
    inner = robot
    while getattr(inner, "_inner", None) is not None and getattr(inner, "_node", None) is None:
        inner = inner._inner
    node = getattr(inner, "_node", None)
    if node is None:
        yield path, getattr(inner, "body", inner)
        return
    for name, child in node.robots.items():
        yield from _walk(child, f"{path}{name}/")
    if getattr(inner, "body", None) is not None:
        yield path, inner.body


def test_two_arms_in_one_world_share_one_clock_and_keep_their_own_joints():
    robot = _dual()
    robot.connect()
    try:
        views = _views(robot)
        assert set(views) == {"left/", "right/"}
        left, right = views["left/"], views["right/"]
        assert left.world is right.world and left.model is right.model
        m = left.model
        # One model, names prefixed with the part path; each view owns its six joints.
        assert _mj_joint(m, "left/shoulder_pan").id != _mj_joint(m, "right/shoulder_pan").id
        assert set(left._qadr).isdisjoint(right._qadr)
        # Placement: left base at y = +0.4, right at -0.4.
        np.testing.assert_allclose(left.data.body("left/base").xpos, [0, 0.4, 0], atol=1e-9)
        np.testing.assert_allclose(right.data.body("right/base").xpos, [0, -0.4, 0], atol=1e-9)

        robot.reset()
        t0 = robot.now()
        target = np.array(HOME * 2)
        target[0] = 0.5  # left/shoulder_pan only
        for _ in range(60):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=target))
        # One world step per command, not one per arm: a step is the 30 Hz period
        # rounded to whole 2 ms physics steps (17, 0.034 s), as for MujocoRobot.
        world = left.world
        step = world.substeps * m.opt.timestep
        assert world.substeps == round((1 / 30) / m.opt.timestep)
        assert robot.now() - t0 == pytest.approx(60 * step, abs=1e-9)
        q = robot.get_observation().joint_pos
        assert q[0] == pytest.approx(0.5, abs=0.02)
        assert q[6] == pytest.approx(0.0, abs=0.02)  # right arm held
        np.testing.assert_allclose(q[:6][1:], HOME[1:], atol=0.03)
    finally:
        robot.disconnect()


def test_an_unmentioned_arm_still_steps_with_the_world():
    robot = _dual()
    robot.connect()
    try:
        robot.reset()
        world = _views(robot)["left/"].world
        t0 = robot.now()
        right = Action(mode=ControlMode.POSITION, joint_target=np.array(HOME))
        for _ in range(15):
            robot.send_action(Action(parts={"right": right}))  # left idles
        assert robot.now() - t0 == pytest.approx(15 * world.substeps * world.model.opt.timestep,
                                                 abs=1e-9)
    finally:
        robot.disconnect()


def test_servo_actuators_become_pd_motors_with_the_force_range_kept():
    robot = _dual()
    robot.connect()
    try:
        left = _views(robot)["left/"]
        m = left.model
        a = left._act[0]
        assert m.actuator_biastype[a] == mujoco.mjtBias.mjBIAS_AFFINE
        assert not m.actuator_ctrllimited[a]
        np.testing.assert_allclose(m.actuator_forcerange[a], [-150, 150])
        np.testing.assert_allclose(m.actuator_forcerange[left._act[5]], [-28, 28])
    finally:
        robot.disconnect()


def test_scene_and_unknown_sim_keys(tmp_path):
    scene = tmp_path / "table.xml"
    scene.write_text('<mujoco><worldbody><geom name="table" type="box" size="0.5 0.5 0.02" '
                     'pos="0.5 0 -0.02"/></worldbody></mujoco>')
    robot = _dual(scene={"mjcf": str(scene)})
    robot.connect()
    try:
        m = _views(robot)["left/"].model
        assert m.geom("table").id >= 0
    finally:
        robot.disconnect()
    with pytest.raises(ValueError, match="not a body of this robot"):
        _dual(fixed_base=["middle/body"])


def test_scene_camera_sees_both_arms():
    # Optical frame (z forward, y down) at x = 1.5 m, 0.5 m up, looking along -x:
    # z_opt = -x_world, x_opt = +y_world, y_opt = -z_world.
    from hirobot.geometry.transforms import matrix_to_quat

    quat = matrix_to_quat(np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], dtype=float))  # [x y z w]
    cfg = {"defaults": ["robots/ur5e_dual"],
           "sim": {"realtime": False, "ramp_seconds": 0.2},
           "assembly": {"parts": {"left": {"overrides": {"body": MODEL}},
                                  "right": {"overrides": {"body": MODEL}},
                                  "scene": {"device": "camera", "width": 160, "height": 120,
                                            "fovy": 60}},
                        "placement": {"scene": {"pose": [1.5, 0, 0.5, *quat]}}}}
    robot = make_robot(cfg)
    robot.connect()
    try:
        image = robot.get_observation().images.get("scene")
        if image is None:
            pytest.skip("no OpenGL context for MuJoCo rendering on this machine")
        assert image.shape == (120, 160, 3)
        # The arms (left at y = +0.4, right at -0.4) appear right and left of centre
        # in the image (x_opt = +y_world): each half differs from the empty background.
        background = image[0, 0].astype(int)
        diff = np.abs(image.astype(int) - background).sum(axis=2) > 30
        assert diff[:, :70].any() and diff[:, 90:].any()
    finally:
        robot.disconnect()


def test_scene_depth_camera_measures_the_floor_with_its_frame():
    # Two scene cameras 1.5 m above the floor (z = 0), 3 m from the arms, looking straight
    # down (optical x = +x, z = -z: quat [1, 0, 0, 0]). Only "rgbd" declares depth.
    down = [1, 0, 0, 0]
    cams = {"rgbd": {"device": "camera", "width": 40, "height": 30, "fovy": 30, "fps": 10,
                     "depth": True},
            "rgb": {"device": "camera", "width": 40, "height": 30, "fovy": 30}}
    cfg = {"defaults": ["robots/ur5e_dual"],
           "sim": {"realtime": False, "ramp_seconds": 0.2},
           "assembly": {"parts": {"left": {"overrides": {"body": MODEL}},
                                  "right": {"overrides": {"body": MODEL}}, **cams},
                        "placement": {"rgbd": {"pose": [3, 0, 1.5, *down]},
                                      "rgb": {"pose": [3, 1, 1.5, *down]}}}}
    robot = make_robot(cfg)
    robot.connect()
    try:
        obs = robot.get_observation()
        if "rgbd" not in obs.images:
            pytest.skip("no OpenGL context for MuJoCo rendering on this machine")
        assert set(obs.depth) == {"rgbd"} and "rgb" in obs.images
        depth = obs.depth["rgbd"]
        assert depth.shape == (30, 40) and depth.dtype == np.float32
        np.testing.assert_allclose(depth, 1.5, atol=0.01)   # z, not range: flat everywhere
        assert robot.camera_info("rgbd").depth and not robot.camera_info("rgb").depth
        hold = Action(joint_target=obs.joint_pos.copy())
        seen = [obs]
        for _ in range(4):   # 30 Hz, 0.13 s: frames at 0 and 0.1 s
            robot.send_action(hold)
            seen.append(robot.get_observation())
        assert [o.stamps["rgbd"].seq for o in seen] == [1, 1, 1, 2, 2]
        assert seen[2].depth["rgbd"] is seen[0].depth["rgbd"]
        assert seen[3].depth["rgbd"] is not seen[2].depth["rgbd"]
        assert seen[3].images["rgbd"] is not seen[2].images["rgbd"]
    finally:
        robot.disconnect()


def test_cameras_in_one_world_keep_their_own_frame_rates():
    # Two scene cameras in the shared world: "slow" declares 10 fps, "every" has none
    # and sim.camera_fps: null renders it on every observation. A reset re-renders both.
    cams = {"slow": {"device": "camera", "width": 32, "height": 24, "fps": 10},
            "every": {"device": "camera", "width": 32, "height": 24}}
    cfg = {"defaults": ["robots/ur5e_dual"],
           "sim": {"realtime": False, "ramp_seconds": 0.2, "camera_fps": None},
           "assembly": {"parts": {"left": {"overrides": {"body": MODEL}},
                                  "right": {"overrides": {"body": MODEL}}, **cams},
                        "placement": {"slow": {"pose": [1.5, 0, 0.5, 0, 0, 0, 1]},
                                      "every": {"pose": [0, 1.5, 0.5, 0, 0, 0, 1]}}}}
    robot = make_robot(cfg)
    robot.connect()
    try:
        obs = robot.get_observation()
        if "slow" not in obs.images:
            pytest.skip("no OpenGL context for MuJoCo rendering on this machine")
        hold = Action(joint_target=obs.joint_pos.copy())
        seen = [obs]
        assert robot.embodiment.control_hz == 30
        for _ in range(8):   # 30 Hz, 0.27 s: "slow" is due at 0, 0.1 and 0.2 s
            robot.send_action(hold)
            seen.append(robot.get_observation())
        slow = [o.stamps["slow"].seq for o in seen]
        every = [o.stamps["every"].seq for o in seen]
        assert slow == [1] * 3 + [2] * 3 + [3] * 3 and every == list(range(1, 10))
        assert seen[1].images["slow"] is seen[0].images["slow"]
        robot.reset()
        obs = robot.get_observation()
        assert obs.stamps["slow"].seq == 4 and obs.stamps["slow"].t == robot.now()
    finally:
        robot.disconnect()


# ---------------------------------------------------------------- sim grippers

_MENAGERIE = Path.home() / ".cache/hirobot/assets/menagerie"


def _needs(*models):
    missing = [m for m in models if not (_MENAGERIE / m).is_file()]
    return pytest.mark.skipif(bool(missing), reason=f"MJCF not found: {missing}")


def _drive(robot, ee, opening, steps, mode=ControlMode.POSITION):
    q = robot.get_observation().joint_pos
    target = q if mode == ControlMode.POSITION else np.zeros_like(q)
    for _ in range(steps):
        robot.send_action(Action(mode=mode, joint_target=target, gripper={ee: opening}))
    return robot.get_observation().gripper[ee]


_GRIPPER_CASES = [
    pytest.param("agilex_piper", "ee", id="piper",
                 marks=_needs("agilex_piper/piper.xml")),
    pytest.param("trossen_wx250s", "ee", id="wx250s",
                 marks=_needs("trossen_wx250s/wx250s.xml")),
    pytest.param("ur_ur5e_robotiq", "gripper", id="ur5e_robotiq",
                 marks=_needs("universal_robots_ur5e/ur5e.xml", "robotiq_2f85/2f85.xml")),
    pytest.param("agilex_piper_dual_mujoco", "right/ee", id="piper_dual",
                 marks=_needs("agilex_piper/piper.xml")),
    pytest.param("franka_fr3_hand_mujoco", "ee", id="fr3_hand",
                 marks=_needs("franka_emika_panda/fr3_hand_hirobot.xml")),
]


@pytest.mark.filterwarnings("ignore:Attaching a spec with an empty prefix")
@pytest.mark.parametrize("config, ee", _GRIPPER_CASES)
def test_action_gripper_moves_the_sim_fingers_in_every_mode(config, ee):
    robot = make_robot(config, sim={"realtime": False, "ramp_seconds": 0.1})
    robot.connect()
    try:
        robot.reset()
        assert ee in robot.get_observation().gripper
        assert _drive(robot, ee, 0.0, 60) < 0.05
        assert _drive(robot, ee, 1.0, 60, ControlMode.VELOCITY) > 0.95
        assert _drive(robot, ee, 0.5, 60) == pytest.approx(0.5, abs=0.05)
    finally:
        robot.disconnect()


@_needs("agilex_piper/piper.xml")
def test_dual_piper_on_its_table():
    """Two arms, their wrist cameras and a scene camera, the shipped table scene,
    and each gripper moving alone."""
    robot = make_robot("agilex_piper_dual_mujoco", sim={"realtime": False, "ramp_seconds": 0.1})
    assert [c.name for c in robot.embodiment.cameras] == ["left/wrist", "right/wrist", "scene"]
    robot.connect()
    try:
        robot.reset()
        m = robot.model
        assert m.body("table").id >= 0 and m.body("red_block").id >= 0  # pkg:// scene
        obs = robot.get_observation()
        assert {k: v.shape for k, v in obs.images.items()} == {
            "left/wrist": (480, 848, 3), "right/wrist": (480, 848, 3), "scene": (480, 640, 3)}
        # 0.5 m apart, same facing
        np.testing.assert_allclose(obs.ee_poses["left/ee"] - obs.ee_poses["right/ee"],
                                   [0, 0.5, 0, 0, 0, 0, 0], atol=1e-6)
        q = obs.joint_pos
        for _ in range(80):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q,
                                     gripper={"left/ee": 1.0, "right/ee": 0.0}))
        obs = robot.get_observation()
        assert obs.gripper["left/ee"] > 0.95 and obs.gripper["right/ee"] < 0.05
        np.testing.assert_allclose(obs.joint_pos, q, atol=0.02)
    finally:
        robot.disconnect()


@pytest.mark.filterwarnings("ignore:Attaching a spec with an empty prefix")
@_needs("franka_emika_panda/fr3_hand_hirobot.xml")
def test_fr3_hand_starts_above_the_table_with_three_cameras():
    robot = make_robot("franka_fr3_hand_mujoco", sim={"realtime": False, "ramp_seconds": 0.1})
    robot.connect()
    try:
        robot.reset()
        obs = robot.get_observation()
        assert set(obs.images) == {"wrist", "left", "right"}
        # the fingertip centre 20 cm above the table, between the blocks, hand pointing down
        np.testing.assert_allclose(obs.ee_poses["ee"][:3], [0.35, 0.0, 0.20], atol=0.01)
        np.testing.assert_allclose(np.abs(obs.ee_poses["ee"][3:]), [1, 0, 0, 0], atol=0.01)
        assert robot.model.actuator("panda_actuator8").id >= 0
    finally:
        robot.disconnect()


def test_sim_scene_from_a_package_path():
    from hirobot.loading.tree import load_robot

    spec = load_robot({"defaults": ["robots/agilex_piper_dual_mujoco"]})
    scene = spec.sim["scene"]["mjcf"]
    assert scene.endswith("configs/scenes/table.xml") and os.path.isfile(scene)


@pytest.mark.parametrize("config", [
    pytest.param("agilex_piper", marks=_needs("agilex_piper/piper.xml")),
    pytest.param("trossen_wx250s", marks=_needs("trossen_wx250s/wx250s.xml"))])
def test_single_robot_driver_moves_the_body_mjcf_gripper(config):
    robot = make_robot(config, overrides={"body": {"driver": {
        "type": "mujoco", "realtime": False, "ramp_seconds": 0.1}}}, sim=False)
    robot.connect()
    try:
        robot.reset()
        assert _drive(robot, "ee", 1.0, 100) > 0.95
        assert _drive(robot, "ee", 0.0, 100) < 0.05
    finally:
        robot.disconnect()


@_needs("trossen_wx250s/wx250s.xml")
def test_gripper_alone_does_not_move_the_arm_and_out_of_range_is_refused():
    robot = make_robot("trossen_wx250s", sim={"realtime": False, "ramp_seconds": 0.1})
    robot.connect()
    try:
        robot.reset()
        q0 = robot.get_observation().joint_pos
        for _ in range(60):
            robot.send_action(Action(gripper={"ee": 1.0}))
        obs = robot.get_observation()
        assert obs.gripper["ee"] > 0.95
        np.testing.assert_allclose(obs.joint_pos, q0, atol=0.02)
        with pytest.raises(ValueError):
            robot.send_action(Action(gripper={"ee": 1.5}))
    finally:
        robot.disconnect()


def test_gripper_sim_schema_is_checked():
    from hirobot.loading.tree import _gripper_sim

    ok = _gripper_sim({"actuator": "a", "ctrl": [0, 1], "joint": "j", "qpos": [0, 0.04]}, "x")
    assert ok == {"actuator": "a", "ctrl": [0.0, 1.0], "joint": "j", "qpos": [0.0, 0.04]}
    for bad in ({"actuator": "a", "ctrl": [0, 1], "joint": "j"},
                {"actuator": "a", "ctrl": [1, 1], "joint": "j", "qpos": [0, 1]},
                {"actuator": "a", "ctrl": [0, 1], "joint": "j", "qpos": [0, 1], "x": 1}):
        with pytest.raises(ValueError):
            _gripper_sim(bad, "x")


def test_model_grippers_must_name_a_gripper_frame():
    cfg = {"defaults": ["robots/agilex_piper"], "assembly": {"parts": {"body": {"overrides": {
        "model": {"grippers": {"wrist": {"actuator": "gripper", "ctrl": [0, 0.035],
                                         "joint": "joint7", "qpos": [0, 0.035]}}}}}}}}
    with pytest.raises(ValueError, match="not in grippers"):
        make_robot(cfg)
