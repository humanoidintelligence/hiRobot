"""``mink_ik`` on assemblies and shared frames.

Covers the parts of the layer that work on a whole assembly simulated in one world
(``franka_ur5e_dual`` with ``sim=True``: the world's model, ``RobotAssembly.model`` and
``part_frame``), two end-effectors on one link moving together, and joints the robot
does not drive whose ``qpos0`` is outside their range (the WidowX 250 fingers).

The assembly and WidowX tests use the MuJoCo Menagerie MJCFs under
~/.cache/hirobot/assets/menagerie/ (``python -m hirobot.assets fetch``) and skip
without them; every test that solves IK skips without mink.
"""

from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, Embodiment, make_robot

mujoco = pytest.importorskip("mujoco")

MENAGERIE = Path.home() / ".cache/hirobot/assets/menagerie"
UR5E = MENAGERIE / "universal_robots_ur5e/ur5e.xml"
FR3 = MENAGERIE / "franka_fr3/fr3_hirobot.xml"
WX250S = MENAGERIE / "trossen_wx250s/wx250s.xml"
needs_dual = pytest.mark.skipif(not (UR5E.is_file() and FR3.is_file()),
                                reason="UR5e or FR3 MJCF missing")
PIPER = MENAGERIE / "agilex_piper/piper.xml"


@pytest.fixture
def mink():
    return pytest.importorskip("mink")


@pytest.fixture
def dual(mink):
    """``franka_ur5e_dual`` in one simulated world, a root ``mink_ik`` (no model, no frames)."""
    from hirobot.layers.mink_ik import MinkIkLayer

    robot = make_robot("franka_ur5e_dual", sim={"realtime": False})
    layer = MinkIkLayer(robot)
    layer.connect()
    try:
        layer.reset()
        yield robot, layer
    finally:
        layer.disconnect()


# ----------------------------------------------------------- RobotAssembly.model


@needs_dual
def test_assembly_model_is_the_shared_world_in_sim(dual):
    robot, layer = dual
    model = robot.model
    assert isinstance(model, mujoco.MjModel)
    names = {model.joint(j).name for j in range(model.njnt)}
    assert {"left/joint1", "left/joint7", "right/shoulder_pan_joint"} <= names
    assert layer.model is model  # a layer reads the robot's model


def test_assembly_model_is_none_on_hardware():
    robot = make_robot("franka_ur5e_dual", sim=False)  # not connected: no SDK call
    assert type(robot).__name__ == "RobotAssembly"
    assert robot.model is None


# ------------------------------------------------------------------- part_frame


def test_part_frame_is_the_placement():
    robot = make_robot("franka_ur5e_dual", sim=False)
    np.testing.assert_allclose(robot.part_frame("left"), [0, 0.4, 0, 0, 0, 0, 1])
    np.testing.assert_allclose(robot.part_frame("right"), [0, -0.4, 0, 0, 0, 0, 1])
    with pytest.raises(KeyError, match="no part 'nope'"):
        robot.part_frame("nope")
    with pytest.raises(KeyError):
        robot.part_frame("")


def test_part_frame_composes_a_nested_path():
    cell = {"assembly": {"name": "cell", "parts": {"arms": {"from": "robots/ur5e_dual"}},
                         "placement": {"arms": {"pose": [1.0, 0, 0, 0, 0, 0.7071068, 0.7071068]}}}}
    robot = make_robot(cell, sim=False)
    # arms at x = 1 turned +90 deg about z; left at y = +0.4 in arms, so x = 1 - 0.4.
    np.testing.assert_allclose(robot.part_frame("arms/left")[:3], [0.6, 0, 0], atol=1e-6)
    np.testing.assert_allclose(robot.part_frame("arms/left")[3:],
                               [0, 0, 0.7071068, 0.7071068], atol=1e-6)


def test_part_frame_on_a_robot_without_parts(mink, tmp_path):
    from tests.test_mink_ik import _layer

    layer = _layer(tmp_path)
    with pytest.raises(KeyError, match="no parts"):
        layer.part_frame("left")


# ---------------------------------------------- the dual arm, in the world model


@needs_dual
def test_dual_frames_default_to_the_end_effectors(dual):
    robot, layer = dual
    assert layer.cartesian_targets == ("left/ee", "right/tcp")
    ours = layer.get_observation().ee_poses
    theirs = robot.get_observation().ee_poses  # the assembly's frame: placements applied
    for ee in layer.cartesian_targets:
        np.testing.assert_allclose(ours[ee][:3], theirs[ee][:3], atol=1e-6)
        # q and -q are one rotation
        assert abs(float(np.dot(ours[ee][3:], theirs[ee][3:]))) == pytest.approx(1.0, abs=1e-9)


@needs_dual
@pytest.mark.parametrize("ee", ["left/ee", "right/tcp"])
def test_dual_each_arm_reaches_its_target(dual, ee):
    _, layer = dual
    start = layer.get_observation().ee_poses
    other = next(e for e in layer.cartesian_targets if e != ee)
    target = start[ee].copy()
    target[0] += 0.03
    for _ in range(60):
        layer.send_action(Action(mode=ControlMode.CARTESIAN, ee_targets={ee: target}))
    assert layer.stats["failures"] == 0
    layer._ik["fk"].update(layer._q)  # the commanded configuration
    solved = layer._poses(layer._ik["fk"])
    assert np.linalg.norm(solved[ee][:3] - target[:3]) < 2e-3
    assert np.linalg.norm(solved[other][:3] - start[other][:3]) < 2e-3  # kept its target
    for _ in range(30):
        layer.idle_step()
    measured = layer.get_observation().ee_poses[ee]
    assert np.linalg.norm(measured[:3] - target[:3]) < 0.02


@needs_dual
def test_dual_frames_named_by_part(mink):
    """hiUI's form: ``frames: {left/<ee>: {name: left/<link>}}`` on the world model."""
    from hirobot.layers.mink_ik import MinkIkLayer

    robot = make_robot("franka_ur5e_dual", sim={"realtime": False})
    layer = MinkIkLayer(robot, frames={"left/ee": {"name": "left/fr3_link7"},
                                       "right/tcp": {"name": "right/wrist_3_link"}})
    layer.connect()
    try:
        layer.reset()
        start = layer.get_observation().ee_poses["right/tcp"]
        target = start.copy()
        target[2] += 0.03
        for _ in range(60):
            layer.send_action(Action(mode=ControlMode.CARTESIAN,
                                     ee_targets={"right/tcp": target}))
        assert layer.stats["failures"] == 0
        layer._ik["fk"].update(layer._q)
        solved = layer._poses(layer._ik["fk"])["right/tcp"]
        assert np.linalg.norm(solved[:3] - target[:3]) < 2e-3
    finally:
        layer.disconnect()


# ------------------------------------------------- two end-effectors on one link


def _two_on_one_link(tmp_path):
    """The test arm of test_mink_ik with ``tcp`` and ``flange`` both on ``link6``."""
    from hirobot.drivers.sim.mujoco.driver import MujocoRobot
    from hirobot.layers.mink_ik import MinkIkLayer
    from tests.test_mink_ik import JOINTS, _xml

    emb = Embodiment(name="ik-arm", kind="arm", control_hz=50,
                     joints=[{"name": n} for n in JOINTS],
                     end_effectors=[{"name": "tcp", "frame": {"body": "link6",
                                                              "pos": [0.03, 0.0, 0.0]}},
                                    {"name": "flange", "frame": {"body": "link6"}}])
    sim = MujocoRobot(emb, model_path=_xml(tmp_path), realtime=False, ramp_seconds=0.0,
                      default_kp=200.0, default_kd=5.0,
                      initial_joint_pos=[0.0, -0.4, 0.8, 0.0, -0.4, 0.0])
    layer = MinkIkLayer(sim)
    layer.connect()
    layer.reset()
    return layer


@pytest.mark.parametrize("mode", [ControlMode.CARTESIAN_DELTA, ControlMode.CARTESIAN])
def test_end_effectors_on_one_link_move_together(tmp_path, mink, mode):
    layer = _two_on_one_link(tmp_path)
    try:
        start = layer.get_observation().ee_poses
        step = np.array([0.0, 0.001, 0.0])
        for i in range(1, 31):
            if mode == ControlMode.CARTESIAN_DELTA:
                action = Action(mode=mode, ee_targets={"tcp": np.r_[step, 0, 0, 0]})
            else:
                pose = start["tcp"].copy()
                pose[:3] += i * step
                action = Action(mode=mode, ee_targets={"tcp": pose})
            layer.send_action(action)
        # The flange's target followed the tcp's: no task holds it back.
        np.testing.assert_allclose(layer._targets["flange"][:3] - start["flange"][:3],
                                   [0, 0.03, 0], atol=1e-9)
        layer._ik["fk"].update(layer._q)
        solved = layer._poses(layer._ik["fk"])
        assert np.linalg.norm(solved["tcp"][:3] - start["tcp"][:3] - [0, 0.03, 0]) < 1e-3
        assert np.linalg.norm(solved["flange"][:3] - start["flange"][:3] - [0, 0.03, 0]) < 1e-3
    finally:
        layer.disconnect()


def test_naming_both_end_effectors_on_one_link_keeps_both(tmp_path, mink):
    layer = _two_on_one_link(tmp_path)
    try:
        start = layer.get_observation().ee_poses
        tcp, flange = start["tcp"].copy(), start["flange"].copy()
        tcp[1] += 0.01
        flange[1] += 0.01
        layer.send_action(Action(mode=ControlMode.CARTESIAN,
                                 ee_targets={"tcp": tcp, "flange": flange}))
        np.testing.assert_allclose(layer._targets["flange"], flange)
        np.testing.assert_allclose(layer._targets["tcp"], tcp)
    finally:
        layer.disconnect()


# --------------------------------------- joints the robot does not drive (WidowX)


@pytest.mark.skipif(not WX250S.is_file(), reason=f"WidowX 250 MJCF not found at {WX250S}")
def test_undriven_joints_are_clipped_into_range(mink):
    from hirobot.layers.mink_ik import MinkIkLayer

    robot = make_robot("trossen_wx250s_mujoco")
    layer = MinkIkLayer(robot)
    layer.connect()
    try:
        layer.reset()
        ik = layer._ik
        model = ik["model"]
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "left_finger")
        adr = int(model.jnt_qposadr[jid])
        lo, hi = model.jnt_range[jid]
        assert not lo <= model.qpos0[adr] <= hi  # the MJCF's qpos0 (0) is off its range
        assert lo <= ik["q0"][adr] <= hi
        start = layer.get_observation().ee_poses["ee"]
        for _ in range(40):
            layer.send_action(Action(mode=ControlMode.CARTESIAN_DELTA,
                                     ee_targets={"ee": np.array([0, 0, 0.001, 0, 0, 0])}))
        assert layer.stats["failures"] == 0  # every QP was feasible
        layer._ik["fk"].update(layer._q)
        solved = layer._poses(layer._ik["fk"])["ee"]
        assert solved[2] - start[2] == pytest.approx(0.04, abs=0.005)
    finally:
        layer.disconnect()


# ------------------------------------------------- two PiPERs, as hiUI stacks them


@pytest.mark.skipif(not PIPER.is_file(), reason="PiPER MJCF missing")
def test_dual_piper_solves_both_arms_on_the_world_model(mink):
    """``agilex_piper_dual_mujoco_ik``: ``layers: [{type: mink_ik}]``, no frames given."""
    robot = make_robot("agilex_piper_dual_mujoco_ik", sim={"realtime": False, "ramp_seconds": 0.1})
    robot.connect()
    try:
        robot.reset()
        assert robot.cartesian_targets == ("left/ee", "right/ee")
        assert robot.model is robot.inner.model  # the assembly's (shared world) model
        start = robot.get_observation().ee_poses
        target = {ee: pose.copy() for ee, pose in start.items()}
        target["left/ee"][[0, 2]] += [0.04, -0.05]
        target["right/ee"][[1, 2]] += [0.04, -0.05]
        for _ in range(120):
            robot.send_action(Action(mode=ControlMode.CARTESIAN, ee_targets=target,
                                     gripper={"left/ee": 1.0, "right/ee": 0.0}))
        assert robot.stats["failures"] == 0
        obs = robot.get_observation()
        for ee in target:
            assert np.linalg.norm(obs.ee_poses[ee][:3] - target[ee][:3]) < 0.01
        assert obs.gripper["left/ee"] > 0.95 and obs.gripper["right/ee"] < 0.05
    finally:
        robot.disconnect()


@pytest.mark.skipif(not (MENAGERIE / "franka_emika_panda/fr3_hand_hirobot.xml").is_file(),
                    reason="FR3 + hand MJCF missing")
def test_fr3_hand_tcp_follows_a_cartesian_target(mink):
    """``franka_fr3_hand_mujoco_ik``."""
    robot = make_robot("franka_fr3_hand_mujoco_ik", sim={"realtime": False, "ramp_seconds": 0.1})
    robot.connect()
    try:
        robot.reset()
        target = robot.get_observation().ee_poses["ee"].copy()
        target[[0, 2]] += [0.05, -0.08]
        for _ in range(120):
            robot.send_action(Action(mode=ControlMode.CARTESIAN, ee_targets={"ee": target},
                                     gripper={"ee": 0.0}))
        obs = robot.get_observation()
        assert np.linalg.norm(obs.ee_poses["ee"][:3] - target[:3]) < 0.01
        assert obs.gripper["ee"] < 0.05
    finally:
        robot.disconnect()
