"""camera_pose_in_base: a camera on a moving link, in the base frame, at an observation."""

import os

import numpy as np
import pytest

from hirobot import (
    Camera,
    CameraInfo,
    CameraMount,
    Embodiment,
    Joint,
    ModelRef,
    Observation,
    camera_pose_in_base,
)
from hirobot.geometry.transforms import quat_multiply, rotate

# A floating base at (5, 0, 1), a yaw joint at the base, and a head link 0.2 m ahead
# with a pitch joint on it. The base's pose in the file must not matter.
HEAD = """
<mujoco>
  <worldbody>
    <body name="pelvis" pos="5 0 1" quat="0.9238795 0 0 0.3826834">
      <freejoint name="root"/>
      <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
      <body name="torso" pos="0 0 0.3">
        <joint name="waist_yaw_joint" axis="0 0 1"/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
        <body name="head" pos="0.2 0 0">
          <joint name="neck_pitch_joint" axis="0 1 0"/>
          <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/>
        </body>
      </body>
    </body>
  </worldbody>
</mujoco>
"""

# Optical frame looking along the head link's +x (z forward, x right, y down).
FORWARD = (-0.5, 0.5, -0.5, 0.5)
MOUNT = CameraMount(body="head", pos=(0.05, 0.0, 0.1), quat=FORWARD)
G1 = "~/.cache/hirobot/assets/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.xml"


def _emb(path, mount=MOUNT, joints=("neck_pitch", "waist_yaw", "hand"), kind="mjcf"):
    return Embodiment(name="t", joints=[Joint(name=j) for j in joints],
                      cameras=[Camera(name="head", width=4, height=3, mount=mount)],
                      model=None if path is None else ModelRef(kind=kind, path=path))


def _write(tmp_path, text=HEAD):
    p = tmp_path / "m.xml"
    p.write_text(text)
    return str(p)


def _obs(neck=0.0, waist=0.0, hand=0.0):
    return Observation(joint_pos=np.array([neck, waist, hand]))


def _same_quat(a, b, atol=1e-9):
    return np.allclose(a, b, atol=atol) or np.allclose(a, -np.asarray(b), atol=atol)


def test_pose_follows_the_joints_by_name(tmp_path):
    emb = _emb(_write(tmp_path))
    pos, quat = camera_pose_in_base(emb, "head", _obs())
    # Base at identity: torso 0.3 up, head 0.2 ahead, the mount on top.
    assert np.allclose(pos, [0.25, 0.0, 0.4])
    assert _same_quat(quat, FORWARD)

    yaw = np.pi / 2
    pos, quat = camera_pose_in_base(emb, "head", _obs(waist=yaw))
    assert np.allclose(pos, [0.0, 0.25, 0.4])
    yaw_q = [0, 0, np.sin(yaw / 2), np.cos(yaw / 2)]
    assert _same_quat(quat, quat_multiply(yaw_q, FORWARD))

    pitch = 0.4   # +y pitch tips the camera down; the mount offset swings with it
    pos, quat = camera_pose_in_base(emb, "head", _obs(neck=pitch))
    pitch_q = [0, np.sin(pitch / 2), 0, np.cos(pitch / 2)]
    assert np.allclose(pos, [0.2, 0, 0.3] + rotate(pitch_q, [0.05, 0, 0.1]))
    assert _same_quat(quat, quat_multiply(pitch_q, FORWARD))
    # The optical axis (camera z) points down-forward.
    z = rotate(quat, [0, 0, 1])
    assert np.allclose(z, [np.cos(pitch), 0, -np.sin(pitch)])

    # The hand joint (not in the model) does not matter.
    assert np.allclose(camera_pose_in_base(emb, "head", _obs(neck=pitch, hand=1.0))[0], pos)


def test_robot_source_uses_camera_info(tmp_path):
    emb = _emb(_write(tmp_path))
    calibrated = CameraMount(body="torso", pos=(0.1, 0.0, 0.0))

    class FakeRobot:
        embodiment = emb

        def camera_info(self, name):
            assert name == "head"
            return CameraInfo(name=name, mount=calibrated)

    pos, quat = camera_pose_in_base(FakeRobot(), "head", _obs(waist=np.pi / 2))
    assert np.allclose(pos, [0.0, 0.1, 0.3])
    # An explicit mount wins.
    pos, _ = camera_pose_in_base(FakeRobot(), "head", _obs(), mount=MOUNT)
    assert np.allclose(pos, [0.25, 0.0, 0.4])


def test_fixed_base_root_is_the_base(tmp_path):
    # No free joint: the top-level body's pose in the file is still divided out.
    path = _write(tmp_path, HEAD.replace('<freejoint name="root"/>', ""))
    pos, quat = camera_pose_in_base(_emb(path), "head", _obs(waist=np.pi / 2))
    assert np.allclose(pos, [0.0, 0.25, 0.4])
    # A world camera of a fixed-base robot, in the base frame.
    world = CameraMount(body="world", pos=(5.0, 0.0, 2.0))
    pos, quat = camera_pose_in_base(_emb(path, mount=world), "head", _obs())
    yaw45 = [0, 0, -np.sin(np.pi / 8), np.cos(np.pi / 8)]
    assert np.allclose(pos, rotate(yaw45, [0.0, 0.0, 1.0]))
    assert _same_quat(quat, yaw45)


@pytest.mark.parametrize("change, match", [
    (dict(mount=None), "has no mount"),
    (dict(path=None), "has no model"),
    (dict(kind="urdf"), "needs an MJCF model"),
    (dict(mount=CameraMount(body="nose")), "'nose' is not a body"),
    (dict(mount=CameraMount(body="world")), "fixed in the world"),
    (dict(joints=("neck_pitch", "elbow", "hand")), r"\['waist_yaw_joint'\] move"),
])
def test_errors(tmp_path, change, match):
    args = dict(path=_write(tmp_path))
    args.update(change)
    emb = _emb(**args)
    with pytest.raises(ValueError, match=match):
        camera_pose_in_base(emb, "head", _obs())


def test_input_errors(tmp_path):
    emb = _emb(_write(tmp_path))
    with pytest.raises(KeyError, match="no camera 'wrist'"):
        camera_pose_in_base(emb, "wrist", _obs())
    with pytest.raises(ValueError, match="joint_pos is None"):
        camera_pose_in_base(emb, "head", Observation())
    with pytest.raises(ValueError, match="has shape"):
        camera_pose_in_base(emb, "head", Observation(joint_pos=np.zeros(2)))


def test_backends_agree(tmp_path):
    pytest.importorskip("mujoco")
    emb = _emb(_write(tmp_path))
    for q in np.random.default_rng(0).uniform(-1.5, 1.5, (10, 3)):
        a = camera_pose_in_base(emb, "head", Observation(joint_pos=q))
        b = camera_pose_in_base(emb, "head", Observation(joint_pos=q), backend="mujoco")
        assert np.allclose(a[0], b[0], atol=1e-12) and _same_quat(a[1], b[1])


def _g1():
    if not os.path.isfile(os.path.expanduser(G1)):
        pytest.skip("G1 model not present (fetched on demand)")
    from hirobot import load_embodiment

    emb = load_embodiment("unitree_g1")
    if emb.model is None or os.path.normpath(emb.model.path) != os.path.normpath(
            os.path.expanduser(G1)):
        pytest.skip("unitree_g1 points at another model")
    return emb


def test_g1_head_camera_moves_with_the_waist():
    emb = _g1()
    names = emb.joint_names
    q = np.zeros(len(names))
    rest = camera_pose_in_base(emb, "head", Observation(joint_pos=q))
    # The mount is on torso_link, so at zero waist it is the mount plus the
    # pelvis -> torso offset, looking forward and down.
    assert rest[0][2] > 0.3
    assert rotate(rest[1], [0, 0, 1])[0] > 0.5
    # Moving a leg does nothing; each waist joint moves the camera.
    q[names.index("left_knee")] = 1.0
    assert np.allclose(camera_pose_in_base(emb, "head", Observation(joint_pos=q))[0], rest[0])
    q[:] = 0
    for joint in ("waist_yaw", "waist_roll", "waist_pitch"):
        q[names.index(joint)] = 0.3
        moved = camera_pose_in_base(emb, "head", Observation(joint_pos=q))
        assert np.linalg.norm(moved[0] - rest[0]) > 0.01, joint
        q[names.index(joint)] = 0.0
    q[names.index("waist_yaw")] = 0.5
    yawed = camera_pose_in_base(emb, "head", Observation(joint_pos=q))
    # A yaw keeps the height and turns the optical axis left.
    assert np.isclose(yawed[0][2], rest[0][2])
    assert rotate(yawed[1], [0, 0, 1])[1] > rotate(rest[1], [0, 0, 1])[1]


def test_g1_backends_agree():
    pytest.importorskip("mujoco")
    emb = _g1()
    rng = np.random.default_rng(1)
    for q in rng.uniform(-0.5, 0.5, (5, len(emb.joint_names))):
        a = camera_pose_in_base(emb, "head", Observation(joint_pos=q))
        b = camera_pose_in_base(emb, "head", Observation(joint_pos=q), backend="mujoco")
        assert np.allclose(a[0], b[0], atol=1e-12) and _same_quat(a[1], b[1])


def test_matches_the_camera_the_mujoco_driver_places(tmp_path):
    """The pose is where the mujoco driver puts the camera it renders, relative to the base."""
    mujoco = pytest.importorskip("mujoco")
    from hirobot import get_body
    from hirobot.geometry.transforms import matrix_to_quat, pose_compose, pose_inverse

    xml = HEAD.replace("</worldbody>", """</worldbody>
  <actuator><motor joint="waist_yaw_joint"/><motor joint="neck_pitch_joint"/></actuator>""")
    emb = _emb(_write(tmp_path, xml), joints=("neck_pitch", "waist_yaw"))
    robot = get_body("mujoco")(emb, model_path=emb.model.path, realtime=False,
                               ramp_seconds=0.0, default_kp=50.0, default_kd=5.0)
    robot.connect()
    try:
        robot.set_state(np.array([0.3, -0.7]), base_orientation=[0.1, 0.2, 0.3, 0.9])
        obs = robot.get_observation()
        pos, quat = camera_pose_in_base(robot, "head", obs)
        m, d = robot.model, robot.data
        mujoco.mj_kinematics(m, d)
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "hirobot_head")
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
        # A MuJoCo camera looks along -z with y up: the optical frame is it turned
        # half a turn about x.
        cam = np.concatenate([d.cam_xpos[cid],
                              matrix_to_quat(d.cam_xmat[cid].reshape(3, 3) @ np.diag([1, -1, -1]))])
        base = np.concatenate([d.xpos[bid], d.xquat[bid][[1, 2, 3, 0]]])
        want = pose_compose(pose_inverse(base), cam)
        assert np.allclose(pos, want[:3], atol=1e-6)
        assert _same_quat(quat, want[3:], atol=1e-6)
        rest = camera_pose_in_base(robot, "head", Observation(joint_pos=np.zeros(2)))
        assert not np.allclose(pos, rest[0])
    finally:
        robot.disconnect()
