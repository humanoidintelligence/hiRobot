"""``Action.joint_velocity``: the dq* of a position command, where it is taken and refused."""

import numpy as np
import pytest

from hirobot import Action, ControlMode, Embodiment, SafetyError, SafetyGate, get_body, \
    load_embodiment
from hirobot.mcp.convert import action_from_json

EMB = Embodiment(name="two", kind="arm", floating_base=False, control_hz=50,
                 joints=[{"name": "a"}, {"name": "b"}])


def _pd(**kw):
    return Action(mode=ControlMode.PD, joint_target=np.zeros(2), **kw)


def test_action_validation():
    _pd(joint_velocity=np.ones(2))
    Action(mode=ControlMode.POSITION, joint_target=np.zeros(2), joint_velocity=np.ones(2))
    with pytest.raises(ValueError, match="takes none"):
        Action(mode=ControlMode.VELOCITY, joint_target=np.zeros(2), joint_velocity=np.ones(2))
    with pytest.raises(ValueError, match="takes none"):
        Action(mode=ControlMode.TORQUE, joint_target=np.zeros(2), joint_velocity=np.ones(2))
    with pytest.raises(ValueError, match="needs joint_target"):
        Action(mode=ControlMode.PD, joint_velocity=np.ones(2))
    with pytest.raises(ValueError, match="needs joint_names"):
        Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3),
               joint_velocity=np.ones(1))
    Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3), joint_names=["a"],
           joint_target=np.zeros(1), joint_velocity=np.ones(1))
    with pytest.raises(ValueError, match="no other command fields"):
        Action(parts={"x": _pd()}, joint_velocity=np.ones(2))


def test_gate_checks_shape_and_finite():
    gate = SafetyGate.from_embodiment(EMB)
    assert gate.check(_pd(joint_velocity=np.array([1.0, 2.0])), EMB).allowed
    v = gate.check(_pd(joint_velocity=np.ones(3)), EMB)
    assert not v.allowed and "joint_velocity has shape (3,)" in v.reason
    v = gate.check(_pd(joint_velocity=np.array([1.0, np.nan])), EMB)
    assert not v.allowed and "joint_velocity" in v.reason
    named = Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3), joint_names=["a"],
                   joint_target=np.zeros(1), joint_velocity=np.ones(2))
    assert not gate.check(named, EMB).allowed


def test_robots_without_it_refuse():
    robot = get_body("toy")(EMB)
    robot.connect()
    assert not robot.accepts_joint_velocity
    with pytest.raises(SafetyError, match="takes no Action.joint_velocity"):
        robot.send_action(_pd(joint_velocity=np.ones(2)))
    robot.send_action(_pd())  # without it, as before
    robot.disconnect()


def test_mcp_takes_it_by_name():
    a = action_from_json({"mode": "pd", "joint_target": {"a": 0.0, "b": 0.0},
                          "joint_velocity": {"a": 1.0, "b": 2.0}}, ("a", "b"))
    assert np.allclose(a.joint_velocity, [1.0, 2.0])


WHEEL_XML = """
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body name="arm">
      <joint name="a" axis="0 0 1" armature="0.01"/>
      <geom size="0.05" mass="1"/>
    </body>
    <body name="wheel" pos="1 0 0">
      <joint name="b" axis="0 0 1" armature="0.01"/>
      <geom size="0.05" mass="1"/>
    </body>
  </worldbody>
  <actuator><motor joint="a"/><motor joint="b"/></actuator>
</mujoco>
"""


def test_mujoco_tracks_it_as_dq_star(tmp_path):
    pytest.importorskip("mujoco")
    path = tmp_path / "wheel.xml"
    path.write_text(WHEEL_XML)
    robot = get_body("mujoco")(EMB, model_path=str(path), realtime=False)
    robot.connect()
    assert robot.accepts_joint_velocity
    # Joint a holds 0.3 rad; joint b (kp 0) spins at 2 rad/s.
    act = Action(mode=ControlMode.PD, joint_target=np.array([0.3, 0.0]),
                 kp=np.array([2.0, 0.0]), kd=np.array([0.2, 0.2]),
                 joint_velocity=np.array([0.0, 2.0]))
    for _ in range(50):
        robot.send_action(act)
    obs = robot.get_observation()
    assert obs.joint_pos[0] == pytest.approx(0.3, abs=0.01)
    assert obs.joint_vel[1] == pytest.approx(2.0, rel=0.02)
    # Without it dq* is 0 again: the free joint is damped to rest.
    for _ in range(50):
        robot.send_action(act.model_copy(update={"joint_velocity": None}))
    assert abs(robot.get_observation().joint_vel[1]) < 0.05
    robot.disconnect()


def test_unitree_sends_it_as_lowcmd_dq(monkeypatch):
    from tests.drivers.body.unitree.sdk2 import fake_sdk

    emb = load_embodiment("unitree_g1")
    bus = fake_sdk.install(monkeypatch, fake_sdk.low_state([0.0] * 35))
    robot = get_body("unitree_sdk2")(emb, ramp_seconds=0.0)
    robot.connect()
    n = emb.num_dofs
    dq = np.arange(n, dtype=float) * 0.1
    robot.send_action(Action(mode=ControlMode.PD, joint_target=np.zeros(n), joint_velocity=dq))
    sent = bus.commands()[-1][:n]
    assert [m[3] for m in sent] == pytest.approx(list(dq))
    robot.send_action(Action(mode=ControlMode.PD, joint_target=np.zeros(n)))
    assert all(m[3] == 0.0 for m in bus.commands()[-1][:n])
    robot.disconnect()


def test_assembly_with_joint_hands_refuses_it():
    from hirobot import make_robot

    robot = make_robot("unitree_g1_dex3")
    assert not robot.accepts_joint_velocity
