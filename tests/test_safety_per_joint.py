"""Per-joint gate limits and per-gripper ranges (one number, or one value per joint)."""

from __future__ import annotations

import numpy as np
import pytest

from hirobot import Action, ControlMode, Embodiment, SafetyError, SafetyGate, make_robot
from tests.conftest import toy_config


def _emb():
    return Embodiment(name="toy3", joints=[{"name": n} for n in ("a", "b", "c")], control_hz=50)


def _pos(*v, names=None):
    return Action(mode=ControlMode.POSITION, joint_target=np.array(v, dtype=float),
                  joint_names=names)


def _robot(**safety):
    robot = make_robot(toy_config(_emb(), safety=safety))
    robot.connect()
    return robot


def test_joint_limit_per_joint_refuses_and_names_the_joint():
    gate = SafetyGate(num_dofs=3, joint_limit=[1.0, 0.5, 2.0])
    assert gate.check(_pos(0.9, 0.4, 1.9), _emb()).allowed
    verdict = gate.check(_pos(0.9, 0.6, 1.9), _emb())
    assert not verdict.allowed
    assert "'b' at +0.600 rad, limit ±0.500 rad" in verdict.reason


def test_joint_limit_per_joint_clamps_each_joint_to_its_own_bound():
    gate = SafetyGate(num_dofs=3, joint_limit=[1.0, 0.5, 2.0], clamp=True)
    verdict = gate.check(_pos(3.0, -3.0, 3.0), _emb())
    assert verdict.allowed
    assert np.allclose(verdict.action.joint_target, [1.0, -0.5, 2.0])


def test_joint_limit_per_joint_follows_joint_names():
    gate = SafetyGate(num_dofs=3, joint_limit=[1.0, 0.5, 2.0])
    action = Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3),
                    joint_target=np.array([1.5, 0.4]), joint_names=["c", "b"])
    assert gate.check(action, _emb()).allowed
    action = Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3),
                    joint_target=np.array([0.4, 1.5]), joint_names=["b", "c"])
    assert gate.check(action, _emb()).allowed
    action = Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3),
                    joint_target=np.array([1.5]), joint_names=["b"])
    assert "'b'" in gate.check(action, _emb()).reason


def test_a_number_still_works_and_names_the_worst_joint():
    gate = SafetyGate(num_dofs=3, joint_limit=1.0)
    assert gate.joint_limit == 1.0
    reason = gate.check(_pos(0, -2.0, 1.5), _emb()).reason
    assert "2 joint target(s) exceed ±1.000 rad" in reason
    assert "largest: 'b' at -2.000 rad" in reason


def test_joint_limit_asymmetric_bounds_check_each_side():
    # A real joint range is usually asymmetric: 'b' may go far up, barely down.
    gate = SafetyGate(num_dofs=3, joint_limit=[[-1.0, 1.0], [-0.1, 2.9], [-1.0, 1.0]])
    assert gate.check(_pos(0, 2.8, 0), _emb()).allowed
    verdict = gate.check(_pos(0, -0.5, 0), _emb())
    assert not verdict.allowed
    assert "'b' at -0.500 rad, limit [-0.100, +2.900] rad" in verdict.reason
    # A symmetric limit of the same width would have allowed -0.5.
    assert SafetyGate(num_dofs=3, joint_limit=2.9).check(_pos(0, -0.5, 0), _emb()).allowed


def test_joint_limit_asymmetric_clamps_to_the_near_bound():
    gate = SafetyGate(num_dofs=3, joint_limit=[[-1.0, 1.0], [-0.1, 2.9], [-1.0, 1.0]],
                      clamp=True)
    verdict = gate.check(_pos(0, -3.0, 0), _emb())
    assert np.allclose(verdict.action.joint_target, [0.0, -0.1, 0.0])


def test_joint_limit_from_the_embodiment():
    emb = Embodiment(name="toy3", control_hz=50, joints=[
        {"name": "a", "position_limit": [-1.0, 1.0]},
        {"name": "b", "position_limit": [-0.1, 2.9]},
        {"name": "c"},                                   # no limit: not checked
    ])
    gate = SafetyGate.from_embodiment(emb, joint_limit="embodiment")
    assert gate.joint_limit.shape == (3, 2)
    assert gate.check(_pos(0, 2.8, 1e6), emb).allowed    # 'c' unchecked
    assert "'b' at -0.500 rad, limit [-0.100, +2.900] rad" in gate.check(
        _pos(0, -0.5, 0), emb).reason


def _mech_emb(lo=-0.52, hi=0.52):
    return Embodiment(name="toy3", control_hz=50, joints=[
        {"name": n, "position_limit": [lo, hi]} for n in ("a", "b", "c")])


def test_a_target_just_outside_a_mechanical_range_is_clipped_not_refused():
    # A joint rests a little past its own stop (soft limits in sim, encoders and
    # slack on hardware), so echoing the measured position back as a target must
    # not be refused: see RANGE_TOLERANCE.
    emb = _mech_emb()
    gate = SafetyGate.from_embodiment(emb, joint_limit="embodiment")
    verdict = gate.check(_pos(0.525, 0, 0), emb)
    assert verdict.allowed
    assert np.allclose(verdict.action.joint_target, [0.52, 0, 0])


def test_a_target_well_outside_a_mechanical_range_is_still_refused():
    emb = _mech_emb()
    gate = SafetyGate.from_embodiment(emb, joint_limit="embodiment")
    assert not gate.check(_pos(1.0, 0, 0), emb).allowed


def test_a_written_limit_gets_no_tolerance():
    # A bound someone chose is policy, enforced as written; only the robot's own
    # mechanical range has the slack that RANGE_TOLERANCE covers.
    gate = SafetyGate(num_dofs=3, joint_limit=[[-0.52, 0.52]] * 3)
    assert not gate.check(_pos(0.525, 0, 0), _emb()).allowed
    assert not SafetyGate(num_dofs=3, joint_limit=0.52).check(_pos(0.525, 0, 0), _emb()).allowed


def test_joint_limit_from_the_embodiment_does_not_apply_to_pd():
    # The reason joint_limit became a range check (316b38c): a PD target is a
    # pull, and a walking controller points it outside the range to ask for torque.
    emb = Embodiment(name="toy3", control_hz=50, joints=[
        {"name": n, "position_limit": [-0.5, 0.5]} for n in ("a", "b", "c")])
    gate = SafetyGate.from_embodiment(emb, joint_limit="embodiment")
    pd = Action(mode=ControlMode.PD, joint_target=np.array([3.0, 0.0, 0.0]),
                kp=np.ones(3), kd=np.ones(3))
    assert gate.check(pd, emb).allowed
    assert not gate.check(_pos(3.0, 0, 0), emb).allowed


@pytest.mark.parametrize("kwargs, match", [
    ({"num_dofs": 3, "joint_limit": [1.0, 1.0]}, r"has 2 values for 3 joints"),
    ({"num_dofs": None, "joint_limit": [1.0, 1.0, 1.0]}, r"needs the joint count"),
    ({"num_dofs": 3, "joint_limit": [[0.0, 1.0], [0.0, 1.0]]},
     r"has 2 \[lower, upper\] pairs for 3 joints"),
    ({"num_dofs": 3, "joint_limit": [[1.0, -1.0], [0.0, 1.0], [0.0, 1.0]]},
     r"joint\(s\) \[0\] have lower > upper"),
    ({"num_dofs": 3, "joint_limit": "mjcf"}, r"the only name it takes is 'embodiment'"),
    ({"num_dofs": 3, "max_joint_step": [0.1, 0.0, 0.1]}, r"must be > 0 for every joint"),
    ({"num_dofs": 3, "max_joint_error": [[0.1]]}, r"a number or a list"),
    ({"num_dofs": 3, "gripper_range": {"left": [1.0, 0.0]}}, r"gripper_range\['left'\]"),
    ({"num_dofs": 3, "gripper_range": [0.0]}, r"must be \[low, high\]"),
])
def test_bad_limits_are_refused_when_the_gate_is_built(kwargs, match):
    with pytest.raises(ValueError, match=match):
        SafetyGate(**kwargs)


def test_max_joint_step_per_joint():
    robot = _robot(max_joint_step=[0.1, 0.5, 0.5])
    robot.send_action(_pos(0.05, 0.4, 0))
    with pytest.raises(SafetyError, match=r"largest: 'a' by \+0.150 rad, limit 0.100 rad"):
        robot.send_action(_pos(0.2, 0.4, 0))
    robot.send_action(_pos(0.1, 0.8, 0))


def test_max_joint_error_per_joint_clamps():
    robot = _robot(max_joint_error=[0.1, 1.0, 1.0], clamp=True)
    robot.send_action(_pos(0.5, 0.5, 0))
    assert np.allclose(robot.get_observation().joint_pos, [0.1, 0.5, 0])


def test_gripper_range_per_end_effector():
    gate = SafetyGate(gripper_range={"left": [0.0, 0.5], "right": [0.0, 1.0]})
    action = Action(mode=ControlMode.POSITION, gripper={"left": np.array(0.9),
                                                        "right": np.array(0.9),
                                                        "other": np.array(5.0)})
    out = gate.check(action, None).action
    assert float(out.gripper["left"]) == 0.5
    assert float(out.gripper["right"]) == 0.9
    assert float(out.gripper["other"]) == 5.0  # not listed: not checked


def test_envelope_per_joint_tightens_only_where_stricter():
    robot = _robot(joint_limit=1.0, max_joint_step=0.5)
    lease = robot.claim("app", envelope={"joint_limit": [0.3, 1.0, 1.0]})
    assert lease.envelope == {"joint_limit": [0.3, 1.0, 1.0]}
    lease.send_action(_pos(0.2, 0.4, 0))
    with pytest.raises(SafetyError, match=r"envelope of lease 'app': .*'a' at \+0.400"):
        lease.send_action(_pos(0.4, 0.4, 0))
    lease.release()
    # Every joint at least as loose as the robot's: ignored.
    assert robot.claim("loose", envelope={"joint_limit": [1.0, 2.0, 1.0]}).envelope == {}


def test_envelope_keeps_the_tolerance_only_where_it_did_not_tighten():
    emb = _mech_emb()
    robot = make_robot(toy_config(emb, safety={"joint_limit": "embodiment"}))
    robot.connect()
    lease = robot.claim("app", envelope={"joint_limit": [0.2, 0.52, 0.52]})
    # 'a' is the lease's own bound: exact. 'b' is still the robot's stop: clipped.
    with pytest.raises(SafetyError, match="envelope of lease 'app'"):
        lease.send_action(_pos(0.205, 0, 0))
    lease.send_action(_pos(0, 0.525, 0))
    assert np.allclose(robot.get_observation().joint_pos[1], 0.52)


def test_envelope_number_over_per_joint_robot_limit():
    robot = _robot(max_joint_step=[0.1, 0.5, 0.5])
    lease = robot.claim("app", envelope={"max_joint_step": 0.2})
    assert lease.envelope == {"max_joint_step": 0.2}  # stricter on b and c
    with pytest.raises(SafetyError, match="envelope of lease 'app'"):
        lease.send_action(_pos(0, 0.3, 0))


def test_envelope_gripper_range_per_end_effector():
    emb = Embodiment(name="toy3", joints=[{"name": n} for n in ("a", "b", "c")], control_hz=50,
                     end_effectors=[{"name": "left", "has_gripper": True},
                                    {"name": "right", "has_gripper": True}])
    robot = make_robot(toy_config(emb, safety={"gripper_range": {"left": [0.0, 1.0]}}))
    robot.connect()
    assert robot.safety.gripper_range == {"left": (0.0, 1.0)}
    lease = robot.claim("app", envelope={"gripper_range": {"left": [0.0, 0.5], "right": [0, 0.2]}})
    assert lease.envelope == {"gripper_range": {"left": [0.0, 0.5], "right": [0.0, 0.2]}}
    lease.release()
    assert robot.claim("same", envelope={"gripper_range": {"left": [0.0, 1.0]}}).envelope == {}
