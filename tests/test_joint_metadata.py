"""Joint metadata: position_limit, torque_limit, axis, parent_link, drive (checks and the G1's values)."""

import pytest
from pydantic import ValidationError

from hirobot import make_robot
from hirobot.core.embodiment import Joint
from hirobot.loading.tree import _joints


def test_joint_fields_default_to_none():
    j = Joint(name="a")
    assert (j.position_limit, j.torque_limit, j.temperature_limit, j.axis, j.parent_link) == (
        None, None, None, None, None)


@pytest.mark.parametrize("bad", [
    {"position_limit": (1.0, -1.0)},
    {"torque_limit": 0.0},
    {"axis": (1.0, 1.0, 0.0)},
    {"temperature_limit": (60.0, 0.0)},    # a non-positive tier
    {"temperature_limit": (0.0, 80.0)},
    {"temperature_limit": (-10.0, 80.0)},
    {"temperature_limit": (80.0, 60.0)},   # warn > shutdown (reversed)
])
def test_joint_refuses_bad_values(bad):
    with pytest.raises(ValidationError):
        Joint(name="a", **bad)


def test_joint_accepts_temperature_limit():
    j = Joint(name="a", temperature_limit=(60.0, 80.0))
    assert j.temperature_limit == (60.0, 80.0)
    # warn == shutdown is allowed (a single hard threshold).
    assert Joint(name="a", temperature_limit=(80.0, 80.0)).temperature_limit == (80.0, 80.0)


def test_config_accepts_axis_and_parent_link_and_refuses_unknown_keys():
    out = _joints([{"name": "a", "axis": [0, 0, 1], "parent_link": "base"}], "body")
    assert Joint(**out[0]).axis == (0.0, 0.0, 1.0)
    with pytest.raises(ValueError, match="unknown key"):
        _joints([{"name": "a", "range": [0, 1]}], "body")


def test_config_accepts_temperature_limit():
    out = _joints([{"name": "a", "temperature_limit": [60, 80]}], "body")
    assert Joint(**out[0]).temperature_limit == (60.0, 80.0)
    with pytest.raises(ValueError, match="unknown key"):
        _joints([{"name": "a", "temp": [60, 80]}], "body")


@pytest.mark.parametrize("config", ["unitree_g1", "unitree_g1_mujoco"])
def test_g1_joints_carry_limits_torque_axis_and_parent(config):
    joints = make_robot(config).embodiment.joints[:29]
    assert all(j.position_limit and j.torque_limit and j.axis and j.parent_link for j in joints)
    by = {j.name: j for j in joints}
    assert by["left_hip_roll"].axis == (1.0, 0.0, 0.0)
    assert by["left_hip_yaw"].axis == (0.0, 0.0, 1.0)
    assert by["left_hip_pitch"].parent_link == "pelvis"
    assert by["left_ankle_roll"].position_limit == (-0.2618, 0.2618)
    assert by["left_knee"].torque_limit == 139.0


# ---------------------------------------------------------------- drive


def test_joint_drive_defaults_to_position_and_refuses_others():
    assert Joint(name="a").drive == "position"
    assert Joint(name="a", drive="velocity").drive == "velocity"
    with pytest.raises(ValidationError):
        Joint(name="a", drive="torque")


def _body_file(tmp_path, kp, drive="velocity"):
    import yaml

    (tmp_path / "m.xml").write_text("<mujoco/>")
    body = {"device": "body", "joints": [{"name": "leg"}, {"name": "wheel", "drive": drive}],
            "model": {"mjcf": "m.xml", "kp": kp}}
    path = tmp_path / "b.yaml"
    path.write_text(yaml.safe_dump(body))
    return path


def test_a_velocity_joint_needs_kp_zero(tmp_path):
    from hirobot import load_embodiment

    emb = load_embodiment(str(_body_file(tmp_path, [5.0, 0.0])))
    assert [j.drive for j in emb.joints] == ["position", "velocity"]
    with pytest.raises(ValueError, match=r"\['wheel'\] have drive: velocity but a non-zero"):
        load_embodiment(str(_body_file(tmp_path, [5.0, 2.0])))
    with pytest.raises(ValueError, match="non-zero"):
        load_embodiment(str(_body_file(tmp_path, 3.0)))  # one kp for every joint


def test_kp_zero_does_not_make_a_velocity_joint(tmp_path):
    from hirobot import load_embodiment

    emb = load_embodiment(str(_body_file(tmp_path, [5.0, 0.0], drive="position")))
    assert [j.drive for j in emb.joints] == ["position", "position"]


def test_beni_wheels_are_the_only_velocity_joints():
    """Every built-in robot: only Beni's wheels say drive: velocity (the loader checks kp 0)."""
    from hirobot import load_embodiment
    from hirobot.loading.config import available_configs

    found = set()
    for name in available_configs("robots", plugins=False):
        joints = load_embodiment(name).joints
        found |= {(name, j.name) for j in joints if j.drive == "velocity"}
    assert {j for _, j in found} == {"LW", "RW"}
    assert {c for c, _ in found} == {"robots/mondo_beni", "robots/mondo_beni_mujoco"}
