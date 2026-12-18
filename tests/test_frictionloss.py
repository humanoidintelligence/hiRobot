"""``model.frictionloss``: the joints' dry friction, set over the MJCF's like ``armature``."""

from __future__ import annotations

import textwrap

import numpy as np
import pytest

from hirobot import make_robot

mujoco = pytest.importorskip("mujoco")

# Two hinges with friction 0.2 in the MJCF and an unactuated slider before them,
# so the hinges' dof addresses are not 0 and 1.
ARM_XML = """
<mujoco>
  <option timestep="0.002" gravity="0 0 0"/>
  <worldbody>
    <body name="base">
      <joint name="slide" type="slide" axis="1 0 0" frictionloss="0.7"/>
      <geom size="0.05" mass="1"/>
      <body name="l1">
        <joint name="a" axis="0 0 1" armature="0.01" frictionloss="0.2"/>
        <geom size="0.05" mass="1"/>
        <body name="l2">
          <joint name="b" axis="0 1 0" armature="0.01" frictionloss="0.2"/>
          <geom size="0.05" mass="1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator><motor joint="a"/><motor joint="b"/></actuator>
</mujoco>
"""


def _body(tmp_path, frictionloss=None):
    (tmp_path / "arm.xml").write_text(ARM_XML)
    body = tmp_path / "body/arm.yaml"
    body.parent.mkdir(parents=True, exist_ok=True)
    # Joint order differs from the MJCF's, so a per-joint list must follow the
    # embodiment's names, not the model's order.
    body.write_text(textwrap.dedent(f"""\
        device: body
        control_hz: 100
        floating_base: false
        joints: [{{name: b}}, {{name: a}}]
        model:
          mjcf: {tmp_path / "arm.xml"}
        """) + (f"  frictionloss: {frictionloss}\n" if frictionloss is not None else ""))
    return body


def _friction(m, prefix=""):
    """dof_frictionloss of joints a, b and slide, by name."""
    out = {}
    for name in ("a", "b", "slide"):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, prefix + name)
        out[name] = float(m.dof_frictionloss[m.jnt_dofadr[jid]])
    return out


def _shared(body, overrides=None):
    part = {"from": str(body)}
    if overrides:
        part["overrides"] = overrides
    return make_robot({"assembly": {"name": "one", "parts": {"body": part}},
                       "sim": {"realtime": False, "ramp_seconds": 0.0}})


def _standalone(body, overrides=None):
    over = {"driver": {"type": "mujoco", "realtime": False, "ramp_seconds": 0.0}}
    over.update(overrides or {})
    return make_robot({"assembly": {"name": "one", "parts": {"body": {
        "from": str(body), "overrides": over}}}})


def _connected_model(robot):
    robot.connect()
    world = getattr(robot, "world", None)
    return world.model if world is not None else robot.model


@pytest.mark.parametrize("build", [_shared, _standalone], ids=["shared", "standalone"])
@pytest.mark.parametrize("value, want", [
    (None, {"a": 0.2, "b": 0.2}),          # the MJCF's own
    (0, {"a": 0.0, "b": 0.0}),             # a scalar for every joint
    ("[0.5, 0.05]", {"b": 0.5, "a": 0.05}),  # per joint, embodiment order (b, a)
])
def test_frictionloss_lands_on_each_joints_dof(tmp_path, build, value, want):
    robot = build(_body(tmp_path, value))
    try:
        got = _friction(_connected_model(robot))
        assert got["a"] == pytest.approx(want["a"])
        assert got["b"] == pytest.approx(want["b"])
        assert got["slide"] == pytest.approx(0.7)  # not this body's joint: untouched
    finally:
        robot.disconnect()


@pytest.mark.parametrize("build", [_shared, _standalone], ids=["shared", "standalone"])
def test_a_list_of_the_wrong_length_is_refused(tmp_path, build):
    with pytest.raises(ValueError, match="frictionloss has 3 values, embodiment expects 2"):
        build(_body(tmp_path, "[0, 0, 0]"))


@pytest.mark.parametrize("build", [_shared, _standalone], ids=["shared", "standalone"])
def test_a_robot_config_overrides_the_body_files_value(tmp_path, build):
    # What a robot config writes: assembly.parts.body.overrides.model.frictionloss.
    robot = build(_body(tmp_path, "[0.5, 0.05]"), {"model": {"frictionloss": 0}})
    try:
        got = _friction(_connected_model(robot))
        assert (got["a"], got["b"]) == (0.0, 0.0)
    finally:
        robot.disconnect()


def test_an_unknown_model_key_still_names_frictionloss(tmp_path):
    body = _body(tmp_path)
    body.write_text(body.read_text() + "  friction: 0\n")
    with pytest.raises(ValueError, match="frictionloss"):
        _shared(body)


def _h2_mjcf():
    from pathlib import Path

    from hirobot.loading.config import load_config
    from hirobot.loading.tree import load_robot

    root = load_robot(load_config("unitree_h2_mujoco")).root
    return Path(root.parts["body"].fields["model"]["mjcf"]).expanduser()


def _h2_yaml(tmp_path, body_overrides):
    """A robot config file built on unitree_h2_mujoco, as hiWBC writes one."""
    import yaml

    path = tmp_path / "my_h2.yaml"
    path.write_text(yaml.safe_dump({
        "defaults": ["robots/unitree_h2_mujoco"],
        "assembly": {"parts": {"body": {"overrides": body_overrides}}},
        "sim": {"realtime": False, "ramp_seconds": 0.0}}))
    return str(path)


def test_h2_keeps_the_mjcf_friction_and_a_robot_config_can_zero_it(tmp_path):
    if not _h2_mjcf().is_file():
        pytest.skip("H2 model not downloaded (hirobot assets fetch unitree_h2)")
    stock = make_robot("unitree_h2_mujoco", sim={"realtime": False, "ramp_seconds": 0.0})
    zero = make_robot(_h2_yaml(tmp_path, {"model": {"frictionloss": 0}}))
    try:
        m = _connected_model(stock)
        hinge = m.jnt_type != mujoco.mjtJoint.mjJNT_FREE
        dofs = m.jnt_dofadr[hinge]
        assert np.allclose(m.dof_frictionloss[dofs], 0.2)
        assert sorted(np.round(m.dof_armature[dofs], 4)) == [0.01] * 2 + [0.02] * 29
        m0 = _connected_model(zero)
        assert np.allclose(m0.dof_frictionloss[dofs], 0.0)
        assert np.array_equal(m0.dof_armature[dofs], m.dof_armature[dofs])  # armature stays
    finally:
        stock.disconnect()
        zero.disconnect()
