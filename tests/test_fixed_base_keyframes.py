"""``fixed_base`` deletes a model's free joint and cuts it out of the model's keyframes.

A keyframe written for the floating model (microduck's ``INIT``: 7 + 15 qpos) no longer
compiled once the free joint was gone: ``invalid qpos size, expected 15, got 22``.
"""

from __future__ import annotations

import pytest

mujoco = pytest.importorskip("mujoco")

from hirobot.sim.sim_world import delete_free_joints  # noqa: E402

MJCF = """
<mujoco>
  <worldbody>
    <body name="trunk" pos="0 0 0.5">
      <freejoint name="root"/>
      <geom type="box" size="0.1 0.1 0.1" mass="1"/>
      <body name="leg">
        <joint name="hip" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="0.1"/>
        <body name="shin" pos="0 0 -0.2">
          <joint name="knee" axis="0 1 0"/>
          <geom type="capsule" fromto="0 0 0 0 0 -0.2" size="0.02" mass="0.1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <keyframe>
    <key name="full" qpos="0 0 0.4 1 0 0 0 0.3 -0.6" qvel="0 0 0 0 0 0 0.1 0.2"/>
    <key name="ctrl_only" ctrl=""/>
  </keyframe>
</mujoco>
"""


def test_free_joint_is_cut_out_of_full_keyframes_and_the_rest_kept():
    spec = mujoco.MjSpec.from_string(MJCF)
    delete_free_joints(mujoco, spec)
    model = spec.compile()

    assert model.nq == 2 and model.nv == 2 and model.nkey == 2
    full = model.key("full")
    assert list(full.qpos) == pytest.approx([0.3, -0.6])
    assert list(full.qvel) == pytest.approx([0.1, 0.2])
    # A keyframe that gave no qpos keeps the model's default.
    assert list(model.key("ctrl_only").qpos) == pytest.approx([0.0, 0.0])


def test_a_model_without_a_free_joint_is_left_alone():
    spec = mujoco.MjSpec.from_string(MJCF.replace('<freejoint name="root"/>', ""))
    delete_free_joints(mujoco, spec)
    spec.keys[0].qpos = [0.3, -0.6]
    spec.keys[0].qvel = [0.1, 0.2]
    model = spec.compile()
    assert model.nq == 2
    assert list(model.key("full").qpos) == pytest.approx([0.3, -0.6])
