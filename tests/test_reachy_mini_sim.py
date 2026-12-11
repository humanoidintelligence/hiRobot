"""``pollen_reachy_mini_mujoco``: Reachy Mini in the shared simulation, its MJCF read
from the installed reachy_mini package (skipped without it)."""

import importlib.util

import numpy as np
import pytest

from hirobot import Action, ControlMode, make_robot

mujoco = pytest.importorskip("mujoco")
pytestmark = pytest.mark.skipif(importlib.util.find_spec("reachy_mini") is None,
                                reason="reachy_mini not installed (pip install reachy-mini)")


def test_tracks_joint_targets_with_the_head_linkage_closed():
    robot = make_robot("pollen_reachy_mini_mujoco")
    robot.connect()
    try:
        robot.reset()
        assert np.allclose(robot.get_observation().joint_pos, 0.0, atol=0.01)
        q = np.array([0.3, 0.2, -0.2, 0.2, -0.2, 0.2, -0.2, 0.5, -0.5])
        for _ in range(150):
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q))
        assert np.allclose(robot.get_observation().joint_pos, q, atol=0.01)
        m, d = robot.world.model, robot.world.data
        eq = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        assert m.neq == 5 and eq.any()
        assert np.abs(d.efc_pos[:d.nefc][eq]).max() < 1e-4  # the Stewart rods stay joined
    finally:
        robot.disconnect()
