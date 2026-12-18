"""``wuji_sdk`` against a fake wuji_sdk: connect sends nothing, first command holds, clipping."""

import numpy as np
import pytest

from hirobot import load_embodiment
from hirobot.devices.end_effector import build_end_effectors
from tests.drivers.end_effector.wuji.wuji_sdk.fake_sdk import FakeHand, install


def _hand(monkeypatch, side="Right", read_only=False, **driver):
    fake = FakeHand(side)
    connects = install(monkeypatch, fake)
    emb = load_embodiment("ur_ur5e_wuji")
    for ee in emb.end_effectors:
        if ee.driver:
            ee.driver = {**ee.driver, **driver}
    return build_end_effectors(emb, read_only=read_only)["right_hand"], fake, connects


def test_joint_order_and_count():
    emb = load_embodiment("end_effector/wuji/hand_left")
    names = emb.joint_names
    assert len(names) == 20
    assert names[:4] == [f"left_finger1_joint{j}" for j in (1, 2, 3, 4)]
    assert names[-1] == "left_finger5_joint4"


def test_connect_reads_without_enabling(monkeypatch):
    hand, fake, connects = _hand(monkeypatch)
    hand.connect()
    assert connects[0]["handedness"] == "Right" and connects[0]["device_type"] == "WujiHand"
    assert [c[0] for c in fake.calls] == ["read_joint_state"]
    assert not fake.enabled and not fake.targets
    assert hand.get_state().q.shape == (20,)
    hand.disconnect()
    assert {"disconnect": "hirobot_right_hand"} in connects


def test_serial_connects_by_serial(monkeypatch):
    hand, _, connects = _hand(monkeypatch, serial="ABC123")
    hand.connect()
    assert connects[0]["sn"] == "ABC123" and "handedness" not in connects[0]


def test_wrong_side_refused(monkeypatch):
    hand, _, connects = _hand(monkeypatch, side="Left", serial="ABC123")
    with pytest.raises(RuntimeError, match="reports left"):
        hand.connect()
    assert {"disconnect": "hirobot_right_hand"} in connects


def test_first_command_holds_then_moves_and_clips(monkeypatch):
    hand, fake, _ = _hand(monkeypatch, effort_limit_a=1.0, cutoff_hz=8.0)
    hand.connect()
    measured = list(fake.q)
    target = np.full(20, 10.0)  # beyond every upper limit
    hand.command(target)
    names = [c[0] for c in fake.calls]
    # Limit, then controller, then the held pose, then enable: enabling never jumps.
    assert names.index("set_all_effort_limit") < names.index("realtime_controller") \
        < names.index("enable")
    assert ("set_all_effort_limit", 1.0) in fake.calls and ("realtime_controller", 8.0) in fake.calls
    assert np.allclose(fake.targets[0], np.clip(measured, hand._lo, hand._hi))
    assert np.allclose(fake.targets[1], hand._hi)
    state = hand.get_state()
    assert np.allclose(state.q, hand._hi) and np.all(np.isnan(state.tau))
    assert state.extra["effort_a"].shape == (20,)


def test_damp_closes_and_disables(monkeypatch):
    hand, fake, _ = _hand(monkeypatch)
    hand.connect()
    hand.damp()                      # nothing enabled: nothing sent
    assert "disable" not in [c[0] for c in fake.calls]
    hand.reset()
    assert fake.enabled and fake.controller_open
    hand.estop()
    assert not fake.enabled and not fake.controller_open
    hand.command(np.asarray(fake.q))  # a later command enables again
    assert fake.enabled


def test_bad_config(monkeypatch):
    install(monkeypatch, FakeHand())
    emb = load_embodiment("ur_ur5e_wuji")
    for bad, match in (({"side": "middle"}, "side"), ({"cutoff_hz": 0}, "cutoff_hz")):
        for ee in emb.end_effectors:
            if ee.driver:
                ee.driver = {"type": "wuji_sdk", "side": "right", **bad}
        with pytest.raises(ValueError, match=match):
            build_end_effectors(emb)
