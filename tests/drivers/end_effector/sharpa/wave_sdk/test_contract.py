"""``sharpa_wave_sdk`` passes the hand contract against a fake Wave SDK, and keeps its own promises."""

import numpy as np
import pytest

from hirobot import load_embodiment
from hirobot.devices.end_effector import build_end_effectors
from tests.drivers.contract import check_hand
from tests.drivers.end_effector.sharpa.wave_sdk.fake_sdk import Bus, install


def _hand(side="right"):
    emb = load_embodiment("ur_ur5e_sharpa")
    return emb, build_end_effectors(emb)


def test_contract(monkeypatch):
    bus = Bus()
    install(monkeypatch, bus)
    emb = load_embodiment("ur_ur5e_sharpa")
    check_hand("sharpa_wave_sdk", lambda ro: build_end_effectors(emb, read_only=ro)["hand"],
               lambda: len(bus.sent))


def test_connect_sets_up_the_hand_and_disconnect_stops_it(monkeypatch):
    bus = Bus()
    install(monkeypatch, bus)
    _, hands = _hand()
    hand = hands["hand"]
    hand.connect()
    assert [c[0] for c in bus.calls] == ["set_control_mode", "set_speed_coeff",
                                         "set_current_coeff", "set_control_source", "start"]
    assert hand.serial == "SN-R"
    hand.disconnect()
    assert bus.calls[-2:] == [("stop",), ("disconnect_all",)]
    hand.disconnect()
    assert bus.calls.count(("stop",)) == 1


def test_read_only_sets_nothing_and_never_starts(monkeypatch):
    bus = Bus()
    install(monkeypatch, bus)
    emb = load_embodiment("ur_ur5e_sharpa")
    hand = build_end_effectors(emb, read_only=True)["hand"]
    hand.connect()
    hand.get_state()
    hand.disconnect()
    assert [c[0] for c in bus.calls] == ["disconnect_all"]


def test_targets_are_clipped_to_the_firmware_limits_and_read_back_in_radians(monkeypatch):
    bus = Bus()
    install(monkeypatch, bus)
    _, hands = _hand()
    hand = hands["hand"]
    hand.connect()
    hand.command(np.full(22, 10.0))
    sent = np.array(bus.sent[-1])
    assert sent[0] == pytest.approx(1.832596) and sent[1] == pytest.approx(0.314159)
    assert sent[17] == pytest.approx(0.261799)  # pinky CMC
    assert np.allclose(hand.get_state().q, sent)


def test_sdk_error_codes_raise(monkeypatch):
    bus = Bus(fail_command=True)
    install(monkeypatch, bus)
    _, hands = _hand()
    hand = hands["hand"]
    hand.connect()
    with pytest.raises(RuntimeError, match="set_joint_position failed: busy"):
        hand.command(np.zeros(22))


def test_picks_the_hand_of_its_side_and_times_out_without_one(monkeypatch):
    bus = Bus(hands=(("SN-L", "left"), ("SN-R", "right")))
    install(monkeypatch, bus)
    emb = load_embodiment("ur_ur5e_sharpa")
    from hirobot.drivers.end_effector import SharpaWaveHand

    left_joints = [j for j in load_embodiment("ur_ur5e_sharpa").joints[6:]]
    hand = SharpaWaveHand("h", left_joints, side="left")
    hand.connect()
    assert hand.serial == "SN-L"
    hand.disconnect()
    bus2 = Bus(hands=(("SN-L", "left"),))
    install(monkeypatch, bus2)
    right = SharpaWaveHand("h", left_joints, side="right", discovery_timeout_s=0.2)
    with pytest.raises(TimeoutError, match="no right Sharpa Wave hand"):
        right.connect()
    assert emb.num_dofs == 28


def test_rejects_bad_arguments():
    from hirobot.drivers.end_effector import SharpaWaveHand

    joints = load_embodiment("ur_ur5e_sharpa").joints[6:]
    with pytest.raises(ValueError, match="side"):
        SharpaWaveHand("h", joints, side="middle")
    with pytest.raises(ValueError, match="22 joints"):
        SharpaWaveHand("h", joints[:5], side="left")
    with pytest.raises(ValueError, match="speed_coeff"):
        SharpaWaveHand("h", joints, side="left", speed_coeff=0.0)
