"""``wuji_sdk`` passes the hand contract against a fake wuji_sdk."""

from hirobot import load_embodiment
from hirobot.devices.end_effector import build_end_effectors
from tests.drivers.contract import check_hand
from tests.drivers.end_effector.wuji.wuji_sdk.fake_sdk import FakeHand, install


def test_contract(monkeypatch):
    hand = FakeHand("Right")
    install(monkeypatch, hand)
    emb = load_embodiment("ur_ur5e_wuji")
    check_hand("wuji_sdk", lambda ro: build_end_effectors(emb, read_only=ro)["right_hand"],
               lambda: len(hand.targets))
