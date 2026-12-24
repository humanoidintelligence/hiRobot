"""``agilex_pyagxarm`` passes the body contract against a fake ``pyAgxArm``."""

import pytest

from hirobot import get_body, load_embodiment
from tests.drivers.body.agilex.pyagxarm import fake_sdk
from tests.drivers.contract import check_robot


@pytest.fixture(autouse=True)
def _sdk_found(monkeypatch):
    # The fake has no package metadata; skip the manifest version check.
    monkeypatch.setattr(
        "hirobot.drivers.body.agilex.pyagxarm.driver.require_sdk",
        lambda *a, **k: {},
    )


def _robot(**kw):
    return get_body("agilex_pyagxarm")(load_embodiment("body/agilex/piper"), **kw)


def test_contract(monkeypatch):
    arm = fake_sdk.install(monkeypatch)
    check_robot("agilex_pyagxarm", _robot, lambda: len(arm.commands()))
    assert arm.configs[0]["robot"] == "piper"
    assert arm.configs[0]["comm"]["can"]["channel"] == "can0"
