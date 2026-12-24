"""``agilex_tracer_can`` passes the hiRobot body contract against a fake ``python-can`` bus."""

from hirobot import get_body
from hirobot.core.embodiment import Embodiment
from tests.drivers.body.agilex.tracer_can import fake_sdk
from tests.drivers.contract import check_robot


def _embodiment() -> Embodiment:
    return Embodiment(name="agilex-tracer", control_hz=50, floating_base=True, joints=[])


def _robot(**kwargs):
    return get_body("agilex_tracer_can")(_embodiment(), **kwargs)


def test_contract(monkeypatch):
    state = fake_sdk.install(monkeypatch)
    check_robot("agilex_tracer_can", lambda: _robot(command_timeout_s=None), lambda: len(state.motion_cmds()))
