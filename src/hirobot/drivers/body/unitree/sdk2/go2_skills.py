"""The Unitree Go2's sport mode, exposed as hiRobot onboard skills and a base velocity.

The list is fixed here, taken from unitree_sdk2_python (a035ade, 2025-11-28,
``unitree_sdk2py/go2/sport/sport_client.py``); hiRobot does not ask the robot for
it. The ``sport`` RPC service (``SportClient``) carries the skills out, one call
each, with the SDK's API ids:

* ``stand_up`` (1004 ``StandUp``), ``stand_down`` (1005 ``StandDown``),
  ``recovery_stand`` (1006 ``RecoveryStand``), ``balance_stand`` (1002
  ``BalanceStand``), ``damp`` (1001 ``Damp``), ``stop_move`` (1003 ``StopMove``).

``BASE_VELOCITY`` actions go out as ``Move(vx, vy, vyaw)`` (1008), which the SDK
sends without waiting for a reply; :meth:`Go2Sport.move` does that.

Left out on purpose: the tricks (flips, jumps, dances, handstand), ``Euler`` /
``Pose`` and the gait switches. They need more room and checks than a call by
name gives.

The service answers only while sport mode runs. When it does not (released by
``release_motion_mode``, or not selected), a skill fails with RPC code 3102 and
a clear error. Not run on a Go2 yet: the calls follow the SDK and its
``example/go2/high_level/go2_sport_client.py``.
"""

from __future__ import annotations

import logging
from typing import Any, Callable, Dict, List, Optional, Tuple

from hirobot.core.robot_skills import RobotSkillError, RobotSkillSpec

logger = logging.getLogger(__name__)

#: unitree_sdk2py.rpc.internal.RPC_ERR_CLIENT_SEND: no service answered.
_RPC_ERR_CLIENT_SEND = 3102

_ON_GROUND = "robot on the ground with space around it"
_STANDING = "robot standing (stand_up or recovery_stand first)"


def _spec(name: str, description: str, requires: List[str]) -> RobotSkillSpec:
    # No arguments: an empty object schema, so any argument is refused.
    return RobotSkillSpec(name=name, description=description, requires=requires,
                          parameters={"type": "object", "properties": {}})


#: Skill name -> (spec, SportClient method).
_SKILLS: Dict[str, Tuple[RobotSkillSpec, str]] = {
    "stand_up": (_spec(
        "stand_up", "Stand up from lying down, joints locked (StandUp). The robot does "
        "not balance or walk in this state; balance_stand starts that.",
        [_ON_GROUND]), "StandUp"),
    "stand_down": (_spec(
        "stand_down", "Lie down from standing (StandDown).", [_ON_GROUND]), "StandDown"),
    "recovery_stand": (_spec(
        "recovery_stand", "Get up from lying down or from a fall and stand balanced "
        "(RecoveryStand).", [_ON_GROUND]), "RecoveryStand"),
    "balance_stand": (_spec(
        "balance_stand", "Stand balanced, ready to walk on base velocity commands "
        "(BalanceStand).", [_ON_GROUND, _STANDING]), "BalanceStand"),
    "stop_move": (_spec(
        "stop_move", "Stop walking and stand still (StopMove).", []), "StopMove"),
    "damp": (_spec(
        "damp", "Go limp with damping in every joint (Damp). A standing robot sinks to "
        "the ground.", ["nothing under the robot's body"]), "Damp"),
}

#: Every Go2 skill, in the order shown to callers.
SKILLS: List[RobotSkillSpec] = [spec for spec, _ in _SKILLS.values()]


class Go2Sport:
    """Runs the Go2 skills and base velocity commands over the ``sport`` RPC service.

    Args:
        sport_client: Factory for the SDK's ``SportClient``, injectable for tests.
            Called on first use, after DDS is initialised.
        timeout: RPC timeout of the skill calls, seconds.
    """

    def __init__(self, sport_client: Optional[Callable[[], Any]] = None,
                 timeout: float = 10.0) -> None:
        self._make = sport_client or _sdk_sport_client
        self._timeout = timeout
        self._client = None

    def _sport(self):
        if self._client is None:
            self._client = self._make()
            self._client.SetTimeout(self._timeout)
            self._client.Init()
        return self._client

    def run(self, spec: RobotSkillSpec, args: Dict[str, Any]) -> Optional[float]:
        """Run ``spec``; returns once the robot accepts it (``None``: no duration known)."""
        if spec.name not in _SKILLS:
            raise RobotSkillError(f"Go2 has no skill {spec.name!r}")
        method = _SKILLS[spec.name][1]
        _check(spec.name, getattr(self._sport(), method)())
        return None

    def move(self, vx: float, vy: float, vyaw: float) -> None:
        """``Move``: body-frame velocity, m/s and rad/s. Sent without a reply."""
        self._sport().Move(float(vx), float(vy), float(vyaw))

    def stop(self) -> None:
        """``StopMove``; best effort, never raises."""
        try:
            self._sport().StopMove()
        except Exception as exc:  # noqa: BLE001 - stop must not raise
            logger.warning("Go2 skill stop: StopMove failed: %s", exc)


def _check(name: str, code: Any) -> None:
    if code not in (0, None):
        why = ("sport mode not running (MotionSwitcher shows no active service)"
               if code == _RPC_ERR_CLIENT_SEND else "refused")
        raise RobotSkillError(f"onboard skill {name}: {why} (RPC code {code})")


def _sdk_sport_client():
    from unitree_sdk2py.go2.sport.sport_client import SportClient

    return SportClient()
