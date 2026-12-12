"""The safety gate: last check before any action reaches the robot.

A policy (or a VLA model it calls) can emit an action that is malformed or out
of range. On hardware that is how things break. The :class:`SafetyGate` runs on
every action inside :meth:`~hirobot.core.robot.Robot.send_action`, like a permission
check for motor commands. It is intentionally simple and conservative: validate
shape and bounds, and refuse what it cannot make safe.

Enforcement lives at the robot boundary, not in the caller. ``send_action``
applies the gate itself and raises :class:`SafetyError` on a refusal, so every
consumer that drives a robot — the control loop, eval scripts, or an agent's
tools — is held to the same check through one choke point and cannot skip it by
forgetting to call the gate. By default a refusal *raises* rather than silently
rewriting the command (``clamp=False``); set ``clamp=True`` for robots that
genuinely want out-of-range joint targets clipped into bounds.

The checks run in a fixed order, as a chain. :meth:`SafetyGate.check` holds
the ones that need only the action (shape, finite values, ``joint_limit``,
``gripper_range``). ``joint_limit`` is a *joint range* check, so it applies to
position targets and not to ``PD`` ones, which express a pull rather than a
pose to reach (:meth:`SafetyGate._range_checked`). A real joint range is
usually asymmetric (the G1's knee is ``[-0.087, +2.880]`` rad), so it takes a
``[lower, upper]`` pair per joint, or ``"embodiment"`` to use each joint's own
:attr:`~hirobot.core.embodiment.Joint.position_limit`; one number still means
symmetric ``±v``. A target a hair past a joint's own mechanical limit is clipped
into it rather than refused, since that is where the joint can actually rest
(:data:`RANGE_TOLERANCE`); a tighter bound written as policy is enforced
exactly. :meth:`SafetyGate.check_state` holds the ones that need the
robot: ``max_joint_step`` (against the last target the robot accepted),
``max_joint_error`` (against the measured position), ``min_battery_soc`` and
``max_joint_temperature``. The optional simulation check runs last.
:meth:`~hirobot.core.robot.Robot.check_action` runs them in that order.
"""

from __future__ import annotations

import contextlib
import contextvars
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, Mapping, Optional, Sequence, Tuple, Union

import numpy as np


_HOLDING: contextvars.ContextVar[bool] = contextvars.ContextVar("hirobot_holding", default=False)


@contextlib.contextmanager
def holding() -> Any:
    """Mark the commands sent inside as :meth:`~hirobot.core.robot.Robot.hold`.

    A hold keeps the robot where it is. The checks that compare a command with
    the robot's state (``max_joint_step``, ``max_joint_error``, battery,
    temperature) and the simulation check do not run for it: refusing to stop
    would be worse than the command.
    """
    token = _HOLDING.set(True)
    try:
        yield
    finally:
        _HOLDING.reset(token)


def is_holding() -> bool:
    """Whether the current call is inside :func:`holding`."""
    return _HOLDING.get()


class SafetyError(RuntimeError):
    """Raised when the :class:`SafetyGate` refuses an action at ``send_action``."""


@dataclass
class SafetyVerdict:
    """Result of a gate check.

    Attributes:
        allowed: Whether the action may be sent.
        action: The action to send (possibly clamped); only valid if allowed.
        reason: Human-readable explanation when not allowed.
    """

    allowed: bool
    action: Any = None
    reason: str = ""


#: A joint limit: one number for every joint, or one per joint (``num_dofs`` long).
Limit = Union[float, np.ndarray]

#: What a joint range (``joint_limit``) normalises to: one number for every joint
#: (symmetric ``±value``), or an ``(num_dofs, 2)`` array of ``[lower, upper]``.
Range = Union[float, np.ndarray]

#: ``joint_limit: embodiment`` takes each joint's range from the embodiment.
FROM_EMBODIMENT = "embodiment"

#: How far past a joint's own mechanical limit a position target may sit and
#: still be clipped into the range instead of refused (radians).
#:
#: A joint can rest a little outside its own range: a simulator's joint limits
#: are soft constraints, and over 200 steps of the G1 in MuJoCo gravity holds
#: ``waist_pitch`` up to 9.0e-3 rad past its stop; real encoders and a joint's
#: own slack do the same. A loop that echoes measured positions back as targets
#: (the usual way to hold a pose, and what :meth:`Robot.hold` does) would then
#: ask the robot to stay where it already is and be refused.
#:
#: Clipping is faithful for a small excursion: the target is a pose to reach,
#: the joint is already at its stop, and it cannot travel further. 0.05 rad
#: (2.9°) leaves room above the 9.0e-3 measured here while staying far below a
#: real mistake, so a target meaningfully outside the range is still refused.
#: It applies only to a joint's mechanical limit, never to a tighter bound
#: someone wrote as policy (see :meth:`SafetyGate._range_tolerance`).
RANGE_TOLERANCE = 0.05


class SafetyGate:
    """Validate (and optionally clamp) actions before they reach the robot.

    ``joint_limit``, ``max_joint_step`` and ``max_joint_error`` each take one
    number for every joint or a list with one value per joint (in
    ``embodiment.joint_names`` order; needs ``num_dofs``). A list keeps its
    values as an array; a number stays a number. ``joint_limit`` also takes a
    ``[lower, upper]`` pair per joint, or ``"embodiment"`` for the joints' own
    ranges.

    Args:
        num_dofs: Expected joint-target length; ``None`` skips the length check.
        joint_limit: Allowed joint positions (radians), or ``None`` to skip the
            check. Four forms: one number (symmetric ``±v`` for every joint),
            one number per joint (symmetric, per joint), a ``[lower, upper]``
            pair per joint (a real joint range is usually asymmetric), or
            ``"embodiment"`` to take each joint's own
            :attr:`~hirobot.core.embodiment.Joint.position_limit` (needs
            ``embodiment``; a joint without one is not checked). Targets outside
            the range are clamped when ``clamp`` is set, otherwise the action is
            refused; either way a target within :data:`RANGE_TOLERANCE` of the
            range is clipped into it rather than refused, since that is where
            the joint already rests. A joint-range check, so it does not apply to
            ``ControlMode.PD``, whose targets are pulls rather than poses to
            reach (:meth:`_range_checked`); use ``max_joint_step`` /
            ``max_joint_error`` to bound PD targets against the robot's state.
        clamp: Clamp out-of-range joint targets instead of refusing them. Off by
            default: an out-of-range command is refused (and ``send_action``
            raises) rather than silently rewritten.
        gripper_range: Allowed ``[low, high]`` for gripper commands, or a mapping
            end-effector name -> ``[low, high]`` (a gripper not listed is not
            checked); ``None`` skips the gripper check. Values are clamped into
            the range.
        max_joint_step: Largest change (rad) of a position target from the last
            one the robot accepted, per joint, per command. ``None`` skips it.
            Where there is no last target (after connect, ``reset``, a
            non-position command, for joints a command did not name) the
            measured position is the reference. ``hold()`` is not checked;
            after it, and after ``reset()``, the measured position is the
            reference again.
        max_joint_error: Largest distance (rad) of a position target from the
            measured position, per joint. ``None`` skips it. Reads the
            observation on every position command.
        min_battery_soc: Refuse commands (not ``hold()``) while the battery is
            below this charge, percent. ``None`` skips it.
        max_joint_temperature: Refuse commands (not ``hold()``) while a joint
            motor is hotter than this, degC. ``None`` skips it.
        max_base_velocity: Largest ``|vx|``, ``|vy|`` (m/s) and ``|wz|`` (rad/s)
            of ``Action.base_velocity``, as ``[vx, vy, wz]``. Faster commands are
            clamped to it, one axis at a time (a speed limit, like
            ``gripper_range``). ``None`` skips it.
        sim_check: Optional :class:`~hirobot.sim.sim_check.SimCheck` that predicts
            each command in MuJoCo. It runs last, after every other check,
            from :meth:`~hirobot.core.robot.Robot.check_action` (it needs the robot's
            state), and only refuses.
        embodiment: Source of the joint ranges for ``joint_limit:
            "embodiment"``; not needed for the other forms.
            :meth:`from_embodiment` passes it.
    """

    def __init__(
        self,
        num_dofs: Optional[int] = None,
        joint_limit: Optional[Union[float, str, Sequence[Any]]] = None,
        clamp: bool = False,
        gripper_range: Optional[Union[Sequence[float], Mapping[str, Sequence[float]]]] = None,
        max_joint_step: Optional[Union[float, Sequence[float]]] = None,
        max_joint_error: Optional[Union[float, Sequence[float]]] = None,
        min_battery_soc: Optional[float] = None,
        max_joint_temperature: Optional[float] = None,
        max_base_velocity: Optional[Sequence[float]] = None,
        sim_check: Any = None,
        embodiment: Any = None,
    ) -> None:
        self.sim_check = sim_check
        self.max_base_velocity = _base_velocity_limit(max_base_velocity)
        self.max_joint_step = _limit_value("safety.max_joint_step", max_joint_step, num_dofs)
        self.max_joint_error = _limit_value("safety.max_joint_error", max_joint_error, num_dofs)
        self.min_battery_soc = None if min_battery_soc is None else float(min_battery_soc)
        self.max_joint_temperature = (None if max_joint_temperature is None
                                      else float(max_joint_temperature))
        self._lock = threading.Lock()
        self._last: Optional[np.ndarray] = None  # last accepted position targets, NaN = none
        # (id(action), n, idx, targets) of the action check_state last passed.
        self._pending: Optional[Tuple[int, int, np.ndarray, np.ndarray]] = None
        self._status: Optional[Tuple[float, Any]] = None  # (perf_counter, RobotStatus)
        #: Set on a lease's envelope gate (:func:`envelope_gate`): modes it allows.
        self.allowed_modes: Optional[Tuple[Any, ...]] = None
        self.lease_name: Optional[str] = None
        self.num_dofs = num_dofs
        self.joint_limit = _range_value("safety.joint_limit", joint_limit, num_dofs, embodiment)
        self.clamp = clamp
        self.gripper_range = _gripper_range(gripper_range)

    @classmethod
    def from_embodiment(cls, embodiment: Any, **kwargs: Any) -> "SafetyGate":
        """Build a gate whose joint-count check matches the embodiment.

        When ``safety:`` leaves ``max_joint_temperature`` / ``min_battery_soc``
        unset, the gate falls back to the embodiment's own **shutdown** tier:
        the smallest ``Joint.temperature_limit[1]`` over the joints that carry
        one (``None`` when none do), and ``Embodiment.battery_soc_limit[1]``. An
        explicit value always wins (priority: ``safety:`` value > type default).
        The warning tier ``[0]`` is not used by the gate; it is only a threshold
        source for monitoring callers.
        """
        if kwargs.get("max_joint_temperature") is None:
            shutdowns = [limit[1] for limit in
                         (getattr(j, "temperature_limit", None)
                          for j in getattr(embodiment, "joints", None) or [])
                         if limit is not None]
            if shutdowns:
                kwargs["max_joint_temperature"] = min(shutdowns)
        if kwargs.get("min_battery_soc") is None:
            battery = getattr(embodiment, "battery_soc_limit", None)
            if battery is not None:
                kwargs["min_battery_soc"] = battery[1]
        kwargs.setdefault("embodiment", embodiment)
        return cls(num_dofs=getattr(embodiment, "num_dofs", None), **kwargs)

    def check(self, action: Any, embodiment: Any = None) -> SafetyVerdict:
        """Return a verdict for ``action``, clamping in place where configured.

        ``joint_target`` normally has one value per joint. With
        ``action.joint_names`` set (a non-joint mode carrying targets for some
        joints) it has one value per name instead, and every name must be a
        joint of ``embodiment`` when one is given. The other numeric command
        fields (``base_velocity``, ``base_target``, ``latent``, ``ee_targets``,
        the arrays of ``motion``) must be finite.
        """
        if getattr(action, "parts", None):
            # Per-part actions: each leaf is checked in the robot's names, so
            # the same limits apply as to a flat action (hirobot.assembly.parts).
            from hirobot.assembly.parts import check_parts

            return check_parts(self, action, embodiment)
        bad = _non_finite(action)
        if bad:
            return SafetyVerdict(False, reason=f"{bad} contains non-finite values")
        reason = self._limit_base_velocity(action)
        if reason:
            return SafetyVerdict(False, reason=reason)
        names = getattr(action, "joint_names", None)
        jt = getattr(action, "joint_target", None)
        if jt is not None:
            jt = np.asarray(jt, dtype=float)
            if jt.ndim != 1:
                return SafetyVerdict(False, reason=f"joint_target must be 1-D, got shape {jt.shape}")
            if names is not None:
                if jt.shape[0] != len(names):
                    return SafetyVerdict(
                        False,
                        reason=f"joint_target has {jt.shape[0]} values for {len(names)} joint_names",
                    )
                known = getattr(embodiment, "joint_names", None)
                unknown = [n for n in names if known is not None and n not in known]
                if unknown:
                    return SafetyVerdict(False, reason=f"unknown joint(s) in joint_names: {unknown}")
            elif self.num_dofs is not None and jt.shape[0] != self.num_dofs:
                return SafetyVerdict(
                    False,
                    reason=f"joint_target has {jt.shape[0]} values, embodiment expects {self.num_dofs}",
                )
            if not np.all(np.isfinite(jt)):
                return SafetyVerdict(False, reason="joint_target contains non-finite values")
            if self.joint_limit is not None and self._range_checked(action):
                lower, upper = self._joint_limit_for(names, embodiment, jt.shape[0])
                tol_lo, tol_hi = self._range_tolerance(lower, upper, names, embodiment)
                over = (jt < lower - tol_lo) | (jt > upper + tol_hi)
                if np.any(over):
                    if not self.clamp:
                        return SafetyVerdict(False, reason=self._exceed_reason(
                            jt, lower, upper, over, names, embodiment))
                jt = np.clip(jt, lower, upper)
            action.joint_target = jt
        jv = getattr(action, "joint_velocity", None)
        if jv is not None:
            jv = np.asarray(jv, dtype=float)
            if jt is None or jv.shape != jt.shape:
                return SafetyVerdict(False, reason=(
                    f"joint_velocity has shape {jv.shape}, joint_target "
                    f"{None if jt is None else jt.shape}: one value per joint target"))
            if not np.all(np.isfinite(jv)):
                return SafetyVerdict(False, reason="joint_velocity contains non-finite values")
            action.joint_velocity = jv

        for name, cmd in dict(getattr(action, "gripper", {}) or {}).items():
            val = np.asarray(cmd, dtype=float)
            if not np.all(np.isfinite(val)):
                return SafetyVerdict(False, reason=f"gripper {name!r} has non-finite value")
            bounds = self.gripper_bounds(name)
            if bounds is not None:
                action.gripper[name] = np.clip(val, bounds[0], bounds[1])

        return SafetyVerdict(True, action=action)

    def _limit_base_velocity(self, action: Any) -> str:
        """Clamp ``action.base_velocity`` to ``max_base_velocity`` in place; a refusal reason or ``""``."""
        bv = getattr(action, "base_velocity", None)
        if bv is None or self.max_base_velocity is None:
            return ""
        bv = np.asarray(bv, dtype=float)
        if bv.shape != (3,):
            return f"base_velocity must be [vx, vy, wz], got shape {bv.shape}"
        action.base_velocity = np.clip(bv, -self.max_base_velocity, self.max_base_velocity)
        return ""

    def gripper_bounds(self, name: str) -> Optional[Tuple[float, float]]:
        """The ``[low, high]`` gripper ``name`` is clamped into, or ``None``."""
        rng = self.gripper_range
        if rng is None or isinstance(rng, tuple):
            return rng
        return rng.get(name)

    @staticmethod
    def _range_checked(action: Any) -> bool:
        """Whether ``joint_limit`` applies to this action's targets.

        It applies to ``POSITION`` (and the modes that carry position targets
        under ``joint_names``), where a target is a position the robot is meant
        to reach, so one outside the joint's range cannot be honoured.

        It does **not** apply to ``PD``. There a target is how hard and which
        way to pull: the joint settles where the gains and the load put it, and
        a reachable pose routinely needs a target outside the range. Measured
        with hiWBC's SONIC walking (2026-12-02): 72 of 700 ticks had an ankle
        target outside the real range, first one ~0.8 s in, while the measured
        positions never left it. Refusing those would stop a healthy walk.
        ``max_joint_step`` and ``max_joint_error`` still apply to PD, and both
        compare against the robot's own state rather than a fixed range.
        """
        mode = getattr(getattr(action, "mode", None), "value", None)
        return mode != _PD_MODE

    def _joint_limit_for(self, names: Optional[Sequence[str]], embodiment: Any,
                         n: int) -> Tuple[np.ndarray, np.ndarray]:
        """``joint_limit`` as ``(lower, upper)`` for the ``n`` targets of an action.

        In ``joint_names`` order when the action sets it, else the robot's.
        """
        limit = self.joint_limit
        if not isinstance(limit, np.ndarray):
            return np.full(n, -float(limit)), np.full(n, float(limit))
        if limit.ndim == 1:                      # per joint, symmetric
            bounds = np.column_stack((-limit, limit))
        else:                                    # per joint, [lower, upper]
            bounds = limit
        if names is not None:
            known = list(embodiment.joint_names)
            bounds = bounds[[known.index(name) for name in names]]
        return bounds[:, 0], bounds[:, 1]

    def _range_tolerance(self, lower: np.ndarray, upper: np.ndarray,
                         names: Optional[Sequence[str]],
                         embodiment: Any) -> Tuple[np.ndarray, np.ndarray]:
        """Per target and side, how far past a bound a value is clipped, not refused.

        :data:`RANGE_TOLERANCE` for a bound that is the joint's own mechanical
        limit, which the joint can rest just outside of; zero for a tighter
        bound, which someone chose as policy and which is enforced as written.
        Decided per joint and per side, by comparing against the embodiment's
        ``position_limit``, so it holds however the bound reached this gate: a
        config's ``joint_limit: embodiment``, the pairs that ``safety:``
        expansion writes for it, or a lease envelope that tightened some joints
        and left the rest at the robot's.
        """
        zero = np.zeros_like(lower)
        joints = list(getattr(embodiment, "joints", None) or [])
        if not joints:
            return zero, zero
        if names is not None:
            known = list(embodiment.joint_names)
            joints = [joints[known.index(name)] for name in names]
        if len(joints) != lower.shape[0]:   # no joint count to line the bounds up with
            return zero, zero
        mech = np.array([getattr(j, "position_limit", None) or (np.nan, np.nan)
                         for j in joints], dtype=float)
        # NaN (a joint with no position_limit) compares False: no tolerance.
        return (np.where(lower <= mech[:, 0] + _TOLERANCE, RANGE_TOLERANCE, 0.0),
                np.where(upper >= mech[:, 1] - _TOLERANCE, RANGE_TOLERANCE, 0.0))

    def _exceed_reason(self, jt: np.ndarray, lower: np.ndarray, upper: np.ndarray,
                       over: np.ndarray, names: Optional[Sequence[str]],
                       embodiment: Any) -> str:
        """Which targets are out of range, and the one furthest out (to find it in a config)."""
        excess = np.where(over, np.maximum(lower - jt, jt - upper), -np.inf)
        worst = int(np.argmax(excess))
        labels = list(names) if names is not None else list(
            getattr(embodiment, "joint_names", None) or range(len(jt)))
        label = labels[worst] if worst < len(labels) else worst
        limit = self.joint_limit
        if not isinstance(limit, np.ndarray):
            return (f"{int(over.sum())} joint target(s) exceed ±{upper[0]:.3f} rad; largest: "
                    f"{label!r} at {jt[worst]:+.3f} rad")
        if limit.ndim == 1:                      # per joint, symmetric
            return (f"{int(over.sum())} joint target(s) exceed joint_limit; largest: "
                    f"{label!r} at {jt[worst]:+.3f} rad, limit ±{upper[worst]:.3f} rad")
        return (f"{int(over.sum())} joint target(s) out of joint_limit; largest: "
                f"{label!r} at {jt[worst]:+.3f} rad, limit "
                f"[{lower[worst]:+.3f}, {upper[worst]:+.3f}] rad")

    # ------------------------------------------------------ checks on the robot

    @property
    def checks_state(self) -> bool:
        """Whether any check needs the robot (:meth:`check_state` does something)."""
        return any(v is not None for v in (self.max_joint_step, self.max_joint_error,
                                           self.min_battery_soc, self.max_joint_temperature))

    def check_state(self, action: Any, robot: Any) -> Any:
        """Run the checks that read ``robot``; return the action, raise :class:`SafetyError`.

        Called by :meth:`~hirobot.core.robot.Robot.check_action` after :meth:`check`.
        With ``clamp`` the step and error limits clip the targets instead of
        refusing. :meth:`commit` makes the targets the step reference once the
        robot accepted the command. Not run for ``hold()``.
        """
        if not self.checks_state:
            return action
        with self._lock:
            self._pending = None
            if self.min_battery_soc is not None or self.max_joint_temperature is not None:
                self._check_status(robot)
            if self.max_joint_step is None and self.max_joint_error is None:
                return action
            write = None
            if getattr(action, "parts", None):
                from hirobot.assembly.parts import parts_position_targets

                idx, target, write = parts_position_targets(action, robot.embodiment)
            else:
                idx = self._joint_index(action, robot.embodiment)
                target = None if idx is None else np.asarray(action.joint_target, dtype=float)
            if idx is None:
                return action
            n = robot.embodiment.num_dofs
            last = self._last if self._last is not None else np.full(n, np.nan)
            measured = None
            if self.max_joint_error is not None or np.any(np.isnan(last[idx])):
                obs = robot.get_observation()
                measured = (np.full(n, np.nan) if obs.joint_pos is None
                            else np.asarray(obs.joint_pos, dtype=float))
            if self.max_joint_step is not None:
                ref = last[idx]
                if measured is not None:
                    ref = np.where(np.isnan(ref), measured[idx], ref)
                target = self._limit(target, ref, self.max_joint_step, "max_joint_step",
                                     "from the last target", idx, robot)
            if self.max_joint_error is not None:
                target = self._limit(target, measured[idx], self.max_joint_error,
                                     "max_joint_error", "from the measured position", idx, robot)
            if write is not None:
                write(target)
            else:
                action.joint_target = target
            self._pending = (id(action), n, idx, np.asarray(target, dtype=float))
            return action

    def commit(self, action: Any) -> None:
        """The robot accepted ``action``: its position targets become the step reference.

        A command without position targets (velocities, torques, a base or
        Cartesian command) drops the reference, so the next position command is
        compared with the measured pose.
        """
        if self.max_joint_step is None:
            return
        with self._lock:
            pending, self._pending = self._pending, None
            if pending is None or pending[0] != id(action):
                self._last = None
                return
            _, n, idx, target = pending
            # Joints a command did not name (beside a non-joint mode) are moved
            # by whatever runs the robot: they have no reference.
            last = np.full(n, np.nan)
            last[idx] = target
            self._last = last

    def forget(self, joints: Optional[Sequence[int]] = None) -> None:
        """Drop the step reference (after ``reset`` and ``hold``): the next
        command is compared with the measured position.

        With ``joints`` (indices), only those joints lose their reference
        (a part held or reset on its own); the others keep theirs.
        """
        with self._lock:
            self._pending = None
            if joints is None or self._last is None:
                self._last = None
                return
            last = self._last.copy()
            last[np.asarray(joints, dtype=int)] = np.nan
            self._last = None if np.all(np.isnan(last)) else last

    def _joint_index(self, action: Any, embodiment: Any) -> Optional[np.ndarray]:
        """Joint indices of the position targets in ``action``, or ``None`` if it has none."""
        jt = getattr(action, "joint_target", None)
        if jt is None or getattr(action, "parts", None):
            return None
        names = getattr(action, "joint_names", None)
        if names is not None:
            known = list(embodiment.joint_names)
            return np.array([known.index(name) for name in names], dtype=int)
        mode = getattr(getattr(action, "mode", None), "value", None)
        if mode not in _POSITION_MODES:
            return None
        return np.arange(embodiment.num_dofs)

    def _limit(self, target: np.ndarray, ref: np.ndarray, limit: Limit, key: str,
               what: str, idx: np.ndarray, robot: Any) -> np.ndarray:
        per_joint = isinstance(limit, np.ndarray)
        lim = limit[idx] if per_joint else np.full(len(idx), float(limit))
        known = ~np.isnan(ref)
        delta = np.where(known, target - ref, 0.0)
        over = np.abs(delta) > lim + _TOLERANCE
        if not np.any(over):
            return target
        if self.clamp:
            return np.where(over, ref + np.clip(delta, -lim, lim), target)
        names = list(robot.embodiment.joint_names)
        if not per_joint:
            worst = int(np.argmax(np.abs(delta)))
            raise SafetyError(
                f"{int(over.sum())} joint target(s) move more than {key} {float(limit):.3f} rad "
                f"{what}; largest: {names[int(idx[worst])]!r} by {delta[worst]:+.3f} rad")
        worst = int(np.argmax(np.where(over, np.abs(delta) - lim, -np.inf)))
        raise SafetyError(
            f"{int(over.sum())} joint target(s) move more than {key} {what}; largest: "
            f"{names[int(idx[worst])]!r} by {delta[worst]:+.3f} rad, limit {lim[worst]:.3f} rad")

    def _check_status(self, robot: Any) -> None:
        now = time.perf_counter()
        if self._status is None or now - self._status[0] > STATUS_PERIOD_S:
            self._status = (now, robot.get_status())
        status = self._status[1]
        battery = getattr(status, "battery", None)
        soc = getattr(battery, "soc", None)
        if self.min_battery_soc is not None and soc is not None and soc < self.min_battery_soc:
            raise SafetyError(f"battery at {soc:.0f} %, below min_battery_soc "
                              f"{self.min_battery_soc:.0f} %; hold() still works")
        temps = getattr(status, "joint_temperature", None)
        if self.max_joint_temperature is not None and temps is not None:
            temps = np.asarray(temps, dtype=float)
            hot = np.nan_to_num(temps, nan=-np.inf) > self.max_joint_temperature
            if np.any(hot):
                names = list(robot.embodiment.joint_names)
                worst = int(np.nanargmax(temps))
                name = names[worst] if worst < len(names) else str(worst)
                raise SafetyError(f"joint {name!r} at {temps[worst]:.0f} degC, above "
                                  f"max_joint_temperature {self.max_joint_temperature:.0f} degC; "
                                  "hold() still works")


#: Keys a lease's envelope may set (``robot.claim(..., envelope=)``).
ENVELOPE_KEYS = ("joint_limit", "max_joint_step", "max_joint_error", "gripper_range",
                 "allowed_modes")


def envelope_gate(base: Optional["SafetyGate"], envelope: Any, robot: Any,
                  lease_name: str, joints: Optional[Sequence[int]] = None,
                  action_modes: Optional[Sequence[Any]] = None
                  ) -> Tuple[Optional["SafetyGate"], dict]:
    """The extra gate a lease's commands clear, and the limits it enforces.

    Only items stricter than ``base`` are kept: a looser one is dropped, with
    one warning for the claim. The extra gate runs after ``base``, so the
    stricter of the two always applies. Returns ``(None, {})`` when nothing in
    the envelope is stricter. Raises ``ValueError`` for an unknown key or a
    value that cannot be used.

    ``joints`` (indices) are the joints of a lease on some parts only: a
    joint limit is compared with ``base`` on those joints, and a list may
    have one value per lease joint instead of one per robot joint (the other
    joints get ``base``'s value, or no limit). ``action_modes`` are the modes
    the lease's parts take (default: the robot's).
    """
    import logging

    from hirobot.core.types import ControlMode

    env = dict(envelope or {})
    unknown = sorted(set(env) - set(ENVELOPE_KEYS))
    if unknown:
        raise ValueError(f"envelope: unknown key(s) {unknown}; it takes {list(ENVELOPE_KEYS)}")
    looser: list = []
    kept: dict = {}
    num_dofs = getattr(getattr(robot, "embodiment", None), "num_dofs", None)
    if env.get("joint_limit") is not None:
        value = _envelope_range(env["joint_limit"], base, robot, num_dofs, joints, looser)
        if value is not None:
            kept["joint_limit"] = value
    for key in ("max_joint_step", "max_joint_error"):
        if env.get(key) is None:
            continue
        current = getattr(base, key, None)
        if joints is None:
            value = _limit_value(f"envelope.{key}", env[key], num_dofs)
            if current is not None and np.all(np.asarray(value) >= np.asarray(current)):
                looser.append(f"{key} {_fmt(value)} (robot: {_fmt(current)})")
            else:
                kept[key] = value
            continue
        value = _part_limit(f"envelope.{key}", env[key], joints, num_dofs)
        if current is not None and np.all(value[joints] >= np.broadcast_to(
                np.asarray(current, dtype=float), (num_dofs,))[joints]):
            looser.append(f"{key} {_fmt(value[joints])} on the lease's joints "
                          f"(robot: {_fmt(current)})")
            continue
        kept[key] = value  # no limit (inf) on the joints outside the lease
    if env.get("gripper_range") is not None:
        kept_range = _envelope_gripper(env["gripper_range"], base, looser)
        if kept_range is not None:
            kept["gripper_range"] = kept_range
    if env.get("allowed_modes") is not None:
        try:
            modes = tuple(ControlMode(m) for m in env["allowed_modes"])
        except ValueError as exc:
            raise ValueError(f"envelope.allowed_modes: {exc}") from None
        takes = tuple(robot.action_modes if action_modes is None else action_modes)
        usable = tuple(m for m in takes if m in modes)
        if not usable:
            raise ValueError(f"envelope.allowed_modes {[m.value for m in modes]}: the robot takes "
                             f"none of them; it takes {[m.value for m in takes]}")
        if set(usable) != set(takes):
            kept["allowed_modes"] = usable
    if looser:
        logging.getLogger(__name__).warning(
            "lease %r: envelope item(s) not stricter than the robot's gate, ignored: %s",
            lease_name, "; ".join(looser))
    if not kept:
        return None, {}
    gate = SafetyGate(
        num_dofs=num_dofs, joint_limit=kept.get("joint_limit"),
        clamp=bool(getattr(base, "clamp", False)), gripper_range=kept.get("gripper_range"),
        max_joint_step=kept.get("max_joint_step"), max_joint_error=kept.get("max_joint_error"))
    gate.allowed_modes = kept.get("allowed_modes")
    gate.lease_name = lease_name
    report = {k: _report(k, v) for k, v in kept.items()}
    return gate, report


def _envelope_range(value: Any, base: Optional["SafetyGate"], robot: Any,
                    num_dofs: Optional[int], joints: Optional[Sequence[int]],
                    looser: list) -> Optional[np.ndarray]:
    """The part of an envelope's ``joint_limit`` stricter than ``base``, as ``(num_dofs, 2)``.

    Compared bound by bound, so an envelope may tighten one side of an
    asymmetric range and leave the other. ``None`` when nothing is stricter.
    """
    embodiment = getattr(robot, "embodiment", None)
    wanted = _as_bounds(_range_value("envelope.joint_limit", value, num_dofs, embodiment), num_dofs)
    if wanted is None:
        return None
    current = _as_bounds(getattr(base, "joint_limit", None), num_dofs)
    if current is None:
        current = np.column_stack((np.full(num_dofs, -np.inf), np.full(num_dofs, np.inf)))
    idx = np.arange(num_dofs) if joints is None else np.asarray(joints, dtype=int)
    out = current.copy()
    # Strictest of the two per bound; joints outside a part lease keep ``base``.
    out[idx, 0] = np.maximum(wanted[idx, 0], current[idx, 0])
    out[idx, 1] = np.minimum(wanted[idx, 1], current[idx, 1])
    if np.array_equal(out, current):
        where = " on the lease's joints" if joints is not None else ""
        looser.append(f"joint_limit {_fmt_bounds(wanted[idx])}{where} "
                      f"(robot: {_fmt_bounds(current[idx])})")
        return None
    return _collapse_bounds(out)


def _collapse_bounds(bounds: np.ndarray) -> Range:
    """``(n, 2)`` bounds in the simplest form that holds them.

    A symmetric range keeps the form it was written in: one number when every
    joint shares it, else one number per joint. Only a genuinely asymmetric
    range stays a pair per joint, so a symmetric config reads back as it was
    written (in a lease's envelope, an audit entry, or a refusal message).
    """
    if not np.allclose(bounds[:, 0], -bounds[:, 1]):
        return bounds
    upper = bounds[:, 1]
    return float(upper[0]) if np.all(upper == upper[0]) else upper


def _as_bounds(limit: Any, num_dofs: Optional[int]) -> Optional[np.ndarray]:
    """A joint range in any accepted form as ``(num_dofs, 2)`` ``[lower, upper]``."""
    if limit is None:
        return None
    if not isinstance(limit, np.ndarray):
        return np.column_stack((np.full(num_dofs, -float(limit)), np.full(num_dofs, float(limit))))
    if limit.ndim == 1:
        return np.column_stack((-limit, limit))
    return limit


def _fmt_bounds(bounds: np.ndarray) -> str:
    """Joint bounds for a message, in the simplest form that holds them.

    A symmetric range reads as the number it was written as, so only a
    genuinely asymmetric one spells out pairs.
    """
    collapsed = _collapse_bounds(bounds)
    if not isinstance(collapsed, np.ndarray) or collapsed.ndim == 1:
        return _fmt(collapsed)
    if len(bounds) and np.all(bounds == bounds[0]):
        return f"[{bounds[0, 0]:g}, {bounds[0, 1]:g}]"
    return "[" + ", ".join(f"[{lo:g}, {hi:g}]" for lo, hi in bounds) + "]"


def _report(key: str, value: Any) -> Any:
    """An envelope item as plain Python (lists, floats) for the lease and the audit."""
    if key == "allowed_modes":
        return [m.value for m in value]
    if key == "gripper_range":
        if isinstance(value, tuple):
            return list(value)
        return {name: list(bounds) for name, bounds in value.items()}
    if isinstance(value, np.ndarray):
        if value.ndim == 2:
            return [[float(lo), float(hi)] for lo, hi in value]
        return [float(v) for v in value]
    return value


def _fmt(value: Any) -> str:
    if isinstance(value, np.ndarray):
        return "[" + ", ".join(f"{v:g}" for v in value) + "]"
    return f"{value:g}"


def _envelope_gripper(value: Any, base: Optional["SafetyGate"], looser: list) -> Any:
    """The part of an envelope's ``gripper_range`` stricter than ``base``, or ``None``."""
    wanted = _gripper_range(value, "envelope.gripper_range")
    if isinstance(wanted, tuple):
        if base is None or base.gripper_range is None:
            return wanted
        if isinstance(base.gripper_range, tuple):
            return _tighter_range("", wanted, base.gripper_range, looser)
        # One range for every gripper over a base with one range per gripper:
        # keep it whole. The envelope gate clamps after the base gate, so each
        # listed gripper ends up in the intersection and the others in ``wanted``.
        return wanted
    kept: Dict[str, Tuple[float, float]] = {}
    for name, bounds in wanted.items():
        current = base.gripper_bounds(name) if base is not None else None
        tight = bounds if current is None else _tighter_range(f"[{name!r}]", bounds, current,
                                                              looser)
        if tight is not None:
            kept[name] = tight
    return kept or None


def _tighter_range(label: str, wanted: Tuple[float, float], current: Tuple[float, float],
                   looser: list) -> Optional[Tuple[float, float]]:
    low, high = wanted
    if low < current[0] or high > current[1]:
        looser.append(f"gripper_range{label} {[low, high]} (robot: {list(current)})")
    low, high = max(low, current[0]), min(high, current[1])
    return None if (low, high) == tuple(current) else (low, high)


def _part_limit(key: str, value: Any, joints: Sequence[int], num_dofs: int) -> np.ndarray:
    """An envelope limit for the ``joints`` of a lease on some parts, as one value per
    robot joint (``inf`` on the others). A list has one value per lease joint or per robot joint.
    """
    idx = np.asarray(joints, dtype=int)
    out = np.full(num_dofs, np.inf)
    if np.ndim(value) == 0:
        out[idx] = _positive(key, value)
        return out
    arr = np.asarray(value, dtype=float)
    if arr.ndim == 1 and arr.shape[0] == len(idx) != num_dofs:
        if not np.all(arr > 0):
            raise ValueError(f"{key} must be > 0 for every joint, got {list(arr)}")
        out[idx] = arr
        return out
    full = _limit_value(key, value, num_dofs)
    out[idx] = np.asarray(full)[idx]
    return out


def _range_value(key: str, value: Any, num_dofs: Optional[int],
                 embodiment: Any = None) -> Optional[Range]:
    """A joint range from config, as a number (symmetric) or ``(num_dofs, 2)`` bounds.

    Four forms:

    * ``3.0`` -> symmetric ``±3.0`` for every joint (stays a number).
    * ``[a, b, ...]`` (``num_dofs`` long) -> symmetric ``±a``, ``±b``, ... per joint.
    * ``[[lo, hi], ...]`` (``num_dofs`` pairs) -> the real range of each joint.
    * ``"embodiment"`` -> each joint's ``Joint.position_limit``; a joint without
      one gets no limit. Needs an embodiment that has the limits.
    """
    if value is None:
        return None
    if isinstance(value, str):
        if value != FROM_EMBODIMENT:
            raise ValueError(f"{key}: the only name it takes is {FROM_EMBODIMENT!r}, got {value!r}")
        return _embodiment_ranges(key, embodiment)
    arr = np.asarray(value, dtype=float) if np.ndim(value) else None
    if arr is not None and arr.ndim == 2:
        if num_dofs is None:
            raise ValueError(f"{key} as a list needs the joint count (num_dofs)")
        if arr.shape != (num_dofs, 2):
            raise ValueError(f"{key} has {arr.shape[0]} [lower, upper] pairs for "
                             f"{num_dofs} joints")
        if not np.all(np.isfinite(arr) | np.isinf(arr)):
            raise ValueError(f"{key} has a non-numeric bound: {value!r}")
        bad = [i for i in range(num_dofs) if arr[i, 0] > arr[i, 1]]
        if bad:
            raise ValueError(f"{key}: joint(s) {bad} have lower > upper")
        return arr
    return _limit_value(key, value, num_dofs)


def _embodiment_ranges(key: str, embodiment: Any) -> np.ndarray:
    """Each joint's ``position_limit`` as ``(num_dofs, 2)``; no limit where unknown."""
    joints = list(getattr(embodiment, "joints", None) or [])
    if not joints:
        raise ValueError(f"{key}: {FROM_EMBODIMENT!r} needs an embodiment with joints")
    out = np.empty((len(joints), 2))
    missing = []
    for i, joint in enumerate(joints):
        limit = getattr(joint, "position_limit", None)
        if limit is None:
            out[i] = (-np.inf, np.inf)
            missing.append(getattr(joint, "name", i))
        else:
            out[i] = limit
    if missing:
        logging.getLogger(__name__).warning(
            "safety %s: %s has no position_limit for %d joint(s), they are not range-checked: %s",
            key.rpartition(".")[2], FROM_EMBODIMENT, len(missing),
            ", ".join(map(str, missing[:6])) + (" ..." if len(missing) > 6 else ""))
    return out


def _limit_value(key: str, value: Any, num_dofs: Optional[int]) -> Optional[Limit]:
    """A joint limit from config: a positive number, or one positive number per joint."""
    if value is None:
        return None
    if np.ndim(value) == 0:
        return _positive(key, value)
    arr = np.asarray(value, dtype=float)
    if arr.ndim != 1:
        raise ValueError(f"{key} must be a number or a list of numbers, got {value!r}")
    if num_dofs is None:
        raise ValueError(f"{key} as a list needs the joint count (num_dofs)")
    if arr.shape[0] != num_dofs:
        raise ValueError(f"{key} has {arr.shape[0]} values for {num_dofs} joints")
    if not np.all(arr > 0):
        raise ValueError(f"{key} must be > 0 for every joint, got {list(arr)}")
    return arr


def _gripper_range(value: Any, key: str = "safety.gripper_range") -> Any:
    """``[low, high]`` as a tuple, or ``{name: [low, high]}`` as a dict of tuples."""
    if value is None:
        return None
    if isinstance(value, Mapping):
        return {str(name): _bounds(f"{key}[{name!r}]", b) for name, b in value.items()}
    return _bounds(key, value)


def _bounds(key: str, value: Any) -> Tuple[float, float]:
    try:
        low, high = (float(v) for v in value)
    except (TypeError, ValueError):
        raise ValueError(f"{key} must be [low, high], got {value!r}") from None
    if not low <= high:
        raise ValueError(f"{key} must be [low, high], got {[low, high]}")
    return low, high


def _base_velocity_limit(value: Any, key: str = "safety.max_base_velocity") -> Optional[np.ndarray]:
    """``[vx, vy, wz]`` limits as an array of three non-negative numbers."""
    if value is None:
        return None
    try:
        arr = np.asarray(value, dtype=float)
    except (TypeError, ValueError):
        raise ValueError(f"{key} must be [vx, vy, wz], got {value!r}") from None
    if arr.shape != (3,) or not np.all(np.isfinite(arr)) or np.any(arr < 0):
        raise ValueError(f"{key} must be [vx, vy, wz], three numbers >= 0, got {value!r}")
    return arr


#: Seconds a battery / temperature reading is reused before ``get_status`` is read again.
STATUS_PERIOD_S = 1.0

_POSITION_MODES = ("position", "pd")

#: ``ControlMode.PD``. Its ``joint_target`` is a pull, not a pose to reach, so
#: the fixed-range ``joint_limit`` check does not apply to it
#: (:meth:`SafetyGate._range_checked`); the state-relative checks still do.
_PD_MODE = "pd"

#: Slack (rad) on the step and error limits: a step of exactly the limit,
#: computed in floating point, passes.
_TOLERANCE = 1e-9


def _positive(key: str, value: Optional[float]) -> Optional[float]:
    if value is None:
        return None
    value = float(value)
    if not value > 0:
        raise ValueError(f"{key} must be > 0, got {value}")
    return value


def _non_finite(action: Any, joints: bool = False) -> str:
    """Name of the first numeric command field holding NaN / inf, or ``""``.

    With ``joints`` the joint targets, gains and gripper commands are checked too
    (the main check covers them itself).
    """
    fields = ("base_velocity", "base_target", "latent")
    if joints:
        fields += ("joint_target", "kp", "kd", "joint_velocity")
        for name, cmd in dict(getattr(action, "gripper", {}) or {}).items():
            if not np.all(np.isfinite(np.asarray(cmd, dtype=float))):
                return f"gripper[{name!r}]"
    for field in fields:
        value = getattr(action, field, None)
        if value is not None and not np.all(np.isfinite(np.asarray(value, dtype=float))):
            return field
    for name, pose in dict(getattr(action, "ee_targets", {}) or {}).items():
        if not np.all(np.isfinite(np.asarray(pose, dtype=float))):
            return f"ee_targets[{name!r}]"
    motion = getattr(action, "motion", None)
    if motion is not None:
        for field, arr in motion.arrays().items():
            if not np.all(np.isfinite(arr)):
                return f"motion.{field}"
    for m, sub in dict(getattr(action, "parts", {}) or {}).items():
        bad = _non_finite(sub, joints=True)
        if bad:
            return f"parts[{m!r}].{bad}"
    return ""
