"""Mondo Robotics Beni (LZ100 / LZ110) over nebi, the unofficial Beni library.

Beni's firmware balances the robot and takes only joystick-level commands; no
public interface reads or commands its joints. So this driver is a base with no
joints (``body/mondo/beni_base.yaml``): it takes ``BASE_VELOCITY`` (``[vx, vy,
wz]``, m/s and rad/s, body frame) and reports the base, while the 8-joint
``body/mondo/beni.yaml`` is the model for simulation.

nebi (``pip install 'hirobot[beni]'``, https://github.com/lukaville/nebi,
Apache-2.0, Python 3.10+) is asyncio-only. The driver runs nebi's client on its
own event loop in a daemon thread and waits on it from the caller's thread.

Commands. ``vx`` and ``wz`` become the stick axes ``ly = vx / max_speed`` and
``rx = -wz / max_yaw_rate`` (the scale of nebi's simulator: full stick is the
robot's ``md_function.max_speed`` m/s and ``md_function.max_yaw_rate`` deg/s,
read on connect, at the standard speed gear). That scale has not been checked
on a Beni. ``vy`` must be 0: on the robot the left stick's x axis is sideways
in some modes and body roll in others. nebi streams the stick word at 50 Hz and
centres the sticks itself 0.5 s after the last ``set_axes`` (``AXIS_TTL_S``);
the driver's watchdog (``command_timeout_s``, 0.3 s) centres them sooner.

Observation: ``base_orientation`` from pitch and roll (yaw is 0: the status
nebi decodes carries no heading), ``base_linear_velocity`` ``[v, 0, 0]`` from
the forward speed, in the body frame (no ``base_frame``: there is no position).
``extra``: ``gimbal_pitch`` (rad), ``body_height`` (m), ``posture`` (nebi's
``posture_name``), ``obstacle_distance`` (m). ``stamps["body"]`` is the arrival
of the last ``/status/robot/status``.

``estop()`` centres the sticks and sends nebi's ``emergency_stop`` (the joystick
word's e-stop bit; nebi's simulator folds the robot on it). ``reset()`` does
not stand the robot up: stand it with the app or nebi first.

Only checked against nebi's own simulator (``nebi.sim.MockNebiRobot``) over
localhost, not on a Beni.
"""

from __future__ import annotations

import asyncio
import math
import threading
import time
from typing import Any, Optional, Tuple

import numpy as np

from hirobot.control.watchdog import CommandWatchdog
from hirobot.core.embodiment import Embodiment
from hirobot.core.robot import Robot
from hirobot.core.stamps import Stamp
from hirobot.core.types import Action, BatteryState, ControlMode, Observation, RobotStatus
from hirobot.loading.registry import register_body
from hirobot.loading.sdk import require_sdk

WHO = "BeniNebiRobot"

#: nebi's posture states in which the robot balances and drives (BALANCING = 3).
BALANCING = 3
#: Defaults of ``md_function.max_speed`` (m/s) and ``max_yaw_rate`` (deg/s) in nebi's catalog.
DEFAULT_MAX_SPEED = 2.0
DEFAULT_MAX_YAW_RATE_DEG = 90.0


@register_body("mondo_nebi")
class BeniNebiRobot(Robot):
    """Mondo Beni as a base without joints, through nebi.

    Args:
        embodiment: A body with no joints and ``floating_base: true``
            (``body/mondo/beni_base.yaml``).
        host: The robot's address: ``192.168.7.1`` on its Wi-Fi access point
            (nebi's default), ``192.168.123.1`` over USB-C.
        connect_timeout: Seconds ``connect()`` waits for the session.
        command_timeout_s: Seconds without a new ``BASE_VELOCITY`` before the
            sticks are centred; ``None`` leaves it to nebi's 0.5 s.
        client_kwargs: More keyword arguments for ``nebi.AsyncNebiClient``
            (ports, ``bind_interface``, ``security_mode``); a simulator's
            ``client_kwargs()`` go here.
    """

    action_modes: Tuple[ControlMode, ...] = (ControlMode.BASE_VELOCITY,)

    def __init__(
        self,
        embodiment: Embodiment,
        host: str = "192.168.7.1",
        connect_timeout: float = 8.0,
        command_timeout_s: Optional[float] = 0.3,
        client_kwargs: Optional[dict] = None,
    ) -> None:
        if embodiment.num_dofs:
            raise ValueError(f"{WHO}: Beni's joints are not reachable through nebi; use a body "
                             f"with no joints (body/mondo/beni_base.yaml), not "
                             f"{embodiment.num_dofs} joints")
        self._embodiment = embodiment
        self._host = host
        self._connect_timeout = float(connect_timeout)
        self._client_kwargs = dict(client_kwargs or {})
        self._client: Any = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._thread: Optional[threading.Thread] = None
        self._max_speed = DEFAULT_MAX_SPEED
        self._max_yaw = math.radians(DEFAULT_MAX_YAW_RATE_DEG)
        self._seq = 0
        self._last_ts = 0.0
        #: Stick words sent (tests count commands with it).
        self.commands_sent = 0
        self.command_timeout_s = command_timeout_s
        self._watchdog = CommandWatchdog(WHO, command_timeout_s, self._centre_sticks,
                                         thread=True, lock=self._estop_signal.lock)

    @property
    def embodiment(self) -> Embodiment:
        return self._embodiment

    # ------------------------------------------------------------ lifecycle
    def connect(self) -> None:
        if self._client is not None:
            return
        require_sdk(__package__, WHO)
        try:
            from nebi import AsyncNebiClient
        except ImportError as exc:  # pragma: no cover - import guard
            raise ImportError(f"{WHO} needs nebi-lib (Python 3.10+); install it with "
                              "pip install 'hirobot[beni]'") from exc
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, name="beni-nebi",
                                        daemon=True)
        self._thread.start()
        kwargs = {"host": self._host, **self._client_kwargs}
        try:
            self._client = self._run(self._make_client(AsyncNebiClient, kwargs))
            self._run(self._client.connect(timeout=self._connect_timeout,
                                           auto_start_video=False),
                      self._connect_timeout + 2.0)
            self._read_limits()
        except BaseException:
            self.disconnect()
            raise

    @staticmethod
    async def _make_client(cls: Any, kwargs: dict) -> Any:
        return cls(**kwargs)  # built on the loop: it creates asyncio objects

    def _read_limits(self) -> None:
        """The stick scale: the robot's top speed and turn rate."""
        try:
            got = self._run(self._client.system.get_parameters(
                ["md_function.max_speed", "md_function.max_yaw_rate"]), 5.0)
            values = got.get("values") or {}
        except Exception:  # noqa: BLE001 - keep the catalog defaults
            values = {}
        self._max_speed = float(values.get("md_function.max_speed") or DEFAULT_MAX_SPEED)
        self._max_yaw = math.radians(float(values.get("md_function.max_yaw_rate")
                                           or DEFAULT_MAX_YAW_RATE_DEG))

    def reset(self, seed: Optional[int] = None) -> None:
        """Centre the sticks. Does not stand the robot up."""
        if self._client is not None:
            self._centre_sticks()

    def disconnect(self) -> None:
        self._watchdog.close()
        client, self._client = self._client, None
        loop, self._loop = self._loop, None
        thread, self._thread = self._thread, None
        if loop is None:
            return
        try:
            if client is not None:
                self._call(loop, client.motion.neutral)
                asyncio.run_coroutine_threadsafe(client.close(), loop).result(5.0)
        except Exception:  # noqa: BLE001 - still stop the loop
            pass
        finally:
            loop.call_soon_threadsafe(loop.stop)
            if thread is not None:
                thread.join(timeout=2.0)
            loop.close()

    # ------------------------------------------------------------ reading
    def get_observation(self) -> Observation:
        t = self._require().telemetry
        pitch, roll = math.radians(t.pitch_deg), math.radians(t.roll_deg)
        obs = Observation(joint_pos=np.zeros(0), joint_vel=np.zeros(0))
        obs.base_orientation = _quat_from_pitch_roll(pitch, roll)
        obs.base_linear_velocity = np.array([float(t.velocity_mps), 0.0, 0.0])
        obs.extra.update(
            gimbal_pitch=math.radians(t.gimbal_pitch_deg),
            body_height=float(t.height_cm) / 100.0,
            posture=str(t.posture_name),
            obstacle_distance=float(t.obstacle_cm) / 100.0,
        )
        ts = float(t.robot_state_ts or 0.0)
        if ts and ts != self._last_ts:
            self._last_ts, self._seq = ts, self._seq + 1
        obs.stamps["body"] = Stamp(ts or time.monotonic(), max(self._seq, 1))
        return obs

    def get_status(self) -> RobotStatus:
        status = RobotStatus(timestamp=time.time(), fault=self.fault)
        if self._client is None:
            return status
        t = self._client.telemetry
        if "/status/pmu/osd_status" in (t.topic_ts or {}):
            status.battery = BatteryState(soc=float(t.battery_soc))
        status.extra.update(charging=bool(t.charging), docked=bool(t.docked),
                            posture=str(t.posture_name), robot_state=int(t.robot_state))
        return status

    # ------------------------------------------------------------ commands
    def _send_action(self, action: Action) -> None:
        if action.mode != ControlMode.BASE_VELOCITY:
            raise ValueError(f"{WHO} takes base_velocity, got {action.mode.value}")
        client = self._require()
        if action.base_velocity is None:
            raise ValueError(f"{WHO}: BASE_VELOCITY needs Action.base_velocity [vx, vy, wz]")
        vx, vy, wz = (float(v) for v in np.asarray(action.base_velocity, dtype=float).reshape(3))
        if abs(vy) > 1e-6:
            raise ValueError(f"{WHO}: Beni takes no sideways speed (vy must be 0)")
        moving = abs(vx) > 1e-6 or abs(wz) > 1e-6
        if moving and client.telemetry.robot_state != BALANCING:
            raise ValueError(f"{WHO}: the robot is {client.telemetry.posture_name}, not balancing; "
                             "stand it up first")
        ly = float(np.clip(vx / self._max_speed, -1.0, 1.0))
        rx = float(np.clip(-wz / self._max_yaw, -1.0, 1.0))
        self._call(self._loop, client.motion.set_axes, ly=ly, rx=rx, lx=0.0)
        self.commands_sent += 1
        self._watchdog.feed(action.mode)

    def hold(self) -> None:
        """Stand still: centre the sticks (the firmware keeps balancing)."""
        self.send_action(Action(mode=ControlMode.BASE_VELOCITY, base_velocity=np.zeros(3)))

    def _centre_sticks(self, mode: Any = None) -> None:
        if self._client is not None:
            self._call(self._loop, self._client.motion.neutral)
            self.commands_sent += 1

    def _estop(self) -> None:
        self._watchdog.disarm()
        if self._client is None:
            return
        self._call(self._loop, self._client.motion.neutral)
        self._run(self._client.motion.emergency_stop(), 2.0)

    # ------------------------------------------------------------ the loop
    def _require(self) -> Any:
        if self._client is None:
            raise RuntimeError(f"{WHO}: not connected; call connect() first")
        return self._client

    def _run(self, coro: Any, timeout: Optional[float] = 10.0) -> Any:
        """Run ``coro`` on the client's loop and wait for it."""
        return asyncio.run_coroutine_threadsafe(coro, self._loop).result(timeout)

    @staticmethod
    def _call(loop: Any, fn: Any, *args: Any, **kwargs: Any) -> Any:
        """Call a synchronous nebi method on its loop (it touches loop-owned state)."""
        async def call() -> Any:
            return fn(*args, **kwargs)
        return asyncio.run_coroutine_threadsafe(call(), loop).result(5.0)


def _quat_from_pitch_roll(pitch: float, roll: float) -> np.ndarray:
    """``[x, y, z, w]`` for roll about x, then pitch about y, no yaw."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return np.array([sr * cp, cr * sp, -sr * sp, cr * cp])


__all__ = ["BeniNebiRobot"]
