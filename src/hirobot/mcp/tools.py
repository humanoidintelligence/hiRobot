"""The robot tools behind the MCP server, independent of the ``mcp`` SDK.

:class:`RobotTools` wraps one :class:`~hirobot.core.robot.Robot`. Every call
into the robot runs on one thread, one call at a time; :meth:`RobotTools.call`
is safe from any thread or event loop. ``stop`` is the exception: it does not
queue behind a running call. It bumps a counter at once; a ``send_actions``
submitted before it (running or still queued) sees the change before its next
step and stops. Then the stop itself is queued.

Which thread: by default a thread the tools own (``hirobot-mcp``). With a
:class:`CallerThreadExecutor` it is the thread that created the executor, which
runs the queued calls when it pumps (:meth:`CallerThreadExecutor.run_until`).
A simulator whose GL context is bound to the thread that created it (LIBERO /
robosuite with EGL) needs that: called from any other thread it returns
wrong images (garbled pixels, or the same frame for every camera) and
raises nothing. So create the executor, and pump it, on the
thread that created the simulator.

A tool returns a :class:`ToolResult`: a ``code`` (``"OK"`` or an error code from
:data:`ERROR_CODES`), JSON-able ``data``, ``frames`` (which coordinate frame a
``data`` field is in), zero or more JPEG images, and zero or more arrays (depth)
that the result only links to: their ``.npy`` bytes are MCP resources, read with
``resources/read``, and never part of ``data``. A call that fails before it
does anything raises :class:`ToolError` (with a code). :mod:`hirobot.mcp.server`
turns both into MCP results of one shape (``ok``, ``code``, ``message``,
``data``, ``frames``).
"""

from __future__ import annotations

import collections
import concurrent.futures
import logging
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Mapping, Optional, Sequence, Tuple

from hirobot.mcp.config import McpSettings, parse_mcp_config
from hirobot.mcp.convert import action_from_json, encode_image, jsonable, observation_dict

logger = logging.getLogger(__name__)

#: The name of the command lease the tools take.
LEASE_NAME = "mcp"


#: Error codes a result can carry; the first six are shared by every hi* MCP server.
ERROR_CODES = {
    "INVALID_INPUT": "bad arguments: unknown tool or argument, wrong type, a malformed action",
    "FRAME_MISMATCH": "an input in the wrong coordinate frame",
    "BACKEND_UNAVAILABLE": "the robot tools are closed",
    "BUSY": "another lease holds the robot",
    "TIMEOUT": "the call timed out",
    "INTERNAL": "an unexpected error",
    "SAFETY_REFUSED": "the SafetyGate (or the mcp envelope) refused a command",
    "LEASE_PREEMPTED": "a higher-priority caller took the robot from the MCP lease",
    "FAULT": "the robot is in a fault state (reset clears it)",
    "SKILL_REFUSED": "the robot refused a skill: unknown name, bad arguments, or it said no",
}


class ToolError(Exception):
    """A tool call that failed before it did anything (or, with ``execution_uncertain``
    in ``data``, one that may have moved the robot); the message goes back to the caller.

    Args:
        message: Why, for the caller.
        code: One of :data:`ERROR_CODES`.
        data: Diagnostics returned with the error (JSON-able).
    """

    def __init__(self, message: str, code: str = "INVALID_INPUT",
                 data: Optional[Dict[str, Any]] = None) -> None:
        super().__init__(message)
        self.code = code
        self.data = dict(data or {})


def error_code(exc: BaseException) -> str:
    """The error code for an exception a robot call raised."""
    from hirobot.control.arbiter import PreemptedError, RobotBusyError
    from hirobot.control.safety import SafetyError
    from hirobot.core.robot import RobotFaultError
    from hirobot.core.robot_skills import RobotSkillError

    for kind, code in ((ToolError, None), (PreemptedError, "LEASE_PREEMPTED"),
                       (RobotBusyError, "BUSY"), (SafetyError, "SAFETY_REFUSED"),
                       (RobotFaultError, "FAULT"), (RobotSkillError, "SKILL_REFUSED"),
                       (ValueError, "INVALID_INPUT")):
        if isinstance(exc, kind):
            return code or exc.code  # type: ignore[attr-defined]
    return "INTERNAL"


class CallerThreadExecutor:
    """Runs the robot calls of :class:`RobotTools` on the thread that creates it.

    Calls are queued from any thread (the MCP server's) and run, one at a time,
    only while the owner thread pumps: :meth:`run_until` or :meth:`run_pending`.
    Create it on the thread that created the simulator and pump there (see the
    module doc for why a GL-bound simulator needs this).

    A call that is still queued after ``start_timeout`` seconds fails with
    ``TIMEOUT`` and is dropped (it never runs): the owner stopped pumping. One
    that has started is waited for. After :meth:`close`, queued calls fail with
    ``BACKEND_UNAVAILABLE`` and new ones are refused. A call submitted from the
    owner thread itself runs at once, inline.

    Args:
        start_timeout: How long a queued call waits for the owner to pick it up;
            ``None`` waits forever.
    """

    def __init__(self, *, start_timeout: Optional[float] = 30.0) -> None:
        self.start_timeout = start_timeout
        self.owner = threading.get_ident()
        self._queue: "collections.deque[Tuple[concurrent.futures.Future, Callable[..., Any], tuple]]" = \
            collections.deque()
        self._cond = threading.Condition()
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    def submit(self, fn: Callable[..., Any], *args: Any) -> "concurrent.futures.Future":
        """Queue ``fn(*args)`` for the owner thread; safe from any thread."""
        fut: concurrent.futures.Future = concurrent.futures.Future()
        with self._cond:
            if self._closed:
                raise ToolError("the thread running robot calls has shut down", "BACKEND_UNAVAILABLE")
            if threading.get_ident() != self.owner:
                self._queue.append((fut, fn, args))
                self._cond.notify_all()
                return fut
        fut.set_running_or_notify_cancel()  # the owner itself: run it now, inline
        _run_into(fut, fn, args)
        return fut

    def run_pending(self) -> int:
        """Run the calls queued now, without waiting for more. Returns how many ran.

        Must be called on the owner thread.
        """
        self._check_owner()
        with self._cond:
            n = len(self._queue)
        ran = 0
        for _ in range(n):
            with self._cond:
                if self._closed or not self._queue:
                    break
                fut, fn, args = self._queue.popleft()
            ran += self._run_one(fut, fn, args)
        return ran

    def run_until(self, stop: Any = None, timeout: Optional[float] = None,
                  poll: float = 0.05) -> int:
        """Run queued calls on this thread until ``stop``, ``timeout`` or :meth:`close`.

        Args:
            stop: A ``threading.Event`` or a no-argument callable; the loop ends
                once it is set or returns true (checked between calls, and at
                least every ``poll`` seconds while idle). ``None``: until
                ``timeout`` or :meth:`close`. Calls still queued then stay queued.
            timeout: Seconds to pump at most (a running call is not cut short);
                ``None`` for no limit.
            poll: How often an idle loop checks ``stop``.

        Returns how many calls ran. Must be called on the owner thread.
        """
        self._check_owner()
        if stop is None:
            done: Callable[[], bool] = lambda: False  # noqa: E731
        elif isinstance(stop, threading.Event):
            done = stop.is_set
        elif callable(stop):
            done = stop
        else:
            raise TypeError(f"stop must be a threading.Event or a callable, got {stop!r}")
        deadline = None if timeout is None else time.monotonic() + timeout
        ran = 0
        while True:
            with self._cond:
                while not self._queue:
                    if self._closed or done():
                        return ran
                    left = None if deadline is None else deadline - time.monotonic()
                    if left is not None and left <= 0:
                        return ran
                    self._cond.wait(poll if left is None else min(poll, left))
                if self._closed or done():
                    return ran
                fut, fn, args = self._queue.popleft()
            ran += self._run_one(fut, fn, args)
            if deadline is not None and time.monotonic() >= deadline:
                return ran

    def run_forever(self) -> int:
        """:meth:`run_until` with no stop and no timeout: until :meth:`close`."""
        return self.run_until()

    def close(self) -> None:
        """Refuse new calls, fail the queued ones (``BACKEND_UNAVAILABLE``) and end
        the pump loop. A call already running finishes. Safe from any thread, twice."""
        with self._cond:
            self._closed = True
            queued, self._queue = list(self._queue), collections.deque()
            self._cond.notify_all()
        for fut, _, _ in queued:
            if fut.set_running_or_notify_cancel():
                fut.set_exception(ToolError("the robot tools shut down before this call ran",
                                            "BACKEND_UNAVAILABLE"))

    def _check_owner(self) -> None:
        if threading.get_ident() != self.owner:
            raise RuntimeError("a CallerThreadExecutor runs calls only on the thread that created it")

    @staticmethod
    def _run_one(fut: "concurrent.futures.Future", fn: Callable[..., Any], args: tuple) -> int:
        if not fut.set_running_or_notify_cancel():  # it gave up waiting: drop it, never run it
            return 0
        _run_into(fut, fn, args)
        return 1

    def _cancel(self, fut: "concurrent.futures.Future") -> bool:
        """Drop ``fut`` if it is still queued and wake whoever waits on it;
        ``False`` if the pump has already taken it (it runs, or has run)."""
        with self._cond:
            kept = collections.deque(i for i in self._queue if i[0] is not fut)
            if len(kept) == len(self._queue):
                return False
            self._queue = kept
        # Out of the queue, so the pump never sees it: cancel and notify are ours alone.
        # cancel() alone does not wake concurrent.futures.wait(); the notify does.
        fut.cancel()
        fut.set_running_or_notify_cancel()
        return True


def _run_into(fut: "concurrent.futures.Future", fn: Callable[..., Any], args: tuple) -> None:
    try:
        fut.set_result(fn(*args))
    except BaseException as exc:  # noqa: BLE001 - goes back to the waiting caller
        fut.set_exception(exc)


@dataclass
class Image:
    """One encoded image in a tool result."""

    camera: str
    jpeg: bytes
    width: int
    height: int


@dataclass
class ArrayResource:
    """One array a tool result points to: an MCP resource holding ``.npy`` bytes.

    The result carries only ``uri`` and ``meta``; a client reads the bytes with
    ``resources/read``. :class:`RobotTools` keeps the last few (``depth_keep``).
    """

    uri: str
    name: str
    npy: bytes
    meta: Dict[str, Any]


@dataclass
class ToolResult:
    """What a tool returns. ``code`` other than ``"OK"`` marks a failure that still
    has a result (a ``send_actions`` chunk a step of which was refused)."""

    data: Dict[str, Any]
    images: List[Image] = field(default_factory=list)
    arrays: List[ArrayResource] = field(default_factory=list)
    code: str = "OK"
    message: str = ""
    frames: Dict[str, str] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.code == "OK"


@dataclass(frozen=True)
class ToolSpec:
    """One tool: its name, category, description, JSON Schema for its arguments, and
    for its result's ``data``; ``read_only`` / ``idempotent`` become its MCP hints."""

    name: str
    category: str
    description: str
    schema: Dict[str, Any]
    output: Dict[str, Any] = field(default_factory=lambda: {"type": "object"})
    read_only: bool = False
    idempotent: bool = False


_NO_ARGS: Dict[str, Any] = {"type": "object", "properties": {}, "additionalProperties": False}

_IMAGES_ARGS = {
    "images": {"type": "boolean", "default": True,
               "description": "Include camera images (JPEG). False returns only the state."},
    "cameras": {"type": "array", "items": {"type": "string"},
                "description": "Cameras to include; default all. See describe_robot."},
    "depth": {"type": "boolean", "default": False,
              "description": "Also return the depth image of each included camera that has depth "
                             "(describe_robot: depth true), as a link to an MCP resource holding "
                             "a .npy at the camera's full resolution, registered to its colour "
                             "image (the intrinsics in describe_robot apply), in metres along "
                             "the optical axis, 0 where there is no reading. Its frame "
                             "camera:<name> is the camera's optical frame (OpenCV: x right, "
                             "y down, z forward). Read it with resources/read."},
}

_ACTION_SCHEMA: Dict[str, Any] = {
    "type": "object",
    "description": (
        "One robot command. mode is one of the robot's action_modes (describe_robot). "
        "describe_robot's action_mode_info gives, per mode, the value range, whether "
        "values outside it are clipped, units and frame on this robot: read it first. "
        "Joint modes (position, velocity, torque, pd) take joint_target: a list with one value "
        "per joint in describe_robot order, or {joint name: value}. cartesian takes "
        "ee_targets {end effector: [x, y, z, qx, qy, qz, qw]}; cartesian_delta takes "
        "[dx, dy, dz, dax, day, daz]. gripper is {end effector: opening 0 (closed) .. 1 (open)}. "
        "base_velocity is [vx, vy, wz] (m/s, rad/s); base_target [x, y, yaw]. "
        "A robot with parts may take parts {part: action} instead."),
    "properties": {
        "mode": {"type": "string"},
        "joint_target": {"type": ["array", "object"]},
        "kp": {"type": ["array", "object"]},
        "kd": {"type": ["array", "object"]},
        "joint_velocity": {"type": ["array", "object"]},
        "joint_names": {"type": "array", "items": {"type": "string"}},
        "ee_targets": {"type": "object"},
        "gripper": {"type": "object", "additionalProperties": {"type": "number"}},
        "base_velocity": {"type": "array", "items": {"type": "number"}},
        "base_target": {"type": "array", "items": {"type": "number"}},
        "latent": {"type": "array", "items": {"type": "number"}},
        "parts": {"type": "object"},
    },
    "additionalProperties": False,
}


def _out(**props: Any) -> Dict[str, Any]:
    """The JSON Schema of a result's ``data`` (more fields may come)."""
    return {"type": "object", "properties": props}


_OBJ, _BOOL, _INT = {"type": "object"}, {"type": "boolean"}, {"type": "integer"}
_STR, _LIST = {"type": "string"}, {"type": "array"}
#: The observation fields get_observation, send_actions and reset return.
_OBS_OUT = dict(observation=_OBJ, images=_LIST, missing_images=_LIST, depth=_LIST,
                missing_depth=_LIST, camera_poses=_OBJ, success=_BOOL, done=_BOOL,
                reward={"type": ["number", "null"]})


def tool_specs(settings: McpSettings) -> List[ToolSpec]:
    """The tools ``settings`` enables, in category order."""
    n = settings.max_steps
    every = [
        ToolSpec("describe_robot", "observe",
                 "What the robot is: name, kind, control rate, joints (names and limits, in the "
                 "order joint lists use), end effectors, cameras with intrinsics and mount, "
                 "action modes, and which tools are on. Call this first.", _NO_ARGS,
                 _out(name=_STR, kind=_STR, control_hz={"type": "number"}, floating_base=_BOOL,
                      joints=_LIST, end_effectors=_LIST, cameras=_LIST, action_modes=_LIST,
                      direct_joints=_LIST, parts=_LIST, tools=_LIST, max_steps=_INT),
                 read_only=True, idempotent=True),
        ToolSpec("get_observation", "observe",
                 "The robot's current state (joint positions and velocities by name, "
                 "end-effector poses, gripper openings, base state), camera images, each "
                 "camera's pose at this observation (camera_poses: [x, y, z, qx, qy, qz, qw], "
                 "metres, the camera's optical frame in the robot's base frame), and "
                 "optionally depth.",
                 {"type": "object", "properties": dict(_IMAGES_ARGS), "additionalProperties": False},
                 _out(**_OBS_OUT), read_only=True, idempotent=True),
        ToolSpec("get_robot_status", "observe",
                 "Health and progress: fault, battery, temperatures, safety-gate counts, the "
                 "command in progress, whether a skill is running.", _NO_ARGS,
                 _out(skill_running=_BOOL, mcp_lease={"enum": ["held", "preempted", "none"]}),
                 read_only=True, idempotent=True),
        ToolSpec("send_actions", "act",
                 f"Send 1 to {n} actions, one per control tick at the robot's control rate, then "
                 "hold still. Returns how many were sent, why it stopped, and the new observation. "
                 "Each action goes through the robot's safety checks; a refused one stops the "
                 "chunk. Nothing runs after this returns.",
                 {"type": "object", "properties": {
                     "actions": {"type": "array", "items": _ACTION_SCHEMA, "minItems": 1,
                                 "maxItems": n},
                     **_IMAGES_ARGS},
                  "required": ["actions"], "additionalProperties": False},
                 _out(sent=_INT, of=_INT, stopped={"enum": ["done", "refused", "stop"]},
                      error=_STR, execution_uncertain=_BOOL, **_OBS_OUT)),
        ToolSpec("hold", "act", "Hold the robot still where it is.", _NO_ARGS, _out(held=_BOOL),
                 idempotent=True),
        ToolSpec("stop", "act",
                 "Stop now: interrupt a send_actions in progress and any running skill, then hold "
                 "still. This is not an emergency stop.", _NO_ARGS, _out(stopped=_BOOL),
                 idempotent=True),
        ToolSpec("list_skills", "skill",
                 "Skills the robot can run, each with a description and an argument schema.",
                 _NO_ARGS, _out(skills=_LIST), read_only=True, idempotent=True),
        ToolSpec("run_skill", "skill",
                 "Start a skill from list_skills. Returns once it has started; poll "
                 "get_robot_status for skill_running, or call stop_skill.",
                 {"type": "object", "properties": {
                     "name": {"type": "string"},
                     "args": {"type": "object", "description": "The skill's arguments."}},
                  "required": ["name"], "additionalProperties": False},
                 _out(started={})),
        ToolSpec("stop_skill", "skill", "Stop the running skill and hold still.", _NO_ARGS,
                 _out(stopped=_BOOL), idempotent=True),
        ToolSpec("reset", "episode",
                 "Reset the robot to its initial state (a simulator starts a new episode). "
                 "Returns the new observation.",
                 {"type": "object", "properties": {
                     "seed": {"type": "integer", "description": "Scene seed, for simulators."},
                     **_IMAGES_ARGS},
                  "additionalProperties": False},
                 _out(reset=_BOOL, **_OBS_OUT)),
    ]
    return [t for t in every if t.category in settings.tools]


class RobotTools:
    """The MCP tools of one robot (see the module doc).

    Args:
        robot: A connected robot, usually from :func:`hirobot.make_robot`.
        settings: What to serve; default: the robot's ``mcp:`` config section.
        sleep: Waits between ``send_actions`` steps (tests replace it).
        clock: ``time.monotonic`` by default.
        executor: Where robot calls run: ``None`` (default) a thread of the tools'
            own; a :class:`CallerThreadExecutor` its owner thread, while it pumps.
            :meth:`close` does not close an executor it was given.
    """

    def __init__(self, robot: Any, settings: Optional[McpSettings] = None, *,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic,
                 executor: Optional[CallerThreadExecutor] = None) -> None:
        self.robot = robot
        self.settings = settings if settings is not None else parse_mcp_config(
            getattr(robot, "mcp_config", None))
        self.specs = tool_specs(self.settings)
        self._by_name = {t.name: t for t in self.specs}
        self._sleep = sleep
        self._clock = clock
        self._stops = 0  # bumped by every stop(); read without a lock (an int, one writer path)
        self._stops_lock = threading.Lock()
        self._caller = executor
        self._executor: Any = executor if executor is not None else \
            concurrent.futures.ThreadPoolExecutor(1, thread_name_prefix="hirobot-mcp")
        self._pending: "set[concurrent.futures.Future]" = set()  # queued on a caller executor
        self._pending_lock = threading.Lock()
        self._lease: Any = None
        self._closed = False
        # Depth resources for resources/read: uri -> ArrayResource, oldest first.
        self._arrays: "collections.OrderedDict[str, ArrayResource]" = collections.OrderedDict()
        self._arrays_lock = threading.Lock()
        self._array_count = 0
        emb = robot.embodiment
        self._joint_names = [j.name for j in emb.joints]
        self._period = 1.0 / emb.control_hz if emb.control_hz else 0.0

    # ------------------------------------------------------------ calling

    @property
    def thread_ident(self) -> Optional[int]:
        """The robot thread's ident, once it has run a call."""
        return getattr(self, "_ident", None)

    def call(self, name: str, args: Optional[Mapping[str, Any]] = None) -> ToolResult:
        """Run tool ``name`` with ``args`` (a JSON object) and wait for it.

        Raises :class:`ToolError` for an unknown or disabled tool, bad arguments,
        or a command the robot refused.
        """
        if self._closed:
            raise ToolError("the robot tools are closed", "BACKEND_UNAVAILABLE")
        spec = self._by_name.get(name)
        if spec is None:
            off = [t.name for t in tool_specs(McpSettings(tools=tuple(_all_categories())))
                   if t.name == name]
            raise ToolError(f"tool {name!r} is not enabled (mcp: tools: {list(self.settings.tools)})"
                            if off else f"unknown tool {name!r}")
        args = dict(args or {})
        _check_args(spec, args)
        if name == "stop":
            with self._stops_lock:
                self._stops += 1  # seen by any send_actions submitted before this
        elif name == "send_actions":
            args["_stops_at_submit"] = self._stops
        if self._caller is None:
            return self._executor.submit(self._run, name, args).result()
        return self._call_on_caller(name, args)

    def _call_on_caller(self, name: str, args: Dict[str, Any]) -> ToolResult:
        """Queue on the caller executor; give up (``TIMEOUT``) if it is not picked up in
        its ``start_timeout``, fail (``BACKEND_UNAVAILABLE``) if the tools close first."""
        ex = self._caller
        assert ex is not None
        fut = ex.submit(self._run, name, args)
        with self._pending_lock:
            self._pending.add(fut)
        try:
            concurrent.futures.wait([fut], timeout=ex.start_timeout)
            if not fut.done() and ex._cancel(fut):
                raise ToolError(f"{name} was not run: the thread running robot calls did not pick "
                                f"it up within {ex.start_timeout} s (is it pumping?)", "TIMEOUT")
            return fut.result()
        except concurrent.futures.CancelledError:
            raise ToolError(f"{name} was not run: the robot tools closed first",
                            "BACKEND_UNAVAILABLE") from None
        finally:
            with self._pending_lock:
                self._pending.discard(fut)

    def read_array(self, uri: str) -> ArrayResource:
        """A depth resource a recent result linked to; safe from any thread.

        Only the last ``depth_keep`` are kept. Raises :class:`ToolError` for
        any other URI.
        """
        with self._arrays_lock:
            res = self._arrays.get(uri)
        if res is None:
            raise ToolError(f"no resource {uri!r}: it was never returned, or more than "
                            f"{self.settings.depth_keep} depth images came after it")
        return res

    def list_arrays(self) -> List[ArrayResource]:
        """The depth resources that can still be read, oldest first."""
        with self._arrays_lock:
            return list(self._arrays.values())

    def _keep_array(self, res: ArrayResource) -> None:
        with self._arrays_lock:
            self._arrays[res.uri] = res
            while len(self._arrays) > self.settings.depth_keep:
                self._arrays.popitem(last=False)

    def close(self) -> None:
        """Refuse new calls, release the lease and stop the robot thread. Does not
        disconnect the robot. Safe from any thread, twice.

        With a caller executor: calls of these tools still queued fail with
        ``BACKEND_UNAVAILABLE`` (they never run); a call already running finishes;
        the lease is released on the calling thread (leases are thread-safe), and
        the executor itself stays open.
        """
        if self._closed:
            return
        self._closed = True

        def release() -> None:
            if self._lease is not None:
                self._lease.release()
                self._lease = None
        if self._caller is not None:
            with self._pending_lock:
                pending = list(self._pending)
            for fut in pending:
                self._caller._cancel(fut)
            release()
            return
        try:
            self._executor.submit(release).result(timeout=5.0)
        except Exception:  # noqa: BLE001 - best effort on shutdown
            logger.exception("releasing the MCP lease failed")
        self._executor.shutdown(wait=False)

    def __enter__(self) -> "RobotTools":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def _run(self, name: str, args: Dict[str, Any]) -> ToolResult:
        self._ident = threading.get_ident()
        try:
            return getattr(self, "_tool_" + name)(**args)
        except ToolError:
            raise
        except Exception as exc:  # noqa: BLE001 - every failure goes back with a code
            code = error_code(exc)
            data = {}
            if code == "INTERNAL":
                logger.exception("MCP tool %s failed", name)
                if self._by_name[name].category != "observe":
                    data["execution_uncertain"] = True  # it may have moved the robot
            raise ToolError(f"{type(exc).__name__}: {exc}", code, data) from exc

    # --------------------------------------------------------------- lease

    def _commander(self) -> Any:
        """Who commands: the MCP lease (taken on first use) when action tools are on."""
        if self._lease is not None and self._lease.active:
            return self._lease
        if self._lease is not None and self._lease.preempted:
            raise ToolError(f"the MCP lease was preempted by {self._lease.preempted_by!r}; "
                            "the robot is someone else's now", "LEASE_PREEMPTED")
        self._lease = self.robot.claim(LEASE_NAME, envelope=self.settings.envelope or None)
        return self._lease

    # --------------------------------------------------------------- observe

    def _tool_describe_robot(self) -> ToolResult:
        robot, emb = self.robot, self.robot.embodiment
        cameras = []
        for cam in emb.cameras:
            entry: Dict[str, Any] = {"name": cam.name, "width": cam.width, "height": cam.height,
                                     "depth": cam.depth}
            try:
                info = robot.camera_info(cam.name)
                entry["intrinsics"] = info.intrinsics
                entry["intrinsics_source"] = info.intrinsics_source
                entry["mount"] = info.mount
            except Exception as exc:  # noqa: BLE001 - describe what we can
                entry["camera_info_error"] = str(exc)
            cameras.append(entry)
        data = {
            "name": emb.name, "kind": emb.kind, "control_hz": emb.control_hz,
            "floating_base": emb.floating_base,
            "joints": [{"name": j.name, "position_limit": j.position_limit,
                        "torque_limit": j.torque_limit, "drive": j.drive} for j in emb.joints],
            "end_effectors": [{"name": e.name, "has_gripper": e.has_gripper} for e in emb.end_effectors],
            "cameras": cameras,
            "action_modes": [m.value for m in robot.action_modes],
            "action_mode_info": {
                m.value: emb.action_mode_info[m.value].model_dump(exclude_none=True)
                for m in robot.action_modes if m.value in emb.action_mode_info},
            "direct_joints": list(robot.direct_joints),
            "parts": sorted(p for p in (emb.parts or {}) if p),
            "tools": [t.name for t in self.specs],
            "max_steps": self.settings.max_steps,
        }
        return ToolResult(jsonable(data))

    def _tool_get_observation(self, images: bool = True,
                              cameras: Optional[Sequence[str]] = None,
                              depth: bool = False) -> ToolResult:
        return self._observation({}, images, cameras, depth)

    def _tool_get_robot_status(self) -> ToolResult:
        status = jsonable(self.robot.get_status())
        status["skill_running"] = bool(self.robot.robot_skill_running)
        lease = self._lease
        status["mcp_lease"] = ("held" if lease is not None and lease.active else
                               "preempted" if lease is not None and lease.preempted else "none")
        return ToolResult(status)

    def _observation(self, data: Dict[str, Any], images: bool,
                     cameras: Optional[Sequence[str]], depth: bool = False) -> ToolResult:
        obs = self.robot.get_observation()
        out = dict(data)
        out["observation"] = observation_dict(obs, self._joint_names)
        for key in ("success", "done", "reward"):
            val = getattr(self.robot, key, None)
            if val is not None:
                out[key] = jsonable(val)
        result = ToolResult(out)
        if images:
            names = list(obs.images) if cameras is None else list(cameras)
            missing = [c for c in names if c not in obs.images]
            if missing:
                out["missing_images"] = missing
            for cam in names:
                if cam in obs.images:
                    jpeg, (w, h) = encode_image(obs.images[cam], self.settings.image_max_side,
                                                self.settings.image_quality)
                    result.images.append(Image(cam, jpeg, w, h))
            out["images"] = [{"camera": i.camera, "width": i.width, "height": i.height}
                             for i in result.images]
        if depth:
            names = list(obs.depth) if cameras is None else list(cameras)
            missing = [c for c in names if c not in obs.depth]
            if missing:
                out["missing_depth"] = missing
            for cam in names:
                if cam in obs.depth:
                    result.arrays.append(self._depth_resource(cam, obs))
            out["depth"] = [{"camera": a.meta["camera"], "uri": a.uri, "width": a.meta["shape"][1],
                             "height": a.meta["shape"][0]} for a in result.arrays]
        if images or depth:
            poses = self._camera_poses(obs, cameras)
            if poses:
                out["camera_poses"] = poses
                result.frames["camera_poses"] = "base"
        if "ee_poses" in out["observation"]:
            result.frames["observation.ee_poses"] = "base"
        if obs.base_frame:
            for key in ("base_position", "base_orientation"):
                if key in out["observation"]:
                    result.frames["observation." + key] = obs.base_frame
        return result

    def _camera_poses(self, obs: Any, cameras: Optional[Sequence[str]]) -> Dict[str, Any]:
        """Each camera's optical frame in the base frame at ``obs``: ``[x, y, z, qx, qy, qz, qw]``.

        :func:`~hirobot.geometry.kinematics.camera_pose_in_base` on this very
        observation, so the pose belongs to the images returned with it. A camera
        whose pose cannot be worked out (no mount, no MJCF model) is left out;
        describe_robot still gives its mount.
        """
        from hirobot.geometry.kinematics import camera_pose_in_base

        names = [c.name for c in self.robot.embodiment.cameras]
        if cameras is not None:
            names = [c for c in cameras if c in names]
        poses: Dict[str, Any] = {}
        for cam in names:
            try:
                pos, quat = camera_pose_in_base(self.robot, cam, obs)
            except Exception as exc:  # noqa: BLE001 - a pose we cannot give is left out
                logger.debug("camera %s: no pose in the base frame: %s", cam, exc)
                continue
            poses[cam] = jsonable(list(pos) + list(quat))
        return poses

    def _depth_resource(self, cam: str, obs: Any) -> ArrayResource:
        import io

        import numpy as np

        arr = np.ascontiguousarray(obs.depth[cam], dtype=np.float32)
        buf = io.BytesIO()
        np.save(buf, arr, allow_pickle=False)
        self._array_count += 1
        uri = f"hirobot://{self.robot.embodiment.name}/depth/{cam}/{self._array_count}"
        meta: Dict[str, Any] = {
            "camera": cam, "dtype": "float32", "shape": list(arr.shape), "unit": "m",
            "frame": f"camera:{cam}",
            "registered_to": f"the colour image of {cam} (same size, same intrinsics)",
            "invalid": 0.0}
        stamp = obs.stamps.get(cam) if obs.stamps else None
        if stamp is not None:
            meta["stamp"] = {"t": stamp.t, "seq": stamp.seq}
        res = ArrayResource(uri, f"depth {cam} #{self._array_count}", buf.getvalue(), jsonable(meta))
        self._keep_array(res)
        return res

    # ------------------------------------------------------------------ act

    def _tool_send_actions(self, actions: Sequence[Any], images: bool = True,
                           cameras: Optional[Sequence[str]] = None, depth: bool = False,
                           _stops_at_submit: int = 0) -> ToolResult:
        if not 1 <= len(actions) <= self.settings.max_steps:
            raise ToolError(f"actions: give 1 to {self.settings.max_steps} actions, got {len(actions)}")
        try:
            parsed = [action_from_json(a, self._joint_names, f"actions[{i}]")
                      for i, a in enumerate(actions)]
        except ValueError as exc:
            raise ToolError(str(exc)) from None
        def stop_asked() -> bool:
            return self._stops != _stops_at_submit

        if stop_asked():
            return self._observation({"sent": 0, "of": len(parsed), "stopped": "stop"},
                                     images, cameras, depth)
        commander = self._commander()
        sent, stopped, error, code, uncertain = 0, "done", None, "OK", False
        next_t = self._clock()
        try:
            for action in parsed:
                if stop_asked():
                    stopped = "stop"
                    break
                wait = next_t - self._clock()
                if wait > 0:
                    self._sleep(wait)
                if stop_asked():
                    stopped = "stop"
                    break
                try:
                    commander.send_action(action)
                except Exception as exc:  # noqa: BLE001 - reported, then hold
                    stopped, error, code = "refused", f"{type(exc).__name__}: {exc}", error_code(exc)
                    uncertain = code == "INTERNAL"  # the step may have reached the robot
                    break
                sent += 1
                next_t += self._period
        finally:
            try:
                commander.hold()
            except Exception as exc:  # noqa: BLE001
                logger.warning("hold after send_actions failed: %s", exc)
                uncertain = True  # it may still be moving
                if error is None:
                    stopped, error = "refused", f"hold failed: {type(exc).__name__}: {exc}"
                    code = error_code(exc)
        data: Dict[str, Any] = {"sent": sent, "of": len(parsed), "stopped": stopped}
        if error is not None:
            data["error"] = error
        if uncertain:
            data["execution_uncertain"] = True
        result = self._observation(data, images, cameras, depth)
        if code != "OK":
            result.code = code
            result.message = f"{error} ({sent} of {len(parsed)} sent)"
        return result

    def _tool_hold(self) -> ToolResult:
        self._commander().hold()
        return ToolResult({"held": True})

    def _tool_stop(self) -> ToolResult:
        # call() bumped the counter; a send_actions submitted before us has stopped.
        errors = []
        if "skill" in self.settings.tools or self.robot.robot_skill_running:
            try:
                self.robot.stop_robot_skill()
            except Exception as exc:  # noqa: BLE001
                errors.append(f"stop_skill: {exc}")
        try:
            self._commander().hold()
        except Exception as exc:  # noqa: BLE001
            errors.append(f"hold: {exc}")
        if errors:
            raise ToolError("; ".join(errors), "INTERNAL", {"execution_uncertain": True})
        return ToolResult({"stopped": True})

    # ---------------------------------------------------------------- skill

    def _tool_list_skills(self) -> ToolResult:
        return ToolResult({"skills": [jsonable(s) for s in self.robot.list_robot_skills()]})

    def _tool_run_skill(self, name: str, args: Optional[Mapping[str, Any]] = None) -> ToolResult:
        result = self._commander().run_robot_skill(name, dict(args or {}))
        if self._lease is not None and self._lease.preempted:
            # A layer skill takes the stream from our own lease; it is ours, so the
            # next command claims again (and is told the robot is busy while it runs).
            self._lease = None
        return ToolResult({"started": jsonable(result)})

    def _tool_stop_skill(self) -> ToolResult:
        self.robot.stop_robot_skill()
        return ToolResult({"stopped": True})

    # -------------------------------------------------------------- episode

    def _tool_reset(self, seed: Optional[int] = None, images: bool = True,
                    cameras: Optional[Sequence[str]] = None, depth: bool = False) -> ToolResult:
        self._commander().reset(seed=seed)
        return self._observation({"reset": True}, images, cameras, depth)


def _all_categories() -> Tuple[str, ...]:
    from hirobot.mcp.config import CATEGORIES

    return CATEGORIES


def _check_args(spec: ToolSpec, args: Mapping[str, Any]) -> None:
    """The argument names and top-level types a tool takes (the robot checks the rest)."""
    props = spec.schema.get("properties", {})
    unknown = sorted(set(args) - set(props))
    if unknown:
        raise ToolError(f"{spec.name}: unknown argument(s) {unknown}; it takes {sorted(props)}")
    missing = [k for k in spec.schema.get("required", []) if k not in args]
    if missing:
        raise ToolError(f"{spec.name}: missing argument(s) {missing}")
    py = {"boolean": bool, "integer": int, "string": str, "array": (list, tuple), "object": Mapping}
    for key, val in args.items():
        want = props[key].get("type")
        if val is None or want is None:
            continue
        kinds = want if isinstance(want, list) else [want]
        ok = any(isinstance(val, py[k]) and not (k == "integer" and isinstance(val, bool))
                 for k in kinds if k in py)
        if not ok:
            raise ToolError(f"{spec.name}: {key} must be {' or '.join(kinds)}, "
                            f"got {type(val).__name__}")
