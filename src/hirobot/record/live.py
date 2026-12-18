"""Watch a running robot from another process: state, camera frames and events over a socket.

:class:`LiveMonitor` serves one AF_UNIX stream socket (mode 0600). Every
connected client gets JSON lines: a ``hello``, then the robot's state at most
``state_hz`` times a second, camera frames as small JPEGs at most ``frame_hz``
times a second, commands, the events the caller sends with :meth:`LiveMonitor.event`,
and a ``heartbeat`` whenever nothing else went out for ``heartbeat_s``. The
protocol is in ``docs/live.md``.

The monitor is a listener on the robot (``robot.add_listener``). Its callbacks
run on the caller's thread and only compare a time and append to a queue; the
monitor's own thread accepts clients, builds and encodes the messages and
writes them, without ever blocking the caller. State, frames, commands and
heartbeats are dropped (oldest first) for a client that reads too slowly;
events are never dropped for a connected client: one that falls
``max_event_backlog`` events behind is disconnected instead.

Needs Pillow (``pip install 'hirobot[live]'``): importing this module raises
``ImportError`` without it.
"""

from __future__ import annotations

try:
    import PIL  # noqa: F401
except ImportError:
    raise ImportError("hirobot.record.live needs Pillow: pip install 'hirobot[live]'") from None

import base64
import collections
import enum
import itertools
import json
import logging
import math
import os
import selectors
import socket
import stat
import tempfile
import threading
import time
from typing import Any, Deque, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from hirobot.core.images import encode_image

logger = logging.getLogger(__name__)

#: The protocol version in every ``hello``. A change that breaks a client raises it.
PROTOCOL_VERSION = 1

#: Field names :meth:`LiveMonitor.event` refuses: the envelope's own.
RESERVED_FIELDS = ("type", "kind", "t")

#: State, frame, command and heartbeat messages queued per client; past it the oldest go.
CLIENT_QUEUE = 16

#: Samples the listener callbacks hand over that the monitor thread has not taken yet.
_INBOX = 16

#: How often the monitor thread wakes with nothing to do (s): new samples wait at most this.
_TICK_S = 0.02

#: How long :meth:`LiveMonitor.close` keeps sending queued events to the clients (s).
_CLOSE_FLUSH_S = 1.0

#: At most this many ``tactile_full`` arrays a second (``tactile_full=True``).
TACTILE_FULL_HZ = 5.0

#: A ``tactile_full`` section larger than this (bytes of JSON) waits a second for the next.
TACTILE_FULL_MAX_BYTES = 16384

#: Events a late client is sent again on connecting, in this order (see ``_replay``).
_REPLAYED = ("run_start", "episode_start", "episode_end", "run_end")


def default_path(name: str = "live") -> str:
    """A per-user socket path: ``$XDG_RUNTIME_DIR/hirobot/<name>-<pid>.sock``, or
    ``<tmp>/hirobot-<uid>/<name>-<pid>.sock`` without ``XDG_RUNTIME_DIR``."""
    runtime = os.environ.get("XDG_RUNTIME_DIR")
    base = (os.path.join(runtime, "hirobot") if runtime
            else os.path.join(tempfile.gettempdir(), f"hirobot-{os.getuid()}"))
    return os.path.join(base, f"{name}-{os.getpid()}.sock")


def attach(robot: Any, path: str, **opts: Any) -> "LiveMonitor":
    """Serve ``path`` and watch ``robot``: ``LiveMonitor(path, **opts).bind(robot)``."""
    monitor = LiveMonitor(path, **opts)
    try:
        return monitor.bind(robot)
    except BaseException:
        monitor.close()
        raise


class _Client:
    """One connected client: its socket and its two queues."""

    def __init__(self, sock: socket.socket, number: int) -> None:
        self.sock = sock
        self.number = number
        #: (seq, line) of events: never dropped.
        self.events: Deque[Tuple[int, bytes]] = collections.deque()
        #: (seq, line) of state, frames, commands, heartbeats: the oldest go when full.
        self.samples: Deque[Tuple[int, bytes]] = collections.deque(maxlen=CLIENT_QUEUE)
        self.out = memoryview(b"")
        self.out_event = False
        self.last_sent = time.monotonic()
        self.dropped = 0
        self.writing = False

    @property
    def pending(self) -> bool:
        return bool(self.out) or bool(self.events) or bool(self.samples)

    def put_sample(self, seq: int, line: bytes) -> None:
        if len(self.samples) == self.samples.maxlen:
            self.dropped += 1
        self.samples.append((seq, line))

    def next_line(self) -> bool:
        """Move the oldest queued line (by seq, events and samples merged) to ``out``."""
        if self.events and (not self.samples or self.events[0][0] <= self.samples[0][0]):
            self.out, self.out_event = memoryview(self.events.popleft()[1]), True
        elif self.samples:
            self.out, self.out_event = memoryview(self.samples.popleft()[1]), False
        else:
            return False
        return True

    def backlog(self) -> int:
        return len(self.events) + (1 if self.out and self.out_event else 0)


class LiveMonitor:
    """Serve a robot's state, frames and events on an AF_UNIX socket at ``path``.

    The socket is made at once (mode 0600, the parent directory created with
    mode 0700 when missing); :meth:`bind` then attaches the monitor to a robot,
    and may attach it to another later (one socket for a run of many episodes,
    each with its own robot). Use it as a context manager or call :meth:`close`.

    Args:
        path: The socket path. A stale socket there (nobody listening) is
            replaced; a regular file, or a socket another process listens on,
            raises ``FileExistsError``.
        state_hz: At most this many ``state`` messages a second.
        frame_hz: At most this many rounds of ``frame`` messages a second (one
            message per camera with a new frame).
        max_side: Frames are shrunk so their longest side is at most this.
        quality: JPEG quality, 1 to 95.
        cameras: The cameras to send; ``None`` sends every one, ``()`` none.
        max_clients: More connections are closed at once.
        heartbeat_s: A client sent nothing for this long gets a ``heartbeat``;
            ``None`` sends none.
        max_event_backlog: A client this many events behind is disconnected.
        tactile_full: Also send every tactile sensor's whole array
            (``tactile_full`` in ``state``), at most :data:`TACTILE_FULL_HZ` times a
            second; off by default, when only the summary goes out.
    """

    def __init__(self, path: str, *, state_hz: float = 5.0, frame_hz: float = 5.0,
                 max_side: int = 320, quality: int = 70, cameras: Optional[Iterable[str]] = None,
                 max_clients: int = 4, heartbeat_s: Optional[float] = 1.0,
                 max_event_backlog: int = 10000, tactile_full: bool = False) -> None:
        for name, val in (("state_hz", state_hz), ("frame_hz", frame_hz)):
            if not (isinstance(val, (int, float)) and val > 0 and math.isfinite(val)):
                raise ValueError(f"{name} must be a positive number, got {val!r}")
        if heartbeat_s is not None and not (isinstance(heartbeat_s, (int, float)) and heartbeat_s > 0):
            raise ValueError(f"heartbeat_s must be a positive number or None, got {heartbeat_s!r}")
        if not (isinstance(max_side, int) and max_side > 0):
            raise ValueError(f"max_side must be a positive int, got {max_side!r}")
        if not (isinstance(quality, int) and 1 <= quality <= 95):
            raise ValueError(f"quality must be an int from 1 to 95, got {quality!r}")
        for name, val in (("max_clients", max_clients), ("max_event_backlog", max_event_backlog)):
            if not (isinstance(val, int) and val >= 1):
                raise ValueError(f"{name} must be an int >= 1, got {val!r}")
        if isinstance(cameras, str):
            raise TypeError("cameras must be a list of camera names, not a string")
        self.path = os.fspath(path)
        self.state_hz = float(state_hz)
        self.frame_hz = float(frame_hz)
        self.max_side = max_side
        self.quality = quality
        self.cameras: Optional[Tuple[str, ...]] = None if cameras is None else tuple(cameras)
        self.max_clients = max_clients
        self.heartbeat_s = None if heartbeat_s is None else float(heartbeat_s)
        self.max_event_backlog = max_event_backlog
        self.tactile_full = bool(tactile_full)
        self._sensors: List[Any] = []
        self._next_full = 0.0

        self._seq = itertools.count()
        self._lock = threading.Lock()
        self._robot: Any = None
        self._handle: Any = None
        self._robot_name: Optional[str] = None
        self._joint_names: List[str] = []
        self._reset_counts()
        #: (seq, kind, line) of events, from event() on any thread.
        self._events: Deque[Tuple[int, str, bytes]] = collections.deque()
        #: Samples from the listener callbacks; the oldest go when the thread falls behind.
        self._inbox: Deque[Tuple[Any, ...]] = collections.deque(maxlen=_INBOX)
        #: kind -> (seq, line) of the last replayed events (see _REPLAYED).
        self._replay: Dict[str, Tuple[int, bytes]] = {}
        self._clients: List[_Client] = []
        self._accepted = 0
        #: The seq of the last event handed to the clients (the monitor thread's).
        self._taken = -1
        self._closing = threading.Event()
        self._closed = False

        self._server, self._inode = _listen(self.path, max_clients)
        self._wake_r, self._wake_w = socket.socketpair()
        self._wake_r.setblocking(False)
        self._wake_w.setblocking(False)
        self._thread = threading.Thread(target=self._run, name="hirobot-live", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------- public

    @property
    def opts(self) -> Dict[str, Any]:
        """The options, as the ``hello`` message gives them."""
        return {"state_hz": self.state_hz, "frame_hz": self.frame_hz, "max_side": self.max_side,
                "quality": self.quality, "cameras": None if self.cameras is None else list(self.cameras),
                "max_clients": self.max_clients, "heartbeat_s": self.heartbeat_s,
                "max_event_backlog": self.max_event_backlog, "tactile_full": self.tactile_full}

    @property
    def robot(self) -> Any:
        """The robot the monitor listens to, or ``None``."""
        return self._robot

    @property
    def clients(self) -> int:
        """How many clients are connected now."""
        return len(self._clients)

    @property
    def closed(self) -> bool:
        return self._closed

    def bind(self, robot: Any) -> "LiveMonitor":
        """Listen to ``robot`` (the outermost one) instead of the robot bound before, if any.

        Resets the step and refusal counts. Works on a robot that is not
        connected yet, or no longer is: the callbacks then simply do not come.
        Returns the monitor.
        """
        if self._closed:
            raise RuntimeError("LiveMonitor.bind() after close()")
        self.unbind()
        try:
            emb = robot.embodiment
            name, joints = str(emb.name), [str(j.name) for j in emb.joints]
            sensors = list(getattr(emb, "force_sensors", None) or [])
        except Exception:  # noqa: BLE001 - a robot that cannot say yet: send arrays, no names
            name, joints, sensors = None, [], []
        handle = robot.add_listener(on_observation=self._on_observation,
                                    on_command=self._on_command)
        with self._lock:
            self._robot, self._handle = robot, handle
            self._robot_name, self._joint_names = name, joints
            self._sensors = sensors
            self._reset_counts()
        return self

    def unbind(self) -> None:
        """Stop listening to the bound robot; the socket stays open. Safe when unbound."""
        with self._lock:
            handle, self._handle, self._robot = self._handle, None, None
        if handle is not None:
            try:
                handle.remove()
            except Exception:  # noqa: BLE001 - a robot already torn down
                logger.debug("LiveMonitor: removing the listener failed", exc_info=True)

    def event(self, kind: str, /, **fields: Any) -> None:
        """Send ``{"type": "event", "kind": kind, "t": time.time(), **fields}`` to every client.

        Never blocks; safe from any thread. ``fields`` are converted to JSON here:
        numpy arrays and scalars become lists and numbers, NaN and infinities
        ``null``; anything else that is not JSON (a ``Path``, a dataclass) raises
        ``TypeError``. ``type``, ``kind`` and ``t`` are reserved (``ValueError``).
        ``kind="episode_start"`` resets the step and refusal counts. Ignored after
        :meth:`close`.
        """
        if not isinstance(kind, str) or not kind:
            raise TypeError(f"event kind must be a non-empty string, got {kind!r}")
        bad = [k for k in fields if k in RESERVED_FIELDS]
        if bad:
            raise ValueError(f"event field(s) {bad} are reserved ({list(RESERVED_FIELDS)})")
        body = {"type": "event", "kind": kind, "t": time.time()}
        body.update({k: _strict(v, k) for k, v in fields.items()})
        line = _dumps(body)
        if self._closed:
            logger.debug("LiveMonitor: event %r after close() ignored", kind)
            return
        with self._lock:
            seq = next(self._seq)
            if kind == "episode_start":
                self._reset_counts()
            if kind in _REPLAYED:
                if kind == "run_start":
                    self._replay.clear()
                elif kind == "episode_start":
                    self._replay.pop("episode_end", None)
                self._replay[kind] = (seq, line)
            self._events.append((seq, kind, line))
        self._poke()

    def close(self) -> None:
        """Stop listening, send the queued events (up to 1 s), disconnect the clients
        and remove the socket file. Safe to call twice."""
        if self._closed:
            return
        self._closed = True
        self.unbind()
        self._closing.set()
        self._poke()
        self._thread.join(timeout=_CLOSE_FLUSH_S + 2.0)
        if self._thread.is_alive():
            logger.warning("LiveMonitor: the monitor thread did not stop")
        for c in list(self._clients):
            _close_quietly(c.sock)
        self._clients = []
        _close_quietly(self._server)
        _close_quietly(self._wake_r)
        _close_quietly(self._wake_w)
        try:
            if os.stat(self.path).st_ino == self._inode:
                os.unlink(self.path)
        except FileNotFoundError:
            pass
        except OSError:
            logger.debug("LiveMonitor: removing %s failed", self.path, exc_info=True)

    def __enter__(self) -> "LiveMonitor":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        state = "closed" if self._closed else f"{self.clients} client(s)"
        return f"LiveMonitor({self.path!r}, {state})"

    # ------------------------------------------------- listeners (caller's thread)

    def _reset_counts(self) -> None:
        self._step = 0
        self._refused = 0
        self._next_state = 0.0
        self._next_frame = 0.0
        self._next_command = 0.0
        self._frame_seq: Dict[str, Any] = {}

    def _on_observation(self, obs: Any) -> None:
        now = time.monotonic()
        if now >= self._next_state:
            self._next_state = now + 1.0 / self.state_hz
            full = self.tactile_full and bool(obs.tactile) and now >= self._next_full
            if full:
                self._next_full = now + 1.0 / min(self.state_hz, TACTILE_FULL_HZ)
            self._inbox.append((next(self._seq), "state", time.time(), obs, self._step,
                                self._refused, self._robot_name, self._joint_names,
                                self._sensors, full))
        if now >= self._next_frame and obs.images and self.cameras != ():
            new = []
            for name, image in obs.images.items():
                if self.cameras is not None and name not in self.cameras:
                    continue
                stamp = obs.stamps.get(name) if obs.stamps else None
                key = stamp.seq if stamp is not None else image  # no stamp: the same object
                last = self._frame_seq.get(name)
                if last is not None and (last is key if stamp is None else last == key):
                    continue
                self._frame_seq[name] = key
                new.append((name, image, None if stamp is None else stamp.seq))
            if new:
                self._next_frame = now + 1.0 / self.frame_hz
                self._inbox.append((next(self._seq), "frame", time.time(), new))

    def _on_command(self, record: Any) -> None:
        if record.accepted:
            if record.call == "send_action":
                self._step += 1
        else:
            self._refused += 1
        now = time.monotonic()
        if not record.accepted or now >= self._next_command:
            if record.accepted:
                self._next_command = now + 1.0 / self.state_hz
            self._inbox.append((next(self._seq), "command", time.time(), record,
                                self._step, self._refused, self._joint_names))

    # ------------------------------------------------------- the monitor thread

    def _poke(self) -> None:
        try:
            self._wake_w.send(b"\0")
        except (BlockingIOError, OSError):  # already poked (buffer full), or closing
            pass

    def _run(self) -> None:
        sel = selectors.DefaultSelector()
        sel.register(self._server, selectors.EVENT_READ, "server")
        sel.register(self._wake_r, selectors.EVENT_READ, "wake")
        deadline: Optional[float] = None
        try:
            while True:
                if self._closing.is_set() and deadline is None:
                    deadline = time.monotonic() + _CLOSE_FLUSH_S
                for key, mask in sel.select(_TICK_S):
                    if key.data == "server":
                        self._accept(sel)
                    elif key.data == "wake":
                        _drain(self._wake_r)
                    else:
                        self._service(sel, key.data, mask)
                try:
                    self._take_inbox()
                except Exception:  # noqa: BLE001 - one bad sample never stops the monitor
                    logger.exception("LiveMonitor: building a message failed")
                self._heartbeats()
                for c in list(self._clients):
                    self._flush(sel, c)
                if deadline is not None and (time.monotonic() >= deadline or not any(
                        c.events or (c.out and c.out_event) for c in self._clients)):
                    return
        except Exception:  # noqa: BLE001
            logger.exception("LiveMonitor: the monitor thread failed; clients are disconnected")
        finally:
            for c in list(self._clients):
                self._drop(sel, c, None)
            sel.close()

    def _accept(self, sel: selectors.BaseSelector) -> None:
        while True:
            try:
                sock, _ = self._server.accept()
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                if not self._closing.is_set():
                    logger.debug("LiveMonitor: accept failed", exc_info=True)
                return
            if self._closing.is_set() or len(self._clients) >= self.max_clients:
                logger.info("LiveMonitor: refused a client (%d connected, max_clients=%d)",
                            len(self._clients), self.max_clients)
                _close_quietly(sock)
                continue
            sock.setblocking(False)
            self._accepted += 1
            c = _Client(sock, self._accepted)
            hello = {"type": "hello", "t": time.time(), "version": PROTOCOL_VERSION,
                     "hirobot": _version(), "robot": self._robot_name, "opts": self.opts,
                     "force_sensors": [f.model_dump(mode="json", exclude_defaults=True)
                                       for f in self._sensors]}
            with self._lock:
                # Only events already handed to the clients: a newer one reaches this
                # client the usual way, so none is sent twice.
                replay = sorted(((k, v) for k, v in self._replay.items() if v[0] <= self._taken),
                                key=lambda kv: kv[1][0])
                # Replayed lines go first: their seq is below every live one.
                c.events.append((-len(replay) - 1, _dumps(hello)))
                for i, (_, (_, line)) in enumerate(replay):
                    c.events.append((-len(replay) + i, line))
                self._clients.append(c)
            sel.register(sock, selectors.EVENT_READ, c)
            logger.debug("LiveMonitor: client %d connected", c.number)

    def _service(self, sel: selectors.BaseSelector, c: _Client, mask: int) -> None:
        if mask & selectors.EVENT_READ:
            try:
                data = c.sock.recv(4096)  # clients send nothing we read; EOF means gone
            except (BlockingIOError, InterruptedError):
                data = None
            except OSError as exc:
                self._drop(sel, c, f"read failed: {exc}")
                return
            if data == b"":
                self._drop(sel, c, "disconnected")
                return
        if mask & selectors.EVENT_WRITE:
            self._flush(sel, c)

    def _take_inbox(self) -> None:
        items: List[Tuple[Any, ...]] = []
        while self._events:
            seq, _kind, line = self._events.popleft()
            items.append((seq, "event", line))
        while self._inbox:
            items.append(self._inbox.popleft())
        items.sort(key=lambda it: it[0])
        for item in items:
            seq, what = item[0], item[1]
            if what == "event":
                self._taken = seq
            if not self._clients:
                continue
            if what == "event":
                for c in self._clients:
                    c.events.append((seq, item[2]))
                continue
            for line in self._render(item):
                for c in self._clients:
                    c.put_sample(seq, line)

    def _render(self, item: Tuple[Any, ...]) -> List[bytes]:
        what, t = item[1], item[2]
        if what == "state":
            _, _, _, obs, step, refused, robot, names, sensors, full = item
            msg = {"type": "state", "t": t, "robot": robot, "step": step, "refused": refused}
            msg.update(_state(obs, names, sensors))
            if full:
                arrays = _tactile_full(obs, sensors)
                if len(_dumps(arrays)) > TACTILE_FULL_MAX_BYTES:
                    # Too big for every state: send it less often, never cut.
                    self._next_full = time.monotonic() + 1.0
                msg["tactile_full"] = arrays
            return [_dumps(msg)]
        if what == "command":
            _, _, _, rec, step, refused, names = item
            msg = {"type": "command", "t": t, "robot_t": _num(rec.t), "call": rec.call,
                   "accepted": bool(rec.accepted), "reason": rec.reason, "lease": rec.lease,
                   "priority": None if rec.priority is None else rec.priority.name.lower(),
                   "step": step, "refused": refused,
                   "action": None if rec.action is None else _action(rec.action, names)}
            return [_dumps(msg)]
        lines = []
        for name, image, seq in item[3]:
            try:
                arr = np.asarray(image)
                jpeg, (w, h) = encode_image(arr, self.max_side, self.quality)
            except Exception as exc:  # noqa: BLE001 - one odd camera never stops the others
                logger.debug("LiveMonitor: camera %r frame not encoded: %s", name, exc)
                continue
            lines.append(_dumps({"type": "frame", "t": t, "camera": name, "seq": seq,
                                 "width": int(arr.shape[1]), "height": int(arr.shape[0]),
                                 "encoded_width": w, "encoded_height": h,
                                 "jpeg": base64.b64encode(jpeg).decode("ascii")}))
        return lines

    def _heartbeats(self) -> None:
        if self.heartbeat_s is None:
            return
        now = time.monotonic()
        line = None
        for c in self._clients:
            if not c.pending and now - c.last_sent >= self.heartbeat_s:
                line = line or _dumps({"type": "heartbeat", "t": time.time()})
                c.put_sample(next(self._seq), line)

    def _flush(self, sel: selectors.BaseSelector, c: _Client) -> None:
        if c not in self._clients:
            return
        try:
            while c.out or c.next_line():
                n = c.sock.send(c.out)
                c.out = c.out[n:]
                if not c.out:
                    c.last_sent = time.monotonic()
        except (BlockingIOError, InterruptedError):
            pass
        except OSError as exc:
            self._drop(sel, c, f"write failed: {exc}")
            return
        # After writing what the socket takes, so only a client that does not keep up goes.
        if c.backlog() > self.max_event_backlog:
            self._drop(sel, c, f"more than {self.max_event_backlog} events behind")
            return
        writing = bool(c.out)
        if writing != c.writing:
            c.writing = writing
            sel.modify(c.sock, selectors.EVENT_READ | (selectors.EVENT_WRITE if writing else 0), c)

    def _drop(self, sel: selectors.BaseSelector, c: _Client, why: Optional[str]) -> None:
        with self._lock:
            if c not in self._clients:
                return
            self._clients.remove(c)
        try:
            sel.unregister(c.sock)
        except (KeyError, ValueError):
            pass
        _close_quietly(c.sock)
        if why is not None:
            log = logger.info if why != "disconnected" else logger.debug
            log("LiveMonitor: client %d %s (%d samples dropped)", c.number, why, c.dropped)


# ------------------------------------------------------------------ helpers


def _listen(path: str, backlog: int) -> Tuple[socket.socket, int]:
    parent = os.path.dirname(os.path.abspath(path))
    if not os.path.isdir(parent):
        os.makedirs(parent, mode=0o700, exist_ok=True)
        os.chmod(parent, 0o700)  # makedirs' mode is masked by the umask
    try:
        st = os.lstat(path)
    except FileNotFoundError:
        st = None
    if st is not None:
        if not stat.S_ISSOCK(st.st_mode):
            raise FileExistsError(f"{path} exists and is not a socket; not replacing it")
        probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            probe.settimeout(0.5)
            probe.connect(path)
        except OSError:  # nobody listens: a socket left by a process that is gone
            os.unlink(path)
        else:
            raise FileExistsError(f"{path}: another process is listening on it")
        finally:
            probe.close()
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        server.bind(path)
        # Before listen(): nobody can connect to a socket that does not listen yet.
        os.chmod(path, 0o600)
        server.listen(backlog)
        server.setblocking(False)
        return server, os.stat(path).st_ino
    except BaseException:
        server.close()
        try:
            os.unlink(path)
        except OSError:
            pass
        raise


def _drain(sock: socket.socket) -> None:
    try:
        while sock.recv(4096):
            pass
    except (BlockingIOError, InterruptedError, OSError):
        pass


def _close_quietly(sock: socket.socket) -> None:
    try:
        sock.close()
    except OSError:
        pass


def _version() -> str:
    from hirobot import __version__

    return __version__


def _dumps(obj: Any) -> bytes:
    return json.dumps(obj, separators=(",", ":"), allow_nan=False).encode("utf-8") + b"\n"


def _num(x: Any) -> Optional[float]:
    f = float(x)
    return f if math.isfinite(f) else None


def _strict(value: Any, where: str) -> Any:
    """``value`` as JSON types; ``TypeError`` for anything that is not JSON-like."""
    if value is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, np.ndarray):
        return _strict(value.tolist(), where)
    if isinstance(value, np.generic):
        return _strict(value.item(), where)
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, enum.Enum):
        return _strict(value.value, where)
    if isinstance(value, Mapping):
        out = {}
        for k, v in value.items():
            if not isinstance(k, str):
                raise TypeError(f"event field {where!r}: key {k!r} is not a string")
            out[k] = _strict(v, f"{where}.{k}")
        return out
    if isinstance(value, (list, tuple)):
        return [_strict(v, f"{where}[{i}]") for i, v in enumerate(value)]
    raise TypeError(f"event field {where!r}: {type(value).__name__} is not JSON "
                    f"(convert it first, e.g. str() for a path)")


def _loose(value: Any) -> Any:
    """Numbers from the robot as JSON: arrays as lists, NaN as null."""
    if isinstance(value, np.ndarray):
        return _loose(value.tolist())
    if isinstance(value, (float, np.floating)):
        return _num(value)
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, np.bool_):
        return bool(value)
    if isinstance(value, Mapping):
        return {str(k): _loose(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_loose(v) for v in value]
    if isinstance(value, enum.Enum):
        return value.value
    if value is None or isinstance(value, (bool, int, str)):
        return value
    return str(value)


def _by_name(arr: Any, names: Sequence[str]) -> Any:
    vals = np.asarray(arr).ravel().tolist()
    return {n: _num(v) for n, v in zip(names, vals)} if names and len(vals) == len(names) \
        else _loose(vals)


def _state(obs: Any, joint_names: Sequence[str], sensors: Sequence[Any] = ()) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for key in ("joint_pos", "joint_vel", "joint_torque"):
        arr = getattr(obs, key, None)
        if arr is not None:
            out[key] = _by_name(arr, joint_names)
    for key in ("base_orientation", "base_angular_velocity", "base_linear_acceleration",
                "base_position", "base_linear_velocity", "base_frame", "instruction"):
        val = getattr(obs, key, None)
        if val is not None:
            out[key] = _loose(val)
    for key in ("ee_poses", "gripper", "wrench"):
        val = getattr(obs, key, None)
        if val:
            out[key] = _loose(val)
    tactile = getattr(obs, "tactile", None)
    if tactile:
        out["tactile"] = _tactile_summary(tactile, sensors)
    stamps = getattr(obs, "stamps", None)
    if stamps:
        out["stamps"] = {name: {"t": _num(st.t), "seq": int(st.seq)} for name, st in stamps.items()}
    return out


def _action(action: Any, joint_names: Sequence[str]) -> Dict[str, Any]:
    out: Dict[str, Any] = {"mode": _loose(getattr(action, "mode", None))}
    names = getattr(action, "joint_names", None)
    if names is not None:
        out["joint_names"] = list(names)
    for key in ("joint_target", "joint_velocity"):
        arr = getattr(action, key, None)
        if arr is not None:
            out[key] = _by_name(arr, list(names) if names is not None else joint_names)
    for key in ("ee_targets", "gripper", "base_velocity", "base_target"):
        val = getattr(action, key, None)
        if val is not None and (not isinstance(val, Mapping) or val):
            out[key] = _loose(val)
    parts = getattr(action, "parts", None)
    if parts:
        out["parts"] = {k: _action(v, ()) for k, v in parts.items()}
    return out


def _tactile_summary(tactile: Mapping[str, Any], sensors: Sequence[Any]) -> Dict[str, Any]:
    """Per sensor ``{sum, max}`` and, with a layout, ``regions: {pad: {sum, max}}``."""
    from hirobot.core.features import tactile_summary

    declared = {f.name: f for f in sensors}
    out: Dict[str, Any] = {}
    for name, reading in tactile.items():
        f = declared.get(name)
        if f is None:
            v = np.asarray(reading, dtype=float).ravel()
            v = v[np.isfinite(v)]
            out[name] = {"sum": _num(v.sum()) if v.size else None,
                         "max": _num(v.max()) if v.size else None}
            continue
        vals = tactile_summary(reading, f)
        entry: Dict[str, Any] = {"sum": _round(vals[0], f.units), "max": _round(vals[1], f.units)}
        if f.layout:
            entry["regions"] = {r.name: {"sum": _round(vals[2 + 2 * i], f.units),
                                         "max": _round(vals[3 + 2 * i], f.units)}
                                for i, r in enumerate(f.layout)}
        out[name] = entry
    return out


def _tactile_full(obs: Any, sensors: Sequence[Any]) -> Dict[str, Any]:
    """Every tactile reading as ``{shape, data}`` (row-major, NaN as null)."""
    units = {f.name: f.units for f in sensors}
    out: Dict[str, Any] = {}
    for name, reading in obs.tactile.items():
        arr = np.asarray(reading)
        out[name] = {"shape": list(arr.shape),
                     "data": [_round(v, units.get(name)) for v in arr.ravel().tolist()]}
    return out


def _round(value: Any, units: Optional[str]) -> Any:
    """A tactile value as JSON: an int for ``raw`` counts, 2 decimals for N / kPa."""
    v = _num(value)
    if v is None:
        return None
    return int(round(v)) if units == "raw" else round(v, 2)


__all__ = ["CLIENT_QUEUE", "LiveMonitor", "PROTOCOL_VERSION", "RESERVED_FIELDS",
           "TACTILE_FULL_HZ", "TACTILE_FULL_MAX_BYTES", "attach", "default_path"]
