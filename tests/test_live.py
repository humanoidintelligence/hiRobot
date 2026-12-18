"""hirobot.record.live: the live monitor over a real AF_UNIX socket, on the toy robot."""

from __future__ import annotations

import base64
import json
import os
import socket
import stat
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("PIL")

from hirobot import Action, ControlMode, Embodiment, SafetyError, make_robot  # noqa: E402
from hirobot.record import live  # noqa: E402
from hirobot.record.live import LiveMonitor, attach  # noqa: E402
from tests.conftest import toy_config  # noqa: E402


def _emb(name="toy_arm"):
    return Embodiment(name=name, joints=[{"name": f"j{i}", "position_limit": (-1, 1)}
                                         for i in range(3)], control_hz=50)


def _robot(name="toy_arm", camera=True):
    cfg = toy_config(_emb(name), safety={"joint_limit": True})
    if camera:
        cfg["assembly"]["parts"]["cam"] = {"device": "camera", "width": 64, "height": 64,
                                           "driver": {"type": "array", "fps": 50,
                                                      "advance_on_read": True}}
    r = make_robot(cfg)
    r.connect()
    r.reset()
    return r


@pytest.fixture
def robot():
    r = _robot()
    yield r
    r.disconnect()


@pytest.fixture
def path(tmp_path):
    # AF_UNIX paths are limited to ~107 bytes; pytest's tmp_path can be longer.
    short = Path(f"/tmp/hrl-{os.getpid()}-{tmp_path.name[-20:]}")
    yield str(short / "live.sock")
    if short.exists():
        for p in short.iterdir():
            p.unlink()
        short.rmdir()


def _pos(v=0.1):
    return Action(mode=ControlMode.POSITION, joint_target=np.full(3, v))


class Client:
    """A test client: connects, reads JSON lines on a thread."""

    def __init__(self, path, read=True):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.connect(path)
        self.msgs = []
        self.eof = threading.Event()
        self._buf = b""
        if read:
            threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        f = self.sock.makefile("rb")
        try:
            for line in f:
                self.msgs.append(json.loads(line))
        except (OSError, ValueError):
            pass
        self.eof.set()

    def read_all(self):
        """Read (blocking) until EOF; for a client that did not read on a thread."""
        f = self.sock.makefile("rb")
        for line in f:
            self.msgs.append(json.loads(line))
        self.eof.set()

    def of(self, type_, kind=None):
        return [m for m in self.msgs if m["type"] == type_ and (kind is None or m.get("kind") == kind)]

    def wait(self, cond, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond(self):
                return True
            time.sleep(0.01)
        return False

    def close(self):
        self.sock.close()


def _drive(robot, n, sleep=0.0):
    for k in range(n):
        robot.get_observation()
        robot.send_action(_pos(0.001 * k))
        if sleep:
            time.sleep(sleep)


def test_hello_state_frame_and_command(robot, path):
    with attach(robot, path, state_hz=1000, frame_hz=1000, max_side=32) as mon:
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        hello = c.msgs[0]
        assert hello["type"] == "hello" and hello["version"] == live.PROTOCOL_VERSION
        assert hello["robot"] == "toy_arm" and hello["opts"]["max_side"] == 32
        assert hello["opts"]["heartbeat_s"] == 1.0
        assert c.wait(lambda c: mon.clients == 1)
        _drive(robot, 5, sleep=0.03)
        assert c.wait(lambda c: len(c.of("state")) >= 3 and c.of("frame") and c.of("command"))
        st = c.of("state")[-1]
        assert set(st["joint_pos"]) == {"j0", "j1", "j2"} and st["robot"] == "toy_arm"
        assert st["step"] >= 1 and st["refused"] == 0 and "body" in st["stamps"]
        fr = c.of("frame")[-1]
        assert fr["camera"] == "cam" and (fr["width"], fr["height"]) == (64, 64)
        assert (fr["encoded_width"], fr["encoded_height"]) == (32, 32)
        assert base64.b64decode(fr["jpeg"])[:2] == b"\xff\xd8"
        cmd = c.of("command")[0]
        assert cmd["call"] == "send_action" and cmd["accepted"] and cmd["action"]["mode"] == "position"
        assert set(cmd["action"]["joint_target"]) == {"j0", "j1", "j2"}
        c.close()


def test_steps_and_refusals_are_counted(robot, path):
    with attach(robot, path, state_hz=1000) as mon:
        c = Client(path)
        assert c.wait(lambda c: mon.clients == 1)
        _drive(robot, 4)
        with pytest.raises(SafetyError):
            robot.send_action(_pos(5.0))
        time.sleep(0.05)
        robot.get_observation()
        assert c.wait(lambda c: c.of("state") and c.of("state")[-1]["refused"] == 1)
        assert c.of("state")[-1]["step"] == 4
        refused = [m for m in c.of("command") if not m["accepted"]]
        assert len(refused) == 1 and "exceed" in refused[0]["reason"]
        mon.event("episode_start", task_id="t0")  # resets the counts
        time.sleep(0.05)
        robot.get_observation()
        assert c.wait(lambda c: c.of("state")[-1]["step"] == 0 and c.of("state")[-1]["refused"] == 0)


def test_several_clients_get_the_same_events(robot, path):
    with attach(robot, path) as mon:
        cs = [Client(path) for _ in range(3)]
        assert cs[0].wait(lambda _: mon.clients == 3)
        for i in range(20):
            mon.event("tick", i=i)
        for c in cs:
            assert c.wait(lambda c: len(c.of("event", "tick")) == 20)
            assert [m["i"] for m in c.of("event", "tick")] == list(range(20))


def test_max_clients(robot, path):
    with attach(robot, path, max_clients=1) as mon:
        a = Client(path)
        assert a.wait(lambda _: mon.clients == 1)
        b = Client(path)
        assert b.eof.wait(3) and b.msgs == []
        assert mon.clients == 1


def test_slow_client_loses_frames_never_events(path):
    # Big frames, so the socket buffer fills quickly while the client does not read.
    frames = [np.random.default_rng(i).integers(0, 255, (480, 640, 3), dtype=np.uint8)
              for i in range(4)]
    r = _robot(camera=False)
    from hirobot.drivers.camera.generic.array.driver import ArrayCamera

    try:
        cam = ArrayCamera("cam", frames=frames, fps=50, advance_on_read=True)
        cam.start()

        class Obs:
            pass

        with LiveMonitor(path, state_hz=1000, frame_hz=1000, max_side=640, quality=95) as mon:
            mon.bind(r)
            slow = Client(path, read=False)
            assert _until(lambda: mon.clients == 1)
            obs = r.get_observation()
            for k in range(300):
                img, stamp = cam.latest()
                mon._on_observation(obs.model_copy(update={"images": {"cam": img},
                                                           "stamps": {**obs.stamps, "cam": stamp}}))
                if k % 3 == 0:
                    mon.event("tick", i=k // 3)
                time.sleep(0.002)
            time.sleep(0.3)
            client = mon._clients[0]
            assert client.dropped > 0  # samples were dropped for the slow reader
            mon.event("last")
            reader = threading.Thread(target=slow.read_all, daemon=True)
            reader.start()
            assert _until(lambda: slow.of("event", "last"), 10)
        ticks = [m["i"] for m in slow.of("event", "tick")]
        assert ticks == list(range(100))  # every event, in order
        assert len(slow.of("frame")) < 300
    finally:
        r.disconnect()


def _until(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_client_too_far_behind_on_events_is_disconnected(robot, path):
    with attach(robot, path, max_event_backlog=50) as mon:
        slow = Client(path, read=False)
        slow.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
        fast = Client(path)
        assert _until(lambda: mon.clients == 2)
        blob = "x" * 4000
        for i in range(400):
            mon.event("big", i=i, blob=blob)
            if i % 10 == 9:
                time.sleep(0.01)  # paced, so a client that reads keeps up
        assert _until(lambda: mon.clients == 1, 10)
        assert fast.wait(lambda c: len(c.of("event", "big")) == 400, 10)
        slow.read_all()  # what it got, then EOF: closed by the monitor
        got = [m["i"] for m in slow.of("event", "big")]
        assert got == list(range(len(got))) and len(got) < 400


def test_late_client_gets_the_last_run_and_episode_start(robot, path):
    with attach(robot, path) as mon:
        mon.event("run_start", run_id="r1", policy="p")
        mon.event("episode_start", task_id="t0", trial=0)
        mon.event("episode_end", record={"task_id": "t0", "success": True})
        mon.event("episode_start", task_id="t1", trial=0)
        mon.event("other")
        time.sleep(0.1)
        c = Client(path)
        assert c.wait(lambda c: len(c.msgs) >= 3)
        time.sleep(0.1)
        kinds = [m.get("kind") or m["type"] for m in c.msgs if m["type"] in ("hello", "event")]
        assert kinds == ["hello", "run_start", "episode_start"]
        assert c.of("event", "episode_start")[0]["task_id"] == "t1"
        # After episode_end, a late client sees the start and the end of that episode.
        mon.event("episode_end", record={"task_id": "t1"})
        time.sleep(0.1)
        d = Client(path)
        assert d.wait(lambda c: len(c.of("event")) >= 3)
        time.sleep(0.1)
        assert [m["kind"] for m in d.of("event")] == ["run_start", "episode_start", "episode_end"]
        # A new run_start forgets the old run.
        mon.event("run_start", run_id="r2")
        time.sleep(0.1)
        e = Client(path)
        assert e.wait(lambda c: c.of("event"))
        time.sleep(0.1)
        assert [m["kind"] for m in e.of("event")] == ["run_start"]
        # The connected client got each event once.
        assert [m["kind"] for m in c.of("event")].count("episode_end") == 1


def test_rebind_to_another_robot(robot, path):
    other = _robot("toy_two", camera=False)
    try:
        with LiveMonitor(path, state_hz=1000) as mon:
            mon.bind(robot)
            c = Client(path)
            assert _until(lambda: mon.clients == 1)
            _drive(robot, 3)
            assert c.wait(lambda c: c.of("state") and c.of("state")[-1]["robot"] == "toy_arm")
            mon.bind(other)  # no unbind needed
            assert mon.robot is other
            n = len(c.msgs)
            _drive(robot, 3)  # the first robot is not watched any more
            time.sleep(0.1)
            assert not [m for m in c.msgs[n:] if m["type"] in ("state", "command")]
            _drive(other, 2)
            assert c.wait(lambda c: c.of("state")[-1]["robot"] == "toy_two")
            assert c.of("state")[-1]["step"] <= 2
            mon.unbind()
            assert mon.robot is None and mon.clients == 1
            assert not robot._arbiter._observation_listeners
            assert not other._arbiter._observation_listeners
    finally:
        other.disconnect()


def test_bind_a_disconnected_robot(path):
    r = _robot()
    r.disconnect()
    with attach(r, path) as mon:  # nothing comes, nothing fails
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        assert mon.robot is r
    r2 = _robot()
    with attach(r2, path) as mon:
        r2.disconnect()  # disconnected while bound
        mon.event("still")
        c = Client(path)
        assert c.wait(lambda c: c.of("event", "still") or c.of("hello"))


def test_close_twice_removes_the_socket(robot, path):
    mon = attach(robot, path)
    c = Client(path)
    assert c.wait(lambda c: c.of("hello"))
    mon.event("bye")
    mon.close()
    assert not os.path.exists(path)
    mon.close()
    assert mon.closed and c.eof.wait(3)
    assert c.of("event", "bye")  # queued events go out before the clients are closed
    assert not robot._arbiter._observation_listeners
    mon.event("ignored")  # after close: ignored, no error
    with pytest.raises(RuntimeError):
        mon.bind(robot)


def test_permissions(robot, path):
    with attach(robot, path):
        assert stat.S_IMODE(os.stat(path).st_mode) == 0o600
        assert stat.S_IMODE(os.stat(os.path.dirname(path)).st_mode) == 0o700
        assert stat.S_ISSOCK(os.stat(path).st_mode)


def test_stale_socket_is_replaced(robot, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    old = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    old.bind(path)
    old.close()  # the file stays, nobody listens
    assert stat.S_ISSOCK(os.lstat(path).st_mode)
    with attach(robot, path):
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))


def test_path_in_use_or_a_file(robot, path):
    with attach(robot, path):
        with pytest.raises(FileExistsError, match="listening"):
            LiveMonitor(path)
        assert os.path.exists(path)  # the first one's socket is untouched
    Path(path).write_text("not a socket")
    with pytest.raises(FileExistsError, match="not a socket"):
        LiveMonitor(path)
    assert Path(path).read_text() == "not a socket"
    os.unlink(path)


def test_close_does_not_remove_a_replacement(robot, path):
    mon = attach(robot, path)
    os.unlink(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.bind(path)  # someone else's socket now
    try:
        mon.close()
        assert os.path.exists(path)
    finally:
        s.close()
        os.unlink(path)


def test_event_fields(robot, path):
    from dataclasses import dataclass

    @dataclass
    class Rec:
        x: int

    with attach(robot, path) as mon:
        with pytest.raises(TypeError, match="PosixPath"):
            mon.event("episode_end", record={"video": Path("/x")})
        with pytest.raises(TypeError, match="Rec"):
            mon.event("episode_end", record=Rec(1))
        with pytest.raises(TypeError, match="key 1"):
            mon.event("x", m={1: 2})
        for key in ("type", "kind", "t"):
            with pytest.raises(ValueError, match="reserved"):
                mon.event("x", **{key: 1})
        with pytest.raises(TypeError):
            mon.event("")
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        mon.event("ok", a=np.arange(3), f=np.float32(0.5), n=float("nan"), b=np.bool_(True),
                  nested={"v": (1, 2)})
        assert c.wait(lambda c: c.of("event", "ok"))
        ev = c.of("event", "ok")[0]
        assert ev["a"] == [0, 1, 2] and ev["f"] == 0.5 and ev["n"] is None and ev["b"] is True
        assert ev["nested"] == {"v": [1, 2]} and isinstance(ev["t"], float)


def test_heartbeat_when_the_robot_is_idle(robot, path):
    with attach(robot, path, heartbeat_s=0.25) as mon:
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        time.sleep(1.4)  # no get_observation: no state, only heartbeats
        beats = c.of("heartbeat")
        assert 4 <= len(beats) <= 7
        gaps = np.diff([b["t"] for b in beats])
        assert np.all(gaps > 0.15) and np.all(gaps < 0.5)
        assert not c.of("state")
        assert mon.clients == 1


def test_heartbeat_default_is_one_second(robot, path):
    with attach(robot, path) as mon:
        assert mon.heartbeat_s == 1.0
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        time.sleep(2.5)
        beats = c.of("heartbeat")
        assert 2 <= len(beats) <= 3
        assert all(0.8 < g < 1.3 for g in np.diff([b["t"] for b in beats]))


def test_no_heartbeat_while_messages_flow_or_when_off(robot, path):
    with attach(robot, path, heartbeat_s=0.2, state_hz=50) as mon:
        c = Client(path)
        assert c.wait(lambda _: mon.clients == 1)
        _drive(robot, 40, sleep=0.02)  # state every 20 ms
        assert not c.of("heartbeat")
    with attach(robot, path, heartbeat_s=None):
        c = Client(path)
        assert c.wait(lambda c: c.of("hello"))
        time.sleep(0.5)
        assert not c.of("heartbeat")


def test_options_are_checked(path):
    for bad in ({"state_hz": 0}, {"frame_hz": -1}, {"max_side": 0}, {"quality": 100},
                {"max_clients": 0}, {"heartbeat_s": 0}, {"max_event_backlog": 0}):
        with pytest.raises(ValueError):
            LiveMonitor(path, **bad)
    with pytest.raises(TypeError):
        LiveMonitor(path, cameras="cam")
    assert not os.path.exists(path)


def test_cameras_option(robot, path):
    with attach(robot, path, frame_hz=1000, cameras=()) as mon:
        c = Client(path)
        assert c.wait(lambda _: mon.clients == 1)
        _drive(robot, 5, sleep=0.02)
        time.sleep(0.1)
        assert not c.of("frame")


def test_listener_cost(robot, path):
    """The callbacks on the caller's thread stay cheap (the p99 is printed for the report)."""
    with attach(robot, path) as mon:
        c = Client(path)
        assert c.wait(lambda _: mon.clients == 1)
        obs = robot.get_observation()
        from hirobot.control.arbiter import CommandRecord

        record = CommandRecord(t=0.0, call="send_action", action=_pos(), lease=None,
                               priority=None, accepted=True)
        times = []
        for _ in range(1000):
            t0 = time.perf_counter()
            mon._on_observation(obs)
            mon._on_command(record)
            times.append(time.perf_counter() - t0)
            time.sleep(0.0002)
        p50, p99 = np.percentile(times, [50, 99]) * 1e6
        print(f"\nlive listener cost: p50 {p50:.1f} us, p99 {p99:.1f} us", file=sys.stderr)
        assert p99 < 1000


def test_import_without_pillow(monkeypatch):
    import builtins
    import importlib

    real = builtins.__import__

    def fake(name, *a, **kw):
        if name == "PIL" or name.startswith("PIL."):
            raise ImportError("no PIL")
        return real(name, *a, **kw)

    monkeypatch.setattr(builtins, "__import__", fake)
    monkeypatch.delitem(sys.modules, "hirobot.record.live")
    with pytest.raises(ImportError, match=r"pip install 'hirobot\[live\]'"):
        importlib.import_module("hirobot.record.live")
    monkeypatch.undo()
    importlib.import_module("hirobot.record.live")


def test_default_path(monkeypatch, tmp_path):
    monkeypatch.setenv("XDG_RUNTIME_DIR", str(tmp_path))
    assert live.default_path("x") == str(tmp_path / "hirobot" / f"x-{os.getpid()}.sock")
    monkeypatch.delenv("XDG_RUNTIME_DIR")
    assert f"hirobot-{os.getuid()}" in live.default_path()


# ------------------------------------------------------------ force sensors


def _tactile_sensor(**kw):
    from hirobot import ForceSensor

    return ForceSensor(name="hand", kind="tactile", shape=[2, 4], units=kw.pop("units", "raw"),
                       layout=[{"name": "tip", "index": [0, 0, 4], "grid": [2, 2]},
                               {"name": "palm", "index": [1, 0, 4], "grid": [1, 4]}], **kw)


def test_state_sends_wrench_and_a_tactile_summary():
    from hirobot import Observation

    f = _tactile_sensor()
    obs = Observation(wrench={"wrist": np.array([1.0, np.nan, -19.6, 0, 0, 0])},
                      tactile={"hand": np.array([[1, 2, np.nan, 3], [10, 0, 0, 5]],
                                                dtype=np.float32)})
    out = live._state(obs, [], [f])
    assert out["wrench"] == {"wrist": [1.0, None, -19.6, 0.0, 0.0, 0.0]}
    assert out["tactile"] == {"hand": {"sum": 21, "max": 10, "regions": {
        "tip": {"sum": 6, "max": 3}, "palm": {"sum": 15, "max": 10}}}}
    full = live._tactile_full(obs, [f])
    assert full == {"hand": {"shape": [2, 4], "data": [1, 2, None, 3, 10, 0, 0, 5]}}
    kpa = live._tactile_full(Observation(tactile={"hand": np.full((2, 4), 1.23456)}),
                             [_tactile_sensor(units="kPa")])
    assert kpa["hand"]["data"][0] == 1.23


def test_live_hello_declares_force_sensors_and_state_carries_them(tmp_path, path):
    pytest.importorskip("mujoco")
    from tests.test_sim_force_sensors import _robot as sim_robot
    from tests.test_sim_force_sensors import _write

    r = sim_robot(_write(tmp_path))
    r.connect()
    try:
        with attach(r, path, state_hz=1000, tactile_full=True) as mon:
            c = Client(path)
            assert c.wait(lambda c: c.of("hello") and mon.clients == 1)
            hello = c.msgs[0]
            assert [f["name"] for f in hello["force_sensors"]] == ["wrist", "pad"]
            assert hello["force_sensors"][0]["force_range"] == [-50.0, 50.0]
            assert hello["opts"]["tactile_full"] is True
            act = Action(mode=ControlMode.POSITION, joint_target=np.zeros(1))
            for _ in range(40):  # 0.4 s: past the 5 Hz limit of the full arrays
                r.get_observation()
                r.send_action(act)
                time.sleep(0.01)
            assert c.wait(lambda c: any("tactile_full" in m for m in c.of("state")))
            st = c.of("state")[-1]
            assert len(st["wrench"]["wrist"]) == 6 and st["wrench"]["wrist"][2] < -15
            assert set(st["tactile"]["pad"]) == {"sum", "max"}
            assert "wrist" in st["stamps"] and set(st["stamps"]["wrist"]) == {"t", "seq"}
            full = next(m for m in c.of("state") if "tactile_full" in m)["tactile_full"]
            assert full["pad"]["shape"] == [2]
            c.close()
    finally:
        r.disconnect()
