"""``serve_while``: an MCP server for as long as ``work(url)`` runs, robot calls on the caller's thread."""

from __future__ import annotations

import socket
import threading
import time

import pytest

from hirobot import make_robot

pytest.importorskip("mcp")

from hirobot.mcp import serve_while  # noqa: E402

CELL = {"assembly": {"name": "cell", "parts": {
    "body": {"from": "body/ur/ur5e", "overrides": {"driver": {"type": "toy"}}}}},
    "safety": {"max_joint_step": 0.2}}


def _robot():
    robot = make_robot(CELL)
    robot.connect()
    return robot


def _pos(v):
    return {"mode": "position", "joint_target": [v] * 6}


def _spy_threads(robot, names=("get_observation", "send_action", "hold", "get_status")):
    seen: list = []
    for name in names:
        orig = getattr(robot, name)

        def spy(*a, _orig=orig, **k):
            seen.append(threading.get_ident())
            return _orig(*a, **k)
        setattr(robot, name, spy)
    return seen


def _client_calls(url, calls):
    import anyio
    from mcp import Client

    async def go():
        async with Client(url) as client:
            names = [t.name for t in (await client.list_tools()).tools]
            results = [await client.call_tool(n, a) for n, a in calls]
            return names, results
    return anyio.run(go)


def _port_of(url):
    return int(url.rsplit(":", 1)[1].split("/", 1)[0])


def _port_closed(port):
    with socket.socket() as s:
        s.settimeout(1.0)
        return s.connect_ex(("127.0.0.1", port)) != 0


def test_returns_what_work_returns_and_robot_calls_run_here():
    robot = _robot()
    seen = _spy_threads(robot)
    urls: list = []
    work_threads: list = []

    def work(url):
        urls.append(url)
        work_threads.append(threading.get_ident())
        names, results = _client_calls(url, [
            ("get_observation", {"images": False}),
            ("send_actions", {"actions": [_pos(0.05)], "images": False}),
            ("get_robot_status", {})])
        return names, [r.structured_content["ok"] for r in results]

    names, oks = serve_while(robot, work, tools=["observe", "act"], timeout=30)
    assert oks == [True, True, True]
    assert "reset" not in names and "send_actions" in names  # tools passed through to start_mcp
    me = threading.get_ident()
    assert seen and set(seen) == {me}  # every robot call ran on the caller's thread
    assert work_threads and work_threads[0] != me  # work ran on a thread of its own
    assert _port_closed(_port_of(urls[0]))  # the server is gone
    robot.claim("next").release()  # the MCP lease was released
    robot.get_observation()  # still connected


def test_on_a_worker_thread_that_created_the_robot():
    """The EGL case: the simulator lives on a non-main thread; serve_while runs there."""
    record: dict = {}

    def sim_thread():
        robot = make_robot(CELL)
        record["create"] = threading.get_ident()
        robot.connect()
        seen = record["calls"] = _spy_threads(robot)
        record["ok"] = serve_while(robot, lambda url: [
            r.structured_content["ok"] for r in _client_calls(
                url, [("get_observation", {"images": False}), ("hold", {})])[1]],
            tools=["observe", "act"], timeout=30)
        record["n"] = len(seen)

    t = threading.Thread(target=sim_thread)
    t.start()
    t.join(40)
    assert record["ok"] == [True, True] and record["n"] >= 2
    assert set(record["calls"]) == {record["create"]} != {threading.main_thread().ident}


def test_the_server_accepts_connections_before_work_starts():
    def work(url):
        with socket.create_connection(("127.0.0.1", _port_of(url)), timeout=1.0):
            return True

    assert serve_while(_robot(), work, tools=["observe"], timeout=10)


def test_work_raising_is_reraised_here_after_cleanup():
    class Boom(Exception):
        pass

    robot = _robot()
    urls: list = []

    def work(url):
        urls.append(url)
        _client_calls(url, [("get_robot_status", {})])
        raise Boom("agent failed")

    with pytest.raises(Boom, match="agent failed"):
        serve_while(robot, work, tools=["observe"], timeout=30)
    assert _port_closed(_port_of(urls[0]))
    robot.claim("next").release()


def test_timeout_closes_the_server_and_work_sees_the_connection_drop():
    """work holds a session open and waits; at the timeout the server closes under it,
    its client fails, it ends within join_timeout, and TimeoutError is chained to that."""
    robot = _robot()
    urls: list = []
    ended = threading.Event()

    def work(url):
        import anyio
        from mcp import Client

        urls.append(url)

        async def go():
            async with Client(url) as client:
                while True:  # keep calling until the server goes away
                    await client.call_tool("get_robot_status", {})
                    await anyio.sleep(0.05)
        try:
            anyio.run(go)
        finally:
            ended.set()

    t0 = time.monotonic()
    with pytest.raises(TimeoutError) as err:
        serve_while(robot, work, tools=["observe"], timeout=1.0, join_timeout=10.0)
    assert time.monotonic() - t0 < 15
    assert ended.is_set()  # work ended: it got the dropped connection
    assert "still running" not in str(err.value)
    assert err.value.__cause__ is not None  # work's own error, chained
    assert _port_closed(_port_of(urls[0]))
    robot.claim("next").release()


def test_timeout_with_work_that_ignores_the_drop_leaves_it_on_a_daemon_thread():
    release = threading.Event()
    threads: list = []

    def work(url):
        threads.append(threading.current_thread())
        release.wait(30)  # never touches the server: closing it does not reach this
        return "late"

    with pytest.raises(TimeoutError, match="still running on its daemon thread"):
        serve_while(_robot(), work, tools=["observe"], timeout=0.2, join_timeout=0.2)
    assert threads[0].daemon and threads[0].is_alive()
    release.set()
    threads[0].join(5)


def test_queued_call_fails_backend_unavailable_at_exit(monkeypatch):
    """The pump is inside call A when work returns; call B, queued behind it, is
    failed with BACKEND_UNAVAILABLE at exit and never runs."""
    from hirobot.mcp import tools as tools_mod

    robot = _robot()
    entered, gate, queued = threading.Event(), threading.Event(), threading.Event()
    ran: list = []
    real_status, real_obs = robot.get_status, robot.get_observation

    def slow_status(*a, **k):  # call A: holds the pump until gate
        entered.set()
        gate.wait(10)
        return real_status(*a, **k)

    def obs(*a, **k):  # call B: must never run
        ran.append("B")
        return real_obs(*a, **k)
    robot.get_status, robot.get_observation = slow_status, obs
    real_submit = tools_mod.CallerThreadExecutor.submit
    submits = [0]

    def submit(self, fn, *args):
        fut = real_submit(self, fn, *args)
        submits[0] += 1
        if submits[0] == 2:
            queued.set()
        return fut
    monkeypatch.setattr(tools_mod.CallerThreadExecutor, "submit", submit)
    out: dict = {}

    def client(key, calls, url):
        try:
            out[key] = _client_calls(url, calls)[1][0].structured_content
        except BaseException as exc:  # noqa: BLE001
            out[key] = exc

    clients: list = []

    def work(url):
        clients.append(threading.Thread(target=client, args=("A", [("get_robot_status", {})], url)))
        clients[-1].start()
        assert entered.wait(10)
        clients.append(threading.Thread(
            target=client, args=("B", [("get_observation", {"images": False})], url)))
        clients[-1].start()
        assert queued.wait(10)
        threading.Timer(0.3, gate.set).start()  # A ends after work has returned
        return "done"

    assert serve_while(robot, work, tools=["observe"], timeout=20) == "done"
    for t in clients:
        t.join(10)
        assert not t.is_alive()
    assert not ran  # B never ran
    if isinstance(out["B"], dict):  # its answer made it out before the server stopped
        assert (out["B"]["ok"], out["B"]["code"]) == (False, "BACKEND_UNAVAILABLE")
    else:  # or the connection closed under it: still no hang
        assert isinstance(out["B"], BaseException)


def test_rejects_executor_and_fails_before_work_on_a_busy_port():
    from hirobot.mcp import CallerThreadExecutor

    with pytest.raises(TypeError, match="executor"):
        serve_while(_robot(), lambda url: None, executor=CallerThreadExecutor())
    called: list = []
    with socket.socket() as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen(1)
        with pytest.raises(OSError):
            serve_while(_robot(), called.append, port=busy.getsockname()[1])
    assert not called


def test_keyboard_interrupt_on_the_caller_thread_still_cleans_up(monkeypatch):
    from hirobot.mcp import tools as tools_mod

    robot = _robot()
    urls: list = []
    stop = threading.Event()

    def interrupt(self, *a, **k):
        raise KeyboardInterrupt
    monkeypatch.setattr(tools_mod.CallerThreadExecutor, "run_until", interrupt)
    with pytest.raises(KeyboardInterrupt):
        serve_while(robot, lambda url: (urls.append(url), stop.wait(5)), tools=["observe"])
    stop.set()
    deadline = time.monotonic() + 5
    while not urls and time.monotonic() < deadline:
        time.sleep(0.01)
    assert urls and _port_closed(_port_of(urls[0]))
    robot.claim("next").release()
