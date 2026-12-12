"""``start_mcp`` (an MCP server in a background thread, closed per episode) and
``CallerThreadExecutor`` (robot calls on the caller's thread)."""

from __future__ import annotations

import socket
import threading
import time

import pytest

from hirobot import make_robot
from hirobot.mcp import CallerThreadExecutor, McpSettings, RobotTools, ToolError

CELL = {"assembly": {"name": "cell", "parts": {
    "body": {"from": "body/ur/ur5e", "overrides": {"driver": {"type": "toy"}}}}},
    "safety": {"max_joint_step": 0.2}}


def _robot():
    robot = make_robot(CELL)
    robot.connect()
    return robot


def _pos(v):
    return {"mode": "position", "joint_target": [v] * 6}


def _in_thread(fn):
    """Run ``fn`` in a thread; returns (thread, out) where out gets "r" or "e"."""
    out: dict = {}

    def run():
        try:
            out["r"] = fn()
        except BaseException as exc:  # noqa: BLE001
            out["e"] = exc
    t = threading.Thread(target=run)
    t.start()
    return t, out


def _spy_threads(robot, names=("get_observation", "send_action", "hold", "reset", "get_status")):
    seen: list = []
    for name in names:
        orig = getattr(robot, name)

        def spy(*a, _orig=orig, **k):
            seen.append(threading.get_ident())
            return _orig(*a, **k)
        setattr(robot, name, spy)
    return seen


# ------------------------------------------------------- CallerThreadExecutor


def test_calls_run_on_the_owner_thread_only_while_it_pumps():
    robot = _robot()
    seen = _spy_threads(robot)
    ex = CallerThreadExecutor()
    with RobotTools(robot, McpSettings(tools=("observe", "act", "episode")), executor=ex) as tools:
        t, out = _in_thread(lambda: tools.call("get_observation", {"images": False}))
        time.sleep(0.1)
        assert "r" not in out and not seen  # nobody pumps: nothing ran
        ex.run_until(lambda: not t.is_alive(), timeout=5)
        t.join(5)
        assert out["r"].ok
        calls = [("hold", {}), ("get_robot_status", {}), ("reset", {"images": False}),
                 ("send_actions", {"actions": [_pos(0.05)], "images": False})] * 2
        threads = [_in_thread(lambda n=n, a=a: tools.call(n, a)) for n, a in calls]
        ex.run_until(lambda: not any(th.is_alive() for th, _ in threads), timeout=10)
        assert all(o["r"].ok for _, o in threads)
    assert seen and set(seen) == {threading.get_ident()} == {tools.thread_ident}


def test_every_call_on_the_thread_that_created_the_robot():
    """As LIBERO with EGL needs: create, connect and every later call on one thread
    (a worker, not the main thread), the MCP calls coming from other threads."""
    record: dict = {}

    def sim_thread():
        robot = make_robot(CELL)
        record["create"] = threading.get_ident()
        robot.connect()
        record["connect"] = threading.get_ident()
        seen = record["calls"] = _spy_threads(robot)
        ex = CallerThreadExecutor()
        with RobotTools(robot, McpSettings(tools=("observe", "act")), executor=ex) as tools:
            clients = [_in_thread(lambda n=n: tools.call(n, {"images": False}
                                                         if n == "get_observation" else {}))
                       for n in ("get_observation", "hold", "get_robot_status") * 3]
            ex.run_until(lambda: not any(t.is_alive() for t, _ in clients), timeout=10)
            record["ok"] = all(o["r"].ok for _, o in clients)
            record["n"] = len(seen)

    t = threading.Thread(target=sim_thread)
    t.start()
    t.join(15)
    assert record["ok"] and record["n"] >= 9
    assert set(record["calls"]) == {record["create"]} == {record["connect"]}
    assert record["create"] != threading.main_thread().ident


def test_a_call_from_the_owner_thread_runs_inline():
    ex = CallerThreadExecutor()
    with RobotTools(_robot(), executor=ex) as tools:
        assert tools.call("get_robot_status").ok  # no pump needed, no deadlock


def test_a_call_nobody_picks_up_times_out_and_never_runs():
    robot = _robot()
    seen = _spy_threads(robot)
    ex = CallerThreadExecutor(start_timeout=0.2)
    with RobotTools(robot, executor=ex) as tools:
        t, out = _in_thread(lambda: tools.call("get_observation", {"images": False}))
        t.join(5)
        assert isinstance(out["e"], ToolError) and out["e"].code == "TIMEOUT"
        assert ex.run_pending() == 0  # dropped from the queue
    assert not seen


def test_close_fails_queued_calls():
    robot = _robot()
    seen = _spy_threads(robot)
    ex = CallerThreadExecutor(start_timeout=None)
    tools = RobotTools(robot, McpSettings(tools=("observe", "act")), executor=ex)
    t, out = _in_thread(lambda: tools.call("hold"))
    time.sleep(0.1)
    tools.close()
    t.join(5)
    assert isinstance(out["e"], ToolError) and out["e"].code == "BACKEND_UNAVAILABLE"
    assert ex.run_pending() == 0 and not seen
    with pytest.raises(ToolError) as err:
        tools.call("hold")
    assert err.value.code == "BACKEND_UNAVAILABLE"
    assert not ex.closed  # the executor is the caller's: it stays usable
    ex.close()
    with pytest.raises(ToolError) as err:
        ex.submit(lambda: None)
    assert err.value.code == "BACKEND_UNAVAILABLE"


def test_executor_close_fails_what_is_queued_and_ends_the_pump():
    ex = CallerThreadExecutor(start_timeout=None)
    tools = RobotTools(_robot(), executor=ex)
    t, out = _in_thread(lambda: tools.call("get_robot_status"))
    time.sleep(0.1)
    closer = threading.Timer(0.0, ex.close)
    ex.close()
    closer.cancel()
    t.join(5)
    assert out["e"].code == "BACKEND_UNAVAILABLE"
    assert ex.run_until(timeout=5) == 0  # returns at once: closed


def test_pump_must_run_on_the_owner_thread():
    ex = CallerThreadExecutor()
    t, out = _in_thread(lambda: ex.run_until(timeout=0.1))
    t.join(5)
    assert isinstance(out["e"], RuntimeError)
    with pytest.raises(TypeError):
        ex.run_until(stop=3)
    ev = threading.Event()
    ev.set()
    assert ex.run_until(ev) == 0


def test_stop_does_not_wait_behind_a_running_chunk():
    """The pump (this thread) is inside a send_actions; a stop from a client thread
    makes the chunk end at its next step, then the stop itself runs."""
    robot = _robot()
    ex = CallerThreadExecutor()
    tools = RobotTools(robot, McpSettings(tools=("observe", "act"), max_steps=50), executor=ex)
    stopper: list = []
    steps = [0]

    def sleep_in_chunk(dt):  # runs on the pump thread, between chunk steps
        steps[0] += 1
        if steps[0] == 3:
            stopper.append(_in_thread(lambda: tools.call("stop")))
            deadline = time.monotonic() + 5
            while tools._stops == 0 and time.monotonic() < deadline:
                time.sleep(0.005)  # stop bumps its counter at once, not via the queue
    tools._sleep = sleep_in_chunk
    tools._period = 0.01
    with tools:
        chunk, out = _in_thread(lambda: tools.call(
            "send_actions", {"actions": [_pos(0.001 * i) for i in range(20)], "images": False}))
        ex.run_until(lambda: not chunk.is_alive() and stopper and not stopper[0][0].is_alive(),
                     timeout=10)
    # Step 1 needs no wait; the stop comes in the wait before step 4.
    assert out["r"].data["stopped"] == "stop" and out["r"].data["sent"] == 3
    assert stopper[0][1]["r"].data == {"stopped": True}


# ------------------------------------------------------------------ start_mcp


def _client_calls(url, calls):
    import anyio
    from mcp import Client

    async def go():
        async with Client(url) as client:
            names = [t.name for t in (await client.list_tools()).tools]
            results = [await client.call_tool(n, a) for n, a in calls]
            return names, results
    return anyio.run(go)


def test_start_and_close_per_episode_with_a_real_client():
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    robot = _robot()
    seen = _spy_threads(robot)
    ports = []
    for _ in range(3):  # one server per episode
        ex = CallerThreadExecutor()
        with start_mcp(robot, executor=ex, tools=["observe", "act"]) as srv:
            assert srv.url == f"http://127.0.0.1:{srv.port}/mcp" and srv.port > 0
            ports.append(srv.port)
            t, out = _in_thread(lambda: _client_calls(srv.url, [
                ("get_observation", {"images": False}),
                ("send_actions", {"actions": [_pos(0.05)], "images": False})]))
            ex.run_until(lambda: not t.is_alive(), timeout=20)
            t.join(5)
            names, results = out["r"]
            assert "reset" not in names and "send_actions" in names  # no episode tools
            assert [r.structured_content["ok"] for r in results] == [True, True]
        assert srv.closed
        srv.close()  # twice is fine
        robot.claim("next").release()  # the MCP lease was released
        robot.get_observation()  # close never disconnects
    assert len(set(ports)) == 3
    assert seen and set(seen) == {threading.get_ident()}


def test_start_mcp_with_its_own_thread_and_reset_over_mcp():
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    robot = _robot()
    with start_mcp(robot, tools=["observe", "episode"]) as srv:  # default executor
        names, results = _client_calls(srv.url, [("reset", {"images": False})])
        assert "reset" in names and results[0].structured_content["ok"]


def test_close_answers_a_pending_call():
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    ex = CallerThreadExecutor(start_timeout=None)
    srv = start_mcp(_robot(), executor=ex, tools=["observe"])
    t, out = _in_thread(lambda: _client_calls(srv.url, [("get_robot_status", {})]))
    deadline = time.monotonic() + 10
    while not ex._queue and time.monotonic() < deadline:  # the call is queued, nobody pumps
        time.sleep(0.02)
    assert ex._queue
    srv.close()
    t.join(10)
    assert not t.is_alive()
    if "r" in out:  # the answer made it out before the server stopped
        env = out["r"][1][0].structured_content
        assert (env["ok"], env["code"]) == (False, "BACKEND_UNAVAILABLE")
    else:  # or the connection was closed under the client: still no hang
        assert "e" in out


def test_busy_port_fails_at_start():
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    robot = _robot()
    with socket.socket() as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen(1)
        with pytest.raises(OSError):
            start_mcp(robot, port=busy.getsockname()[1])
    robot.claim("next").release()  # nothing was left holding the robot


def test_start_mcp_without_mcp_says_how_to_install(monkeypatch):
    import builtins

    real_import = builtins.__import__

    def no_mcp(name, *a, **k):
        if name == "mcp" or name.startswith("mcp.") or name == "mcp_types":
            raise ImportError(name)
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_mcp)
    from hirobot.mcp import start_mcp

    with pytest.raises(ImportError, match=r"hirobot\[mcp\]"):
        start_mcp(make_robot(CELL))
