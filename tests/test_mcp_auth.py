"""MCP over HTTP with a bearer token, and ``EPISODE_OVER`` for a command after the episode ended."""

from __future__ import annotations

import logging

import pytest

from hirobot import Layer, make_robot
from hirobot.mcp import McpSettings, RobotTools, ToolError
from hirobot.mcp.tools import ERROR_CODES, error_code, error_data

CELL = {"assembly": {"name": "cell", "parts": {
    "body": {"from": "body/ur/ur5e", "overrides": {"driver": {"type": "toy"}}}}},
    "safety": {"max_joint_step": 0.2}}
TOKEN = "s3cret-token-for-the-test-0123456789"


def _robot():
    robot = make_robot(CELL)
    robot.connect()
    return robot


def _pos(v):
    return {"mode": "position", "joint_target": [v] * 6}


# ------------------------------------------------------------------ the token


def _client_calls(url, calls, headers=None):
    import anyio
    import httpx2
    from mcp import Client
    from mcp.client.streamable_http import streamable_http_client

    async def go():
        async with httpx2.AsyncClient(headers=headers or {}, timeout=30.0) as http:
            async with Client(streamable_http_client(url, http_client=http)) as client:
                return [await client.call_tool(n, a) for n, a in calls]
    return anyio.run(go)


def _post(url, headers):
    import httpx2

    body = {"jsonrpc": "2.0", "id": 1, "method": "initialize",
            "params": {"protocolVersion": "2025-06-18", "capabilities": {},
                       "clientInfo": {"name": "t", "version": "0"}}}
    return httpx2.post(url, json=body, timeout=10.0, headers={
        "accept": "application/json, text/event-stream", **headers})


def test_token_required_on_every_request(caplog):
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    caplog.set_level(logging.DEBUG)
    robot = _robot()
    with start_mcp(robot, tools=["observe"], token=TOKEN) as srv:
        for headers in ({}, {"authorization": "Bearer wrong"}, {"authorization": TOKEN},
                        {"authorization": "Basic " + TOKEN},
                        {"authorization": "Bearer " + TOKEN + "x"}):
            r = _post(srv.url, headers)
            assert r.status_code == 401, headers
            assert r.headers["www-authenticate"] == "Bearer"
        assert _post(srv.url, {"authorization": "Bearer " + TOKEN}).status_code == 200
        res = _client_calls(srv.url, [("get_observation", {"images": False})],
                            {"authorization": "Bearer " + TOKEN})
        assert res[0].structured_content["ok"]
        with pytest.raises(Exception):  # the SDK client without the header: 401
            _client_calls(srv.url, [("get_observation", {"images": False})])
        assert TOKEN not in srv.url and TOKEN not in repr(srv)
    assert TOKEN not in caplog.text


def test_no_token_is_unchanged():
    pytest.importorskip("mcp")
    from hirobot.mcp import start_mcp

    robot = _robot()
    with start_mcp(robot, tools=["observe"]) as srv:
        assert _post(srv.url, {}).status_code == 200
        assert _client_calls(srv.url, [("get_observation", {"images": False})])[0] \
            .structured_content["ok"]


@pytest.mark.parametrize("bad", ["", 123, b"bytes"])
def test_bad_token_refused_without_echoing_it(bad):
    pytest.importorskip("mcp")
    from hirobot.mcp import serve_mcp, start_mcp

    robot = _robot()
    with pytest.raises(ValueError) as err:
        start_mcp(robot, token=bad)
    assert repr(bad) not in str(err.value) or bad == ""
    with pytest.raises(ValueError):
        serve_mcp(robot, transport="http", token=bad)
    robot.claim("next").release()  # nothing held the lease


def test_stdio_refuses_a_token():
    pytest.importorskip("mcp")
    from hirobot.mcp import serve_mcp

    with pytest.raises(ValueError, match="http transport only"):
        serve_mcp(_robot(), transport="stdio", token=TOKEN)


def test_serve_while_passes_the_token():
    pytest.importorskip("mcp")
    from hirobot.mcp import serve_while

    robot = _robot()

    def work(url):
        denied = _post(url, {}).status_code
        res = _client_calls(url, [("send_actions", {"actions": [_pos(0.05)], "images": False})],
                            {"authorization": "Bearer " + TOKEN})
        return denied, res[0].structured_content

    denied, out = serve_while(robot, work, tools=["observe", "act"], token=TOKEN, timeout=60)
    assert denied == 401
    assert out["ok"] and out["data"]["sent"] == 1


def test_cli_reads_the_token_from_the_environment(monkeypatch):
    pytest.importorskip("mcp")
    import hirobot.mcp.server as server
    from hirobot.cli import main

    seen = {}
    monkeypatch.setattr(server, "serve_mcp", lambda robot, **kw: seen.update(kw))
    monkeypatch.setenv("HIROBOT_MCP_TOKEN", TOKEN)
    assert main(["mcp", "robots/ur_ur5e", "--transport", "http"]) == 0
    assert seen["token"] == TOKEN
    assert main(["mcp", "robots/ur_ur5e"]) == 0  # stdio: never a token
    assert seen["token"] is None
    monkeypatch.setenv("HIROBOT_MCP_TOKEN", "")
    assert main(["mcp", "robots/ur_ur5e", "--transport", "http"]) == 0
    assert seen["token"] is None
    monkeypatch.delenv("HIROBOT_MCP_TOKEN")
    assert main(["mcp", "robots/ur_ur5e", "--transport", "http"]) == 0
    assert seen["token"] is None


# ------------------------------------------------------------------ EPISODE_OVER


class EpisodeOver(RuntimeError):
    """Stands in for hiBench's ``hibench.evaluator.EpisodeOver`` (matched by name)."""

    def __init__(self, reason: str) -> None:
        super().__init__(f"episode over ({reason}); no more commands are accepted")
        self.reason = reason


class _Referee(Layer):
    """Accepts ``budget`` send_action calls, then raises EpisodeOver like hiBench's Evaluator."""

    def __init__(self, inner, budget: int) -> None:
        super().__init__(inner)
        self.budget = budget
        self.sent = 0

    @property
    def done(self) -> bool:
        return self.sent >= self.budget

    def send_action(self, action) -> None:
        if self.sent >= self.budget:
            raise EpisodeOver("max_steps")
        self.inner.send_action(action)
        self.sent += 1


def test_error_code_by_class_name():
    class Sub(EpisodeOver):
        pass

    assert error_code(EpisodeOver("success")) == "EPISODE_OVER"
    assert error_code(Sub("done")) == "EPISODE_OVER"  # anywhere in the MRO
    assert error_data(Sub("done")) == {"reason": "done"}
    assert error_code(RuntimeError("x")) == "INTERNAL" and error_data(RuntimeError("x")) == {}
    assert "EPISODE_OVER" in ERROR_CODES


def test_a_command_after_the_episode_ended():
    robot = _Referee(_robot(), budget=1)
    with RobotTools(robot, McpSettings(tools=("observe", "act"))) as tools:
        first = tools.call("send_actions", {"actions": [_pos(0.05)], "images": False})
        assert first.ok and first.data["sent"] == 1 and first.data["done"] is True
        res = tools.call("send_actions", {"actions": [_pos(0.05)], "images": False})
    assert res.code == "EPISODE_OVER" and not res.ok
    assert res.data["sent"] == 0 and res.data["stopped"] == "refused"
    assert res.data["reason"] == "max_steps"
    assert "execution_uncertain" not in res.data  # the step never reached the robot
    assert "episode over (max_steps)" in res.message


def test_the_episode_ends_mid_chunk():
    robot = _Referee(_robot(), budget=2)
    with RobotTools(robot, McpSettings(tools=("observe", "act"))) as tools:
        res = tools.call("send_actions", {"actions": [_pos(0.02), _pos(0.04), _pos(0.06),
                                                      _pos(0.08)], "images": False})
        assert res.code == "EPISODE_OVER"
        assert (res.data["sent"], res.data["of"], res.data["stopped"]) == (2, 4, "refused")
        assert res.data["reason"] == "max_steps" and res.data["done"] is True
        assert res.data["observation"]["joint_pos"]["wrist_3"] == pytest.approx(0.04)
        assert tools.call("hold", {}).ok  # hold stays allowed


def test_episode_over_from_another_tool_carries_the_reason():
    class Stuck(Layer):
        def get_status(self):
            raise EpisodeOver("max_wall_s")

    with RobotTools(Stuck(_robot()), McpSettings(tools=("observe",))) as tools:
        with pytest.raises(ToolError) as err:
            tools.call("get_robot_status", {})
    assert err.value.code == "EPISODE_OVER" and err.value.data == {"reason": "max_wall_s"}


def test_episode_over_over_mcp():
    pytest.importorskip("mcp")
    from hirobot.mcp import serve_while

    robot = _Referee(_robot(), budget=1)

    def work(url):
        return _client_calls(url, [
            ("send_actions", {"actions": [_pos(0.05)], "images": False}),
            ("send_actions", {"actions": [_pos(0.05)], "images": False})],
            {"authorization": "Bearer " + TOKEN})

    first, second = serve_while(robot, work, tools=["observe", "act"], token=TOKEN, timeout=60)
    assert first.structured_content["ok"]
    out = second.structured_content
    assert second.is_error and out["code"] == "EPISODE_OVER"
    assert out["data"]["reason"] == "max_steps" and out["data"]["sent"] == 0
    assert "EPISODE_OVER" in second.content[0].text
