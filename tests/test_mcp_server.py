"""The MCP server (``hirobot.mcp.server``) and ``hirobot mcp``: a round trip with the SDK's client."""

from __future__ import annotations

import base64
import json
import sys

import pytest

from hirobot import make_robot
from hirobot.cli import main
from hirobot.mcp import McpSettings, RobotTools

CELL = {"assembly": {"name": "cell", "parts": {
    "body": {"from": "body/ur/ur5e", "overrides": {"driver": {"type": "toy"}}},
    "scene": {"device": "camera", "width": 64, "height": 48, "driver": {"type": "array"}}}},
    "safety": {"max_joint_step": 0.2}}


def _pos(v):
    return {"mode": "position", "joint_target": [v] * 6}


def test_round_trip_in_process():
    pytest.importorskip("mcp")
    import anyio
    from mcp import Client

    from hirobot.mcp import build_server

    robot = make_robot(CELL)
    robot.connect()

    async def go():
        with RobotTools(robot, McpSettings(tools=("observe", "act"))) as tools:
            async with Client(build_server(tools)) as client:
                listed = (await client.list_tools()).tools
                assert [t.name for t in listed] == ["describe_robot", "get_observation",
                                                     "get_robot_status", "send_actions",
                                                     "hold", "stop"]
                by_name = {t.name: t for t in listed}
                assert by_name["get_observation"].annotations.read_only_hint is True
                assert by_name["send_actions"].annotations.read_only_hint is False
                assert by_name["send_actions"].input_schema["properties"]["actions"]["maxItems"] == 5

                res = await client.call_tool("get_observation", {})
                assert not res.is_error
                assert [b.type for b in res.content] == ["text", "text", "image"]
                assert res.content[0].text.startswith("get_observation: ok\n")
                env = res.structured_content
                assert (env["ok"], env["code"], env["message"]) == (True, "OK", "")
                data = env["data"]
                assert json.loads(res.content[0].text.split("\n", 1)[1]) == data
                assert "joint_pos" in data["observation"]
                assert res.content[2].mime_type == "image/jpeg"
                assert base64.b64decode(res.content[2].data)[:2] == b"\xff\xd8"

                res = await client.call_tool("send_actions", {"actions": [_pos(0.1), _pos(0.2)],
                                                              "images": False})
                data = res.structured_content["data"]
                assert (data["sent"], data["stopped"]) == (2, "done")
                assert data["observation"]["joint_pos"]["elbow"] == pytest.approx(0.2)

                # A refused step: an error result, with what happened in data.
                res = await client.call_tool("send_actions", {"actions": [_pos(0.9)],
                                                              "images": False})
                env = res.structured_content
                assert res.is_error and (env["ok"], env["code"]) == (False, "SAFETY_REFUSED")
                assert res.content[0].text.startswith("send_actions failed: SAFETY_REFUSED: ")
                assert env["data"]["stopped"] == "refused" and env["data"]["sent"] == 0
                assert "execution_uncertain" not in env["data"]

                res = await client.call_tool("send_actions", {"actions": []})
                assert res.is_error and "1 to 5 actions" in res.content[0].text
                assert res.structured_content["code"] == "INVALID_INPUT"
                res = await client.call_tool("reset", {})
                assert res.is_error and "not enabled" in res.content[0].text

    anyio.run(go)


def _arrays_in(value, path="", limit=64):
    """Paths of lists longer than ``limit`` in ``value``: no big arrays in structuredContent."""
    if isinstance(value, dict):
        return [p for k, v in value.items() for p in _arrays_in(v, f"{path}.{k}", limit)]
    if isinstance(value, list):
        here = [path] if len(value) > limit and not all(isinstance(v, dict) for v in value) else []
        return here + [p for i, v in enumerate(value) for p in _arrays_in(v, f"{path}[{i}]", limit)]
    return []


def test_results_follow_the_hi_mcp_conventions():
    """Every tool: the shared result shape, error codes, no big arrays, all four hints.

    The conventions are shared by the hi* MCP servers (result shape, error codes,
    arrays as resources, annotations); docs/api.md "Results and error codes" has hiRobot's.
    """
    pytest.importorskip("mcp")
    import re

    import anyio
    from mcp import Client

    from hirobot.mcp import ERROR_CODES, build_server

    robot = make_robot(CELL)
    robot.connect()
    calls = {"describe_robot": {}, "get_observation": {"depth": True}, "get_robot_status": {},
             "send_actions": {"actions": [_pos(0.1)]}, "hold": {}, "stop": {},
             "list_skills": {}, "run_skill": {"name": "nope"}, "stop_skill": {},
             "reset": {"seed": 1}}
    read_only = {"describe_robot", "get_observation", "get_robot_status", "list_skills"}
    idempotent = read_only | {"hold", "stop", "stop_skill"}

    async def go():
        settings = McpSettings(tools=("observe", "act", "skill", "episode"))
        with RobotTools(robot, settings) as tools:
            async with Client(build_server(tools)) as client:
                listed = (await client.list_tools()).tools
                assert {t.name for t in listed} == set(calls)
                for tool in listed:
                    a = tool.annotations
                    hints = (a.read_only_hint, a.destructive_hint, a.idempotent_hint,
                             a.open_world_hint)
                    assert None not in hints, tool.name
                    ro = tool.name in read_only
                    assert hints == (ro, False, tool.name in idempotent, not ro), tool.name
                    assert tool.meta["category"] in settings.tools
                    assert tool.output_schema["required"] == ["ok", "code", "message", "data",
                                                              "frames"]
                # The client checks each successful result against its outputSchema.
                results = {name: await client.call_tool(name, args)
                           for name, args in calls.items()}
                for name, res in results.items():
                    env = res.structured_content
                    assert set(env) == {"ok", "code", "message", "data", "frames"}, name
                    assert env["ok"] is (not res.is_error) is (env["code"] == "OK"), name
                    assert re.fullmatch(r"[A-Z][A-Z0-9_]*", env["code"]), name
                    assert env["code"] == "OK" or env["code"] in ERROR_CODES, name
                    head = res.content[0].text.split("\n")[0]
                    assert head == (f"{name}: ok" if env["ok"]
                                    else f"{name} failed: {env['code']}: {env['message']}")
                    assert not _arrays_in(env), (name, _arrays_in(env))
                    assert "execution_uncertain" not in env["data"] or name not in read_only
                assert results["run_skill"].structured_content["code"] == "SKILL_REFUSED"
                obs = results["get_observation"].structured_content
                assert all(f in ("base", "world", "odom") or f.startswith("camera:")
                           for f in obs["frames"].values())
                assert ("camera_poses" in obs["frames"]) == ("camera_poses" in obs["data"])

    anyio.run(go)


def test_depth_resource_round_trip_in_process():
    pytest.importorskip("mcp")
    import io

    import anyio
    import numpy as np
    from mcp import Client, MCPError

    from hirobot.core.stamps import Stamp
    from hirobot.mcp import build_server

    robot = make_robot(CELL)
    robot.connect()
    depth = np.linspace(0.2, 5.0, 48 * 64, dtype=np.float32).reshape(48, 64)
    real = robot.get_observation
    robot.get_observation = lambda: real().model_copy(update={
        "depth": {"scene": depth}, "stamps": {"scene": Stamp(2.0, 3)}})

    async def go():
        with RobotTools(robot, McpSettings()) as tools:
            async with Client(build_server(tools)) as client:
                res = await client.call_tool("get_observation", {"images": False, "depth": True})
                assert [b.type for b in res.content] == ["text", "resource_link"]
                link = res.content[1]
                assert link.mime_type == "application/x-npy" and link.meta["stamp"]["seq"] == 3
                assert res.structured_content["data"]["depth"][0]["uri"] == str(link.uri)
                assert link.meta["frame"] == "camera:scene"
                assert "blob" not in json.dumps(res.structured_content)
                listed = (await client.list_resources()).resources
                assert [str(r.uri) for r in listed] == [str(link.uri)]
                read = await client.read_resource(link.uri)
                (blob,) = read.contents
                got = np.load(io.BytesIO(base64.b64decode(blob.blob)), allow_pickle=False)
                assert np.array_equal(got, depth)
                with pytest.raises(MCPError, match="no resource"):
                    await client.read_resource("hirobot://cell/depth/scene/999")

    anyio.run(go)


def test_round_trip_over_stdio(tmp_path):
    pytest.importorskip("mcp")
    import anyio
    from mcp import Client, StdioServerParameters

    cfg = tmp_path / "cell.yaml"
    cfg.write_text("assembly:\n  name: cell\n  parts:\n"
                   "    body: {from: body/ur/ur5e, overrides: {driver: {type: toy}}}\n"
                   "mcp: {tools: [observe, act, episode], max_steps: 3}\n")

    async def go():
        params = StdioServerParameters(command=sys.executable,
                                       args=["-m", "hirobot.cli", "mcp", str(cfg)])
        with anyio.fail_after(60):
            await stdio_session(params)

    async def stdio_session(params):
        async with Client(params) as client:
            names = [t.name for t in (await client.list_tools()).tools]
            assert names[-1] == "reset" and "run_skill" not in names
            res = await client.call_tool("send_actions",
                                         {"actions": [_pos(0.05)] * 3, "images": False})
            data = res.structured_content["data"]
            assert data["sent"] == 3
            assert data["observation"]["joint_pos"]["wrist_3"] == pytest.approx(0.05)
            res = await client.call_tool("send_actions", {"actions": [_pos(0.0)] * 4})
            assert res.is_error and "1 to 3 actions" in res.content[0].text

    anyio.run(go)


def test_cli_without_mcp_installed(monkeypatch, capsys):
    import importlib.util

    real = importlib.util.find_spec
    monkeypatch.setattr(importlib.util, "find_spec",
                        lambda name, *a: None if name == "mcp" else real(name, *a))
    assert main(["mcp", "robots/ur_ur5e"]) == 1
    assert "pip install 'hirobot[mcp]'" in capsys.readouterr().err


def test_build_server_without_mcp_says_how_to_install(monkeypatch):
    import builtins

    real_import = builtins.__import__

    def no_mcp(name, *a, **k):
        if name == "mcp" or name.startswith("mcp.") or name == "mcp_types":
            raise ImportError(name)
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_mcp)
    from hirobot.mcp.server import build_server

    robot = make_robot(CELL)
    with RobotTools(robot) as tools, pytest.raises(ImportError, match=r"hirobot\[mcp\]"):
        build_server(tools)


def test_serve_mcp_checks_arguments():
    from hirobot.mcp import serve_mcp

    robot = make_robot(CELL)
    with pytest.raises(ValueError, match="transport"):
        serve_mcp(robot, transport="sse")
    with pytest.raises(ValueError, match="max_steps"):
        serve_mcp(robot, max_steps=0)


def test_import_hirobot_does_not_import_mcp_or_pillow():
    import subprocess

    code = ("import sys, hirobot, hirobot.mcp, hirobot.mcp.tools, hirobot.mcp.convert; "
            "bad = [m for m in ('mcp', 'mcp_types', 'PIL', 'anyio', 'uvicorn') if m in sys.modules]; "
            "print(bad); sys.exit(1 if bad else 0)")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr
