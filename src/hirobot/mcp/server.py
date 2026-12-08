"""The MCP server around :class:`~hirobot.mcp.tools.RobotTools` (needs ``hirobot[mcp]``).

:func:`build_server` returns an ``mcp`` low-level ``Server`` (usable in-process,
e.g. with ``mcp.Client(server)`` in tests); :func:`serve_mcp` runs one over
stdio or streamable HTTP until the client goes away or the process is stopped.
"""

from __future__ import annotations

import base64
import json
import logging
from typing import Any, Optional, Sequence

from hirobot.mcp.config import parse_mcp_config
from hirobot.mcp.tools import RobotTools, ToolError, ToolResult, ToolSpec

logger = logging.getLogger(__name__)

#: MIME type of an array resource (NumPy ``.npy``).
NPY_MIME = "application/x-npy"
#: JSON-RPC error code for an unknown resource URI (MCP specification).
RESOURCE_NOT_FOUND = -32002



def output_schema(spec: ToolSpec) -> dict:
    """The ``outputSchema`` of a tool: the result shape every hi* server shares, with
    the tool's own ``data``."""
    return {
        "type": "object",
        "properties": {
            "ok": {"type": "boolean"},
            "code": {"type": "string", "pattern": "^[A-Z][A-Z0-9_]*$"},
            "message": {"type": "string"},
            "data": spec.output,
            "frames": {"type": "object", "additionalProperties": {"type": "string"}},
        },
        "required": ["ok", "code", "message", "data", "frames"],
    }


def envelope(result: ToolResult) -> dict:
    """``structuredContent`` of a result: ``{ok, code, message, data, frames}``."""
    return {"ok": result.ok, "code": result.code, "message": result.message,
            "data": result.data, "frames": dict(result.frames)}


def summary(tool: str, result: ToolResult) -> str:
    """The text block: ``<tool>: ok`` or ``<tool> failed: <CODE>: <message>``, then
    ``data`` as compact JSON (state only: images and depth come as their own blocks)."""
    head = (f"{tool}: ok" + (f", {result.message}" if result.message else "") if result.ok
            else f"{tool} failed: {result.code}: {result.message}")
    if not result.data:
        return head
    return head + "\n" + json.dumps(result.data, separators=(",", ":"))


def _import_mcp() -> Any:
    try:
        import mcp  # noqa: F401
        import mcp_types
        from mcp.server.lowlevel import Server
    except ImportError:
        raise ImportError("the MCP server needs the mcp package: pip install 'hirobot[mcp]'") from None
    return Server, mcp_types


def build_server(tools: RobotTools, name: Optional[str] = None) -> Any:
    """An ``mcp.server.lowlevel.Server`` serving ``tools``.

    Depth images (``depth: true`` on an observation tool) are listed and read as
    resources (``application/x-npy``); a result only links to them.
    A tool call runs on the tools' robot thread (``anyio.to_thread``), so the
    event loop stays free and ``stop`` gets through while ``send_actions`` runs.
    Every result, success or failure, has ``structuredContent``
    ``{ok, code, message, data, frames}`` (:func:`envelope`) and a text block
    (:func:`summary`); a failure (a :class:`~hirobot.mcp.tools.ToolError`, or a
    ``send_actions`` step the robot refused) also has ``isError`` set.
    """
    Server, types = _import_mcp()
    import anyio

    from hirobot import __version__

    robot_name = tools.robot.embodiment.name
    listed = [types.Tool(
        name=spec.name, description=spec.description, input_schema=spec.schema,
        output_schema=output_schema(spec), meta={"category": spec.category},
        annotations=types.ToolAnnotations(
            read_only_hint=spec.read_only, destructive_hint=False,
            idempotent_hint=spec.idempotent,
            # A tool that moves the robot acts on the physical world.
            open_world_hint=not spec.read_only))
        for spec in tools.specs]

    async def on_list_tools(ctx: Any, params: Any) -> Any:
        return types.ListToolsResult(tools=listed)

    async def on_call_tool(ctx: Any, params: Any) -> Any:
        try:
            # A thread per call (abandon_on_cancel: a cancelled request leaves the
            # robot call to finish); RobotTools queues it on its robot thread.
            result = await anyio.to_thread.run_sync(
                tools.call, params.name, dict(params.arguments or {}), abandon_on_cancel=True)
        except ToolError as exc:
            result = ToolResult(exc.data, code=exc.code, message=str(exc))
        content: list = [types.TextContent(text=summary(params.name, result))]
        for img in result.images:
            content.append(types.TextContent(text=f"camera {img.camera} ({img.width}x{img.height}):"))
            content.append(types.ImageContent(data=base64.b64encode(img.jpeg).decode("ascii"),
                                              mime_type="image/jpeg"))
        # Arrays only as links: the bytes come with resources/read, never in the result.
        for arr in result.arrays:
            content.append(types.ResourceLink(name=arr.name, uri=arr.uri, mime_type=NPY_MIME,
                                              size=len(arr.npy), meta=arr.meta))
        return types.CallToolResult(content=content, structured_content=envelope(result),
                                    is_error=not result.ok)

    async def on_list_resources(ctx: Any, params: Any) -> Any:
        return types.ListResourcesResult(resources=[
            types.Resource(name=a.name, uri=a.uri, mime_type=NPY_MIME, size=len(a.npy), meta=a.meta)
            for a in tools.list_arrays()])

    async def on_read_resource(ctx: Any, params: Any) -> Any:
        try:
            arr = tools.read_array(str(params.uri))
        except ToolError as exc:
            from mcp import MCPError

            raise MCPError(RESOURCE_NOT_FOUND, str(exc)) from None
        return types.ReadResourceResult(contents=[types.BlobResourceContents(
            uri=arr.uri, mime_type=NPY_MIME, blob=base64.b64encode(arr.npy).decode("ascii"),
            meta=arr.meta)])

    return Server(
        name or f"hirobot-{robot_name}", version=__version__,
        instructions=(f"Tools for the robot {robot_name!r}. Call describe_robot first: it lists the "
                      "joints (the order joint lists use), cameras, action modes and limits. "
                      "Commands go through the robot's safety checks; stop interrupts motion. "
                      "Depth images come as resource links (.npy); read them with resources/read. "
                      "Every result's structuredContent is {ok, code, message, data, frames}; "
                      "frames names the frame of a data field: base (the robot's base), "
                      "camera:<name> (that camera's optical frame, OpenCV: x right, y down, "
                      "z forward), world or odom."),
        on_list_tools=on_list_tools, on_call_tool=on_call_tool,
        on_list_resources=on_list_resources, on_read_resource=on_read_resource)


def serve_mcp(robot: Any, *, transport: str = "stdio", host: str = "127.0.0.1", port: int = 8000,
              path: str = "/mcp", name: Optional[str] = None,
              tools: Optional[Sequence[str]] = None, max_steps: Optional[int] = None,
              image_max_side: Optional[int] = None, image_quality: Optional[int] = None,
              depth_keep: Optional[int] = None, envelope: Optional[dict] = None) -> None:
    """Serve ``robot`` as an MCP server until the client disconnects (stdio) or the process stops.

    Args:
        robot: A connected robot (from :func:`hirobot.make_robot`, or a hiBench referee).
        transport: ``"stdio"`` or ``"http"`` (streamable HTTP at ``http://host:port/path``).
        host, port, path: Where the HTTP transport listens. The default host is
            local only; another host exposes robot control to that network.
        name: The server name the client sees; default ``hirobot-<robot name>``.
        tools, max_steps, image_max_side, image_quality, depth_keep, envelope: Override the
            robot's ``mcp:`` config section (see :mod:`hirobot.mcp.config`).

    The robot is not disconnected on return; the MCP lease is released.
    """
    settings = parse_mcp_config(getattr(robot, "mcp_config", None)).merged(
        tools=tools, max_steps=max_steps, image_max_side=image_max_side,
        image_quality=image_quality, depth_keep=depth_keep, envelope=envelope)
    if transport not in ("stdio", "http"):
        raise ValueError(f"transport must be 'stdio' or 'http', got {transport!r}")
    with RobotTools(robot, settings) as robot_tools:
        server = build_server(robot_tools, name)
        import anyio

        anyio.run(_serve_stdio if transport == "stdio" else _serve_http, server,
                  *(() if transport == "stdio" else (host, port, path)))


async def _serve_stdio(server: Any) -> None:
    from mcp.server.stdio import stdio_server

    async with stdio_server() as (read, write):
        await server.run(read, write, server.create_initialization_options())


async def _serve_http(server: Any, host: str, port: int, path: str) -> None:
    import uvicorn

    app = server.streamable_http_app(streamable_http_path=path, host=host)
    if host not in ("127.0.0.1", "localhost", "::1"):
        logger.warning("MCP server on %s:%d: anyone who can reach it can command the robot",
                       host, port)
    await uvicorn.Server(uvicorn.Config(app, host=host, port=port, log_level="info")).serve()

