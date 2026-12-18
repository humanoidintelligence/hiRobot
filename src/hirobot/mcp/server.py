"""The MCP server around :class:`~hirobot.mcp.tools.RobotTools` (needs ``hirobot[mcp]``).

:func:`build_server` returns an ``mcp`` low-level ``Server`` (usable in-process,
e.g. with ``mcp.Client(server)`` in tests); :func:`serve_mcp` runs one over
stdio or streamable HTTP until the client goes away or the process is stopped;
:func:`start_mcp` runs one over streamable HTTP in a background thread and
returns a handle (``url``, ``close()``), e.g. one server per benchmark episode;
:func:`serve_while` wraps that episode pattern (caller-thread executor, server,
blocking work on another thread, cleanup) in one call.
"""

from __future__ import annotations

import base64
import json
import logging
import time
from typing import Any, Callable, Optional, Sequence, TypeVar

from hirobot.mcp.config import parse_mcp_config
from hirobot.mcp.tools import CallerThreadExecutor, RobotTools, ToolError, ToolResult, ToolSpec

logger = logging.getLogger(__name__)

#: MIME type of an array resource (NumPy ``.npy``).
NPY_MIME = "application/x-npy"
#: JSON-RPC error code for an unknown resource URI (MCP specification).
RESOURCE_NOT_FOUND = -32002

T = TypeVar("T")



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
            # A worker thread per call only waits (abandon_on_cancel: a cancelled
            # request leaves the robot call to finish); RobotTools queues the call on
            # its robot thread, or on the caller executor's owner thread.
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


def _settings(robot: Any, **overrides: Any) -> Any:
    """The robot's ``mcp:`` config section with the non-``None`` overrides applied."""
    return parse_mcp_config(getattr(robot, "mcp_config", None)).merged(**overrides)


def serve_mcp(robot: Any, *, transport: str = "stdio", host: str = "127.0.0.1", port: int = 8000,
              path: str = "/mcp", name: Optional[str] = None,
              tools: Optional[Sequence[str]] = None, max_steps: Optional[int] = None,
              image_max_side: Optional[int] = None, image_quality: Optional[int] = None,
              depth_keep: Optional[int] = None, envelope: Optional[dict] = None,
              token: Optional[str] = None) -> None:
    """Serve ``robot`` as an MCP server until the client disconnects (stdio) or the process stops.

    Args:
        robot: A connected robot (from :func:`hirobot.make_robot`, or a hiBench referee).
        transport: ``"stdio"`` or ``"http"`` (streamable HTTP at ``http://host:port/path``).
        host, port, path: Where the HTTP transport listens. The default host is
            local only; another host exposes robot control to that network.
        name: The server name the client sees; default ``hirobot-<robot name>``.
        tools, max_steps, image_max_side, image_quality, depth_keep, envelope: Override the
            robot's ``mcp:`` config section (see :mod:`hirobot.mcp.config`).
        token: HTTP only: require ``Authorization: Bearer <token>`` on every request
            (see :func:`start_mcp`). Refused with ``ValueError`` for stdio, which has
            no requests to check.

    The robot is not disconnected on return; the MCP lease is released.
    For a server in the background that you close yourself, see :func:`start_mcp`.
    """
    settings = _settings(robot, tools=tools, max_steps=max_steps, image_max_side=image_max_side,
                         image_quality=image_quality, depth_keep=depth_keep, envelope=envelope)
    if transport not in ("stdio", "http"):
        raise ValueError(f"transport must be 'stdio' or 'http', got {transport!r}")
    token = _check_token(token)
    if token is not None and transport == "stdio":
        raise ValueError("token applies to the http transport only")
    with RobotTools(robot, settings) as robot_tools:
        server = build_server(robot_tools, name)
        import anyio

        anyio.run(_serve_stdio if transport == "stdio" else _serve_http, server,
                  *(() if transport == "stdio" else (host, port, path, token)))


async def _serve_stdio(server: Any) -> None:
    from mcp.server.stdio import stdio_server

    async with stdio_server() as (read, write):
        await server.run(read, write, server.create_initialization_options())


#: The environment variable ``hirobot mcp --transport http`` reads its bearer token from.
TOKEN_ENV = "HIROBOT_MCP_TOKEN"


def _check_token(token: Optional[str]) -> Optional[str]:
    if token is None:
        return None
    if not isinstance(token, str) or not token:
        # The value itself never goes into the message.
        raise ValueError("token must be a non-empty string, or None for no authentication")
    return token


class _BearerAuth:
    """ASGI middleware: every HTTP request must carry ``Authorization: Bearer <token>``;
    anything else gets 401 and never reaches the MCP app. Other scopes (lifespan)
    pass through."""

    def __init__(self, app: Any, token: str) -> None:
        self.app = app
        self._expected = ("Bearer " + token).encode("utf-8")

    def __repr__(self) -> str:  # never the token
        return "_BearerAuth(...)"

    async def __call__(self, scope: Any, receive: Any, send: Any) -> None:
        if scope.get("type") != "http":
            await self.app(scope, receive, send)
            return
        import hmac

        got = b""
        for key, value in scope.get("headers") or ():
            if key.lower() == b"authorization":
                got = value
                break
        if hmac.compare_digest(got, self._expected):
            await self.app(scope, receive, send)
            return
        body = b'{"error":"unauthorized"}'
        await send({"type": "http.response.start", "status": 401,
                    "headers": [(b"content-type", b"application/json"),
                                (b"www-authenticate", b"Bearer"),
                                (b"content-length", str(len(body)).encode("ascii"))]})
        await send({"type": "http.response.body", "body": body})


def _uvicorn_server(server: Any, host: str, port: int, path: str, log_level: str = "info",
                    token: Optional[str] = None) -> Any:
    import uvicorn

    app = server.streamable_http_app(streamable_http_path=path, host=host)
    if token is not None:
        app = _BearerAuth(app, token)
    if host not in ("127.0.0.1", "localhost", "::1"):
        logger.warning("MCP server on %s:%d: anyone who can reach it can command the robot%s",
                       host, port, "" if token is None else " if it has the token")
    return uvicorn.Server(uvicorn.Config(app, host=host, port=port, log_level=log_level))


async def _serve_http(server: Any, host: str, port: int, path: str,
                      token: Optional[str] = None) -> None:
    await _uvicorn_server(server, host, port, path, token=token).serve()



class McpServerHandle:
    """An MCP server running in a background thread (from :func:`start_mcp`).

    Attributes:
        url: Where a client connects: ``http://<host>:<port><path>``, with the real port.
        port: The port it listens on (the one the system picked when ``port=0``).
        tools: The :class:`~hirobot.mcp.tools.RobotTools` it serves.
    """

    def __init__(self, url: str, port: int, tools: RobotTools, uv: Any, thread: Any) -> None:
        self.url = url
        self.port = port
        self.tools = tools
        self._uv = uv
        self._thread = thread
        self._closed = False

    @property
    def closed(self) -> bool:
        return self._closed

    def close(self, timeout: float = 5.0) -> None:
        """Stop the server and release the MCP lease. Does not disconnect the robot.

        Tool calls still queued fail with ``BACKEND_UNAVAILABLE`` and never run; a
        call already running finishes first (on a caller executor, only while its
        owner pumps). Safe to call twice.
        """
        if self._closed:
            return
        self._closed = True
        self.tools.close()  # first: a queued call answers its client before the server stops
        self._uv.should_exit = True
        self._thread.join(timeout)
        if self._thread.is_alive():  # a connection that does not end: drop it
            self._uv.force_exit = True
            self._thread.join(timeout)
            if self._thread.is_alive():
                logger.warning("the MCP server thread did not stop within %.0f s", 2 * timeout)

    def __enter__(self) -> "McpServerHandle":
        return self

    def __exit__(self, *exc: Any) -> None:
        self.close()

    def __repr__(self) -> str:
        return f"McpServerHandle({self.url!r}{', closed' if self._closed else ''})"


def start_mcp(robot: Any, *, host: str = "127.0.0.1", port: int = 0, path: str = "/mcp",
              name: Optional[str] = None, executor: Optional[CallerThreadExecutor] = None,
              tools: Optional[Sequence[str]] = None, max_steps: Optional[int] = None,
              image_max_side: Optional[int] = None, image_quality: Optional[int] = None,
              depth_keep: Optional[int] = None, envelope: Optional[dict] = None,
              startup_timeout: float = 10.0, token: Optional[str] = None) -> McpServerHandle:
    """Start ``robot``'s MCP server (streamable HTTP) in a background thread.

    Returns once the server listens; close it with :meth:`McpServerHandle.close`
    (or ``with``). One server per episode is cheap: start one, hand its ``url`` to
    the agent, close it when the episode ends.

    Args:
        robot: A connected robot (from :func:`hirobot.make_robot`, or a hiBench referee).
        host, port, path: Where it listens. ``port=0`` (the default) lets the system
            pick a free port; read it from ``handle.port`` / ``handle.url``. The
            default host is local only; another host exposes robot control to that
            network.
        name: The server name the client sees; default ``hirobot-<robot name>``.
        executor: Where robot calls run. ``None``: a thread of the tools' own. A
            :class:`~hirobot.mcp.tools.CallerThreadExecutor`: its owner thread, which
            must pump it (``executor.run_until(...)``) or no call runs. A simulator
            whose GL context is bound to the thread that created it (LIBERO /
            robosuite with EGL) must use one, created on that thread: called from any
            other thread it returns wrong images (garbled, or one frame for
            every camera), silently.
        tools, max_steps, image_max_side, image_quality, depth_keep, envelope: Override
            the robot's ``mcp:`` config section (see :mod:`hirobot.mcp.config`). Leave
            ``"episode"`` out of ``tools`` and the client has no ``reset``.
        startup_timeout: Seconds to wait for the server to listen.
        token: ``None`` (the default): no authentication, any process that can reach
            the port can command the robot. A string: every HTTP request must carry
            ``Authorization: Bearer <token>``; a missing or wrong one gets 401 with
            ``WWW-Authenticate: Bearer`` and never reaches the tools. Compared in
            constant time; kept out of ``url``, the handle's ``repr``, logs and
            error messages. Hand it to the client yourself (e.g. an environment
            variable).

    Raises ``ImportError`` without ``hirobot[mcp]``, ``OSError`` when the port is
    taken, ``RuntimeError`` when the server does not start in time, ``ValueError``
    for an empty or non-string ``token``.

    Example (hiBench, per episode, the simulator created on this thread)::

        from hirobot.mcp import CallerThreadExecutor, start_mcp

        ex = CallerThreadExecutor()                    # on the simulator's thread
        with start_mcp(env, executor=ex, tools=["observe", "act"]) as srv:  # no reset
            run = agent.start(mcp_url=srv.url)         # the agent calls tools over HTTP
            ex.run_until(run.done)                     # robot calls run here meanwhile
    """
    import socket
    import threading

    token = _check_token(token)
    settings = _settings(robot, tools=tools, max_steps=max_steps, image_max_side=image_max_side,
                         image_quality=image_quality, depth_keep=depth_keep, envelope=envelope)
    _import_mcp()  # without hirobot[mcp]: fail here, before anything starts
    import anyio

    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    sock = socket.socket(family, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((host, port))  # OSError here when the port is taken
        sock.listen(128)
    except BaseException:
        sock.close()
        raise
    bound = sock.getsockname()[1]
    robot_tools = RobotTools(robot, settings, executor=executor)
    try:
        uv = _uvicorn_server(build_server(robot_tools, name), host, bound, path,
                             log_level="warning", token=token)
    except BaseException:
        robot_tools.close()
        sock.close()
        raise
    failure: list = []

    def run() -> None:
        try:
            anyio.run(uv.serve, [sock])
        except BaseException as exc:  # noqa: BLE001 - reported by start_mcp / logged
            failure.append(exc)
            if uv.started:
                logger.exception("the MCP server on port %d stopped", bound)
        finally:
            sock.close()

    thread = threading.Thread(target=run, name=f"hirobot-mcp-http-{bound}", daemon=True)
    thread.start()
    deadline = time.monotonic() + startup_timeout
    while not uv.started and thread.is_alive() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not uv.started:
        uv.should_exit = True
        thread.join(2.0)
        robot_tools.close()
        if failure:
            raise RuntimeError(f"the MCP server did not start: {failure[0]}") from failure[0]
        raise RuntimeError(f"the MCP server did not start within {startup_timeout} s")
    shown = f"[{host}]" if ":" in host else host
    return McpServerHandle(f"http://{shown}:{bound}{path}", bound, robot_tools, uv, thread)


def serve_while(robot: Any, work: Callable[[str], T], *, timeout: Optional[float] = None,
                start_timeout: Optional[float] = 30.0, join_timeout: float = 5.0,
                **server_kwargs: Any) -> T:
    """Serve ``robot`` over MCP while ``work(url)`` runs, with every robot call on this thread.

    The usual per-episode pattern in one call: a
    :class:`~hirobot.mcp.tools.CallerThreadExecutor` owned by the calling thread,
    :func:`start_mcp` on it, ``work`` on a thread of its own (it gets the server's
    ``url`` and blocks, e.g. posting the episode to a remote agent), and this thread
    running the agent's robot calls until ``work`` returns. Call it on the thread
    that created the simulator (LIBERO / robosuite with EGL need that; see
    :class:`~hirobot.mcp.tools.CallerThreadExecutor`). ``robot`` must already be
    connected; connecting, resetting and disconnecting stay with the caller.

    Args:
        robot: A connected robot (from :func:`hirobot.make_robot`, or a hiBench referee).
        work: Called once, as ``work(url)``, on a new daemon thread named
            ``hirobot-mcp-work``. The server already accepts connections at ``url``
            when it starts. It must not call ``robot`` itself: a robot call from that
            thread would bypass the executor (go through ``url`` instead).
        timeout: Seconds to wait for ``work`` at most; ``None`` waits as long as it takes.
        start_timeout: The executor's: a tool call queued longer than this fails with
            ``TIMEOUT`` (only possible if this thread is stuck in a long robot call).
        join_timeout: After a timeout, seconds to wait for ``work`` to end once the
            server is closed.
        **server_kwargs: Passed to :func:`start_mcp` (``tools``, ``host``, ``port``,
            ``image_max_side``, ``token``, ...); not ``executor``. With ``token``,
            ``work``'s client must send ``Authorization: Bearer <token>`` (``url``
            does not carry it).

    Returns what ``work`` returns. If ``work`` raises, the same exception is raised
    here, after the server is closed.

    On every exit (``work`` returned, raised, the timeout, or an exception on this
    thread such as ``KeyboardInterrupt``) the server is closed first, then the
    executor: tool calls still queued fail with ``BACKEND_UNAVAILABLE`` and never
    run, the MCP lease is released, the port is free again. The robot stays connected.

    On a timeout the server is closed while ``work`` may still be running, so its
    client loses the connection; then this waits up to ``join_timeout`` s for
    ``work`` to end and raises :class:`TimeoutError` (chained to ``work``'s own
    exception if it raised meanwhile). ``work``'s result, if it returns in that
    window, is dropped. A ``work`` that ignores the lost connection (no network
    timeout of its own) keeps running on its daemon thread after
    :class:`TimeoutError`; the message says so. Give ``work`` its own way to
    stop (a cancel request to the agent) if that matters.

    Raises ``ImportError`` without ``hirobot[mcp]``, ``OSError`` when the port is
    taken, ``RuntimeError`` when the server does not start (from :func:`start_mcp`,
    before ``work`` is called).

    Example (one episode for a remote agent; ``env`` created on this thread)::

        from hirobot.mcp import serve_while

        env.connect()
        env.reset(seed)
        reply = serve_while(env, lambda url: agent.run_episode(mcp_url=url),
                            tools=["observe", "act"], timeout=600)   # no reset for the agent
    """
    import threading

    if "executor" in server_kwargs:
        raise TypeError("serve_while makes its own executor on this thread; do not pass executor")
    executor = CallerThreadExecutor(start_timeout=start_timeout)
    done = threading.Event()
    out: dict = {}

    def run(url: str) -> None:
        try:
            out["result"] = work(url)
        except BaseException as exc:  # noqa: BLE001 - re-raised on the caller's thread
            out["error"] = exc
        finally:
            done.set()

    try:
        srv = start_mcp(robot, executor=executor, **server_kwargs)
    except BaseException:
        executor.close()
        raise
    worker = threading.Thread(target=run, args=(srv.url,), name="hirobot-mcp-work", daemon=True)
    timed_out = False
    try:
        worker.start()
        executor.run_until(done, timeout=timeout)
        timed_out = not done.is_set()  # decided before close: closing makes work's client fail
    finally:
        srv.close()  # queued calls fail with BACKEND_UNAVAILABLE; the client loses the connection
        executor.close()
    if timed_out:
        worker.join(join_timeout)
        still = "" if not worker.is_alive() else (
            f"; work is still running on its daemon thread after {join_timeout} s")
        raise TimeoutError(f"work did not finish within {timeout} s; the MCP server is closed"
                           + still) from out.get("error")
    if "error" in out:
        raise out["error"]
    return out["result"]
