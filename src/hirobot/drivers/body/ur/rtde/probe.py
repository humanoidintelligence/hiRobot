"""Read-only probe: which Universal Robots arm answers at an address.

:func:`probe_host` connects to the controller's Dashboard Server (TCP 29999), reads its
greeting and asks only queries that change nothing: ``get robot model``,
``PolyscopeVersion``, ``robotmode`` and ``is in remote control``. It never sends
``power``, ``brake release``, ``play``, ``load`` or any other command, and does not
open the RTDE port. A query an older controller does not know (CB3 has no
``get robot model`` before 3.11, no ``is in remote control``) is left ``None``.

``hirobot scan --host <ip>`` calls it (the manifest has no default address: UR arms have
none).
"""

from __future__ import annotations

import re
import socket
from typing import Any, Callable, Dict, List, Optional

PORT = 29999
GREETING = "Universal Robots Dashboard Server"
#: The only lines this probe ever sends. A test asserts nothing else goes out.
QUERIES = ("get robot model", "PolyscopeVersion", "robotmode", "is in remote control")
#: Robot model as the dashboard reports it -> built-in configs, best first.
CONFIGS = {"UR5e": ["robots/ur_ur5e_robotiq", "robots/ur_ur5e"]}


def _unknown(reply: str) -> bool:
    low = reply.lower()
    return not reply or low.startswith("could not understand") or "not supported" in low


class _Lines:
    """Line reader over a socket (the dashboard ends each reply with ``\\n``)."""

    def __init__(self, sock: Any) -> None:
        self._sock, self._buf = sock, b""

    def read(self) -> str:
        while b"\n" not in self._buf:
            chunk = self._sock.recv(1024)
            if not chunk:
                break
            self._buf += chunk
        line, _, self._buf = self._buf.partition(b"\n")
        return line.decode("utf-8", "replace").strip()


def _major(version: Optional[str]) -> Optional[int]:
    """``URSoftware 5.11.1.108318 (Nov 09 2021)`` -> 5; ``None`` when there is no number."""
    m = re.search(r"(\d+)\.\d+", version or "")
    return int(m.group(1)) if m else None


def _parse(answers: Dict[str, Optional[str]]) -> Dict[str, Any]:
    model = answers.get("get robot model")
    version = answers.get("PolyscopeVersion")
    mode = answers.get("robotmode")
    remote = answers.get("is in remote control")
    if mode and ":" in mode:
        mode = mode.split(":", 1)[1].strip()
    major = _major(version)
    series = {5: "e-Series", 3: "CB3"}.get(major) if major is not None else None
    # Whether "get robot model" says UR5 or UR5e on an e-Series arm is not checked on
    # hardware yet; PolyscopeVersion's major (5: e-Series) settles it either way.
    if model and series == "e-Series" and not model.endswith("e"):
        model += "e"
    return {"model": model, "series": series, "polyscope": version, "robot_mode": mode,
            "remote_control": None if remote is None else remote.lower() == "true"}


def probe_host(host: str, timeout: float = 1.0,
               connect: Callable[..., Any] = socket.create_connection) -> Dict[str, Any]:
    """What the dashboard at ``host`` says; ``status`` is ``found``, ``not_seen`` or ``other``.

    ``not_seen``: nothing listens on 29999 (or it timed out). ``other``: something
    answered but not with the UR greeting; nothing is sent to it.
    """
    out: Dict[str, Any] = {"status": "not_seen", "error": None, "model": None,
                           "details": {"port": PORT}, "candidates": [], "notes": []}
    try:
        sock = connect((host, PORT), timeout=timeout)
    except OSError as exc:
        out["error"] = f"{type(exc).__name__}: {exc}"
        return out
    try:
        sock.settimeout(timeout)
        lines = _Lines(sock)
        greeting = lines.read()
        out["details"]["greeting"] = greeting
        if GREETING not in greeting:
            out["status"] = "other"
            out["notes"].append(f"port {PORT} answered, but not as a UR dashboard")
            return out
        answers: Dict[str, Optional[str]] = {}
        for query in QUERIES:
            sock.sendall((query + "\n").encode())
            reply = lines.read()
            answers[query] = None if _unknown(reply) else reply
    except OSError as exc:
        out["status"], out["error"] = "error", f"{type(exc).__name__}: {exc}"
        return out
    finally:
        sock.close()
    info = _parse(answers)
    out["status"], out["model"] = "found", info["model"]
    out["details"].update(info)
    out["candidates"] = candidates(info)
    if info["remote_control"] is False:
        out["notes"].append("the pendant is in Local Control; switch it to Remote Control "
                            "before ur_rtde can send motion")
    return out


def candidates(info: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Built-in configs for the reported model, best first (empty when none fits)."""
    model = info.get("model")
    if model is None:
        return []
    configs = CONFIGS.get(model, [])
    if not configs:
        return []
    return [{"config": c, "confidence": 0.8 if i == 0 else 0.75,
             "why": f"dashboard reports {model}"
                    + ("; with a gripper on the tool flange" if "robotiq" in c else "")}
            for i, c in enumerate(configs)]
