"""Read-only probe: is a DROID robot server (and Franka Desk) at an address.

:func:`probe_host` only opens a TCP connection to each port below and closes it again;
it sends no byte. A port that accepts is ``open``, a refused one ``closed``, one that
times out ``no_answer``. Which arm is behind the server cannot be told this way, so the
model is left ``None`` and ``hirobot init`` asks for it.

* 4242: DROID's ``scripts/server/run_server.py`` (zerorpc), what ``franka_droid`` talks to.
* 443: Franka Desk (HTTPS), on the arm's own controller. Seen only when the address is the
  controller's, not the control computer's.

``hirobot scan`` calls it for ``--host`` addresses and for the driver's default address
(172.16.0.2) when a network card is on 172.16.0.x.
"""

from __future__ import annotations

import socket
from typing import Any, Callable, Dict

PORTS = {"droid_server": 4242, "franka_desk": 443}
CONFIG = "robots/franka_fr3_droid"


def _port(host: str, port: int, timeout: float, connect: Callable[..., Any]) -> str:
    try:
        sock = connect((host, port), timeout=timeout)
    except ConnectionRefusedError:
        return "closed"
    except OSError:  # timeout, no route
        return "no_answer"
    sock.close()
    return "open"


def probe_host(host: str, timeout: float = 1.0,
               connect: Callable[..., Any] = socket.create_connection) -> Dict[str, Any]:
    """Which of :data:`PORTS` accept at ``host``; ``found`` when the DROID server does."""
    ports = {name: _port(host, port, timeout, connect) for name, port in PORTS.items()}
    out: Dict[str, Any] = {"status": "not_seen", "error": None, "model": None,
                           "details": {"ports": ports}, "candidates": [], "notes": []}
    if ports["droid_server"] == "open":
        out["status"] = "found"
        out["candidates"] = [{"config": CONFIG, "confidence": 0.5,
                              "why": "a server accepts on 4242 (DROID's port); the arm "
                                     "model cannot be read this way, so confirm it"}]
    elif ports["franka_desk"] == "open":
        out["status"] = "other"
        out["notes"].append("port 443 is open (maybe Franka Desk) but no DROID server on "
                            "4242: start scripts/server/run_server.py on the control "
                            "computer, and give that computer's address")
    if all(v == "no_answer" for v in ports.values()):
        out["error"] = f"no answer from {host} within {timeout} s"
    return out
