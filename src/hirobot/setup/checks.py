"""The read-only checks of a manifest's ``system:`` entries (:data:`hirobot.loading.sdk.CHECK_KINDS`).

Each check returns ``(status, note)``: ``status`` is ``"ok"``, ``"missing"`` or
``"unknown"`` (could not tell, e.g. a host name instead of an address); ``note`` is
``None`` or a short reason. Nothing here changes the computer: no sudo, no writes.
"""

from __future__ import annotations

import ctypes.util
import glob
import importlib.util
import ipaddress
import os
import shutil
import sys
from pathlib import Path
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

from hirobot.loading.sdk import parse_version

Result = Tuple[str, Optional[str]]

#: Where :func:`netif_up` reads interface flags (patched in tests).
SYS_NET = Path("/sys/class/net")


def _addresses() -> Optional[Dict[str, List[str]]]:
    from hirobot.scan.host import ip_addresses

    return ip_addresses()


def _networks() -> Optional[List[ipaddress.IPv4Interface]]:
    found = _addresses()
    if found is None:
        return None
    out = []
    for addrs in found.values():
        for a in addrs:
            try:
                out.append(ipaddress.IPv4Interface(a))
            except ValueError:
                continue
    return out


def module(name: str) -> Result:
    try:
        found = importlib.util.find_spec(str(name)) is not None
    except (ImportError, ValueError):
        found = False
    return ("ok", None) if found else ("missing", f"no module {name}")


def executable(name: str) -> Result:
    return ("ok", None) if shutil.which(str(name)) else ("missing", f"{name} not on PATH")


def group(name: str) -> Result:
    try:
        import grp
        import pwd
    except ImportError:
        return "unknown", "no Unix groups on this system"
    try:
        entry = grp.getgrnam(str(name))
    except KeyError:
        return "missing", f"no group {name} on this system"
    if entry.gr_gid in os.getgroups() or os.getgid() == entry.gr_gid:
        return "ok", None
    user = pwd.getpwuid(os.getuid()).pw_name
    if user in entry.gr_mem:
        return "missing", f"{user} is in {name}, but this login is not yet: log out and back in"
    return "missing", f"{user} is not in the {name} group"


def path(pattern: str) -> Result:
    hits = glob.glob(os.path.expanduser(str(pattern)))
    return ("ok", None) if hits else ("missing", f"nothing at {pattern}")


def netif_up(name: str) -> Result:
    flags = SYS_NET / str(name) / "flags"
    try:
        value = int(flags.read_text().strip(), 16)
    except FileNotFoundError:
        return "missing", f"no network interface {name}"
    except (OSError, ValueError):
        return "unknown", f"could not read {flags}"
    return ("ok", None) if value & 0x1 else ("missing", f"{name} is down")


def subnet(network: str) -> Result:
    net = ipaddress.IPv4Network(str(network), strict=False)
    nets = _networks()
    if nets is None:
        return "unknown", "could not list the network addresses (ip -j addr)"
    if any(i.ip in net for i in nets):
        return "ok", None
    return "missing", f"no network card has an address on {net}"


def same_subnet(address: str) -> Result:
    text = str(address).strip()
    if text in ("localhost", ""):
        return "ok", None
    try:
        ip = ipaddress.IPv4Address(text)
    except ValueError:
        return "unknown", f"{text} is not an IPv4 address; not checked"
    if ip.is_loopback:
        return "ok", None
    nets = _networks()
    if nets is None:
        return "unknown", "could not list the network addresses (ip -j addr)"
    if any(ip in i.network for i in nets):
        return "ok", None
    return "missing", f"no network card is on {ip}'s subnet"


def env(name: str) -> Result:
    return ("ok", None) if os.environ.get(str(name)) else ("missing", f"${name} is not set")


def library(name: str) -> Result:
    return ("ok", None) if ctypes.util.find_library(str(name)) else (
        "missing", f"library {name} not found")


def python_below(version: str) -> Result:
    here = ".".join(map(str, sys.version_info[:3]))
    if parse_version(here) < parse_version(str(version)):
        return "ok", None
    return "missing", f"Python {here} is not below {version}"


CHECKS: Dict[str, Callable[[Any], Result]] = {
    "module": module, "executable": executable, "group": group, "path": path,
    "netif_up": netif_up, "subnet": subnet, "same_subnet": same_subnet, "env": env,
    "library": library, "python_below": python_below,
}


def run_check(check: Mapping[str, Any]) -> Result:
    """Run one ``system[].check`` (already validated by the manifest loader)."""
    kind, arg = next(iter(check.items()))
    if kind == "any":
        notes = []
        unknown = False
        for sub in arg:
            status, note = run_check(sub)
            if status == "ok":
                return "ok", None
            unknown = unknown or status == "unknown"
            if note:
                notes.append(note)
        return ("unknown" if unknown else "missing"), "; ".join(notes) or None
    try:
        return CHECKS[kind](arg)
    except Exception as exc:  # noqa: BLE001 - a broken check is reported, not raised
        return "unknown", f"{kind} check failed: {type(exc).__name__}: {exc}"
