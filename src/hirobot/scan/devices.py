"""Devices the drivers' manifests know how to recognise: USB IDs and network probes.

Each driver directory says in its ``manifest.yaml`` how to find its hardware
(``probe:``, see :mod:`hirobot.loading.sdk`):

* ``probe.usb``: vendor / product IDs, matched against ``/sys/bus/usb/devices``. Only
  sysfs is read; no device is opened.
* ``probe.network``: the directory has a ``probe.py`` with ``probe_host(host, timeout)``.
  It is called for every ``--host`` the user gives and for each ``hosts`` address of the
  manifest whose /24 one of this computer's network cards is on. A probe only connects
  and asks read-only questions (``drivers/body/ur/rtde/probe.py``: the dashboard's
  ``get robot model``; ``drivers/body/franka/droid/probe.py``: which ports answer).

Nothing here changes a setting or moves a robot. A failing probe is reported with
``status: "error"``; :func:`scan_devices` never raises.
"""

from __future__ import annotations

import importlib
import ipaddress
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

from hirobot.scan.host import _drivers_dir, _driver_names, _read, manifest_files

__all__ = ["usb_devices", "match_usb", "network_targets", "probe_network", "scan_devices",
           "probe_rules"]

USB_KEYS = ("bus_id", "vid", "pid", "manufacturer", "product", "serial", "ports")


# -- what the manifests say ---------------------------------------------------------------


def probe_rules(drivers_dir: Optional[Path] = None,
                notes: Optional[List[str]] = None) -> List[Dict[str, Any]]:
    """``{package, drivers, usb, network}`` for every manifest with a ``probe:`` section."""
    from hirobot.loading import sdk as sdk_mod

    notes = notes if notes is not None else []
    base = drivers_dir if drivers_dir is not None else _drivers_dir()
    out = []
    for path in manifest_files(base):
        package = ".".join(("hirobot", "drivers") + path.parent.relative_to(base).parts)
        try:
            probe = sdk_mod.load_manifest(package).probe
        except Exception as exc:  # noqa: BLE001 - one broken manifest must not hide the rest
            notes.append(f"{package}/manifest.yaml: {type(exc).__name__}: {exc}")
            continue
        if probe:
            out.append({"package": package, "drivers": _driver_names(path),
                        "usb": probe.get("usb", []), "network": probe.get("network")})
    return out


# -- USB ----------------------------------------------------------------------------------


def _ports(dev: Path) -> List[str]:
    """``/dev`` nodes of a USB device's interfaces: serial (``tty``) and video."""
    found = []
    for intf in sorted(dev.glob(f"{dev.name}:*")):
        found += [p.name for p in intf.glob("tty/tty*")]          # cdc_acm, ch343
        found += [p.name for p in intf.glob("tty[A-Z]*")]         # ftdi_sio, ch341
        found += [p.name for p in intf.glob("video4linux/video*")]
    return [f"/dev/{name}" for name in sorted(set(found))]


def usb_devices(root: str = "/") -> List[Dict[str, Any]]:
    """USB devices from ``<root>/sys/bus/usb/devices`` (hubs and interfaces skipped)."""
    base = Path(root, "sys/bus/usb/devices")
    out = []
    for dev in sorted(base.iterdir()) if base.is_dir() else []:
        vid, pid = _read(dev / "idVendor"), _read(dev / "idProduct")
        if not vid or not pid or _read(dev / "bDeviceClass") == "09":  # 09: a hub
            continue
        out.append({"bus_id": dev.name, "vid": vid.lower(), "pid": pid.lower(),
                    "manufacturer": _read(dev / "manufacturer"),
                    "product": _read(dev / "product"), "serial": _read(dev / "serial"),
                    "ports": _ports(dev)})
    return out


def match_usb(devices: Sequence[Dict[str, Any]],
              rules: Sequence[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Each USB device a manifest names, with what it is and which drivers use it.

    A rule with a ``pid`` beats a vendor-only rule. ``generic: true`` (a USB-serial chip
    many adapters use) makes the match a ``maybe``: the device could be anything with
    that chip.
    """
    out = []
    for dev in devices:
        best: Optional[Tuple[int, Dict[str, Any], Dict[str, Any]]] = None
        for rule in rules:
            for entry in rule["usb"]:
                if entry["vid"] != dev["vid"] or entry["pid"] not in (None, dev["pid"]):
                    continue
                rank = 1 if entry["pid"] else 0
                if best is None or rank > best[0]:
                    best = (rank, entry, {"drivers": list(rule["drivers"])})
                elif rank == best[0] and entry["what"] == best[1]["what"]:
                    best[2]["drivers"] += [d for d in rule["drivers"]
                                           if d not in best[2]["drivers"]]
        if best is None:
            continue
        _, entry, extra = best
        out.append({**dev, "what": entry["what"], "drivers": sorted(extra["drivers"]),
                    "match": "maybe" if entry["generic"] else "likely"})
    return out


# -- network ------------------------------------------------------------------------------


def _on_local_subnet(host: str, nics: Iterable[Dict[str, Any]]) -> bool:
    """Whether ``host`` is in the /24 of an address one of ``nics`` has."""
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False
    for nic in nics:
        for text in nic.get("ipv4") or []:
            try:
                if ip in ipaddress.ip_interface(text.split("/")[0] + "/24").network:
                    return True
            except ValueError:
                continue
    return False


def network_targets(rules: Sequence[Dict[str, Any]], hosts: Sequence[str],
                    nics: Sequence[Dict[str, Any]]) -> List[Tuple[Dict[str, Any], str]]:
    """``(rule, host)`` pairs to probe: every user host for every network rule, plus each
    rule's own ``hosts`` that sit on a local subnet."""
    out: List[Tuple[Dict[str, Any], str]] = []
    for rule in rules:
        if rule.get("network") is None:
            continue
        own = [h for h in rule["network"]["hosts"] if _on_local_subnet(h, nics)]
        for host in list(hosts) + own:
            if (rule, host) not in out:
                out.append((rule, host))
    return out


def probe_network(rule: Dict[str, Any], host: str, timeout: float,
                  importer: Callable[[str], Any] = importlib.import_module) -> Dict[str, Any]:
    """Run ``<package>.probe.probe_host(host, timeout)``; an exception becomes ``error``."""
    head = {"package": rule["package"], "drivers": list(rule["drivers"]), "host": host}
    try:
        result = importer(rule["package"] + ".probe").probe_host(host, timeout)
    except Exception as exc:  # noqa: BLE001 - a broken probe is reported, not raised
        return {**head, "status": "error", "error": f"{type(exc).__name__}: {exc}",
                "model": None, "details": {}, "candidates": [], "notes": []}
    return {**head, **result}


# -- together -----------------------------------------------------------------------------


def scan_devices(hosts: Sequence[str] = (), nics: Sequence[Dict[str, Any]] = (),
                 timeout: float = 1.0, root: str = "/",
                 drivers_dir: Optional[Path] = None) -> Dict[str, Any]:
    """The ``devices`` part of a scan report: ``{"usb": [...], "network": [...], "notes"}``."""
    notes: List[str] = []
    try:
        rules = probe_rules(drivers_dir, notes)
    except Exception as exc:  # noqa: BLE001
        notes.append(f"manifests: {type(exc).__name__}: {exc}")
        rules = []
    try:
        usb = match_usb(usb_devices(root), rules)
    except Exception as exc:  # noqa: BLE001
        notes.append(f"usb: {type(exc).__name__}: {exc}")
        usb = []
    network = [probe_network(rule, host, timeout)
               for rule, host in network_targets(rules, hosts, nics)]
    return {"usb": usb, "network": network, "notes": notes}
