"""Vendor SDK requirements, read from each driver directory's ``manifest.yaml``.

Every SDK directory under :mod:`hirobot.drivers` (``drivers/body/unitree/sdk2/``,
``drivers/end_effector/unitree/sdk2_handcmd/``, ...) ships a ``manifest.yaml`` next to
its driver::

    sdk:
      - distribution: unitree_sdk2py   # name pip / importlib.metadata knows it by
        module: unitree_sdk2py         # top-level import name (default: distribution)
        minimum: "1.0.1"               # older versions are refused
        install: pip install -e <clone of unitree_sdk2_python>
    verified:                          # one entry per model x SDK version run on hardware
      - model: Unitree G1 (29 DoF)
        sdk: {unitree_sdk2py: "1.0.1 (a035ade)"}
        date: 2026-11-04
    maintainers: []

A driver calls :func:`require_sdk` with its own package at the start of
``connect()``. It raises :class:`ImportError` when an SDK is missing or older
than ``minimum``, and warns (once per process) when the installed version is
newer than every version in ``verified``: newer SDKs usually work, but nobody
has run that combination on hardware. Behavior that differs between SDK builds
is detected in the driver by checking for the feature itself, not by comparing
versions: two builds of ``unitree_sdk2py`` both report 1.0.1.

**What ``hirobot setup`` reads** (:mod:`hirobot.setup`). Each ``sdk`` entry may say how
to install it with ``setup:``, exactly one of::

    setup: {extra: ur}                       # hiRobot's extra; its requirements are installed
    setup: {pip: "websockets>=13.0"}         # one pip requirement
    setup: {git: {url: https://..., commit: a035ade}}   # clone, check out, pip install -e
    setup: {manual: "comes with the ZED SDK"}           # only checked, never installed

plus ``needs: [<system id>, ...]``: the entry is not installed while one of those
checks fails. An entry without ``setup:`` is ``manual`` with ``install`` as the text.
``system:`` lists what the computer needs besides Python packages (a group, a udev
rule, a network address); each item is checked and its ``fix`` printed, never run::

    system:
      - id: dialout
        what: access to the serial port
        check: {group: dialout}              # or {any: [check, check, ...]}
        fix: sudo usermod -aG dialout $USER  # then log out and in
        optional: false                      # true: report only, not a failure

``robot:`` is a list of things to do on the robot's side (one line each), printed as a
checklist. ``{port}``, ``{ip}`` and the like in ``check``, ``fix`` and ``robot`` are the
device's driver arguments. The check kinds are in :data:`CHECK_KINDS`.

**What ``hirobot scan`` reads** (:mod:`hirobot.scan.devices`). ``probe:`` says how to
recognise the hardware, read-only::

    probe:
      usb:                                   # matched against /sys/bus/usb/devices
        - {vid: "8086", pid: "0b3a", what: Intel RealSense D435i}
        - {vid: "0403", pid: "6014", what: FTDI FT232H (the U2D2's chip), generic: true}
      network:                               # this directory has probe.py: probe_host()
        hosts: ["172.16.0.2"]                # also tried when a NIC is on its subnet

``pid`` left out matches every product of the vendor. ``generic: true`` marks a chip other
adapters use too (reported as a maybe).
"""

from __future__ import annotations

import functools
import importlib.metadata
import importlib.resources
import importlib.util
import logging
import re
import sys
import warnings
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Tuple

import yaml

logger = logging.getLogger(__name__)

MANIFEST = "manifest.yaml"


#: Keys of the ``manifest.yaml`` top level and of its ``sdk`` / ``system`` entries.
MANIFEST_KEYS = ("sdk", "system", "robot", "probe", "verified", "maintainers")
#: Keys of ``probe:`` (read by :mod:`hirobot.scan.devices`), its ``usb`` entries and ``network``.
PROBE_KEYS = ("usb", "network")
PROBE_USB_KEYS = ("vid", "pid", "what", "generic")
PROBE_NETWORK_KEYS = ("hosts",)
_HEX4 = re.compile(r"^[0-9a-f]{4}$")
SDK_KEYS = ("distribution", "module", "minimum", "install", "setup", "needs")
SYSTEM_KEYS = ("id", "what", "check", "fix", "optional")
#: ``setup:`` kinds; exactly one per entry.
SETUP_KINDS = ("extra", "pip", "git", "manual")
#: ``system[].check`` kinds (:mod:`hirobot.setup.checks` runs them; all read-only).
CHECK_KINDS = ("module", "executable", "group", "path", "netif_up", "subnet", "same_subnet",
               "env", "library", "python_below", "any")


@dataclass(frozen=True)
class SdkRequirement:
    """One SDK a driver needs.

    Attributes:
        setup: How ``hirobot setup`` installs it: ``{kind: value}`` with ``kind`` one of
            :data:`SETUP_KINDS` (``{"manual": install}`` when the manifest says nothing).
        needs: ``system`` ids that must pass before it is installed.
    """

    distribution: str
    module: str
    minimum: Optional[str] = None
    install: Optional[str] = None
    setup: Dict[str, Any] = field(default_factory=dict, compare=False)
    needs: Tuple[str, ...] = ()

    @property
    def setup_kind(self) -> str:
        return next(iter(self.setup), "manual")


@dataclass(frozen=True)
class SystemRequirement:
    """Something the computer needs besides a Python package (``system:`` entry)."""

    id: str
    what: str
    check: Dict[str, Any] = field(compare=False)
    fix: Optional[str] = None
    optional: bool = False


@dataclass(frozen=True)
class Manifest:
    """A driver directory's ``manifest.yaml``."""

    package: str
    sdk: Tuple[SdkRequirement, ...] = ()
    verified: Tuple[Dict[str, Any], ...] = ()
    maintainers: Tuple[str, ...] = ()
    system: Tuple[SystemRequirement, ...] = ()
    robot: Tuple[str, ...] = ()
    probe: Dict[str, Any] = field(default_factory=dict, compare=False)
    raw: Dict[str, Any] = field(default_factory=dict, compare=False, repr=False)

    def tested_versions(self, distribution: str) -> List[str]:
        """Versions of ``distribution`` named in ``verified`` (the leading version token)."""
        out = []
        for entry in self.verified:
            v = (entry.get("sdk") or {}).get(distribution)
            if v:
                out.append(str(v).split()[0])
        return out


@functools.lru_cache(maxsize=None)
def load_manifest(package: str) -> Manifest:
    """Read and validate ``manifest.yaml`` from a driver package (e.g. ``__package__``)."""
    text = importlib.resources.files(package).joinpath(MANIFEST).read_text()
    return parse_manifest(package, yaml.safe_load(text) or {})


def _unknown(where: str, data: Mapping[str, Any], known: Tuple[str, ...]) -> None:
    extra = sorted(set(data) - set(known))
    if extra:
        raise ValueError(f"{where}: unknown key(s) {extra}; it takes {list(known)}")


def _setup(where: str, item: Mapping[str, Any]) -> Dict[str, Any]:
    value = item.get("setup")
    if value is None:
        return {"manual": item.get("install") or ""}
    if not isinstance(value, Mapping) or len(value) != 1 or next(iter(value)) not in SETUP_KINDS:
        raise ValueError(f"{where}: setup must be exactly one of {list(SETUP_KINDS)}, "
                         f"got {value!r}")
    kind, arg = next(iter(value.items()))
    if kind == "git":
        if not isinstance(arg, Mapping) or not arg.get("url") or not arg.get("commit"):
            raise ValueError(f"{where}: setup.git needs url and commit (a fixed commit)")
        _unknown(f"{where} setup.git", arg, ("url", "commit"))
        return {"git": {"url": str(arg["url"]), "commit": str(arg["commit"])}}
    if not isinstance(arg, str) or not arg:
        raise ValueError(f"{where}: setup.{kind} must be a non-empty string, got {arg!r}")
    return {kind: arg}


def check_check(where: str, check: Any) -> None:
    """Raise ``ValueError`` unless ``check`` is one known ``system[].check``."""
    if not isinstance(check, Mapping) or len(check) != 1 or next(iter(check)) not in CHECK_KINDS:
        raise ValueError(f"{where}: check must be exactly one of {list(CHECK_KINDS)}, "
                         f"got {check!r}")
    kind, arg = next(iter(check.items()))
    if kind == "any":
        if not isinstance(arg, (list, tuple)) or not arg:
            raise ValueError(f"{where}: check.any must be a non-empty list of checks")
        for i, sub in enumerate(arg):
            check_check(f"{where} any[{i}]", sub)
    elif not isinstance(arg, (str, int, float)) or isinstance(arg, bool) or arg == "":
        raise ValueError(f"{where}: check.{kind} takes one value, got {arg!r}")


def parse_manifest(package: str, data: Mapping[str, Any]) -> Manifest:
    """Validate a manifest's data (``yaml.safe_load`` of the file) and return it.

    Raises:
        ValueError: An unknown key, a ``setup`` or ``check`` that is not exactly one
            known kind, or a ``needs`` naming no ``system`` id. The message names the file.
    """
    where = f"{package}/{MANIFEST}"
    if not isinstance(data, Mapping):
        raise ValueError(f"{where}: must be a mapping")
    _unknown(where, data, MANIFEST_KEYS)
    system = []
    for i, item in enumerate(data.get("system") or []):
        w = f"{where} system[{i}]"
        if not isinstance(item, Mapping) or not item.get("id") or not item.get("what"):
            raise ValueError(f"{w}: needs id and what")
        _unknown(w, item, SYSTEM_KEYS)
        check_check(w, item.get("check"))
        system.append(SystemRequirement(id=str(item["id"]), what=str(item["what"]),
                                        check=dict(item["check"]), fix=item.get("fix"),
                                        optional=bool(item.get("optional", False))))
    ids = [s.id for s in system]
    if len(set(ids)) != len(ids):
        raise ValueError(f"{where}: two system entries share an id ({ids})")
    reqs = []
    for i, item in enumerate(data.get("sdk") or []):
        w = f"{where} sdk[{i}]"
        if not isinstance(item, Mapping) or "distribution" not in item:
            raise ValueError(f"{where}: every sdk entry needs a 'distribution'")
        _unknown(w, item, SDK_KEYS)
        needs = tuple(str(n) for n in item.get("needs") or ())
        missing = [n for n in needs if n not in ids]
        if missing:
            raise ValueError(f"{w}: needs {missing}, which no system entry has as its id")
        reqs.append(SdkRequirement(
            distribution=item["distribution"],
            module=item.get("module", item["distribution"]),
            minimum=None if item.get("minimum") is None else str(item["minimum"]),
            install=item.get("install"),
            setup=_setup(w, item),
            needs=needs,
        ))
    robot = data.get("robot") or []
    if not isinstance(robot, list) or not all(isinstance(r, str) and r for r in robot):
        raise ValueError(f"{where}: robot must be a list of lines")
    return Manifest(package=package, sdk=tuple(reqs),
                    verified=tuple(data.get("verified") or ()),
                    maintainers=tuple(data.get("maintainers") or ()),
                    system=tuple(system), robot=tuple(robot),
                    probe=_probe(where, data.get("probe")), raw=dict(data))


def _probe(where: str, value: Any) -> Dict[str, Any]:
    """Validate ``probe:``; return ``{"usb": [...], "network": {...}}`` (keys only when given)."""
    if value is None:
        return {}
    w = f"{where} probe"
    if not isinstance(value, Mapping):
        raise ValueError(f"{w}: must be a mapping")
    _unknown(w, value, PROBE_KEYS)
    out: Dict[str, Any] = {}
    if "usb" in value:
        if not isinstance(value["usb"], list) or not value["usb"]:
            raise ValueError(f"{w}.usb: must be a non-empty list")
        out["usb"] = []
        for i, entry in enumerate(value["usb"]):
            wi = f"{w}.usb[{i}]"
            if not isinstance(entry, Mapping) or not entry.get("vid") or not entry.get("what"):
                raise ValueError(f"{wi}: needs vid and what")
            _unknown(wi, entry, PROBE_USB_KEYS)
            ids = {k: entry.get(k) for k in ("vid", "pid") if entry.get(k) is not None}
            for k, v in ids.items():
                # Unquoted 0403 is the YAML integer 259, and 8086 loses nothing only by luck.
                if not isinstance(v, str) or not _HEX4.match(v):
                    raise ValueError(f"{wi}: {k} must be a quoted 4-digit lower-case hex "
                                     f"string, got {v!r}")
            out["usb"].append({"vid": ids["vid"], "pid": ids.get("pid"),
                               "what": str(entry["what"]),
                               "generic": bool(entry.get("generic", False))})
    if "network" in value:
        net = value["network"] or {}
        if not isinstance(net, Mapping):
            raise ValueError(f"{w}.network: must be a mapping")
        _unknown(f"{w}.network", net, PROBE_NETWORK_KEYS)
        hosts = net.get("hosts") or []
        if not isinstance(hosts, list) or not all(isinstance(h, str) and h for h in hosts):
            raise ValueError(f"{w}.network.hosts: must be a list of addresses")
        out["network"] = {"hosts": list(hosts)}
    return out


def parse_version(text: str) -> Tuple:
    """A sortable key for a version string (PEP 440 via ``packaging`` when installed)."""
    try:
        from packaging.version import InvalidVersion, Version
    except ImportError:  # pragma: no cover - packaging is nearly always present
        Version = None
    if Version is not None:
        try:
            return (0, Version(text))
        except InvalidVersion:
            pass
    # Fallback: the leading dotted release numbers ("1.0.1rc2" -> (1, 0, 1)).
    m = re.match(r"\d+(\.\d+)*", text.strip())
    return (1, tuple(int(p) for p in m.group(0).split("."))) if m else (2, text)


def installed_version(req: SdkRequirement) -> Optional[str]:
    """The installed version of ``req``, or ``None`` if it cannot be told.

    Raises:
        ImportError: If the SDK is not installed at all.
    """
    try:
        return importlib.metadata.version(req.distribution)
    except importlib.metadata.PackageNotFoundError:
        pass
    # Importable without package metadata (a bare source checkout on sys.path,
    # or a stand-in module in tests): present, version unknown.
    if req.module in sys.modules:
        return None
    try:
        found = importlib.util.find_spec(req.module) is not None
    except (ImportError, ValueError):
        found = False
    if found:
        return None
    hint = f" Install it: {req.install}" if req.install else ""
    raise ImportError(f"{req.distribution} is not installed.{hint}")


_warned: set = set()


def require_sdk(package: str, who: Optional[str] = None) -> Dict[str, Optional[str]]:
    """Check the SDKs a driver package's manifest lists; return ``{distribution: version}``.

    Args:
        package: The driver's package, normally ``__package__``.
        who: Name used in messages (default: ``package``).

    Raises:
        ImportError: An SDK is missing, or older than its ``minimum``.
    """
    manifest = load_manifest(package)
    who = who or package
    found: Dict[str, Optional[str]] = {}
    for req in manifest.sdk:
        try:
            version = installed_version(req)
        except ImportError as exc:
            raise ImportError(f"{who}: {exc}") from None
        found[req.distribution] = version
        if version is None:
            key = (package, req.distribution, "unknown")
            if key not in _warned:
                _warned.add(key)
                logger.info("%s: %s version unknown (no package metadata); not checked",
                            who, req.distribution)
            continue
        if req.minimum and parse_version(version) < parse_version(req.minimum):
            hint = f" Install a newer one: {req.install}" if req.install else ""
            raise ImportError(
                f"{who} needs {req.distribution} >= {req.minimum}, found {version}.{hint}")
        tested = manifest.tested_versions(req.distribution)
        if tested and parse_version(version) > max(parse_version(t) for t in tested):
            key = (package, req.distribution, version)
            if key not in _warned:
                _warned.add(key)
                warnings.warn(
                    f"{who}: {req.distribution} {version} is newer than any version run on "
                    f"hardware ({', '.join(sorted(set(tested)))}). It may work; if it does, "
                    f"add a 'verified' entry to {package.replace('.', '/')}/{MANIFEST}.",
                    stacklevel=2)
    return found
