"""What a config needs: its drivers' manifests, models and layers, as :class:`Item` lists.

Nothing here installs anything; :mod:`hirobot.setup.apply` does. Every probe of the
computer is read-only (:mod:`hirobot.setup.checks`, ``importlib.metadata``).
"""

from __future__ import annotations

import importlib.metadata
import importlib.util
import inspect
import os
import re
import string
import sys
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple

from hirobot.loading import sdk
from hirobot.setup import checks
from hirobot.setup.items import SCOPES, Item, Target, add

#: Where git clones go by default: ``<dir>/<repository name>``.
DEFAULT_SRC_DIR = "~/.local/share/hirobot/src"
#: Layer type -> the hiRobot extra it needs.
LAYER_EXTRAS = {"mink_ik": "ik"}
#: Layer types another package sets up (``hiwbc.setup.run``).
HIWBC_LAYERS = ("wbc",)
SIM_PACKAGE = "hirobot.drivers.sim.mujoco"


# ------------------------------------------------------------------ extras


def _norm(name: str) -> str:
    return re.sub(r"[-_.]+", "-", name).lower()


def _req_name(req: str) -> str:
    m = re.match(r"\s*([A-Za-z0-9][A-Za-z0-9._-]*)", req)
    return _norm(m.group(1)) if m else ""


def _source_pyproject() -> Optional[Path]:
    """hiRobot's own pyproject.toml when running from a source checkout (editable install)."""
    import hirobot

    path = Path(hirobot.__file__).resolve().parents[2] / "pyproject.toml"
    try:
        text = path.read_text(encoding="utf-8")
    except OSError:
        return None
    return path if re.search(r'^name\s*=\s*"hirobot"', text, re.M) else None


def _extras_from_pyproject(path: Path) -> Optional[Dict[str, List[str]]]:
    try:
        import tomllib
    except ImportError:  # pragma: no cover - py310
        try:
            import tomli as tomllib  # type: ignore[no-redef]
        except ImportError:
            return None
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    return {k: list(v) for k, v in data["project"]["optional-dependencies"].items()}


def _extras_from_metadata() -> Dict[str, List[str]]:
    out: Dict[str, List[str]] = {}
    try:
        reqs = importlib.metadata.requires("hirobot") or []
    except importlib.metadata.PackageNotFoundError:
        return out
    for req in reqs:
        m = re.search(r"""extra\s*==\s*["']([^"']+)["']""", req)
        if not m:
            continue
        body, _, marker = req.partition(";")
        marker = re.sub(r"""(\s*(and\s+)?extra\s*==\s*["'][^"']+["'])""", "", marker).strip()
        marker = re.sub(r"^and\s+|\s+and$", "", marker).strip()
        out.setdefault(m.group(1), []).append(body.strip() + (f"; {marker}" if marker else ""))
    return out


_EXTRAS: Optional[Dict[str, List[str]]] = None


def extras() -> Dict[str, List[str]]:
    """hiRobot's extras: name -> requirements (the source checkout's pyproject.toml first,
    so an editable install with stale metadata still sees new extras)."""
    global _EXTRAS
    if _EXTRAS is None:
        path = _source_pyproject()
        found = _extras_from_pyproject(path) if path is not None else None
        _EXTRAS = found if found is not None else _extras_from_metadata()
    return _EXTRAS


def marker_holds(req: str) -> Tuple[bool, Optional[str]]:
    """Whether ``req``'s environment marker holds here, and the marker text."""
    _, sep, marker = req.partition(";")
    marker = marker.strip()
    if not sep or not marker:
        return True, None
    try:
        from packaging.markers import Marker
    except ImportError:  # no packaging: let pip decide
        return True, marker
    try:
        return bool(Marker(marker).evaluate()), marker
    except Exception:  # noqa: BLE001 - an odd marker: let pip decide
        return True, marker


def extra_requirement(extra: str, distribution: str) -> List[str]:
    """The requirements of ``extra`` for ``distribution`` (all of them when none matches)."""
    reqs = extras().get(extra)
    if reqs is None:
        raise ValueError(f"hiRobot has no extra {extra!r} (known: {', '.join(sorted(extras()))})")
    own = [r for r in reqs if _req_name(r) == _norm(distribution)]
    return own or [r for r in reqs if not r.startswith("hirobot[")]


# ------------------------------------------------------------------ drivers


class _Keep(dict):
    def __missing__(self, key: str) -> str:
        return "{" + key + "}"


def fill(value: Any, params: Mapping[str, Any]) -> Any:
    """``value`` with ``{name}`` replaced by ``params[name]`` (unknown names kept)."""
    if isinstance(value, str):
        try:
            return string.Formatter().vformat(value, (), _Keep(
                {k: v for k, v in params.items() if v is not None}))
        except (ValueError, IndexError):
            return value
    if isinstance(value, Mapping):
        return {k: fill(v, params) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [fill(v, params) for v in value]
    return value


def _defaults(cls: Any) -> Dict[str, Any]:
    try:
        params = inspect.signature(cls.__init__).parameters
    except (TypeError, ValueError):
        return {}
    return {n: p.default for n, p in params.items()
            if p.default is not inspect.Parameter.empty}


def _manifest_of(cls: Any) -> Optional[sdk.Manifest]:
    package = cls.__module__.rpartition(".")[0]
    try:
        return sdk.load_manifest(package)
    except (FileNotFoundError, ModuleNotFoundError):
        return None  # an SDK-free driver (toy, robotiq_urcap)


def device_drivers(spec: Any, scope: str) -> List[Tuple[str, str, Any, Dict[str, Any]]]:
    """``(part, driver name, class, driver args)`` for each driver ``scope`` sets up.

    The real half takes each device's real driver: the one it is built with, or the one
    its own file names when the robot config overrides it (built-in robot configs build
    ``toy`` bodies; a local config names the real driver). Stand-in drivers a config
    really builds (``video_file``, ``mujoco``) are in both halves.
    """
    from hirobot.loading.tree import DeviceSpec
    from hirobot.scan.init_config import _device_driver, _driver_class

    out = []
    for part, dev in spec.root.walk():
        if not isinstance(dev, DeviceSpec):
            continue
        actual = dict(dev.driver or {})
        own = _device_driver(dev)
        for drv in ([actual] if actual.get("type") == own.get("type") else [actual, own]):
            name = drv.get("type")
            cls = _driver_class(dev.kind, name) if name else None
            if cls is None:
                continue
            simulated = bool(getattr(cls, "simulated", False))
            if not simulated and scope == "sim":
                continue
            if not simulated and drv is own and actual.get("type") and \
                    not getattr(_driver_class(dev.kind, actual["type"]), "simulated", True):
                continue  # the config builds another real driver: that one counts
            args = {**_defaults(cls), **{k: v for k, v in drv.items() if k != "type"}}
            out.append((part, name, cls, args))
    return out


def body_models(spec: Any) -> List[Tuple[str, str]]:
    """``(part, model file)`` of each body with a ``model:``."""
    from hirobot.loading.tree import DeviceSpec

    out = []
    for part, dev in spec.root.walk():
        if isinstance(dev, DeviceSpec) and dev.kind == "body":
            model = dev.fields.get("model") or {}
            path = model.get("mjcf") or model.get("urdf")
            if path:
                out.append((part, str(path)))
    return out


# ------------------------------------------------------------------ items


def _python_item(req: sdk.SdkRequirement, used_by: str, src_dir: Path) -> Item:
    kind = req.setup_kind
    item = Item("python", req.distribution, used_by=[used_by],
                extra={"module": req.module, "setup": kind,
                       **({"minimum": req.minimum} if req.minimum else {})})
    try:
        version = sdk.installed_version(req)
    except ImportError:
        item.status = "missing"
    else:
        item.extra["version"] = version
        if version is not None and req.minimum and \
                sdk.parse_version(version) < sdk.parse_version(req.minimum):
            item.status = "missing"
            item.note = f"found {version}, needs >= {req.minimum}"
    arg = req.setup.get(kind)
    if kind == "extra":
        reqs = extra_requirement(arg, req.distribution)
        item.extra["extra"] = arg
        _pip_fix(item, reqs)
    elif kind == "pip":
        _pip_fix(item, [arg])
    elif kind == "git":
        repo = arg["url"].rstrip("/").rsplit("/", 1)[-1].removesuffix(".git")
        item.fix = {"auto": True, "git": {"url": arg["url"], "commit": arg["commit"],
                                          "dir": str(src_dir / repo)}}
    else:
        item.fix = {"auto": False, "how": arg or req.install or ""}
    return item


def _pip_fix(item: Item, reqs: List[str]) -> None:
    usable = []
    for r in reqs:
        holds, marker = marker_holds(r)
        if holds:
            usable.append(r.partition(";")[0].strip() if marker else r)
        elif item.status == "missing":
            item.note = f"needs {marker}; this is Python {sys.version.split()[0]}"
    if usable:
        item.fix = {"auto": True, "pip": " ".join(usable)} if len(usable) == 1 else \
            {"auto": True, "pip": usable[0], "pip_all": usable}
    else:
        item.fix = {"auto": False, "how": f"not installable on this Python ({item.note})"}


def _system_item(req: sdk.SystemRequirement, params: Mapping[str, Any], used_by: str) -> Item:
    check = fill(req.check, params)
    status, note = checks.run_check(check)
    return Item("system", req.id, required=not req.optional, status=status, note=note,
                used_by=[used_by],
                fix={"auto": False, **({"how": fill(req.fix, params)} if req.fix else {})},
                extra={"what": fill(req.what, params), "check": check})


def _model_item(part: str, path: str) -> Item:
    from hirobot import assets

    item = Item("model", path, used_by=[part])
    if os.path.exists(os.path.expanduser(path)):
        return item
    item.status = "missing"
    name = assets.asset_of(path)
    if name is not None:
        item.fix = {"auto": True, "asset": name}
    else:
        item.fix = {"auto": False, "how": assets.fetch_hint(path)}
    return item


def _extra_items(extra: str, used_by: str, items: List[Item]) -> None:
    for r in extra_requirement(extra, ""):
        name = _req_name(r)
        req = sdk.SdkRequirement(distribution=name, module=name.replace("-", "_"),
                                 setup={"pip": r})
        item = _python_item(req, used_by, Path("."))
        item.extra.update({"setup": "extra", "extra": extra})
        add(items, item)


def collect(target: str, *, scope: Optional[str] = None,
            src_dir: Optional[str] = None) -> Target:
    """What config ``target`` (a built-in name or a YAML path) needs, checked read-only.

    ``scope``: ``real`` (the robot's SDKs, permissions, robot-side steps), ``sim`` (MuJoCo
    and the models) or ``all``. Default: ``sim`` for a config with a ``sim:`` section,
    else ``real``.

    Raises:
        ValueError: A bad scope, a config that does not load, an unknown extra.
        FileNotFoundError: No config called ``target``.
    """
    from hirobot.loading.config import resolve
    from hirobot.loading.tree import load_robot

    path = resolve(target)
    spec = load_robot(target)
    if scope is None:
        scope = "sim" if spec.sim is not None else "real"
    if scope not in SCOPES:
        raise ValueError(f"scope must be one of {SCOPES}, not {scope!r}")
    root = Path(os.path.expanduser(src_dir or DEFAULT_SRC_DIR))
    t = Target(target=str(target), path=str(path), scope=scope)
    items: List[Item] = []
    robot_lines: List[Item] = []

    for part, name, cls, args in device_drivers(spec, scope):
        manifest = _manifest_of(cls)
        if manifest is None:
            continue
        used_by = f"{part}: {name}"
        params = {k: v for k, v in args.items() if isinstance(v, (str, int, float))}
        system = [_system_item(s, params, used_by) for s in manifest.system]
        failed = {s.name for s in system if s.status == "missing"}
        for s in system:
            add(items, s)
        for req in manifest.sdk:
            item = _python_item(req, used_by, root)
            blocked = [n for n in req.needs if n in failed]
            if blocked and item.status == "missing":
                item.fix["blocked_by"] = blocked
            add(items, item)
        if not getattr(cls, "simulated", False):
            for line in manifest.robot:
                add(robot_lines, Item("robot", fill(line, params), required=False,
                                      status="external", used_by=[used_by]))

    if scope in ("sim", "all"):
        models = body_models(spec)
        if models:
            for req in sdk.load_manifest(SIM_PACKAGE).sdk:
                add(items, _python_item(req, "sim: mujoco", root))
        need_fetch = False
        for part, model in models:
            item = add(items, _model_item(part, model))
            need_fetch = need_fetch or bool(item.status == "missing" and item.fix.get("asset"))
        if need_fetch:
            _extra_items("assets", "hirobot assets fetch", items)

    for layer in spec.layers:
        kind = layer.get("type")
        if kind in LAYER_EXTRAS:
            _extra_items(LAYER_EXTRAS[kind], f"layer: {kind}", items)
        elif kind not in HIWBC_LAYERS:
            t.notes.append(f"layer {kind!r}: not set up by hirobot setup (its package's docs)")

    # Blocked items are not auto until their system check passes.
    t.items = items + robot_lines
    return t


def has_hiwbc_layer(target: Target) -> bool:
    from hirobot.loading.tree import load_robot

    return any(layer.get("type") in HIWBC_LAYERS for layer in load_robot(target.path).layers)


def hiwbc_module() -> Optional[Any]:
    """``hiwbc.setup`` if it is installed and has ``run``, else ``None`` (not imported otherwise)."""
    try:
        if importlib.util.find_spec("hiwbc") is None:
            return None
        mod = importlib.import_module("hiwbc.setup")
    except Exception:  # noqa: BLE001 - an old or broken hiwbc: report it, do not fail
        return None
    return mod if callable(getattr(mod, "run", None)) else None
