"""``hirobot setup``: install and check what a robot config needs on this computer.

Usage::

    hirobot setup unitree_g1                 # real G1: SDK, network, robot-side steps
    hirobot setup unitree_g1_mujoco          # simulated G1: mujoco and the model
    hirobot setup my_ur5e.yaml --check       # report only; exit 1 if something is missing
    hirobot setup so101 --dry-run --json     # what would run, as JSON

For each config it lists the vendor SDKs its drivers need (each driver's
``manifest.yaml``), the system checks (groups, udev rules, network, CAN), the steps on
the robot's side, and the simulation models. It then installs what it can into this
Python: hiRobot's extras and pip requirements, git clones at a fixed commit
(``pip install -e``), and the models (``hirobot assets fetch``). System settings are
only checked: what to run (often with sudo) is printed, never run. A config with a
``wbc`` layer hands that layer to ``hiwbc.setup.run`` when hiWBC is installed.

Exit status: 0 ready, 1 something required is missing (``--dry-run``: would still be
after the run), 2 bad arguments. :func:`run` returns the same report as ``--json``.
"""

from __future__ import annotations

import inspect
import json
import shlex
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence

from hirobot.setup.items import MODES, SCOPES, Item, Target

__all__ = ["run", "collect", "format_report", "main", "MODES", "SCOPES", "SCHEMA"]

#: Version of the report's JSON layout (``"schema"``); bumped when a field changes meaning.
SCHEMA = 1
#: ``tool`` in hiWBC's report; the ``by`` of its delegated entry when an older
#: hiWBC leaves ``tool`` out.
HIWBC_TOOL = "hiwbc.setup"


def collect(targets: Sequence[str], *, scope: Optional[str] = None,
            src_dir: Optional[str] = None) -> List[Target]:
    """What each config needs, checked read-only, with the commands an apply would run."""
    from hirobot.setup.apply import plan_commands
    from hirobot.setup.plan import collect as collect_one

    out = []
    for target in targets:
        t = collect_one(target, scope=scope, src_dir=src_dir)
        plan_commands(t)
        out.append(t)
    return out


def _hiwbc(t: Target, mode: str) -> Optional[Dict[str, Any]]:
    """hiWBC's report for ``t``'s ``wbc`` layer, or ``None`` (with a ``hiwbc`` item added)."""
    from hirobot.setup.plan import hiwbc_module

    mod = hiwbc_module()
    if mod is None:
        t.items.append(Item(
            "hiwbc", "hiwbc", status="missing", source="hiwbc",
            fix={"auto": False, "how": "the wbc layer needs hiWBC: pip install -e <clone of "
                 "https://github.com/humanoidintelligence/hiWBC>, then run "
                 f"python -m hiwbc.setup {t.target} (or hirobot setup again)"}))
        return None
    try:
        if _takes_for_hirobot(mod.run):
            return mod.run([t.path], mode=mode, for_hirobot=True)
        return _drop_hirobot_items(mod.run([t.path], mode=mode), mode)
    except Exception as exc:  # noqa: BLE001 - hiWBC's failure is reported, not raised
        t.items.append(Item("hiwbc", "hiwbc.setup", status="failed", source="hiwbc",
                            error=f"{type(exc).__name__}: {exc}".splitlines()[0]))
        return None


def _is_hirobot_item(it: Dict[str, Any]) -> bool:
    """An item of an older hiWBC report that is hiRobot's own job: the "run hirobot setup"
    pointer and the robot's MJCF (a tracker's optional ``mjcf`` stays). ``for_hirobot=True``
    leaves them out; without it we do."""
    return it.get("kind") == "hirobot" or (it.get("kind") == "model" and it.get("required", True))


def _takes_for_hirobot(fn: Callable) -> bool:
    try:
        return "for_hirobot" in inspect.signature(fn).parameters
    except (TypeError, ValueError):
        return False


def _sub_item_ready(it: Dict[str, Any], mode: str) -> bool:
    """hiWBC's rule for one item (``hiwbc.setup.Item.ready``)."""
    if not it.get("required", True) or it.get("status") in ("ok", "installed", "downloaded",
                                                            "external"):
        return True
    return mode == "dry_run" and it.get("status") == "missing" and bool(it.get("auto"))


def _drop_hirobot_items(sub: Dict[str, Any], mode: str) -> Dict[str, Any]:
    """An older hiWBC's report without the items hiRobot does itself; ``ready`` redone."""
    targets = []
    for st in sub.get("targets", []):
        items = [it for it in st.get("items", []) if not _is_hirobot_item(it)]
        targets.append({**st, "items": items,
                        "ready": all(_sub_item_ready(it, mode) for it in items)})
    return {**sub, "targets": targets, "ready": all(st["ready"] for st in targets)}


def hiwbc_commands(sub: Dict[str, Any]) -> List[List[str]]:
    """What hiWBC's apply would do, for the install question (hiWBC prints no ``commands``).

    A missing ``kind: python`` item it installs itself becomes ``python -m pip install``;
    a missing ``kind: file`` item with a ``url`` becomes ``download <url>``.
    """
    out: List[List[str]] = []
    for st in sub.get("targets", []):
        for it in st.get("items", []):
            if it.get("status") != "missing" or not it.get("auto"):
                continue
            if it.get("kind") == "python" and it.get("pip"):
                cmd = [sys.executable, "-m", "pip", "install", it["pip"]]
            elif it.get("kind") == "file" and it.get("url"):
                cmd = ["download", it["url"]]
            else:
                continue
            if cmd not in out:
                out.append(cmd)
    return out


def report(targets: List[Target], mode: str,
           delegated: Optional[Dict[int, Dict[str, Any]]] = None) -> Dict[str, Any]:
    """The JSON-able report (field names shared with hiWBC's setup; see the task doc)."""
    out = []
    for i, t in enumerate(targets):
        entry = t.to_json(mode)
        sub = (delegated or {}).get(i)
        if sub is not None:
            # ``by`` is the called tool's own ``tool`` value (shared report format).
            entry["delegated"] = [{"by": sub.get("tool") or HIWBC_TOOL, **sub}]
            entry["ready"] = entry["ready"] and bool(sub.get("ready"))
        out.append(entry)
    return {"tool": "hirobot setup", "schema": SCHEMA, "mode": mode,
            "ready": all(e["ready"] for e in out), "targets": out}


def run(targets: Sequence[str], *, mode: str = "apply", scope: Optional[str] = None,
        src_dir: Optional[str] = None, runner: Optional[Callable] = None,
        fetch: Optional[Callable[[str], object]] = None,
        confirm: Optional[Callable[[List[List[str]]], bool]] = None) -> Dict[str, Any]:
    """Check (and in ``"apply"`` mode install) what ``targets`` need; return the report.

    Args:
        targets: Config names or YAML paths.
        mode: ``"apply"``, ``"check"`` (change nothing) or ``"dry_run"`` (change nothing;
            ``ready`` says whether an apply would get there).
        scope: ``"real"``, ``"sim"`` or ``"all"``; default per config (``sim`` for a
            config with ``sim:``).
        src_dir: Where git clones go (default ``~/.local/share/hirobot/src``).
        runner, fetch: Run a command / fetch an asset (tests pass fakes).
        confirm: Called with the commands before an apply runs them; ``False`` turns the
            run into a check (``mode`` in the report says so).

    Raises:
        ValueError: A bad ``mode`` or ``scope``, a config that does not load.
        FileNotFoundError: No such config.
    """
    from hirobot.setup.apply import apply_items
    from hirobot.setup.plan import has_hiwbc_layer

    if mode not in MODES:
        raise ValueError(f"mode must be one of {MODES}, not {mode!r}")
    resolved = collect(targets, scope=scope, src_dir=src_dir)
    if mode == "apply":
        commands = [c for t in resolved for c in t.commands]
        if confirm is not None:
            # hiWBC's installs are asked about too, built from its dry run's items.
            for t in resolved:
                if has_hiwbc_layer(t):
                    sub = _hiwbc(Target(t.target, t.path, t.scope), "dry_run") or {}
                    commands += [c for c in hiwbc_commands(sub) if c not in commands]
        if commands and confirm is not None and not confirm(commands):
            mode = "check"
        else:
            apply_items(resolved, runner=runner, fetch=fetch)
    delegated = {i: sub for i, t in enumerate(resolved)
                 if has_hiwbc_layer(t) and (sub := _hiwbc(t, mode)) is not None}
    return report(resolved, mode, delegated)


# ------------------------------------------------------------------ text


_MARK = {"ok": "ok", "installed": "installed", "downloaded": "downloaded", "missing": "MISSING",
         "failed": "FAILED", "blocked": "BLOCKED", "external": "->", "unknown": "?"}
_TITLES = (("python", "Python packages"), ("model", "Simulation models"),
           ("system", "This computer (checked only; run the fixes yourself)"),
           ("hiwbc", "hiWBC"), ("robot", "On the robot's side (do these yourself)"))


def _item_line(it: Dict[str, Any]) -> List[str]:
    mark = _MARK.get(it["status"], it["status"])
    if not it["required"] and it["status"] not in ("ok", "external"):
        mark = mark.lower() + " (optional)"
    if it["kind"] == "robot":
        return [f"  [ ] {it['name']}"]
    label = it.get("what") if it["kind"] == "system" else it["name"]
    if it["kind"] == "python" and it.get("version"):
        label += f" {it['version']}"
    lines = [f"  {mark:<11} {label}"]
    detail = it.get("error") or it.get("note")
    if detail and it["status"] != "ok":
        lines.append(f"              {detail}")
    if it["status"] in ("missing", "failed", "blocked", "unknown"):
        if it.get("blocked_by"):
            lines.append(f"              waits for: {', '.join(it['blocked_by'])}")
        if it.get("how"):
            lines.append(f"              fix: {it['how']}")
        elif it.get("pip") and it["status"] != "missing":
            lines.append(f"              fix: pip install '{it['pip']}'")
    return lines


def format_report(rep: Dict[str, Any]) -> str:
    """The report as text for a terminal."""
    out = []
    for t in rep["targets"]:
        state = "ready" if t["ready"] else "NOT READY"
        out.append(f"{t['target']} ({t['scope']}): {state}")
        for kind, title in _TITLES:
            items = [it for it in t["items"] if it["kind"] == kind]
            if items:
                out.append(f" {title}:")
                for it in items:
                    out += _item_line(it)
        for sub in t.get("delegated", []):
            sub_state = "ready" if sub.get("ready") else "NOT READY"
            out.append(f" hiWBC (python -m hiwbc.setup): {sub_state}")
            for st in sub.get("targets", []):
                for it in st.get("items", []):
                    if it.get("status") != "ok":
                        out.append(f"  {_MARK.get(it.get('status'), it.get('status')):<11} "
                                   f"{it.get('kind')}: {it.get('name')}")
        if rep["mode"] == "dry_run" and t["commands"]:
            out.append(" Would run:")
            out += [f"  {shlex.join(c)}" for c in t["commands"]]
        out += [f" note: {n}" for n in t["notes"]]
    if rep["mode"] == "check" and any(t["commands"] for t in rep["targets"]):
        out.append("Run without --check to install what can be installed.")
    return "\n".join(out)


# ------------------------------------------------------------------ CLI


def add_arguments(parser: Any) -> None:
    parser.add_argument("targets", nargs="+", metavar="CONFIG",
                        help="robot config: a built-in name (unitree_g1, ur_ur5e_mujoco) "
                             "or a YAML path")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--check", action="store_true", help="only report; change nothing")
    group.add_argument("--dry-run", action="store_true",
                       help="report and list the commands an install would run; change nothing")
    parser.add_argument("--yes", "-y", action="store_true",
                        help="install without asking (needed when stdin is not a terminal)")
    parser.add_argument("--json", action="store_true", help="print the report as JSON only")
    parser.add_argument("--only", choices=("real", "sim"), default=None,
                        help="only the real robot's half or the simulation's (default: sim "
                             "for a config with a sim: section, else real)")
    parser.add_argument("--all", dest="all_scopes", action="store_true",
                        help="both halves: the real robot's SDKs and the simulation's")
    parser.add_argument("--src-dir", default=None,
                        help="where git clones go (default ~/.local/share/hirobot/src)")
    parser.add_argument("--init", metavar="FILE", default=None,
                        help="then write a local config with `hirobot init` (Unitree only) "
                             "and check it read-only")


def _ask(commands: List[List[str]]) -> bool:
    print("hirobot setup will run:", file=sys.stderr)
    for c in commands:
        print("  " + shlex.join(c), file=sys.stderr)
    try:
        answer = input("Run these? [y/N] ")
    except EOFError:
        return False
    return answer.strip().lower() in ("y", "yes")


def main_args(args: Any) -> int:
    mode = "check" if args.check else "dry_run" if args.dry_run else "apply"
    scope = "all" if args.all_scopes else args.only
    if args.all_scopes and args.only:
        print("error: --all and --only do not go together", file=sys.stderr)
        return 2
    confirm = None
    if mode == "apply" and not args.yes:
        if sys.stdin.isatty():
            confirm = _ask
        else:
            mode = "check"
            print("stdin is not a terminal and --yes is not given: only checking",
                  file=sys.stderr)
    try:
        rep = run(args.targets, mode=mode, scope=scope, src_dir=args.src_dir, confirm=confirm)
    except (ValueError, FileNotFoundError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    print(json.dumps(rep, indent=2) if args.json else format_report(rep))
    code = 0 if rep["ready"] else 1
    if args.init:
        if len(args.targets) != 1:
            print("error: --init takes one config", file=sys.stderr)
            return 2
        if rep["mode"] != "apply" or not rep["ready"]:
            print("not writing a local config: setup is not complete", file=sys.stderr)
            return code or 1
        from hirobot.scan.init_config import run_init

        return run_init(args.init, model=args.targets[0], yes=args.yes)
    return code


def main(argv: Optional[Sequence[str]] = None) -> int:
    import argparse

    parser = argparse.ArgumentParser(prog="hirobot setup", description=__doc__.split("\n")[0])
    add_arguments(parser)
    return main_args(parser.parse_args(argv))
