"""Install what :func:`hirobot.setup.plan.collect` found missing.

The only commands run are ``<this Python> -m pip install ...``, ``git clone`` /
``git fetch`` / ``git checkout`` into the clone directory, and the asset download
(:func:`hirobot.assets.fetch`). Never sudo, never a system file. Each runs through
:func:`run`, which tests patch.
"""

from __future__ import annotations

import importlib
import importlib.util
import os
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Callable, Dict, List, Optional

from hirobot.setup.items import Item, Target

Runner = Callable[[List[str]], subprocess.CompletedProcess]


def run(cmd: List[str]) -> subprocess.CompletedProcess:
    """Run ``cmd`` (no shell), its output passed through to stderr."""
    print("+ " + shlex.join(cmd), file=sys.stderr, flush=True)
    return subprocess.run(cmd, stdout=sys.stderr, stderr=subprocess.PIPE, text=True,
                          check=False)


def pip_command(reqs: List[str], editable: Optional[str] = None) -> List[str]:
    cmd = [sys.executable, "-m", "pip", "install"]
    return cmd + (["-e", editable] if editable else list(reqs))


def git_commands(url: str, commit: str, directory: str) -> List[List[str]]:
    """The commands that put ``url`` at ``commit`` in ``directory`` (clone, or fetch an old clone)."""
    if (Path(directory) / ".git").is_dir():
        return [["git", "-C", directory, "fetch", "--quiet", "origin"],
                ["git", "-C", directory, "checkout", "--quiet", commit]]
    return [["git", "clone", "--quiet", url, directory],
            ["git", "-C", directory, "checkout", "--quiet", commit]]


def item_commands(item: Item) -> List[List[str]]:
    """The commands an apply runs for ``item`` (none for a manual or blocked one)."""
    fix = item.fix
    if item.status != "missing" or not fix.get("auto") or fix.get("blocked_by"):
        return []
    if "pip" in fix:
        return [pip_command(fix.get("pip_all") or [fix["pip"]])]
    if "git" in fix:
        g = fix["git"]
        return git_commands(g["url"], g["commit"], g["dir"]) + [pip_command([], g["dir"])]
    if "asset" in fix:
        return [["hirobot", "assets", "fetch", fix["asset"]]]
    return []


def _ordered(items: List[Item]) -> List[Item]:
    """Packages before model downloads (the download needs huggingface_hub)."""
    return sorted(items, key=lambda it: "asset" in it.fix)


def plan_commands(target: Target) -> None:
    """Fill ``target.commands`` (what an apply would run), in item order, without repeats."""
    seen = set()
    for item in _ordered(target.items):
        for cmd in item_commands(item):
            if tuple(cmd) not in seen:
                seen.add(tuple(cmd))
                target.commands.append(cmd)


def _last_line(result: subprocess.CompletedProcess) -> str:
    text = (result.stderr or "").strip().splitlines()
    return text[-1] if text else f"exit status {result.returncode}"


def _present(item: Item) -> bool:
    module = item.extra.get("module") or item.name
    importlib.invalidate_caches()
    try:
        if importlib.util.find_spec(module) is not None:
            return True
    except (ImportError, ValueError):
        pass
    # An editable install is on sys.path only through a .pth file read at start-up:
    # ask a fresh interpreter (read-only: find_spec imports nothing but parents).
    probe = [sys.executable, "-c",
             "import importlib.util,sys; sys.exit(importlib.util.find_spec(sys.argv[1]) is None)",
             module]
    return subprocess.run(probe, capture_output=True, check=False).returncode == 0


def apply_items(targets: List[Target], runner: Optional[Runner] = None,
                fetch: Optional[Callable[[str], object]] = None) -> None:
    """Run each target's missing auto items in place; statuses become installed / failed."""
    runner = runner or run
    done: Dict[tuple, Item] = {}
    for t in targets:
        for item in _ordered(t.items):
            if item.status == "missing" and item.fix.get("blocked_by"):
                item.status = "blocked"
                continue
            cmds = item_commands(item)
            if not cmds:
                continue
            key = tuple(map(tuple, cmds))
            if key in done:
                item.status, item.error = done[key].status, done[key].error
                continue
            done[key] = item
            if "asset" in item.fix:
                _fetch_asset(item, fetch)
                continue
            if "git" in item.fix:
                Path(item.fix["git"]["dir"]).parent.mkdir(parents=True, exist_ok=True)
            for cmd in cmds:
                result = runner(cmd)
                if result.returncode != 0:
                    item.status, item.error = "failed", f"{' '.join(cmd[:4])}: {_last_line(result)}"
                    break
            else:
                item.status = "installed" if item.kind != "python" or _present(item) else "failed"
                if item.status == "failed":
                    item.error = f"installed, but {item.extra.get('module')} does not import"


def _fetch_asset(item: Item, fetch: Optional[Callable[[str], object]]) -> None:
    if fetch is None:
        from hirobot import assets

        fetch = assets.fetch
    print(f"+ hirobot assets fetch {item.fix['asset']}", file=sys.stderr, flush=True)
    try:
        fetch(item.fix["asset"])
    except Exception as exc:  # noqa: BLE001 - network, auth, disk: report, keep going
        item.status, item.error = "failed", f"{type(exc).__name__}: {exc}".splitlines()[0]
        return
    item.status = "downloaded" if os.path.exists(os.path.expanduser(item.name)) else "failed"
    if item.status == "failed":
        item.error = f"downloaded {item.fix['asset']}, but {item.name} is not there"
