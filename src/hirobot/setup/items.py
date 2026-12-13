"""The report's building blocks: :class:`Item` (one thing a config needs) and :class:`Target`.

The JSON field names are shared with hiWBC's ``python -m hiwbc.setup --json`` (and the
other hi* repos that follow it). Change them in step with those.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

#: Item kinds. ``python``: a Python distribution (pip / git / manual). ``system``: a
#: read-only check of the computer. ``robot``: a step on the robot's side (never
#: checked). ``model``: a simulation model file. ``hiwbc``: hiWBC's own setup.
KINDS = ("python", "system", "robot", "model", "hiwbc")
#: Item statuses. ``ok``: present. ``missing``: not present. ``installed`` /
#: ``downloaded``: done by this run. ``failed``: this run tried and failed. ``blocked``:
#: not tried, a ``needs`` check failed. ``external``: someone else's step (robot side).
#: ``unknown``: the check could not tell.
STATUSES = ("ok", "missing", "installed", "downloaded", "failed", "blocked", "external",
            "unknown")
#: Statuses that do not keep a target from being ready.
READY = ("ok", "installed", "downloaded", "external", "unknown")
#: ``mode`` values: ``apply`` installs, ``check`` and ``dry_run`` change nothing.
MODES = ("apply", "check", "dry_run")
#: ``scope`` values: which half of a config to set up.
SCOPES = ("real", "sim", "all")


@dataclass
class Item:
    """One thing a target needs, and how to get it.

    ``fix`` keys (all optional): ``auto`` (``hirobot setup`` can do it), ``pip`` (one
    requirement), ``git`` (``{url, commit, dir}``), ``asset`` (a ``hirobot assets``
    name), ``how`` (text for a person), ``blocked_by`` (``system`` ids).
    """

    kind: str
    name: str
    required: bool = True
    status: str = "ok"
    fix: Dict[str, Any] = field(default_factory=dict)
    note: Optional[str] = None
    error: Optional[str] = None
    used_by: List[str] = field(default_factory=list)  # "<part>: <driver>"
    source: str = "hirobot"                             # or "hiwbc"
    extra: Dict[str, Any] = field(default_factory=dict)  # kind-specific fields

    def key(self) -> tuple:
        return self.kind, self.name, repr(self.extra.get("check")), self.fix.get("pip")

    def ready(self, mode: str) -> bool:
        if not self.required or self.status in READY:
            return True
        return (mode == "dry_run" and self.status == "missing" and bool(self.fix.get("auto"))
                and not self.fix.get("blocked_by"))

    def to_json(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"kind": self.kind, "name": self.name, "required": self.required,
                               "status": self.status, "source": self.source}
        if self.note:
            out["note"] = self.note
        if self.error:
            out["error"] = self.error
        if self.used_by:
            out["used_by"] = list(self.used_by)
        out.update(self.extra)
        out.update(self.fix)
        return out


@dataclass
class Target:
    """One config: what it needs (``items``) and the commands an apply runs."""

    target: str
    path: str
    scope: str
    items: List[Item] = field(default_factory=list)
    commands: List[List[str]] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)

    def ready(self, mode: str) -> bool:
        return all(it.ready(mode) for it in self.items)

    def to_json(self, mode: str) -> Dict[str, Any]:
        return {"target": self.target, "kind": "config", "path": self.path,
                "scope": self.scope, "ready": self.ready(mode),
                "items": [it.to_json() for it in self.items],
                "commands": [list(c) for c in self.commands], "notes": list(self.notes)}


def add(items: List[Item], item: Item) -> Item:
    """Append ``item`` unless an equal one is there; merge ``used_by`` and return the kept one."""
    for old in items:
        if old.key() == item.key():
            old.used_by += [u for u in item.used_by if u not in old.used_by]
            old.required = old.required or item.required
            return old
    items.append(item)
    return item
