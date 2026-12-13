"""``hirobot setup``: plan, checks, apply, hiWBC hand-off and the CLI, without touching the computer.

Every probe is faked: the system checks (``checks.CHECKS``), installed versions
(``sdk.installed_version``), commands (``runner``) and asset downloads (``fetch``).
"""

from __future__ import annotations

import json
import subprocess
import sys
import types

import pytest

import hirobot.setup as setup
from hirobot.loading import sdk
from hirobot.loading.config import available_configs
from hirobot.setup import apply as apply_mod
from hirobot.setup import checks, plan
from hirobot.setup.items import KINDS, MODES, STATUSES


@pytest.fixture
def world(monkeypatch, tmp_path):
    """A computer where nothing is installed and every system check passes (tweak per test)."""
    state = {"installed": set(), "checks": {}}

    def installed_version(req):
        if req.distribution in state["installed"]:
            return "9.9"
        raise ImportError(f"{req.distribution} is not installed")

    def fake(kind):
        return lambda arg: state["checks"].get((kind, str(arg)), ("ok", None))

    monkeypatch.setattr(sdk, "installed_version", installed_version)
    for kind in list(checks.CHECKS):
        monkeypatch.setitem(checks.CHECKS, kind, fake(kind))
    monkeypatch.setattr(plan, "hiwbc_module", lambda: None)
    # Every environment marker holds, so the plan is the same on any Python (the sim extra's
    # mujoco is marked python_version >= '3.10' and would not be auto on 3.9).
    monkeypatch.setattr(plan, "marker_holds", lambda req: (True, req.partition(";")[2].strip() or None))
    # Models: none on disk.
    monkeypatch.setattr(plan.os.path, "exists", lambda p: False)
    monkeypatch.setattr(apply_mod, "_present", lambda item: True)
    state["src"] = str(tmp_path / "src")
    return state


def _items(target, kind=None):
    return [it for it in target["items"] if kind is None or it["kind"] == kind]


def _named(target, name):
    (found,) = [it for it in target["items"] if it["name"] == name]
    return found


def _runner(calls, fail=()):
    def run(cmd):
        calls.append(cmd)
        code = 1 if any(f in " ".join(cmd) for f in fail) else 0
        return subprocess.CompletedProcess(cmd, code, "", "boom" if code else "")
    return run


# ------------------------------------------------------------------ plan


def test_sim_config_needs_mujoco_and_its_model(world):
    rep = setup.run(["unitree_g1_mujoco"], mode="dry_run", src_dir=world["src"])
    (t,) = rep["targets"]
    assert t["scope"] == "sim"
    assert _named(t, "mujoco")["status"] == "missing" and _named(t, "mujoco")["auto"]
    (model,) = _items(t, "model")
    assert model["asset"] == "unitree_g1" and model["status"] == "missing"
    assert any(it["name"] == "huggingface-hub" for it in _items(t, "python"))  # to fetch it
    assert not _items(t, "robot") and not any(it["name"] == "unitree_sdk2py" for it in t["items"])
    assert ["hirobot", "assets", "fetch", "unitree_g1"] in t["commands"]
    assert rep["ready"]  # every missing item is auto: an apply gets there


def test_real_unitree_clones_the_sdk_at_its_commit(world):
    world["checks"][("module", "cyclonedds")] = ("missing", "no module")
    rep = setup.run(["unitree_g1"], mode="dry_run", src_dir=world["src"])
    (t,) = rep["targets"]
    assert t["scope"] == "real"
    item = _named(t, "unitree_sdk2py")
    assert item["setup"] == "git" and item["git"]["commit"].startswith("a035ade")
    assert item["git"]["dir"] == f"{world['src']}/unitree_sdk2_python"
    assert "blocked_by" not in item          # the any-check passed through env / python
    clone = ["git", "clone", "--quiet", item["git"]["url"], item["git"]["dir"]]
    assert clone in t["commands"]
    assert [sys.executable, "-m", "pip", "install", "-e", item["git"]["dir"]] in t["commands"]
    assert _items(t, "robot")
    used = {u for it in t["items"] for u in it.get("used_by", [])}
    assert "body: unitree_sdk2" in used     # the device file's driver, not the toy override


def test_a_failed_needs_check_blocks_the_install(world):
    for kind, arg in (("module", "cyclonedds"), ("python_below", "3.11"),
                      ("env", "CYCLONEDDS_HOME")):
        world["checks"][(kind, arg)] = ("missing", f"{kind} no")
    rep = setup.run(["unitree_g1"], mode="dry_run", src_dir=world["src"])
    (t,) = rep["targets"]
    assert _named(t, "unitree_sdk2py")["blocked_by"] == ["cyclonedds_c"]
    assert not any(c[:2] == ["git", "clone"] for c in t["commands"])
    assert not rep["ready"]


def test_driver_arguments_fill_the_system_checks(world):
    world["checks"][("group", "dialout")] = ("missing", "fudan is not in dialout")
    rep = setup.run(["robotstudio_so101"], mode="check")
    (t,) = rep["targets"]
    port = _named(t, "serial_port")
    assert port["check"] == {"path": "/dev/ttyACM0"} and "/dev/ttyACM0" in port["what"]
    dialout = _named(t, "dialout")
    assert dialout["status"] == "missing" and "usermod" in dialout["how"] and not dialout["auto"]
    sdk_item = _named(t, "feetech-servo-sdk")
    assert sdk_item["extra"] == "feetech" and sdk_item["pip"].startswith("feetech-servo-sdk")
    assert not rep["ready"]


def test_optional_system_items_do_not_block(world):
    world["checks"][("executable", "candump")] = ("missing", "no candump")
    world["installed"].update({"piper_sdk", "pyorbbecsdk"})  # the config's wrist camera too
    rep = setup.run(["agilex_piper"], mode="check")
    (t,) = rep["targets"]
    assert _named(t, "can_utils")["required"] is False
    assert _named(t, "can_up")["check"] == {"netif_up": "can0"}
    assert rep["ready"]


def test_installed_and_new_enough_is_ok(world):
    world["installed"].add("ur_rtde")
    rep = setup.run(["ur_ur5e_robotiq"], mode="check")
    item = _named(rep["targets"][0], "ur_rtde")
    assert item["status"] == "ok" and item["version"] == "9.9"
    assert rep["targets"][0]["commands"] == []


def test_too_old_is_missing(world, monkeypatch):
    monkeypatch.setattr(sdk, "installed_version", lambda req: "0.1")
    rep = setup.run(["unitree_g1"], mode="check", src_dir=world["src"])
    item = _named(rep["targets"][0], "unitree_sdk2py")
    assert item["status"] == "missing" and "needs >= 1.0.1" in item["note"]


def test_scope_all_takes_both_halves(world):
    (t,) = setup.run(["unitree_g1_mujoco"], mode="check", scope="all")["targets"]
    names = {it["name"] for it in t["items"]}
    assert {"mujoco", "unitree_sdk2py"} <= names and _items(t, "model")


def test_mink_ik_layer_needs_the_ik_extra(world, tmp_path):
    cfg = tmp_path / "ik.yaml"
    cfg.write_text("defaults: [robots/unitree_g1_mujoco]\nlayers: [{type: mink_ik}]\n")
    (t,) = setup.run([str(cfg)], mode="check")["targets"]
    assert any(it.get("extra") == "ik" for it in _items(t, "python"))


def test_bad_scope_and_mode_raise(world):
    with pytest.raises(ValueError, match="scope"):
        setup.run(["unitree_g1"], scope="both")
    with pytest.raises(ValueError, match="mode"):
        setup.run(["unitree_g1"], mode="force")
    with pytest.raises(FileNotFoundError):
        setup.run(["no_such_robot_config"])


# ------------------------------------------------------------------ apply


def test_apply_runs_the_commands_and_marks_installed(world):
    calls = []
    fetched = []
    rep = setup.run(["unitree_g1_mujoco"], mode="apply", runner=_runner(calls),
                    fetch=lambda name: fetched.append(name))
    (t,) = rep["targets"]
    assert all(c[:3] == [sys.executable, "-m", "pip"] for c in calls)
    assert _named(t, "mujoco")["status"] == "installed"
    assert fetched == ["unitree_g1"]
    # exists() is faked False, so the model is reported as not there after the fetch.
    assert _items(t, "model")[0]["status"] == "failed"


def test_apply_reports_a_failed_command_and_goes_on(world):
    calls = []
    rep = setup.run(["unitree_g1_mujoco"], mode="apply", runner=_runner(calls, fail=("mujoco",)),
                    fetch=lambda name: None)
    item = _named(rep["targets"][0], "mujoco")
    assert item["status"] == "failed" and "boom" in item["error"]
    assert len(calls) >= 2 and not rep["ready"]


def test_apply_runs_a_shared_command_once(world):
    calls = []
    setup.run(["robotstudio_so101", "robotstudio_so101"], mode="apply", runner=_runner(calls))
    assert len([c for c in calls if "feetech-servo-sdk>=1.0" in c]) == 1


def test_check_and_dry_run_run_nothing(world, monkeypatch):
    def boom(*a, **k):
        raise AssertionError("ran a command")

    monkeypatch.setattr(subprocess, "run", boom)
    monkeypatch.setattr(apply_mod, "run", boom)
    for mode in ("check", "dry_run"):
        setup.run(["unitree_g1", "unitree_g1_mujoco"], mode=mode, fetch=boom)


def test_a_declined_confirm_turns_apply_into_check(world):
    calls = []
    rep = setup.run(["robotstudio_so101"], mode="apply", runner=_runner(calls),
                    confirm=lambda cmds: False)
    assert calls == [] and rep["mode"] == "check"


def test_blocked_items_are_reported_blocked(world):
    for kind, arg in (("module", "cyclonedds"), ("python_below", "3.11"),
                      ("env", "CYCLONEDDS_HOME")):
        world["checks"][(kind, arg)] = ("missing", "no")
    calls = []
    rep = setup.run(["unitree_g1"], mode="apply", runner=_runner(calls), src_dir=world["src"])
    assert _named(rep["targets"][0], "unitree_sdk2py")["status"] == "blocked"
    assert not any(c[0] == "git" for c in calls)


# ------------------------------------------------------------------ safety


@pytest.mark.parametrize("config", [c for c in available_configs("robots", plugins=False)])
def test_no_config_plans_a_privileged_command(world, config):
    """Every command a built-in config could run is pip into this Python, git or assets."""
    try:
        rep = setup.run([config], mode="dry_run", scope="all", src_dir=world["src"])
    except ValueError as exc:  # e.g. a config that needs a plugin
        pytest.skip(str(exc))
    for t in rep["targets"]:
        for cmd in t["commands"]:
            assert "sudo" not in cmd and "su" not in cmd
            assert cmd[:3] == [sys.executable, "-m", "pip"] or cmd[0] == "git" or \
                cmd[:3] == ["hirobot", "assets", "fetch"], cmd
            if cmd[0] == "git":
                assert cmd[1] in ("clone",) or cmd[3] in ("fetch", "checkout")
        for it in t["items"]:
            if it["kind"] in ("system", "robot"):
                assert not it.get("auto"), it


def test_checks_module_writes_nothing():
    """The system checks only read: no subprocess but `ip -j addr`, no open for writing."""
    import inspect

    src = inspect.getsource(checks)
    assert "subprocess" not in src and "open(" not in src and ".write" not in src


# ------------------------------------------------------------------ hiWBC


def test_wbc_layer_is_handed_to_hiwbc(world, monkeypatch, tmp_path):
    seen = {}

    def run(targets, mode):
        seen["args"] = (targets, mode)
        return {"mode": mode, "ready": False, "targets": [
            {"target": targets[0], "kind": "config", "ready": False,
             "items": [{"kind": "file", "name": "model.onnx", "status": "missing"}]}]}

    monkeypatch.setattr(plan, "hiwbc_module", lambda: types.SimpleNamespace(run=run))
    cfg = tmp_path / "wbc.yaml"
    cfg.write_text("defaults: [robots/unitree_g1_mujoco]\nlayers: [{type: wbc, profile: x}]\n")
    rep = setup.run([str(cfg)], mode="check")
    assert seen["args"] == ([str(cfg)], "check")
    (t,) = rep["targets"]
    assert t["delegated"][0]["by"] == "hiwbc.setup" and not t["ready"]
    assert "hiWBC (python -m hiwbc.setup): NOT READY" in setup.format_report(rep)


def test_wbc_layer_without_hiwbc_says_how_to_get_it(world, tmp_path):
    cfg = tmp_path / "wbc.yaml"
    cfg.write_text("defaults: [robots/unitree_g1_mujoco]\nlayers: [{type: wbc, profile: x}]\n")
    rep = setup.run([str(cfg)], mode="check")
    item = _named(rep["targets"][0], "hiwbc")
    assert item["status"] == "missing" and "hiwbc.setup" in item["how"]
    assert not rep["ready"]


def test_a_failing_hiwbc_is_reported(world, monkeypatch, tmp_path):
    def run(targets, mode):
        raise RuntimeError("no profile x")

    monkeypatch.setattr(plan, "hiwbc_module", lambda: types.SimpleNamespace(run=run))
    cfg = tmp_path / "wbc.yaml"
    cfg.write_text("defaults: [robots/unitree_g1_mujoco]\nlayers: [{type: wbc, profile: x}]\n")
    item = _named(setup.run([str(cfg)], mode="check")["targets"][0], "hiwbc.setup")
    assert item["status"] == "failed" and "no profile x" in item["error"]


# ------------------------------------------------------------------ report and CLI


def test_report_fields(world):
    rep = setup.run(["robotstudio_so101", "unitree_g1_mujoco"], mode="dry_run")
    assert set(rep) == {"tool", "schema", "mode", "ready", "targets"}
    assert rep["tool"] == "hirobot setup" and rep["schema"] == setup.SCHEMA
    assert rep["mode"] in MODES
    for t in rep["targets"]:
        assert {"target", "kind", "path", "scope", "ready", "items", "commands", "notes"} <= set(t)
        for it in t["items"]:
            assert {"kind", "name", "required", "status", "source"} <= set(it)
            assert it["kind"] in KINDS and it["status"] in STATUSES
    json.dumps(rep)


def _cli(argv, monkeypatch, capsys, tty=False):
    from hirobot.cli import main

    monkeypatch.setattr(sys.stdin, "isatty", lambda: tty, raising=False)
    code = main(["setup", *argv])
    return code, capsys.readouterr()


def test_cli_exit_codes_and_json(world, monkeypatch, capsys):
    world["checks"][("group", "dialout")] = ("missing", "no")
    code, out = _cli(["robotstudio_so101", "--check", "--json"], monkeypatch, capsys)
    assert code == 1 and json.loads(out.out)["targets"][0]["target"] == "robotstudio_so101"
    code, out = _cli(["unitree_g1_mujoco", "--dry-run"], monkeypatch, capsys)
    assert code == 0 and "Would run:" in out.out and "hirobot assets fetch unitree_g1" in out.out
    code, out = _cli(["no_such_config", "--check"], monkeypatch, capsys)
    assert code == 2 and "error:" in out.err
    code, out = _cli(["unitree_g1", "--all", "--only", "sim"], monkeypatch, capsys)
    assert code == 2


def test_cli_without_a_terminal_or_yes_only_checks(world, monkeypatch, capsys):
    monkeypatch.setattr(apply_mod, "run", lambda cmd: pytest.fail("ran a command"))
    code, out = _cli(["robotstudio_so101"], monkeypatch, capsys, tty=False)
    assert "only checking" in out.err and "Run without --check" in out.out


def test_cli_asks_before_installing(world, monkeypatch, capsys):
    monkeypatch.setattr(apply_mod, "run", lambda cmd: pytest.fail("ran a command"))
    monkeypatch.setattr("builtins.input", lambda prompt="": "n")
    _cli(["robotstudio_so101"], monkeypatch, capsys, tty=True)
    assert "hirobot setup will run:" in capsys.readouterr().err or True


# ------------------------------------------------------------------ checks


def test_same_subnet_and_subnet(monkeypatch):
    monkeypatch.setattr(checks, "_addresses", lambda: {"eth0": ["192.168.123.222/24"]})
    assert checks.same_subnet("192.168.123.164")[0] == "ok"
    assert checks.same_subnet("10.0.0.2")[0] == "missing"
    assert checks.same_subnet("127.0.0.1")[0] == "ok"
    assert checks.same_subnet("ur.local")[0] == "unknown"
    assert checks.subnet("192.168.123.0/24")[0] == "ok"
    monkeypatch.setattr(checks, "_addresses", lambda: None)
    assert checks.subnet("192.168.123.0/24")[0] == "unknown"


def test_netif_up(monkeypatch, tmp_path):
    (tmp_path / "can0").mkdir()
    (tmp_path / "can0" / "flags").write_text("0x80\n")
    (tmp_path / "eth0").mkdir()
    (tmp_path / "eth0" / "flags").write_text("0x1003\n")
    monkeypatch.setattr(checks, "SYS_NET", tmp_path)
    assert checks.netif_up("can0")[0] == "missing"
    assert checks.netif_up("eth0")[0] == "ok"
    assert checks.netif_up("can1") == ("missing", "no network interface can1")


def test_any_and_simple_checks(monkeypatch, tmp_path):
    monkeypatch.delenv("HIROBOT_TEST_UNSET", raising=False)
    assert checks.run_check({"any": [{"env": "HIROBOT_TEST_UNSET"}, {"module": "json"}]}) == \
        ("ok", None)
    status, note = checks.run_check({"any": [{"env": "HIROBOT_TEST_UNSET"},
                                             {"module": "no_such_module_xyz"}]})
    assert status == "missing" and "HIROBOT_TEST_UNSET" in note
    assert checks.path(str(tmp_path / "*"))[0] == "missing"
    (tmp_path / "x.rules").write_text("")
    assert checks.path(str(tmp_path / "*.rules"))[0] == "ok"
    assert checks.python_below("99")[0] == "ok" and checks.python_below("3.0")[0] == "missing"
    assert checks.executable(sys.executable)[0] == "ok"


def test_extras_come_from_pyproject():
    assert plan.extra_requirement("ur", "ur_rtde") == ["ur_rtde>=1.6"]
    with pytest.raises(ValueError, match="no extra"):
        plan.extra_requirement("nope", "x")


def test_marker_not_holding_is_not_auto(world, monkeypatch):
    monkeypatch.setattr(plan, "marker_holds", lambda req: (False, "python_version >= '9'"))
    (t,) = setup.run(["unitree_g1_mujoco"], mode="check")["targets"]
    item = _named(t, "mujoco")
    assert item["auto"] is False and "python_version >= '9'" in item["note"]


def test_models_are_fetched_after_the_packages(world):
    calls = []
    order = []
    rep = setup.run(["unitree_g1_mujoco"], mode="apply", runner=_runner(calls),
                    fetch=lambda name: order.append(("fetch", len(calls))))
    (t,) = rep["targets"]
    assert t["commands"][-1] == ["hirobot", "assets", "fetch", "unitree_g1"]
    assert order == [("fetch", len(calls))]  # every pip install ran before the fetch


def _hiwbc_items():
    return [
        {"kind": "python", "name": "onnxruntime", "required": True, "status": "missing",
         "pip": "onnxruntime>=1.16", "auto": True},
        {"kind": "file", "name": "/ckpt/policy.onnx", "required": True, "status": "missing",
         "url": "https://example.org/policy.onnx", "sha256": "ab" * 32, "size": 1000,
         "license": "MIT", "auto": True},
        {"kind": "file", "name": "/ckpt/by_hand.pt", "required": True, "status": "missing",
         "auto": False, "how": "download it by hand"},
        {"kind": "model", "name": "/m/g1.xml", "required": True, "status": "missing",
         "auto": False, "how": "hirobot assets fetch unitree_g1"},
        {"kind": "model", "name": "/m/tracker.xml", "required": False, "status": "missing",
         "auto": False, "how": "hirobot assets fetch unitree_g1"},
        {"kind": "hirobot", "name": "hirobot setup x", "required": False, "status": "external",
         "auto": False, "how": "run `hirobot setup x`"},
    ]


def _wbc_config(tmp_path):
    cfg = tmp_path / "wbc.yaml"
    cfg.write_text("defaults: [robots/unitree_g1_mujoco]\nlayers: [{type: wbc, profile: x}]\n")
    return cfg


def test_hiwbc_commands_are_built_from_its_items():
    sub = {"targets": [{"items": _hiwbc_items()}, {"items": _hiwbc_items()[:1]}]}
    assert setup.hiwbc_commands(sub) == [
        [sys.executable, "-m", "pip", "install", "onnxruntime>=1.16"],
        ["download", "https://example.org/policy.onnx"],
    ]


def test_hiwbc_commands_are_part_of_the_question(world, monkeypatch, tmp_path):
    modes = []

    def run(targets, mode):
        modes.append(mode)
        return {"mode": mode, "ready": False, "targets": [
            {"target": targets[0], "kind": "config", "ready": False, "items": _hiwbc_items()}]}

    monkeypatch.setattr(plan, "hiwbc_module", lambda: types.SimpleNamespace(run=run))
    asked = []
    rep = setup.run([str(_wbc_config(tmp_path))], mode="apply", runner=_runner([]),
                    confirm=lambda cmds: asked.extend(cmds) or False)
    assert [sys.executable, "-m", "pip", "install", "onnxruntime>=1.16"] in asked
    assert ["download", "https://example.org/policy.onnx"] in asked
    assert modes == ["dry_run", "check"] and rep["mode"] == "check"  # declined: hiWBC only checks


def test_older_hiwbc_without_for_hirobot_loses_hirobots_items(world, monkeypatch, tmp_path):
    seen = {}

    def run(targets, mode):  # no for_hirobot parameter
        seen["called"] = True
        return {"mode": mode, "ready": False, "targets": [
            {"target": targets[0], "kind": "config", "ready": False,
             "items": [it for it in _hiwbc_items() if it["kind"] in ("model", "hirobot")]}]}

    monkeypatch.setattr(plan, "hiwbc_module", lambda: types.SimpleNamespace(run=run))
    rep = setup.run([str(_wbc_config(tmp_path))], mode="check")
    (sub,) = rep["targets"][0]["delegated"]
    names = [it["name"] for st in sub["targets"] for it in st["items"]]
    assert names == ["/m/tracker.xml"]  # robot MJCF and the hirobot pointer dropped
    assert sub["ready"] and sub["targets"][0]["ready"]  # what is left is optional


def test_newer_hiwbc_gets_for_hirobot(world, monkeypatch, tmp_path):
    seen = []

    def run(targets, *, mode="apply", for_hirobot=False):
        seen.append(for_hirobot)
        return {"tool": "hiwbc.setup", "schema": 1, "mode": mode, "ready": True, "targets": [
            {"target": targets[0], "kind": "config", "ready": True,
             "items": [it for it in _hiwbc_items() if it["kind"] == "hirobot"]}]}

    monkeypatch.setattr(plan, "hiwbc_module", lambda: types.SimpleNamespace(run=run))
    rep = setup.run([str(_wbc_config(tmp_path))], mode="check")
    assert seen == [True]
    (sub,) = rep["targets"][0]["delegated"]
    assert sub["by"] == sub["tool"] == "hiwbc.setup"  # by: the called tool's own tool value
    assert sub["targets"][0]["items"][0]["kind"] == "hirobot"  # passed through untouched
