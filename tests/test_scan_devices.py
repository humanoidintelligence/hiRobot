"""hirobot.scan.devices: USB matching on a fake sysfs, network probe dispatch, the report."""

from __future__ import annotations

import json
import types
from pathlib import Path

import pytest

import hirobot.scan as scan_mod
from hirobot.scan import devices as dev_mod

DEVICE_KEYS = set(dev_mod.USB_KEYS) | {"what", "drivers", "match"}
NETWORK_KEYS = {"package", "drivers", "host", "status", "error", "model", "details",
                "candidates", "notes"}


def _usb(root: Path, bus_id: str, vid: str, pid: str, cls: str = "00", product=None,
         serial=None, tty=None, tty_style="class", video=None) -> None:
    d = root / "sys/bus/usb/devices" / bus_id
    d.mkdir(parents=True)
    for name, value in (("idVendor", vid), ("idProduct", pid), ("bDeviceClass", cls),
                        ("product", product), ("serial", serial)):
        if value is not None:
            (d / name).write_text(value + "\n")
    intf = d / f"{bus_id}:1.0"
    intf.mkdir()
    if tty and tty_style == "class":   # cdc_acm / ch343: <intf>/tty/ttyACM0
        (intf / "tty" / tty).mkdir(parents=True)
    elif tty:                          # ftdi_sio / ch341: <intf>/ttyUSB0
        (intf / tty).mkdir()
    if video:
        (intf / "video4linux" / video).mkdir(parents=True)


RULES = [
    {"package": "p.realsense", "drivers": ["intel_realsense"], "network": None,
     "usb": [{"vid": "8086", "pid": "0b3a", "what": "D435i", "generic": False}]},
    {"package": "p.orbbec", "drivers": ["orbbec"], "network": None,
     "usb": [{"vid": "2bc5", "pid": None, "what": "Orbbec camera", "generic": False}]},
    {"package": "p.feetech", "drivers": ["feetech_sts"], "network": None,
     "usb": [{"vid": "1a86", "pid": "55d3", "what": "CH343", "generic": True}]},
    {"package": "p.ur", "drivers": ["ur_rtde"], "usb": [], "network": {"hosts": []}},
    {"package": "p.franka", "drivers": ["franka_droid"], "usb": [],
     "network": {"hosts": ["172.16.0.2"]}},
]


def test_usb_devices_read_sysfs_and_skip_hubs(tmp_path):
    _usb(tmp_path, "usb1", "1d6b", "0002", cls="09")                 # root hub
    _usb(tmp_path, "1-2", "05E3", "0610", cls="09")                  # external hub
    _usb(tmp_path, "1-3", "8086", "0B3A", product="Intel(R) RealSense(TM) Depth Camera 435i",
         serial="123456", video="video0")
    _usb(tmp_path, "1-4", "1a86", "55d3", tty="ttyACM0")
    _usb(tmp_path, "1-5", "0403", "6014", tty="ttyUSB1", tty_style="direct")
    (tmp_path / "sys/bus/usb/devices/1-3:1.0").mkdir()  # an interface entry: no idVendor
    devs = dev_mod.usb_devices(str(tmp_path))
    assert [d["bus_id"] for d in devs] == ["1-3", "1-4", "1-5"]
    assert all(set(d) == set(dev_mod.USB_KEYS) for d in devs)
    rs = devs[0]
    assert (rs["vid"], rs["pid"], rs["serial"], rs["ports"]) == ("8086", "0b3a", "123456",
                                                                ["/dev/video0"])
    assert devs[1]["ports"] == ["/dev/ttyACM0"] and devs[2]["ports"] == ["/dev/ttyUSB1"]


def test_no_usb_tree_is_empty(tmp_path):
    assert dev_mod.usb_devices(str(tmp_path)) == []


def test_match_usb_by_pid_vendor_and_generic():
    devs = [{"bus_id": "a", "vid": "8086", "pid": "0b3a", "ports": []},
            {"bus_id": "b", "vid": "8086", "pid": "1234", "ports": []},     # other Intel: none
            {"bus_id": "c", "vid": "2bc5", "pid": "0669", "ports": []},     # any Orbbec pid
            {"bus_id": "d", "vid": "1a86", "pid": "55d3", "ports": ["/dev/ttyACM0"]},
            {"bus_id": "e", "vid": "046d", "pid": "c548", "ports": []}]     # a mouse receiver
    out = {m["bus_id"]: m for m in dev_mod.match_usb(devs, RULES)}
    assert sorted(out) == ["a", "c", "d"]
    assert out["a"]["what"] == "D435i" and out["a"]["match"] == "likely"
    assert out["a"]["drivers"] == ["intel_realsense"]
    assert out["c"]["what"] == "Orbbec camera"
    assert out["d"]["match"] == "maybe" and out["d"]["ports"] == ["/dev/ttyACM0"]


def test_pid_rule_beats_vendor_rule_and_same_device_merges_drivers():
    rules = [
        {"package": "x", "drivers": ["vendor_wide"], "network": None,
         "usb": [{"vid": "0403", "pid": None, "what": "FTDI", "generic": True}]},
        {"package": "y", "drivers": ["trossen_dynamixel"], "network": None,
         "usb": [{"vid": "0403", "pid": "6014", "what": "FT232H", "generic": True}]},
        {"package": "z", "drivers": ["pollen_dynamixel"], "network": None,
         "usb": [{"vid": "0403", "pid": "6014", "what": "FT232H", "generic": True}]},
    ]
    (m,) = dev_mod.match_usb([{"bus_id": "a", "vid": "0403", "pid": "6014", "ports": []}],
                             rules)
    assert m["what"] == "FT232H"
    assert m["drivers"] == ["pollen_dynamixel", "trossen_dynamixel"]


def test_network_targets_user_hosts_and_defaults_on_a_local_subnet():
    nics = [{"name": "eth0", "ipv4": ["172.16.0.1/24"]}, {"name": "wlan0", "ipv4": []}]
    pairs = [(r["package"], h) for r, h in dev_mod.network_targets(RULES, ["10.0.0.5"], nics)]
    assert pairs == [("p.ur", "10.0.0.5"), ("p.franka", "10.0.0.5"),
                     ("p.franka", "172.16.0.2")]


def test_default_host_off_every_subnet_is_not_probed():
    nics = [{"name": "eth0", "ipv4": ["192.168.1.20/24"]}]
    assert dev_mod.network_targets(RULES, [], nics) == []


def test_probe_network_calls_the_drivers_probe_and_reports_errors():
    calls = []

    def importer(name):
        if name == "p.ur.probe":
            def probe_host(host, timeout):
                calls.append((host, timeout))
                return {"status": "found", "error": None, "model": "UR5e", "details": {},
                        "candidates": [], "notes": []}
            return types.SimpleNamespace(probe_host=probe_host)
        raise ImportError(name)

    ok = dev_mod.probe_network(RULES[3], "10.0.0.5", 0.3, importer=importer)
    assert calls == [("10.0.0.5", 0.3)]
    assert set(ok) == NETWORK_KEYS and ok["model"] == "UR5e" and ok["drivers"] == ["ur_rtde"]
    bad = dev_mod.probe_network(RULES[4], "h", 0.3, importer=importer)
    assert set(bad) == NETWORK_KEYS and bad["status"] == "error" and "ImportError" in bad["error"]


# -- the real manifests --------------------------------------------------------------------


def test_real_manifests_name_probes_that_exist():
    notes = []
    rules = dev_mod.probe_rules(notes=notes)
    assert notes == []
    by = {r["package"].removeprefix("hirobot.drivers."): r for r in rules}
    assert {"body.ur.rtde", "body.franka.droid", "camera.intel.realsense",
            "camera.orbbec.pyorbbecsdk", "camera.stereolabs.zed", "body.feetech.sts",
            "body.trossen.dynamixel"} <= set(by)
    import importlib

    for r in rules:
        if r["network"] is not None:
            assert callable(importlib.import_module(r["package"] + ".probe").probe_host)
    assert by["body.franka.droid"]["network"]["hosts"] == ["172.16.0.2"]


def test_no_two_manifests_claim_one_usb_id_as_different_things():
    seen = {}
    for r in dev_mod.probe_rules():
        for e in r["usb"]:
            key = (e["vid"], e["pid"])
            assert seen.setdefault(key, e["what"]) == e["what"], key


# -- in the scan report --------------------------------------------------------------------


def test_scan_report_has_devices(monkeypatch):
    seen = {}

    def fake(hosts, nics, timeout):
        seen.update(hosts=list(hosts), timeout=timeout)
        return {"usb": [], "network": [], "notes": []}

    monkeypatch.setattr(dev_mod, "scan_devices", fake)
    r = scan_mod.scan(unitree=False, hosts=["10.0.0.5"], timeout=3.0)
    assert r["devices"] == {"usb": [], "network": [], "notes": []}
    assert seen == {"hosts": ["10.0.0.5"], "timeout": 1.0}
    json.dumps(r)


def test_scan_devices_failure_is_a_note(monkeypatch):
    def boom(*a, **k):
        raise RuntimeError("broken")

    monkeypatch.setattr(dev_mod, "scan_devices", boom)
    r = scan_mod.scan(unitree=False)
    assert r["devices"]["usb"] == [] and "broken" in r["devices"]["notes"][0]


def test_scan_devices_never_raises_on_a_bad_probe(tmp_path, monkeypatch):
    monkeypatch.setattr(dev_mod, "probe_rules", lambda d=None, n=None: [RULES[3]])
    monkeypatch.setattr(dev_mod, "probe_network",
                        lambda rule, host, timeout: {"status": "error", "host": host})
    out = dev_mod.scan_devices(["10.0.0.5"], [], root=str(tmp_path))
    assert out["usb"] == [] and out["network"][0]["status"] == "error"


def test_summary_lists_devices_and_probes():
    report = scan_mod.scan(unitree=False)
    report["devices"] = {
        "usb": [{"bus_id": "1-3", "vid": "8086", "pid": "0b3a", "what": "Intel RealSense D435i",
                 "serial": "123", "ports": ["/dev/video0"], "drivers": ["intel_realsense"],
                 "match": "likely", "manufacturer": None, "product": None},
                {"bus_id": "1-4", "vid": "1a86", "pid": "55d3", "what": "CH343",
                 "serial": None, "ports": ["/dev/ttyACM0"], "drivers": ["feetech_sts"],
                 "match": "maybe", "manufacturer": None, "product": None}],
        "network": [{"package": "p", "drivers": ["ur_rtde"], "host": "10.0.0.5",
                     "status": "found", "error": None, "model": "UR5e", "details": {},
                     "candidates": [{"config": "robots/ur_ur5e", "confidence": 0.8,
                                     "why": "dashboard reports UR5e"}], "notes": []}],
        "notes": []}
    text = scan_mod.summary(report)
    assert "8086:0b3a Intel RealSense D435i /dev/video0 serial 123 -> intel_realsense" in text
    assert "(maybe: a common chip)" in text
    assert "ur_rtde at 10.0.0.5: found, UR5e" in text
    assert "candidate robots/ur_ur5e (0.8)" in text


@pytest.mark.parametrize("argv", [["scan", "--no-unitree", "--host", "127.0.0.1",
                                   "--timeout", "0.2", "--json"]])
def test_cli_host_flag_reaches_the_probes(argv, monkeypatch, capsys):
    from hirobot import cli

    seen = {}
    real = scan_mod.scan

    def spy(*a, **k):
        seen.update(k)
        return real(*a, **k)

    monkeypatch.setattr(scan_mod, "scan", spy)
    assert cli.main(argv) == 0
    out = json.loads(capsys.readouterr().out)
    assert seen["hosts"] == ["127.0.0.1"]
    hosts = {(n["drivers"][0], n["host"]) for n in out["devices"]["network"]}
    assert ("ur_rtde", "127.0.0.1") in hosts and ("franka_droid", "127.0.0.1") in hosts
