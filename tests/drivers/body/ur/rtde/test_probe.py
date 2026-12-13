"""ur_rtde probe: a fake dashboard socket; only read-only queries are sent."""

from __future__ import annotations

import pytest

from hirobot.drivers.body.ur.rtde import probe as ur_probe

GREETING = b"Connected: Universal Robots Dashboard Server\n"


class FakeDashboard:
    """Answers the dashboard protocol from a table; records every line sent."""

    def __init__(self, answers, greeting=GREETING, chunk=7):
        self.answers, self.sent, self.closed = answers, [], False
        self._out, self._chunk = greeting, chunk  # small chunks: replies arrive split

    def settimeout(self, t):
        pass

    def sendall(self, data):
        line = data.decode().rstrip("\n")
        self.sent.append(line)
        self._out += (self.answers.get(line, f"could not understand: '{line}'") + "\n").encode()

    def recv(self, n):
        out, self._out = self._out[:min(n, self._chunk)], self._out[min(n, self._chunk):]
        return out

    def close(self):
        self.closed = True


def _connect(sock, seen=None):
    def connect(addr, timeout):
        if seen is not None:
            seen.append((addr, timeout))
        return sock
    return connect


E_SERIES = {"get robot model": "UR5", "PolyscopeVersion": "URSoftware 5.11.1.108318 (Nov 09 2021)",
            "robotmode": "Robotmode: IDLE", "is in remote control": "true"}


def test_e_series_ur5e_is_found_with_its_configs():
    sock, seen = FakeDashboard(E_SERIES), []
    r = ur_probe.probe_host("10.0.0.5", 0.5, connect=_connect(sock, seen))
    assert seen == [(("10.0.0.5", 29999), 0.5)]
    assert r["status"] == "found" and r["model"] == "UR5e"
    assert r["details"]["series"] == "e-Series" and r["details"]["robot_mode"] == "IDLE"
    assert r["details"]["remote_control"] is True
    assert [c["config"] for c in r["candidates"]] == ["robots/ur_ur5e_robotiq", "robots/ur_ur5e"]
    assert sock.closed


def test_only_read_only_queries_are_sent():
    sock = FakeDashboard(E_SERIES)
    ur_probe.probe_host("h", connect=_connect(sock))
    assert sock.sent == list(ur_probe.QUERIES)
    forbidden = ("power", "brake", "play", "stop", "pause", "load", "shutdown", "unlock",
                 "close", "quit", "set", "restart")
    for line in ur_probe.QUERIES:
        assert not line.lower().startswith(forbidden), line


def test_cb3_without_newer_queries_has_no_candidate_and_unknowns_are_none():
    sock = FakeDashboard({"PolyscopeVersion": "URSoftware 3.10.0.106253",
                          "robotmode": "Robotmode: RUNNING"})
    r = ur_probe.probe_host("h", connect=_connect(sock))
    assert r["status"] == "found" and r["model"] is None
    assert r["details"]["series"] == "CB3" and r["details"]["remote_control"] is None
    assert r["candidates"] == []  # no built-in UR5 (CB3) config


def test_local_control_gets_a_note():
    sock = FakeDashboard(dict(E_SERIES, **{"is in remote control": "false"}))
    r = ur_probe.probe_host("h", connect=_connect(sock))
    assert any("Remote Control" in n for n in r["notes"])


def test_a_model_without_a_built_in_config_has_no_candidate():
    sock = FakeDashboard(dict(E_SERIES, **{"get robot model": "UR10"}))
    r = ur_probe.probe_host("h", connect=_connect(sock))
    assert r["model"] == "UR10e" and r["candidates"] == []


def test_something_else_on_the_port_is_not_spoken_to():
    sock = FakeDashboard({}, greeting=b"SSH-2.0-OpenSSH_8.9\n")
    r = ur_probe.probe_host("h", connect=_connect(sock))
    assert r["status"] == "other" and sock.sent == [] and sock.closed


@pytest.mark.parametrize("exc", [ConnectionRefusedError(111, "refused"), TimeoutError("timed out")])
def test_nothing_listening_is_not_seen(exc):
    def connect(addr, timeout):
        raise exc

    r = ur_probe.probe_host("h", connect=connect)
    assert r["status"] == "not_seen" and r["error"] and r["candidates"] == []


def test_connection_dropped_mid_way_is_an_error():
    class Dropping(FakeDashboard):
        def sendall(self, data):
            raise BrokenPipeError(32, "broken pipe")

    sock = Dropping({})
    r = ur_probe.probe_host("h", connect=_connect(sock))
    assert r["status"] == "error" and "BrokenPipe" in r["error"] and sock.closed


def test_configs_named_exist():
    from hirobot.loading.config import available_configs

    have = set(available_configs("robots"))
    for configs in ur_probe.CONFIGS.values():
        assert set(configs) <= have
