"""franka_droid probe: fake sockets; it only connects and closes, sending nothing."""

from __future__ import annotations

from hirobot.drivers.body.franka.droid import probe as fr_probe


class Sock:
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True

    def __getattr__(self, name):  # send / sendall / recv would land here
        raise AssertionError(f"probe used socket.{name}")


def _connect(table, seen):
    def connect(addr, timeout):
        seen.append(addr)
        what = table.get(addr[1], "no_answer")
        if what == "open":
            s = Sock()
            socks.append(s)
            return s
        raise ConnectionRefusedError(111, "refused") if what == "closed" else TimeoutError()
    socks = []
    connect.socks = socks
    return connect


def test_droid_server_open_is_found():
    seen = []
    c = _connect({4242: "open", 443: "closed"}, seen)
    r = fr_probe.probe_host("172.16.0.2", 0.2, connect=c)
    assert sorted(seen) == [("172.16.0.2", 443), ("172.16.0.2", 4242)]
    assert r["status"] == "found" and r["model"] is None
    assert r["details"]["ports"] == {"droid_server": "open", "franka_desk": "closed"}
    assert r["candidates"][0]["config"] == "robots/franka_fr3_droid"
    assert all(s.closed for s in c.socks)


def test_desk_only_points_at_the_server():
    r = fr_probe.probe_host("h", connect=_connect({443: "open", 4242: "closed"}, []))
    assert r["status"] == "other" and r["candidates"] == []
    assert any("run_server.py" in n for n in r["notes"])


def test_no_answer_is_not_seen_with_an_error():
    r = fr_probe.probe_host("h", 0.1, connect=_connect({}, []))
    assert r["status"] == "not_seen" and "no answer" in r["error"]


def test_config_named_exists():
    from hirobot.loading.config import available_configs

    assert fr_probe.CONFIG in set(available_configs("robots"))
