"""Every file under examples/ at least compiles or parses; the scripts import without hardware.

The configs are loaded in test_config.py (test_every_example_loads). Scripts run
end to end elsewhere: rehearse_in_sim.py in tests/drivers/sim/test_mujoco.py,
mcp/ur5e_mink_ik_sim.yaml in test_mcp_move_to_pose.py.
"""

import importlib.util
import json
import py_compile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ROOT / "examples"
SCRIPTS = sorted(EXAMPLES.rglob("*.py"))

# Modules a script imports beyond hirobot's core dependencies (its extra).
NEEDS = {"mcp/client.py": ["mcp"]}


def _rel(p):
    return str(p.relative_to(EXAMPLES))


def test_every_example_is_listed_in_a_readme():
    listed = (EXAMPLES / "README.md").read_text(encoding="utf-8")
    for sub in EXAMPLES.rglob("README.md"):
        listed += sub.read_text(encoding="utf-8")
    files = [p for p in EXAMPLES.rglob("*") if p.is_file() and p.name != "README.md"
             and "__pycache__" not in p.parts]
    assert files
    missing = [_rel(p) for p in files if p.name not in listed]
    assert not missing, f"not in examples/README.md or a sub-README: {missing}"


@pytest.mark.parametrize("path", SCRIPTS, ids=_rel)
def test_every_script_compiles(path, tmp_path):
    py_compile.compile(str(path), cfile=str(tmp_path / "x.pyc"), doraise=True)


@pytest.mark.parametrize("path", SCRIPTS, ids=_rel)
def test_every_script_imports_without_running(path):
    # Each script runs only under `if __name__ == "__main__"`: importing it touches no robot.
    for mod in NEEDS.get(_rel(path), []):
        pytest.importorskip(mod)
    spec = importlib.util.spec_from_file_location(f"example_{path.stem}", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert callable(getattr(module, "main", None)), "an example script has a main()"


def test_the_claude_code_config_serves_an_example_that_exists():
    # examples/mcp/mcp.json is copied to .mcp.json in the repository root, so its
    # paths are relative to the root.
    data = json.loads((EXAMPLES / "mcp" / "mcp.json").read_text(encoding="utf-8"))
    servers = data["mcpServers"]
    assert servers
    for server in servers.values():
        assert server["command"] == "hirobot"
        assert server["args"][0] == "mcp"
        assert (ROOT / server["args"][1]).is_file(), server["args"][1]
