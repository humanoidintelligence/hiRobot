"""``pkg://<package>/<path>`` model paths: files inside an installed Python package."""

import sys
import textwrap

import pytest

from hirobot import load_embodiment, make_robot, model_path
from hirobot.assets import fetch_hint
from hirobot.loading.tree import package_path, split_package_path

MISSING = "hirobot_no_such_package_xyz"


@pytest.fixture
def pkg(tmp_path, monkeypatch):
    """A package ``hirobot_pkg_fixture`` with ``models/robot.xml``, importable but never
    imported (its ``__init__`` raises, as reachy_mini's does without its deps)."""
    root = tmp_path / "site" / "hirobot_pkg_fixture"
    (root / "models").mkdir(parents=True)
    (root / "__init__.py").write_text("raise RuntimeError('pkg:// must not import me')\n")
    (root / "models" / "robot.xml").write_text("<mujoco/>")
    monkeypatch.syspath_prepend(str(tmp_path / "site"))
    yield root
    sys.modules.pop("hirobot_pkg_fixture", None)


def _body(tmp_path, model: str):
    path = tmp_path / "cfg" / "body.yaml"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("device: body\ncontrol_hz: 50\nfloating_base: false\n"
                    "joints: [{name: j1}]\n" + textwrap.dedent(model))
    return str(path)


def test_installed_package_resolves_without_import(pkg, tmp_path):
    assert package_path("pkg://hirobot_pkg_fixture/models/robot.xml") == \
        str(pkg / "models" / "robot.xml")
    assert "hirobot_pkg_fixture" not in sys.modules
    cfg = _body(tmp_path, "model: {mjcf: pkg://hirobot_pkg_fixture/models/robot.xml}\n")
    ref = load_embodiment(cfg).model
    assert ref.kind == "mjcf" and ref.path == str(pkg / "models" / "robot.xml")
    assert model_path(cfg) == ref
    assert "hirobot_pkg_fixture" not in sys.modules


def test_urdf_and_package_roots(pkg, tmp_path):
    cfg = _body(tmp_path, """\
        model:
          urdf: pkg://hirobot_pkg_fixture/models/robot.urdf
          package_roots: {robot_description: pkg://hirobot_pkg_fixture/models}
        """)
    ref = load_embodiment(cfg).model
    assert ref.kind == "urdf" and ref.path == str(pkg / "models" / "robot.urdf")
    assert ref.package_roots == {"robot_description": str(pkg / "models")}


def test_missing_package_keeps_the_path_and_hints_install(tmp_path):
    path = f"pkg://{MISSING}/models/robot.xml"
    assert package_path(path) == path
    cfg = _body(tmp_path, f"model: {{mjcf: {path}}}\n")
    assert load_embodiment(cfg).model.path == path  # loading the config does not fail
    assert f"'{MISSING}', which is not installed" in fetch_hint(path)


def test_missing_package_fails_when_the_sim_opens_it(tmp_path):
    pytest.importorskip("mujoco")
    path = f"pkg://{MISSING}/models/robot.xml"
    cfg = _body(tmp_path, f"model: {{mjcf: {path}}}\ndriver: {{type: toy}}\n")
    robot = make_robot(cfg, sim=True)
    with pytest.raises(FileNotFoundError, match=f"pip install {MISSING}"):
        robot.connect()


@pytest.mark.parametrize("bad", [
    "pkg://", "pkg://hirobot_pkg_fixture", "pkg://hirobot_pkg_fixture/",
    "pkg://hirobot_pkg_fixture/../secrets.xml", "pkg://hirobot_pkg_fixture/a/../../b.xml",
    "pkg://hirobot_pkg_fixture//etc/passwd", "pkg://not-a-module/x.xml",
])
def test_bad_path_inside_the_package(bad, tmp_path):
    with pytest.raises(ValueError, match="pkg://<package>/<path inside it>"):
        split_package_path(bad)
    cfg = _body(tmp_path, f"model: {{mjcf: '{bad}'}}\n")
    with pytest.raises(ValueError, match="pkg://<package>/<path inside it>"):
        load_embodiment(cfg)


def test_file_missing_inside_an_installed_package(pkg):
    # The package is found but has no such file: the path is still resolved (whether
    # the file exists is checked when the model is opened, as for any path).
    assert package_path("pkg://hirobot_pkg_fixture/models/nope.xml") == \
        str(pkg / "models" / "nope.xml")


def test_reachy_mini_builtin_config_path():
    ref = model_path("pollen_reachy_mini_mujoco")
    assert ref.kind == "mjcf"
    assert ref.path.endswith("reachy_mini/descriptions/reachy_mini/mjcf/reachy_mini.xml")
