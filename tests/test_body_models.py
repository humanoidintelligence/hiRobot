"""Every built-in body's ``model:`` points into the asset dataset, or into an installed
Python package (``pkg://``), and matches the body.

The first test needs no download. The second loads each model that is downloaded
(``hirobot assets fetch --all``, or the package installed) and checks that every joint and every frame / mount
link of the body config is in it; missing models are skipped.
"""

from pathlib import Path

import pytest
import yaml

import hirobot
from hirobot import assets, available_configs
from hirobot.loading.tree import PKG_SCHEME, package_path

CONFIGS = Path(hirobot.__file__).parent / "configs"
BODIES = available_configs("body")
# Bodies with no model: no MJCF or URDF whose license allows redistribution
# (see the dataset README's "Not included"), or no joints to model (the real
# Beni is a base without joints; body/mondo/beni is its model).
NO_MODEL = {"body/agibot/g1", "body/agibot/x1", "body/agilex/tracer", "body/mondo/beni_base"}
# Bodies whose model ships in the vendor's Python package, not in the dataset (its
# license is unclear), read with a pkg:// path.
FROM_PACKAGE = {"body/pollen/reachy_mini"}
# Bodies whose model is put in place by hand, not fetched: its upstream repository has
# no LICENSE file, so the dataset does not carry it (roboparty/SOURCE.md).
BY_HAND = {"body/roboparty/rp1"}


def _device(name):
    return yaml.safe_load((CONFIGS / f"{name}.yaml").read_text())


def _model_file(name):
    model = _device(name).get("model") or {}
    path = model.get("mjcf") or model.get("urdf")
    if path is None:
        return None
    if path.startswith(PKG_SCHEME):
        return package_path(path)  # still pkg://... while the package is not installed
    return Path(path).expanduser()


def test_every_body_but_agibot_has_a_model_from_the_dataset():
    for name in BODIES:
        path = _model_file(name)
        if name in NO_MODEL:
            assert path is None, name
            continue
        assert path is not None, f"{name} has no model:"
        raw = (_device(name)["model"].get("mjcf") or _device(name)["model"].get("urdf"))
        if name in FROM_PACKAGE:
            assert raw.startswith(PKG_SCHEME), name
            continue
        assert not raw.startswith(PKG_SCHEME), f"{name}: pkg:// model, add it to FROM_PACKAGE"
        if name in BY_HAND:
            assert assets.asset_of(path) is None, f"{name} is in the dataset now"
            continue
        assert assets.asset_of(path) is not None, f"{name}: {path} is in no hirobot asset"


@pytest.mark.parametrize("name", sorted(set(BODIES) - NO_MODEL))
def test_model_has_the_body_joints_and_links(name):
    mujoco = pytest.importorskip("mujoco")
    path = _model_file(name)
    if isinstance(path, str):
        if path.startswith(PKG_SCHEME):
            pytest.skip(f"{path}: {assets.fetch_hint(path)}")
        path = Path(path)
    if not path.is_file():
        pytest.skip(f"{path} not downloaded; {assets.fetch_hint(path)}")
    m = mujoco.MjModel.from_xml_path(str(path))
    joints = {m.joint(i).name for i in range(m.njnt)}
    links = {m.body(i).name for i in range(m.nbody)}
    dev = _device(name)
    # The simulation and the kinematics match a joint by its name or name + "_joint".
    missing = [j["name"] for j in dev["joints"]
               if j["name"] not in joints and j["name"] + "_joint" not in joints]
    assert not missing, f"{name}: joints not in {path.name}: {missing}"
    named = [f for f in dev.get("frames") or [] if f.get("link")]
    named += [{"name": k, **v} for k, v in (dev.get("mounts") or {}).items()]
    bad = {f["name"]: f["link"] for f in named if f["link"] not in links}
    assert not bad, f"{name}: links not in {path.name}: {bad}"
