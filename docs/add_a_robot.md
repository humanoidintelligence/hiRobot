# Add a new robot

**English** | [简体中文](./add_a_robot.zh-CN.md)

> [!TIP]
> **Pull requests are welcome.** A new robot, hand, camera or SDK version, a
> hardware check of a driver not yet marked ✅, or a fix to a setup guide each
> brings robot control a step closer to one shared interface. Before opening a
> pull request, read [CONTRIBUTING.md](../CONTRIBUTING.md): what each kind of change
> needs, hardware checks and reviewers.

A robot is supported in two layers: **configs** (its joint layout and parts) and
a **driver** (the hardware link). Code is organized by how it talks to the
hardware: `drivers/<part>/<SDK vendor>/<SDK or protocol>/`, named after the SDK,
not the product. Models live in configs: `configs/<part>/<vendor>/<model>.yaml`
says which driver to use. One SDK usually covers many models, so most new
robots need only configs.

| Case | What to add | Example |
|---|---|---|
| New model, same SDK and protocol | Configs only: `body/<vendor>/<model>.yaml` and `robots/<name>.yaml` | Unitree H2D: `body/unitree/h2d.yaml` |
| New version of a supported SDK | A `verified` entry in the driver's `manifest.yaml` once it ran on hardware; a fake-SDK test if behavior changed | G1 + Dex3 on `unitree_sdk2py` 1.1 |
| New SDK or protocol | A new SDK directory with `driver.py`, `manifest.yaml`, a new registered name, and `tests/drivers/.../{fake_sdk,test_contract}.py` | Fourier Aurora, AgiBot OmniHand |
| SDK generation break (message layout, control or gain semantics change) | A new directory under the same vendor (`sdk3/`) and a new name (`unitree_sdk3`) | |

Registered names are `<vendor>_<SDK or protocol>` (`unitree_sdk2`, `fourier_grx`).
A released name never changes meaning, so updating hiRobot cannot quietly swap
the driver a real robot runs.

**Configs.** Write one device file per model under `src/hirobot/configs/`
(`body/`, `end_effector/`, `camera/`, `microphone/`, `speaker/`): a `body` file
lists its joints by name in the SDK's order and sets `floating_base`,
`control_hz` and its `driver`. Assemble the whole robot in `robots/<name>.yaml`
as an `assembly:` that references those files under `parts:` and places them with
`placement:`. Check the result with `hirobot info --config <name> --resolved`.

**A driver.** Subclass `Robot` (or `EndEffectorDriver`, `CameraDriver`,
`MicrophoneDriver` / `SpeakerDriver`), map `Observation` / `Action` onto the SDK's
reads and commands, and register it (`@register_body("<vendor>_<sdk>")`). Import
the SDK inside `connect()` after `require_sdk(__package__)`, so `hirobot` imports
without it and a missing or old SDK gives a clear error. `manifest.yaml` lists
the SDK (`distribution`, `minimum`, `install`) and starts with `verified: []`.
Report `base_orientation` as `[x, y, z, w]`.

**Tests.** Write a fake of the SDK calls the driver makes in
`tests/drivers/<part>/<vendor>/<sdk>/fake_sdk.py`, and run the shared checks
from `tests/drivers/contract.py` against it in `test_contract.py`
(`check_robot`, `check_hand`, `check_camera`, `check_microphone`,
`check_speaker`). They cover the registry, the manifest, connect / read /
command / disconnect, per-joint shapes, the quaternion and the safety gate.
`tests/drivers/test_coverage.py` fails while a registered driver has none.
Hardware runs cannot go in CI: record them as `verified` entries
(model, SDK version, date).

**Outside the repository.** A separate package can register drivers through the
`hirobot.drivers` entry-point group and release on its own SDK's schedule;
user configs stay the same.
