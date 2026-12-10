# 添加新机器人

[English](./add_a_robot.md) | **简体中文**

> [!TIP]
> **欢迎提交 pull request。** 新的机器人、手、摄像头或 SDK 版本，对尚未标 ✅ 的驱动做真机检查，
> 或修正一份设置指南，每一项都让机器人控制离一个共享的接口更近一步。提交 pull request 之前，
> 请阅读 [CONTRIBUTING.md](../CONTRIBUTING.md)：每类改动需要什么、真机检查和审阅人。

对一台机器人的支持分两层：**配置**（它的关节布局和部件）和**驱动**（与硬件的连接）。代码按照与硬件
通信的方式组织：`drivers/<part>/<SDK vendor>/<SDK or protocol>/`，以 SDK 命名，而不是以产品命名。
型号放在配置中：`configs/<part>/<vendor>/<model>.yaml` 指明使用哪个驱动。一个 SDK 通常覆盖许多型号，
所以大多数新机器人只需要配置。

| 情况 | 需要添加什么 | 示例 |
|---|---|---|
| 新型号，SDK 和协议相同 | 只需配置：`body/<vendor>/<model>.yaml` 和 `robots/<name>.yaml` | Unitree H2D：`body/unitree/h2d.yaml` |
| 已支持 SDK 的新版本 | 在硬件上跑通后，在驱动的 `manifest.yaml` 中加一条 `verified` 记录；如果行为有变化，加一个假 SDK 测试 | G1 + Dex3 运行在 `unitree_sdk2py` 1.1 上 |
| 新的 SDK 或协议 | 一个新的 SDK 目录，包含 `driver.py`、`manifest.yaml`、一个新的注册名，以及 `tests/drivers/.../{fake_sdk,test_contract}.py` | Fourier Aurora、AgiBot OmniHand |
| SDK 代际断裂（消息布局、控制或增益语义改变） | 同一厂商下的新目录（`sdk3/`）和新名称（`unitree_sdk3`） | |

注册名的格式是 `<vendor>_<SDK or protocol>`（`unitree_sdk2`、`fourier_grx`）。
已发布的名称永远不改变含义，所以更新 hiRobot 不会悄悄替换真机运行的驱动。

**配置。** 在 `src/hirobot/configs/` 下为每个型号写一份设备文件（`body/`、`end_effector/`、`camera/`、
`microphone/`、`speaker/`）：`body` 文件按 SDK 的顺序按名称列出关节，并设置 `floating_base`、`control_hz`
和它的 `driver`。在 `robots/<name>.yaml` 中用 `assembly:` 把这些文件放进 `parts:` 引用、用 `placement:` 摆放，
组合出整台机器人。用 `hirobot info --config <name> --resolved` 检查结果。

**驱动。** 继承 `Robot`（或 `EndEffectorDriver`、`CameraDriver`、`MicrophoneDriver` / `SpeakerDriver`），
把 `Observation` / `Action` 映射到 SDK 的读取和命令上，并注册它（`@register_body("<vendor>_<sdk>")`）。
在 `connect()` 内、`require_sdk(__package__)` 之后再 import SDK，这样没有 SDK 时 `hirobot` 也能 import，
SDK 缺失或版本过旧时会给出明确的错误。`manifest.yaml` 列出 SDK（`distribution`、`minimum`、`install`），
一开始写 `verified: []`。`base_orientation` 按 `[x, y, z, w]` 报告。

**测试。** 在 `tests/drivers/<part>/<vendor>/<sdk>/fake_sdk.py` 中为驱动用到的 SDK 调用写一个假实现，
并在 `test_contract.py` 中用 `tests/drivers/contract.py` 里的共享检查（`check_robot`、`check_hand`、
`check_camera`、`check_microphone`、`check_speaker`）测试它。这些检查覆盖注册表、manifest、
连接 / 读取 / 控制 / 断开、每个关节的形状、四元数和安全门。只要有已注册的驱动没有测试，
`tests/drivers/test_coverage.py` 就会失败。硬件运行无法放进 CI：把它们记录为 `verified` 条目
（型号、SDK 版本、日期）。

**仓库之外。** 一个独立的包可以通过 `hirobot.drivers` entry-point 组注册驱动，并按自己 SDK 的节奏发布；
用户的配置保持不变。
