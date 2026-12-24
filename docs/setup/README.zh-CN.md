# 机器人设置

[English](./README.md) | 简体中文

每款支持的机器人从上电到通过 hiRobot 发出第一条指令的步骤。每篇指南都包含前置条件（SDK、网络）、
上电与安全、连接参数、最小 hiRobot 循环和常见问题。

> 接触硬件之前，先用 `driver: toy` 把控制循环跑起来（见主 README 的快速开始），确认 embodiment 和
> policy 接得没问题。然后再把配置里的 `body.driver` 换成硬件驱动。

## 支持的机器人

| 机器人 | 类型 | 驱动 | SDK | 配置 | 指南 |
|---|---|---|---|---|---|
| Unitree G1 | 人形，29 自由度 | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_g1` | [unitree.zh-CN.md](unitree.zh-CN.md) |
| Unitree H1-2 | 人形，27 自由度 | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_h1_2` | [unitree.zh-CN.md](unitree.zh-CN.md) |
| Unitree H2 | 人形，31 自由度 | `unitree_sdk2` | unitree_sdk2py (hg) | `unitree_h2` | [unitree.zh-CN.md](unitree.zh-CN.md) |
| Unitree H1 | 人形，19 自由度 | `unitree_sdk2` | unitree_sdk2py (go) | `unitree_h1` | [unitree.zh-CN.md](unitree.zh-CN.md) |
| Unitree Go2 | 四足，12 自由度 | `unitree_sdk2` | unitree_sdk2py (go) | `unitree_go2`（真机未测试） | [unitree.zh-CN.md](unitree.zh-CN.md) |
| Fourier GR1T1 | 人形，32 自由度 | `fourier_grx` | fourier-grx-client | `fourier_gr1t1` | [fourier.zh-CN.md](fourier.zh-CN.md) |
| Fourier GR1T2 | 人形，32 自由度 | `fourier_grx` | fourier-grx-client | `fourier_gr1t2` | [fourier.zh-CN.md](fourier.zh-CN.md) |
| AgiBot G1 | 轮式底盘上的双臂，18 自由度 | `agibot_gdk` | GDK topics (cosine_bus) | `agibot_g1` | [agibot_g1.zh-CN.md](agibot_g1.zh-CN.md) |
| AgiBot X1 | 人形，29 自由度 | `ros2` | ROS 2 连到 AimRT | `agibot_x1` | [agibot_x1.zh-CN.md](agibot_x1.zh-CN.md) |
| 任意 ROS 2 机器人 | 按配置 | `ros2` | rclpy | 自己写的本体文件 | [ros2.zh-CN.md](ros2.zh-CN.md) |
| Franka FR3 | 带夹爪的机械臂，7 自由度，DROID 平台 | `franka_droid` | zerorpc 连 DROID 机器人服务 | `franka_fr3_droid` | [franka.zh-CN.md](franka.zh-CN.md) |
| UR5e | 机械臂，6 自由度 | `ur_rtde` | ur_rtde | `ur_ur5e` | [ur.zh-CN.md](ur.zh-CN.md) |
| AgileX PiPER | 带夹爪的机械臂，6 自由度 | `agilex_piper_sdk` | piper_sdk | `agilex_piper` | [agilex_piper.zh-CN.md](agilex_piper.zh-CN.md) |
| AgileX ALOHA | Tracer 移动底盘 + 双 PiPER 臂带夹爪 + 3 相机，12 自由度 | `agilex_pyagxarm`、`agilex_tracer_can` | pyAgxArm、python-can | `agilex_aloha` | [agilex_aloha.zh-CN.md](agilex_aloha.zh-CN.md) |
| Trossen WidowX 250S | 带夹爪的机械臂，6 自由度 | `trossen_dynamixel` | dynamixel_sdk | `trossen_wx250s` | [trossen_wx250s.zh-CN.md](trossen_wx250s.zh-CN.md) |
| SO-101 / SO-100 | 带夹爪的机械臂，5 自由度 | `feetech_sts` | feetech-servo-sdk | `robotstudio_so101`、`robotstudio_so100` | [robotstudio_so101.zh-CN.md](robotstudio_so101.zh-CN.md) |
| Mondo Beni | 双轮足机器人，只有底盘（无关节） | `mondo_nebi` | nebi-lib（非官方） | `mondo_beni_real` | [mondo_beni.zh-CN.md](mondo_beni.zh-CN.md) |

## 通用流程

`hirobot setup <配置>` 替你做第 1 步、检查第 2 步，内置机器人配置和自己的 YAML 都行：

```bash
hirobot setup unitree_g1 --check      # 只报告；缺必需的东西时退出码 1
hirobot setup unitree_g1 --dry-run    # 再列出安装会执行的命令
hirobot setup unitree_g1              # 安装（先问一句；--yes 跳过）
hirobot setup unitree_g1_mujoco       # 仿真配置：mujoco 和模型文件
hirobot setup unitree_g1 --all        # 两半都要：真机 SDK 和仿真
```

它读各驱动的 `manifest.yaml`，装进运行它的这个 Python：hiRobot 的 extras 和 pip 包、要从 git 装的 SDK
（固定 commit 克隆到 `~/.local/share/hirobot/src`，可用 `--src-dir` 改，再 `pip install -e`）、模型（`hirobot assets fetch`）。
Python 之外的东西（`dialout` 组、udev 规则、机器人网段上的 IP、CAN 接口、CycloneDDS C 库）只检查：
打印要执行的命令（常常带 `sudo`），自己从不执行。机器人那一侧要做的事（急停、示教器、标定）打印成清单。
配置里有 `wbc` layer、并且装了 hiWBC 时，顺带跑 hiWBC 的 setup。`--json` 输出 JSON 报告（`hirobot.setup.run()` 返回同一个 dict）。
Unitree 机器人可以加 `--init FILE`，接着像 `hirobot init` 那样写本地配置。

1. **安装 SDK**。每个驱动都**延迟**导入厂商 SDK：没有 SDK 也能构造驱动并在仿真中运行，只有
   `connect()` 与硬件通信时才需要它。按各指南列出的 SDK 安装。`connect()` 会先对照驱动的
   `manifest.yaml`（`src/hirobot/drivers/<part>/<vendor>/<sdk>/`）检查 SDK：缺少 SDK，或版本低于
   manifest 中的 `minimum`，会停下并给出安装命令；版本高于 `verified` 下列出的所有版本，会记录一条警告并继续运行。
2. **网络与上电**。见各指南的“上电与安全”。
3. **设置连接参数**。写一份本地配置，以 `defaults: [<robot>]`（内置配置名，见 `hirobot configs`）开头，
   在 `body:` 下设置驱动名和连接参数（网卡 / IP / `server_ip`）。这些键会原样传给驱动的构造函数。
   `hirobot info --config my_robot.yaml --resolved` 会显示合并后的结果。
4. **运行最小循环**。用你的配置打开机器人，读一次观测，再把当前关节位置作为 POSITION 目标发回去
   （循环见[快速开始](../../README.zh-CN.md#快速开始)）。每篇指南都给出了对应机器人的写法。

> ⚠️ **安全**：人形机器人首次上电时必须吊起或托住。先从阻尼模式开始，并且控制栈的第一步必须始终是
> 从**实测**姿态出发的斜坡过渡，绝不能直接跳到目标。每个驱动的 `reset()` 已经带斜坡过渡，但仍必须有人守在急停旁。
