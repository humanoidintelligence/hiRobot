# 实时查看机器人

[English](./live.md) | 简体中文

`hirobot.record.live` 让另一个进程实时查看正在运行的机器人：它的状态、缩小成 JPEG 的相机画面、
它收到的命令，以及运行它的程序发出的事件（比如一次评测里的每个 episode）。监视器提供一个 Unix
socket，hiUI 这样的查看器连上去即可。查看从不给机器人发命令，也不会拖慢控制循环。

- [安装](#安装)
- [启动监视器](#启动监视器)
- [连接](#连接)
- [消息](#消息)
- [事件](#事件)
- [慢客户端、丢弃和断开](#慢客户端丢弃和断开)
- [Python 客户端示例](#python-客户端示例)

## 安装

```bash
pip install 'hirobot[live]'   # Pillow, for the JPEG frames
```

没有 Pillow 时，`import hirobot.record.live` 抛出 `ImportError` 并给出这个 extra 的名字。

## 启动监视器

```python
from hirobot.record.live import LiveMonitor, attach

mon = attach(robot, "/run/user/1000/hirobot/live.sock")   # LiveMonitor(path).bind(robot)
...                                                       # the control loop runs as usual
mon.event("episode_start", task_id="pick", trial=0)
mon.close()
```

| 调用 | 含义 |
|---|---|
| `LiveMonitor(path, *, state_hz=5, frame_hz=5, max_side=320, quality=70, cameras=None, max_clients=4, heartbeat_s=1.0, max_event_backlog=10000, tactile_full=False)` | 立即打开 socket，不绑定机器人。`cameras=None` 发所有相机，`()` 一个都不发。`tactile_full` 打开后也发完整的触觉阵列（见 [`state`](#state)） |
| `bind(robot) -> LiveMonitor` | 监听 `robot`（最外层的那个，和 `add_listener` 一样）。先放开之前绑定的机器人，所以一个监视器可以服务整次运行，每个任务换一台新机器人。重置步数和拒绝计数。机器人还没连接或已经断开也可以绑定 |
| `unbind()` | 停止监听；socket 保持打开 |
| `event(kind, **fields)` | 给每个客户端发一条事件。从不阻塞，任何线程都可以调用。见[事件](#事件) |
| `close()` | 停止监听，把排队的事件发完（最多 1 秒），断开客户端并删除 socket 文件。调两次没问题；也可以 `with LiveMonitor(...) as mon:` |
| `attach(robot, path, **opts)` | `LiveMonitor(path, **opts).bind(robot)` |
| `default_path(name="live")` | `$XDG_RUNTIME_DIR/hirobot/<name>-<pid>.sock`；没有 `XDG_RUNTIME_DIR` 时是 `<tmp>/hirobot-<uid>/...` |

socket 的父目录不存在时会创建（权限 0700）；socket 权限是 0600，只有同一个用户能连。`path` 上已经
退出的进程留下的 socket 会被替换。`path` 是普通文件，或者另一个进程正在监听的 socket，抛出
`FileExistsError`。`close()` 只在 socket 文件仍是本监视器创建的那个时才删除它。

## 连接

用 `AF_UNIX` 的 `SOCK_STREAM` socket 连到这个路径。监视器写 UTF-8 JSON，每行一个对象（`\n`），
不读任何东西：客户端只读，关闭 socket 即离开。

已经有 `max_clients` 个客户端连着时，新客户端的 `connect()` 照样成功，但收不到 `hello`：监视器接受连接后
立即关闭，什么都不发。客户端在收到 `hello` 之前就读到 EOF，可以理解为监视器已满。

单行最长的是 `frame`，长度由 `max_side`、`quality` 和画面内容决定，和相机原图的尺寸无关。默认参数
（`max_side=320`、`quality=70`）下一行通常是 5 到 30 KB（hiBench 实测约 13 KB），最坏情况（每个像素都是
噪声）约 80 KB。客户端按 1 MB 设一行的上限，默认参数下有充分余量。两个参数调大以后可能超过 1 MB：
一行最多约为编码后像素数乘以每像素字节数，`quality=70` 约 0.75 字节/像素，`quality=95` 约 1.6 字节/像素；
例如 `max_side=800, quality=95` 最坏约 1 MB，`max_side=1024, quality=95` 约 1.6 MB。代码里没有一行的
硬上限。其他消息很短，只有调用方用 `event()` 发的事件可能很长（字段是什么就发什么）。

每条消息都有 `type` 和 `t`（监视器生成它时主机的 `time.time()`）。不认识的类型和字段请忽略：
以后可能新增，不升版本号。

## 消息

### `hello`

每个连接的第一条消息。

| 字段 | 含义 |
|---|---|
| `version` | 协议版本，`1`。只有会让客户端出错的改动才升 |
| `hirobot` | hiRobot 的版本 |
| `robot` | 绑定的机器人的 embodiment 名字，没有绑定时是 `null` |
| `opts` | 监视器的选项（`state_hz`、`frame_hz`、`max_side`、`quality`、`cameras`、`max_clients`、`heartbeat_s`、`max_event_backlog`、`tactile_full`） |
| `force_sensors` | 绑定的机器人的 `Embodiment.force_sensors`，每个按配置里的写法（取默认值的字段省略）；没有传感器或没绑定时是 `[]` |

`hello` 之后，客户端会再收到最近一次的 `run_start` 和 `episode_start` 事件（如果之后还有
`episode_end` / `run_end`，也一起发），所以运行中途连上的查看器知道正在跑什么。

### `state`

每秒最多 `state_hz` 条，来自机器人的 `get_observation()` 调用。没人读的机器人不发（见 `heartbeat`）。

监视器只转发 policy 自己读到的观测（顶层的 `get_observation()` 调用），自己不会去采样。policy 不读观测时
（例如 hiBench 内置的 `idle` 在笛卡尔臂上只调 `idle_step()`），客户端只会收到心跳和事件。用 `idle`
冒烟测试时看不到画面属于正常情况。

| 字段 | 含义 |
|---|---|
| `robot` | embodiment 名字 |
| `step` | 自 `bind` 或上一个 `episode_start` 事件以来被接受的 `send_action` 次数。只计已被接受的 `send_action`；hiBench 的 Evaluator 把 `idle_step` 之类也算作一步，所以两边的数可能对不上。要准确步数，看 `episode_end` 事件里的 `record.steps`，那是 hiBench 给出的值 |
| `refused` | 同一段时间内被拒绝的 `send_action` / `hold` 次数（安全门、envelope、机器人忙或处于故障状态） |
| `joint_pos`、`joint_vel`、`joint_torque` | `{关节名: 值}`（长度和 embodiment 的关节数不一致时是列表） |
| `base_orientation`、`base_angular_velocity`、`base_linear_acceleration`、`base_position`、`base_linear_velocity`、`base_frame`、`instruction` | 同 `Observation`，机器人有才发 |
| `ee_poses`、`gripper` | `{名字: 值}`，非空才发 |
| `wrench` | `{传感器: [fx, fy, fz, tx, ty, tz]}`，机器人有 wrench 读数才发 |
| `tactile` | `{传感器: {"sum", "max"}}`，只算有数的格子；传感器有 `layout` 时再加 `"regions": {分区: {"sum", "max"}}`。`raw` 单位发整数，N / kPa 保留 2 位小数 |
| `tactile_full` | 只在 `tactile_full=True` 时发，每秒最多 5 次：`{传感器: {"shape": [...], "data": [...]}}`，整个阵列按行展平，取整同 `tactile`。JSON 超过 16 KB 时，下一次等 1 秒再发；从不截断 |
| `stamps` | `{数据源: {"t": 机器人时钟, "seq": 读数编号}}`；每个力传感器也以它的名字出现 |

NaN 或无穷大的数是 `null`。

### `frame`

每秒最多 `frame_hz` 轮；每轮给每个有新画面（按 `stamps[相机].seq` 判断）的相机发一条。

画面和 `state` 来自同一批观测：只有 policy 用顶层 `get_observation()` 读到的那些。监视器自己从不取画面，
所以不读观测的 policy（hiBench 的 `idle`）不会有 frame 消息。

| 字段 | 含义 |
|---|---|
| `camera` | 相机名 |
| `seq` | 这一帧的 `stamps[相机].seq`，没有 stamp 时是 `null` |
| `width`、`height` | 相机原图的尺寸 |
| `encoded_width`、`encoded_height` | JPEG 的尺寸：长边不超过 `max_side` |
| `jpeg` | JPEG，base64 编码 |

### `command`

每个被拒绝的命令都发；被接受的命令每秒最多 `state_hz` 条。

| 字段 | 含义 |
|---|---|
| `robot_t` | 调用开始时机器人的时钟 |
| `call` | `send_action` 或 `hold` |
| `accepted`、`reason` | 是否通过；没通过时的错误信息 |
| `lease`、`priority` | 命令租约（`caller`、`layer_skill`、`takeover`），直接调用时是 `null` |
| `step`、`refused` | 这条命令之后的计数 |
| `action` | `mode`、按关节名的 `joint_target` / `joint_velocity`、`ee_targets`、`gripper`、`base_velocity`、`base_target`、`parts`；`hold` 时是 `null` |

### `heartbeat`

某个客户端连续 `heartbeat_s`（默认 1 秒）没收到任何消息，就给它发一条，每个客户端分别计时。
连续几个 `heartbeat_s` 既没数据也没心跳，可以认为监视器已经不在了；只收到心跳，说明连着的机器人
没人在读（policy 卡住、暂停）。除 `type` 和 `t` 外没有别的字段。`heartbeat_s=None` 关闭心跳。

### `event`

`{"type": "event", "kind": ..., "t": ..., **fields}`：运行机器人的程序用 `event()` 发出的内容。

## 事件

`event(kind, **fields)` 在调用时就把 `fields` 转成 JSON：numpy 数组和标量变成列表和数字，枚举变成
它的值，NaN 和无穷大变成 `null`。其他东西（`Path`、dataclass、非字符串的键）在调用方抛出
`TypeError`，不会留到监视器线程上才出错。`type`、`kind` 和 `t` 是保留字段，抛出 `ValueError`。

hiBench 发这些事件：

| `kind` | 字段 | 时机 |
|---|---|---|
| `run_start` | `run_id`（str，`"<主机名>:<开始时间>"`）、`benchmark`（str，套件名）、`policy`（str）、`tasks`（int 列表，这次运行的任务 id）、`meta`（dict，这次运行的 meta：spec、版本、主机、开始时间等）；都是可选的，客户端要能处理缺失或 `null` | 第一个 episode 之前，一次 |
| `episode_start` | `task_id`（int）、`trial`（int）、`seed`（int 或 `null`）、`instruction`（str）、`max_steps`（int 或 `null`）、`max_wall_s`（float 或 `null`） | 每个 episode 之前。重置 `step` 和 `refused` |
| `episode_end` | `record`：这个 episode 的 `EpisodeRecord`，转成 dict（`task_id`、`trial`、`seed`、`steps`、`success`、`reward`、`wall_s`、`ended`、`error`、`self_success`、`self_summary`、`self_metrics`、`sim_s`、`metrics`、`action_modes`） | 每个 episode 之后 |
| `run_end` | `summary`（dict，Ctrl-C 中断时是 `null`）、`interrupted`（bool） | 最后一次（Ctrl-C 之后也发） |

其他程序可以发自己的事件；监视器对所有 `kind` 一视同仁。

## 慢客户端、丢弃和断开

监视器在控制线程上的回调只比较一次时间、往队列里追加一项。监视器自己的线程生成消息、编码 JPEG、
不阻塞地写给每个客户端。

- state、frame、command 和 heartbeat：每个客户端一个长度 16 的队列；客户端读得太慢时丢最旧的。
  查看器总能拿到最新的画面，延迟不会越积越大。
- 已连接的客户端不会丢事件，事件和其他消息的顺序也保持不变。落后超过 `max_event_backlog`（10000）
  条事件的客户端会被断开，所以它收到的事件没有缺口。
- 监视器线程跟不上控制循环时，跳过采样（保留最新的 16 个），从不跳过事件。
- `close()` 最多再花 1 秒发完排队的事件，然后关闭所有连接（客户端读到 EOF），删除 socket。

## Python 客户端示例

```python
import base64, io, json, socket
from PIL import Image

sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
sock.connect("/run/user/1000/hirobot/live.sock")
for line in sock.makefile("rb"):
    msg = json.loads(line)
    if msg["type"] == "hello":
        print("robot", msg["robot"], "protocol", msg["version"])
    elif msg["type"] == "state":
        print(f"step {msg['step']}, refused {msg['refused']}", msg.get("joint_pos"))
    elif msg["type"] == "frame":
        img = Image.open(io.BytesIO(base64.b64decode(msg["jpeg"])))
        img.save(f"{msg['camera']}.jpg")
    elif msg["type"] == "event":
        print("event", msg["kind"], {k: v for k, v in msg.items() if k not in ("type", "kind", "t")})
print("monitor closed")
```
