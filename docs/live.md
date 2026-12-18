# Watch a robot live

English | [简体中文](./live.zh-CN.md)

`hirobot.record.live` lets another process watch a running robot: its state, its
camera frames as small JPEGs, the commands it gets, and events the program
running it sends (an evaluation's episodes, for example). The monitor serves a
Unix socket; a viewer such as hiUI connects to it. Watching never commands the
robot and never slows the control loop.

- [Install](#install)
- [Start a monitor](#start-a-monitor)
- [Connecting](#connecting)
- [Messages](#messages)
- [Events](#events)
- [Slow clients, drops and disconnects](#slow-clients-drops-and-disconnects)
- [A client in Python](#a-client-in-python)

## Install

```bash
pip install 'hirobot[live]'   # Pillow, for the JPEG frames
```

Without Pillow, `import hirobot.record.live` raises `ImportError` naming that
extra.

## Start a monitor

```python
from hirobot.record.live import LiveMonitor, attach

mon = attach(robot, "/run/user/1000/hirobot/live.sock")   # LiveMonitor(path).bind(robot)
...                                                       # the control loop runs as usual
mon.event("episode_start", task_id="pick", trial=0)
mon.close()
```

| Call | Meaning |
|---|---|
| `LiveMonitor(path, *, state_hz=5, frame_hz=5, max_side=320, quality=70, cameras=None, max_clients=4, heartbeat_s=1.0, max_event_backlog=10000, tactile_full=False)` | Opens the socket at once, bound to no robot. `cameras=None` sends every camera, `()` none. `tactile_full` also sends whole tactile arrays (see [`state`](#state)) |
| `bind(robot) -> LiveMonitor` | Listens to `robot` (the outermost one, as `add_listener` takes it). A robot bound before is let go first, so one monitor serves a whole run with a new robot per task. Resets the step and refusal counts. Works on a robot not connected yet or no longer connected |
| `unbind()` | Stops listening; the socket stays open |
| `event(kind, **fields)` | Sends an event to every client. Never blocks; safe from any thread. See [Events](#events) |
| `close()` | Stops listening, sends the queued events (up to 1 s), disconnects the clients and removes the socket file. Safe to call twice; also `with LiveMonitor(...) as mon:` |
| `attach(robot, path, **opts)` | `LiveMonitor(path, **opts).bind(robot)` |
| `default_path(name="live")` | `$XDG_RUNTIME_DIR/hirobot/<name>-<pid>.sock`, or `<tmp>/hirobot-<uid>/...` without `XDG_RUNTIME_DIR` |

The socket's parent directory is created (mode 0700) when missing; the socket
is mode 0600, so only the same user can connect. A socket left at `path` by a
process that is gone is replaced. A regular file at `path`, or a socket another
process listens on, raises `FileExistsError`. `close()` removes the socket file
only if it is still the one this monitor made.

## Connecting

Connect a `SOCK_STREAM` socket to the path (`AF_UNIX`). The monitor writes
UTF-8 JSON, one object per line (`\n`), and reads nothing: a client only reads,
and closes the socket to leave.

When `max_clients` clients are already connected, a new client's `connect()`
still succeeds, but it gets no `hello`: the monitor accepts the connection and
closes it at once without sending anything. A client that reads EOF before any
`hello` can take it that the monitor is full.

The longest line is a `frame`. Its length depends on `max_side`, `quality` and
the picture, not on the camera's own resolution. With the defaults
(`max_side=320`, `quality=70`) a line is typically 5 to 30 KB (hiBench measured
about 13 KB), and about 80 KB in the worst case (every pixel noise). A client
that caps a line at 1 MB has plenty of margin with the defaults. Raising the
two options can go past 1 MB: a line is at most about the encoded pixel count
times about 0.75 bytes per pixel at `quality=70`, or 1.6 at `quality=95`. For
example, `max_side=800, quality=95` gives about 1 MB in the worst case and
`max_side=1024, quality=95` about 1.6 MB. The code sets no hard limit on a line.
Other messages are short; only events the caller sends with `event()` can be
long (they carry whatever fields were given).

Every message has `type` and `t` (the host's `time.time()` when the monitor
made it). Ignore types and fields you do not know: new ones may be added
without raising the version.

## Messages

### `hello`

The first message on every connection.

| Field | Meaning |
|---|---|
| `version` | Protocol version, `1`. Raised only for a change that breaks a client |
| `hirobot` | hiRobot's version |
| `robot` | The bound robot's embodiment name, `null` when none is bound |
| `opts` | The monitor's options (`state_hz`, `frame_hz`, `max_side`, `quality`, `cameras`, `max_clients`, `heartbeat_s`, `max_event_backlog`, `tactile_full`) |
| `force_sensors` | The bound robot's `Embodiment.force_sensors`, each as in its config (fields left at their default are left out); `[]` when it has none or none is bound |

Right after `hello` a client gets the last `run_start` and `episode_start`
events again (and `episode_end` / `run_end` when one came after them), so a
viewer that connects in the middle of a run knows what is running.

### `state`

At most `state_hz` a second, from the robot's `get_observation()` calls. A
robot nobody reads sends none (see `heartbeat`).

The monitor only passes on the observations the policy reads itself (top-level
`get_observation()` calls) and never samples the robot on its own. When the
policy reads no observations (hiBench's built-in `idle` on a cartesian arm
only calls `idle_step()`, for example), clients get only heartbeats and
events. A smoke test with `idle` that shows no picture is working as intended.

| Field | Meaning |
|---|---|
| `robot` | Embodiment name |
| `step` | Accepted `send_action` calls since `bind` or the last `episode_start` event. Only accepted `send_action` calls count; hiBench's Evaluator also counts calls such as `idle_step` as steps, so the two numbers may differ. For the exact step count, read `record.steps` in the `episode_end` event, the value hiBench gives |
| `refused` | Refused `send_action` / `hold` calls in the same span (the safety gate, an envelope, a busy or faulted robot) |
| `joint_pos`, `joint_vel`, `joint_torque` | `{joint name: value}` (a list when the lengths differ from the embodiment's joints) |
| `base_orientation`, `base_angular_velocity`, `base_linear_acceleration`, `base_position`, `base_linear_velocity`, `base_frame`, `instruction` | As in `Observation`, when the robot has them |
| `ee_poses`, `gripper` | `{name: value}`, when not empty |
| `wrench` | `{sensor: [fx, fy, fz, tx, ty, tz]}`, when the robot has wrench readings |
| `tactile` | `{sensor: {"sum", "max"}}` over the cells that have a number, with `"regions": {pad: {"sum", "max"}}` when the sensor has a `layout`. Integers for `raw` units, 2 decimals for N / kPa |
| `tactile_full` | Only with `tactile_full=True`, at most 5 times a second: `{sensor: {"shape": [...], "data": [...]}}`, the whole array flattened row-major, rounded as `tactile`. When it is longer than 16 KB of JSON, the next one waits a second; it is never cut |
| `stamps` | `{source: {"t": robot clock, "seq": reading number}}`; each force sensor is a source |

Numbers that are NaN or infinite are `null`.

### `frame`

At most `frame_hz` rounds a second; each round sends one message per camera
that has a new frame (by `stamps[camera].seq`).

Frames come from the same observations as `state`: only the ones the policy
reads with a top-level `get_observation()`. The monitor never grabs a frame
itself, so a policy that reads no observations (hiBench's `idle`) sends no
frames.

| Field | Meaning |
|---|---|
| `camera` | Camera name |
| `seq` | The frame's `stamps[camera].seq`, `null` without a stamp |
| `width`, `height` | The camera image's size |
| `encoded_width`, `encoded_height` | The JPEG's size: the longest side at most `max_side` |
| `jpeg` | The JPEG, base64 |

### `command`

Each refused command, and accepted ones at most `state_hz` a second.

| Field | Meaning |
|---|---|
| `robot_t` | The robot's clock when the call started |
| `call` | `send_action` or `hold` |
| `accepted`, `reason` | Whether it went through; the error message when not |
| `lease`, `priority` | The command lease (`caller`, `layer_skill`, `takeover`), `null` for a direct call |
| `step`, `refused` | The counts after this command |
| `action` | `mode`, `joint_target` / `joint_velocity` by joint name, `ee_targets`, `gripper`, `base_velocity`, `base_target`, `parts`; `null` for `hold` |

### `heartbeat`

Sent to a client that has been sent nothing for `heartbeat_s` (1 s by
default), timed per client. A client that gets neither data nor heartbeats for
a few `heartbeat_s` can treat the monitor as gone; one that gets only
heartbeats is connected to a robot nobody is reading (a stalled policy, a
pause). No fields besides `type` and `t`. `heartbeat_s=None` turns it off.

### `event`

`{"type": "event", "kind": ..., "t": ..., **fields}`: what the program
running the robot sends with `event()`.

## Events

`event(kind, **fields)` converts `fields` to JSON when it is called: numpy
arrays and scalars become lists and numbers, enums their values, NaN and
infinities `null`. Anything else (a `Path`, a dataclass, a non-string key)
raises `TypeError` in the caller, never later on the monitor thread.
`type`, `kind` and `t` are reserved and raise `ValueError`.

hiBench sends these kinds:

| `kind` | Fields | When |
|---|---|---|
| `run_start` | `run_id` (str, `"<host>:<start time>"`), `benchmark` (str, the suite's name), `policy` (str), `tasks` (list of int, the task ids this run covers), `meta` (dict, the run's meta: spec, versions, host, start time and more); all optional, so a client must handle a missing field or `null` | Once, before the first episode |
| `episode_start` | `task_id` (int), `trial` (int), `seed` (int or `null`), `instruction` (str), `max_steps` (int or `null`), `max_wall_s` (float or `null`) | Before each episode. Resets `step` and `refused` |
| `episode_end` | `record`: the episode's `EpisodeRecord` as a dict (`task_id`, `trial`, `seed`, `steps`, `success`, `reward`, `wall_s`, `ended`, `error`, `self_success`, `self_summary`, `self_metrics`, `sim_s`, `metrics`, `action_modes`) | After each episode |
| `run_end` | `summary` (dict, `null` when interrupted by Ctrl-C), `interrupted` (bool) | Once, at the end (also after Ctrl-C) |

Other programs may send their own kinds; the monitor treats them all alike.

## Slow clients, drops and disconnects

The monitor's callbacks on the control thread only compare a time and append
to a queue. A thread of the monitor builds the messages, encodes the JPEGs and
writes them to each client without blocking.

- State, frames, commands and heartbeats: each client has a queue of 16; when a
  client reads too slowly, the oldest are dropped. A viewer always gets the
  newest picture, not a growing delay.
- Events are never dropped for a connected client, and keep their order with
  the other messages. A client more than `max_event_backlog` (10000) events
  behind is disconnected instead, so the events it did get have no gaps.
- When the monitor thread falls behind the control loop, it skips samples
  (the newest 16 are kept), never events.
- `close()` keeps sending the queued events for up to 1 s, then closes every
  connection (the client sees EOF) and removes the socket.

## A client in Python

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
