"""``force_sensors:`` in simulation: a wrist wrench and fingertip touch sensors in MuJoCo."""

from __future__ import annotations

import textwrap
from pathlib import Path

import numpy as np
import pytest

from hirobot import Action, ControlMode, load_embodiment, make_robot

mujoco = pytest.importorskip("mujoco")

# A one-joint arm with a 2 kg tool held level, and a 1 kg box resting on a pad
# fixed to the world. The tool's wrist site has z up; its weight pulls it down. The box
# touches the pad at its four corners, 0.07 m from the centre: the centre site covers them.
ARM_XML = """
<mujoco>
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <worldbody>
    <body name="base" pos="0 0 1">
      <body name="link">
        <joint name="j" axis="0 1 0" armature="0.1"/>
        <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
        <body name="tool" pos="0.3 0 0">
          <geom size="0.03" mass="2"/>
        </body>
      </body>
    </body>
    <body name="pad" pos="1 0 0.01">
      <geom type="box" size="0.1 0.1 0.01" mass="1"/>
    </body>
    <body name="box" pos="1 0 0.08">
      <freejoint/>
      <geom type="box" size="0.05 0.05 0.05" mass="1"/>
    </body>
  </worldbody>
  <actuator><motor joint="j"/></actuator>
</mujoco>
"""


def _write(tmp_path, reference="sensor"):
    (tmp_path / "arm.xml").write_text(ARM_XML)
    body = tmp_path / "arm.yaml"
    body.write_text(textwrap.dedent(f"""\
        device: body
        control_hz: 100
        floating_base: false
        joints: [{{name: j}}]
        force_sensors:
          - {{name: wrist, kind: wrench, link: tool, reference: {reference}, force_range: [-50, 50]}}
          - name: pad
            kind: tactile
            units: N
            labels: [centre, corner]
            sim:
              - {{link: pad, pos: [0, 0, 0.01], radius: 0.08}}
              - {{link: pad, pos: [0.09, 0.09, 0.01], radius: 0.005}}
        model:
          mjcf: {tmp_path / "arm.xml"}
          kp: 3000
          kd: 100
        """))
    return body


def _robot(body, **sim):
    return make_robot({"assembly": {"name": "one", "parts": {"body": {"from": str(body)}}},
                       "sim": {"viewer": False, "realtime": False, "ramp_seconds": 0.0, **sim}})


def _settle(robot, steps=300):
    robot.connect()
    act = Action(mode=ControlMode.POSITION, joint_target=np.zeros(1))
    for _ in range(steps):
        robot.send_action(act)
    return robot.get_observation()


def test_the_embodiment_lists_the_sensors(tmp_path):
    emb = load_embodiment(str(_write(tmp_path)))
    assert [(f.name, f.kind, f.shape) for f in emb.force_sensors] == [
        ("wrist", "wrench", [6]), ("pad", "tactile", [2])]


@pytest.mark.parametrize("sim", [{}, {"scene": None}])
def test_wrist_wrench_reads_the_tool_weight_and_touch_reads_the_box(tmp_path, sim):
    robot = _robot(_write(tmp_path), **sim)
    try:
        obs = _settle(robot)
    finally:
        robot.disconnect()
    w = obs.wrench["wrist"]
    assert w.shape == (6,) and w.dtype == np.float64
    # The tool (2 kg) pulls the sensor down: what the subtree exerts on the sensor.
    assert w[2] == pytest.approx(-2 * 9.81, abs=0.2)
    assert abs(w[0]) < 0.5 and abs(w[1]) < 0.5
    t = obs.tactile["pad"]
    assert t.shape == (2,) and t.dtype == np.float32
    assert t[0] == pytest.approx(9.81, rel=0.05)  # the 1 kg box on the centre site
    assert t[1] == 0.0                             # nothing on the corner
    assert obs.stamps["wrist"] == obs.stamps["body"] == obs.stamps["pad"]


def test_a_child_robot_prefixes_its_sensors(tmp_path):
    body = _write(tmp_path)
    one = tmp_path / "one.yaml"
    one.write_text(f"assembly: {{name: one, parts: {{body: {{from: {body}}}}}}}\n")
    robot = make_robot({
        "assembly": {"name": "pair", "parts": {
            "left": {"from": str(one)},
            "right": {"from": str(one)}},
            "placement": {"right": {"pose": [0, 3, 0, 0, 0, 0, 1]}}},
        "sim": {"viewer": False, "realtime": False, "ramp_seconds": 0.0}})
    try:
        robot.connect()
        act = Action(mode=ControlMode.POSITION, joint_target=np.zeros(2))
        for _ in range(300):
            robot.send_action(act)
        obs = robot.get_observation()
    finally:
        robot.disconnect()
    assert sorted(obs.wrench) == ["left/wrist", "right/wrist"]
    assert sorted(obs.tactile) == ["left/pad", "right/pad"]
    for side in ("left", "right"):
        assert obs.wrench[f"{side}/wrist"][2] == pytest.approx(-2 * 9.81, abs=0.2)
        assert obs.tactile[f"{side}/pad"][0] == pytest.approx(9.81, rel=0.05)
        assert f"{side}/wrist" in obs.stamps


def test_reference_base_turns_the_wrench_into_the_base_frame(tmp_path):
    # Hold the arm pitched 90 deg: in the tool frame gravity is along x, in the base along z.
    (tmp_path / "b").mkdir()
    robot = _robot(_write(tmp_path, reference="sensor"))
    base = _robot(_write(tmp_path / "b", reference="base"))
    out = []
    for r in (robot, base):
        try:
            r.connect()
            act = Action(mode=ControlMode.POSITION, joint_target=np.array([np.pi / 2]))
            for _ in range(500):
                r.send_action(act)
            out.append(r.get_observation().wrench["wrist"])
        finally:
            r.disconnect()
    sensor, in_base = out
    assert abs(sensor[2]) < 0.5 and abs(sensor[0]) == pytest.approx(2 * 9.81, abs=0.3)
    assert in_base[2] == pytest.approx(-2 * 9.81, abs=0.3)


def test_a_simulated_tactile_sensor_reads_in_newton(tmp_path):
    # The device file declares the real sensor's units (raw counts); a MuJoCo touch is in N.
    body = _write(tmp_path)
    body.write_text(body.read_text().replace("units: N", "units: raw"))
    assert {f.name: f.units for f in load_embodiment(str(body)).force_sensors}["pad"] == "raw"
    robot = _robot(body)
    try:
        assert {f.name: f.units for f in robot.embodiment.force_sensors}["pad"] == "N"
    finally:
        robot.disconnect()


H1_INSPIRE_MJCF = Path("~/.cache/hirobot/assets/unitree_ros/robots/h1_description/mjcf/"
                       "h1_with_hand.xml").expanduser()
REPO = Path(__file__).resolve().parents[1]


@pytest.mark.skipif(not H1_INSPIRE_MJCF.is_file(),
                    reason="H1 models not downloaded (hirobot assets fetch unitree_h1)")
def test_inspire_fingers_read_the_bar_they_close_on(monkeypatch):
    monkeypatch.chdir(REPO)  # the example's scene path is from the repository root
    robot = make_robot("examples/unitree_h1_inspire_grip.yaml",
                       sim={"realtime": False, "ramp_seconds": 0.0})
    try:
        robot.connect()
        names = robot.embodiment.joint_names
        q = np.array(robot.get_observation().joint_pos)
        for _ in range(150):  # let the arms settle at their start pose (3 s at 50 Hz)
            robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q))
        q = np.array(robot.get_observation().joint_pos)
        out = {}
        for value in (1.0, 0.0):  # open, then closed
            for i, n in enumerate(names):
                if "_hand_" in n:
                    q[i] = value
            for _ in range(800):
                robot.send_action(Action(mode=ControlMode.POSITION, joint_target=q))
            out[value] = robot.get_observation().tactile
    finally:
        robot.disconnect()
    for side in ("left", "right"):
        assert not out[1.0][f"{side}_hand_force"].any()
        closed = out[0.0][f"{side}_hand_force"]
        assert closed.shape == (6,)
        assert (closed[:4] > 5.0).all() and closed[5] > 5.0  # four fingers, thumb base


@pytest.mark.parametrize("config, names", [
    ("unitree_g1_dex3", ["left_hand_pressure", "right_hand_pressure"]),
    ("unitree_h1_inspire", ["left_hand_force", "right_hand_force"]),
    ("ur_ur5e_robotiq", ["tcp_force"]),
])
def test_shipped_robots_declare_their_sensors(config, names):
    emb = load_embodiment(config)
    assert [f.name for f in emb.force_sensors] == names


def test_a_hand_reading_reaches_the_robot_observation():
    # A hand driver's tactile reading goes to Observation.tactile as <hand>_<name>.
    from hirobot import Observation
    from hirobot.assembly.robot_assembly import _merge_ee
    from hirobot.core.stamps import Stamp
    from hirobot.devices.end_effector import JointsState

    obs = Observation()
    state = JointsState(q=np.zeros(7), dq=np.zeros(7), tau=np.zeros(7), stamp=Stamp(1.0, 3),
                        tactile={"pressure": np.ones((9, 12), np.float32)})
    _merge_ee(obs, "left_hand", state)
    assert obs.tactile["left_hand_pressure"].shape == (9, 12)
    assert obs.stamps["left_hand_pressure"] == obs.stamps["left_hand"] == Stamp(1.0, 3)
