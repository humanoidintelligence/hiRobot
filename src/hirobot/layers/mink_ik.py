"""``mink_ik``: end-effector targets to joint targets by differential IK.

A passive :class:`~hirobot.control.layer.Layer`: each ``send_action`` in
``CARTESIAN`` or ``CARTESIAN_DELTA`` runs a few `mink <https://github.com/kevinzakka/mink>`_
QP steps on a MuJoCo model of the robot and sends one ``POSITION`` action with
every joint to the robot below (through ``inner.send_action``, so the gate
there checks it). Every other mode passes through unchanged.

Config (``layers:`` entry)::

    layers:
      - type: mink_ik
        model: ~/models/arm.xml        # MJCF, or a config whose one body has model: mjcf:
        frames:                        # optional: default every end-effector with a frame
          tcp: {name: wrist_3_link, type: body}   # type: body | site | geom

**Frame.** Targets and the ``ee_poses`` this layer reports are in the robot's
base frame: the root body of the tree the joints are on (a humanoid's pelvis,
an arm's base link), the frame the MuJoCo driver reports ``ee_poses`` in. On an
assembly simulated in one shared world (``franka_ur5e_dual`` with ``sim:``) the
joints are on several trees, one per part, and the frame is the assembly's:
each part's root body placed by its fixed ``placement:`` pose
(``RobotAssembly.part_frame``), as the assembly's own ``ee_poses`` are. The model then is the world's (``RobotAssembly.model``),
names prefixed by part: ``frames: {left/ee: {name: left/fr3_link7}}``. A
floating base's free joint is frozen (a constraint in the QP) and never solved
for; since targets are relative to the base, the base pose does not enter.
``base: <MJCF body>`` puts targets and ``ee_poses`` in that body's frame
instead (``torso_link`` on a G1 whose waist a whole-body controller moves).
Every frame must be below it; the joints not below it (waist, legs, and the
joints of that body itself) are frozen, since they do not move a frame relative to it.

**Frozen joints.** Joints the robot below lists in its ``POSITION`` mode's
``ignored_joints`` (``Embodiment.action_mode_info``; legs and waist under a
whole-body controller) are frozen too: the IK does not move them, since the
robot would not follow. They stay at the measured value of the last re-seed.

**Speed.** ``max_ee_speed: [m/s, rad/s]`` caps how far each end-effector's
target moves per command (``dt``): a far ``CARTESIAN`` target is approached
over several commands, a large ``CARTESIAN_DELTA`` is cut short.

**Targets.** ``CARTESIAN``: ``ee_targets[name]`` is a pose ``[x, y, z, qx, qy,
qz, qw]``. ``CARTESIAN_DELTA``: ``[dx, dy, dz, dax, day, daz]`` per tick,
position plus an axis-angle rotation applied in the base frame, added to the
last target of that end-effector (not to the measured pose, so a small delta is
not lost to tracking error). An end-effector the action does not name keeps its
last target, i.e. stays where it is, except one whose frame is on the same
model body as a named one (a UR's ``tcp`` and the gripper on its flange): that
one moves with it. The targets are seeded from the measured
pose on first use, after :meth:`reset`, after :meth:`hold` and after a
passed-through command. ``joint_names`` / ``joint_target`` may set joints the
IK model does not have (``direct_joints``, e.g. fingers); ``gripper`` is passed on.

**Failures.** A solver error or a non-finite solution sends the previous joint
target again (logged), never raises. An unreachable target is not an error: the
IK moves as close as the limits allow.

Needs ``pip install 'hirobot[ik]'`` (mink >= 1.4, Python >= 3.11); both are
imported when the layer is built, not when ``hirobot`` is.
"""

from __future__ import annotations

import logging
import os
import threading
import time
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

import numpy as np

from hirobot.control.layer import Layer
from hirobot.control.safety import SafetyError
from hirobot.core.robot import Robot
from hirobot.core.types import Action, ControlMode, Observation
from hirobot.geometry.transforms import (
    axis_angle_to_quat,
    pose_compose,
    pose_inverse,
    quat_conjugate,
    quat_multiply,
    quat_normalize,
    quat_to_axis_angle,
)
from hirobot.loading.registry import register_layer

logger = logging.getLogger(__name__)

IK_MODES = (ControlMode.CARTESIAN, ControlMode.CARTESIAN_DELTA)
FRAME_TYPES = ("body", "site", "geom")
_IDENTITY = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
_INSTALL = "pip install 'hirobot[ik]'"

#: :meth:`MinkIkLayer.check_reachable` defaults: the tolerances (metres, radians;
#: the same as the MCP tool ``move_to_pose``), the most QP steps, and how many
#: steps without the error shrinking by ``CHECK_MIN_STEP`` (m or rad) end it.
CHECK_POSITION_TOL = 0.01
CHECK_ORIENTATION_TOL = 0.1
CHECK_MAX_ITERATIONS = 300
CHECK_PATIENCE = 20
CHECK_MIN_STEP = 1e-5
#: The check's posture weight: weak, so the redundant joints may move as far as
#: reaching needs, but enough to keep the QP well posed.
CHECK_POSTURE_COST = 1e-4
#: The largest joint change of one check step (rad or m). With no velocity limit a
#: far target would make a full Gauss-Newton step overshoot; a longer step is
#: scaled down (towards zero, so it stays inside the joint limits).
CHECK_MAX_STEP = 0.2


def _import_ik() -> Tuple[Any, Any]:
    try:
        import mink
        import mujoco
    except ImportError as exc:
        raise ImportError(f"the mink_ik layer needs mink and mujoco (Python >= 3.11): "
                          f"{_INSTALL} ({exc})") from exc
    return mink, mujoco


def _frozen_dofs_limit(mink: Any, nv: int, dofs: Sequence[int]) -> Any:
    """A mink limit that keeps ``dofs`` where they are: ``dq[d] <= 0`` and ``-dq[d] <= 0``.

    Works with every mink from 0.0.13 (``mink.limits.Limit``), unlike
    ``DofFreezingTask`` (mink 1.x only).
    """
    from mink.limits import Constraint, Limit

    rows = np.zeros((len(dofs), nv))
    rows[np.arange(len(dofs)), list(dofs)] = 1.0
    G = np.vstack([rows, -rows])
    h = np.zeros(2 * len(dofs))

    class FrozenDofs(Limit):
        def compute_qp_inequalities(self, configuration: Any, dt: float) -> Any:
            return Constraint(G=G, h=h)

    return FrozenDofs()


def resolve_model(model: Any) -> str:
    """An MJCF path, from a file path or from a config whose one body has ``model: mjcf:``."""
    if not isinstance(model, str) or not model:
        raise ValueError("mink_ik: model: must be an MJCF path or a robot config name")
    path = os.path.expanduser(model)
    is_config = path.endswith((".yaml", ".yml"))
    if not is_config and (os.path.isfile(path) or path.endswith(".xml")):
        return path
    from hirobot.loading.build import only_body
    from hirobot.loading.tree import load_robot

    _, dev = only_body(load_robot(path if is_config else model), "mink_ik model:")
    body_model = dev.fields.get("model") or {}
    mjcf = body_model.get("mjcf")
    if not mjcf and body_model.get("urdf"):
        raise ValueError(f"mink_ik: model: {model} has only a urdf; mink_ik needs an mjcf")
    if not mjcf:
        raise ValueError(f"mink_ik: model: {model!r} has no body model: mjcf:")
    return os.path.expanduser(str(mjcf))


def _wxyz(q: np.ndarray) -> np.ndarray:
    return np.array([q[3], q[0], q[1], q[2]])


def _quat_angle(a: np.ndarray, b: np.ndarray) -> float:
    """The rotation angle (rad, 0 .. pi) between unit quaternions ``a`` and ``b``."""
    return float(2.0 * np.arccos(min(1.0, abs(float(np.dot(a, b))))))


def _xyzw(q: np.ndarray) -> np.ndarray:
    return np.array([q[1], q[2], q[3], q[0]])


@register_layer("mink_ik")
class MinkIkLayer(Layer):
    """End-effector pose targets to joint ``POSITION`` targets with mink.

    Args:
        inner: The robot below.
        model: MJCF of the robot (path, ``~`` expanded), or the name / path of
            a config whose one body has ``model: mjcf:`` (``unitree_g1``). If
            left out, the MuJoCo model of a simulated robot below
            (``inner.model``) is used on :meth:`connect`; a real robot needs it.
        frames: End-effector name -> ``{name: <MJCF body/site/geom>, type:
            body|site|geom}``. Default: every end-effector of the embodiment
            with a ``frame`` (its body plus offset).
        dt: Seconds one ``send_action`` integrates; default one control period
            (``1 / embodiment.control_hz``).
        iterations: QP steps per ``send_action`` (each ``dt / iterations``).
        position_cost / orientation_cost: Weights of the end-effector tasks.
        posture_cost: Weight pulling every joint towards the pose at the last
            re-seed, which keeps the redundant joints (legs, waist) still.
        damping: Damping of the QP (``mink.solve_ik``).
        lm_damping: Levenberg-Marquardt damping of the end-effector tasks.
        max_joint_velocity: rad/s (or m/s) per joint in the velocity limit;
            ``None`` turns the limit off.
        joint_limits: Keep the solution inside the model's joint ranges.
        solver: QP solver name for qpsolvers (``daqp`` comes with mink).
        base: MJCF body the targets and ``ee_poses`` are relative to; default
            the robot's base (the root body of the tree the joints are on).
        max_ee_speed: ``[linear m/s, angular rad/s]`` an end-effector target
            may move; ``None`` (default) does not limit it.
    """

    def __init__(self, inner: Robot, model: Optional[str] = None,
                 frames: Optional[Mapping[str, Mapping[str, Any]]] = None, *,
                 dt: Optional[float] = None, iterations: int = 3,
                 position_cost: float = 1.0, orientation_cost: float = 0.5,
                 posture_cost: float = 1e-2, damping: float = 1e-3, lm_damping: float = 1e-3,
                 max_joint_velocity: Optional[float] = 3.0, joint_limits: bool = True,
                 solver: str = "daqp", base: Optional[str] = None,
                 max_ee_speed: Optional[Any] = None) -> None:
        super().__init__(inner)
        if ControlMode.POSITION not in tuple(self.inner.action_modes):
            raise ValueError("mink_ik: the robot below must take POSITION actions")
        self._mink, self._mujoco = _import_ik()
        self._frames = self._frame_specs(frames)
        self._same_body = self._same_body_map()  # end-effector -> others on its body
        hz = self.inner.embodiment.control_hz
        self._dt = float(dt) if dt is not None else (1.0 / hz if hz else 0.02)
        if self._dt <= 0 or int(iterations) < 1:
            raise ValueError("mink_ik: dt must be > 0 and iterations >= 1")
        self._iterations = int(iterations)
        self._costs = (float(position_cost), float(orientation_cost), float(posture_cost))
        self._damping, self._lm_damping = float(damping), float(lm_damping)
        self._max_vel = None if max_joint_velocity is None else float(max_joint_velocity)
        self._joint_limits = bool(joint_limits)
        self._solver = str(solver)
        if base is not None and (not isinstance(base, str) or not base):
            raise ValueError("mink_ik: base: must be an MJCF body name")
        self._base = base
        self._max_ee_speed: Optional[Tuple[float, float]] = None
        if max_ee_speed is not None:
            speed = np.asarray(max_ee_speed, dtype=float).reshape(-1)
            if speed.shape != (2,) or not np.all(np.isfinite(speed)) or np.any(speed <= 0):
                raise ValueError("mink_ik: max_ee_speed: must be [m/s, rad/s], both > 0")
            self._max_ee_speed = (float(speed[0]), float(speed[1]))
        self._ik_lock = threading.RLock()
        self._model_ref = model
        self._ik: Optional[Dict[str, Any]] = None  # the model and everything built from it
        self._q: Optional[np.ndarray] = None        # the IK configuration (qpos), commanded
        self._targets: Optional[Dict[str, np.ndarray]] = None  # base frame, per end-effector
        self._last_cmd: Optional[np.ndarray] = None  # last joint target sent (embodiment order)
        self._sent_cmd: Optional[np.ndarray] = None  # what the robot below accepted; None: none
        #: Solve timing and failures since construction (``count``, ``mean_ms``,
        #: ``max_ms``, ``failures``).
        self.stats: Dict[str, float] = {"count": 0, "mean_ms": 0.0, "max_ms": 0.0, "failures": 0}
        if model is not None:
            self._build(self._mujoco.MjModel.from_xml_path(resolve_model(model)))

    # ------------------------------------------------------------ declarations

    @property
    def action_modes(self):  # type: ignore[override]
        modes = tuple(self.inner.action_modes)
        return modes + tuple(m for m in IK_MODES if m not in modes)

    @property
    def cartesian_targets(self):  # type: ignore[override]
        return tuple(self._frames)

    @property
    def direct_joints(self):  # type: ignore[override]
        """The robot's own free joints, plus joints the IK model does not have (fingers)."""
        own = tuple(self.inner.direct_joints)
        if self._ik is None:
            return own
        free = tuple(n for n in self.embodiment.joint_names if n not in self._ik["index"])
        return own + tuple(n for n in free if n not in own)

    # --------------------------------------------------------------- set up

    def _frame_specs(self, frames: Optional[Mapping[str, Any]]) -> Dict[str, Tuple[str, str,
                                                                                 np.ndarray]]:
        """End-effector -> (MJCF name, type, offset pose in that frame)."""
        out: Dict[str, Tuple[str, str, np.ndarray]] = {}
        if frames is None:
            for ee in self.inner.embodiment.end_effectors:
                if ee.frame is not None:
                    out[ee.name] = (ee.frame.body, "body",
                                    np.array([*ee.frame.pos, *ee.frame.quat], dtype=float))
            if not out:
                raise ValueError("mink_ik: the robot has no end-effector with a frame; "
                                 "give frames: {<ee>: {name: <body or site>, type: body}}")
            return out
        if not isinstance(frames, Mapping) or not frames:
            raise ValueError("mink_ik: frames: must map end-effector names to "
                             "{name: <body or site>, type: body|site|geom}")
        for ee, spec in frames.items():
            if not isinstance(spec, Mapping) or not isinstance(spec.get("name"), str):
                raise ValueError(f"mink_ik: frames.{ee} needs name: (an MJCF body / site / geom)")
            unknown = sorted(set(spec) - {"name", "type"})
            kind = spec.get("type", "body")
            if unknown or kind not in FRAME_TYPES:
                raise ValueError(f"mink_ik: frames.{ee} takes name and type ({'|'.join(FRAME_TYPES)})"
                                 f", got {dict(spec)!r}")
            out[str(ee)] = (spec["name"], kind, _IDENTITY.copy())
        return out

    def _build(self, model: Any) -> None:
        """Map joints and frames in ``model``; set up the tasks and limits."""
        mink, mj = self._mink, self._mujoco
        names = self.inner.embodiment.joint_names
        index: Dict[str, int] = {}
        qadr: List[int] = []
        jids: List[int] = []
        vel: Dict[str, float] = {}
        for i, name in enumerate(names):
            jid = -1
            for cand in (name, f"{name}_joint"):  # as the MuJoCo driver matches them
                jid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, cand)
                if jid >= 0:
                    break
            if jid < 0 or int(model.jnt_type[jid]) not in (int(mj.mjtJoint.mjJNT_HINGE),
                                                           int(mj.mjtJoint.mjJNT_SLIDE)):
                continue
            index[name] = i
            qadr.append(int(model.jnt_qposadr[jid]))
            jids.append(jid)
            if self._max_vel is not None:
                vel[model.joint(jid).name] = self._max_vel
        if not index:
            raise ValueError(f"mink_ik: none of the robot's joints ({names[:3]}...) is in the "
                             "IK model (as <name> or <name>_joint)")
        missing = []
        for ee, (fname, kind, _) in self._frames.items():
            obj = getattr(mj.mjtObj, f"mjOBJ_{kind.upper()}")
            if mj.mj_name2id(model, obj, fname) < 0:
                missing.append(f"{ee}: {kind} {fname!r}")
        if missing:
            raise ValueError(f"mink_ik: frame(s) not in the IK model: {missing}")
        below_base = None  # with base:, the bodies of its subtree
        base_id = -1
        if self._base is not None:
            base_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, self._base)
            if base_id < 0:
                raise ValueError(f"mink_ik: base: body {self._base!r} is not in the IK model")
            below_base = {base_id}
            for b in range(base_id + 1, model.nbody):  # parents come before children
                if int(model.body_parentid[b]) in below_base:
                    below_base.add(b)
            outside = []
            for ee, (fname, kind, _) in self._frames.items():
                fid = mj.mj_name2id(model, getattr(mj.mjtObj, f"mjOBJ_{kind.upper()}"), fname)
                body = fid if kind == "body" else int(
                    model.site_bodyid[fid] if kind == "site" else model.geom_bodyid[fid])
                if body not in below_base:
                    outside.append(ee)
            if outside:
                raise ValueError(f"mink_ik: frame(s) {outside} are not below base: "
                                 f"{self._base!r}")
        # Every other degree of freedom (a free joint, joints the robot does not
        # have, joints the robot ignores under POSITION, and with base: the joints
        # outside its subtree, which do not move a frame relative to it) is frozen:
        # an equality constraint of the QP, never solved for.
        info = self.inner.embodiment.action_mode_info.get(ControlMode.POSITION.value)
        ignored = set(info.ignored_joints) if info is not None else set()
        moving = {int(model.jnt_dofadr[j]) for j, name in zip(jids, index)
                  if name not in ignored and (below_base is None or (
                      int(model.jnt_bodyid[j]) in below_base
                      and int(model.jnt_bodyid[j]) != base_id))}
        frozen = [d for d in range(model.nv) if d not in moving]
        pos_cost, ori_cost, posture_cost = self._costs
        limits: List[Any] = [_frozen_dofs_limit(mink, model.nv, frozen)] if frozen else []
        if self._joint_limits:
            limits.append(mink.ConfigurationLimit(model))
        if vel:
            limits.append(mink.VelocityLimit(model, vel))
        lo = np.where(model.jnt_limited[jids], model.jnt_range[jids, 0], -np.inf)
        hi = np.where(model.jnt_limited[jids], model.jnt_range[jids, 1], np.inf)
        # The joints the robot does not drive stay at qpos0, inside their range: a
        # finger whose qpos0 is off its range (wx250s: 0, range 0.015 .. 0.037) would
        # make every QP infeasible under ConfigurationLimit.
        q0 = model.qpos0.copy()
        for j in range(model.njnt):
            if model.jnt_limited[j] and int(model.jnt_type[j]) in (
                    int(mj.mjtJoint.mjJNT_HINGE), int(mj.mjtJoint.mjJNT_SLIDE)):
                a = int(model.jnt_qposadr[j])
                q0[a] = np.clip(q0[a], *model.jnt_range[j])
        self._ik = {
            "model": model, "index": index, "q0": q0,
            "emb_idx": np.array(list(index.values()), dtype=int),
            "qadr": np.array(qadr, dtype=int), "range": (lo, hi),
            "bases": self._bases(model, jids),
            "tasks": {ee: mink.FrameTask(fname, kind, position_cost=pos_cost,
                                         orientation_cost=ori_cost, lm_damping=self._lm_damping)
                      for ee, (fname, kind, _) in self._frames.items()},
            "posture": mink.PostureTask(model, cost=posture_cost),
            "limits": limits,
            # Frozen dofs: a limit (dq = 0), not mink's DofFreezingTask, which mink
            # 0.0.x lacks (an environment pinned to an older mujoco has only that).
            "freeze": [_frozen_dofs_limit(mink, model.nv, frozen)] if frozen else [],
            "solve": mink.Configuration(model), "fk": mink.Configuration(model),
            # check_reachable's own configuration and tasks: it never touches the ones
            # above, so a check between two commands changes nothing they use.
            "check": {
                "cfg": mink.Configuration(model),
                "tasks": {ee: mink.FrameTask(fname, kind, position_cost=pos_cost,
                                             orientation_cost=ori_cost,
                                             lm_damping=self._lm_damping)
                          for ee, (fname, kind, _) in self._frames.items()},
                "posture": mink.PostureTask(model, cost=CHECK_POSTURE_COST),
                "limits": [mink.ConfigurationLimit(model)] if self._joint_limits else [],
            },
        }

    def _bases(self, model: Any, jids: List[int]) -> Dict[str, Tuple[int, np.ndarray]]:
        """End-effector -> (base body, that body's pose in the robot's frame).

        Default: the root of the tree the first joint is on, at the identity, where
        the MuJoCo driver reports ``ee_poses``. An assembly simulated in one shared
        world has a tree per part (``left/base``, ``right/base``): a frame on the tree
        of a fixed part takes that tree's root, placed by ``part_frame(<part>)``, so
        targets and ``ee_poses`` are in the assembly's frame, as its own
        ``get_observation`` reports them.
        """
        mj = self._mujoco
        if self._base is not None:
            body = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, self._base)
            return {ee: (body, _IDENTITY.copy()) for ee in self._frames}
        first = int(model.body_rootid[model.jnt_bodyid[jids[0]]])
        place = getattr(self.inner, "part_frame", None)
        out: Dict[str, Tuple[int, np.ndarray]] = {}
        for ee, (fname, kind, _) in self._frames.items():
            fid = mj.mj_name2id(model, getattr(mj.mjtObj, f"mjOBJ_{kind.upper()}"), fname)
            body = fid if kind == "body" else int(
                model.site_bodyid[fid] if kind == "site" else model.geom_bodyid[fid])
            root = int(model.body_rootid[body])
            name = model.body(root).name
            pose = None
            if place is not None and "/" in name:
                try:
                    pose = place(name.rsplit("/", 1)[0])
                except KeyError:  # not a part: one model with several trees (aloha)
                    pose = None
            out[ee] = (first, _IDENTITY.copy()) if pose is None else \
                (root, np.asarray(pose, dtype=float))
        return out

    def _same_body_map(self) -> Dict[str, List[str]]:
        """End-effector -> the other end-effectors whose frame is on the same model body."""
        groups: Dict[Tuple[str, str], List[str]] = {}
        for ee, (fname, kind, _) in self._frames.items():
            groups.setdefault((fname, kind), []).append(ee)
        return {ee: [o for o in g if o != ee] for g in groups.values() for ee in g if len(g) > 1}

    def _carry(self, targets: Dict[str, np.ndarray], named: Any) -> Dict[str, np.ndarray]:
        """Move the frames on the body of a named end-effector with it.

        Two frames on one body (a UR's ``tcp`` and a gripper on its flange) are one
        rigid target: an end-effector the action does not name, on the body of one
        it does, gets the target the named one implies, not its last one (which the
        two tasks would otherwise fight over).
        """
        for ee in named:
            for other in self._same_body.get(ee, ()):
                if other in named:
                    continue
                link = pose_compose(targets[ee], pose_inverse(self._frames[ee][2]))
                targets[other] = pose_compose(link, self._frames[other][2])
        return targets

    def _need_ik(self) -> Dict[str, Any]:
        if self._ik is None:
            raise RuntimeError("mink_ik: no IK model yet; call connect() first")
        return self._ik

    # -------------------------------------------------------------- lifecycle

    def connect(self) -> None:
        self.inner.connect()
        if self._ik is not None:
            return
        import copy

        sim_model = getattr(self.inner, "model", None)
        if not isinstance(sim_model, self._mujoco.MjModel):
            raise ValueError("mink_ik: give model: (an MJCF path, or a config whose body has "
                             "model: mjcf:); the robot below is not a MuJoCo simulation")
        with self._ik_lock:
            self._build(copy.copy(sim_model))  # a copy: the simulation's model is not touched

    def reset(self, seed: Optional[int] = None) -> None:
        self.inner.reset(seed)
        self._reseed()

    def hold(self) -> None:
        self.inner.hold()
        self._reseed()

    def _reseed(self) -> None:
        """Forget the targets: the next IK command starts from the measured pose."""
        with self._ik_lock:
            self._q = None
            self._targets = None
            self._last_cmd = None
            self._sent_cmd = None

    @property
    def commanded_ee_poses(self) -> Dict[str, np.ndarray]:
        """Each frame's pose (base frame) at the last joint target sent; empty before one.

        The difference to ``get_observation().ee_poses`` is the robot's tracking
        error (an arm sagging under gravity on PD), not the IK's.
        """
        with self._ik_lock:
            if self._ik is None or self._q is None:
                return {}
            fk = self._ik["fk"]
            fk.update(self._q)
            return self._poses(fk)

    @property
    def commanded_joint_targets(self) -> Optional[Dict[str, float]]:
        """Joint name -> the ``POSITION`` target last sent down for an IK command.

        Covers every joint of that ``POSITION`` action (embodiment names), including
        ``direct_joints`` the action set. A recorder reads it after each command to
        store the IK's joint targets next to the requested ``CARTESIAN`` /
        ``CARTESIAN_DELTA`` action. A solver failure resends the previous target, so
        this keeps that target; a command the robot below refused changes nothing.
        ``None`` before the first IK command and after :meth:`reset`, :meth:`hold`
        or a passed-through command in another mode. A copy: changing it does not
        change the layer.
        """
        with self._ik_lock:
            if self._sent_cmd is None:
                return None
            return {name: float(v)
                    for name, v in zip(self.embodiment.joint_names, self._sent_cmd)}

    # ----------------------------------------------------------------- checks

    def check_reachable(self, targets: Mapping[str, Any], *,
                        position_tolerance: float = CHECK_POSITION_TOL,
                        orientation_tolerance: Optional[float] = CHECK_ORIENTATION_TOL,
                        max_iterations: int = CHECK_MAX_ITERATIONS) -> Dict[str, Any]:
        """Whether the IK can put end effectors at ``targets``, without moving the robot.

        Solves from the measured joint positions on a configuration of its own,
        until every named end effector is within the tolerances, the error stops
        shrinking (:data:`CHECK_PATIENCE` steps without :data:`CHECK_MIN_STEP`), or
        ``max_iterations``. Joint limits apply (if the layer has them); the velocity
        limit does not, and the posture pull is weak. End effectors not named keep
        their measured pose, as with a ``CARTESIAN`` command. Nothing is sent to the
        robot and the layer's own targets do not change.

        It checks IK convergence only: not collisions, not the path there, not
        whether the robot can track it. ``reachable`` does not promise the motion
        succeeds. It starts from the current joints, so it finds the solution (or
        the local minimum) that a move from here would.

        Args:
            targets: End effector -> pose ``[x, y, z, qx, qy, qz, qw]`` in the base
                frame (as ``CARTESIAN``).
            position_tolerance: Metres.
            orientation_tolerance: Radians; ``None`` leaves orientation out of
                ``reachable`` (the error is still reported).
            max_iterations: QP steps at most.

        Returns:
            ``{"reachable": bool, "iterations": int, "end_effectors": {ee:
            {"reachable", "position_m", "orientation_rad"}}}``: ``reachable`` is
            whether every named end effector is; the errors are the solved pose
            against the target.

        Raises:
            ValueError: an unknown end effector, a pose that is not 7 finite
                numbers, a zero quaternion, or a bad tolerance.
            RuntimeError: no IK model yet (before :meth:`connect`).
        """
        goals = self._check_targets(targets)
        pos_tol = float(position_tolerance)
        ori_tol = None if orientation_tolerance is None else float(orientation_tolerance)
        if not pos_tol > 0 or (ori_tol is not None and not ori_tol > 0) or int(max_iterations) < 1:
            raise ValueError("mink_ik: check_reachable: tolerances must be > 0 and "
                             "max_iterations >= 1")
        obs = self.inner.get_observation()
        with self._ik_lock:
            ik = self._need_ik()
            chk = ik["check"]
            mink = self._mink
            q = self._qpos(obs.joint_pos)
            lo, hi = ik["range"]
            q[ik["qadr"]] = np.clip(q[ik["qadr"]], lo, hi)
            cfg = chk["cfg"]
            cfg.update(q)
            # Every frame gets a target: the named ones theirs, the others where they are.
            wanted = self._carry({**self._poses(cfg), **goals}, goals)
            tasks = [chk["posture"]]
            chk["posture"].set_target(q)
            for ee, pose in wanted.items():
                world = pose_compose(pose_compose(self._base_pose(cfg, ee), pose),
                                     pose_inverse(self._frames[ee][2]))
                task = chk["tasks"][ee]
                task.set_target(mink.SE3.from_rotation_and_translation(
                    mink.SO3(_wxyz(world[3:])), world[:3]))
                tasks.append(task)

            def errors() -> Dict[str, Tuple[float, float]]:
                poses = self._poses(cfg)
                return {ee: (float(np.linalg.norm(poses[ee][:3] - g[:3])),
                             _quat_angle(quat_normalize(poses[ee][3:]), g[3:]))
                        for ee, g in goals.items()}

            def within(err: Dict[str, Tuple[float, float]]) -> Dict[str, bool]:
                return {ee: p <= pos_tol and (ori_tol is None or o <= ori_tol)
                        for ee, (p, o) in err.items()}

            # Report the closest configuration seen, not the last one.
            err = best_err = errors()
            best = sum(p + o for p, o in err.values())
            iterations = idle = 0
            while not all(within(err).values()) and iterations < int(max_iterations) \
                    and idle < CHECK_PATIENCE:
                try:
                    v = mink.solve_ik(cfg, tasks, self._dt, self._solver,
                                      damping=self._damping,
                                      limits=(ik["freeze"] + chk["limits"]) or None)
                except Exception as exc:  # noqa: BLE001 - report the best so far
                    logger.warning("mink_ik: check_reachable: IK step failed (%s: %s)",
                                   type(exc).__name__, exc)
                    break
                if not np.all(np.isfinite(v)):
                    break
                biggest = float(np.max(np.abs(v))) * self._dt
                if biggest > CHECK_MAX_STEP:
                    v = v * (CHECK_MAX_STEP / biggest)
                cfg.integrate_inplace(v, self._dt)
                iterations += 1
                err = errors()
                total = sum(p + o for p, o in err.values())
                if total < best - CHECK_MIN_STEP:
                    idle = 0
                else:
                    idle += 1
                if total < best:
                    best, best_err = total, err
        err = best_err
        ok = within(err)
        return {"reachable": all(ok.values()), "iterations": iterations,
                "end_effectors": {ee: {"reachable": ok[ee], "position_m": p, "orientation_rad": o}
                                  for ee, (p, o) in err.items()}}

    def _check_targets(self, targets: Mapping[str, Any]) -> Dict[str, np.ndarray]:
        if not isinstance(targets, Mapping) or not targets:
            raise ValueError("mink_ik: check_reachable: give at least one end effector")
        out = {}
        for ee, value in targets.items():
            if ee not in self._frames:
                raise ValueError(f"mink_ik: check_reachable: unknown end effector {ee!r}; "
                                 f"cartesian_targets: {list(self._frames)}")
            try:
                v = np.asarray(value, dtype=float).reshape(-1)
            except (TypeError, ValueError):
                v = np.zeros(0)
            if v.shape != (7,) or not np.all(np.isfinite(v)):
                raise ValueError(f"mink_ik: check_reachable: {ee} must be 7 finite numbers "
                                 "[x, y, z, qx, qy, qz, qw]")
            if np.linalg.norm(v[3:]) < 1e-6:
                raise ValueError(f"mink_ik: check_reachable: {ee}: the quaternion is (close to) zero")
            out[ee] = np.concatenate([v[:3], quat_normalize(v[3:])])
        return out

    # ---------------------------------------------------------------- sensing

    def _qpos(self, joint_pos: Optional[np.ndarray]) -> np.ndarray:
        """A ``qpos`` of the IK model with the robot's joints from ``joint_pos``."""
        ik = self._need_ik()
        q = ik["q0"].copy()
        if joint_pos is not None:
            measured = np.asarray(joint_pos, dtype=float)[ik["emb_idx"]]
            ok = np.isfinite(measured)
            q[ik["qadr"][ok]] = measured[ok]
        return q

    def _base_pose(self, cfg: Any, ee: str) -> np.ndarray:
        """The world pose of ``ee``'s base frame (the robot's frame), for ``cfg``."""
        root, place = self._ik["bases"][ee]
        data = cfg.data
        body = np.concatenate([data.xpos[root], _xyzw(data.xquat[root])])
        return pose_compose(body, pose_inverse(place))

    def _poses(self, cfg: Any) -> Dict[str, np.ndarray]:
        """Each frame's pose in the base frame, for ``cfg`` (already updated)."""
        out = {}
        for ee, (fname, kind, offset) in self._frames.items():
            T = cfg.get_transform_frame_to_world(fname, kind)
            world = np.concatenate([T.translation(), _xyzw(T.rotation().wxyz)])
            out[ee] = pose_compose(pose_inverse(self._base_pose(cfg, ee)),
                                   pose_compose(world, offset))
        return out

    def get_observation(self) -> Observation:
        obs = self.inner.get_observation()
        if self._ik is None:
            return obs
        with self._ik_lock:
            fk = self._ik["fk"]
            fk.update(self._qpos(obs.joint_pos))
            obs.ee_poses = {**obs.ee_poses, **self._poses(fk)}
        return obs

    # --------------------------------------------------------------- commands

    def _send_action(self, action: Action) -> None:
        if action.mode not in IK_MODES:
            self.inner.send_action(action)
            self._reseed()  # the robot was moved some other way
            return
        with self._ik_lock:
            self._send_ik(action)

    def _seed(self) -> np.ndarray:
        """Start from the measured pose: the IK configuration and the targets."""
        ik = self._need_ik()
        obs = self.inner.get_observation()
        q = self._qpos(obs.joint_pos)
        lo, hi = ik["range"]
        q[ik["qadr"]] = np.clip(q[ik["qadr"]], lo, hi)  # a reading just past a limit
        self._q = q
        cfg = ik["solve"]
        cfg.update(q)
        self._targets = self._poses(cfg)
        ik["posture"].set_target(q)
        cmd = np.asarray(obs.joint_pos, dtype=float).copy()
        cmd[ik["emb_idx"]] = q[ik["qadr"]]
        return cmd

    def _new_targets(self, action: Action) -> Dict[str, np.ndarray]:
        """The targets after ``action`` (base frame); raises ``SafetyError`` for a bad one."""
        targets = dict(self._targets or {})
        unknown = sorted(set(action.ee_targets) - set(self._frames))
        if unknown:
            raise SafetyError(f"mink_ik: no IK frame for end-effector(s) {unknown}; "
                              f"cartesian_targets: {list(self._frames)}")
        delta = action.mode == ControlMode.CARTESIAN_DELTA
        for ee, value in action.ee_targets.items():
            v = np.asarray(value, dtype=float).reshape(-1)
            if v.shape != ((6,) if delta else (7,)):
                want = "[dx, dy, dz, dax, day, daz]" if delta else "[x, y, z, qx, qy, qz, qw]"
                raise SafetyError(f"mink_ik: ee_targets[{ee!r}] must be {want}, got {v.shape}")
            if delta:
                old = targets[ee]
                quat = quat_multiply(axis_angle_to_quat(v[3:]), old[3:])
                targets[ee] = np.concatenate([old[:3] + v[:3], quat_normalize(quat)])
            else:
                targets[ee] = np.concatenate([v[:3], quat_normalize(v[3:])])
            if self._max_ee_speed is not None and ee in (self._targets or {}):
                targets[ee] = self._limit_step(self._targets[ee], targets[ee])
        return self._carry(targets, action.ee_targets)

    def _limit_step(self, old: np.ndarray, new: np.ndarray) -> np.ndarray:
        """``new``, moved back towards ``old`` to within ``max_ee_speed * dt``."""
        lin, ang = (v * self._dt for v in self._max_ee_speed)
        step = new[:3] - old[:3]
        dist = float(np.linalg.norm(step))
        pos = old[:3] + step * (lin / dist) if dist > lin else new[:3]
        rot = quat_to_axis_angle(quat_multiply(new[3:], quat_conjugate(old[3:])))
        angle = float(np.linalg.norm(rot))
        quat = new[3:] if angle <= ang else quat_normalize(
            quat_multiply(axis_angle_to_quat(rot * (ang / angle)), old[3:]))
        return np.concatenate([pos, quat])

    def _send_ik(self, action: Action) -> None:
        ik = self._need_ik()
        if self._q is None:
            self._last_cmd = self._seed()
        targets = self._new_targets(action)
        mink = self._mink
        cfg = ik["solve"]
        cfg.update(self._q)
        tasks = [ik["posture"]]
        for ee, pose in targets.items():
            # The target is the end-effector frame (link pose composed with its
            # offset, as _poses reports it); the task moves the link itself.
            offset = self._frames[ee][2]
            world = pose_compose(pose_compose(self._base_pose(cfg, ee), pose),  # base frozen
                                 pose_inverse(offset))
            task = ik["tasks"][ee]
            task.set_target(mink.SE3.from_rotation_and_translation(
                mink.SO3(_wxyz(world[3:])), world[:3]))
            tasks.append(task)
        step = self._dt / self._iterations
        t0 = time.perf_counter()
        try:
            for _ in range(self._iterations):
                v = mink.solve_ik(cfg, tasks, step, self._solver, damping=self._damping,
                                  limits=ik["limits"])
                if not np.all(np.isfinite(v)):
                    raise FloatingPointError("non-finite joint velocity")
                cfg.integrate_inplace(v, step)
            q = cfg.q.copy()
        except Exception as exc:  # noqa: BLE001 - hold the previous target instead
            self.stats["failures"] += 1
            logger.warning("mink_ik: IK step failed (%s: %s); holding the previous target",
                           type(exc).__name__, exc)
            q = None
        self._time(time.perf_counter() - t0)
        cmd = self._last_cmd.copy()
        if q is not None:
            cmd[ik["emb_idx"]] = q[ik["qadr"]]
        if action.joint_names:  # joints outside the IK model (direct_joints)
            names = self.embodiment.joint_names
            for name, value in zip(action.joint_names, np.asarray(action.joint_target, float)):
                cmd[names.index(name)] = value
        # Refused below (the gate raises): nothing changes here, the caller gets the error.
        self.inner.send_action(Action(mode=ControlMode.POSITION, joint_target=cmd,
                                      gripper=dict(action.gripper)))
        self._last_cmd = cmd
        self._sent_cmd = cmd
        if q is not None:  # a failed step keeps the previous targets too
            self._q = q
            self._targets = targets

    def _time(self, seconds: float) -> None:
        s = self.stats
        ms = seconds * 1e3
        s["count"] += 1
        s["mean_ms"] += (ms - s["mean_ms"]) / s["count"]
        s["max_ms"] = max(s["max_ms"], ms)


__all__ = ["CHECK_ORIENTATION_TOL", "CHECK_POSITION_TOL", "FRAME_TYPES", "IK_MODES",
           "MinkIkLayer", "resolve_model"]
