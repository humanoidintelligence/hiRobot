"""Declarative description of a robot's I/O contract.

An :class:`Embodiment` captures *what a robot looks like* to a model or agent —
its joints, whether it has a floating base, its end-effectors, cameras, and
control rate — independent of the hardware or driver used to talk to it. This is
the contract that lets the same policy target different humanoids and arms.

Joints are described **by name**, not just by count, so a policy trained against
one joint ordering can be mapped onto a robot with a different one (see the DoF
mapping helpers). The same :class:`Embodiment` type covers both a 7-DoF
fixed-base arm (Franka, UR) and a 30+ DoF humanoid (Unitree, Fourier, AgiBot):
the humanoid simply sets ``floating_base=True`` and lists more joints.
"""

from __future__ import annotations

import os
from enum import Enum
from typing import Any, Dict, List, Literal, Optional, Tuple

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


class EmbodimentKind(str, Enum):
    """Broad class of robot, used to set sensible defaults and validation."""

    HUMANOID = "humanoid"
    ARM = "arm"
    QUADRUPED = "quadruped"


class Joint(BaseModel):
    """A single actuated joint.

    Attributes:
        name: Unique joint name; the key used for DoF mapping across robots.
        position_limit: ``(lower, upper)`` position bounds in rad, if known.
        torque_limit: Maximum absolute torque in Nm, if known.
        temperature_limit: ``(warn, shutdown)`` motor temperatures in degC, if
            known: ``warn`` is where a monitor should flag the joint as hot,
            ``shutdown`` where it is unsafe to keep commanding it. Both are
            positive and ``warn <= shutdown``. hiRobot does not refuse commands
            at ``warn``; it is the threshold a monitor (e.g. hiUI) reads, while
            ``shutdown`` is the default the hardware gate's ``max_joint_temperature``
            falls back to.
        axis: Unit vector the joint turns about, in the frame of the link the
            joint moves (as URDF ``<axis>`` and MJCF ``axis``), if known.
        parent_link: Link the joint hangs from (URDF ``<parent>``), if known.
        drive: What the joint's command tracks. ``position`` (the default): the
            ``joint_target`` of a ``POSITION`` / ``PD`` command. ``velocity``: the
            joint has no position loop (``kp = 0``) and follows the velocity
            target ``dq*`` of ``Action.joint_velocity``, as a wheel; a position
            target means nothing for it. A device file that sets ``velocity``
            must give the joint ``kp`` 0 in ``model:``. The reverse does not
            hold: a joint with ``kp`` 0 is not a velocity joint unless it says so.
        group: Which limb the joint belongs to, if declared, so a user interface
            can group joints without guessing from names. A free string; the
            documented values are ``left_arm``, ``right_arm``, ``arm`` (a robot with
            one arm), ``left_leg``, ``right_leg``, ``front_left_leg``,
            ``front_right_leg``, ``rear_left_leg``, ``rear_right_leg``, ``waist``,
            ``head``, ``left_hand``, ``right_hand``, ``hand``, ``gripper`` and
            ``wheel``. hiRobot does not read it.
    """

    name: str
    position_limit: Optional[Tuple[float, float]] = None
    torque_limit: Optional[float] = None
    temperature_limit: Optional[Tuple[float, float]] = None
    axis: Optional[Tuple[float, float, float]] = None
    parent_link: Optional[str] = None
    drive: Literal["position", "velocity"] = "position"
    group: Optional[str] = None

    @model_validator(mode="after")
    def _check(self) -> "Joint":
        if self.position_limit is not None and self.position_limit[0] > self.position_limit[1]:
            raise ValueError(f"joint {self.name!r}: position_limit {list(self.position_limit)} "
                             "has lower > upper")
        if self.torque_limit is not None and not self.torque_limit > 0:
            raise ValueError(f"joint {self.name!r}: torque_limit must be > 0, got {self.torque_limit}")
        if self.temperature_limit is not None:
            warn, shutdown = self.temperature_limit
            if not (warn > 0 and shutdown > 0):
                raise ValueError(f"joint {self.name!r}: temperature_limit "
                                 f"{list(self.temperature_limit)} must have both tiers > 0")
            if warn > shutdown:
                raise ValueError(f"joint {self.name!r}: temperature_limit "
                                 f"{list(self.temperature_limit)} has warn > shutdown; it is "
                                 "(warn, shutdown) in degC")
        if self.axis is not None and abs(sum(a * a for a in self.axis) ** 0.5 - 1.0) > 1e-3:
            raise ValueError(f"joint {self.name!r}: axis {list(self.axis)} is not a unit vector")
        return self


class CameraIntrinsics(BaseModel):
    """Pinhole intrinsics of a camera image, in pixels.

    Pixel ``(u, v)`` has its origin at the top-left corner of the image, ``u``
    to the right, ``v`` down, so pixel centres are at integer coordinates. A
    point ``(x, y, z)`` in the camera's optical frame (OpenCV: z forward, x
    right, y down; metres) projects to ``u = fx * x / z + cx``,
    ``v = fy * y / z + cy`` before distortion.

    Attributes:
        width: Image width these intrinsics belong to (pixels).
        height: Image height (pixels).
        fx: Focal length along ``u`` (pixels).
        fy: Focal length along ``v`` (pixels).
        cx: Principal point ``u`` (pixels).
        cy: Principal point ``v`` (pixels).
        model: Distortion model: ``none``, ``brown_conrady`` / ``plumb_bob``
            (OpenCV ``k1, k2, p1, p2, k3``), ``inverse_brown_conrady`` (RealSense),
            ``kannala_brandt`` (OpenCV fisheye ``k1..k4``).
        coeffs: The model's coefficients, in that order; empty for ``none``.
    """

    width: int = Field(gt=0)
    height: int = Field(gt=0)
    fx: float = Field(gt=0)
    fy: float = Field(gt=0)
    cx: float
    cy: float
    model: str = "none"
    coeffs: Tuple[float, ...] = ()

    @model_validator(mode="after")
    def _check_model(self) -> "CameraIntrinsics":
        if self.model not in DISTORTION_MODELS:
            raise ValueError(f"camera intrinsics: unknown distortion model {self.model!r}; "
                             f"use one of {list(DISTORTION_MODELS)}")
        n = DISTORTION_MODELS[self.model]
        if self.model == "none":
            if any(c != 0 for c in self.coeffs):
                raise ValueError("camera intrinsics: model 'none' takes no distortion coefficients")
            self.coeffs = ()
        elif len(self.coeffs) != n:
            raise ValueError(f"camera intrinsics: model {self.model!r} takes {n} coefficients, "
                             f"got {len(self.coeffs)}")
        return self

    @property
    def K(self) -> "Any":
        """The 3x3 camera matrix ``[[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`` (numpy float64)."""
        import numpy as np

        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    def scaled(self, width: int, height: int) -> "CameraIntrinsics":
        """The same camera at another resolution (a resize of the whole image, no crop)."""
        sx, sy = width / self.width, height / self.height
        return self.model_copy(update={
            "width": int(width), "height": int(height), "fx": self.fx * sx, "fy": self.fy * sy,
            "cx": (self.cx + 0.5) * sx - 0.5, "cy": (self.cy + 0.5) * sy - 0.5})

    @classmethod
    def from_fovy(cls, width: int, height: int, fovy_deg: float) -> "CameraIntrinsics":
        """An ideal pinhole with square pixels and the principal point at the centre.

        What a simulator renders for a vertical field of view of ``fovy_deg``.
        """
        import math

        f = (height / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
        return cls(width=width, height=height, fx=f, fy=f,
                   cx=(width - 1) / 2.0, cy=(height - 1) / 2.0)


#: Distortion model name -> number of coefficients.
DISTORTION_MODELS: Dict[str, int] = {
    "none": 0,
    "brown_conrady": 5,
    "plumb_bob": 5,
    "inverse_brown_conrady": 5,
    "kannala_brandt": 4,
}


class CameraMount(BaseModel):
    """Where a camera sits on the robot, and its field of view.

    The same values describe the real camera (its extrinsics: the pose of its
    optical frame in a robot link, as calibrated) and place the rendered camera
    in a simulator, so both see from the same pose. A moving link (a head, a
    wrist) gives the pose in that link; :func:`hirobot.camera_pose_in_base`
    composes it with the link's current pose.

    Attributes:
        body: Name of the robot link (MJCF body) the camera is fixed to.
        pos: Camera position in that link's frame (m).
        quat: Orientation ``[x, y, z, w]`` of the camera's optical frame in the
            link's frame. Optical frame as in OpenCV: z forward, x right, y down.
        fovy: Vertical field of view (degrees); the horizontal one follows from
            the image aspect ratio.
    """

    body: str
    pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    quat: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    fovy: float = 45.0


class Camera(BaseModel):
    """A single camera stream exposed by an embodiment.

    Attributes:
        name: Key of the camera's frames in ``Observation.images``.
        width: Frame width in pixels, as delivered.
        height: Frame height in pixels, as delivered.
        driver: Optional camera-driver spec: ``type`` names a registered
            :class:`~hirobot.devices.camera.CameraDriver` and the remaining keys are
            its arguments. ``make_robot`` builds and attaches it. Leave it out
            for cameras the body driver renders itself (simulators).
        mount: Optional pose and field of view on the robot: the camera's
            extrinsics. A simulator body (``mujoco``) renders a camera with a
            mount at that pose; for a real camera it is the calibrated pose
            that callers read through ``Robot.camera_info``.
        intrinsics: Optional fixed intrinsics (a calibration). They win over
            what the driver reads from the camera; see ``Robot.camera_info``.
        depth: True for an RGB-D camera: its driver also delivers a depth
            image registered to the colour image, which appears in
            ``Observation.depth`` under the same name. One camera, not two, so
            the pair always comes from the same instant.
        fps: Nominal frame rate, if known. :func:`~hirobot.core.stamps.stale_sources`
            uses it to judge a frame stale, and ``make_robot`` warns when
            ``control_hz`` is far above it (the loop then sees each frame
            several times; ``Observation.stamps`` tells repeats apart).
        role: Where the camera looks from, if declared, so a user interface can
            pick a view without guessing from names. A free string; the
            documented values are ``head``, ``wrist``, ``chest``, ``scene`` (fixed
            in the world, looking at the robot or the table) and ``base`` (on a
            mobile base). hiRobot does not read it.
    """

    name: str
    width: int
    height: int
    driver: Optional[Dict[str, Any]] = None
    mount: Optional[CameraMount] = None
    depth: bool = False
    fps: Optional[float] = None
    intrinsics: Optional[CameraIntrinsics] = None
    role: Optional[str] = None

    @model_validator(mode="before")
    @classmethod
    def _reject_source_key(cls, data: Any) -> Any:
        if isinstance(data, dict) and "source" in data:
            raise ValueError(f"camera {data.get('name')!r}: the source: key is now called "
                             "driver:; rename it")
        return data


class CameraInfo(BaseModel):
    """What a caller needs to turn a camera's pixels and depth into 3D: see ``Robot.camera_info``.

    Attributes:
        name: The camera (its key in ``Observation.images``).
        intrinsics: Pinhole intrinsics of ``images[name]`` (and of
            ``depth[name]``, which is registered to it), or ``None`` when
            neither the config nor the driver gives them and there is no
            ``fovy`` to derive them from.
        intrinsics_source: Where they came from: ``config`` (the camera's
            ``intrinsics:``), ``driver`` (read from the camera after
            ``connect()``), ``fovy`` (an ideal pinhole from the mount's field of
            view and the image size, what a simulator renders), or ``None``.
        mount: The pose of the camera's optical frame in a robot link (the
            extrinsics), or ``None`` when the config does not place the camera.
        depth: Whether the camera delivers ``Observation.depth[name]`` (metres,
            registered to the colour image, 0 where there is no reading).
    """

    name: str
    intrinsics: Optional[CameraIntrinsics] = None
    intrinsics_source: Optional[str] = None
    mount: Optional[CameraMount] = None
    depth: bool = False


class EndEffectorFrame(BaseModel):
    """Which link of the robot model an end-effector's pose is read from.

    Attributes:
        body: Name of the link (MJCF body), e.g. ``left_wrist_yaw_link``.
        pos: Origin of the end-effector frame in that link's frame (m).
        quat: Orientation ``[x, y, z, w]`` of the end-effector frame in the link's frame.
    """

    body: str
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    quat: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)


class JointMapEntry(BaseModel):
    """One model joint a hand joint drives in simulation (``EndEffector.joint_map``).

    Attributes:
        joint: Model joint name (MJCF), prefixed like the other names in a nested node.
        scale: Model radians per unit of the hand joint; not 0.
        offset: Model joint position at a hand value of 0.
    """

    joint: str
    scale: float = 1.0
    offset: float = 0.0

    @model_validator(mode="after")
    def _check(self) -> "JointMapEntry":
        if self.scale == 0:
            raise ValueError(f"joint_map entry {self.joint!r}: scale must not be 0")
        return self


class GripperSim(BaseModel):
    """How a simulator moves a gripper's fingers (``EndEffector.sim``).

    ``Action.gripper[ee]`` (0 closed, 1 open) sets ``actuator``'s ``ctrl`` to
    ``ctrl[0] + opening * (ctrl[1] - ctrl[0])``; ``Observation.gripper[ee]`` is
    ``joint``'s position on the line from ``qpos[0]`` to ``qpos[1]``, clipped to
    [0, 1]. The actuator keeps the model's own transmission and gains (a
    position servo on one finger, a tendon over a linkage), so coupled fingers
    move as the model defines them.

    Attributes:
        actuator: The MJCF actuator that moves the fingers (prefixed like the
            other names in a nested node).
        ctrl: Its control value when closed and when open.
        joint: The MJCF joint the opening is read back from.
        qpos: That joint's position when closed and when open.
    """

    actuator: str
    ctrl: Tuple[float, float]
    joint: str
    qpos: Tuple[float, float]

    @model_validator(mode="after")
    def _check(self) -> "GripperSim":
        for key in ("ctrl", "qpos"):
            closed, opened = getattr(self, key)
            if closed == opened:
                raise ValueError(f"gripper sim {key}: closed and open must differ, got "
                                 f"{[closed, opened]}")
        return self


class Grasp(BaseModel):
    """A hand's open and closed (fist) poses (``EndEffector.grasp``).

    ``Action.gripper[hand]`` (0 fist, 1 open) commands the hand's joints to
    ``closed + opening * (open - closed)``; ``Observation.gripper[hand]`` is the
    measured pose projected on that line, clipped to [0, 1]
    (:func:`hirobot.devices.end_effector.grasp_targets`, ``grasp_opening``).

    Attributes:
        open: One value per hand joint, in the end-effector's ``joints`` order.
        closed: The fist, likewise; differs from ``open`` in at least one joint.
    """

    open: List[float]
    closed: List[float]

    @model_validator(mode="after")
    def _check(self) -> "Grasp":
        if len(self.open) != len(self.closed):
            raise ValueError(f"grasp: open has {len(self.open)} values, closed "
                             f"{len(self.closed)}")
        if self.open == self.closed:
            raise ValueError("grasp: open and closed are the same pose")
        return self


class EndEffector(BaseModel):
    """A controllable end-effector / task-space frame.

    Attributes:
        name: End-effector name; the key used in task-space observations and
            actions (``ee_poses`` / ``ee_targets``).
        has_gripper: Whether the end-effector has a gripper commanded through
            ``Action.gripper`` (and read in ``Observation.gripper``).
        joints: Names of the embodiment joints this end-effector actuates (a
            dexterous hand's finger joints), in its driver's motor order. They
            are part of ``Embodiment.joints`` like any other joint.
        driver: Optional end-effector driver spec: ``type`` names a registered
            :class:`~hirobot.devices.end_effector.EndEffectorDriver` and the remaining
            keys are its arguments. With ``joints`` the driver uses its
            ``joints`` interface; without, its ``opening`` interface, which
            needs ``has_gripper: true``. With a real body driver, ``make_robot``
            builds it and routes the end-effector's joints or gripper to it; a
            simulator drives those joints itself and the spec is ignored.
        frame: Optional link of the robot model the pose is read from. The
            ``mujoco`` body reports ``ee_poses`` for every end-effector with a
            frame; drivers whose SDK reports the pose themselves (UR, Franka)
            ignore it. :class:`~hirobot.geometry.kinematics.Kinematics` computes the
            same pose from joint angles.
        joint_map: Per hand joint, the model joints a simulator drives for it:
            each to ``offset + scale * value``, the first one giving the value
            back as ``(q - offset) / scale``. A hand joint without an entry is
            matched to the model joint of its own name. Only simulators read
            it; a real hand driver takes the hand values as they are.
        sim: How a simulator moves this gripper's fingers (:class:`GripperSim`);
            needs ``has_gripper``. Only simulators read it.
        grasp: A hand's open and fist poses (:class:`Grasp`), one value per
            joint: ``Action.gripper`` / ``Observation.gripper`` for a hand, on a
            real hand driver and in simulation alike. Needs ``joints`` and
            ``has_gripper``.
    """

    name: str
    has_gripper: bool = False
    joints: List[str] = Field(default_factory=list)
    driver: Optional[Dict[str, Any]] = None
    frame: Optional[EndEffectorFrame] = None
    joint_map: Dict[str, List[JointMapEntry]] = Field(default_factory=dict)
    sim: Optional[GripperSim] = None
    grasp: Optional[Grasp] = None

    @model_validator(mode="after")
    def _check_joint_map(self) -> "EndEffector":
        if (self.sim is not None or self.grasp is not None) and not self.has_gripper:
            raise ValueError(f"end-effector {self.name!r}: sim / grasp need has_gripper")
        if self.grasp is not None and len(self.grasp.open) != len(self.joints):
            raise ValueError(f"end-effector {self.name!r}: grasp has {len(self.grasp.open)} "
                             f"values per pose for {len(self.joints)} joints")
        unknown = sorted(set(self.joint_map) - set(self.joints))
        if unknown:
            raise ValueError(f"end-effector {self.name!r}: joint_map lists {unknown}, which are "
                             f"not its joints {self.joints}")
        empty = sorted(k for k, v in self.joint_map.items() if not v)
        if empty:
            raise ValueError(f"end-effector {self.name!r}: joint_map entries {empty} are empty")
        return self


class AudioDevice(BaseModel):
    """A microphone or speaker mounted on the robot.

    Attributes:
        name: The device's key in ``robot.microphones`` / ``robot.speakers``.
        driver: Audio-driver spec: ``type`` names a registered
            :class:`~hirobot.drivers.audio.MicrophoneDriver` or
            :class:`~hirobot.drivers.audio.SpeakerDriver` and the remaining keys
            are its arguments. ``make_robot`` builds and attaches it; with a
            simulator only drivers marked ``simulated`` (WAV files, the host's
            own microphone and speaker) are built and the rest are skipped.
    """

    name: str
    driver: Optional[Dict[str, Any]] = None


class ModelRef(BaseModel):
    """The model file of a robot's body (``Embodiment.model``), for drawing or simulating it.

    Frozen and hashable. Fields added later are optional, so code that reads these
    keeps working.

    Attributes:
        kind: ``"mjcf"`` or ``"urdf"``: the format of ``path``. A body file whose
            ``model:`` has both gives the MJCF.
        path: Absolute path of the file, ``~`` expanded; a ``pkg://<package>/...``
            path stays as written while that package is not installed. Whether the
            file exists is not checked; meshes are found the way the format finds
            them (MJCF ``meshdir``, URDF ``package://`` through ``package_roots``).
        package_roots: URDF only: package name -> absolute directory, to resolve
            ``package://<name>/...`` mesh paths. Empty for MJCF.
    """

    model_config = ConfigDict(frozen=True)

    kind: Literal["mjcf", "urdf"]
    path: str
    package_roots: Dict[str, str] = Field(default_factory=dict)

    @field_validator("path")
    @classmethod
    def _absolute(cls, value: str) -> str:
        if value.startswith("pkg://"):
            return value  # its package is not installed (hirobot.loading.tree.package_path)
        path = os.path.expanduser(value)
        if not os.path.isabs(path):
            raise ValueError(f"model path {value!r} must be absolute")
        return path

    @field_validator("package_roots")
    @classmethod
    def _absolute_roots(cls, value: Dict[str, str]) -> Dict[str, str]:
        out = {str(k): os.path.expanduser(str(v)) for k, v in value.items()}
        relative = sorted(k for k, v in out.items()
                          if not os.path.isabs(v) and not v.startswith("pkg://"))
        if relative:
            raise ValueError(f"package_roots {relative} must be absolute paths")
        return out

    @model_validator(mode="after")
    def _roots_for_urdf(self) -> "ModelRef":
        if self.package_roots and self.kind != "urdf":
            raise ValueError("package_roots is for a URDF model only")
        return self

    def __hash__(self) -> int:
        # pydantic's frozen hash fails on the dict field; hash its sorted items instead.
        return hash((self.kind, self.path, tuple(sorted(self.package_roots.items()))))


class EmbodimentPart(BaseModel):
    """One part of a robot built from an ``assembly:`` config (``Embodiment.parts``).

    Attributes:
        joints: ``(start, stop)`` of the part's joints in the robot's joint
            vector (``joint_pos[start:stop]``).
        end_effectors: Its end effectors, by their names in the robot.
        cameras: Its cameras, by their names in the robot.
        microphones: Its microphones, by their names in the robot.
        speakers: Its speakers, by their names in the robot.
        children: Paths of its child parts that are robots of their own (nodes).
        moving: Whether the part moves by itself (a floating base, or a node
            whose frame moves with one).
        devices: The ``parts:`` keys of its own devices (body, hands, cameras,
            audio), not of its child parts.
    """

    joints: Tuple[int, int] = (0, 0)
    end_effectors: List[str] = Field(default_factory=list)
    cameras: List[str] = Field(default_factory=list)
    microphones: List[str] = Field(default_factory=list)
    speakers: List[str] = Field(default_factory=list)
    children: List[str] = Field(default_factory=list)
    moving: bool = False
    devices: List[str] = Field(default_factory=list)


class ActionModeInfo(BaseModel):
    """What the values of one action mode mean on this robot (``Embodiment.action_mode_info``).

    A driver fills it when a mode's numbers are not self-explanatory, e.g. a
    ``cartesian_delta`` that takes normalised inputs. ``describe_robot`` (MCP)
    shows it to the agent as it is. Every field is optional.

    Attributes:
        range: ``[low, high]`` each value may take.
        clipped: Whether values outside ``range`` are clipped (True) rather
            than refused or passed on.
        units: What one unit means, free text (e.g. ``"normalised; 1.0 is
            about 0.0126 m per tick"``).
        frame: The frame the values are in (e.g. ``"base, +z up"``).
        notes: Anything else an agent or caller should know, free text.
        ignored_joints: Joints (embodiment names) this mode takes no command
            for: their values in ``joint_target`` are accepted and dropped, so
            the joint does not move toward them. E.g. the leg and waist joints
            under ``POSITION`` when a whole-body controller owns them. A caller
            such as hiUI leaves them out of per-joint controls. Every name
            must be one of the embodiment's joints.
    """

    range: Optional[Tuple[float, float]] = None
    clipped: Optional[bool] = None
    units: Optional[str] = None
    frame: Optional[str] = None
    notes: Optional[str] = None
    ignored_joints: Tuple[str, ...] = ()


class TactileRegion(BaseModel):
    """One pad of a tactile array, for drawing it (``ForceSensor.layout``).

    Attributes:
        name: The pad's name (``thumb_tip``).
        index: ``(row, start, stop)``: the pad's values are
            ``reading[row, start:stop]`` (``row`` is 0 for a flat ``(N,)`` reading).
        grid: ``(rows, cols)`` the pad's values form, row-major; ``rows * cols``
            is ``stop - start``.
        at: Where the pad is drawn on a picture of the device, ``(x, y)`` in 0-1.
    """

    name: str
    index: Tuple[int, int, int]
    grid: Tuple[int, int]
    at: Tuple[float, float] = (0.5, 0.5)

    @model_validator(mode="after")
    def _check(self) -> "TactileRegion":
        row, start, stop = self.index
        if row < 0 or not 0 <= start < stop:
            raise ValueError(f"tactile region {self.name!r}: index {list(self.index)} is not "
                             "(row, start, stop) with 0 <= start < stop")
        if self.grid[0] * self.grid[1] != stop - start:
            raise ValueError(f"tactile region {self.name!r}: grid {list(self.grid)} has "
                             f"{self.grid[0] * self.grid[1]} cells, index covers {stop - start}")
        return self


class TactileSite(BaseModel):
    """One simulated tactile value: a MuJoCo ``touch`` sensor on a sphere site.

    Attributes:
        link: The model body the site is fixed to.
        pos: Its centre in that body's frame (m).
        radius: The sphere's radius (m); contacts inside it count.
    """

    link: str
    pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    radius: float = 0.01


class ForceSensor(BaseModel):
    """A force / torque or tactile sensor (``Embodiment.force_sensors``).

    Its readings go to ``Observation.wrench`` (``kind: wrench``) or
    ``Observation.tactile`` (``kind: tactile``) under ``name``, with the
    reading's stamp in ``Observation.stamps[name]``. A sensor declared in an
    end-effector's device file is named ``<end-effector>_<name>`` in the robot.

    Attributes:
        name: Key of its readings.
        kind: ``wrench``: ``[fx, fy, fz, tx, ty, tz]`` in N and N m;
            ``tactile``: an array of ``shape`` in ``units``.
        link: The model body the sensor is fixed to; with ``pos`` / ``quat``
            its frame (as a camera mount). A simulator puts the sensor there.
        pos: Sensor origin in ``link``'s frame (m).
        quat: Sensor frame orientation ``[x, y, z, w]`` in ``link``'s frame.
        reference: The frame a wrench is expressed in: ``sensor`` (its own
            frame) or ``base`` (the robot's base frame, as UR reports its TCP force).
        shape: Shape of a tactile reading (``[9, 12]``); a wrench is ``[6]``.
        units: ``N``, ``kPa`` or ``raw`` (vendor counts) for a tactile reading;
            a wrench is in ``N``.
        range: ``(lo, hi)`` a tactile value normally stays within, for display.
        force_range / torque_range: The same for a wrench's force (N) and torque (N m).
        layout: Pads of a tactile array, for drawing it.
        mirror_of: The sensor whose ``layout`` this one uses, drawn mirrored
            left-right (the other hand of a pair); this one then lists no
            ``layout`` of its own. It names the other sensor as the robot does
            (``left_hand_pressure``); a child robot's ``<part>/`` prefix is
            added to it as to the names.
        labels: A name per value of a flat ``(N,)`` tactile reading.
        rate_hz: Nominal rate of new readings, if known.
        sim: Simulated tactile values, one ``touch`` sensor per site, in order
            (``shape`` is then ``[len(sim)]``). Real drivers ignore it.
    """

    name: str
    kind: Literal["wrench", "tactile"]
    link: Optional[str] = None
    pos: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    quat: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    reference: Literal["sensor", "base"] = "sensor"
    shape: Optional[List[int]] = None
    units: Optional[Literal["N", "kPa", "raw"]] = None
    range: Optional[Tuple[float, float]] = None
    force_range: Optional[Tuple[float, float]] = None
    torque_range: Optional[Tuple[float, float]] = None
    layout: List[TactileRegion] = Field(default_factory=list)
    mirror_of: Optional[str] = None
    labels: Optional[List[str]] = None
    rate_hz: Optional[float] = None
    sim: List[TactileSite] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check(self) -> "ForceSensor":
        where = f"force sensor {self.name!r}"
        if self.kind == "wrench":
            if self.shape not in (None, [6]):
                raise ValueError(f"{where}: a wrench is [6] values, not shape {self.shape}")
            for key in ("range", "layout", "labels", "sim"):
                if getattr(self, key):
                    raise ValueError(f"{where}: a wrench takes no {key} (it is [6] values)")
            if self.units not in (None, "N"):
                raise ValueError(f"{where}: a wrench is in N and N m, not {self.units!r}")
            self.shape, self.units = [6], "N"
            return self
        if self.force_range or self.torque_range or self.reference != "sensor":
            raise ValueError(f"{where}: force_range, torque_range and reference are for a wrench")
        if self.sim:
            if self.shape is not None and self.shape != [len(self.sim)]:
                raise ValueError(f"{where}: shape {self.shape} but {len(self.sim)} sim sites")
            self.shape = [len(self.sim)]
        if not self.shape or any(int(n) < 1 for n in self.shape):
            raise ValueError(f"{where}: a tactile sensor needs a shape (or sim sites)")
        self.units = self.units or "raw"
        if self.mirror_of is not None and self.layout:
            raise ValueError(f"{where}: mirror_of {self.mirror_of!r} takes that sensor's layout; "
                             "list no layout here")
        if self.labels is not None and (len(self.shape) != 1 or len(self.labels) != self.shape[0]):
            raise ValueError(f"{where}: labels name each value of a flat (N,) reading; shape "
                             f"{self.shape}, {len(self.labels)} labels")
        rows, cols = (1, self.shape[0]) if len(self.shape) == 1 else (self.shape[0],
                                                                       self.shape[-1])
        for r in self.layout:
            if r.index[0] >= rows or r.index[2] > cols:
                raise ValueError(f"{where}: region {r.name!r} index {list(r.index)} is outside "
                                 f"shape {self.shape}")
        return self


class Embodiment(BaseModel):
    """The I/O contract of a robot, independent of its driver.

    Attributes:
        name: Human-readable embodiment identifier.
        kind: Broad class of robot: ``humanoid``, ``arm`` or ``quadruped``. A
            body device file may declare it (``kind:``); without one, a robot
            with a floating base is ``humanoid`` and one without is ``arm``.
        control_hz: Target control frequency the loop should run at.
        joints: The actuated joints, in the canonical order the driver uses for
            ``joint_pos`` / ``joint_target`` vectors.
        floating_base: True for robots with a moving base (humanoids) whose
            observations include IMU / base state; False for fixed-base arms.
        end_effectors: Task-space frames available for Cartesian control.
        cameras: Camera streams the robot exposes.
        force_sensors: Force / torque and tactile sensors (:class:`ForceSensor`).
        microphones: Microphones on the robot.
        speakers: Speakers on the robot.
        parts: For a robot built from an ``assembly:`` config: part path ->
            :class:`EmbodimentPart`. ``""`` is the whole robot; a child node
            ``left`` of the root is ``"left"``, its child ``"left/arm"``. Only
            nodes are listed (not single devices). Empty for an embodiment
            written by hand.
        battery_soc_limit: ``(warn, shutdown)`` battery state of charge in
            percent, if known. The battery is one pack for the whole robot, so
            it lives here, not on a joint. ``warn`` is where a monitor should
            flag the charge as low, ``shutdown`` where it is unsafe to keep
            commanding; the warning fires at a *higher* charge than shutdown, so
            ``warn >= shutdown`` and both are within 0-100. hiRobot does not
            refuse commands at ``warn``; it is the threshold a monitor (e.g.
            hiUI) reads, while ``shutdown`` is the default the hardware gate's
            ``min_battery_soc`` falls back to.
        model: The model file of the robot's one body (:class:`ModelRef`), or
            ``None`` when the robot has more than one body or its body file has
            no ``model:``. Filled from the config by ``load_embodiment`` and
            ``make_robot``, for real robots too. Nothing is opened.
        action_mode_info: Per action mode (its ``ControlMode`` value, e.g.
            ``"cartesian_delta"``), what the values mean on this robot
            (:class:`ActionModeInfo`). Empty when the driver says nothing; the
            mode's general meaning is in ``ControlMode``.
    """

    name: str
    kind: EmbodimentKind = EmbodimentKind.HUMANOID
    control_hz: int = 30
    joints: List[Joint] = Field(default_factory=list)
    floating_base: bool = True
    end_effectors: List[EndEffector] = Field(default_factory=list)
    cameras: List[Camera] = Field(default_factory=list)
    force_sensors: List[ForceSensor] = Field(default_factory=list)
    microphones: List[AudioDevice] = Field(default_factory=list)
    speakers: List[AudioDevice] = Field(default_factory=list)
    parts: Dict[str, EmbodimentPart] = Field(default_factory=dict)
    battery_soc_limit: Optional[Tuple[float, float]] = None
    model: Optional[ModelRef] = None
    action_mode_info: Dict[str, ActionModeInfo] = Field(default_factory=dict)

    @field_validator("action_mode_info")
    @classmethod
    def _check_action_mode_info(cls, value: Dict[str, ActionModeInfo]) -> Dict[str, ActionModeInfo]:
        from hirobot.core.types import ControlMode

        known = {m.value for m in ControlMode}
        unknown = sorted(set(value) - known)
        if unknown:
            raise ValueError(f"action_mode_info names unknown modes {unknown}; "
                             f"the modes are {sorted(known)}")
        return value

    @model_validator(mode="after")
    def _check_ignored_joints(self) -> "Embodiment":
        names = set(self.joint_names)
        for mode, info in self.action_mode_info.items():
            unknown = [j for j in info.ignored_joints if j not in names]
            if unknown:
                raise ValueError(f"embodiment {self.name!r}: action_mode_info[{mode!r}]."
                                 f"ignored_joints names unknown joints {unknown}")
        return self

    @model_validator(mode="after")
    def _check_battery_soc_limit(self) -> "Embodiment":
        if self.battery_soc_limit is not None:
            warn, shutdown = self.battery_soc_limit
            if not (warn > 0 and shutdown > 0):
                raise ValueError(f"embodiment {self.name!r}: battery_soc_limit "
                                 f"{list(self.battery_soc_limit)} must have both tiers > 0")
            if not (0 <= warn <= 100 and 0 <= shutdown <= 100):
                raise ValueError(f"embodiment {self.name!r}: battery_soc_limit "
                                 f"{list(self.battery_soc_limit)} must be within 0-100 percent")
            if warn < shutdown:
                raise ValueError(f"embodiment {self.name!r}: battery_soc_limit "
                                 f"{list(self.battery_soc_limit)} has warn < shutdown; it is "
                                 "(warn, shutdown) in percent, warning at a higher charge")
        return self

    @model_validator(mode="after")
    def _check_end_effector_joints(self) -> "Embodiment":
        names = set(self.joint_names)
        if len(names) != len(self.joints):
            raise ValueError(f"embodiment {self.name!r} has duplicate joint names")
        claimed: Dict[str, str] = {}
        for ee in self.end_effectors:
            for j in ee.joints:
                if j not in names:
                    raise ValueError(f"end-effector {ee.name!r} lists unknown joint {j!r}")
                if j in claimed:
                    raise ValueError(f"joint {j!r} is listed by both {claimed[j]!r} and {ee.name!r}")
                claimed[j] = ee.name
            if ee.driver is not None and ee.joints and ee.has_gripper and ee.grasp is None:
                raise ValueError(
                    f"end-effector {ee.name!r}: a driver with joints uses its 'joints' "
                    "interface, so the gripper is commanded through joint_target; drop "
                    "has_gripper, give the hand grasp poses, or drop joints to use the "
                    "'opening' interface")
            if ee.driver is not None and not ee.joints and not ee.has_gripper:
                raise ValueError(
                    f"end-effector {ee.name!r} has a driver but neither joints (a hand, "
                    "'joints' interface) nor has_gripper: true (a gripper, 'opening' interface)")
        sensors = {f.name: f for f in self.force_sensors}
        for f in self.force_sensors:
            if f.mirror_of is None:
                continue
            other = sensors.get(f.mirror_of)
            if other is None or other.kind != "tactile" or other.mirror_of is not None:
                raise ValueError(f"force sensor {f.name!r}: mirror_of {f.mirror_of!r} is not a "
                                 f"tactile sensor with a layout; sensors: {sorted(sensors)}")
            if other.shape != f.shape:
                raise ValueError(f"force sensor {f.name!r}: shape {f.shape} differs from "
                                 f"{other.name!r}'s {other.shape}, whose layout it mirrors")
        sources = (["body"] + [ee.name for ee in self.end_effectors]
                   + [c.name for c in self.cameras] + [f.name for f in self.force_sensors])
        dup = sorted({s for s in sources if sources.count(s) > 1})
        if dup:
            raise ValueError(f"embodiment {self.name!r}: {dup} name more than one of the body "
                             "('body'), an end-effector, a camera and a force sensor; "
                             "Observation.stamps keys them by name, so the names must differ")
        for kind, devices in (("microphone", self.microphones), ("speaker", self.speakers)):
            seen = [d.name for d in devices]
            if len(set(seen)) != len(seen):
                raise ValueError(f"embodiment {self.name!r} has duplicate {kind} names")
        return self

    @property
    def joint_names(self) -> List[str]:
        """Canonical joint names, in the order used by I/O vectors."""
        return [j.name for j in self.joints]

    @property
    def num_dofs(self) -> int:
        """Number of actuated joints."""
        return len(self.joints)
