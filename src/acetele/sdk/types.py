"""Immutable data crossing the device boundary. SI units, quaternion xyzw, gripper 1 closed."""

from __future__ import annotations

import time
from collections.abc import Iterable
from dataclasses import dataclass, field
from math import isfinite, sqrt
from numbers import Real

Vector = tuple[float, ...]
TRANSLATION = ("x", "y", "z")
ROTATION = ("roll", "pitch", "yaw")


def _scalar(value: float) -> float:
    if isinstance(value, bool) or not isinstance(value, Real) or not isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def _vector(values: Iterable[float], size: int | None = None) -> Vector:
    result = tuple(_scalar(x) for x in values)
    if size is not None and len(result) != size:
        raise ValueError(f"expected {size} values, got {len(result)}")
    return result


def _names(values: Iterable[str]) -> tuple[str, ...]:
    if isinstance(values, (str, bytes)):
        raise ValueError("expected a sequence of names")
    names = tuple(values)
    if any(not isinstance(v, str) or not v.strip() for v in names) or len(set(names)) != len(names):
        raise ValueError("names must be nonempty and unique")
    return names


@dataclass(frozen=True)
class Pose:
    position: Vector
    quaternion: Vector = (0.0, 0.0, 0.0, 1.0)
    frame: str = "base"

    def __post_init__(self) -> None:
        p = _vector(self.position, 3)
        q = _vector(self.quaternion, 4)
        length = sqrt(sum(x * x for x in q))
        if (
            not isfinite(length)
            or length < 1e-9
            or not isinstance(self.frame, str)
            or not self.frame
        ):
            raise ValueError("invalid pose reference or quaternion")
        object.__setattr__(self, "position", p)
        object.__setattr__(self, "quaternion", tuple(x / length for x in q))


@dataclass(frozen=True)
class VisualJoint:
    """A URDF joint driven by one normalized opening/closing measurement."""

    name: str
    opened: float
    closed: float

    def __post_init__(self) -> None:
        _names((self.name,))
        object.__setattr__(self, "opened", _scalar(self.opened))
        object.__setattr__(self, "closed", _scalar(self.closed))


@dataclass(frozen=True)
class RobotInfo:
    """Static capabilities. Limits, velocities and accelerations follow joint_names."""

    name: str
    joint_names: tuple[str, ...]
    limits: tuple[tuple[float, float], ...]
    max_velocity: Vector
    max_acceleration: Vector
    control_modes: tuple[str, ...] = ("joint",)
    translation_axes: tuple[str, ...] = TRANSLATION
    rotation_axes: tuple[str, ...] = ROTATION
    has_gripper: bool = False
    hand_names: tuple[str, ...] = ()
    tool_frame: str = ""
    model_id: str = ""
    gripper_joints: tuple[VisualJoint, ...] = ()
    translation_scale: float = 1.0
    native_pose: bool = False

    def __post_init__(self) -> None:
        _names((self.name,))
        for key in (
            "joint_names",
            "hand_names",
            "translation_axes",
            "rotation_axes",
            "control_modes",
        ):
            object.__setattr__(self, key, _names(getattr(self, key)))
        n = len(self.joint_names)
        limits = tuple(_vector(pair, 2) for pair in self.limits)
        if not n or len(limits) != n or any(lo >= hi for lo, hi in limits):
            raise ValueError("each arm joint requires an ordered pair of position limits")
        object.__setattr__(self, "limits", limits)
        for key in ("max_velocity", "max_acceleration"):
            values = _vector(getattr(self, key), n)
            if min(values) <= 0:
                raise ValueError(f"{key} must be positive")
            object.__setattr__(self, key, values)
        if not self.control_modes or set(self.control_modes) - {"joint", "ee_pose"}:
            raise ValueError("unsupported control mode")
        if set(self.translation_axes) - set(TRANSLATION) or set(self.rotation_axes) - set(ROTATION):
            raise ValueError("invalid Cartesian axes")
        if type(self.has_gripper) is not bool or type(self.native_pose) is not bool:
            raise ValueError("expected boolean capabilities")
        if not isinstance(self.tool_frame, str) or not isinstance(self.model_id, str):
            raise ValueError("expected string model and tool identifiers")
        object.__setattr__(self, "translation_scale", _scalar(self.translation_scale))
        if self.translation_scale <= 0:
            raise ValueError("translation_scale must be positive")
        object.__setattr__(self, "gripper_joints", tuple(self.gripper_joints))
        if any(not isinstance(j, VisualJoint) for j in self.gripper_joints):
            raise ValueError("expected VisualJoint mappings for the gripper")
        _names((*self.joint_names, *self.hand_names, *(j.name for j in self.gripper_joints)))
        if self.gripper_joints and not self.has_gripper:
            raise ValueError("visual gripper mapping requires a gripper")
        if self.native_pose and "ee_pose" not in self.control_modes:
            raise ValueError("native_pose needs ee_pose support")


@dataclass(frozen=True)
class InputInfo:
    name: str
    control_modes: tuple[str, ...] = ("joint",)
    has_gripper: bool = False
    jog: bool = False

    def __post_init__(self) -> None:
        _names((self.name,))
        object.__setattr__(self, "control_modes", _names(self.control_modes))
        if not self.control_modes or set(self.control_modes) - {"joint", "ee_pose"}:
            raise ValueError("invalid input control modes")
        if type(self.has_gripper) is not bool or type(self.jog) is not bool:
            raise ValueError("expected boolean input capabilities")


@dataclass(frozen=True)
class Jog:
    """One axis at a time, signed fraction of the configured jog speed."""

    space: str
    axis: str
    direction: float

    def __post_init__(self) -> None:
        if self.space not in ("joint", "ee_pose", "gripper", "hand") or not isinstance(
            self.axis, str
        ):
            raise ValueError("unknown jog space or axis")
        object.__setattr__(self, "direction", _scalar(self.direction))
        if not 0 < abs(self.direction) <= 1:
            raise ValueError("jog direction must be in [-1,1] and nonzero")

    def check(self, info: RobotInfo) -> None:
        if self.space == "gripper":
            valid = info.has_gripper and self.axis == "gripper"
        elif self.space == "hand":
            valid = self.axis in info.hand_names
        elif self.space == "joint":
            valid = "joint" in info.control_modes and self.axis in info.joint_names
        else:
            valid = "ee_pose" in info.control_modes and self.axis in (
                *info.translation_axes,
                *info.rotation_axes,
            )
        if not valid:
            raise ValueError(f"unsupported jog axis {self.axis}")


def _end_effectors(obj: RobotCommand | RobotState | InputFrame) -> None:
    if obj.gripper is not None:
        object.__setattr__(obj, "gripper", _scalar(obj.gripper))
        if not 0 <= obj.gripper <= 1:
            raise ValueError("gripper must be normalized to [0,1]")
    if obj.hand is not None:
        values = _vector(obj.hand)
        if not values or any(not 0 <= v <= 1 for v in values):
            raise ValueError("hand targets must be normalized to [0,1]")
        object.__setattr__(obj, "hand", values)
    if obj.pose is not None and not isinstance(obj.pose, Pose):
        raise ValueError("expected a Pose")


@dataclass(frozen=True)
class InputFrame:
    """One fresh sample. Return None from Input.read when no new sample arrived."""

    positions: Vector | None = None
    names: tuple[str, ...] = ()
    pose: Pose | None = None
    jog: Jog | None = None
    gripper: float | None = None
    hand: Vector | None = None
    action: str = "track"

    def __post_init__(self) -> None:
        if self.action not in ("track", "hold", "stop"):
            raise ValueError("unsupported operator action")
        object.__setattr__(self, "names", _names(self.names))
        if self.positions is not None:
            object.__setattr__(self, "positions", _vector(self.positions, len(self.names)))
        if bool(self.names) != (self.positions is not None):
            raise ValueError("joint samples require matching names")
        if self.jog is not None and not isinstance(self.jog, Jog):
            raise ValueError("invalid jog")
        count = sum(x is not None for x in (self.positions, self.pose, self.jog))
        if count > 1 or (self.action != "track" and count):
            raise ValueError("expected one motion representation")
        if self.action == "track" and not count and self.gripper is None and self.hand is None:
            raise ValueError("empty tracking frame")
        if self.jog and (self.gripper is not None or self.hand is not None):
            raise ValueError("jog moves one axis at a time")
        if self.action == "stop" and (self.gripper is not None or self.hand is not None):
            raise ValueError("STOP cannot carry a target")
        _end_effectors(self)

    @property
    def moves_arm(self) -> bool:
        return (
            self.pose is not None
            or self.positions is not None
            or (self.jog is not None and self.jog.space in ("joint", "ee_pose"))
        )

    def check(self, info: RobotInfo, mode: str) -> None:
        if self.positions is not None and (mode != "joint" or self.names != info.joint_names):
            raise ValueError("unexpected joint mode or order")
        if self.pose is not None and (mode != "ee_pose" or "ee_pose" not in info.control_modes):
            raise ValueError("unexpected pose in joint mode")
        if self.jog is not None:
            self.jog.check(info)
        if self.gripper is not None and not info.has_gripper:
            raise ValueError("robot has no gripper")
        if self.hand is not None and len(self.hand) != len(info.hand_names):
            raise ValueError("unexpected hand command length")


@dataclass(frozen=True)
class RobotState:
    positions: Vector
    velocities: Vector | None = None
    efforts: Vector | None = None
    pose: Pose | None = None
    gripper: float | None = None
    hand: Vector | None = None
    fault: str = ""
    sampled_ns: int = field(default_factory=time.monotonic_ns)

    def __post_init__(self) -> None:
        object.__setattr__(self, "positions", _vector(self.positions))
        if (
            not self.positions
            or not isinstance(self.fault, str)
            or type(self.sampled_ns) is not int
            or self.sampled_ns < 0
        ):
            raise ValueError("invalid robot sample")
        for key in ("velocities", "efforts"):
            values = getattr(self, key)
            if values is not None:
                object.__setattr__(self, key, _vector(values, len(self.positions)))
        _end_effectors(self)

    def check(self, info: RobotInfo) -> None:
        if len(self.positions) != len(info.joint_names) or (
            self.hand is not None and len(self.hand) != len(info.hand_names)
        ):
            raise ValueError("measurement does not match declared joints")
        if self.gripper is not None and not info.has_gripper:
            raise ValueError("unexpected gripper state")


@dataclass(frozen=True)
class RobotCommand:
    """Joint targets or an absolute native TCP pose. None leaves the group untouched."""

    positions: Vector | None = None
    pose: Pose | None = None
    gripper: float | None = None
    hand: Vector | None = None

    def __post_init__(self) -> None:
        if self.positions is not None:
            object.__setattr__(self, "positions", _vector(self.positions))
            if self.pose is not None:
                raise ValueError("a command cannot contain both joints and a pose")
        _end_effectors(self)
        if self.positions is self.pose is self.gripper is self.hand is None:
            raise ValueError("empty device command")

    @property
    def moves_arm(self) -> bool:
        return self.pose is not None or self.positions is not None

    def check(self, info: RobotInfo) -> None:
        if self.positions is not None:
            if len(self.positions) != len(info.joint_names) or any(
                not lo <= value <= hi for value, (lo, hi) in zip(self.positions, info.limits)
            ):
                raise ValueError("target outside configured arm travel")
        if self.pose and not info.native_pose:
            raise ValueError("robot does not accept native Cartesian commands")
        if self.gripper is not None and not info.has_gripper:
            raise ValueError("robot has no gripper")
        if self.hand is not None and len(self.hand) != len(info.hand_names):
            raise ValueError("unexpected hand command length")


@dataclass(frozen=True)
class Feedback:
    info: RobotInfo
    state: RobotState
    phase: str
    epoch: int
    target: RobotCommand | None = None
    reason: str = ""
    mode: str | None = None

    def __post_init__(self) -> None:
        if self.phase not in ("idle", "syncing", "tracking", "hold", "stopped"):
            raise ValueError("unknown phase")
        if type(self.epoch) is not int or self.epoch < 0 or not isinstance(self.reason, str):
            raise ValueError("invalid feedback metadata")
        if not isinstance(self.info, RobotInfo) or not isinstance(self.state, RobotState):
            raise ValueError("expected robot capabilities and measured state")
        if self.mode is not None and self.mode not in self.info.control_modes:
            raise ValueError("follower mode unavailable")
        self.state.check(self.info)
        if self.target is not None:
            self.target.check(self.info)
