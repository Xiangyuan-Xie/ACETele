"""Map input samples into bounded, base-frame targets. No device I/O or network state."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np

from acetele.sdk import InputFrame, Jog, Pose, RobotCommand, RobotInfo, RobotState
from acetele.sdk.types import ROTATION, TRANSLATION

from .cartesian import CartesianIK
from .kinematics import ArmKinematics
from .trajectory import StreamingPositionTuning, step_position


def _constrain_yaw(matrix: np.ndarray, previous: np.ndarray) -> np.ndarray:
    """Keep the tool X axis in the XZ plane, choosing the nearest continuous roll."""
    from scipy.spatial.transform import Rotation

    x, y, z = matrix[:, 0]
    if np.hypot(x, y) < 1e-8:
        tilted = Rotation.from_euler("y", -np.copysign(np.pi / 2, z)).as_matrix()
        delta = tilted.T @ previous
        roll = np.arctan2(delta[2, 1] - delta[1, 2], delta[1, 1] + delta[2, 2])
        return tilted @ Rotation.from_euler("x", roll).as_matrix()
    result = Rotation.from_euler("z", -np.arctan2(y, x)).as_matrix() @ matrix
    if np.sum(result[:2] * previous[:2]) < 0:
        result[:2] *= -1
    return result


class PoseMapping:
    """The input adapter supplies a base-aligned source frame. First sample anchors both ends."""

    def __init__(self, info: RobotInfo, translation_scale: float, rotation_scale: float):
        self.translation = (
            np.asarray([a in info.translation_axes for a in TRANSLATION]) * translation_scale
        )
        self.rotation = np.asarray([a in info.rotation_axes for a in ROTATION]) * rotation_scale
        self.anchor: tuple[Pose, Pose] | None = None
        self.previous: Pose | None = None

    def reset(self) -> None:
        self.anchor = None
        self.previous = None

    def map(self, source: Pose, measured: Pose) -> Pose:
        from scipy.spatial.transform import Rotation

        if self.anchor is None:
            self.anchor = (source, measured)
            self.previous = measured
            return measured
        start, initial = self.anchor
        if source.frame != start.frame:
            raise ValueError("input frame changed, resynchronization required")
        offset = (np.array(source.position) - start.position) * self.translation
        norm = np.linalg.norm(offset)
        if norm > 0.35:
            offset *= 0.35 / norm
        delta = Rotation.from_quat(source.quaternion) * Rotation.from_quat(start.quaternion).inv()
        rotation = Rotation.from_rotvec(delta.as_rotvec() * self.rotation) * Rotation.from_quat(
            initial.quaternion
        )
        if not self.rotation[2] and self.previous is not None:
            projected = _constrain_yaw(
                rotation.as_matrix(), Rotation.from_quat(self.previous.quaternion).as_matrix()
            )
            rotation = Rotation.from_matrix(projected)
        self.previous = Pose(
            tuple(initial.position + offset), tuple(rotation.as_quat()), initial.frame
        )
        return self.previous


class Motion:
    """One follower's pose mapping, IK and local joint trajectory."""

    def __init__(
        self,
        info: RobotInfo,
        urdf: Path | None = None,
        *,
        hz: float = 100,
        translation_scale: float | None = None,
        rotation_scale: float = 1.0,
    ):
        self.info = info
        self.period = 1 / hz
        self.pose_map = PoseMapping(
            info, translation_scale or info.translation_scale, rotation_scale
        )
        self.kinematics = None
        self.ik = None
        if "ee_pose" in info.control_modes:
            from scipy.spatial.transform import Rotation  # noqa: F401

            if not info.native_pose:
                if not urdf:
                    raise ValueError("missing motion model")
                self.kinematics = ArmKinematics(urdf, info.joint_names, info.tool_frame)
                self.ik = CartesianIK(self.kinematics)
        self.low, self.high = np.asarray(info.limits).T
        self.speed = np.asarray(info.max_velocity)
        self.acceleration = np.asarray(info.max_acceleration)
        self.goal: RobotCommand | None = None
        self.last: np.ndarray | None = None
        self.velocity = np.zeros(len(info.joint_names))
        self.last_jog_ns: int | None = None
        self.last_step_ns: int | None = None
        self.jog_pose: Pose | None = None
        self.previous_space: str | None = None
        self.stopping = StreamingPositionTuning()
        self.brake_started: int | None = None
        self.settled_since: int | None = None

    def reset(self) -> None:
        self.pose_map.reset()
        self.goal = None
        self.last = None
        self.velocity.fill(0)
        self.last_step_ns = self.last_jog_ns = None
        self.jog_pose = None
        self.previous_space = None
        self.brake_started = self.settled_since = None

    def brake(self, state: RobotState, now: int) -> bool:
        """On stream loss, forget the remote goal and decelerate from measured velocity."""
        self.reset()
        if not state.velocities or self.info.native_pose:
            return False
        velocity = np.clip(state.velocities, -self.speed, self.speed)
        if max(abs(velocity)) <= self.stopping.stop_velocity_threshold_rad_s:
            return False
        self.last = np.asarray(state.positions)
        self.velocity = velocity
        braking_distance = velocity * np.abs(velocity) / (2 * self.acceleration)
        q = np.clip(self.last + braking_distance, self.low, self.high)
        self.goal = RobotCommand(positions=tuple(q))
        self.brake_started = now
        return True

    def braking_complete(self, state: RobotState, now: int) -> bool:
        assert self.brake_started is not None
        if not state.velocities or now - self.brake_started >= self.stopping.stop_timeout_s * 1e9:
            return True
        if max(map(abs, state.velocities)) > self.stopping.stop_velocity_threshold_rad_s:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = now
        return (
            self.settled_since is not None
            and now - self.settled_since >= self.stopping.stop_settle_time_s * 1e9
        )

    def measured(self, state: RobotState) -> RobotState:
        if self.kinematics is not None and state.pose is None:
            tcp = self.kinematics.forward(state.positions)
            return replace(
                state, pose=Pose(tuple(tcp.position_m), tuple(tcp.quaternion_xyzw), tcp.frame_id)
            )
        return state

    def _solve(self, pose: Pose, state: RobotState, now: int) -> RobotCommand:
        if self.ik is None:
            return RobotCommand(pose=pose)
        from scipy.spatial.transform import Rotation

        matrix = np.eye(4)
        matrix[:3, 3] = pose.position
        matrix[:3, :3] = Rotation.from_quat(pose.quaternion).as_matrix()
        try:
            result = self.ik.solve_target(matrix, state.positions, now)
        except RuntimeError as exc:
            raise ValueError(str(exc)) from exc
        return RobotCommand(positions=tuple(result.positions))

    def _jog(self, jog: Jog, state: RobotState, now: int) -> RobotCommand:
        dt = (
            self.period
            if self.last_jog_ns is None
            else min(0.05, max(0.0, (now - self.last_jog_ns) * 1e-9))
        )
        self.last_jog_ns = now
        step = dt * jog.direction
        if jog.space == "gripper":
            if state.gripper is None:
                raise ValueError("gripper feedback unavailable")
            return RobotCommand(gripper=float(np.clip(state.gripper + step * 0.5, 0, 1)))
        if jog.space == "hand":
            if state.hand is None:
                raise ValueError("hand feedback unavailable")
            fingers = list(state.hand)
            i = self.info.hand_names.index(jog.axis)
            fingers[i] = float(np.clip(fingers[i] + step * 0.5, 0, 1))
            return RobotCommand(hand=tuple(fingers))
        if jog.space == "joint":
            i = self.info.joint_names.index(jog.axis)
            q = np.asarray(
                self.goal.positions if self.goal and self.goal.positions else state.positions
            ).copy()
            q[i] += step * min(0.35, self.speed[i] * 0.15)
            return RobotCommand(positions=tuple(np.clip(q, self.low, self.high)))
        from scipy.spatial.transform import Rotation

        pose = self.jog_pose or state.pose
        if pose is None:
            raise ValueError("TCP feedback unavailable")
        p = np.array(pose.position)
        rotation = Rotation.from_quat(pose.quaternion)
        if jog.axis in TRANSLATION:
            p[TRANSLATION.index(jog.axis)] += 0.04 * step
        else:
            axis = np.eye(3)[ROTATION.index(jog.axis)]
            rotation = Rotation.from_rotvec(axis * step * 0.25) * rotation
            if "yaw" not in self.info.rotation_axes:
                rotation = Rotation.from_matrix(
                    _constrain_yaw(
                        rotation.as_matrix(), Rotation.from_quat(pose.quaternion).as_matrix()
                    )
                )
        self.jog_pose = Pose(tuple(p), tuple(rotation.as_quat()), pose.frame)
        return self._solve(self.jog_pose, state, now)

    def map(self, frame: InputFrame, state: RobotState, now: int) -> RobotCommand:
        """Build a complete goal once per fresh sample, without refreshing a lease."""
        if frame.jog:
            if frame.moves_arm:
                if self.previous_space and self.previous_space != frame.jog.space:
                    raise ValueError("release before changing jog space")
                self.previous_space = frame.jog.space
            return self._jog(frame.jog, state, now)
        if frame.pose:
            if state.pose is None:
                raise ValueError("TCP feedback unavailable")
            goal = self._solve(self.pose_map.map(frame.pose, state.pose), state, now)
            return replace(goal, gripper=frame.gripper, hand=frame.hand)
        q = frame.positions
        if q is not None and (np.any(q < self.low) or np.any(q > self.high)):
            raise ValueError("arm target exceeds a joint limit")
        return RobotCommand(positions=q, gripper=frame.gripper, hand=frame.hand)

    def require_travel(self, state: RobotState) -> None:
        positions = np.asarray(state.positions)
        if np.any(positions < self.low - 1e-6) or np.any(positions > self.high + 1e-6):
            raise ValueError("measured arm outside configured travel")

    def step(self, state: RobotState, now: int) -> RobotCommand:
        """Keep device updates on a local clock, honoring velocity and acceleration limits."""
        assert self.goal is not None
        self.require_travel(state)
        if self.goal.positions is None:
            return self.goal
        if self.last is None:
            self.last = np.asarray(state.positions)
        dt = (
            self.period
            if self.last_step_ns is None
            else min(2 * self.period, max(0.0, (now - self.last_step_ns) * 1e-9))
        )
        self.last_step_ns = now
        self.last, self.velocity = step_position(
            np.asarray(self.goal.positions),
            self.last,
            self.velocity,
            self.speed,
            self.acceleration,
            self.low,
            self.high,
            dt,
        )
        return replace(self.goal, positions=tuple(self.last))
