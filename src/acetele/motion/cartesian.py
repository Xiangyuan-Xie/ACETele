"""Position-priority inverse kinematics for absolute TCP goals."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from acetele.motion.joints import EndEffectorPose

from .kinematics import ArmKinematics


@dataclass(frozen=True)
class IKTuning:
    """Conservative numerical policy for online Cartesian teleoperation."""

    maximum_iterations: int = 10
    damping: float = 1e-3
    maximum_joint_step_rad: float = 0.08
    position_tolerance_m: float = 0.0002
    minimum_position_progress_m: float = 1e-5
    orientation_tolerance_rad: float = 0.002

    def __post_init__(self) -> None:
        if type(self.maximum_iterations) is not int or self.maximum_iterations <= 0:
            raise ValueError("maximum_iterations must be a positive integer")
        for field_name in (
            "damping",
            "maximum_joint_step_rad",
            "position_tolerance_m",
            "minimum_position_progress_m",
            "orientation_tolerance_rad",
        ):
            value = getattr(self, field_name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"Cartesian teleop {field_name} must be numeric")
            normalized = float(value)
            if not math.isfinite(normalized) or normalized <= 0.0:
                raise ValueError(f"Cartesian teleop {field_name} must be finite and positive")
            object.__setattr__(self, field_name, normalized)


@dataclass(frozen=True)
class IKDiagnostics:
    """Immutable diagnostics for the most recent mapped IK command."""

    target_pose: EndEffectorPose
    achieved_pose: EndEffectorPose
    position_residual_m: float
    orientation_residual_rad: float
    iterations: int
    position_rank: int
    full_rank: int
    singular: bool
    joint_limited: bool


@dataclass(frozen=True)
class CartesianIKResult:
    """One detached joint solution and its diagnostic evidence."""

    positions: np.ndarray
    diagnostics: IKDiagnostics

    def __post_init__(self) -> None:
        positions = np.asarray(self.positions, dtype=float).copy()
        if positions.ndim != 1 or not np.all(np.isfinite(positions)):
            raise ValueError("Cartesian IK positions must be a finite vector")
        positions.setflags(write=False)
        object.__setattr__(self, "positions", positions)


class CartesianIK:
    """Solve translation first, then optimize orientation in the remaining nullspace."""

    def __init__(self, kinematics: ArmKinematics, *, tuning: IKTuning = IKTuning()):
        self.kinematics = kinematics
        self.tuning = tuning

    def solve_target(
        self, target: np.ndarray, current: Sequence[float], timestamp_ns: int
    ) -> CartesianIKResult:
        """Solve an absolute base-frame pose. Scaling belongs to the input mapping."""
        positions = np.asarray(current, dtype=float).copy()
        if target.shape != (4, 4) or not np.all(np.isfinite(target)):
            raise ValueError("expected a finite 4x4 TCP transform")
        lower = self.kinematics.lower_limits
        upper = self.kinematics.upper_limits
        best = positions.copy()
        best_position_error = math.inf
        best_orientation_error = math.inf
        iterations = 0
        joint_limited = False
        initial_position_error = math.inf

        for iteration in range(self.tuning.maximum_iterations + 1):
            current = self.kinematics.forward_matrix(positions)
            position_error = target[:3, 3] - current[:3, 3]
            orientation_error = self.kinematics.rotation_log(target[:3, :3] @ current[:3, :3].T)
            position_norm = float(np.linalg.norm(position_error))
            orientation_norm = float(np.linalg.norm(orientation_error))
            if iteration == 0:
                initial_position_error = position_norm
            if self._better_solution(
                position_norm,
                orientation_norm,
                best_position_error,
                best_orientation_error,
            ):
                best = positions.copy()
                best_position_error = position_norm
                best_orientation_error = orientation_norm
            iterations = iteration
            if (
                position_norm <= self.tuning.position_tolerance_m
                and orientation_norm <= self.tuning.orientation_tolerance_rad
            ) or iteration == self.tuning.maximum_iterations:
                break

            linear, angular = self.kinematics.jacobian(positions)
            linear_inverse = self._damped_inverse(linear)
            primary_step = linear_inverse @ position_error
            nullspace = np.eye(len(positions)) - linear_inverse @ linear
            secondary = angular @ nullspace
            secondary_step = (
                nullspace
                @ self._damped_inverse(secondary)
                @ (orientation_error - angular @ primary_step)
            )
            step = primary_step + secondary_step
            if not np.all(np.isfinite(step)):
                raise RuntimeError("Cartesian IK produced a non-finite joint step")
            maximum = float(np.max(np.abs(step)))
            if maximum > self.tuning.maximum_joint_step_rad:
                step *= self.tuning.maximum_joint_step_rad / maximum
            candidate = positions + step
            clipped = np.clip(candidate, lower, upper)
            joint_limited = joint_limited or not np.array_equal(candidate, clipped)
            if np.max(np.abs(clipped - positions)) <= np.finfo(float).eps:
                break
            positions = clipped

        if (
            initial_position_error > self.tuning.position_tolerance_m
            and best_position_error > self.tuning.position_tolerance_m
            and initial_position_error - best_position_error
            < self.tuning.minimum_position_progress_m
        ):
            raise RuntimeError(
                "Cartesian IK made no meaningful progress on the primary position task"
            )

        achieved_matrix = self.kinematics.forward_matrix(best)
        linear, angular = self.kinematics.jacobian(best)
        combined = np.vstack((linear, angular))
        nonzero_singular_values = np.linalg.svd(combined, compute_uv=False)
        nonzero_singular_values = nonzero_singular_values[
            nonzero_singular_values > self.tuning.damping
        ]
        singular = len(nonzero_singular_values) < min(combined.shape) or (
            len(nonzero_singular_values) > 1
            and nonzero_singular_values[0] / nonzero_singular_values[-1] > 1e4
        )
        target_pose = self.kinematics.pose_from_matrix(
            target,
            timestamp_ns=timestamp_ns,
        )
        achieved_pose = self.kinematics.pose_from_matrix(
            achieved_matrix,
            timestamp_ns=timestamp_ns,
        )
        diagnostics = IKDiagnostics(
            target_pose=target_pose,
            achieved_pose=achieved_pose,
            position_residual_m=best_position_error,
            orientation_residual_rad=best_orientation_error,
            iterations=iterations,
            position_rank=int(np.linalg.matrix_rank(linear)),
            full_rank=int(np.linalg.matrix_rank(combined)),
            singular=bool(singular),
            joint_limited=joint_limited,
        )
        return CartesianIKResult(best, diagnostics)

    def _damped_inverse(self, jacobian: np.ndarray) -> np.ndarray:
        """Compute a stable right pseudoinverse without branching on task rank."""

        task_matrix = jacobian @ jacobian.T
        regularized = task_matrix + np.eye(task_matrix.shape[0]) * self.tuning.damping**2
        return jacobian.T @ np.linalg.solve(regularized, np.eye(task_matrix.shape[0]))

    def _better_solution(
        self,
        position_error: float,
        orientation_error: float,
        best_position_error: float,
        best_orientation_error: float,
    ) -> bool:
        """Compare candidates lexicographically so orientation never trades away position."""

        if position_error < best_position_error - 1e-12:
            return True
        return (
            abs(position_error - best_position_error) <= self.tuning.position_tolerance_m
            and orientation_error < best_orientation_error
        )


__all__ = [
    "CartesianIKResult",
    "CartesianIK",
    "IKDiagnostics",
    "IKTuning",
]
