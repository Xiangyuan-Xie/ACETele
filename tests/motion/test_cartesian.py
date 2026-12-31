"""Mapping and inverse kinematics are tested at the boundaries used by the live loop."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from acetele.adapters.robots.ace.robot import AceRobot
from acetele.motion.mapping import Motion
from acetele.sdk import InputFrame, Pose, RobotState


@pytest.fixture
def setup():
    robot = AceRobot({})
    motion = Motion(robot.describe(), robot.urdf_path)
    return motion, motion.measured(RobotState((0.0, 1.0, 0.0, 0.0)))


def test_first_cartesian_sample_anchors_without_a_joint_jump(setup):
    motion, state = setup
    frame = InputFrame(pose=Pose((1.0, 0.0, 1.0), frame="controller"))
    assert motion.map(frame, state, 1).positions == pytest.approx(state.positions)
    transform = motion.kinematics.forward_matrix(state.positions)
    result = motion.ik.solve_target(transform, state.positions, 1)
    assert result.diagnostics.position_residual_m == pytest.approx(0.0, abs=1e-12)
    with pytest.raises(ValueError):
        result.positions[0] = 1.0


def test_relative_mapping_scales_translation_but_not_rotation(setup):
    motion, state = setup
    anchor = state.pose
    assert motion.pose_map.map(anchor, anchor) == anchor
    target = motion.kinematics.forward(np.asarray(state.positions) + [0.02, 0.02, 0.0, 0.0])
    source = Pose(
        tuple((np.asarray(anchor.position) + target.position_m) / 2),
        tuple(target.quaternion_xyzw),
        anchor.frame,
    )
    mapped = motion.pose_map.map(source, anchor)
    assert mapped.position == pytest.approx(target.position_m, abs=1e-9)
    assert Rotation.from_quat(mapped.quaternion).as_matrix() == pytest.approx(
        Rotation.from_quat(target.quaternion_xyzw).as_matrix(), abs=1e-9
    )


def test_cartesian_solver_rejects_an_unreachable_primary_task_without_progress(setup):
    motion, state = setup
    target = motion.kinematics.forward_matrix(state.positions)
    target[:3, 3] += [0.0, 0.05, 0.0]
    with pytest.raises(RuntimeError, match="no meaningful progress"):
        motion.ik.solve_target(target, state.positions, 2)


def test_real_four_dof_model_returns_reachable_projection_within_limits(setup):
    motion, state = setup
    kinematics = motion.kinematics
    target = kinematics.forward_matrix(state.positions)
    target[:3, 3] += [0.04, 0.03, 0.02]
    target[:3, :3] = kinematics.rotation_exp([0.3, -0.2, 0.4]) @ target[:3, :3]
    result = motion.ik.solve_target(target, state.positions, 2)
    assert np.all(np.isfinite(result.positions))
    assert np.all(result.positions >= kinematics.lower_limits)
    assert np.all(result.positions <= kinematics.upper_limits)
    assert result.diagnostics.position_rank == 2
    assert result.diagnostics.full_rank == 4


def test_reset_requires_a_new_no_jump_anchor_and_frame_changes_are_rejected(setup):
    motion, state = setup
    motion.map(InputFrame(pose=state.pose), state, 1)
    changed = InputFrame(pose=replace(state.pose, frame="vr_origin"))
    with pytest.raises(ValueError, match="frame changed"):
        motion.map(changed, state, 2)
    motion.reset()
    assert motion.map(changed, state, 3).positions == pytest.approx(state.positions)
