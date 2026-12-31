"""Public input samples produced from deterministic SDK calls, without input hardware."""

import sys
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from acetele.adapters.inputs.joystick import JoystickInput
from acetele.adapters.inputs.keyboard import KeyboardInput
from acetele.adapters.inputs.xr import XRInput
from acetele.adapters.robots.d1t.robot import D1Nano
from acetele.motion.mapping import PoseMapping, _constrain_yaw
from acetele.sdk import Jog, Pose, RobotInfo, RobotState

INFO = D1Nano(
    {"controller": {"transport": "ipc", "endpoint": "ipc:///tmp/not-opened.sock"}}
).describe()
STATE = RobotState((0,) * 5, gripper=0.5)


def test_xr_grip_reanchor_and_trigger_remain_separate(monkeypatch):
    sdk = SimpleNamespace(stamp=1, grip=1.0, trigger=0.4, pose=[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0])
    sdk.init = lambda: None
    sdk.get_time_stamp_ns = lambda: sdk.stamp
    sdk.get_right_grip = lambda: sdk.grip
    sdk.get_right_trigger = lambda: sdk.trigger
    sdk.get_right_controller_pose = lambda: sdk.pose
    sdk.close = lambda: None
    monkeypatch.setitem(sys.modules, "xrobotoolkit_sdk", sdk)
    device = XRInput({})
    device.connect()
    device.feedback(INFO, STATE, "hold")
    assert device.read().action == "hold"
    assert device.read() is None
    sdk.stamp += 1
    sdk.grip = 0.9
    released = device.read()
    assert released.action == "hold" and released.gripper == 0.4 and not released.moves_arm
    sdk.grip = 0.91
    sdk.stamp += 1
    first = device.read()
    assert first.pose.position == pytest.approx((-3.0, -1.0, 2.0))
    assert first.pose.frame == "xr" and first.gripper == 0.4
    mapping = PoseMapping(INFO, INFO.translation_scale, 1.0)
    anchor = Pose((0.32, 0, 0.2))
    assert mapping.map(first.pose, anchor) == anchor
    sdk.pose[:3] = [1.5, 2.2, 2.6]
    sdk.stamp += 1
    sdk.trigger = 0.75
    second = device.read()
    target = mapping.map(second.pose, anchor)
    assert target.position == pytest.approx((0.42, 0, 0.25))
    assert second.gripper == 0.75
    sdk.stamp += 1
    sdk.grip = 0.8
    assert device.read().action == "hold"
    mapping.reset()
    sdk.grip = 1.0
    sdk.pose[:3] = [-2.0, 1.0, 1.0]
    sdk.stamp += 1
    assert mapping.map(device.read().pose, target) == target
    device.hold()
    sdk.stamp += 1
    assert device.read().action == "hold"
    sdk.stamp -= 2
    assert device.read() is None
    device.close()


@pytest.mark.parametrize("s", [1, -1])
def test_pitch_lock_is_continuous_at_the_vertical(s):
    previous = Rotation.from_euler("yx", [0, 0]).as_matrix()
    for angle in np.linspace(0, s * np.pi, 181):
        desired = Rotation.from_euler("ZYX", [0, angle, 0.31]).as_matrix()
        corrected = _constrain_yaw(desired, previous)
        assert corrected[1, 0] == pytest.approx(0, abs=1e-8)
        assert np.linalg.det(corrected) == pytest.approx(1)
        if angle:
            assert Rotation.from_matrix(previous.T @ corrected).magnitude() < 0.04
        previous = corrected


def test_pose_scaling_and_relative_orientation_are_applied_once():
    info = RobotInfo("Full", ("j",), ((-2, 2),), (1,), (2,), ("ee_pose",), native_pose=True)
    mapping = PoseMapping(info, 0.25, 1.0)
    q = tuple(Rotation.from_euler("z", 0.7).as_quat())
    anchor = Pose((0.3, 0.1, 0.22), q, "base")
    mapping.map(Pose((0.0, 0.3, 0.0)), anchor)
    result = mapping.map(Pose((0.1, 0.1, 0.08), q), anchor)
    assert result.position == pytest.approx((0.325, 0.05, 0.24))
    assert Rotation.from_quat(result.quaternion).as_rotvec() == pytest.approx([0.0, 0.0, 1.4])
    with pytest.raises(ValueError, match="frame changed"):
        mapping.map(Pose((0, 0, 0), frame="other"), anchor)


def test_keyboard_includes_only_available_axes_and_has_separate_gripper():
    device = KeyboardInput({"mode": "ee_pose"})
    keys = iter(["q", "s", "r", "y", " ", "]", "!", None])
    device.terminal = SimpleNamespace(read=lambda: next(keys))
    device.feedback(INFO, STATE, "hold")
    assert device.read().jog == Jog("ee_pose", "x", 1)
    assert device.read().jog == Jog("ee_pose", "z", -1)
    assert device.read().jog == Jog("ee_pose", "pitch", 1)
    assert device.read().action == "hold"
    assert device.read().action == "hold"
    assert device.read().jog == Jog("gripper", "gripper", 1)
    assert device.read().action == "stop"
    assert device.read() is None


def test_gamepad_requires_bumper_and_never_reuses_a_sample():
    raw = {"timestamp": 1, "mapped": {"LeftStickY": 0.5, "LeftStickX": 0.95}}
    device = JoystickInput({"mode": "ee_pose"})
    device.pad = SimpleNamespace(act=lambda: raw, is_connected=lambda: True)
    device.last = None
    device.feedback(INFO, STATE, "hold")
    assert device.read().action == "hold"
    raw["mapped"]["LeftBumper"] = 1
    assert device.read() is None
    raw["timestamp"] = 2
    assert device.read().jog == Jog("ee_pose", "x", 0.5)
    raw["timestamp"] = 3
    raw["mapped"]["Back"] = 1
    assert device.read().action == "stop"


@pytest.mark.parametrize(
    "mode, expected",
    [
        ("joint", Jog("joint", "Joint6", 0.6)),
        ("ee_pose", Jog("ee_pose", "roll", 0.8)),
    ],
)
def test_gamepad_alternate_axes_and_gripper(mode, expected):
    keys = {"LeftBumper": 1, "RightBumper": 1, "LeftStickX": 0.6, "RightStickX": 0.8}
    stamps = iter((1, 2, 3, 4, 1))
    device = JoystickInput({"mode": mode})
    device.pad = SimpleNamespace(
        act=lambda: {"timestamp": next(stamps), "mapped": keys}, is_connected=lambda: True
    )
    device.last = None
    device.feedback(INFO, STATE, "hold")
    assert device.read().jog == expected
    keys["A"] = 1
    assert device.read().jog == Jog("gripper", "gripper", 1)
    keys["B"] = 1
    assert device.read().action == "hold"
    keys["A"] = 0
    assert device.read().jog == Jog("gripper", "gripper", -1)
    assert device.read() is None
