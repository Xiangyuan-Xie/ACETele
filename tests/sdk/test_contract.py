"""The device SDK is dependency-free and only describes devices during preflight."""

import subprocess
import sys
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from acetele.sdk import (
    Feedback,
    Input,
    InputFrame,
    InputInfo,
    Jog,
    Robot,
    RobotCommand,
    RobotInfo,
    RobotState,
    VisualJoint,
)
from acetele.sdk.testing import check_adapter
from acetele.session import Intent
from acetele.transport.protocol import Packet, decode, encode

INFO = RobotInfo("Device", ("j1",), ((-1, 1),), (1,), (2,))


def test_sdk_can_be_imported_without_every_optional_dependency():
    source = Path(__file__).resolve().parents[2] / "src"
    code = (
        f"import sys; sys.path.insert(0, {str(source)!r}); "
        "from acetele.sdk import Robot, Input; "
        "from acetele.sdk.testing import check_adapter; "
        "assert not any(m.startswith(('acetele.adapters','acetele.apps','acetele.motion',"
        "'acetele.transport')) for m in sys.modules)"
    )
    subprocess.run([sys.executable, "-I", "-S", "-c", code], check=True, timeout=10)


@pytest.mark.parametrize("base, info", [(Robot, INFO), (Input, InputInfo("Device"))])
def test_static_check_only_describes_the_adapter(base, info):
    adapter = Mock(spec=base, api_version=1, preflight_notes=(), urdf_path=None)
    adapter.describe.return_value = info
    assert check_adapter(adapter) is info
    adapter.connect.assert_not_called()
    adapter.read.assert_not_called()
    adapter.close.assert_not_called()
    adapter.api_version = 2
    with pytest.raises(ValueError, match="API v1"):
        check_adapter(adapter)


def test_cartesian_adapters_can_offer_native_poses_or_a_local_model():
    adapter = Mock(spec=Robot, api_version=1, preflight_notes=(), urdf_path=None)
    info = replace(INFO, control_modes=("ee_pose",))
    adapter.describe.return_value = info
    with pytest.raises(ValueError, match="URDF"):
        check_adapter(adapter)
    adapter.describe.return_value = replace(info, native_pose=True)
    assert check_adapter(adapter).native_pose
    adapter.describe.return_value = replace(info, tool_frame="tool")
    adapter.urdf_path = (
        Path(__file__).resolve().parents[2]
        / "examples/custom_robot/models/example_arm/example_arm.urdf"
    )
    assert check_adapter(adapter).tool_frame == "tool"


def test_third_party_numeric_types_are_copied_and_serializable():
    points = np.array([0.25], dtype=np.float32)
    info = replace(
        INFO,
        translation_scale=np.float32(0.25),
        has_gripper=True,
        gripper_joints=(VisualJoint("finger", np.float32(0), np.float32(0.02)),),
    )
    state = RobotState(points, gripper=np.float32(0.6))
    points[0] = -0.25
    assert state.positions == (0.25,)
    with pytest.raises(FrozenInstanceError):
        state.positions = (0.2,)
    feedback = Feedback(info, state, "hold", 42, target=RobotCommand(gripper=np.float32(0.7)))
    command = Intent("tracking", 42, InputFrame(jog=Jog("joint", "j1", np.float32(-0.2))))
    for message in (feedback, command):
        packet = Packet(b"s" * 16, 7, message)
        assert decode(encode(packet), leader=message is feedback) == packet


def test_missing_or_ambiguous_metadata_fails_before_motion():
    with pytest.raises(ValueError, match="VisualJoint"):
        replace(INFO, has_gripper=True, gripper_joints=({},))
    with pytest.raises(ValueError, match="unique"):
        replace(INFO, hand_names=("j1",))
    with pytest.raises(ValueError, match="finite"):
        replace(INFO, max_velocity=(np.nan,))
    with pytest.raises(ValueError, match="outside"):
        RobotCommand(positions=(1.5,)).check(INFO)
