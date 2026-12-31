"""Hardware-free contract checks for adapter authors and the acetele check command."""

from __future__ import annotations

from . import Input, InputInfo, Robot, RobotInfo


def check_adapter(device: Robot | Input) -> RobotInfo | InputInfo:
    """Check static metadata only. No connect, enable, read or write calls."""
    if not isinstance(device, (Robot, Input)) or device.api_version != 1:
        raise ValueError("expected ACETele Robot or Input API v1")
    if not isinstance(device.preflight_notes, tuple) or not all(
        isinstance(note, str) for note in device.preflight_notes
    ):
        raise ValueError("preflight_notes must be a tuple of strings")
    info = device.describe()
    if isinstance(device, Robot):
        if not isinstance(info, RobotInfo):
            raise ValueError("Robot.describe must return RobotInfo")
        if "ee_pose" in info.control_modes and not info.native_pose:
            if not device.urdf_path or not device.urdf_path.is_file() or not info.tool_frame:
                raise ValueError("ee_pose needs native_pose or a URDF and tool frame")
    elif not isinstance(info, InputInfo):
        raise ValueError("Input.describe must return InputInfo")
    return info
