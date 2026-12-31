from unittest.mock import Mock

import pytest

from acetele.adapters.px4 import RequiredPx4
from acetele.sdk import Robot, RobotInfo, RobotState
from acetele.transport.worker import _open_adapter


def test_generic_px4_failure_before_connect_or_during_read():
    robot = Mock(spec=Robot, api_version=1, options={}, urdf_path=None, preflight_notes=())
    robot.describe.return_value = RobotInfo(
        "plugin", ("a", "b", "c", "d"), ((-2, 2),) * 4, (1,) * 4, (2,) * 4
    )
    robot.read.return_value = RobotState((0.0,) * 4)
    guard = RequiredPx4(robot, {"transport": "zmq"})
    guard.bridge = Mock()
    guard.bridge.start.side_effect = TimeoutError
    with pytest.raises(TimeoutError):
        guard.connect()
    robot.connect.assert_not_called()
    guard.bridge.start.side_effect = None
    guard.connect()
    guard.read()
    guard.bridge.publish.assert_called_once_with(robot.read.return_value, sequence=0)
    guard.bridge.publish.return_value = False
    with pytest.raises(RuntimeError, match="rejected"):
        guard.read()
    robot.hold.assert_called_once()
    guard.close()
    robot.close_held.assert_called_once()
    guard.bridge.close.assert_called_once()


@pytest.mark.parametrize("transport", ["ros2", "zmq"])
def test_px4_is_a_deployment_option_even_for_nano(transport):
    opts = {"controller": {"transport": "ipc", "endpoint": "ipc:///tmp/unopened.sock"}}
    standalone = _open_adapter("acetele.robots", "d1t_nano", opts)
    required = _open_adapter(
        "acetele.robots", "d1t_nano", {**opts, "_px4": {"transport": transport}}
    )
    assert isinstance(required, RequiredPx4)
    assert required.describe() == standalone.describe()
    assert required.urdf_path == standalone.urdf_path
