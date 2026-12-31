"""Optional deployment policy. The decorated robot needs no PX4-specific methods."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from acetele.sdk import Robot, RobotCommand, RobotInfo, RobotState
from acetele.sdk.testing import check_adapter


class RequiredPx4(Robot):
    """Start the publisher first. Loss of a required publication always ends operation."""

    def __init__(self, robot: Robot, settings: Mapping[str, Any]):
        super().__init__(robot.options)
        self.robot = robot
        self.preflight_notes = robot.preflight_notes + (
            "PX4 publication is required, availability is checked before connecting the robot",
        )
        self.urdf_path = robot.urdf_path
        self.info = check_adapter(robot)
        self.failed = False
        self.sequence = 0
        options = dict(settings)
        transport = options.pop("transport")
        if transport == "ros2":
            from .ros import RosPx4

            self.bridge = RosPx4(self.info, **options)
        else:
            from .xrce import Px4XrceBridge, Px4XrceOptions

            self.bridge = Px4XrceBridge(self.info, Px4XrceOptions(**options))

    def describe(self) -> RobotInfo:
        return self.info

    def connect(self) -> None:
        self.bridge.start()
        self.robot.connect()

    def read(self) -> RobotState:
        measured = self.robot.read()
        try:
            if not self.bridge.publish(measured, sequence=self.sequence):
                raise RuntimeError("required PX4 publisher rejected a measurement")
            self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        except Exception:
            self.failed = True
            self.robot.hold()
            raise
        return measured

    def enable(self) -> None:
        self.robot.enable()

    def write(self, command: RobotCommand) -> None:
        self.robot.write(command)

    def hold(self) -> None:
        self.robot.hold()

    def stop(self) -> None:
        self.robot.stop()

    def close(self) -> None:
        try:
            if self.failed:
                self.robot.close_held()
            else:
                self.robot.close()
        finally:
            self.bridge.close()
