"""Hardware-free contract fixture. Replace the in-memory methods with your SDK calls."""

from pathlib import Path

from acetele.sdk import Robot, RobotCommand, RobotInfo, RobotState, VisualJoint


class ExampleArm(Robot):
    def describe(self) -> RobotInfo:
        return RobotInfo(
            "Example Arm",
            ("base", "elbow"),
            ((-1, 1), (-1, 1)),
            (1, 1),
            (3, 3),
            has_gripper=True,
            model_id="example_arm",
            tool_frame="tool",
            gripper_joints=(VisualJoint("finger_a", 0, 0.04), VisualJoint("finger_b", 0, 0.04)),
        )

    def connect(self) -> None:
        self.q = (0.0, 0.0)
        self.grip = 0.0
        self.enabled = False
        self.stopped = False

    def read(self) -> RobotState:
        return RobotState(self.q, gripper=self.grip)

    def enable(self) -> None:
        if self.stopped:
            raise RuntimeError("stop latched")
        self.enabled = True

    def write(self, command: RobotCommand) -> None:
        if self.stopped or (command.moves_arm and not self.enabled):
            raise RuntimeError("motion is disabled")
        if command.positions is not None:
            self.q = command.positions
        if command.gripper is not None:
            self.grip = command.gripper
        if "trace" in self.options:
            with Path(self.options["trace"]).open("a") as stream:
                print(*self.q, self.grip, file=stream)

    def hold(self) -> None:
        self.enabled = False

    def stop(self) -> None:
        self.stopped = True
        self.hold()

    def close(self) -> None:
        self.hold()
