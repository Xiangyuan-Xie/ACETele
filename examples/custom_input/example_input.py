"""Example source restricted to the two-joint test fixture."""

from acetele.sdk import Input, InputFrame, InputInfo


class ExampleInput(Input):
    def describe(self) -> InputInfo:
        return InputInfo("Example input", has_gripper=True)

    def connect(self) -> None:
        self.active = False

    def feedback(self, info, state, phase):
        self.active = info.name == "Example Arm" and info.joint_names == ("base", "elbow")

    def read(self) -> InputFrame | None:
        if self.active:
            return InputFrame(names=("base", "elbow"), positions=(0.2, -0.1), gripper=0.6)
        return None

    def hold(self) -> None:
        self.active = False

    def close(self) -> None:
        self.hold()
