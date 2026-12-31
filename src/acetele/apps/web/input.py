"""Manual web input is selected like every other input, one per leader."""

from __future__ import annotations

from acetele.sdk import Feedback, Input, InputFrame, InputInfo

from .controls import Controls


class WebInput(Input):
    def describe(self) -> InputInfo:
        return InputInfo("Web", ("joint", "ee_pose"), has_gripper=True, jog=True)

    def connect(self) -> None:
        from .server import Server

        self.controls = Controls(manual=True)
        self.server = Server(self.controls, self.options)
        self.server.start()

    def observe(self, sample: Feedback) -> None:
        self.controls.observe(sample)

    def read(self) -> InputFrame | None:
        return self.controls.read()

    def hold(self) -> None:
        if hasattr(self, "controls"):
            self.controls.release()

    def close(self) -> None:
        if hasattr(self, "server"):
            self.server.close()
