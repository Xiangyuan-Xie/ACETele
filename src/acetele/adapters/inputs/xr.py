"""XRoboToolkit right controller, in robot base coordinates."""

from __future__ import annotations

import numpy as np

from acetele.sdk import Input, InputFrame, InputInfo, Pose


class XRInput(Input):
    def describe(self):
        return InputInfo("XRoboToolkit", ("ee_pose",), has_gripper=True)

    def connect(self):
        import xrobotoolkit_sdk as sdk
        from scipy.spatial.transform import Rotation

        self.basis = Rotation.from_matrix([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
        self.sdk = sdk
        self.last_stamp = 0
        self.gripper = False
        self.released = False
        sdk.init()

    def feedback(self, info, state, phase):
        self.gripper = info.has_gripper

    def read(self):
        from scipy.spatial.transform import Rotation

        stamp = self.sdk.get_time_stamp_ns()
        if stamp <= self.last_stamp:
            return None
        self.last_stamp = stamp
        grip = self.sdk.get_right_grip()
        trigger = self.sdk.get_right_trigger() if self.gripper else None
        if not np.isfinite(grip) or grip <= 0.9:
            self.released = bool(np.isfinite(grip))
            return InputFrame(gripper=trigger, action="hold")
        if not self.released:
            return InputFrame(action="hold")
        raw = self.sdk.get_right_controller_pose()
        sample = Pose(tuple(raw[:3]), tuple(raw[3:]))
        rot = self.basis * Rotation.from_quat(sample.quaternion) * self.basis.inv()
        return InputFrame(
            pose=Pose(tuple(self.basis.apply(sample.position)), tuple(rot.as_quat()), "xr"),
            gripper=trigger,
        )

    def hold(self):
        self.released = False

    def close(self):
        if hasattr(self, "sdk"):
            self.sdk.close()
