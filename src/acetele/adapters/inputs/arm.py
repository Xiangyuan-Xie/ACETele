"""Physical ACE master. The SDK alone handles alignment, power and torque assist."""

import time

from acetele.adapters.robots.ace.robot import bus_notes, open_profile
from acetele.adapters.robots.ace.spec import ParallelGripperSpec
from acetele.sdk import Input, InputFrame, InputInfo, Pose

from .alignment import ArmAlignment, FollowerSyncStatus, LeaderSyncMode, TeleopMode


class ArmInput(Input):
    def __init__(self, options):
        super().__init__(options)
        self.runtime = open_profile(options, "ace_leader")
        self.preflight_notes = bus_notes(self.runtime)
        self.arm = ArmAlignment(self.runtime, teleop_mode=TeleopMode(options.get("mode", "joint")))
        self.gripper = next(
            (
                a.name + ".end_effector"
                for a in self.runtime.spec.arms
                if isinstance(a.end_effector, ParallelGripperSpec)
            ),
            None,
        )
        self.has_gripper = False
        self.last_stamp = -1
        self.terminal = None

    def describe(self):
        return InputInfo("ACE Leader", ("joint", "ee_pose"), bool(self.gripper))

    def connect(self):
        if not self.arm.uses_start_trigger:
            from .keyboard import Terminal

            self.terminal = Terminal()
            print(
                "a: authorize alignment   t: track when ready   space: hold   !: STOP", flush=True
            )
        self.arm.connect()

    def feedback(self, info, state, phase):
        now = time.monotonic_ns()
        self.has_gripper = info.has_gripper
        if self.arm.teleop_mode == TeleopMode.JOINT:
            self.arm.observe_follower_state(info.joint_names, state.positions, now_ns=now)
        self.arm.observe_follower_status(
            FollowerSyncStatus.TRACKING if phase == "tracking" else FollowerSyncStatus.READY,
            now_ns=now,
        )

    def _manual_action(self):
        key = self.terminal.read()
        if key == "!":
            return InputFrame(action="stop")
        if key == " ":
            self.arm.hold()
        elif key == "a" and self.arm.mode in (LeaderSyncMode.HOLD, LeaderSyncMode.SYNC_REQUEST):
            self.arm.request_sync()
            self.arm.authorize_alignment()
        elif key == "t" and self.arm.mode == LeaderSyncMode.READY:
            self.arm.start_tracking()
        return None

    def read(self):
        state = self.arm.step(now_ns=time.monotonic_ns())
        if self.terminal:
            action = self._manual_action()
            if action is not None:
                return action
        stamp = min(s.timestamp_ns for s in state.joints.values())
        if stamp <= self.last_stamp:
            return None
        self.last_stamp = stamp
        if self.arm.uses_start_trigger:
            self.arm.try_start_tracking(state)
        if self.arm.mode != LeaderSyncMode.TRACKING:
            return InputFrame(action="hold")
        grip = (
            float(state.joints[self.gripper].positions[0])
            if self.gripper and self.has_gripper
            else None
        )
        if self.arm.teleop_mode == TeleopMode.EE_POSE:
            tcp = self.arm.end_effector_pose(state, timestamp_ns=stamp)
            return InputFrame(
                pose=Pose(tuple(tcp.position_m), tuple(tcp.quaternion_xyzw), tcp.frame_id),
                gripper=grip,
            )
        positions = tuple(v for a in self.runtime.spec.arms for v in state.joints[a.name].positions)
        return InputFrame(positions=positions, names=self.arm.arm_names, gripper=grip)

    def hold(self):
        self.arm.hold()

    def stop(self):
        self.arm.stop()

    def close(self):
        try:
            self.arm.close()
        finally:
            if self.terminal:
                self.terminal.close()
