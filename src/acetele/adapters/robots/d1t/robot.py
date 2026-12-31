"""The original D1-T and the five-axis D1-T Nano are separate robot profiles."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
from typing import Any

from acetele.motion.urdf import load_urdf_model
from acetele.sdk import Robot, RobotCommand, RobotInfo, RobotState, VisualJoint

from .controller import Controller

_NANO_PATH = Path(__file__).with_name("assets") / "d1t_nano" / "d1t_nano.urdf"
_NANO_NAMES = tuple(f"Joint{i}" for i in range(2, 7))


class D1Robot(Robot):
    model = "d1t"
    preflight_notes = (
        "local controller not contacted, verify its channel map and gripper calibration separately",
    )

    def __init__(self, options: Mapping[str, Any]):
        super().__init__(options)
        config = dict(options)
        if "controller" not in config:
            raise ValueError("D1-T requires [controller] for the local SDK process")
        self.controller = Controller(**config.pop("controller"))
        nano = self.model == "d1t_nano"
        if not nano and ("urdf_path" not in config or "tool_frame" not in config):
            raise ValueError("provide the original six-axis D1-T urdf_path and tool_frame")
        self.urdf_path = Path(config.pop("urdf_path", _NANO_PATH))
        model = load_urdf_model(self.urdf_path)
        names = (
            _NANO_NAMES if nano else tuple(config.pop("joint_names", [f"J{i}" for i in range(6)]))
        )
        if not nano and len(names) != 6:
            raise ValueError("the original D1-T requires six arm joints")
        if nano and model.root_link != "Empty_Link1":
            raise ValueError("D1-T Nano requires the Empty_Link1 base")
        arm = model.arm_metadata(names)
        tool = model.require_frame("Empty_Link6" if nano else config.pop("tool_frame"))
        fingers = ()
        if nano:
            fingers = tuple(VisualJoint(name, 0, 0.033) for name in ("Joint_L", "Joint_R"))
            for finger in fingers:
                j = model.joints.get(finger.name)
                if not j or (j.type, j.lower, j.upper) != (
                    "prismatic",
                    finger.opened,
                    finger.closed,
                ):
                    raise ValueError("Nano gripper requires two 33 mm prismatic joints")
        else:
            fingers = tuple(VisualJoint(**item) for item in config.pop("gripper_joints", []))
            if any(j.name not in model.joints for j in fingers):
                raise ValueError("missing gripper joint in stock URDF")
        if config:
            raise ValueError(f"unknown D1-T options {sorted(config)}")
        self.info = RobotInfo(
            "D1-T Nano" if nano else "D1-T",
            names,
            tuple(zip(arm.lower_limits, arm.upper_limits)),
            tuple(min(v, 1.0) for v in arm.velocity_limits),
            (2.0,) * len(names),
            control_modes=("joint", "ee_pose"),
            translation_axes=("x", "z") if nano else ("x", "y", "z"),
            rotation_axes=("roll", "pitch") if nano else ("roll", "pitch", "yaw"),
            has_gripper=True,
            gripper_joints=fingers,
            tool_frame=tool,
            model_id=self.model,
            translation_scale=0.25,
        )

    def describe(self) -> RobotInfo:
        return self.info

    def connect(self) -> None:
        self.controller.connect(self.model, self.info)

    def read(self) -> RobotState:
        reply = self.controller.call("read")
        return RobotState(
            positions=reply["positions"], gripper=reply["gripper"], sampled_ns=reply["sampled_ns"]
        )

    def enable(self) -> None:
        self.controller.call("enable")

    def write(self, command: RobotCommand) -> None:
        if command.pose is not None or command.hand is not None:
            raise ValueError("D1-T controller requires arm joint or gripper targets")
        self.controller.call("write", positions=command.positions, gripper=command.gripper)

    def hold(self) -> None:
        if self.controller.opened:
            self.controller.call("hold")

    def stop(self) -> None:
        self.controller.call("stop")

    def close(self) -> None:
        self.controller.close()

    def close_held(self) -> None:
        self.controller.close(preserve_hold=True)


class D1Nano(D1Robot):
    model = "d1t_nano"
